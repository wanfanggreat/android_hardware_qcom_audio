/*
 * Copyright (c) 2026, The Linux Foundation. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *     * Redistributions in binary form must reproduce the above copyright
 *     * Neither the name of The Linux Foundation nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
 * ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#define LOG_TAG "audio_hw_speaker_rotation"

#include <errno.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <log/log.h>
#include <cutils/properties.h>
#include <tinyalsa/asoundlib.h>

#include "audio_hw.h"
#include "speaker_rotation.h"

/*
 * Stock equivalents implemented here (ZUI 15.0.485 audio.primary.kona.so):
 *   four_speakers_swap_channels()   -> gsensor angle +90deg offset mapping
 *   cirrus_swap_rotate_degree_set() -> CH_BAL table + mixer writes below
 *   oem_speakers_always_stereo()    -> mode/active-speaker gates below
 *
 * The wm_adsp driver creates the CH_BAL mixer controls dynamically when
 * the protection firmware is parsed, named after the format
 * "SPK{n} DSP1%c %.12s %x CH_BAL" ('%c' = region first char, 'X' for
 * XM_PACKED; fw text "Protection"; alg id 0xcd printed as "cd").  The
 * stock HAL looked up the lower-case "protection cd" spelling with
 * strcmp(), which does not match the driver's "Protection" spelling, so
 * every plausible spelling is tried here and the name that actually
 * matched is logged.
 */

#define SPEAKER_ROTATION_NUM_SPK 4
#define SPEAKER_ROTATION_DEGREE_NONE 0xff

/* Mixer control name infixes, most specific (stock HAL literal) first. */
static const char *const spk_ctl_infixes[] = {
    "DSP1X protection cd",
    "DSP1X Protection cd",
    "DSP1X protection CD",
    "DSP1X Protection CD",
    "DSP1P protection cd",
    "DSP1P Protection cd",
};

/* Cached panel orientation state.  Guarded by rotation_lock. */
static pthread_mutex_t rotation_lock = PTHREAD_MUTEX_INITIALIZER;
static int cached_gsensor_degree = 0;
static bool gsensor_degree_valid = false;
/* Last cirrus degree successfully written to all four CH_BAL controls. */
static int last_written_degree = -1;

/* Stock four_speakers_swap_channels(): gsensor angle -> cirrus degree
 * (+90deg offset, wrapping).  0xff ("no rotation") passes through.
 * Returns -1 for unexpected values.
 */
static int gsensor_to_cirrus_degree(int gsensor_degree)
{
    switch (gsensor_degree) {
    case 0:
        return 90;
    case 90:
        return 180;
    case 180:
        return 270;
    case 270:
        return 0;
    case SPEAKER_ROTATION_DEGREE_NONE:
        return SPEAKER_ROTATION_DEGREE_NONE;
    default:
        return -1;
    }
}

/* Stock cirrus_swap_rotate_degree_set() byte table: CH_BAL byte0 per
 * speaker (SPK1..SPK4), written as a 4-byte little-endian array whose
 * remaining three bytes are always zero.  Rows are keyed by the cirrus
 * degree (i.e. after the gsensor +90deg offset above).
 */
static const unsigned char ch_bal_table[][SPEAKER_ROTATION_NUM_SPK] = {
    /* degree   0: SPK1 SPK2 SPK3 SPK4 */
    { 0x00, 0x00, 0x40, 0x40 },
    /* degree  90 */
    { 0x00, 0x40, 0x40, 0x00 },
    /* degree 180 */
    { 0x40, 0x40, 0x00, 0x00 },
    /* degree 270 */
    { 0x40, 0x00, 0x00, 0x40 },
    /* degree 0xff: all zero */
    { 0x00, 0x00, 0x00, 0x00 },
};

static const unsigned char *ch_bal_row_for_degree(int degree)
{
    switch (degree) {
    case 0:
        return ch_bal_table[0];
    case 90:
        return ch_bal_table[1];
    case 180:
        return ch_bal_table[2];
    case 270:
        return ch_bal_table[3];
    case SPEAKER_ROTATION_DEGREE_NONE:
        return ch_bal_table[4];
    default:
        return NULL;
    }
}

/* Find "SPK{spk} <infix> <suffix>" on the given mixer, trying every known
 * spelling.  On success the matched name is copied to hit_name (if
 * non-NULL) and the control returned; NULL if no spelling matched.
 */
static struct mixer_ctl *find_spk_ctl(struct mixer *mixer, int spk,
                                      const char *suffix,
                                      char *hit_name, size_t hit_name_len)
{
    char name[64];
    size_t i;

    if (!mixer)
        return NULL;

    for (i = 0; i < sizeof(spk_ctl_infixes) / sizeof(spk_ctl_infixes[0]); i++) {
        struct mixer_ctl *ctl;

        snprintf(name, sizeof(name), "SPK%d %s %s", spk,
                 spk_ctl_infixes[i], suffix);
        ctl = mixer_get_ctl_by_name(mixer, name);
        if (ctl) {
            if (hit_name)
                snprintf(hit_name, hit_name_len, "%s", name);
            return ctl;
        }
    }
    return NULL;
}

/* Write the CH_BAL row for @degree to all four speakers on @mixer.
 * All four controls must resolve first; on any miss nothing is written.
 * Returns 0 on success, -ENOENT if a control is missing, -EIO on a
 * failed mixer write.
 */
static int write_ch_bal_row(struct mixer *mixer, int degree)
{
    const unsigned char *row = ch_bal_row_for_degree(degree);
    struct mixer_ctl *ctls[SPEAKER_ROTATION_NUM_SPK];
    char hit_names[SPEAKER_ROTATION_NUM_SPK][64];
    int spk;

    if (!row) {
        ALOGE("%s: unexpected cirrus degree %d", __func__, degree);
        return -EINVAL;
    }

    for (spk = 0; spk < SPEAKER_ROTATION_NUM_SPK; spk++) {
        ctls[spk] = find_spk_ctl(mixer, spk + 1, "CH_BAL",
                                 hit_names[spk], sizeof(hit_names[spk]));
        if (!ctls[spk]) {
            ALOGE("%s: SPK%d CH_BAL control not found (tried %zu spellings), "
                  "not writing any speaker for degree %d", __func__, spk + 1,
                  sizeof(spk_ctl_infixes) / sizeof(spk_ctl_infixes[0]), degree);
            return -ENOENT;
        }
        ALOGI("%s: SPK%d CH_BAL control resolved as '%s'", __func__,
              spk + 1, hit_names[spk]);
    }

    for (spk = 0; spk < SPEAKER_ROTATION_NUM_SPK; spk++) {
        unsigned char buf[4] = { row[spk], 0, 0, 0 };

        if (mixer_ctl_set_array(ctls[spk], buf, 4) < 0) {
            ALOGE("%s: failed to set CH_BAL on '%s'", __func__, hit_names[spk]);
            return -EIO;
        }
    }

    return 0;
}

/* Stock cirrus_swap_rotate_degree_set(): write CH_BAL for @degree,
 * re-opening the mixer a few times if the controls are not visible yet
 * (they appear once wm_adsp parses the protection firmware).  A local
 * mixer handle is used for the retries; adev->mixer is never replaced.
 */
static int cirrus_swap_rotate_degree_set(struct audio_device *adev, int degree)
{
    int ret;
    int retry;

    ret = write_ch_bal_row(adev->mixer, degree);
    if (ret == 0)
        return 0;
    if (ret != -ENOENT)
        return ret;

    for (retry = 0; retry < 3; retry++) {
        struct mixer *mixer;

        usleep(100 * 1000);
        mixer = mixer_open(adev->snd_card);
        if (!mixer) {
            ALOGW("%s: mixer_open(%d) failed on retry %d", __func__,
                  adev->snd_card, retry + 1);
            continue;
        }
        ret = write_ch_bal_row(mixer, degree);
        mixer_close(mixer);
        if (ret == 0)
            return 0;
        if (ret != -ENOENT)
            return ret;
    }

    ALOGE("%s: fail to get the CH_BAL controls even with retry, degree %d",
          __func__, degree);
    return ret;
}

/* Stock oem_speakers_always_stereo() gate, extended to SPEAKER_SAFE:
 * at least one active playback usecase routed to speaker.  All callers
 * hold adev->lock (adev_set_parameters(), out_write() ->
 * start_output_stream(), select_devices()), so the usecase list is
 * stable here; rotation_lock only protects the cached-degree state.
 */
static bool speaker_playback_active_locked(struct audio_device *adev)
{
    struct audio_usecase *usecase;
    struct listnode *node;

    list_for_each(node, &adev->usecase_list) {
        usecase = node_to_item(node, struct audio_usecase, list);
        if (usecase->stream.out && usecase->type == PCM_PLAYBACK &&
            (compare_device_type(&usecase->stream.out->device_list,
                                 AUDIO_DEVICE_OUT_SPEAKER) ||
             compare_device_type(&usecase->stream.out->device_list,
                                 AUDIO_DEVICE_OUT_SPEAKER_SAFE)))
            return true;
    }
    return false;
}

/* Resolve the cirrus degree to program.  Caller holds rotation_lock.
 * Mirrors the stock initial-state handling: before any gsensor_rotation
 * parameter arrives, fall back to the vendor.audio.hal.speaker.degree
 * property; when that is also unset the stock code programs degree 0
 * directly (not through the gsensor +90deg offset).
 */
static int resolve_cirrus_degree_locked(void)
{
    int mapped;

    if (gsensor_degree_valid) {
        mapped = gsensor_to_cirrus_degree(cached_gsensor_degree);
        if (mapped < 0)
            ALOGE("%s: unexpected cached gsensor degree %d", __func__,
                  cached_gsensor_degree);
        return mapped;
    }

    {
        char prop[PROPERTY_VALUE_MAX] = "";

        property_get("vendor.audio.hal.speaker.degree", prop, "");
        if (prop[0] != '\0') {
            int prop_degree = atoi(prop);

            mapped = gsensor_to_cirrus_degree(prop_degree);
            if (mapped < 0) {
                ALOGE("%s: unexpected vendor.audio.hal.speaker.degree %d, "
                      "defaulting to degree 0", __func__, prop_degree);
                return 0;
            }
            cached_gsensor_degree = prop_degree;
            gsensor_degree_valid = true;
            ALOGI("%s: speaker degree from property vendor.audio.hal."
                  "speaker.degree: gsensor=%d cirrus=%d", __func__,
                  prop_degree, mapped);
            return mapped;
        }
    }

    gsensor_degree_valid = true;
    cached_gsensor_degree = 0;
    return 0;
}

/* Apply the cached degree.  With @force, always rewrite (route/stream
 * (re)start hooks: the DSP coefficient may have been reset by a firmware
 * reload).  Without it, an already-written identical degree is skipped.
 * rotation_lock is taken internally.
 */
static int speaker_rotation_apply_internal(struct audio_device *adev, bool force)
{
    int degree;
    int ret;

    pthread_mutex_lock(&rotation_lock);

    if (adev->mode == AUDIO_MODE_IN_CALL ||
        adev->mode == AUDIO_MODE_IN_COMMUNICATION) {
        ALOGI("%s: not applying speaker rotation in audio mode %d",
              __func__, adev->mode);
        pthread_mutex_unlock(&rotation_lock);
        return 0;
    }

    if (!speaker_playback_active_locked(adev)) {
        ALOGV("%s: no active speaker playback, deferring rotation apply",
              __func__);
        pthread_mutex_unlock(&rotation_lock);
        return 0;
    }

    degree = resolve_cirrus_degree_locked();
    if (degree < 0) {
        pthread_mutex_unlock(&rotation_lock);
        return -EINVAL;
    }

    if (!force && degree == last_written_degree) {
        ALOGV("%s: cirrus degree %d already written, skipping", __func__,
              degree);
        pthread_mutex_unlock(&rotation_lock);
        return 0;
    }

    pthread_mutex_unlock(&rotation_lock);

    ret = cirrus_swap_rotate_degree_set(adev, degree);

    pthread_mutex_lock(&rotation_lock);
    if (ret == 0)
        last_written_degree = degree;
    pthread_mutex_unlock(&rotation_lock);

    return ret;
}

int speaker_rotation_set_gsensor(struct audio_device *adev, int gsensor_degree)
{
    bool unchanged;

    if (gsensor_to_cirrus_degree(gsensor_degree) < 0) {
        ALOGE("%s: unexpected gsensor_rotation of %d", __func__,
              gsensor_degree);
        return -EINVAL;
    }

    pthread_mutex_lock(&rotation_lock);
    unchanged = gsensor_degree_valid &&
                cached_gsensor_degree == gsensor_degree;
    if (!unchanged) {
        cached_gsensor_degree = gsensor_degree;
        gsensor_degree_valid = true;
    }
    pthread_mutex_unlock(&rotation_lock);

    if (unchanged)
        ALOGV("%s: gsensor_rotation %d unchanged, re-checking route state",
              __func__, gsensor_degree);

    return speaker_rotation_apply_internal(adev, false);
}

int speaker_rotation_apply(struct audio_device *adev)
{
    return speaker_rotation_apply_internal(adev, true);
}

/*
 * Cirrus speaker-protection calibration hand-off.
 *
 * Stock equivalent: audio_extn_spkr_prot_calib_init() (called from
 * platform_init).  For each of the four CS35L41 amplifiers it reads the
 * factory values from /mnt/vendor/persist/audio/spk_{1..4}_cal_r and
 * spk_{1..4}_ambient (ASCII decimal text, see read_calibration_file())
 * and programs the protection firmware coefficients:
 *
 *   CAL_R        = byte-swapped cal_r          (4-byte array write)
 *   CAL_STATUS   = 0x01000000 (bytes 00 00 00 01, i.e. status "1")
 *   CAL_CHECKSUM = byte-swapped (cal_r + 1)
 *   CAL_AMBIENT  = byte-swapped ambient
 *
 * Byte swapping matches stock: the persist integers are stored as
 * host-order values while the DSP coefficients are big-endian.
 *
 * Per-speaker gates mirror stock: the speaker is skipped when its
 * "SPK{n} DSP1 Firmware" control does not exist (driver/firmware not
 * loaded -- nothing to calibrate yet).  Unlike stock, all four CAL_*
 * controls are resolved before anything is written and a missing one
 * is retried (stock only retried CAL_R and dereferenced the others
 * unchecked).  Missing/invalid persist data is logged with ALOGE and
 * that speaker is skipped: no data is ever fabricated, no recalibration
 * is triggered and nothing is written back to persist.
 *
 * Deliberately NOT restored here: the smartpa_cal calibration thread
 * (libcirrusspkrprot, /dev/msm_cirrus_playback) and the
 * spkr_prot_feature_init() library selection based on
 * vendor_enhanced_info.  Whether the stock device actually loads
 * libspkrprot.so or libcirrusspkrprot.so depends on
 * ro.vendor.qti.va_aosp/va_odm.support at runtime, which static
 * evidence cannot settle; touching that selection risks starting an
 * unrelated calibration thread.  See audio_extn.c spkr_prot_feature_init().
 */

#define CALIB_RETRY_COUNT 10
#define CALIB_RETRY_DELAY_US (100 * 1000)

/* Stock audio_extn_read_from_file(): file must be 1..32 bytes (32-bit
 * stock: 0 < len < 0x21; 64-bit stock: (len - 1) < 0x20), parsed with
 * strtol(buf, &end, 0); no trailing characters allowed (a trailing
 * newline therefore fails, exactly as on stock: the stock writer emits
 * sprintf() text with no newline), errno must be zero.
 */
static int read_calibration_file(const char *path, uint32_t *out)
{
    char buf[33];
    char *end = NULL;
    long len = -1;
    long value;
    FILE *fp;

    fp = fopen(path, "rb");
    if (!fp) {
        ALOGE("%s: failed to open %s: %s", __func__, path, strerror(errno));
        return -EINVAL;
    }

    if (fseek(fp, 0, SEEK_END) != 0 || (len = ftell(fp)) < 1 || len > 0x20 ||
        ferror(fp)) {
        ALOGE("%s: %s file read error, length %ld", __func__, path, len);
        fclose(fp);
        return -EINVAL;
    }

    rewind(fp);
    memset(buf, 0, sizeof(buf));
    if (!fgets(buf, sizeof(buf), fp)) {
        ALOGE("%s: %s fgets failed", __func__, path);
        fclose(fp);
        return -EINVAL;
    }
    fclose(fp);

    errno = 0;
    value = strtol(buf, &end, 0);
    if (value < INT32_MIN || value > INT32_MAX) {
        /* fp is already closed above, as in stock after fgets(). */
        ALOGE("%s: %s parse failure (value %ld outside int32 range)",
              __func__, path, value);
        return -EINVAL;
    }
    if (errno != 0 || end == buf || *end != '\0') {
        ALOGE("%s: %s parse failure (strtol errno %d, trailing '%s')",
              __func__, path, errno, end ? end : "(null)");
        return -EINVAL;
    }

    ALOGI("%s: '%s': %s, strtol(): %lx", __func__, path, buf, value);
    *out = (uint32_t)value;
    return 0;
}

static uint32_t calib_bswap32(uint32_t value)
{
    return ((value & 0xff000000u) >> 24) | ((value & 0x00ff0000u) >> 8) |
           ((value & 0x0000ff00u) << 8) | ((value & 0x000000ffu) << 24);
}

/* Write one 4-byte calibration coefficient.  The control must already
 * be resolved by the caller.  @host_word is passed to
 * mixer_ctl_set_array() by address exactly like stock, i.e. its
 * little-endian memory bytes are sent (so a byte-swapped word sends the
 * big-endian representation of the original value). */
static int write_calibration_value(struct mixer_ctl *ctl, const char *ctl_name,
                                   uint32_t host_word)
{
    unsigned char *bytes = (unsigned char *)&host_word;

    if (mixer_ctl_set_array(ctl, &host_word, 4) < 0) {
        ALOGE("%s: failed to set calibration via '%s'", __func__, ctl_name);
        return -EIO;
    }
    ALOGI("%s: '%s' <= %02x %02x %02x %02x", __func__, ctl_name,
          bytes[0], bytes[1], bytes[2], bytes[3]);
    return 0;
}

/* Program CAL_R/CAL_STATUS/CAL_CHECKSUM/CAL_AMBIENT for one speaker on
 * the given mixer handle.  Returns 0 on success, -ENOENT when a control
 * is missing (caller may retry with a fresh mixer), -EIO on write error.
 */
static int write_speaker_calibration(struct mixer *mixer, int spk,
                                     uint32_t cal_r, uint32_t ambient)
{
    static const char *const suffixes[] = {
        "CAL_R", "CAL_STATUS", "CAL_CHECKSUM", "CAL_AMBIENT",
    };
    /* CAL_STATUS is written as the raw host-order word 0x01000000
     * (sent bytes 00 00 00 01); the others are byte-swapped values.
     * Values below are the exact 32-bit host words the stock code
     * passes to mixer_ctl_set_array(). */
    uint32_t words[4];
    struct mixer_ctl *ctls[4];
    char hit_names[4][64];
    size_t i;

    words[0] = calib_bswap32(cal_r);
    words[1] = 0x01000000u;
    words[2] = calib_bswap32(cal_r + 1);
    words[3] = calib_bswap32(ambient);

    for (i = 0; i < 4; i++) {
        ctls[i] = find_spk_ctl(mixer, spk, suffixes[i],
                               hit_names[i], sizeof(hit_names[i]));
        if (!ctls[i]) {
            ALOGW("%s: SPK%d %s control not found", __func__, spk, suffixes[i]);
            return -ENOENT;
        }
        ALOGI("%s: SPK%d calibration control '%s' resolved as '%s'",
              __func__, spk, suffixes[i], hit_names[i]);
    }

    for (i = 0; i < 4; i++) {
        int ret = write_calibration_value(ctls[i], hit_names[i], words[i]);

        if (ret < 0)
            return ret;
    }
    return 0;
}

int speaker_rotation_calib_init(struct audio_device *adev)
{
    int calibrated = 0;
    int spk;

    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        char fw_ctl_name[32];
        char path[64];
        uint32_t cal_r = 0;
        uint32_t ambient = 0;
        int ret;
        int attempt;
        bool done = false;

        snprintf(fw_ctl_name, sizeof(fw_ctl_name), "SPK%d DSP1 Firmware", spk);
        if (!mixer_get_ctl_by_name(adev->mixer, fw_ctl_name)) {
            ALOGI("%s: SPK%d: '%s' control not found, skipping calibration",
                  __func__, spk, fw_ctl_name);
            continue;
        }

        snprintf(path, sizeof(path), "/mnt/vendor/persist/audio/spk_%d_cal_r",
                 spk);
        ret = read_calibration_file(path, &cal_r);
        if (ret < 0) {
            ALOGE("%s: SPK%d: no usable calibration data in %s, skipping "
                  "speaker (no recalibration triggered)", __func__, spk, path);
            continue;
        }

        snprintf(path, sizeof(path), "/mnt/vendor/persist/audio/spk_%d_ambient",
                 spk);
        ret = read_calibration_file(path, &ambient);
        if (ret < 0) {
            ALOGE("%s: SPK%d: no usable ambient data in %s, skipping speaker",
                  __func__, spk, path);
            continue;
        }

        if (cal_r == 0xffffffffu) {
            /* cal_r + 1 (the CAL_CHECKSUM input) would wrap; stock
             * treats the carry case as a load failure. */
            ALOGE("%s: SPK%d: cal_r 0xffffffff is invalid, skipping speaker",
                  __func__, spk);
            continue;
        }

        for (attempt = 0; attempt < CALIB_RETRY_COUNT && !done; attempt++) {
            struct mixer *mixer = adev->mixer;
            bool local_mixer = false;

            if (attempt > 0) {
                usleep(CALIB_RETRY_DELAY_US);
                mixer = mixer_open(adev->snd_card);
                if (!mixer) {
                    ALOGW("%s: SPK%d: mixer_open(%d) failed, retry %d",
                          __func__, spk, adev->snd_card, attempt);
                    continue;
                }
                local_mixer = true;
            }

            ret = write_speaker_calibration(mixer, spk, cal_r, ambient);
            if (local_mixer)
                mixer_close(mixer);

            if (ret == 0) {
                done = true;
            } else if (ret != -ENOENT) {
                break;
            }
        }

        if (!done) {
            ALOGE("%s: SPK%d: failed to load speaker calibration (ret %d)",
                  __func__, spk, ret);
            continue;
        }

        calibrated++;
        ALOGI("%s: SPK%d calibration loaded (ambient %u)", __func__, spk,
              ambient);
    }

    ALOGI("%s: Cirrus speaker calibration loaded for %d/%d speakers",
          __func__, calibrated, SPEAKER_ROTATION_NUM_SPK);
    return calibrated;
}
