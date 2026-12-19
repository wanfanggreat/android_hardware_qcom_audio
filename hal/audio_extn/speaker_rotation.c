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
