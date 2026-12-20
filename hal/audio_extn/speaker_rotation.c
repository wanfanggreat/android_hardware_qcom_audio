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
#include <time.h>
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

/* Async calibration worker entry point (defined below); kicked from
 * platform_init and lazily from the rotation-apply paths once the DSP
 * gate passes.  Never blocks the caller. */
static void speaker_rotation_calib_kick(struct audio_device *adev);
/* R4.6 P3: bounded calib-preload kick, issued from the DSP debug
 * apply point (before the route init that powers the firmware
 * preload up).  No-op unless the effective calib_preload switch
 * is on (wired to the experiment props in a later change). */
static void speaker_rotation_calib_preload_kick(struct audio_device *adev);
static void cirrus_stream_type_apply(struct audio_device *adev);
/* Calibration-instance tracking (defined with the calibration state
 * below): the boot-flip tracker fed by every existing gate read of
 * "SPKn DSP Booted", the by-card worker kick, the DONE-invalidation
 * checkpoint helper, and the raw CSPL_STATE coeff reader. */
static void calib_kick_for_card(int snd_card, bool force);
static void calib_note_booted(int spk, int booted);
static int calib_invalidate_stale_done(struct audio_device *adev);
static int spk_cspl_state_read(struct mixer *mixer, int spk, uint32_t *out);
static bool dsp_path_is_active_dsp(void);

/*
 * DSP-protection-firmware gate (problem 2), full DSP-path form.
 *
 * CH_BAL and the CAL_* coefficients only have an effect while the
 * protection firmware actually runs on DSP1.  In the current LOS24
 * configuration the speaker paths use PCM Source=ASP (DSP1 never powers
 * up), so writing them is futile and the old code spammed ALOGE for the
 * missing controls on every event.
 *
 * Criterion: all three per-speaker conditions, read on the given mixer
 * handle:
 *   "SPKn PCM Source"    == "DSP"        (enum string; not "ASP")
 *   "SPKn DSP Booted"    == 1            (cs35l41_halo_booted_get, 0/1)
 *   "SPKn DSP1 Firmware" == "protection" (enum string)
 * CSPL_STATE is still deliberately not required: it is a 4-byte DSP1X
 * coefficient only meaningful once the firmware is already running.
 * These three are static kernel controls (not created by parsing the
 * firmware), so the adev->mixer snapshot is sufficient for the CH_BAL
 * gate; the calibration worker additionally re-checks on its own fresh
 * mixer handle before every write.  A missing control or a failed read
 * counts as "not satisfied", never as an error worth retrying here.
 * CH_BAL requires all three conditions on all four amps (preserving
 * the existing all-or-nothing atomicity); calibration is gated per
 * speaker.  Gate failure on a hot path only defers to the next
 * route/start/rotation event: cached degree and last_written_degree
 * stay untouched, and no sleep or retry waiting is added anywhere.
 */
/* Raw "SPKn DSP Booted" read: 1/0 when the control resolves, -1
 * when missing/out of range (unknown; never treated as a flip).
 * Every successful read is also fed to calib_note_booted(), so the
 * DONE-instance generation tracking piggybacks on the existing gate
 * reads (CH_BAL, calibration worker, DSP test gate) with no new
 * thread and no extra mixer traffic. */
static int spk_dsp_booted_raw(struct mixer *mixer, int spk)
{
    char name[32];
    struct mixer_ctl *ctl;
    int value;

    if (!mixer)
        return -1;
    snprintf(name, sizeof(name), "SPK%d DSP Booted", spk);
    ctl = mixer_get_ctl_by_name(mixer, name);
    if (!ctl)
        return -1;
    value = mixer_ctl_get_value(ctl, 0);
    if (value == 1)
        return 1;
    if (value == 0)
        return 0;
    return -1;
}

static bool spk_dsp_booted(struct mixer *mixer, int spk)
{
    int booted = spk_dsp_booted_raw(mixer, spk);

    if (booted >= 0)
        calib_note_booted(spk, booted);
    return booted == 1;
}

/* Read the currently selected enum item of "SPK{spk} <suffix>" and
 * string-compare it with @expected.  Uses the tree's existing tinyalsa
 * pattern (mixer_ctl_get_value() for the selected id plus
 * mixer_ctl_get_enum_string(), as in platform_get_mixer_control() and
 * usb_mixer_print_enum()), with an explicit range check against
 * mixer_ctl_get_num_enums().  Missing control, out-of-range id or a
 * NULL enum string all read as "not satisfied" (return false). */
static bool spk_ctl_enum_is(struct mixer *mixer, int spk,
                            const char *ctl_suffix, const char *expected)
{
    char name[48];
    struct mixer_ctl *ctl;
    const char *selected;
    int id;

    if (!mixer || !ctl_suffix || !expected)
        return false;
    snprintf(name, sizeof(name), "SPK%d %s", spk, ctl_suffix);
    ctl = mixer_get_ctl_by_name(mixer, name);
    if (!ctl)
        return false;
    id = mixer_ctl_get_value(ctl, 0);
    if (id < 0 || (unsigned int)id >= mixer_ctl_get_num_enums(ctl))
        return false;
    selected = mixer_ctl_get_enum_string(ctl, id);
    return selected && strcmp(selected, expected) == 0;
}

/* Selected enum id of "SPK{spk} <suffix>", or -1 when the control is
 * missing or the id is out of range.  Used for the calibration DONE
 * instance snapshot (firmware enumeration identity). */
static int spk_ctl_enum_id(struct mixer *mixer, int spk,
                           const char *ctl_suffix)
{
    char name[48];
    struct mixer_ctl *ctl;
    int id;

    if (!mixer || !ctl_suffix)
        return -1;
    snprintf(name, sizeof(name), "SPK%d %s", spk, ctl_suffix);
    ctl = mixer_get_ctl_by_name(mixer, name);
    if (!ctl)
        return -1;
    id = mixer_ctl_get_value(ctl, 0);
    if (id < 0 || (unsigned int)id >= mixer_ctl_get_num_enums(ctl))
        return -1;
    return id;
}

/* Currently selected enum string of "SPK{spk} <suffix>", or
 * "missing"/"unknown".  Log-only helper for the warmup-timeout
 * snapshot; never used for gating. */
static const char *spk_ctl_current_enum_string(struct mixer *mixer,
                                               int spk,
                                               const char *ctl_suffix)
{
    char name[48];
    struct mixer_ctl *ctl;
    const char *selected;
    int id;

    if (!mixer || !ctl_suffix)
        return "unknown";
    snprintf(name, sizeof(name), "SPK%d %s", spk, ctl_suffix);
    ctl = mixer_get_ctl_by_name(mixer, name);
    if (!ctl)
        return "missing";
    id = mixer_ctl_get_value(ctl, 0);
    if (id < 0 || (unsigned int)id >= mixer_ctl_get_num_enums(ctl))
        return "unknown";
    selected = mixer_ctl_get_enum_string(ctl, id);
    return selected ? selected : "unknown";
}

/* Single integer value of the static control "SPK{spk} <suffix>".
 * Returns 0 on success (*out set), -ENOENT when missing.  Used for
 * the kernel's read-only DSP status controls (DSP Firmware Index,
 * CSPL Mailbox Status, Calibration Pushed). */
static int spk_ctl_int_read(struct mixer *mixer, int spk,
                            const char *ctl_suffix, int *out)
{
    char name[48];
    struct mixer_ctl *ctl;

    if (!mixer || !ctl_suffix || !out)
        return -ENOENT;
    snprintf(name, sizeof(name), "SPK%d %s", spk, ctl_suffix);
    ctl = mixer_get_ctl_by_name(mixer, name);
    if (!ctl)
        return -ENOENT;
    *out = mixer_ctl_get_value(ctl, 0);
    return 0;
}

/* Integer write of the static control "SPK{spk} <suffix>";
 * companion to spk_ctl_int_read() for the R4.5 DSP debug props. */
static int spk_ctl_int_write(struct mixer *mixer, int spk,
                             const char *ctl_suffix, int value)
{
    char name[48];
    struct mixer_ctl *ctl;

    if (!mixer || !ctl_suffix)
        return -EINVAL;
    snprintf(name, sizeof(name), "SPK%d %s", spk, ctl_suffix);
    ctl = mixer_get_ctl_by_name(mixer, name);
    if (!ctl)
        return -ENOENT;
    return mixer_ctl_set_value(ctl, 0, value);
}

/* Full DSP-path readiness for one speaker: DSP PCM source selected,
 * protection firmware booted, and that firmware selected on DSP1.
 * Short-circuits in the listed order so the common ASP case costs a
 * single failed enum comparison. */
static bool spk_dsp_path_ready(struct mixer *mixer, int spk)
{
    return spk_ctl_enum_is(mixer, spk, "PCM Source", "DSP") &&
           spk_dsp_booted(mixer, spk) &&
           spk_ctl_enum_is(mixer, spk, "DSP1 Firmware", "protection");
}

/* All-four readiness for the CH_BAL all-or-nothing write. */
static bool cirrus_all_dsp_path_ready(struct mixer *mixer)
{
    int spk;

    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        if (!spk_dsp_path_ready(mixer, spk))
            return false;
    }
    return true;
}

/*
 * Requested/active speaker-path state machine.
 *
 * dsp_path_requested: cached once by speaker_rotation_init_dsp_path()
 * (the ONLY property_get of persist.vendor.audio.path in this file,
 * called from platform_init before mixer selection): "dsp" -> true,
 * anything else (incl. unset/"asp") -> false.
 * dsp_path_active_dsp: what platform_init ACTUALLY loaded -- set by
 * platform.c after the mixer load outcome is known (DSP only when
 * the DSP file resolved and loaded; ASP on every fallback).  It
 * starts false (ASP) so any runtime query before/during init fails
 * safe to the stock ASP behaviour.
 *
 * Runtime decisions (DSP test gate, CH_BAL ASP skip, calibration
 * worker gate, stream-type apply) read ONLY dsp_path_active_dsp
 * through the helpers below, never the property and never the
 * requested flag, so a requested==DSP + fallback-loaded-ASP boot is
 * indistinguishable at runtime from requested==ASP: zero change.
 */
static pthread_mutex_t dsp_path_lock = PTHREAD_MUTEX_INITIALIZER;
static bool dsp_path_requested = false;
static bool dsp_path_active_dsp = false;
static bool dsp_path_initialized = false;
/* R4.5 DSP debug props (persist.vendor.dsp.*): read once by
 * speaker_rotation_apply_dsp_debug_props() during platform_init
 * (unconditionally -- ASP and DSP requested paths alike -- before
 * audio_route_init applies the Preload switch; R4.7 fix round,
 * see platform.c), pushed to all four amps with readback, never
 * re-read or re-pushed at runtime.  Written only at init;
 * dsp_debug_props_failed fails the DSP gate shut. */
static bool dsp_debug_props_applied = false;
static bool dsp_debug_props_failed = false;
static int dsp_debug_rate_prewrite = 1;
static int dsp_debug_resume_ack_ms = 5;
/* R4.6 P6 effective experiment vector (declared here so the
 * init reset above the apply function can clear it).
 * R4.7 P3: dc_fix/pll_force/virt2_read/mute_gate appended (kernel
 * defaults 0/1/0/1); the defaults/group table below is mirrored by
 * exp/cs35l41-exp.cpp for the stock-HAL path -- keep both in sync.
 * CROSS-REF: exp/cs35l41-exp.cpp comments (Effective /
 * group_vector / compute_effective) point back here; any change to
 * defaults, group columns, prop names (incl. the
 * w1_prewrite/w1 and delta/delta_init aliases) or the
 * defaults < group < present-single precedence MUST be applied in
 * both files. */
struct dsp_debug_effective {
    int w1;
    int calib;
    int delta;
    int none;
    int poll;
    int rate;
    int ack;
    int gate;
    int dc_fix;
    int pll_force;
    int virt2_read;
    int mute_gate;
};

static const struct dsp_debug_effective dsp_debug_defaults = {
    1, 0, 0, 0, 0, 1, 5, 1, 0, 1, 0, 1
};
static struct dsp_debug_effective dsp_debug_effective_vec = {
    1, 0, 0, 0, 0, 1, 5, 1, 0, 1, 0, 1
};
static char dsp_debug_exp_group[16] = "none";

/* R4.6 P3 calib preload effective switch (default off = R4.5
 * behaviour).  Written only by the DSP debug apply at init (under
 * dsp_path_lock); the preload kick reads it through the helper
 * below.  Preload completion is tracked SEPARATELY from the
 * runtime calibration state machine (calib_spk_state / DONE
 * snapshots further below): preload only proves the values landed
 * in the kernel coeff cache before the first CORE_EN sync, and
 * must never set CALIB_DONE, a staging-valid bit, or pending-mask
 * bits -- the existing runtime worker confirmation path remains
 * the only DONE source. */
static bool dsp_debug_calib_preload = false;
/* R4.6 P4 delta-init effective switch (default off = R4.5
 * behaviour: cirrus_stream_type_apply() stays Booted-gated and
 * Delta-only, Switch Enable is deliberately never written).
 * When on, speaker_rotation_apply_cirrus_stream_type() restores
 * the stock two-table write (default Enable=0 reset, then type
 * table Enable=1) from the enable_snd_device hook. */
static bool dsp_debug_delta_init = false;
static bool dsp_debug_is_delta_init(void)
{
    bool v;

    pthread_mutex_lock(&dsp_path_lock);
    v = dsp_debug_delta_init;
    pthread_mutex_unlock(&dsp_path_lock);
    return v;
}
static bool dsp_debug_is_calib_preload(void)
{
    bool v;

    pthread_mutex_lock(&dsp_path_lock);
    v = dsp_debug_calib_preload;
    pthread_mutex_unlock(&dsp_path_lock);
    return v;
}
/* Per-speaker preload completion + the exact values written.
 * Guarded by calib_lock (declared with the calibration state
 * below).  The runtime worker compares its freshly read persist
 * values against these and skips re-writing identical cache
 * values, while still performing its normal DONE bookkeeping. */
static bool calib_preload_done[SPEAKER_ROTATION_NUM_SPK];
static uint32_t calib_preload_cal_r[SPEAKER_ROTATION_NUM_SPK];
static uint32_t calib_preload_ambient[SPEAKER_ROTATION_NUM_SPK];
static bool calib_preload_thread_running = false;
/* Serializes actual CAL_* writes between the preload thread and
 * the runtime calibration worker (both write through
 * write_speaker_calibration()).  Held only around the write call
 * itself, never across sleeps or mixer_open(). */
static pthread_mutex_t calib_write_lock = PTHREAD_MUTEX_INITIALIZER;

static bool dsp_path_is_active_dsp(void)
{
    bool active;

    pthread_mutex_lock(&dsp_path_lock);
    active = dsp_path_active_dsp;
    pthread_mutex_unlock(&dsp_path_lock);
    return active;
}

int speaker_rotation_dsp_path_requested(void)
{
    bool requested;

    pthread_mutex_lock(&dsp_path_lock);
    requested = dsp_path_initialized && dsp_path_requested;
    pthread_mutex_unlock(&dsp_path_lock);
    return requested ? 1 : 0;
}

void speaker_rotation_set_dsp_path_active(int active_dsp)
{
    pthread_mutex_lock(&dsp_path_lock);
    dsp_path_active_dsp = active_dsp != 0;
    pthread_mutex_unlock(&dsp_path_lock);
}

int speaker_rotation_dsp_path_active(struct audio_device *adev)
{
    (void)adev; /* single HAL-global path state; see header */
    return dsp_path_is_active_dsp() ? 1 : 0;
}

/* Rate-limited deferred-apply logging: at most one line per deferred
 * condition until it clears, no matter how often routing events fire
 * while the DSP stays down (ASP) or the controls stay unresolved. */
static pthread_mutex_t dsp_gate_log_lock = PTHREAD_MUTEX_INITIALIZER;
static bool dsp_path_not_ready_logged = false;
static bool ch_bal_miss_logged = false;
static bool ch_bal_write_failed_logged = false;
static bool ch_bal_mixer_open_failed_logged = false;

static void log_dsp_path_not_ready_once(const char *what)
{
    bool already;

    pthread_mutex_lock(&dsp_gate_log_lock);
    already = dsp_path_not_ready_logged;
    dsp_path_not_ready_logged = true;
    pthread_mutex_unlock(&dsp_gate_log_lock);
    if (!already)
        ALOGI("%s: CS35L41 DSP protection path not ready (need SPKn PCM "
              "Source=DSP, SPKn DSP Booted=1 and SPKn DSP1 "
              "Firmware=protection; ASP passthrough?): silently "
              "skipping %s", __func__, what);
}

static void note_dsp_gate_passed(void)
{
    pthread_mutex_lock(&dsp_gate_log_lock);
    dsp_path_not_ready_logged = false;
    pthread_mutex_unlock(&dsp_gate_log_lock);
}

static void log_ch_bal_miss_once(int degree)
{
    bool already;

    pthread_mutex_lock(&dsp_gate_log_lock);
    already = ch_bal_miss_logged;
    ch_bal_miss_logged = true;
    pthread_mutex_unlock(&dsp_gate_log_lock);
    if (!already)
        ALOGW("%s: CH_BAL controls not resolved yet for degree %d; "
              "deferring until the next route/start/rotation event",
              __func__, degree);
}

static void note_ch_bal_written(void)
{
    pthread_mutex_lock(&dsp_gate_log_lock);
    ch_bal_miss_logged = false;
    ch_bal_write_failed_logged = false;
    ch_bal_mixer_open_failed_logged = false;
    pthread_mutex_unlock(&dsp_gate_log_lock);
}

static void log_ch_bal_write_failed_once(int spk)
{
    bool already;

    pthread_mutex_lock(&dsp_gate_log_lock);
    already = ch_bal_write_failed_logged;
    ch_bal_write_failed_logged = true;
    pthread_mutex_unlock(&dsp_gate_log_lock);
    if (!already)
        ALOGE("%s: failed to set CH_BAL on SPK%d (deferring until the "
              "next successful CH_BAL write)", __func__, spk);
}

static void log_ch_bal_mixer_open_failed_once(int snd_card, int degree)
{
    bool already;

    pthread_mutex_lock(&dsp_gate_log_lock);
    already = ch_bal_mixer_open_failed_logged;
    ch_bal_mixer_open_failed_logged = true;
    pthread_mutex_unlock(&dsp_gate_log_lock);
    if (!already)
        ALOGW("%s: mixer_open(%d) failed, deferring CH_BAL degree %d "
              "to the next event", __func__, snd_card, degree);
}

/* CH_BAL lookup cache, guarded by ch_bal_lock.  Two parts:
 *  - per-speaker resolved control names (learned spelling), reused on
 *    any mixer handle so the six-spelling search runs only once;
 *  - one privately held fresh mixer handle (snapshot taken after the
 *    protection firmware created the CH_BAL controls, which the
 *    adev->mixer snapshot from platform_init may predate).
 * Invalidation (explicit): a name-cache entry is dropped when its name
 * stops resolving; the handle cache is dropped (closed) on any write
 * failure, on a control miss against the cached handle, or when the
 * sound-card number changes.  The next apply event then re-resolves
 * from scratch.  adev->mixer itself is never replaced here. */
static pthread_mutex_t ch_bal_lock = PTHREAD_MUTEX_INITIALIZER;
static struct mixer *ch_bal_mixer = NULL;
static int ch_bal_mixer_card = -1;
static char ch_bal_hit_names[SPEAKER_ROTATION_NUM_SPK][64];
static bool ch_bal_hit_valid[SPEAKER_ROTATION_NUM_SPK];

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

/* Resolve "SPK{spk} <infix> CH_BAL" using the cached spelling first.
 * Caller must hold ch_bal_lock. */
static struct mixer_ctl *find_ch_bal_ctl(struct mixer *mixer, int spk)
{
    struct mixer_ctl *ctl = NULL;
    char name[64];

    if (ch_bal_hit_valid[spk - 1]) {
        ctl = mixer_get_ctl_by_name(mixer, ch_bal_hit_names[spk - 1]);
        if (ctl)
            return ctl;
        /* Cached spelling no longer resolves (e.g. firmware reload):
         * forget it and fall through to the full search. */
        ch_bal_hit_valid[spk - 1] = false;
    }

    ctl = find_spk_ctl(mixer, spk, "CH_BAL", name, sizeof(name));
    if (ctl) {
        snprintf(ch_bal_hit_names[spk - 1],
                 sizeof(ch_bal_hit_names[spk - 1]), "%s", name);
        ch_bal_hit_valid[spk - 1] = true;
        ALOGI("%s: SPK%d CH_BAL control resolved as '%s'", __func__,
              spk, name);
    }
    return ctl;
}

/* Drop the privately held fresh mixer handle and all cached spellings.
 * Caller must hold ch_bal_lock. */
static void ch_bal_cache_invalidate_locked(void)
{
    if (ch_bal_mixer)
        mixer_close(ch_bal_mixer);
    ch_bal_mixer = NULL;
    ch_bal_mixer_card = -1;
    memset(ch_bal_hit_valid, 0, sizeof(ch_bal_hit_valid));
}

/* Write the CH_BAL row for @degree to all four speakers on @mixer.
 * All four controls must resolve first; on any miss nothing is written
 * (all-or-nothing atomicity preserved).  Caller must hold ch_bal_lock.
 * Returns 0 on success, -EINVAL for an unexpected degree, -ENOENT if a
 * control is missing, -EIO on a failed mixer write.
 */
static int write_ch_bal_on_mixer(struct mixer *mixer, int degree)
{
    const unsigned char *row = ch_bal_row_for_degree(degree);
    struct mixer_ctl *ctls[SPEAKER_ROTATION_NUM_SPK];
    int spk;

    if (!row) {
        ALOGE("%s: unexpected cirrus degree %d", __func__, degree);
        return -EINVAL;
    }

    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        ctls[spk - 1] = find_ch_bal_ctl(mixer, spk);
        if (!ctls[spk - 1])
            return -ENOENT;
    }

    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        unsigned char buf[4] = { row[spk - 1], 0, 0, 0 };

        if (mixer_ctl_set_array(ctls[spk - 1], buf, 4) < 0) {
            log_ch_bal_write_failed_once(spk);
            return -EIO;
        }
    }

    return 0;
}

/* Stock cirrus_swap_rotate_degree_set(), without its blocking retry.
 *
 * Hot-path contract (callers are adev_set_parameters,
 * platform_get_output_snd_device/select_devices and start_output_stream
 * under adev->lock): zero sleep, zero retry waiting.  One resolution
 * attempt on adev->mixer (or the cached fresh handle); on a control
 * miss against adev->mixer, exactly one immediate fresh mixer_open()
 * attempt with no delay.  Any failure abandons this apply: the caller
 * keeps last_written_degree unchanged, so the next route/start/
 * rotation event naturally retries.  Returns 0 on success, -ENODEV
 * when the full DSP-path gate fails on any speaker (ASP or firmware
 * not selected: silently deferred, cached degree retained), -ENOENT/
 * -EIO for a deferred control/write failure, -EINVAL for a bad degree.
 */
static int cirrus_swap_rotate_degree_set(struct audio_device *adev, int degree)
{
    struct mixer *mixer;
    int ret;

    /* Active-path gate first: with ASP actually loaded (default, or
     * requested==DSP with an ASP fallback) CH_BAL is skipped exactly
     * as the old PCM-Source gate skipped it -- same -ENODEV deferral
     * and same once-only log, zero behaviour change. */
    if (!dsp_path_is_active_dsp()) {
        log_dsp_path_not_ready_once("CH_BAL rotation coefficients");
        return -ENODEV;
    }
    if (!adev->mixer || !cirrus_all_dsp_path_ready(adev->mixer)) {
        log_dsp_path_not_ready_once("CH_BAL rotation coefficients");
        return -ENODEV;
    }
    note_dsp_gate_passed();

    pthread_mutex_lock(&ch_bal_lock);
    /* Sound-card change: close the stale cached handle first instead
     * of merely ignoring it, so it can neither leak nor be silently
     * overwritten at the fresh-handle assignment below. */
    if (ch_bal_mixer && ch_bal_mixer_card != adev->snd_card)
        ch_bal_cache_invalidate_locked();
    mixer = ch_bal_mixer ? ch_bal_mixer : adev->mixer;
    ret = write_ch_bal_on_mixer(mixer, degree);
    if (ret == -ENOENT && mixer == adev->mixer) {
        struct mixer *fresh = mixer_open(adev->snd_card);

        if (fresh) {
            /* ch_bal_mixer is NULL here (a live cached handle would
             * have been selected above, after the card check), but
             * invalidate defensively so no assignment path can ever
             * overwrite an unclosed handle. */
            if (ch_bal_mixer)
                ch_bal_cache_invalidate_locked();
            ch_bal_mixer = fresh;
            ch_bal_mixer_card = adev->snd_card;
            memset(ch_bal_hit_valid, 0, sizeof(ch_bal_hit_valid));
            ret = write_ch_bal_on_mixer(fresh, degree);
            if (ret != 0)
                ch_bal_cache_invalidate_locked();
        } else {
            log_ch_bal_mixer_open_failed_once(adev->snd_card, degree);
        }
    } else if (ret == -ENOENT || ret == -EIO) {
        ch_bal_cache_invalidate_locked();
    }
    pthread_mutex_unlock(&ch_bal_lock);

    if (ret == 0)
        note_ch_bal_written();
    else if (ret == -ENOENT)
        log_ch_bal_miss_once(degree);

    /* DONE-instance checkpoint (no new thread): the gate reads above
     * already fed the Booted-flip tracker; demote any DONE bound to a
     * superseded DSP instance and kick the worker to rewrite it.
     * Runs outside ch_bal_lock (lock order: ch_bal_lock is released
     * first); a no-op in ASP, where we returned above. */
    calib_invalidate_stale_done(adev);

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
    if (ret == 0) {
        pthread_mutex_lock(&rotation_lock);
        last_written_degree = degree;
        pthread_mutex_unlock(&rotation_lock);
        /* Full DSP path is ready: lazily kick the async calibration
         * worker in case its earlier run exited before the path came
         * up.  Non-blocking, no-op if done/running. */
        speaker_rotation_calib_kick(adev);
        return 0;
    }

    if (ret == -ENOENT || ret == -EIO) {
        /* Gate passed (DSP up) but the coefficients could not be
         * applied this time.  last_written_degree deliberately stays
         * unchanged so the next route/start/rotation event retries;
         * the caller is not failed for a deferred mixer write. */
        speaker_rotation_calib_kick(adev);
        return 0;
    }

    /* -ENODEV: full DSP-path gate failed (ASP passthrough or the
     * protection firmware not selected/booted).  Silently defer; a
     * later event once the path is ready applies the cached degree
     * (cached degree and last_written_degree are both retained). */
    return 0;
}

int speaker_rotation_set_gsensor(struct audio_device *adev, int gsensor_degree)
{
    bool unchanged;
    int ret;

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

    ret = speaker_rotation_apply_internal(adev, false);
    cirrus_stream_type_apply(adev);
    return ret;
}

int speaker_rotation_apply(struct audio_device *adev)
{
    int ret = speaker_rotation_apply_internal(adev, true);

    cirrus_stream_type_apply(adev);
    return ret;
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
 * Execution model (problem 3): the stock code ran synchronously inside
 * platform_init with a 10x100ms fresh-mixer retry per speaker, blocking
 * HAL initialisation for up to ~4s.  Here all file reads and mixer
 * writes run on a detached background thread started from
 * platform_init; the calling thread never waits.  Per-speaker DSP
 * gating uses the same full DSP-path criterion as CH_BAL (see
 * spk_dsp_path_ready(): PCM Source=DSP, DSP Booted=1, DSP1
 * Firmware=protection), applied to that speaker only, since
 * calibration coefficients are per-amplifier.  The worker's first act
 * for a pending speaker is a single gate check on a fresh mixer: if
 * the path is not ready (ASP passthrough etc.) the speaker is put back
 * to PENDING and this run exits for that speaker immediately - no
 * sleep, no polling loop, no file reads.  Only after the gate passes
 * is the stock 10x100ms budget used, inside the worker, for the
 * remaining transient races (fresh mixer_open / CAL_* controls not
 * yet created by a just-booted firmware).  A later DSP-ready event
 * (route/start/rotation apply, see speaker_rotation_apply_internal())
 * lazily kicks the worker again for the still-pending speakers; there
 * is no resident polling thread, no unbounded retry and no periodic
 * timer anywhere.
 *
 * Per-speaker state classification (the transitions are annotated at
 * each site in speaker_calib_thread()):
 *   PENDING -> DONE:     all four CAL_* controls written, bound to a
 *                        DSP-instance snapshot (see the DONE-binding
 *                        comment at calib_capture_snapshot()).
 *   DONE -> PENDING:     the instance snapshot went stale at an
 *                        existing gate checkpoint (boot-generation
 *                        flip 1->0->1, firmware index/enum change,
 *                        or CSPL leaving RUNNING: firmware reload /
 *                        shared reset / stop-boot recovery).  The
 *                        worker then rewrites the real calibration;
 *                        nothing is written to persist and no
 *                        recalibration is triggered.
 *   PENDING -> PENDING:  transient/not-ready - DSP path gate fails,
 *                        calibration file temporarily unavailable
 *                        (fopen fails, empty file, short read),
 *                        CAL_* controls not yet created (firmware not
 *                        loaded), or a CAL_* write fails with -EIO
 *                        (transient, e.g. the DSP path collapsing
 *                        mid-write).  Retried only when a later
 *                        existing event kicks the worker again.
 *   PENDING -> GAVE_UP:  confirmed bad data (content present but
 *                        malformed or numerically invalid: length
 *                        >32, strtol trailing characters / no digits /
 *                        range error, value outside int32,
 *                        0xffffffff sentinel).  Re-reading
 *                        the same persist files cannot succeed, so
 *                        these speakers are not retried until HAL
 *                        restart, exactly as stock read them once.
 * Missing/invalid persist data is logged and that speaker is skipped:
 * no data is ever fabricated or defaulted, no recalibration is
 * triggered and nothing is written back to persist.  All four CAL_*
 * controls are resolved before anything is written for a speaker
 * (stock only retried CAL_R and dereferenced the others unchecked).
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

/* Stock audio_extn_read_from_file(): file must be 1..32 bytes (32-bit
 * stock: 0 < len < 0x21; 64-bit stock: (len - 1) < 0x20), parsed with
 * strtol(buf, &end, 0); no trailing characters allowed (a trailing
 * newline therefore fails, exactly as on stock: the stock writer emits
 * sprintf() text with no newline), errno must be zero.  Values outside
 * the int32 range are rejected: the stock primary runtime is 32-bit,
 * whose strtol() range-fails such input, and truncating it on LP64
 * would fabricate a different coefficient.
 *
 * Return classification for the caller (see the state table above):
 *   0       parsed successfully;
 *   -EAGAIN temporarily unavailable (fopen fails for any reason -
 *           ENOENT/EACCES/...; empty file, presumably still being
 *           created; seek/read failure) - keep CALIB_PENDING;
 *   -EINVAL confirmed format/numeric error with content present
 *           (length >32, strtol trailing/no digits/range error, value
 *           outside int32) - CALIB_GAVE_UP.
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
        /* Temporarily unavailable (not created yet, EACCES while the
         * persist mount settles, ...): not a format error, the caller
         * keeps the speaker CALIB_PENDING for the next kick. */
        ALOGW("%s: failed to open %s: %s (temporarily unavailable)",
              __func__, path, strerror(errno));
        return -EAGAIN;
    }

    if (fseek(fp, 0, SEEK_END) != 0 || (len = ftell(fp)) < 0 || ferror(fp)) {
        ALOGW("%s: %s file read error, length %ld (temporarily "
              "unavailable)", __func__, path, len);
        fclose(fp);
        return -EAGAIN;
    }
    if (len == 0) {
        /* Empty file: the writer may still be creating it.  Treat as
         * temporarily unavailable, not as confirmed bad data. */
        ALOGW("%s: %s file is empty (temporarily unavailable)",
              __func__, path);
        fclose(fp);
        return -EAGAIN;
    }
    if (len > 0x20) {
        ALOGE("%s: %s file read error, length %ld", __func__, path, len);
        fclose(fp);
        return -EINVAL;
    }

    rewind(fp);
    memset(buf, 0, sizeof(buf));
    if (!fgets(buf, sizeof(buf), fp)) {
        /* The file shrank or errored between sizing and reading:
         * transient, keep pending rather than condemning the data. */
        ALOGW("%s: %s fgets failed (temporarily unavailable)", __func__,
              path);
        fclose(fp);
        return -EAGAIN;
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
 * the given mixer handle.  All four controls are resolved before any
 * write.  Returns 0 on success, -ENOENT when a control is missing
 * (not yet created by the firmware: the caller retries only inside
 * its bounded budget and otherwise keeps CALIB_PENDING; this is never
 * counted as a data-format error), -EIO on write error (transient,
 * e.g. the DSP path collapsing mid-write: the caller keeps
 * CALIB_PENDING and retries on the next kick, never GAVE_UP). */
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

/* Background calibration worker.  The stock polling budget (10 tries,
 * 100ms apart, fresh mixer each try) is retained here, off every
 * caller thread.  Only the sound-card number is passed in (by value on
 * the heap): the worker never dereferences adev, so HAL teardown
 * racing the worker cannot dangle. */
#define CALIB_POLL_ATTEMPTS 10
#define CALIB_POLL_DELAY_US (100 * 1000)

enum calib_spk_state {
    CALIB_PENDING = 0,
    CALIB_DONE,
    CALIB_GAVE_UP,
};

static pthread_mutex_t calib_lock = PTHREAD_MUTEX_INITIALIZER;
static int calib_spk_state[SPEAKER_ROTATION_NUM_SPK];
static bool calib_thread_running = false;
/* Set when a force kick arrives while a worker run is in progress;
 * the running worker honours it at exit (rerun if anything is still
 * pending) so a mid-run DONE->PENDING demotion is never lost.
 * Coalescible (non-force) kicks do not set this; they are retried
 * by the rate limiter in calib_kick_for_card() instead. */
static bool calib_kick_again = false;
/* Last gate-blocked worker finish, for coalescing the per-buffer
 * non-force kicks from speaker_rotation_dsp_test_ready(): while
 * the DSP path is not ready the worker returns at the gate check
 * (before any file read) and every such run is identical, so
 * suppress non-force spawns for a short window when nothing
 * changed.  Guarded by calib_lock. */
#define CALIB_KICK_MIN_INTERVAL_MS 250
static int64_t calib_last_gate_blocked_ns;
static int calib_last_gate_blocked_mask;
static unsigned int
    calib_last_gate_blocked_boot_gen[SPEAKER_ROTATION_NUM_SPK];
static int64_t calib_now_ns(void); /* defined above calib_kick_for_card */

struct calib_thread_arg {
    int snd_card;
};

static void calib_set_spk_state(int spk, int state)
{
    pthread_mutex_lock(&calib_lock);
    calib_spk_state[spk - 1] = state;
    pthread_mutex_unlock(&calib_lock);
}

static int calib_get_spk_state(int spk)
{
    int state;

    pthread_mutex_lock(&calib_lock);
    state = calib_spk_state[spk - 1];
    pthread_mutex_unlock(&calib_lock);
    return state;
}

/*
 * DONE <-> DSP-instance binding.
 *
 * CALIB_DONE alone is not trusted across a DSP power cycle: the
 * coefficients live in the running firmware instance, so a shared-
 * reset pulse, a firmware reload, or a stop/boot cycle silently
 * discards them while the HAL state still says DONE.  Every DONE
 * therefore stores a snapshot of the instance it was written to:
 * the boot generation (below), DSP Booted, the firmware identity
 * (kernel "DSP Firmware Index" plus the "DSP1 Firmware" enum id),
 * CSPL state (coeff CSPL_STATE and the kernel "CSPL Mailbox
 * Status"), and -- for reference only -- the kernel's read-only
 * "SPKn Calibration Pushed" flag.  A later snapshot that disagrees
 * on any instance-identity field demotes DONE -> PENDING and the
 * worker rewrites the real calibration.  Unknown (-1 / invalid)
 * fields are wildcards: a missing control never demotes by itself.
 *
 * Boot generation: calib_last_booted tracks the last definite
 * Booted value observed at any existing gate read (spk_dsp_booted()
 * feeds calib_note_booted()); an observed 0 -> 1 transition bumps
 * the generation.  This catches 1->0->1 shared-reset flips and
 * stop-then-boot recoveries whenever any checkpoint ran while the
 * DSP was down, with no new thread and no polling added.
 * speaker_rotation_init_dsp_path() also resets all of this on HAL
 * (re-)init, as the process-static state requires.
 *
 * "Calibration Pushed" is deliberately NOT an identity field and
 * never a stale trigger: the kernel sets it (sticky) only when a
 * value staged through the legacy "DSP Set CAL_*" controls was
 * pushed by wm_halo_apply_calibration() at power-up, and it is
 * never cleared.  HAL direct coeff writes bypass that staging and
 * remain the final values (the kernel applies any staged push
 * BEFORE syncing the HAL coeff cache), so pushed==1 with an
 * unchanged instance snapshot simply means "already pushed, do not
 * rewrite identical values" (state stays DONE), while pushed==1
 * with a changed snapshot still rewrites through the full real
 * calibration path.  It is logged at demotion time for evidence.
 */
struct calib_dsp_snapshot {
    bool valid;                 /* Booted==1 observed at capture */
    unsigned int boot_generation;
    int booted;                 /* 1/0, -1 unknown */
    int fw_index;               /* -1 unknown */
    int fw_enum_id;             /* -1 unknown */
    int cspl_mailbox;           /* 0..3 known states, 255/-1 unknown */
    uint32_t cspl_coeff;        /* valid only when cspl_coeff_valid */
    bool cspl_coeff_valid;
    int cal_pushed;             /* -1 unknown; reference only */
    /* Log/fingerprint only; deliberately NOT part of the stale-DONE
     * judgement in calib_snapshot_stale_for(). */
    int pcm_source_id;          /* -1 unknown */
    int state_booted;           /* DSP State Booted, -1 unknown */
    int state_running;          /* DSP State Running, -1 unknown */
};

static struct calib_dsp_snapshot
    calib_done_snapshot[SPEAKER_ROTATION_NUM_SPK];
static int calib_last_booted[SPEAKER_ROTATION_NUM_SPK] = { -1, -1, -1, -1 };
static unsigned int calib_boot_generation[SPEAKER_ROTATION_NUM_SPK];

static void calib_note_booted(int spk, int booted)
{
    if (spk < 1 || spk > SPEAKER_ROTATION_NUM_SPK || booted < 0)
        return;
    pthread_mutex_lock(&calib_lock);
    if (booted == 0) {
        calib_last_booted[spk - 1] = 0;
    } else {
        if (calib_last_booted[spk - 1] == 0)
            calib_boot_generation[spk - 1]++;
        calib_last_booted[spk - 1] = 1;
    }
    pthread_mutex_unlock(&calib_lock);
}

static void calib_capture_snapshot(struct mixer *mixer, int spk,
                                   struct calib_dsp_snapshot *snap)
{
    uint32_t cspl_coeff;

    memset(snap, 0, sizeof(*snap));
    snap->booted = -1;
    snap->fw_index = -1;
    snap->fw_enum_id = -1;
    snap->cspl_mailbox = -1;
    snap->cal_pushed = -1;
    snap->pcm_source_id = -1;
    snap->state_booted = -1;
    snap->state_running = -1;
    if (!mixer)
        return;

    snap->booted = spk_dsp_booted_raw(mixer, spk);
    if (snap->booted >= 0)
        calib_note_booted(spk, snap->booted);
    spk_ctl_int_read(mixer, spk, "DSP Firmware Index", &snap->fw_index);
    snap->fw_enum_id = spk_ctl_enum_id(mixer, spk, "DSP1 Firmware");
    spk_ctl_int_read(mixer, spk, "CSPL Mailbox Status",
                     &snap->cspl_mailbox);
    /* Tinymix name check (kernel cs35l41.c SOC_SINGLE_EXT
     * "Calibration Pushed", per-amp prefix SPKn): read-only. */
    spk_ctl_int_read(mixer, spk, "Calibration Pushed", &snap->cal_pushed);
    snap->pcm_source_id = spk_ctl_enum_id(mixer, spk, "PCM Source");
    spk_ctl_int_read(mixer, spk, "DSP State Booted", &snap->state_booted);
    spk_ctl_int_read(mixer, spk, "DSP State Running",
                     &snap->state_running);
    if (spk_cspl_state_read(mixer, spk, &cspl_coeff) == 0) {
        snap->cspl_coeff = cspl_coeff;
        snap->cspl_coeff_valid = true;
    }

    pthread_mutex_lock(&calib_lock);
    snap->boot_generation = calib_boot_generation[spk - 1];
    pthread_mutex_unlock(&calib_lock);
    snap->valid = snap->booted == 1;
}

/* True when @cur does not belong to the instance the DONE snapshot
 * was taken on.  Only called for DONE speakers; a DONE without a
 * valid snapshot (captured across a flap) counts as stale so the
 * rewrite re-captures against a quiescent instance. */
static bool calib_snapshot_stale_for(int spk,
                                     const struct calib_dsp_snapshot *cur,
                                     struct calib_dsp_snapshot *done_copy)
{
    struct calib_dsp_snapshot done;
    bool stale = false;

    pthread_mutex_lock(&calib_lock);
    if (calib_spk_state[spk - 1] != CALIB_DONE) {
        pthread_mutex_unlock(&calib_lock);
        return false;
    }
    done = calib_done_snapshot[spk - 1];
    pthread_mutex_unlock(&calib_lock);
    if (done_copy)
        *done_copy = done;

    if (!done.valid)
        stale = true;
    else if (cur->boot_generation != done.boot_generation)
        stale = true;
    else if (cur->booted == 0)
        stale = true; /* snapshot was taken Booted==1; now down */
    else if (cur->fw_index >= 0 && done.fw_index >= 0 &&
             cur->fw_index != done.fw_index)
        stale = true;
    else if (cur->fw_enum_id >= 0 && done.fw_enum_id >= 0 &&
             cur->fw_enum_id != done.fw_enum_id)
        stale = true;
    else if (done.cspl_mailbox == 0 && cur->cspl_mailbox >= 1 &&
             cur->cspl_mailbox <= 3)
        stale = true;
    else if (done.cspl_coeff_valid && cur->cspl_coeff_valid &&
             done.cspl_coeff == 0 && cur->cspl_coeff != 0)
        stale = true;
    /* cal_pushed intentionally excluded: reference only (above). */
    return stale;
}

/* Demote one DONE speaker whose instance went stale.  Returns true
 * when this call flipped DONE -> PENDING. */
static bool calib_flip_done_if_stale(int spk,
                                     const struct calib_dsp_snapshot *cur)
{
    struct calib_dsp_snapshot done;
    bool flipped = false;

    if (!calib_snapshot_stale_for(spk, cur, &done))
        return false;

    pthread_mutex_lock(&calib_lock);
    if (calib_spk_state[spk - 1] == CALIB_DONE) {
        calib_spk_state[spk - 1] = CALIB_PENDING;
        flipped = true;
    }
    pthread_mutex_unlock(&calib_lock);
    if (!flipped)
        return false;

    ALOGW("%s: SPK%d calibration DONE bound to a superseded DSP "
          "instance (gen %u->%u, Booted %d->%d, FwIndex %d->%d, "
          "FwEnum %d->%d, CSPL mailbox %d->%d, CSPL coeff valid %d/%u"
          "->%d/%u, Calibration Pushed %d->%d, snap valid %d): "
          "DONE->PENDING, rewriting real calibration",
          __func__, spk, done.boot_generation, cur->boot_generation,
          done.booted, cur->booted, done.fw_index, cur->fw_index,
          done.fw_enum_id, cur->fw_enum_id, done.cspl_mailbox,
          cur->cspl_mailbox, done.cspl_coeff_valid ? 1 : 0,
          done.cspl_coeff, cur->cspl_coeff_valid ? 1 : 0,
          cur->cspl_coeff, done.cal_pushed, cur->cal_pushed,
          done.valid ? 1 : 0);
    return true;
}

/* Existing-checkpoint invalidation sweep (CH_BAL gate pass, DSP
 * test gate): capture the current instance per DONE speaker on
 * adev->mixer (static controls; the CSPL coeff is a wildcard when
 * the adev snapshot predates it) and demote stale DONEs, then kick
 * the worker.  ASP-active is a no-op.  Returns demotion count. */
static int calib_invalidate_stale_done(struct audio_device *adev)
{
    int flipped = 0;
    int spk;

    if (!adev || !dsp_path_is_active_dsp())
        return 0;
    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        struct calib_dsp_snapshot cur;

        if (calib_get_spk_state(spk) != CALIB_DONE)
            continue;
        calib_capture_snapshot(adev->mixer, spk, &cur);
        if (calib_flip_done_if_stale(spk, &cur))
            flipped++;
    }
    if (flipped) {
        ALOGW("%s: %d speaker(s) demoted DONE->PENDING (superseded "
              "DSP instance); kicking calibration rewrite",
              __func__, flipped);
        speaker_rotation_calib_kick(adev);
    }
    return flipped;
}

static void calib_set_done_snapshot(int spk,
                                    const struct calib_dsp_snapshot *snap)
{
    pthread_mutex_lock(&calib_lock);
    calib_spk_state[spk - 1] = CALIB_DONE;
    calib_done_snapshot[spk - 1] = *snap;
    pthread_mutex_unlock(&calib_lock);
}

static void *speaker_calib_thread(void *arg)
{
    struct calib_thread_arg *targ = (struct calib_thread_arg *)arg;
    int snd_card = targ->snd_card;
    int calibrated = 0;
    bool gate_blocked_any = false;
    int spk;

    free(targ);

    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        char path[64];
        uint32_t cal_r = 0;
        uint32_t ambient = 0;
        int ret;
        int attempt;
        bool done = false;
        bool write_eio = false;
        bool ctl_not_created = false;
        struct calib_dsp_snapshot done_snap;
        bool have_done_snap = false;

        ret = calib_get_spk_state(spk);
        if (ret == CALIB_DONE) {
            /* DONE-instance recheck (existing worker checkpoint, no
             * new thread): capture the current instance on a fresh
             * mixer and demote if it supersedes the DONE snapshot
             * -- firmware reload, Booted 1->0->1 shared-reset flip,
             * or stop/boot recovery.  Unchanged instance (incl.
             * kernel Calibration Pushed==1) keeps DONE with no
             * rewrite of identical values; a changed instance falls
             * through and is rewritten below in this same run,
             * regardless of Calibration Pushed. */
            struct mixer *fresh = mixer_open(snd_card);

            if (fresh) {
                struct calib_dsp_snapshot cur;

                calib_capture_snapshot(fresh, spk, &cur);
                mixer_close(fresh);
                if (calib_flip_done_if_stale(spk, &cur))
                    ret = CALIB_PENDING;
            } else {
                ALOGW("%s: SPK%d: mixer_open(%d) failed at DONE "
                      "instance recheck; keeping DONE for this run, "
                      "next kick retries", __func__, spk, snd_card);
            }
        }
        if (ret != CALIB_PENDING)
            continue;

        /* Gate-first check: a single full-DSP-path check for this
         * speaker on a fresh mixer, before any file read or write
         * attempt.  If the path is not ready (ASP passthrough, DSP not
         * booted, or protection firmware not selected) the speaker
         * goes back to CALIB_PENDING and this run exits for it right
         * here: no sleep, no polling loop.  A later DSP-ready event
         * kicks a new worker run. */
        {
            struct mixer *gate_mixer = mixer_open(snd_card);

            if (!gate_mixer) {
                ALOGW("%s: SPK%d: mixer_open(%d) failed at DSP gate "
                      "check; speaker stays pending", __func__, spk,
                      snd_card);
                calib_set_spk_state(spk, CALIB_PENDING);
                continue;
            }
            if (!spk_dsp_path_ready(gate_mixer, spk)) {
                mixer_close(gate_mixer);
                log_dsp_path_not_ready_once("speaker calibration");
                calib_set_spk_state(spk, CALIB_PENDING);
                gate_blocked_any = true;
                continue;
            }
            {
                int pushed = -1;

                /* Kernel "SPKn Calibration Pushed" read as a
                 * reference before the real write path.  Kernel
                 * staging only ever pushes values written through
                 * the legacy "DSP Set CAL_*" controls
                 * (wm_halo_apply_calibration at power-up, applied
                 * BEFORE the coeff cache sync), so a HAL direct
                 * coeff write below remains the final value and
                 * the existing order semantic is unchanged.  The
                 * flag never skips the file read/write validation
                 * here: pending speakers always run the full real
                 * calibration path. */
                if (spk_ctl_int_read(gate_mixer, spk,
                                     "Calibration Pushed",
                                     &pushed) == 0)
                    ALOGI("%s: SPK%d: kernel Calibration Pushed=%d "
                          "(reference only; HAL coeff calibration "
                          "path still runs)", __func__, spk, pushed);
            }
            mixer_close(gate_mixer);
            note_dsp_gate_passed();
        }

        snprintf(path, sizeof(path), "/mnt/vendor/persist/audio/spk_%d_cal_r",
                 spk);
        ret = read_calibration_file(path, &cal_r);
        if (ret == -EAGAIN) {
            /* PENDING -> PENDING: file temporarily unavailable; a
             * later kick re-reads it.  No data is fabricated. */
            ALOGW("%s: SPK%d: calibration data in %s temporarily "
                  "unavailable; speaker stays pending (no "
                  "recalibration triggered)", __func__, spk, path);
            calib_set_spk_state(spk, CALIB_PENDING);
            continue;
        }
        if (ret < 0) {
            /* PENDING -> GAVE_UP: content present but confirmed
             * malformed/numerically invalid. */
            ALOGE("%s: SPK%d: no usable calibration data in %s, skipping "
                  "speaker (no recalibration triggered)", __func__, spk, path);
            calib_set_spk_state(spk, CALIB_GAVE_UP);
            continue;
        }

        snprintf(path, sizeof(path), "/mnt/vendor/persist/audio/spk_%d_ambient",
                 spk);
        ret = read_calibration_file(path, &ambient);
        if (ret == -EAGAIN) {
            /* PENDING -> PENDING: see the cal_r case above. */
            ALOGW("%s: SPK%d: ambient data in %s temporarily "
                  "unavailable; speaker stays pending", __func__, spk,
                  path);
            calib_set_spk_state(spk, CALIB_PENDING);
            continue;
        }
        if (ret < 0) {
            /* PENDING -> GAVE_UP: confirmed bad ambient data. */
            ALOGE("%s: SPK%d: no usable ambient data in %s, skipping speaker",
                  __func__, spk, path);
            calib_set_spk_state(spk, CALIB_GAVE_UP);
            continue;
        }

        if (cal_r == 0xffffffffu || ambient == 0xffffffffu) {
            /* PENDING -> GAVE_UP: 0xffffffff is the uncalibrated
             * sentinel (a parsed -1), i.e. confirmed-invalid data, not
             * a transient.  cal_r + 1 (the CAL_CHECKSUM input) would
             * also wrap; stock aborts via UBSan here.  Skip the
             * speaker before writing anything (no fabricated
             * coefficients). */
            ALOGE("%s: SPK%d: 0xffffffff sentinel is invalid (cal_r %u, "
                  "ambient %u), skipping speaker", __func__, spk, cal_r,
                  ambient);
            calib_set_spk_state(spk, CALIB_GAVE_UP);
            continue;
        }

        /* Bounded stock budget, retained only after the gate passed
         * above: it covers a fresh mixer_open transient and CAL_*
         * controls still being created by a just-booted firmware. */
        for (attempt = 0; attempt < CALIB_POLL_ATTEMPTS && !done &&
             !write_eio; attempt++) {
            struct mixer *mixer;
            bool last_attempt = attempt == CALIB_POLL_ATTEMPTS - 1;

            mixer = mixer_open(snd_card);
            if (!mixer) {
                ALOGW("%s: SPK%d: mixer_open(%d) failed, attempt %d",
                      __func__, spk, snd_card, attempt + 1);
                if (!last_attempt)
                    usleep(CALIB_POLL_DELAY_US);
                continue;
            }

            /* Re-validate the full DSP path for this speaker on this
             * attempt's fresh mixer before any write.  If the path
             * collapsed mid-run (ASP reroute, firmware unload), abort
             * this speaker immediately - no sleep, no further attempts
             * this run; it stays CALIB_PENDING for the next kick. */
            if (!spk_dsp_path_ready(mixer, spk)) {
                mixer_close(mixer);
                log_dsp_path_not_ready_once("speaker calibration");
                gate_blocked_any = true;
                break;
            }

            {
                bool preloaded = false;
                uint32_t pre_cal_r = 0;
                uint32_t pre_ambient = 0;

                pthread_mutex_lock(&calib_lock);
                preloaded = calib_preload_done[spk - 1];
                pre_cal_r = calib_preload_cal_r[spk - 1];
                pre_ambient = calib_preload_ambient[spk - 1];
                pthread_mutex_unlock(&calib_lock);
                if (preloaded && pre_cal_r == cal_r &&
                    pre_ambient == ambient) {
                    /* R4.6 P3: identical values already landed in
                     * the coeff cache before the first CORE_EN
                     * sync (and this runtime gate proves the DSP
                     * path is up, so that sync has happened).
                     * Skip the rewrite; the DONE confirmation
                     * below still runs exactly as before --
                     * preload never sets DONE by itself. */
                    calib_capture_snapshot(mixer, spk, &done_snap);
                    have_done_snap = true;
                    done = true;
                    ALOGI("%s: SPK%d calibration values identical "
                          "to the pre-first-CORE_EN preload "
                          "(cal_r %u, ambient %u); skipping "
                          "rewrite, runtime DONE confirmation "
                          "only", __func__, spk, cal_r, ambient);
                    mixer_close(mixer);
                    break;
                }
            }

            pthread_mutex_lock(&calib_write_lock);
            ret = write_speaker_calibration(mixer, spk, cal_r, ambient);
            pthread_mutex_unlock(&calib_write_lock);
            if (ret == 0) {
                /* Bind DONE to the instance just written to,
                 * captured on this same fresh mixer before close. */
                calib_capture_snapshot(mixer, spk, &done_snap);
                have_done_snap = true;
            }
            mixer_close(mixer);

            if (ret == 0) {
                done = true;
            } else if (ret == -ENOENT) {
                /* A CAL_* control has not been created yet (the
                 * firmware may still be loading): transient, never a
                 * format error.  Retry only inside this bounded
                 * budget; exhausting it leaves the speaker
                 * CALIB_PENDING below. */
                ctl_not_created = true;
                if (!last_attempt)
                    usleep(CALIB_POLL_DELAY_US);
            } else {
                /* -EIO from a CAL_* write: transient (e.g. the DSP
                 * path collapsing between this attempt's gate
                 * re-validation and the write, or a mixer hiccup),
                 * not confirmed bad data.  Stop this run here and
                 * keep CALIB_PENDING below; the next DSP-ready
                 * route/start/rotation kick retries the speaker.
                 * Any already-written controls are simply rewritten
                 * with the same values on that retry. */
                write_eio = true;
            }
        }

        if (done) {
            /* PENDING -> DONE: all four CAL_* controls written,
             * bound to the captured DSP-instance snapshot. */
            if (have_done_snap)
                calib_set_done_snapshot(spk, &done_snap);
            else
                calib_set_spk_state(spk, CALIB_DONE);
            calibrated++;
            if (have_done_snap)
                ALOGI("%s: SPK%d calibration loaded (ambient %u, "
                      "DONE instance gen %u fw-index %d fw-enum %d "
                      "cspl-mailbox %d pushed %d)", __func__, spk,
                      ambient, done_snap.boot_generation,
                      done_snap.fw_index, done_snap.fw_enum_id,
                      done_snap.cspl_mailbox, done_snap.cal_pushed);
            else
                ALOGI("%s: SPK%d calibration loaded (ambient %u)",
                      __func__, spk, ambient);
        } else {
            /* PENDING -> PENDING: gate collapsed mid-run, the CAL_*
             * controls / a fresh mixer were not ready within this
             * run's bounded budget, or a CAL_* write returned -EIO
             * (transient, see above).  None of these is a format
             * error and none permanently gives up: a later DSP-ready
             * apply event lazily kicks a new worker run. */
            if (ctl_not_created)
                ALOGW("%s: SPK%d: CAL_* controls not yet created; "
                      "speaker stays pending, will retry on the next "
                      "kick", __func__, spk);
            if (write_eio)
                ALOGW("%s: SPK%d: calibration write failed transiently "
                      "(ret %d); speaker stays pending, will retry on "
                      "the next kick", __func__, spk, ret);
            calib_set_spk_state(spk, CALIB_PENDING);
        }
    }

    {
        int pending_mask = 0;
        int i;
        bool kick_again = false;

        pthread_mutex_lock(&calib_lock);
        calib_thread_running = false;
        kick_again = calib_kick_again;
        calib_kick_again = false;
        for (i = 0; i < SPEAKER_ROTATION_NUM_SPK; i++) {
            if (calib_spk_state[i] == CALIB_PENDING)
                pending_mask |= 1 << i;
        }
        /* Record a gate-blocked finish so the per-buffer non-force
         * kicks from dsp_test_ready can be coalesced while nothing
         * has changed (see calib_kick_for_card).  Any other outcome
         * clears the record. */
        if (gate_blocked_any && calibrated == 0 && pending_mask != 0) {
            calib_last_gate_blocked_ns = calib_now_ns();
            calib_last_gate_blocked_mask = pending_mask;
            for (i = 0; i < SPEAKER_ROTATION_NUM_SPK; i++) {
                calib_last_gate_blocked_boot_gen[i] =
                    calib_boot_generation[i];
            }
        } else {
            calib_last_gate_blocked_ns = 0;
            calib_last_gate_blocked_mask = 0;
            memset(calib_last_gate_blocked_boot_gen, 0,
                   sizeof(calib_last_gate_blocked_boot_gen));
        }
        pthread_mutex_unlock(&calib_lock);

        ALOGI("%s: calibration worker finished: %d speaker(s) calibrated "
              "this run, still pending mask 0x%x", __func__, calibrated,
              pending_mask);

        /* A kick that arrived mid-run (e.g. a DONE->PENDING demotion
         * for a speaker this run had already passed) must not be
         * dropped: spawn one follow-up run for whatever is still
         * pending.  The flag was consumed above, so this cannot
         * spin: the follow-up only happens once per mid-run kick. */
        if (kick_again && pending_mask != 0) {
            ALOGI("%s: calibration kick arrived during run and "
                  "speakers remain pending (mask 0x%x); rerunning "
                  "worker", __func__, pending_mask);
            calib_kick_for_card(snd_card, true);
        }
    }
    return NULL;
}

static int64_t calib_now_ns(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

/* Start the calibration worker if any speaker is still pending and no
 * worker is running.  Normal return is immediate: callers (platform_
 * init, route/start/rotation applies) never wait for calibration.
 * Gated on the ACTIVE path: with ASP actually loaded the worker never
 * runs (the old code spawned it only for its gate check to fail). */
static void calib_kick_for_card(int snd_card, bool force)
{
    struct calib_thread_arg *arg;
    pthread_t thread;
    bool need = false;
    int i;

    if (!dsp_path_is_active_dsp())
        return;

    pthread_mutex_lock(&calib_lock);
    if (calib_thread_running) {
        /* Force kicks are remembered for the running worker's exit
         * rerun (a mid-run DONE->PENDING demotion must not be
         * lost).  Coalescible (non-force) kicks arriving mid-run
         * are dropped: the rate limiter below re-triggers within
         * one interval once anything has changed. */
        if (force)
            calib_kick_again = true;
        pthread_mutex_unlock(&calib_lock);
        return;
    }
    for (i = 0; i < SPEAKER_ROTATION_NUM_SPK; i++) {
        if (calib_spk_state[i] == CALIB_PENDING)
            need = true;
    }
    if (need && !force && calib_last_gate_blocked_ns != 0) {
        /* Coalesce the per-buffer warmup kicks: after a run that
         * ended gate-blocked with nothing calibrated, identical
         * retries within the interval cannot make progress.  Any
         * state change (pending mask or a DSP boot generation
         * bump, fed by every existing gate read) re-arms
         * immediately, so the eventual triggering kick is never
         * lost; worst-case added latency is one interval. */
        int64_t now_ns = calib_now_ns();
        int mask_now = 0;
        bool same_gen = true;

        for (i = 0; i < SPEAKER_ROTATION_NUM_SPK; i++) {
            if (calib_spk_state[i] == CALIB_PENDING)
                mask_now |= 1 << i;
            if (calib_boot_generation[i] !=
                calib_last_gate_blocked_boot_gen[i])
                same_gen = false;
        }
        if (now_ns != 0 &&
            now_ns - calib_last_gate_blocked_ns <
                (int64_t)CALIB_KICK_MIN_INTERVAL_MS * 1000000 &&
            mask_now == calib_last_gate_blocked_mask && same_gen)
            need = false;
    }
    if (need)
        calib_thread_running = true;
    pthread_mutex_unlock(&calib_lock);

    if (!need)
        return;

    arg = malloc(sizeof(*arg));
    if (!arg) {
        pthread_mutex_lock(&calib_lock);
        calib_thread_running = false;
        pthread_mutex_unlock(&calib_lock);
        ALOGW("%s: calibration worker allocation failed, will retry on "
              "the next kick", __func__);
        return;
    }
    arg->snd_card = snd_card;

    if (pthread_create(&thread, NULL, speaker_calib_thread, arg) != 0) {
        free(arg);
        pthread_mutex_lock(&calib_lock);
        calib_thread_running = false;
        pthread_mutex_unlock(&calib_lock);
        ALOGW("%s: calibration worker creation failed, will retry on "
              "the next kick", __func__);
        return;
    }
    pthread_detach(thread);
}

static void speaker_rotation_calib_kick_ex(struct audio_device *adev,
                                           bool force)
{
    if (!adev)
        return;
    calib_kick_for_card(adev->snd_card, force);
}

static void speaker_rotation_calib_kick(struct audio_device *adev)
{
    speaker_rotation_calib_kick_ex(adev, true);
}

void speaker_rotation_kick_calibration(struct audio_device *adev)
{
    speaker_rotation_calib_kick(adev);
}

/*
 * R4.6 P3 calibration preload (experiment-gated, default off).
 *
 * Stock restores its order here: audio_extn_spkr_prot_calib_init()
 * writes CAL_R -> CAL_STATUS(0x01000000) -> CAL_CHECKSUM(cal_r+1)
 * -> CAL_AMBIENT synchronously from platform_init, retrying a
 * missing CAL_R control 10x100ms with a fresh mixer, so the coeffs
 * sit in the kernel coeff cache and wm_coeff_sync_controls()
 * pushes them into DSP memory before the first CORE_EN.  The
 * retry budget exists because the CAL_* controls are created by
 * the protection firmware preload (boot_work), which the route
 * init immediately after our apply point powers up.
 *
 * This thread reproduces that order off the init thread: kicked
 * from speaker_rotation_apply_dsp_debug_props() (after the DSP
 * mixer file resolved, before audio_route_init applies
 * Preload Switch=1), it reads the REAL persist files with the
 * existing read_calibration_file() parser and writes through the
 * existing write_speaker_calibration() (same byte order and
 * checksum).  Missing controls are retried inside the bounded
 * stock budget (10x fresh mixer_open, 100ms apart); no value is
 * ever fabricated, nothing is written to persist, and no
 * recalibration is triggered.
 *
 * DONE separation is structural: this path touches only
 * calib_preload_done[]/the cached values (guarded by calib_lock)
 * and never calib_spk_state, calib_done_snapshot, or any
 * staging-valid/pending-mask state.  The runtime worker above
 * remains the only source of CALIB_DONE; when it later confirms
 * the DSP path up and finds preload values identical to its
 * fresh file reads it skips the rewrite but still confirms.
 * Preload writes once per amp per HAL boot (guard:
 * calib_preload_done); a file that is unavailable/invalid now
 * leaves preload_done clear and the runtime worker path
 * unchanged as the fallback.
 *
 * Concurrency: CAL writes are serialized against the runtime
 * worker with calib_write_lock (held only around the write call,
 * never across the retry sleep/mixer_open).
 */
static void *speaker_calib_preload_thread(void *arg)
{
    struct calib_thread_arg *targ = (struct calib_thread_arg *)arg;
    int snd_card = targ->snd_card;
    int spk;

    free(targ);

    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        char path[64];
        uint32_t cal_r = 0;
        uint32_t ambient = 0;
        bool already = false;
        bool done = false;
        int attempt;
        int ret;

        pthread_mutex_lock(&calib_lock);
        already = calib_preload_done[spk - 1];
        pthread_mutex_unlock(&calib_lock);
        if (already)
            continue;

        snprintf(path, sizeof(path), "/mnt/vendor/persist/audio/spk_%d_cal_r",
                 spk);
        ret = read_calibration_file(path, &cal_r);
        if (ret < 0) {
            ALOGW("%s: SPK%d: calib preload skipped (%s unreadable, "
                  "ret %d); runtime worker path unchanged",
                  __func__, spk, path, ret);
            continue;
        }
        snprintf(path, sizeof(path),
                 "/mnt/vendor/persist/audio/spk_%d_ambient", spk);
        ret = read_calibration_file(path, &ambient);
        if (ret < 0) {
            ALOGW("%s: SPK%d: calib preload skipped (%s unreadable, "
                  "ret %d); runtime worker path unchanged",
                  __func__, spk, path, ret);
            continue;
        }
        if (cal_r == 0xffffffffu || ambient == 0xffffffffu) {
            ALOGE("%s: SPK%d: calib preload skipped, 0xffffffff "
                  "sentinel is invalid (cal_r %u, ambient %u); "
                  "runtime worker path unchanged", __func__, spk,
                  cal_r, ambient);
            continue;
        }

        for (attempt = 0; attempt < CALIB_POLL_ATTEMPTS && !done;
             attempt++) {
            struct mixer *mixer;
            bool last_attempt = attempt == CALIB_POLL_ATTEMPTS - 1;

            mixer = mixer_open(snd_card);
            if (!mixer) {
                ALOGW("%s: SPK%d: calib preload mixer_open(%d) "
                      "failed, attempt %d", __func__, spk, snd_card,
                      attempt + 1);
                if (!last_attempt)
                    usleep(CALIB_POLL_DELAY_US);
                continue;
            }

            pthread_mutex_lock(&calib_write_lock);
            ret = write_speaker_calibration(mixer, spk, cal_r, ambient);
            pthread_mutex_unlock(&calib_write_lock);

            if (ret == 0) {
                uint32_t readback = 0;
                bool readback_ok = false;
                struct mixer_ctl *ctl =
                    find_spk_ctl(mixer, spk, "CAL_R", NULL, 0);

                if (ctl &&
                    mixer_ctl_get_array(ctl, &readback,
                                        sizeof(readback)) == 0)
                    readback_ok = true;
                ALOGI("%s: calib preload done SPK%d cal_r=%u "
                      "ambient=%u ts_ns=%lld readback_cal_r=%s0x%08x "
                      "expected=0x%08x (coeff cache only, runtime "
                      "DONE confirmation still pending)",
                      __func__, spk, cal_r, ambient,
                      (long long)calib_now_ns(),
                      readback_ok ? "" : "unavailable:",
                      readback, calib_bswap32(cal_r));
                pthread_mutex_lock(&calib_lock);
                calib_preload_done[spk - 1] = true;
                calib_preload_cal_r[spk - 1] = cal_r;
                calib_preload_ambient[spk - 1] = ambient;
                pthread_mutex_unlock(&calib_lock);
                done = true;
            }
            mixer_close(mixer);

            if (!done && ret == -ENOENT) {
                /* CAL_* controls not created yet (firmware preload
                 * still running): bounded stock retry. */
                if (!last_attempt)
                    usleep(CALIB_POLL_DELAY_US);
            } else if (!done) {
                ALOGW("%s: SPK%d: calib preload write failed "
                      "transiently (ret %d); runtime worker path "
                      "unchanged", __func__, spk, ret);
                break;
            }
        }
        if (!done)
            ALOGW("%s: SPK%d: calib preload not completed within "
                  "the bounded budget; runtime worker path "
                  "unchanged", __func__, spk);
    }

    pthread_mutex_lock(&calib_lock);
    calib_preload_thread_running = false;
    pthread_mutex_unlock(&calib_lock);
    return NULL;
}

static void speaker_rotation_calib_preload_kick(struct audio_device *adev)
{
    struct calib_thread_arg *arg;
    pthread_t thread;
    bool all_done = true;
    int i;

    if (!adev || !dsp_debug_is_calib_preload())
        return;

    pthread_mutex_lock(&calib_lock);
    if (calib_preload_thread_running) {
        pthread_mutex_unlock(&calib_lock);
        return;
    }
    for (i = 0; i < SPEAKER_ROTATION_NUM_SPK; i++) {
        if (!calib_preload_done[i])
            all_done = false;
    }
    if (all_done) {
        pthread_mutex_unlock(&calib_lock);
        return;
    }
    calib_preload_thread_running = true;
    pthread_mutex_unlock(&calib_lock);

    arg = malloc(sizeof(*arg));
    if (!arg) {
        pthread_mutex_lock(&calib_lock);
        calib_preload_thread_running = false;
        pthread_mutex_unlock(&calib_lock);
        ALOGW("%s: calib preload allocation failed, preload "
              "skipped this boot (runtime worker path unchanged)",
              __func__);
        return;
    }
    arg->snd_card = adev->snd_card;

    if (pthread_create(&thread, NULL, speaker_calib_preload_thread,
                       arg) != 0) {
        free(arg);
        pthread_mutex_lock(&calib_lock);
        calib_preload_thread_running = false;
        pthread_mutex_unlock(&calib_lock);
        ALOGW("%s: calib preload thread creation failed, preload "
              "skipped this boot (runtime worker path unchanged)",
              __func__);
        return;
    }
    pthread_detach(thread);
    ALOGI("%s: calib preload thread kicked (bounded stock retry, "
          "coeff cache only)", __func__);
}

int speaker_rotation_calib_init(struct audio_device *adev)
{
    /* Asynchronous equivalent of the stock synchronous
     * audio_extn_spkr_prot_calib_init() call from platform_init:
     * trigger the background worker and return immediately.  Returns
     * 0 always (worker started, already running, or nothing pending);
     * per-speaker outcomes are logged by the worker. */
    speaker_rotation_calib_kick(adev);
    return 0;
}

/*
 * DSP test path: requested/active selection, safety gate and the
 * stock cirrus_stream_type_set() Delta File selection.
 *
 * Selection property: "persist.vendor.audio.path" = "asp" (default,
 * including unset) or "dsp".  It is read exactly ONCE per HAL start
 * by speaker_rotation_init_dsp_path() below (called from
 * platform_init immediately before mixer selection) and cached as
 * requested_path; a change takes effect after a reboot /
 * audioserver restart.  No runtime code re-reads the property:
 * platform_init then reports the actually-loaded outcome through
 * speaker_rotation_set_dsp_path_active() and every runtime path
 * decision uses active_path (see the state machine comment near
 * dsp_path_lock above).
 */
#define SPEAKER_AUDIO_PATH_PROP "persist.vendor.audio.path"

void speaker_rotation_init_dsp_path(void)
{
    char value[PROPERTY_VALUE_MAX] = {0};
    bool requested;
    int i;

    /* The single persist.vendor.audio.path read for this HAL
     * incarnation.  "dsp" -> requested DSP; anything else
     * (unset/"asp"/unknown) -> requested ASP, the stock default. */
    property_get(SPEAKER_AUDIO_PATH_PROP, value, "");
    requested = strcmp(value, "dsp") == 0;

    pthread_mutex_lock(&dsp_path_lock);
    dsp_path_requested = requested;
    dsp_path_active_dsp = false; /* until platform_init loads a mixer */
    dsp_path_initialized = true;
    pthread_mutex_unlock(&dsp_path_lock);

    /* HAL (re-)init state reset: calibration states/snapshots and
     * boot-generation tracking start clean, as a fresh process
     * would, so no DONE from a previous incarnation can leak into
     * this one.  (platform_init runs before the calibration kick.) */
    pthread_mutex_lock(&calib_lock);
    for (i = 0; i < SPEAKER_ROTATION_NUM_SPK; i++) {
        calib_spk_state[i] = CALIB_PENDING;
        memset(&calib_done_snapshot[i], 0,
               sizeof(calib_done_snapshot[i]));
        calib_last_booted[i] = -1;
        calib_boot_generation[i] = 0;
    }
    calib_thread_running = false;
    calib_kick_again = false;
    calib_last_gate_blocked_ns = 0;
    dsp_debug_props_applied = false;
    dsp_debug_props_failed = false;
    dsp_debug_rate_prewrite = 1;
    dsp_debug_resume_ack_ms = 5;
    dsp_debug_calib_preload = false;
    dsp_debug_delta_init = false;
    dsp_debug_effective_vec = dsp_debug_defaults;
    snprintf(dsp_debug_exp_group, sizeof(dsp_debug_exp_group), "%s",
             "none");
    for (i = 0; i < SPEAKER_ROTATION_NUM_SPK; i++) {
        calib_preload_done[i] = false;
        calib_preload_cal_r[i] = 0;
        calib_preload_ambient[i] = 0;
    }
    calib_preload_thread_running = false;
    calib_last_gate_blocked_mask = 0;
    memset(calib_last_gate_blocked_boot_gen, 0,
           sizeof(calib_last_gate_blocked_boot_gen));
    pthread_mutex_unlock(&calib_lock);

    pthread_mutex_lock(&ch_bal_lock);
    ch_bal_cache_invalidate_locked();
    pthread_mutex_unlock(&ch_bal_lock);

    pthread_mutex_lock(&rotation_lock);
    last_written_degree = -1;
    cached_gsensor_degree = 0;
    gsensor_degree_valid = false;
    pthread_mutex_unlock(&rotation_lock);

    ALOGI("%s: speaker path requested=%s active=asp(pending mixer "
          "load decision by platform_init) prop=%s",
          __func__, requested ? "dsp" : "asp",
          value[0] != '\0' ? value : "(unset)");
}

/* R4.6 experiment-group selection (P6).  Effective vector computed
 * once at init apply: defaults first, then the exp_group vector
 * (every group: rate=1, ack=20, poll=1), then any PRESENT
 * individual persist.vendor.dsp.* prop overrides its switch --
 * present means set at all, and it wins even when its value equals
 * the default (e.g. explicit resume_ack_ms=5 beats the group
 * ack=20; explicit w1_prewrite=1 beats a group w1=0).  rate/ack
 * props are read with an empty unset sentinel, never with a
 * "1"/"5" default that would make "explicitly set to the default"
 * indistinguishable from unset.  All props
 * unset reproduces the exact R4.5 defaults {w1=1, calib=0,
 * delta=0, none=0, poll=0, rate=1, ack=5, gate=1} plus the R4.7
 * kernel defaults {dc_fix=0, pll_force=1, virt2_read=0,
 * mute_gate=1}.
 * R4.7 P3: dc_fix/pll_force group columns (identical on CAF/stock
 * paths): G0 dc=0 pll=1, G1 dc=0 pll=1, G2 dc=1 pll=1, G3 dc=0
 * pll=0, G4 dc=1 pll=0, G5 dc=1 pll=0; G6 (R4.6 only) keeps the
 * defaults.  virt2_read/mute_gate have no group column (individual
 * props only).  Mirrored by exp/cs35l41-exp.cpp -- keep in sync.
 * Full non-default group columns (all other fields = defaults,
 * rate=1 everywhere): G0 poll=1 ack=20; G1 w1=0 poll=1 ack=20;
 * G2 calib=1 poll=1 ack=20; G3 delta=1 poll=1 ack=20 gate=0;
 * G4 calib=1 delta=1 poll=1 ack=20 gate=0;
 * G5 w1=0 calib=1 delta=1 poll=1 ack=20 gate=0;
 * G6 w1=0 calib=1 delta=1 none=1 poll=1 ack=20 gate=0.
 * The R4.6-era columns are kept for group-only runs; present
 * singles always win over them (see above). */
static void dsp_debug_group_vector(const char *group,
                                   struct dsp_debug_effective *eff)
{
    *eff = dsp_debug_defaults;
    if (!strcmp(group, "G0")) {
        eff->poll = 1; eff->ack = 20;
        eff->dc_fix = 0; eff->pll_force = 1;
    } else if (!strcmp(group, "G1")) {
        eff->w1 = 0; eff->poll = 1; eff->ack = 20;
        eff->dc_fix = 0; eff->pll_force = 1;
    } else if (!strcmp(group, "G2")) {
        eff->calib = 1; eff->poll = 1; eff->ack = 20;
        eff->dc_fix = 1; eff->pll_force = 1;
    } else if (!strcmp(group, "G3")) {
        eff->delta = 1; eff->poll = 1; eff->ack = 20; eff->gate = 0;
        eff->dc_fix = 0; eff->pll_force = 0;
    } else if (!strcmp(group, "G4")) {
        eff->calib = 1; eff->delta = 1; eff->poll = 1; eff->ack = 20;
        eff->gate = 0;
        eff->dc_fix = 1; eff->pll_force = 0;
    } else if (!strcmp(group, "G5")) {
        eff->w1 = 0; eff->calib = 1; eff->delta = 1; eff->poll = 1;
        eff->ack = 20; eff->gate = 0;
        eff->dc_fix = 1; eff->pll_force = 0;
    } else if (!strcmp(group, "G6")) {
        eff->w1 = 0; eff->calib = 1; eff->delta = 1; eff->none = 1;
        eff->poll = 1; eff->ack = 20; eff->gate = 0;
        /* dc_fix/pll_force keep defaults (0/1); no R4.7 column. */
    }
    /* rate stays 1 in every group (already the default). */
}

static bool dsp_debug_group_valid(const char *group)
{
    int i;
    char want[4];

    if (!group[0])
        return true; /* unset */
    for (i = 0; i <= 6; i++) {
        snprintf(want, sizeof(want), "G%d", i);
        if (!strcmp(group, want))
            return true;
    }
    return false;
}

/* Parse one individually-set bool prop ("0"/"1"); empty means
 * unset (keep the group/default value).  Returns false and sets
 * *invalid on any other content. */
static bool dsp_debug_parse_override(const char *raw, int current,
                                     int *out, bool *invalid)
{
    if (!raw[0]) {
        *out = current;
        return false;
    }
    if (!strcmp(raw, "0")) {
        *out = 0;
        return true;
    }
    if (!strcmp(raw, "1")) {
        *out = 1;
        return true;
    }
    *invalid = true;
    *out = current;
    return false;
}

static void dsp_debug_store_effective(
        const struct dsp_debug_effective *eff, bool failed,
        const char *group)
{
    pthread_mutex_lock(&dsp_path_lock);
    dsp_debug_effective_vec = *eff;
    snprintf(dsp_debug_exp_group, sizeof(dsp_debug_exp_group), "%s",
             group);
    dsp_debug_rate_prewrite = eff->rate;
    dsp_debug_resume_ack_ms = eff->ack;
    dsp_debug_calib_preload = eff->calib != 0;
    dsp_debug_delta_init = eff->delta != 0;
    dsp_debug_props_applied = true;
    dsp_debug_props_failed = failed;
    pthread_mutex_unlock(&dsp_path_lock);
}

/* One round of DSP debug-switch application to all four amps with
 * readback; returns the per-amp failure mask (bit i = SPK{i+1}).
 * Kernel control names are the exact mixer names shared with the
 * kernel-side switches (bool On/Off style like Rate Prewrite,
 * written/read as 0/1 ints exactly as that control is). */
static int dsp_debug_apply_round(struct mixer *mixer,
                                 const struct dsp_debug_effective *eff)
{
    /* Suffixes parallel to values[] below.  R4.7 P3 appends the
     * Dc Fix/Pll Force/Virt2 Read/Mute Gate kernel switches (same
     * strict write+readback contract as the R4.5 switches). */
    static const char *const switches[] = {
        "DSP Debug W1 Prewrite",
        "DSP Debug None Handshake",
        "DSP Debug State Poll",
        "DSP Debug Fs Running Gate",
        "DSP Debug Rate Prewrite",
        "DSP Debug Dc Fix",
        "DSP Debug Pll Force",
        "DSP Debug Virt2 Read",
        "DSP Debug Mute Gate",
    };
    int failed = 0;
    int spk;
    int values[9];

    values[0] = eff->w1;
    values[1] = eff->none;
    values[2] = eff->poll;
    values[3] = eff->gate;
    values[4] = eff->rate;
    values[5] = eff->dc_fix;
    values[6] = eff->pll_force;
    values[7] = eff->virt2_read;
    values[8] = eff->mute_gate;

    if (!mixer)
        return 0xf;
    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        int v = -1;
        bool ok = true;
        size_t i;

        for (i = 0; i < sizeof(switches) / sizeof(switches[0]); i++) {
            if (spk_ctl_int_write(mixer, spk, switches[i],
                                  values[i]) < 0 ||
                spk_ctl_int_read(mixer, spk, switches[i],
                                 &v) < 0 || v != values[i]) {
                ok = false;
                break;
            }
        }
        if (ok &&
            (spk_ctl_int_write(mixer, spk, "DSP Debug Resume Ack Ms",
                               eff->ack) < 0 ||
             spk_ctl_int_read(mixer, spk, "DSP Debug Resume Ack Ms",
                              &v) < 0 || v != eff->ack))
            ok = false;

        if (!ok) {
            failed |= 1 << (spk - 1);
            ALOGW("%s: DSPDBG SPK%d apply failed (w1=%d none=%d "
                  "poll=%d gate=%d rate=%d ack=%d dc=%d pll=%d "
                  "virt2=%d mgate=%d)", __func__, spk,
                  eff->w1, eff->none, eff->poll, eff->gate, eff->rate,
                  eff->ack, eff->dc_fix, eff->pll_force,
                  eff->virt2_read, eff->mute_gate);
        } else {
            ALOGI("%s: DSPDBG SPK%d push ok w1=%d none=%d poll=%d "
                  "gate=%d rate=%d ack=%d dc=%d pll=%d virt2=%d "
                  "mgate=%d", __func__, spk, eff->w1,
                  eff->none, eff->poll, eff->gate, eff->rate, eff->ack,
                  eff->dc_fix, eff->pll_force, eff->virt2_read,
                  eff->mute_gate);
        }
    }
    return failed;
}

/*
 * Read the R4.6/R4.7 experiment props once, compute the effective
 * vector (defaults -> exp_group -> individual overrides), then
 * push ALL kernel switches (W1/None/StatePoll/FsRunningGate/
 * RatePrewrite/DcFix/PllForce/Virt2Read/MuteGate/ResumeAckMs) to
 * all four amps with readback.  The R4.7 switches require the
 * matching kernel controls in the same build; on the stock-HAL
 * path exp/cs35l41-exp (push mode) implements the identical
 * vector from the same props/table.
 * Called once from platform_init, unconditionally on the ASP and
 * DSP requested paths alike (the debug kcontrols are
 * path-independent; platform.c), before audio_route_init applies
 * the Preload switch (the first DSP power-up), so the values are
 * in effect before the first wm_halo_event of this HAL
 * incarnation.  The DSPDBG effective line is emitted on this
 * apply on every path.
 * force_defaults=1 re-pushes the default vector on the ASP
 * fallback path.
 *
 * Consistency policy (R4.5 mechanism preserved): any amp failing
 * set/readback re-pushes the EFFECTIVE vector once on all amps;
 * if that also fails the round falls back to defaults on all
 * amps (no mixed configuration ever runs); if the defaults round
 * also fails, dsp_debug_props_failed closes the DSP gate.
 * Returns 0 on clean effective apply, -EIO when the effective
 * config fell back, failed closed, or a raw prop value was
 * invalid (experiment group invalid either way).
 */
int speaker_rotation_apply_dsp_debug_props(struct audio_device *adev,
                                           int force_defaults)
{
    char raw_group[PROPERTY_VALUE_MAX] = {0};
    char raw_w1[PROPERTY_VALUE_MAX] = {0};
    char raw_calib[PROPERTY_VALUE_MAX] = {0};
    char raw_delta[PROPERTY_VALUE_MAX] = {0};
    char raw_none[PROPERTY_VALUE_MAX] = {0};
    char raw_poll[PROPERTY_VALUE_MAX] = {0};
    char raw_gate[PROPERTY_VALUE_MAX] = {0};
    char raw_rate[PROPERTY_VALUE_MAX] = {0};
    char raw_ack[PROPERTY_VALUE_MAX] = {0};
    char raw_dc[PROPERTY_VALUE_MAX] = {0};
    char raw_pll[PROPERTY_VALUE_MAX] = {0};
    char raw_virt2[PROPERTY_VALUE_MAX] = {0};
    char raw_mgate[PROPERTY_VALUE_MAX] = {0};
    struct dsp_debug_effective eff;
    const char *group_for_log;
    bool invalid = false;
    int failed_mask;
    struct mixer *mixer;
    bool own_mixer = false;

    if (!adev)
        return -EINVAL;

    pthread_mutex_lock(&dsp_path_lock);
    if (dsp_debug_props_applied && !force_defaults) {
        pthread_mutex_unlock(&dsp_path_lock);
        return 0;
    }
    pthread_mutex_unlock(&dsp_path_lock);

    if (force_defaults) {
        dsp_debug_group_vector("", &eff);
        group_for_log = "default";
    } else {
        property_get("persist.vendor.dsp.exp_group", raw_group, "");
        /* Protocol names first (DSP-TEST: w1_prewrite / delta),
         * legacy R4.5/R4.6 aliases (.w1 / .delta_init) only as
         * fallback when the protocol prop is unset.  Mirror of
         * exp/cs35l41-exp.cpp get_prop_first_present(). */
        property_get("persist.vendor.dsp.w1_prewrite", raw_w1, "");
        if (!raw_w1[0])
            property_get("persist.vendor.dsp.w1", raw_w1, "");
        property_get("persist.vendor.dsp.calib_preload", raw_calib, "");
        property_get("persist.vendor.dsp.delta", raw_delta, "");
        if (!raw_delta[0])
            property_get("persist.vendor.dsp.delta_init", raw_delta, "");
        property_get("persist.vendor.dsp.none_handshake", raw_none, "");
        property_get("persist.vendor.dsp.state_poll", raw_poll, "");
        property_get("persist.vendor.dsp.fs_running_gate", raw_gate, "");
        /* Empty default = unset sentinel (see precedence note at
         * dsp_debug_group_vector): a present "1"/"5" must win over
         * the group column, so do NOT default these reads. */
        property_get("persist.vendor.dsp.rate_prewrite", raw_rate, "");
        property_get("persist.vendor.dsp.resume_ack_ms", raw_ack, "");
        property_get("persist.vendor.dsp.dc_fix", raw_dc, "");
        property_get("persist.vendor.dsp.pll_force", raw_pll, "");
        property_get("persist.vendor.dsp.virt2_read", raw_virt2, "");
        property_get("persist.vendor.dsp.mute_gate", raw_mgate, "");

        if (!dsp_debug_group_valid(raw_group))
            invalid = true;
        dsp_debug_group_vector(raw_group, &eff);
        group_for_log = raw_group[0] ? raw_group : "none";

        dsp_debug_parse_override(raw_w1, eff.w1, &eff.w1, &invalid);
        dsp_debug_parse_override(raw_calib, eff.calib, &eff.calib,
                                 &invalid);
        dsp_debug_parse_override(raw_delta, eff.delta, &eff.delta,
                                 &invalid);
        dsp_debug_parse_override(raw_none, eff.none, &eff.none,
                                 &invalid);
        dsp_debug_parse_override(raw_poll, eff.poll, &eff.poll,
                                 &invalid);
        dsp_debug_parse_override(raw_gate, eff.gate, &eff.gate,
                                 &invalid);
        dsp_debug_parse_override(raw_dc, eff.dc_fix, &eff.dc_fix,
                                 &invalid);
        dsp_debug_parse_override(raw_pll, eff.pll_force, &eff.pll_force,
                                 &invalid);
        dsp_debug_parse_override(raw_virt2, eff.virt2_read,
                                 &eff.virt2_read, &invalid);
        dsp_debug_parse_override(raw_mgate, eff.mute_gate,
                                 &eff.mute_gate, &invalid);
        /* rate is a 0/1 switch: present "0"/"1" both win;
         * dsp_debug_parse_override keeps the group value only
         * when unset/invalid. */
        dsp_debug_parse_override(raw_rate, eff.rate, &eff.rate,
                                 &invalid);
        /* ack takes 5 or 20: a present value wins in BOTH cases
         * (the pre-fix code assigned only on "20", so an explicit
         * resume_ack_ms=5 kept the group ack=20); unset keeps the
         * group column. */
        if (!strcmp(raw_ack, "5"))
            eff.ack = 5;
        else if (!strcmp(raw_ack, "20"))
            eff.ack = 20;
        else if (raw_ack[0])
            invalid = true;
    }

    mixer = adev->mixer;
    if (!mixer) {
        mixer = mixer_open(adev->snd_card);
        own_mixer = mixer != NULL;
    }
    failed_mask = dsp_debug_apply_round(mixer, &eff);
    if (failed_mask != 0 && !own_mixer) {
        struct mixer *fresh = mixer_open(adev->snd_card);

        if (fresh) {
            failed_mask = dsp_debug_apply_round(fresh, &eff);
            if (own_mixer)
                mixer_close(mixer);
            mixer = fresh;
            own_mixer = true;
        }
    }

    if (failed_mask == 0) {
        dsp_debug_store_effective(&eff, false, group_for_log);
        if (invalid)
            ALOGW("%s: DSPDBG exp_group=%s effective w1=%d calib=%d "
                  "delta=%d none=%d poll=%d rate=%d ack=%d gate=%d "
                  "dc=%d pll=%d virt2=%d mgate=%d "
                  "INVALID raw_group=\"%s\" raw_w1=\"%s\" "
                  "raw_calib=\"%s\" raw_delta=\"%s\" raw_none=\"%s\" "
                  "raw_poll=\"%s\" raw_gate=\"%s\" raw_rate=\"%s\" "
                  "raw_ack=\"%s\" raw_dc=\"%s\" raw_pll=\"%s\" "
                  "raw_virt2=\"%s\" raw_mgate=\"%s\"", __func__,
                  group_for_log, eff.w1,
                  eff.calib, eff.delta, eff.none, eff.poll, eff.rate,
                  eff.ack, eff.gate, eff.dc_fix, eff.pll_force,
                  eff.virt2_read, eff.mute_gate, raw_group, raw_w1,
                  raw_calib,
                  raw_delta, raw_none, raw_poll, raw_gate, raw_rate,
                  raw_ack, raw_dc, raw_pll, raw_virt2, raw_mgate);
        else
            ALOGI("%s: DSPDBG exp_group=%s effective w1=%d calib=%d "
                  "delta=%d none=%d poll=%d rate=%d ack=%d gate=%d "
                  "dc=%d pll=%d virt2=%d mgate=%d "
                  "spk_mask=0xf", __func__, group_for_log, eff.w1,
                  eff.calib, eff.delta, eff.none, eff.poll, eff.rate,
                  eff.ack, eff.gate, eff.dc_fix, eff.pll_force,
                  eff.virt2_read, eff.mute_gate);
        /* R4.6 P3: kick the calib preload (no-op unless the
         * effective calib_preload switch is on).  This is the
         * last point before audio_route_init applies the Preload
         * switch, so the bounded retry overlaps the firmware
         * preload exactly like stock. */
        speaker_rotation_calib_preload_kick(adev);
        if (own_mixer)
            mixer_close(mixer);
        return invalid ? -EIO : 0;
    }

    /* Phase 2: re-push the EFFECTIVE vector once on all amps. */
    {
        int first_failed_mask = failed_mask;

        failed_mask = dsp_debug_apply_round(mixer, &eff);
        if (failed_mask == 0) {
            dsp_debug_store_effective(&eff, false, group_for_log);
            ALOGI("%s: DSPDBG exp_group=%s effective w1=%d calib=%d "
                  "delta=%d none=%d poll=%d rate=%d ack=%d gate=%d "
                  "dc=%d pll=%d virt2=%d mgate=%d "
                  "repush-effective-ok first_failed_mask=0x%x",
                  __func__, group_for_log, eff.w1, eff.calib, eff.delta,
                  eff.none, eff.poll, eff.rate, eff.ack, eff.gate,
                  eff.dc_fix, eff.pll_force, eff.virt2_read,
                  eff.mute_gate, first_failed_mask);
            speaker_rotation_calib_preload_kick(adev);
            if (own_mixer)
                mixer_close(mixer);
            return invalid ? -EIO : 0;
        }
        ALOGW("%s: DSPDBG effective repush failed first=0x%x "
              "second=0x%x; falling back to defaults on all amps",
              __func__, first_failed_mask, failed_mask);
    }

    /* Phase 3: defaults on ALL amps (no mixed configuration). */
    failed_mask = dsp_debug_apply_round(mixer, &dsp_debug_defaults);
    dsp_debug_store_effective(&dsp_debug_defaults, failed_mask != 0,
                              "default");
    if (failed_mask == 0) {
        ALOGE("%s: DSPDBG props FALLBACK-TO-DEFAULT exp_group=none "
              "effective w1=1 calib=0 delta=0 none=0 poll=0 rate=1 "
              "ack=5 gate=1 dc=0 pll=1 virt2=0 mgate=1 "
              "failed_mask=0x%x "
              "reason=apply-or-readback-failed", __func__, failed_mask);
    } else {
        ALOGE("%s: DSPDBG props FAILED-DISABLED exp_group=none "
              "effective w1=1 calib=0 delta=0 none=0 poll=0 rate=1 "
              "ack=5 gate=1 dc=0 pll=1 virt2=0 mgate=1 "
              "failed_mask=0x%x gate=closed", __func__,
              failed_mask);
    }
    if (own_mixer)
        mixer_close(mixer);
    return -EIO;
}

/* Legacy compatibility name: returns the CACHED requested path
 * (no property read).  Runtime path decisions must use
 * speaker_rotation_dsp_path_active() instead. */
bool speaker_rotation_dsp_test_selected(void)
{
    return speaker_rotation_dsp_path_requested() != 0;
}

/* "SPKn <infix> CSPL_STATE" raw read for one speaker.  CSPL_STATE
 * is a 4-byte word that is zero exactly when running (kernel
 * CSPL_ST_RUNNING): the kernel compares be32_to_cpu(state) against
 * 0 and every non-running state is non-zero, so the raw word read
 * here is zero iff running.  Like CH_BAL, every plausible
 * control-name spelling is tried.  Returns 0 with *out set when a
 * control resolved and read OK, -ENOENT when no spelling resolves
 * on this mixer handle, -EIO when a resolved control failed to
 * read.  The distinction matters: the adev->mixer snapshot taken
 * at platform_init can predate the firmware-created CSPL_STATE
 * controls, so "not found" there means "retry on a fresh handle",
 * while a found control's live value is authoritative. */
static int spk_cspl_state_read(struct mixer *mixer, int spk,
                               uint32_t *out)
{
    size_t i;

    if (!mixer || !out)
        return -ENOENT;
    for (i = 0; i < sizeof(spk_ctl_infixes) / sizeof(spk_ctl_infixes[0]);
         i++) {
        char name[64];
        struct mixer_ctl *ctl;
        uint32_t state = 0xffffffffu;

        snprintf(name, sizeof(name), "SPK%d %s CSPL_STATE", spk,
                 spk_ctl_infixes[i]);
        ctl = mixer_get_ctl_by_name(mixer, name);
        if (!ctl)
            continue;
        if (mixer_ctl_get_array(ctl, &state, sizeof(state)) == 0) {
            *out = state;
            return 0;
        }
        return -EIO;
    }
    return -ENOENT;
}

static bool cspl_mixer_open_failed_logged = false;

static void log_cspl_mixer_open_failed_once(int snd_card, int spk)
{
    bool already;

    pthread_mutex_lock(&dsp_gate_log_lock);
    already = cspl_mixer_open_failed_logged;
    cspl_mixer_open_failed_logged = true;
    pthread_mutex_unlock(&dsp_gate_log_lock);
    if (!already)
        ALOGW("%s: mixer_open(%d) failed for fresh CSPL_STATE read "
              "SPK%d; not ready this event, next event retries",
              __func__, snd_card, spk);
}

static void note_cspl_fresh_read_ok(void)
{
    pthread_mutex_lock(&dsp_gate_log_lock);
    cspl_mixer_open_failed_logged = false;
    pthread_mutex_unlock(&dsp_gate_log_lock);
}

/* CSPL_STATE==0 check for the DSP test gate, with the CH_BAL fresh
 * handle fallback: when the CSPL_STATE coeff controls do not
 * resolve on adev->mixer (snapshot predates firmware load), retry
 * on the shared privately-held fresh handle -- the same ch_bal_mixer
 * cache, ch_bal_lock, card-change invalidation and
 * miss-invalidates rules as the CH_BAL path.  A control found on
 * any live handle is read live, so a found-but-not-running value
 * is authoritative and needs no fresh retry.  A fresh handle that
 * still lacks the control is closed again, so the next event
 * retries from scratch; failure here is event-scoped only (this
 * call returns not-running) and never sleeps or blocks retries. */
static bool spk_cspl_state_running_checked(struct audio_device *adev,
                                           int spk)
{
    struct mixer *mixer;
    uint32_t state = 0;
    int ret;

    ret = spk_cspl_state_read(adev->mixer, spk, &state);
    if (ret == 0)
        return state == 0;
    if (ret == -EIO)
        return false;
    /* -ENOENT on adev->mixer: fresh handle path. */
    pthread_mutex_lock(&ch_bal_lock);
    if (ch_bal_mixer && ch_bal_mixer_card != adev->snd_card)
        ch_bal_cache_invalidate_locked();
    mixer = ch_bal_mixer;
    if (mixer) {
        ret = spk_cspl_state_read(mixer, spk, &state);
        if (ret == 0) {
            pthread_mutex_unlock(&ch_bal_lock);
            note_cspl_fresh_read_ok();
            return state == 0;
        }
        /* Cached handle does not see the control (stale snapshot
         * or it was lost): drop it and try exactly one fresh open,
         * mirroring the CH_BAL miss rule. */
        ch_bal_cache_invalidate_locked();
    }
    mixer = mixer_open(adev->snd_card);
    if (!mixer) {
        pthread_mutex_unlock(&ch_bal_lock);
        log_cspl_mixer_open_failed_once(adev->snd_card, spk);
        return false;
    }
    ch_bal_mixer = mixer;
    ch_bal_mixer_card = adev->snd_card;
    memset(ch_bal_hit_valid, 0, sizeof(ch_bal_hit_valid));
    ret = spk_cspl_state_read(mixer, spk, &state);
    if (ret == 0) {
        pthread_mutex_unlock(&ch_bal_lock);
        note_cspl_fresh_read_ok();
        return state == 0;
    }
    ch_bal_cache_invalidate_locked();
    pthread_mutex_unlock(&ch_bal_lock);
    return false;
}

static bool calib_all_done(void)
{
    int spk;
    bool all_done = true;

    pthread_mutex_lock(&calib_lock);
    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        if (calib_spk_state[spk - 1] != CALIB_DONE)
            all_done = false;
    }
    pthread_mutex_unlock(&calib_lock);
    return all_done;
}

/* Rate-limited refusal logging for the DSP test gate (same pattern
 * as the CH_BAL gate logs above): one line until the gate passes. */
static bool dsp_test_blocked_logged = false;

int speaker_rotation_dsp_test_ready(struct audio_device *adev)
{
    int spk;
    const char *blocker = NULL;
    int flipped;

    /* Active-path gate: ASP actually loaded (default, or
     * requested==DSP with an ASP fallback) passes immediately with
     * zero behaviour change; the requested flag is never consulted
     * at runtime. */
    if (!speaker_rotation_dsp_path_active(adev))
        return 1;

    /* DONE-instance checkpoint first: any DONE bound to a superseded
     * DSP instance (firmware reload, Booted flip) is demoted to
     * PENDING here and kicked for a real rewrite, so calib_all_done()
     * below already reflects the current instance on this event. */
    flipped = calib_invalidate_stale_done(adev);

    /* The calibration worker can only progress while the DSP path
     * comes up (DSP1 preload at route init); kick it without ever
     * blocking the caller and without any sleep/polling here.  (The
     * demotion sweep above already kicked when it flipped a speaker;
     * kick here only when it did not, to avoid a redundant mid-run
     * kick_again.) */
    if (adev && flipped == 0)
        /* Coalescible kick: this runs per out_write buffer during
         * warmup.  Event-class kicks (init/rotation/demote) stay
         * force and are never rate-limited. */
        speaker_rotation_calib_kick_ex(adev, false);

    if (dsp_debug_props_failed)
        blocker = "DSP debug props inconsistent across amplifiers (see DSPDBG line)";
    else if (!adev || !adev->mixer ||
        !cirrus_all_dsp_path_ready(adev->mixer)) {
        blocker = "DSP protection path not ready (need SPKn PCM "
                  "Source=DSP, DSP Booted=1, DSP1 Firmware=protection)";
    } else if (!calib_all_done()) {
        blocker = "speaker calibration not complete (CAL_* not "
                  "written for all four amplifiers yet)";
    } else {
        for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
            /* Fresh-handle aware: CSPL_STATE coeff controls created
             * by the firmware after the adev->mixer snapshot are
             * retried on the shared CH_BAL fresh handle before
             * declaring not-ready for this event.  No sleep. */
            if (!spk_cspl_state_running_checked(adev, spk)) {
                blocker = "CSPL_STATE not RUNNING (0) on all four "
                          "amplifiers";
                break;
            }
        }
    }

    if (blocker) {
        bool already;

        pthread_mutex_lock(&dsp_gate_log_lock);
        already = dsp_test_blocked_logged;
        dsp_test_blocked_logged = true;
        pthread_mutex_unlock(&dsp_gate_log_lock);
        if (!already)
            ALOGE("%s: DSP test path blocked, speaker stays silent: "
                  "%s.  No bypass: set persist.vendor.audio.path=asp "
                  "and reboot to restore the ASP path.",
                  __func__, blocker);
        return 0;
    }

    pthread_mutex_lock(&dsp_gate_log_lock);
    dsp_test_blocked_logged = false;
    cspl_mixer_open_failed_logged = false;
    pthread_mutex_unlock(&dsp_gate_log_lock);
    note_dsp_gate_passed();
    return 1;
}

/*
 * One-shot four-speaker state snapshot for the DSP warmup-timeout
 * log in audio_hw.c.  Cold path only (called once per failed
 * warmup cycle, not per buffer): pure observation -- no demote, no
 * kick, no control writes, and no gate decisions; the only side
 * effect is the same calib_note_booted() feed every existing gate
 * read performs.  No-op when ASP is the active path.  The six
 * state classes are printed distinctly because the kernel exposes
 * the HALO mailbox-handshake flag ("DSP Booted") separately from
 * the firmware load/core-run flags ("DSP State Booted/Running").
 */
void speaker_rotation_log_dsp_state_snapshot(struct audio_device *adev)
{
    struct mixer *mixer;
    bool own_mixer = false;
    int pending_mask = 0;
    int spk;

    if (!adev || !speaker_rotation_dsp_path_active(adev))
        return;

    /* Fresh handle preferred (coeff controls may only exist on it);
     * fall back to the shared mixer like the gate retries do. */
    mixer = mixer_open(adev->snd_card);
    if (mixer)
        own_mixer = true;
    else
        mixer = adev->mixer;
    if (!mixer) {
        ALOGE("%s: speaker_rotation_dsp_snapshot: no mixer handle",
              __func__);
        return;
    }

    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        struct calib_dsp_snapshot snap;
        int calib_state = calib_get_spk_state(spk);

        calib_capture_snapshot(mixer, spk, &snap);
        if (calib_state == CALIB_PENDING)
            pending_mask |= 1 << (spk - 1);
        ALOGE("%s: speaker_rotation_dsp_snapshot: SPK%d pcm=%s(%d) "
              "dsp_booted=%d state_booted=%d state_running=%d "
              "firmware=%s(%d) fw_index=%d cspl_state=%s0x%08x "
              "mailbox=%d boot_gen=%u calib_state=%d pushed=%d",
              __func__, spk,
              spk_ctl_current_enum_string(mixer, spk, "PCM Source"),
              snap.pcm_source_id, snap.booted, snap.state_booted,
              snap.state_running,
              spk_ctl_current_enum_string(mixer, spk,
                                          "DSP1 Firmware"),
              snap.fw_enum_id, snap.fw_index,
              snap.cspl_coeff_valid ? "" : "unavailable:",
              snap.cspl_coeff, snap.cspl_mailbox,
              snap.boot_generation, calib_state, snap.cal_pushed);
    }
    ALOGE("%s: speaker_rotation_dsp_snapshot: pending_mask=0x%x "
          "(diagnostic only; gate unchanged)", __func__, pending_mask);

    if (own_mixer)
        mixer_close(mixer);
}

/*
 * Stock cirrus_stream_type_set() Delta File selection.
 *
 * Stock (ZUI audio.primary.kona.so): out_set_parameters caches
 * "streamtype" (music=0, ring=1, voicecall=2) and enable_snd_device
 * calls cirrus_stream_type_set(adev, type) for speaker/handset
 * routes, which applies an 8-entry CIRRUS_CALI audio-path table:
 * for each SPKn, "SPKn Fast Use Case Delta File" plus "SPKn Fast
 * Use Case Switch Enable".  The recovered tables select
 * spk{n}_fast_switch1.txt for music/voicecall/default and
 * spk{n}_fast_switch2.txt for ring.
 *
 * Only the Delta File half is applied here.  The Switch Enable
 * values in the stock tables could not be recovered from the
 * available static evidence (single-character strings absent from
 * the stock string index; the original binary is not in the
 * analysis repo), and writing Enable=1 makes the kernel download
 * the delta file into the running protection DSP
 * (cs35l41_do_fast_switch) -- a tuning change that must not be
 * guessed.  Switch Enable is therefore left exactly as the mixer
 * initial controls set it (0); selecting the Delta File while
 * disabled only caches the kernel-side file index and is inert.
 * CH_BAL handling above is untouched and independent.
 */
#define CIRRUS_STREAM_TYPE_MUSIC 0
#define CIRRUS_STREAM_TYPE_RING 1
#define CIRRUS_STREAM_TYPE_VOICE_CALL 2

static int cached_stream_type = CIRRUS_STREAM_TYPE_MUSIC;
static int last_stream_type_applied = -1;

void speaker_rotation_set_stream_type(int stream_type)
{
    if (stream_type < CIRRUS_STREAM_TYPE_MUSIC ||
        stream_type > CIRRUS_STREAM_TYPE_VOICE_CALL)
        return;
    pthread_mutex_lock(&rotation_lock);
    cached_stream_type = stream_type;
    pthread_mutex_unlock(&rotation_lock);
}

static void cirrus_stream_type_apply(struct audio_device *adev)
{
    int stream_type;
    int spk;
    const char *delta_suffix;
    bool applied = true;

    if (!adev || !adev->mixer)
        return;
    /* R4.6 P4: with delta-init effective, the stock-ordered
     * two-table write is owned by the enable_snd_device hook
     * (speaker_rotation_apply_cirrus_stream_type() below, before
     * audio_route_apply -- exactly where stock calls
     * cirrus_stream_type_set).  This rotation/gsensor-path apply
     * must not re-assert it: that would download mid-stream on
     * panel rotation and double the 0->1 edge per stream open.
     * Every stream open still re-asserts via enable_snd_device,
     * so the last_stream_type_applied dedup below is dropped
     * only in delta mode (it is retained verbatim when off). */
    if (dsp_debug_is_delta_init())
        return;
    pthread_mutex_lock(&rotation_lock);
    stream_type = cached_stream_type;
    if (stream_type == last_stream_type_applied) {
        pthread_mutex_unlock(&rotation_lock);
        return;
    }
    pthread_mutex_unlock(&rotation_lock);

    /* Same active-path + full-DSP-path gate as CH_BAL/calibration:
     * with ASP actually loaded (or before the firmware is up) this
     * is a silent no-op and the selection is retried on the next
     * route/start event. */
    if (!dsp_path_is_active_dsp())
        return;
    if (!cirrus_all_dsp_path_ready(adev->mixer))
        return;

    delta_suffix = (stream_type == CIRRUS_STREAM_TYPE_RING) ?
                   "fast_switch2" : "fast_switch1";
    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        char ctl_name[48];
        char delta_file[32];
        struct mixer_ctl *ctl;
        int ret;

        snprintf(ctl_name, sizeof(ctl_name),
                 "SPK%d Fast Use Case Delta File", spk);
        snprintf(delta_file, sizeof(delta_file), "spk%d_%s.txt", spk,
                 delta_suffix);
        ctl = mixer_get_ctl_by_name(adev->mixer, ctl_name);
        if (!ctl) {
            ALOGW("%s: SPK%d: Fast Use Case Delta File control "
                  "missing, deferring stream-type selection",
                  __func__, spk);
            applied = false;
            break;
        }
        ret = mixer_ctl_set_enum_by_string(ctl, delta_file);
        if (ret != 0) {
            ALOGW("%s: SPK%d: selecting delta file %s failed (%d), "
                  "deferring stream-type selection", __func__, spk,
                  delta_file, ret);
            applied = false;
            break;
        }
    }
    if (!applied)
        return;

    pthread_mutex_lock(&rotation_lock);
    last_stream_type_applied = stream_type;
    pthread_mutex_unlock(&rotation_lock);
    ALOGI("%s: stream type %d: fast-switch delta files set to "
          "spk{1..4}_%s.txt (Switch Enable untouched, see comment)",
          __func__, stream_type, delta_suffix);
}

/*
 * R4.6 P4 delta init (experiment-gated, default off).
 *
 * Stock (ZUI15) enable_snd_device() calls cirrus_stream_type_set()
 * for speaker/handset routes (streamtype < 3) BEFORE
 * audio_route_apply_and_update_path(), writing two 8-entry tables
 * with no DSP-state gate: first the default table (per SPKn:
 * Delta File=spk{n}_fast_switch1.txt, Switch Enable=0 reset),
 * then the type table (music/voice_call -> fs1, ring -> fs2,
 * Switch Enable=1).  The kernel downloads the delta file only on
 * the Enable 0->nonzero edge (en_put), writing
 * CSPL_UPDATE_PARAMS_CONFIG + CSPL_COMMAND=UPDATE_PARAM for the
 * index cached by the preceding Delta File write -- so Delta
 * MUST land before Enable for every speaker, and the
 * default-table Enable=0 write is what re-arms the edge on every
 * stream open.  The Enable byte values are the P2-derived tables
 * (default=0, type=1, high-confidence exclusion inference);
 * direct byte verification against the stock binary was not
 * available at implementation time.
 *
 * This function is that write, called from enable_snd_device()
 * (audio_hw.c, ordinary branch, after island/power handling and
 * before audio_route_apply_and_update_path) via
 * platform_speaker_apply_cirrus_stream_type().  It is a strict
 * no-op when delta-init is not effective: Switch Enable is then
 * still never written anywhere, exactly as in R4.5.  When
 * effective there are deliberately no Booted/PCM-Source gates
 * (cold open must write before the firmware boots; the kernel
 * fs_running_gate=0 switch pushed alongside is what lets the
 * Enable edge download once firmware memory exists).  The
 * active-path (DSP mixer loaded) and failed-closed debug-props
 * gates still apply: delta init is a DSP-path experiment and
 * must never run mixed with a closed safety gate.
 */
static int cirrus_delta_write_one(struct mixer *mixer, int spk,
                                  const char *delta_file, int enable)
{
    char ctl_name[48];
    struct mixer_ctl *ctl;
    int ret;
    int readback = -1;

    snprintf(ctl_name, sizeof(ctl_name),
             "SPK%d Fast Use Case Delta File", spk);
    ctl = mixer_get_ctl_by_name(mixer, ctl_name);
    if (!ctl) {
        ALOGW("%s: DSPDBG delta SPK%d Delta File control missing "
              "(file %s enable %d not written)", __func__, spk,
              delta_file, enable);
        return -ENOENT;
    }
    ret = mixer_ctl_set_enum_by_string(ctl, delta_file);
    ALOGI("%s: DSPDBG delta SPK%d Delta File=%s ret=%d", __func__,
          spk, delta_file, ret);
    if (ret != 0)
        return ret;

    /* Delta is cached kernel-side by the write above; the Enable
     * write is the download trigger (0->1 edge).  Always written
     * after Delta for this speaker. */
    ret = spk_ctl_int_write(mixer, spk,
                            "Fast Use Case Switch Enable", enable);
    if (spk_ctl_int_read(mixer, spk, "Fast Use Case Switch Enable",
                         &readback) < 0)
        readback = -1;
    ALOGI("%s: DSPDBG delta SPK%d Switch Enable=%d ret=%d "
          "readback=%d", __func__, spk, enable, ret, readback);
    if (ret != 0)
        return ret;
    return (readback == enable) ? 0 : -EIO;
}

void speaker_rotation_apply_cirrus_stream_type(struct audio_device *adev)
{
    int stream_type;
    const char *type_suffix;
    bool props_failed;
    int spk;
    int failures = 0;

    if (!adev || !adev->mixer)
        return;
    if (!dsp_debug_is_delta_init())
        return;
    if (!dsp_path_is_active_dsp())
        return;
    pthread_mutex_lock(&dsp_path_lock);
    props_failed = dsp_debug_props_failed;
    pthread_mutex_unlock(&dsp_path_lock);
    if (props_failed) {
        ALOGW("%s: DSPDBG delta init skipped, debug props failed "
              "closed (gate shut)", __func__);
        return;
    }

    pthread_mutex_lock(&rotation_lock);
    stream_type = cached_stream_type;
    pthread_mutex_unlock(&rotation_lock);
    if (stream_type < CIRRUS_STREAM_TYPE_MUSIC ||
        stream_type > CIRRUS_STREAM_TYPE_VOICE_CALL)
        return;

    type_suffix = (stream_type == CIRRUS_STREAM_TYPE_RING) ?
                  "fast_switch2" : "fast_switch1";

    /* (a) stock default table: Delta=fs1, Enable=0 (re-arms the
     * 0->1 download edge for every stream open). */
    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        char delta_file[32];

        snprintf(delta_file, sizeof(delta_file), "spk%d_fast_switch1.txt",
                 spk);
        if (cirrus_delta_write_one(adev->mixer, spk, delta_file, 0) != 0)
            failures++;
    }
    /* (b) stock type table: Delta=fs1 (music/voice_call) or fs2
     * (ring), Enable=1 (0->1 edge downloads the file cached by
     * the Delta write immediately above, per speaker). */
    for (spk = 1; spk <= SPEAKER_ROTATION_NUM_SPK; spk++) {
        char delta_file[32];

        snprintf(delta_file, sizeof(delta_file), "spk%d_%s.txt", spk,
                 type_suffix);
        if (cirrus_delta_write_one(adev->mixer, spk, delta_file, 1) != 0)
            failures++;
    }

    pthread_mutex_lock(&rotation_lock);
    last_stream_type_applied = stream_type;
    pthread_mutex_unlock(&rotation_lock);
    ALOGI("%s: DSPDBG delta init stream_type=%d default(fs1,0)+"
          "type(%s,1) writes done, failures=%d", __func__,
          stream_type, type_suffix, failures);
}
