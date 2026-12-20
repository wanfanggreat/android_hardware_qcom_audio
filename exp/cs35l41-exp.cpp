/*
 * Copyright (c) 2026, The TB-J716F Project. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *     * Redistributions in binary form must reproduce the above copyright
 *     * Neither the name of The Linux Foundation nor the names of its
 *       contributors may be used to endorse or promote products derived
 *       from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
 * PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER
 * OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * R4.7 P3 HAL-independent CS35L41 experiment pusher (cs35l41-exp).
 *
 * On the stock-HAL path there is no speaker_rotation.c to push the
 * kernel DSP-debug switches at platform_init, so this standalone
 * binary does it from properties instead.  It is started once at boot
 * by init (service vendor.cs35l41-exp, P1 device-tree rc; see
 * REPORT.md) and can be re-run by hand for verify/release.
 *
 * Modes (argv[1], default "push"):
 *   push    Compute the effective experiment vector (defaults ->
 *           persist.vendor.dsp.exp_group -> individual
 *           persist.vendor.dsp.* overrides; a PRESENT individual
 *           prop always wins over the group column, even when its
 *           value equals the default -- exactly the
 *           speaker_rotation.c semantics), write every DSP-debug
 *           kcontrol on SPK1..SPK4 via tinyalsa with readback, print
 *           requested vs readback per amp/switch.  Exit 0 only when
 *           every write read back correctly and no raw property value
 *           was invalid (mirrors speaker_rotation_apply_dsp_debug_props
 *           returning -EIO on invalid raws).
 *   verify  Read-only.  Per amp: all DSP-debug switches, CSPL_STATE
 *           coeff value (decoded), "SPKn DSP Booted", plus the
 *           expected vector from the same compute_effective() used
 *           by push and a mismatch count against it.  Never writes,
 *           exit code unchanged.
 *   release Verify first (all amps: CSPL_STATE == RUNNING, no ERROR,
 *           Mute Gate currently closed (1)); only then write
 *           "DSP Debug Mute Gate" = 0 on all amps with readback.
 *           Any failed check refuses (exit 1, no writes).  This
 *           round's test protocol never calls release; it exists as
 *           the phase-2 gate opener only.
 *
 * The defaults/group table below is a deliberate MIRROR of
 * hal/audio_extn/speaker_rotation.c (dsp_debug_defaults /
 * dsp_debug_group_vector).  There is no shared header because the
 * stock path cannot link speaker_rotation.c; keep the two tables in
 * sync manually (R4.7 columns dc_fix/pll_force added in both).
 * virt2_read and mute_gate have no group column (individual props
 * only, defaults 0/1) in both copies.  CROSS-REF: speaker_rotation.c
 * comments (struct dsp_debug_effective / dsp_debug_group_vector /
 * speaker_rotation_apply_dsp_debug_props) point back here; any
 * change to defaults, group columns, prop names (incl. the
 * w1_prewrite/w1 and delta/delta_init aliases) or the
 * defaults < group < present-single precedence MUST be applied in
 * both files.
 *
 * Boot-push readiness (R4.7 fix round): the init service starts
 * this binary with no arguments ("push") from `on boot`, which can
 * fire before the CS35L41 codec has registered its ALSA controls
 * (and a mixer handle opened that early never learns new controls).
 * Push mode therefore waits (bounded) for the debug card to expose
 * all switches on a FRESH mixer handle before computing the
 * effective vector, so boot push applies exactly what a later
 * manual push applies.  verify/release keep the immediate
 * single-open behaviour.
 *
 * Kernel CSPL_STATE values (coeff control, kernel cs35l41.h
 * enum cs35l41_cspl_st): RUNNING=0, ERROR=1, MUTED=2, REINITING=3,
 * DIAGNOSING=6.  Note RUNNING is 0, not 2.
 */

#define LOG_TAG "CS35L41EXP"

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <string.h>
#include <unistd.h>

#include <log/log.h>
#include <android-base/properties.h>
#include <tinyalsa/asoundlib.h>

namespace {

constexpr int kNumSpk = 4;
constexpr int kMaxSndCard = 8;

/* Mixer control name infixes, most specific (stock HAL literal) first.
 * Mirror of speaker_rotation.c spk_ctl_infixes[] (coeff controls such
 * as CSPL_STATE exist only under a "SPKn <infix> ..." spelling). */
const char* const kSpkCtlInfixes[] = {
    "DSP1X protection cd",
    "DSP1X Protection cd",
    "DSP1X protection CD",
    "DSP1X Protection CD",
    "DSP1P protection cd",
    "DSP1P Protection cd",
};

/* Effective experiment vector.  Field order mirrors
 * speaker_rotation.c struct dsp_debug_effective. */
struct Effective {
    int w1;
    int calib;      /* HAL-only (no kcontrol) */
    int delta;      /* HAL-only (no kcontrol) */
    int none;
    int poll;
    int rate;
    int ack;        /* Resume Ack Ms, 5 or 20 */
    int fs_gate;
    int dc_fix;     /* R4.7: "DSP Debug Dc Fix" */
    int pll_force;  /* R4.7: "DSP Debug Pll Force" */
    int virt2_read; /* R4.7: "DSP Debug Virt2 Read" (diag only) */
    int mute_gate;  /* R4.7: "DSP Debug Mute Gate" (1 = closed) */
};

/* Mirror of speaker_rotation.c dsp_debug_defaults (R4.5 defaults
 * extended with R4.7 kernel defaults dc=0, pll=1, virt2=0, mgate=1,
 * which equal the kernel control defaults). */
const Effective kDefaults = {1, 0, 0, 0, 0, 1, 5, 1, 0, 1, 0, 1};

/* Mirror of speaker_rotation.c dsp_debug_group_vector().  R4.6
 * columns are unchanged; R4.7 adds dc_fix/pll_force per group:
 *   G0 dc=0 pll=1   G1 dc=0 pll=1   G2 dc=1 pll=1
 *   G3 dc=0 pll=0   G4 dc=1 pll=0   G5 dc=1 pll=0
 * G6 (R4.6 only) keeps the kernel defaults dc=0 pll=1.
 * Every group sets poll=1, ack=20; rate stays 1.
 * Full table (defaults w1=1 calib=0 delta=0 none=0 poll=0 rate=1
 * ack=5 fs_gate=1 dc=0 pll=1 virt2=0 mgate=1):
 *   G0: poll=1 ack=20
 *   G1: w1=0 poll=1 ack=20
 *   G2: calib=1 poll=1 ack=20
 *   G3: delta=1 poll=1 ack=20 fs_gate=0
 *   G4: calib=1 delta=1 poll=1 ack=20 fs_gate=0
 *   G5: w1=0 calib=1 delta=1 poll=1 ack=20 fs_gate=0
 *   G6: w1=0 calib=1 delta=1 none=1 poll=1 ack=20 fs_gate=0
 * (dc/pll per the line above; virt2_read/mute_gate: no column.)
 * The R4.6-era ack=20 / w1=0 / poll=1 / fs_gate=0 columns are kept
 * for group-only runs, but a PRESENT individual single always wins
 * over them (see compute_effective), so the fixed test matrix --
 * which sets every single explicitly -- is unaffected by them. */
Effective group_vector(const char* group) {
    Effective eff = kDefaults;
    if (strcmp(group, "G0") == 0) {
        eff.poll = 1; eff.ack = 20;
        eff.dc_fix = 0; eff.pll_force = 1;
    } else if (strcmp(group, "G1") == 0) {
        eff.w1 = 0; eff.poll = 1; eff.ack = 20;
        eff.dc_fix = 0; eff.pll_force = 1;
    } else if (strcmp(group, "G2") == 0) {
        eff.calib = 1; eff.poll = 1; eff.ack = 20;
        eff.dc_fix = 1; eff.pll_force = 1;
    } else if (strcmp(group, "G3") == 0) {
        eff.delta = 1; eff.poll = 1; eff.ack = 20; eff.fs_gate = 0;
        eff.dc_fix = 0; eff.pll_force = 0;
    } else if (strcmp(group, "G4") == 0) {
        eff.calib = 1; eff.delta = 1; eff.poll = 1; eff.ack = 20;
        eff.fs_gate = 0;
        eff.dc_fix = 1; eff.pll_force = 0;
    } else if (strcmp(group, "G5") == 0) {
        eff.w1 = 0; eff.calib = 1; eff.delta = 1; eff.poll = 1;
        eff.ack = 20; eff.fs_gate = 0;
        eff.dc_fix = 1; eff.pll_force = 0;
    } else if (strcmp(group, "G6") == 0) {
        eff.w1 = 0; eff.calib = 1; eff.delta = 1; eff.none = 1;
        eff.poll = 1; eff.ack = 20; eff.fs_gate = 0;
        eff.dc_fix = 0; eff.pll_force = 1; /* defaults; no R4.7 column */
    }
    return eff;
}

bool group_valid(const char* group) {
    if (group[0] == '\0')
        return true; /* unset */
    for (int i = 0; i <= 6; i++) {
        char want[4];
        snprintf(want, sizeof(want), "G%d", i);
        if (strcmp(group, want) == 0)
            return true;
    }
    return false;
}

/* Parse one individually-set bool prop ("0"/"1"); empty means unset
 * (keep current).  Mirror of speaker_rotation.c
 * dsp_debug_parse_override().  Returns true when *out was overridden;
 * sets *invalid on any other content. */
bool parse_override(const std::string& raw, int current, int* out,
                    bool* invalid) {
    if (raw.empty()) {
        *out = current;
        return false;
    }
    if (raw == "0") {
        *out = 0;
        return true;
    }
    if (raw == "1") {
        *out = 1;
        return true;
    }
    *invalid = true;
    *out = current;
    return false;
}

std::string get_prop(const char* name, const char* def) {
    return android::base::GetProperty(name, def);
}

/* First-present prop lookup for renamed singles: the test protocol
 * (DSP-TEST SS1/SS4) writes persist.vendor.dsp.w1_prewrite and
 * persist.vendor.dsp.delta, while the R4.5/R4.6 HAL code read the
 * shorter names .w1 / .delta_init.  Read the protocol name first
 * and fall back to the legacy alias only when the protocol prop is
 * unset (empty), so either spelling wins over the group column
 * but the protocol spelling takes precedence when both are set.
 * Mirror of speaker_rotation.c (same fallback order there). */
std::string get_prop_first_present(const char* primary,
                                   const char* fallback) {
    std::string value = get_prop(primary, "");
    if (!value.empty())
        return value;
    return get_prop(fallback, "");
}

/* "SPKn <suffix>" integer read consistency: 0 on success. */
int spk_int_read(struct mixer* mixer, int spk, const char* suffix,
                 int* out) {
    char name[64];
    struct mixer_ctl* ctl;
    if (mixer == nullptr || suffix == nullptr || out == nullptr)
        return -ENOENT;
    snprintf(name, sizeof(name), "SPK%d %s", spk, suffix);
    ctl = mixer_get_ctl_by_name(mixer, name);
    if (ctl == nullptr)
        return -ENOENT;
    *out = mixer_ctl_get_value(ctl, 0);
    return 0;
}

int spk_int_write(struct mixer* mixer, int spk, const char* suffix,
                  int value) {
    char name[64];
    struct mixer_ctl* ctl;
    if (mixer == nullptr || suffix == nullptr)
        return -EINVAL;
    snprintf(name, sizeof(name), "SPK%d %s", spk, suffix);
    ctl = mixer_get_ctl_by_name(mixer, name);
    if (ctl == nullptr)
        return -ENOENT;
    return mixer_ctl_set_value(ctl, 0, value);
}

/* Raw "SPKn <infix> CSPL_STATE" coeff read (4-byte big-endian word).
 * Decoded state is returned: RUNNING=0, ERROR=1, MUTED=2,
 * REINITING=3, DIAGNOSING=6 (kernel cs35l41.h cs35l41_cspl_st).
 * Returns 0 on success, -ENOENT when no spelling resolves,
 * -EIO when a resolved control failed to read.  Mirror of
 * speaker_rotation.c spk_cspl_state_read(). */
int cspl_state_read(struct mixer* mixer, int spk, uint32_t* raw_out,
                    int* decoded_out) {
    size_t i;
    if (mixer == nullptr || raw_out == nullptr || decoded_out == nullptr)
        return -ENOENT;
    for (i = 0; i < sizeof(kSpkCtlInfixes) / sizeof(kSpkCtlInfixes[0]);
         i++) {
        char name[64];
        struct mixer_ctl* ctl;
        unsigned char buf[4] = {0xff, 0xff, 0xff, 0xff};
        snprintf(name, sizeof(name), "SPK%d %s CSPL_STATE", spk,
                 kSpkCtlInfixes[i]);
        ctl = mixer_get_ctl_by_name(mixer, name);
        if (ctl == nullptr)
            continue;
        if (mixer_ctl_get_array(ctl, buf, sizeof(buf)) != 0)
            return -EIO;
        *raw_out = (static_cast<uint32_t>(buf[0]) << 24) |
                   (static_cast<uint32_t>(buf[1]) << 16) |
                   (static_cast<uint32_t>(buf[2]) << 8) |
                   static_cast<uint32_t>(buf[3]);
        *decoded_out = static_cast<int>(*raw_out);
        return 0;
    }
    return -ENOENT;
}

const char* cspl_state_name(int state) {
    switch (state) {
        case 0: return "RUNNING";
        case 1: return "ERROR";
        case 2: return "MUTED";
        case 3: return "REINITING";
        case 6: return "DIAGNOSING";
        default: return "UNKNOWN";
    }
}

/* Find the sound card carrying the CS35L41 debug controls: first card
 * (0..7) exposing "SPK1 DSP Debug Rate Prewrite" (a static kernel
 * control present since R4.5).  Falls back to the first openable
 * mixer so failures stay attributable.  Returned mixer is owned by
 * the caller; *card_out receives the card number. */
struct mixer* open_debug_card(int* card_out) {
    struct mixer* fallback = nullptr;
    int fallback_card = -1;
    for (int card = 0; card < kMaxSndCard; card++) {
        struct mixer* mixer = mixer_open(card);
        int probe = -1;
        if (mixer == nullptr)
            continue;
        if (spk_int_read(mixer, 1, "DSP Debug Rate Prewrite",
                         &probe) == 0) {
            *card_out = card;
            if (fallback != nullptr)
                mixer_close(fallback);
            return mixer;
        }
        if (fallback == nullptr) {
            fallback = mixer;
            fallback_card = card;
        } else {
            mixer_close(mixer);
        }
    }
    *card_out = fallback_card;
    return fallback;
}

struct SwitchEntry {
    const char* suffix;
    int Effective::*field; /* nullptr for ack (handled like others) */
};

/* Kernel-switch push list.  Order mirrors speaker_rotation.c
 * dsp_debug_apply_round() with the R4.7 switches appended; the
 * Resume Ack Ms entry uses the same write+readback path. */
const SwitchEntry kSwitches[] = {
    {"DSP Debug W1 Prewrite", &Effective::w1},
    {"DSP Debug None Handshake", &Effective::none},
    {"DSP Debug State Poll", &Effective::poll},
    {"DSP Debug Fs Running Gate", &Effective::fs_gate},
    {"DSP Debug Rate Prewrite", &Effective::rate},
    {"DSP Debug Dc Fix", &Effective::dc_fix},
    {"DSP Debug Pll Force", &Effective::pll_force},
    {"DSP Debug Virt2 Read", &Effective::virt2_read},
    {"DSP Debug Mute Gate", &Effective::mute_gate},
    {"DSP Debug Resume Ack Ms", &Effective::ack},
};

/* True when SPK1 and SPK4 expose every push switch on this mixer
 * handle (first and last amp bracket codec registration). */
bool debug_switches_present(struct mixer* mixer) {
    const int probe_spk[] = {1, kNumSpk};
    if (mixer == nullptr)
        return false;
    for (size_t s = 0; s < sizeof(probe_spk) / sizeof(probe_spk[0]);
         s++) {
        for (size_t i = 0;
             i < sizeof(kSwitches) / sizeof(kSwitches[0]); i++) {
            int v = -1;
            if (spk_int_read(mixer, probe_spk[s], kSwitches[i].suffix,
                             &v) != 0)
                return false;
        }
    }
    return true;
}

/* Push-mode card acquisition with bounded wait: poll
 * open_debug_card() on a FRESH mixer handle every 250 ms for up to
 * 30 s until the debug card exposes all switches.  A mixer opened
 * before the codec registers controls never learns them, and the
 * init service starts this binary from `on boot`, which can race
 * codec registration; a single immediate open (the pre-fix
 * behaviour) could therefore push a defaults-only vector (or fail
 * every write ENOENT) and never retry, unlike a manual push run
 * seconds later.  On timeout the last open_debug_card() result is
 * returned unchanged so the push fails loudly through the normal
 * readback/exit path instead of hanging boot. */
struct mixer* open_debug_card_wait(int* card_out) {
    constexpr int kWaitMs = 30000;
    constexpr int kPollMs = 250;
    struct mixer* mixer = nullptr;
    int card = -1;
    for (int waited = 0; waited <= kWaitMs; waited += kPollMs) {
        mixer = open_debug_card(&card);
        if (mixer != nullptr && debug_switches_present(mixer)) {
            if (waited > 0) {
                printf("cs35l41-exp push: debug card %d ready after "
                       "%d ms wait\n",
                       card, waited);
                fflush(stdout);
                ALOGI("push: debug card ready after %d ms wait",
                      waited);
            }
            *card_out = card;
            return mixer;
        }
        if (mixer != nullptr)
            mixer_close(mixer);
        mixer = nullptr;
        if (waited == 0) {
            printf("cs35l41-exp push: debug switches not ready yet; "
                   "waiting up to %d ms for codec registration\n",
                   kWaitMs);
            fflush(stdout);
            ALOGW("push: debug switches not ready; waiting up to "
                  "%d ms",
                  kWaitMs);
        }
        if (waited < kWaitMs)
            usleep(kPollMs * 1000);
    }
    printf("cs35l41-exp push: debug switches still missing after "
           "%d ms; pushing against best available card\n",
           kWaitMs);
    fflush(stdout);
    ALOGE("push: debug switches missing after %d ms wait", kWaitMs);
    /* Timed out: return whatever the final probe found (may be a
     * fallback card without the controls, or nullptr). */
    mixer = open_debug_card(&card);
    *card_out = card;
    return mixer;
}

void print_effective(const char* tag, const char* group,
                     const Effective& eff, bool invalid) {
    char line[512];
    snprintf(line, sizeof(line),
             "%s exp_group=%s effective w1=%d calib=%d delta=%d "
             "none=%d poll=%d rate=%d ack=%d fs_gate=%d dc_fix=%d "
             "pll_force=%d virt2_read=%d mute_gate=%d%s",
             tag, group[0] != '\0' ? group : "none", eff.w1, eff.calib,
             eff.delta, eff.none, eff.poll, eff.rate, eff.ack,
             eff.fs_gate, eff.dc_fix, eff.pll_force, eff.virt2_read,
             eff.mute_gate, invalid ? " INVALID-RAW" : "");
    printf("%s\n", line);
    fflush(stdout);
    if (invalid)
        ALOGE("%s", line);
    else
        ALOGI("%s", line);
}

/* Compute the effective vector from properties (mirror of
 * speaker_rotation_apply_dsp_debug_props() prop handling).
 * Precedence (single authoritative semantics, both implementations
 * identical): defaults < exp_group column < PRESENT individual
 * prop.  "Present" means the prop is set at all (non-empty raw);
 * its value then wins even when it equals the default -- e.g. an
 * explicit resume_ack_ms=5 must beat a group column of ack=20, and
 * an explicit w1_prewrite=1 must beat a group column of w1=0.
 * rate_prewrite/resume_ack_ms are therefore read with an empty
 * (unset) default, NOT with "1"/"5": the old code defaulted them
 * to "1"/"5" and then only assigned on "0"/"20", so an explicitly
 * set "5" was indistinguishable from unset and the group value
 * silently won (the R4.7 device-test ack=20 defect).
 * *invalid_out is set when any raw value (group or individual) was
 * unparseable. */
Effective compute_effective(bool* invalid_out) {
    bool invalid = false;
    std::string raw_group = get_prop("persist.vendor.dsp.exp_group", "");
    /* Protocol spellings first, legacy aliases as fallback (see
     * get_prop_first_present). */
    std::string raw_w1 =
        get_prop_first_present("persist.vendor.dsp.w1_prewrite",
                               "persist.vendor.dsp.w1");
    std::string raw_calib = get_prop("persist.vendor.dsp.calib_preload", "");
    std::string raw_delta =
        get_prop_first_present("persist.vendor.dsp.delta",
                               "persist.vendor.dsp.delta_init");
    std::string raw_none = get_prop("persist.vendor.dsp.none_handshake", "");
    std::string raw_poll = get_prop("persist.vendor.dsp.state_poll", "");
    std::string raw_gate = get_prop("persist.vendor.dsp.fs_running_gate", "");
    /* Empty default = unset sentinel (see precedence note above). */
    std::string raw_rate = get_prop("persist.vendor.dsp.rate_prewrite", "");
    std::string raw_ack = get_prop("persist.vendor.dsp.resume_ack_ms", "");
    std::string raw_dc = get_prop("persist.vendor.dsp.dc_fix", "");
    std::string raw_pll = get_prop("persist.vendor.dsp.pll_force", "");
    std::string raw_virt2 = get_prop("persist.vendor.dsp.virt2_read", "");
    std::string raw_mgate = get_prop("persist.vendor.dsp.mute_gate", "");

    if (!group_valid(raw_group.c_str())) {
        invalid = true;
        printf("WARNING: persist.vendor.dsp.exp_group=\"%s\" is not "
               "G0..G6/unset; using R4.6 defaults\n",
               raw_group.c_str());
        ALOGW("exp_group=\"%s\" invalid; using defaults",
              raw_group.c_str());
    }
    Effective eff = group_vector(raw_group.c_str());

    parse_override(raw_w1, eff.w1, &eff.w1, &invalid);
    parse_override(raw_calib, eff.calib, &eff.calib, &invalid);
    parse_override(raw_delta, eff.delta, &eff.delta, &invalid);
    parse_override(raw_none, eff.none, &eff.none, &invalid);
    parse_override(raw_poll, eff.poll, &eff.poll, &invalid);
    parse_override(raw_gate, eff.fs_gate, &eff.fs_gate, &invalid);
    parse_override(raw_dc, eff.dc_fix, &eff.dc_fix, &invalid);
    parse_override(raw_pll, eff.pll_force, &eff.pll_force, &invalid);
    parse_override(raw_virt2, eff.virt2_read, &eff.virt2_read, &invalid);
    parse_override(raw_mgate, eff.mute_gate, &eff.mute_gate, &invalid);
    /* rate is a 0/1 switch: present "0"/"1" both win (parse_override
     * keeps the group value only when unset/invalid). */
    parse_override(raw_rate, eff.rate, &eff.rate, &invalid);
    /* ack takes 5 or 20: a present value wins in BOTH cases; unset
     * keeps the group column. */
    if (raw_ack == "5")
        eff.ack = 5;
    else if (raw_ack == "20")
        eff.ack = 20;
    else if (!raw_ack.empty())
        invalid = true;

    if (invalid) {
        printf("WARNING: invalid raw experiment prop value(s): "
               "group=\"%s\" w1=\"%s\" calib=\"%s\" delta=\"%s\" "
               "none=\"%s\" poll=\"%s\" fs_gate=\"%s\" rate=\"%s\" "
               "ack=\"%s\" dc_fix=\"%s\" pll_force=\"%s\" "
               "virt2_read=\"%s\" mute_gate=\"%s\" (group/default "
               "value kept for the invalid field)\n",
               raw_group.c_str(), raw_w1.c_str(), raw_calib.c_str(),
               raw_delta.c_str(), raw_none.c_str(), raw_poll.c_str(),
               raw_gate.c_str(), raw_rate.c_str(), raw_ack.c_str(),
               raw_dc.c_str(), raw_pll.c_str(), raw_virt2.c_str(),
               raw_mgate.c_str());
        ALOGE("invalid raw experiment prop value(s); see stdout");
    }

    *invalid_out = invalid;
    return eff;
}

int mode_push(struct mixer* mixer, int card) {
    bool invalid = false;
    Effective eff = compute_effective(&invalid);
    std::string raw_group = get_prop("persist.vendor.dsp.exp_group", "");
    int failures = 0;

    printf("cs35l41-exp push card=%d name=%s\n", card,
           mixer_get_name(mixer) != nullptr ? mixer_get_name(mixer)
                                            : "(unknown)");
    print_effective("PUSH", raw_group.c_str(), eff, invalid);

    for (int spk = 1; spk <= kNumSpk; spk++) {
        for (size_t i = 0; i < sizeof(kSwitches) / sizeof(kSwitches[0]);
             i++) {
            int want = eff.*(kSwitches[i].field);
            int got = -1;
            int wrc = spk_int_write(mixer, spk, kSwitches[i].suffix, want);
            int rrc = (wrc == 0)
                          ? spk_int_read(mixer, spk, kSwitches[i].suffix,
                                         &got)
                          : -EIO;
            bool ok = (wrc == 0 && rrc == 0 && got == want);
            if (!ok)
                failures++;
            printf("SPK%d %-28s req=%d readback=%d %s\n", spk,
                   kSwitches[i].suffix, want, got,
                   ok ? "OK" : "MISMATCH");
            fflush(stdout);
            if (!ok) {
                ALOGE("SPK%d %s req=%d readback=%d wrc=%d rrc=%d",
                      spk, kSwitches[i].suffix, want, got, wrc, rrc);
            }
        }
    }

    printf("PUSH result: failures=%d invalid_raw=%d\n", failures,
           invalid ? 1 : 0);
    fflush(stdout);
    if (failures != 0 || invalid) {
        ALOGE("push failed failures=%d invalid=%d", failures,
              invalid ? 1 : 0);
        return 1;
    }
    ALOGI("push ok all amps");
    return 0;
}

/* Per-amp read-only snapshot.  Returns bitmask of amps whose
 * CSPL_STATE decoded RUNNING (bit i = SPKi).  Missing/error reads
 * leave the bit clear and are printed distinctly. */
int snapshot_verify(struct mixer* mixer, bool print_detail) {
    int running_mask = 0;
    for (int spk = 1; spk <= kNumSpk; spk++) {
        uint32_t raw = 0xffffffffu;
        int decoded = -1;
        int src = cspl_state_read(mixer, spk, &raw, &decoded);
        int booted = -1;
        int brc = spk_int_read(mixer, spk, "DSP Booted", &booted);
        int dc = -1, pll = -1, mgate = -1, virt2 = -1;
        spk_int_read(mixer, spk, "DSP Debug Dc Fix", &dc);
        spk_int_read(mixer, spk, "DSP Debug Pll Force", &pll);
        spk_int_read(mixer, spk, "DSP Debug Virt2 Read", &virt2);
        spk_int_read(mixer, spk, "DSP Debug Mute Gate", &mgate);

        if (src == 0 && decoded == 0)
            running_mask |= 1 << (spk - 1);

        if (print_detail) {
            if (src == 0) {
                printf("SPK%d CSPL_STATE raw=0x%08x decoded=%d(%s) "
                       "DSP_Booted=%d%s dc_fix=%d pll_force=%d "
                       "virt2_read=%d mute_gate=%d\n",
                       spk, raw, decoded, cspl_state_name(decoded),
                       booted, brc == 0 ? "" : "(missing)", dc, pll,
                       virt2, mgate);
            } else {
                printf("SPK%d CSPL_STATE %s DSP_Booted=%d%s "
                       "dc_fix=%d pll_force=%d virt2_read=%d "
                       "mute_gate=%d\n",
                       spk,
                       src == -ENOENT ? "missing(ENOENT)" : "read-error",
                       booted, brc == 0 ? "" : "(missing)", dc, pll,
                       virt2, mgate);
            }
            fflush(stdout);
        }
        ALOGI("verify SPK%d cspl_rc=%d decoded=%d booted=%d dc=%d "
              "pll=%d virt2=%d mgate=%d",
              spk, src, decoded, booted, dc, pll, virt2, mgate);
    }
    return running_mask;
}

int mode_verify(struct mixer* mixer, int card) {
    printf("cs35l41-exp verify card=%d name=%s (read-only)\n", card,
           mixer_get_name(mixer) != nullptr ? mixer_get_name(mixer)
                                            : "(unknown)");
    int mask = snapshot_verify(mixer, true);
    /* Expected vector through the SAME compute_effective() the
     * push paths use (read-only: no writes, exit code unchanged).
     * Printed so a verify transcript shows both what the props
     * demand and what the kernel holds, per switch below. */
    bool invalid = false;
    Effective eff = compute_effective(&invalid);
    std::string raw_group = get_prop("persist.vendor.dsp.exp_group", "");
    print_effective("VERIFY-EXPECTED", raw_group.c_str(), eff, invalid);
    /* Full switch dump (read-only) for the experiment log. */
    int mismatches = 0;
    for (int spk = 1; spk <= kNumSpk; spk++) {
        printf("SPK%d switches:", spk);
        for (size_t i = 0;
             i < sizeof(kSwitches) / sizeof(kSwitches[0]); i++) {
            int v = -1;
            int rc = spk_int_read(mixer, spk, kSwitches[i].suffix, &v);
            if (rc == 0) {
                printf(" %s=%d", kSwitches[i].suffix, v);
                if (v != eff.*(kSwitches[i].field))
                    mismatches++;
            } else {
                printf(" %s=missing", kSwitches[i].suffix);
                mismatches++;
            }
        }
        printf("\n");
    }
    fflush(stdout);
    printf("VERIFY expected-mismatches=%d invalid_raw=%d\n", mismatches,
           invalid ? 1 : 0);
    printf("VERIFY running_mask=0x%x (%s)\n", mask,
           mask == 0xf ? "ALL-RUNNING" : "NOT-ALL-RUNNING");
    return 0;
}

int mode_release(struct mixer* mixer, int card) {
    printf("cs35l41-exp release card=%d name=%s\n", card,
           mixer_get_name(mixer) != nullptr ? mixer_get_name(mixer)
                                            : "(unknown)");
    printf("release pre-checks (all must pass before any write):\n");
    int mask = snapshot_verify(mixer, true);

    bool ok = (mask == 0xf);
    /* Explicit no-ERROR + gate-closed checks per amp (RUNNING==0
     * already excludes ERROR==1; gate state checked separately). */
    for (int spk = 1; spk <= kNumSpk && ok; spk++) {
        uint32_t raw = 0xffffffffu;
        int decoded = -1;
        int mgate = -1;
        int src = cspl_state_read(mixer, spk, &raw, &decoded);
        int grc = spk_int_read(mixer, spk, "DSP Debug Mute Gate", &mgate);
        if (src != 0 || decoded != 0 || decoded == 1 || grc != 0 ||
            mgate != 1) {
            printf("SPK%d REFUSE: cspl_rc=%d decoded=%d mgate_rc=%d "
                   "mute_gate=%d (want decoded=0 RUNNING, "
                   "mute_gate=1 closed)\n",
                   spk, src, decoded, grc, mgate);
            fflush(stdout);
            ALOGE("release refused at SPK%d", spk);
            ok = false;
        }
    }
    if (!ok) {
        printf("RELEASE REFUSED: no writes performed\n");
        fflush(stdout);
        ALOGE("release refused; mute gate untouched");
        return 1;
    }

    int failures = 0;
    for (int spk = 1; spk <= kNumSpk; spk++) {
        int got = -1;
        int wrc = spk_int_write(mixer, spk, "DSP Debug Mute Gate", 0);
        int rrc = (wrc == 0)
                      ? spk_int_read(mixer, spk, "DSP Debug Mute Gate",
                                     &got)
                      : -EIO;
        bool good = (wrc == 0 && rrc == 0 && got == 0);
        if (!good)
            failures++;
        printf("SPK%d DSP Debug Mute Gate req=0 readback=%d %s\n", spk,
               got, good ? "OK" : "MISMATCH");
        fflush(stdout);
        if (!good)
            ALOGE("SPK%d release write failed wrc=%d rrc=%d got=%d",
                  spk, wrc, rrc, got);
    }
    printf("RELEASE result: failures=%d\n", failures);
    fflush(stdout);
    return failures == 0 ? 0 : 1;
}

void usage(const char* argv0) {
    printf("usage: %s [push|verify|release]\n"
           "  push    (default) apply persist.vendor.dsp.* experiment "
           "vector to all amps\n"
           "  verify  read-only CSPL_STATE/switch dump\n"
           "  release open Mute Gate only if all amps RUNNING\n",
           argv0);
    fflush(stdout);
}

}  // namespace

int main(int argc, char* argv[]) {
    const char* mode = "push";
    if (argc > 1)
        mode = argv[1];
    if (strcmp(mode, "-h") == 0 || strcmp(mode, "--help") == 0 ||
        strcmp(mode, "help") == 0) {
        usage(argv[0]);
        return 0;
    }
    if (strcmp(mode, "push") != 0 && strcmp(mode, "verify") != 0 &&
        strcmp(mode, "release") != 0) {
        fprintf(stderr, "cs35l41-exp: unknown mode \"%s\"\n", mode);
        usage(argv[0]);
        return 1;
    }

    int card = -1;
    /* Push (incl. the no-arg boot run) waits boundedly for codec
     * registration; verify/release open immediately as before.
     * The effective vector is computed inside mode_push(), i.e.
     * after the wait, from the then-current props. */
    struct mixer* mixer =
        (strcmp(mode, "push") == 0) ? open_debug_card_wait(&card)
                                    : open_debug_card(&card);
    if (mixer == nullptr) {
        fprintf(stderr,
                "cs35l41-exp: no usable sound card found (tried "
                "0..%d)\n",
                kMaxSndCard - 1);
        ALOGE("no usable sound card found");
        return 1;
    }
    ALOGI("mode=%s card=%d name=%s", mode, card,
          mixer_get_name(mixer) != nullptr ? mixer_get_name(mixer) : "?");

    int rc;
    if (strcmp(mode, "verify") == 0)
        rc = mode_verify(mixer, card);
    else if (strcmp(mode, "release") == 0)
        rc = mode_release(mixer, card);
    else
        rc = mode_push(mixer, card);

    mixer_close(mixer);
    return rc;
}
