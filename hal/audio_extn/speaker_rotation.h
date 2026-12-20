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

#ifndef SPEAKER_ROTATION_H
#define SPEAKER_ROTATION_H

#include <stdbool.h>

#include "audio_hw.h"

/*
 * Lenovo TB-J716F four-speaker (4x CS35L41) panel-rotation support.
 *
 * The framework sends the panel orientation as the "gsensor_rotation"
 * audio parameter (degrees: 0/90/180/270, or 0xff for "no rotation").
 * This module caches the current angle and programs the per-amplifier
 * CSPL CH_BAL coefficients ("SPK{n} DSP1X protection cd CH_BAL") so the
 * four speakers keep their left/right assignment relative to the user
 * in every panel orientation.  It also restores the stock Cirrus
 * speaker-protection calibration hand-off (persist files ->
 * CAL_R/CAL_STATUS/CAL_CHECKSUM/CAL_AMBIENT mixer controls).
 *
 * The standard "rotation" audio parameter and the platform
 * "Swap channel" path are intentionally untouched: CH_BAL handling is
 * independent of, and never double-applies, the standard swap logic.
 */

/* Cache a gsensor_rotation value (0/90/180/270/0xff) and apply it if a
 * speaker/SPEAKER_SAFE playback route is active.  Repeated sets with the
 * same value are de-duplicated.  Returns 0 on success (including "no
 * active speaker route yet"), -EINVAL for an unexpected value.
 */
int speaker_rotation_set_gsensor(struct audio_device *adev, int gsensor_degree);

/* Re-apply the cached degree.  Callers invoke this when a speaker route
 * is (re)established or a playback stream (re)starts, mirroring the
 * stock re-apply in platform_get_output_snd_device().  Rewrites the
 * CH_BAL coefficients when the route/mode gates pass and all four
 * "SPKn DSP Booted" controls report the protection firmware running;
 * otherwise silently defers to the next event (no sleep, no retry
 * waiting on this hot path).  Returns 0.
 */
int speaker_rotation_apply(struct audio_device *adev);

/* Stock audio_extn_spkr_prot_calib_init() equivalent, asynchronous:
 * starts a background worker that reads the factory calibration values
 * from /mnt/vendor/persist/audio/spk_{1..4}_cal_r and spk_{1..4}_ambient
 * and writes CAL_R/CAL_STATUS/CAL_CHECKSUM/CAL_AMBIENT to the four
 * CS35L41 DSP protection controls (per speaker, only while that
 * speaker's "SPKn DSP Booted" is 1).  The caller never waits.
 * Missing/invalid data is logged and skipped per speaker; never fatal,
 * never generates data.  Returns 0 (worker started, already running,
 * or nothing pending); outcomes are logged by the worker.
 */
int speaker_rotation_calib_init(struct audio_device *adev);

/*
 * DSP test-path requested/active state machine (TB-J716F).
 *
 * requested_path is read ONCE from "persist.vendor.audio.path" by
 * speaker_rotation_init_dsp_path() at platform_init ("dsp" -> DSP,
 * anything else -> ASP) and then cached; the property is never
 * re-read at runtime.  active_path is what platform_init actually
 * loaded: DSP only when requested==DSP AND mixer_paths_dsp.xml
 * resolved AND loaded successfully; every failure (file missing,
 * parse/load failure) falls back to the stock ASP chain and leaves
 * active==ASP.  All runtime path decisions (safety gate, CH_BAL
 * ASP skip, calibration-worker gate) use active_path only.
 *
 * Encodings: speaker paths are returned as int, 1 == DSP, 0 == ASP.
 */
void speaker_rotation_init_dsp_path(void);
int speaker_rotation_dsp_path_requested(void);
void speaker_rotation_set_dsp_path_active(int active_dsp);
/* Contract for audio_hw.c (via platform_speaker_dsp_path_active()):
 * 1 when the DSP mixer variant is the active (actually loaded)
 * path, 0 when ASP is active.  @adev is unused (single HAL-global
 * path state) and may be assumed valid by callers.
 */
int speaker_rotation_dsp_path_active(struct audio_device *adev);
/* Legacy name kept for compatibility: now returns the CACHED
 * requested path (1 == dsp requested), without any property read.
 * Runtime code must use speaker_rotation_dsp_path_active(), not
 * this, to decide the actual path.
 */
bool speaker_rotation_dsp_test_selected(void);

/* Contract for audio_hw.c (via platform_speaker_kick_calibration()):
 * non-blocking kick of the calibration worker; no-op when ASP is
 * active, when nothing is pending, or while a worker is already
 * running (a kick during a run is remembered and honoured when the
 * run finishes, so a DONE->PENDING flip mid-run is not lost).
 */
void speaker_rotation_kick_calibration(struct audio_device *adev);
/* Force semantics: event-class kicks (this API, init, rotation,
 * demotion) always spawn a worker run immediately; only the
 * per-buffer warmup poll kick inside dsp_test_ready is coalescible
 * (rate-limited in calib_kick_for_card). */

/* Safety gate for the DSP test path.  Returns 1 when speaker output
 * may proceed: immediately when ASP is the ACTIVE path (including
 * requested==DSP with an ASP fallback load; zero behaviour
 * change), or when DSP is active and the protection path is fully
 * ready on all four amplifiers -- SPKn PCM Source=DSP, SPKn DSP
 * Booted=1, SPKn DSP1 Firmware=protection, CSPL_STATE==0
 * (CSPL_ST_RUNNING), and calibration DONE bound to the current DSP
 * instance for every speaker.  A DONE whose DSP-instance snapshot
 * went stale (firmware reload / reboot flip) is demoted to PENDING
 * here and rewritten by the worker.  Otherwise kicks the
 * calibration worker, logs the refusal once, and returns 0 so the
 * caller keeps the speaker silent.  There is deliberately no
 * bypass: protection/calibration failures stay silent while DSP is
 * active; recovery is requested=asp + reboot.
 */
int speaker_rotation_dsp_test_ready(struct audio_device *adev);

/* One-shot diagnostic snapshot logged on each DSP warmup timeout
 * (cold path, pure observation: no demote, no kick, no control
 * writes; no-op when ASP is active).  Prints per-speaker PCM
 * Source, DSP Booted, DSP State Booted/Running, firmware, raw
 * CSPL_STATE and calibration state.  Called from audio_hw.c via
 * platform_speaker_log_dsp_state_snapshot(). */
void speaker_rotation_log_dsp_state_snapshot(struct audio_device *adev);

/* R4.5/R4.6/R4.7 DSP debug props: read the persist.vendor.dsp.*
 * experiment props once (exp_group G0..G6 or unset; individual
 * w1/calib_preload/delta_init/none_handshake/state_poll/
 * fs_running_gate/dc_fix/pll_force/virt2_read/mute_gate 0/1
 * overrides; rate_prewrite 0/1 default 1; resume_ack_ms 5/20
 * default 5), compute the effective vector ONCE (defaults ->
 * group vector -> individual overrides; all unset = exact R4.5
 * defaults plus R4.7 kernel defaults), and push all kernel
 * switches to
 * all four amps with readback.  Called by platform_init after
 * the DSP mixer file resolves and before audio_route_init (so
 * the first DSP power-up already uses the experiment config);
 * force_defaults=1 re-pushes the default vector on the ASP
 * fallback path.  Any apply/readback failure re-pushes the
 * effective vector once, then defaults on all amps; persistent
 * failure sets dsp_debug_props_failed and the DSP gate stays
 * closed (mixed configuration never runs).  Returns 0 on clean
 * effective apply, -EIO on fallback/failed-closed/invalid raw. */
int speaker_rotation_apply_dsp_debug_props(struct audio_device *adev,
                                           int force_defaults);

/* Cache the stock "streamtype" classification (0=music, 1=ring,
 * 2=voice_call) from out_set_parameters, mirroring stock
 * cirrus_stream_type_set() selection.  Applied (Delta File choice
 * only) on the next speaker route/start once the DSP path is ready.
 */
void speaker_rotation_set_stream_type(int stream_type);

/* R4.6 P4 delta init, stock cirrus_stream_type_set() hook: called
 * from enable_snd_device() (ordinary branch, before
 * audio_route_apply) for speaker/handset devices.  Strict no-op
 * unless the effective delta_init experiment switch is on; when
 * on, writes the stock two tables per speaker (default:
 * Delta=spk{n}_fast_switch1.txt + Switch Enable=0; type table:
 * Delta=fs1 for music/voice_call, fs2 for ring, Switch
 * Enable=1), Delta always before Enable, with no Booted/PCM-
 * Source gate.  When off, Switch Enable is never written
 * anywhere (exact R4.5 behaviour). */
void speaker_rotation_apply_cirrus_stream_type(struct audio_device *adev);

#endif /* SPEAKER_ROTATION_H */
