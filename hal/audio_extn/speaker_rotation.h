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
 * DSP test-path selection (TB-J716F, stock-parity experiment path).
 *
 * The property "persist.vendor.audio.path" selects which mixer_paths
 * variant platform_init() loads at HAL start: unset / "asp" (default)
 * loads the stock chain ending in mixer_paths.xml (PCM Source=ASP
 * passthrough); "dsp" loads mixer_paths_dsp.xml instead (PCM
 * Source=DSP).  The property is consulted once per HAL start, so a
 * change takes effect after a reboot (or audioserver restart).
 */
bool speaker_rotation_dsp_test_selected(void);

/* Safety gate for the DSP test path.  Returns 1 when speaker output
 * may proceed: immediately when the DSP test path is not selected
 * (ASP default, zero behaviour change), or when it is selected and
 * the protection path is fully ready on all four amplifiers --
 * SPKn PCM Source=DSP, SPKn DSP Booted=1, SPKn DSP1
 * Firmware=protection, CSPL_STATE==0 (CSPL_ST_RUNNING), and the
 * calibration worker has completed (CAL_* written) for every
 * speaker.  Otherwise kicks the calibration worker, logs the refusal
 * once, and returns 0 so the caller keeps the speaker silent.  There
 * is deliberately no bypass: protection/calibration failures stay
 * silent in DSP test mode; recovery is the ASP property + reboot.
 */
int speaker_rotation_dsp_test_ready(struct audio_device *adev);

/* Cache the stock "streamtype" classification (0=music, 1=ring,
 * 2=voicecall) from out_set_parameters, mirroring stock
 * cirrus_stream_type_set() selection.  Applied (Delta File choice
 * only) on the next speaker route/start once the DSP path is ready.
 */
void speaker_rotation_set_stream_type(int stream_type);

#endif /* SPEAKER_ROTATION_H */
