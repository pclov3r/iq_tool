/**
 * @file output/wfmhd.c
 * @brief Hybrid Wideband FM + NRSC5 (HD Radio) output module with smooth
 * physical-radio-style analog/digital blending from a single IQ stream.
 *
 * Architecture:
 *  - Consumes native FM HD Radio CF32 baseband at 744,187.5 Hz.
 *  - Feeds the 744,187.5 Hz IQ directly into libnrsc5 (HD Radio).
 *  - Decimates the exact same IQ 3:1 (248,062.5 Hz) through a sharp Kaiser
 *    anti-aliasing low-pass FIR (~105 kHz cutoff) that rejects the +/-129-200
 *    kHz IBOC digital sidebands before running the full WFM stereo + libredsea
 *    RDS/RBDS demodulator.
 *  - Resamples both paths onto a shared 48 kHz stereo float timeline:
 *      * WFM:   248,062.5 Hz -> 48,000 Hz (on the iq_tool output thread)
 *      * NRSC5:  44,100.0 Hz -> 48,000 Hz (on the libnrsc5 callback thread,
 *        passed into a lock-free SPSC RingBuffer).
 *  - Runs a Silicon Labs Si468x-style 4-state raised-cosine blend engine
 *    (750 ms Analog -> HD1 fade-in after clean-frame hold-off + MER hysteresis;
 *    100 ms HD1 -> Analog fast bailout on sync/decode/MER loss; digital-only
 *    fade-to-silence on HD2-HD8 supplemental programs; bitstream TX gain
 *    alignment + configurable analog time-alignment delay line).
 */

/*
 * WFM Demodulator Original Work Copyright (c) 2017-2022 windytan
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * -----------------------------------------------------------------------------
 *
 * Modifications & Hybrid WFM/HD Engine Copyright (C) 2025-2026 iq_tool
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "app_context.h"
#include "audio_output_functions.h"
#include "config/constants.h"
#include "interleave_functions.h"
#include "log.h"
#include "mem_arena.h"
#include "module.h"
#include "module_registry.h"
#include "platform.h"
#include "ring_buffer.h"
#include "sample_format_table.h"
#include "signal_handler.h"
#include "utilities.h"
#include <complex.h>
#include <ctype.h>
#include <errno.h>
#include <libredsea.h>
#include <liquid.h>
#include <math.h>
#include <nrsc5.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// --- Shared Constants ---
#define WFMHD_SAFE_STR(s) ((s) ? (s) : "(null)")
#define WFMHD_AUDIO_SAMPLE_RATE 48000
#define WFMHD_AUDIO_CHANNELS 2
#define WFMHD_NRSC5_AUDIO_RATE NRSC5_SAMPLE_RATE_AUDIO
#define WFMHD_INPUT_RATE_HZ ((double)NRSC5_SAMPLE_RATE_NATIVE_FM) // 744187.5 Hz
#define WFMHD_DECIM_FACTOR 3U
#define WFMHD_MPX_RATE_HZ (WFMHD_INPUT_RATE_HZ / (double)WFMHD_DECIM_FACTOR) // 248062.5 Hz

// Anti-aliasing + IBOC sideband rejection FIR (passband ~90 kHz, >65 dB stop by 129 kHz)
#define WFMHD_DECIM_FIR_TAPS 99U
#define WFMHD_DECIM_CUTOFF_HZ 105000.0f
#define WFMHD_DECIM_ATTEN_DB 70.0f

// --- WFM Demodulator Constants ---
#define WFMHD_WFM_BUFFER_SIZE 8192
#define WFMHD_PILOT_HZ 19000.0f
#define WFMHD_PLL_BW_HZ 10.0f
#define WFMHD_PILOT_FIR_USEC 740.0f
#define WFMHD_PILOT_FIR_HALFBAND 800.0f
#define WFMHD_AUDIO_FIR_CUTOFF 16500.0f
#define WFMHD_AUDIO_FIR_LEN_USEC 740.0f
#define WFMHD_DEEMPH_ORDER 1
#define WFMHD_STEREO_SEPARATION 1.2f
#define WFMHD_MPX_SCALING_FACTOR 0.15f

// --- HD Radio Blending & Auto Time-Alignment Constants (Si468x AN649) ---
#define WFMHD_DEFAULT_BLEND_IN_MS 2000.0f // Silky dB-tail fade when aligned
#define WFMHD_FALLBACK_BLEND_IN_MS 750.0f // Cap when unaligned fallback is used
#define WFMHD_DEFAULT_BLEND_OUT_MS 100.0f
#define WFMHD_SPS_FADE_IN_MS 250.0f
#define WFMHD_MAX_BLEND_MS 8000.0f
#define WFMHD_DEFAULT_HOLD_FRAMES 16      // ~0.74 s window (matches ~8 s tune-in)
#define WFMHD_MIN_CLEAN_TAIL_FRAMES 4U    // ~185 ms clean tail before blend-in
#define WFMHD_ERROR_BAILOUT_FRAMES 2U
#define WFMHD_MER_ENTER_DB 5.0f           // Real-world QPSK FM HD lock floor
#define WFMHD_MER_EXIT_DB 3.0f            // Hysteresis bailout floor
#define WFMHD_QUALITY_WIN_FRAMES 32U
#define WFMHD_ENTER_GOOD_PCT 80U          // >= 80% clean frames in window to enter
#define WFMHD_EXIT_GOOD_PCT 70U           // < 70% clean frames triggers bailout
#define WFMHD_REACQUIRE_COOLDOWN_SAMPLES (WFMHD_AUDIO_SAMPLE_RATE) // 1.0 s
#define WFMHD_MAX_PROGRAMS 8U
#define WFMHD_HD_RB_SECONDS 2U
#define WFMHD_RING_SECONDS 8U
#define WFMHD_RING_CAPACITY ((size_t)WFMHD_RING_SECONDS * WFMHD_AUDIO_SAMPLE_RATE)
#define WFMHD_MAX_DELAY_MS 7500
#define WFMHD_HD_PREBUFFER_MS 140U
#define WFMHD_HD_BAILOUT_MARGIN_SAMPLES 1024U
#define WFMHD_DELAY_NUDGE_STEP_MS 25
#define WFMHD_DELAY_XFADE_MS 20U
#define WFMHD_MAX_NRSC5_CALLBACK_SAMPLES 16384U

// Two-stage cross-correlator constants (2 kHz coarse + 48 kHz LPF single-sample)
#define WFMHD_ALIGN_DS_FACTOR 24U // 48000 / 24 = 2000 Hz (0.5 ms / sample)
#define WFMHD_ALIGN_DS_RATE (WFMHD_AUDIO_SAMPLE_RATE / WFMHD_ALIGN_DS_FACTOR)
#define WFMHD_ALIGN_WIN_SAMPLES_DS 2000U   // 1.00 s at 2 kHz (zero vocal false-locks)
#define WFMHD_ALIGN_GUIDED_WIN_DS 1000U    // 0.50 s when guided by station common_delay
#define WFMHD_ALIGN_GUIDED_RADIUS_DS 2000U // +/- 1.00 s around common_delay estimate
#define WFMHD_ALIGN_MAX_HIST_SEC 7U
#define WFMHD_ALIGN_MAX_HIST_DS (WFMHD_ALIGN_MAX_HIST_SEC * WFMHD_ALIGN_DS_RATE)
#define WFMHD_ALIGN_INTERVAL_SAMPLES 9600U // Probe every 0.20 s while searching
#define WFMHD_ALIGN_BLIND_DELAY_SAMPLES ((size_t)(4.5 * WFMHD_AUDIO_SAMPLE_RATE))
#define WFMHD_ALIGN_TIMEOUT_SAMPLES (6U * WFMHD_AUDIO_SAMPLE_RATE)
#define WFMHD_ALIGN_INSTANT_CORR 0.72f     // Unmistakable 1-hit lock
#define WFMHD_ALIGN_MIN_CORR 0.28f         // Weak/noisy-FM 2-hit confirmed lock
#define WFMHD_ALIGN_MIN_ZSCORE 5.5f
#define WFMHD_ALIGN_CONFIRM_TOL_SAMPLES 192 // +/- 4.0 ms between 2 consecutive probes
#define WFMHD_ALIGN_MIN_RMS 0.004f
#define WFMHD_FINE_WIN_SAMPLES 16000U      // 0.33 s at 48 kHz (2.5 kHz LPF)
#define WFMHD_FINE_SEARCH_RADIUS 768       // +/- 16.0 ms at 48 kHz
#define WFMHD_COMMON_DELAY_PIPELINE_MS 1930.0 // libnrsc5 internal latency offset

// --- Windows Dynamic NRSC5 Loader (matches nrsc5.c) ---
#ifdef _WIN32
typedef struct {
  void *dll_handle;
  void (*get_version)(const char **version);
  int (*open_pipe)(nrsc5_t **nrsc5);
  void (*close)(nrsc5_t *nrsc5);
  int (*set_mode)(nrsc5_t *nrsc5, int mode);
  void (*set_callback)(nrsc5_t *nrsc5, nrsc5_callback_t callback, void *opaque);
  void (*start)(nrsc5_t *nrsc5);
  void (*stop)(nrsc5_t *nrsc5);
  int (*pipe_samples_cf32)(nrsc5_t *nrsc5, const float *samples,
                           unsigned int length);
  void (*program_type_name)(unsigned int pty, const char **name);
  void (*service_data_type_name)(unsigned int type, const char **name);
  void (*alert_category_name)(unsigned int category, const char **name);
} WfmHdNrsc5WinApi;

static WfmHdNrsc5WinApi s_nrsc5_api = {NULL};

#define nrsc5_get_version s_nrsc5_api.get_version
#define nrsc5_open_pipe s_nrsc5_api.open_pipe
#define nrsc5_close s_nrsc5_api.close
#define nrsc5_set_mode s_nrsc5_api.set_mode
#define nrsc5_set_callback s_nrsc5_api.set_callback
#define nrsc5_start s_nrsc5_api.start
#define nrsc5_stop s_nrsc5_api.stop
#define nrsc5_pipe_samples_cf32 s_nrsc5_api.pipe_samples_cf32
#define nrsc5_program_type_name s_nrsc5_api.program_type_name
#define nrsc5_service_data_type_name s_nrsc5_api.service_data_type_name
#define nrsc5_alert_category_name s_nrsc5_api.alert_category_name

static bool wfmhd_load_nrsc5_dll(void) {
  if (s_nrsc5_api.dll_handle)
    return true;

  static const WinDllSymbol symbols[] = {
      {"nrsc5_get_version", (void **)&s_nrsc5_api.get_version},
      {"nrsc5_open_pipe", (void **)&s_nrsc5_api.open_pipe},
      {"nrsc5_close", (void **)&s_nrsc5_api.close},
      {"nrsc5_set_mode", (void **)&s_nrsc5_api.set_mode},
      {"nrsc5_set_callback", (void **)&s_nrsc5_api.set_callback},
      {"nrsc5_start", (void **)&s_nrsc5_api.start},
      {"nrsc5_stop", (void **)&s_nrsc5_api.stop},
      {"nrsc5_pipe_samples_cf32", (void **)&s_nrsc5_api.pipe_samples_cf32},
      {"nrsc5_program_type_name", (void **)&s_nrsc5_api.program_type_name},
      {"nrsc5_service_data_type_name",
       (void **)&s_nrsc5_api.service_data_type_name},
      {"nrsc5_alert_category_name", (void **)&s_nrsc5_api.alert_category_name},
  };

  s_nrsc5_api.dll_handle = platform_win_load_dll(
      "libnrsc5.dll", symbols, sizeof(symbols) / sizeof(symbols[0]));
  if (!s_nrsc5_api.dll_handle) {
    log_error("WFMHD: 'libnrsc5.dll' is missing in the program folder.");
    log_error("WFMHD: To enable the WFMHD output module, please see "
              "compilation instructions at:");
    log_error(
        "WFMHD:   https://github.com/theori-io/nrsc5#building-for-windows");
    return false;
  }

  return true;
}
#endif

// --- Strict C11 Lock-Free Float Atomic Helpers ---
static inline uint32_t float_to_bits(float value) {
  uint32_t bits = 0;
  memcpy(&bits, &value, sizeof(bits));
  return bits;
}

static inline float bits_to_float(uint32_t bits) {
  float value = 0.0f;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

// --- Enums & Internal Structs ---
typedef enum {
  WFMHD_RDS_RBDS = 0, // US Standard (Default)
  WFMHD_RDS_WORLD     // World RDS Standard
} WfmHdRdsStandard;

typedef enum {
  WFMHD_STEREO_AUTO = 0,
  WFMHD_STEREO_FORCE_MONO,
  WFMHD_STEREO_FORCE_STEREO
} WfmHdStereoMode;

typedef enum {
  WFMHD_BLEND_ANALOG = 0,
  WFMHD_BLEND_TO_HD,
  WFMHD_BLEND_HD,
  WFMHD_BLEND_TO_ANALOG
} WfmHdBlendState;

typedef struct {
  float buffer[WFMHD_WFM_BUFFER_SIZE];
  double sum;
  int index;
} WfmHdRunningAverage;

typedef struct {
  float coeff_B[3 * ((WFMHD_DEEMPH_ORDER + 1) / 2)];
  float coeff_A[3 * ((WFMHD_DEEMPH_ORDER + 1) / 2)];
  iirfilt_rrrf iir_l;
  iirfilt_rrrf iir_r;
} WfmHdDeEmphasis;

typedef struct {
  // Shared Audio Output (accessed ONLY by iq_tool output thread!)
  AudioOutputContext *audio_out;
  ProcessChainMode process_chain_mode;

  // --- WFM Branch (owned exclusively by iq_tool output thread) ---
  firdecim_crcf iq_decim;
  liquid_float_complex decim_carry[WFMHD_DECIM_FACTOR];
  size_t decim_carry_count;
  liquid_float_complex *decim_iq_buffer;
  size_t decim_iq_capacity;

  freqdem fm_demod;
  nco_crcf nco_pilot_approx;
  nco_crcf nco_pilot_exact;
  nco_crcf nco_stereo_subcarrier;
  firfilt_crcf fir_pilot;
  firfilt_rrrf fir_sum;
  firfilt_rrrf fir_diff;
  WfmHdDeEmphasis deemphasis;
  WfmHdRunningAverage pilotnoise;

  msresamp_rrrf wfm_resamp_l;
  msresamp_rrrf wfm_resamp_r;
  float wfm_output_resample_ratio;

  float mpx_samplerate;
  float wfm_gain;
  WfmHdStereoMode stereo_mode;

  float *mpx_buffer;
  float *wfm_audio_l;
  float *wfm_audio_r;
  float *mix_out_l;
  float *mix_out_r;
  size_t mix_buf_capacity;
  int16_t *interleaved_pcm;
  int16_t *mpx_s16_buffer;

  // Shared 48 kHz Analog & HD Alignment History Rings (output thread only)
  size_t ring_capacity;
  float *analog_ring_l;
  float *analog_ring_r;
  uint64_t analog_total_written;
  size_t analog_delay_active_samples;
  size_t analog_delay_prev_samples;
  size_t analog_delay_xfade_remaining;
  size_t analog_delay_xfade_total;

  float *hd_ring_l;
  float *hd_ring_r;
  uint64_t hd_total_pushed;
  uint64_t hd_total_consumed;
  uint64_t hd_clean_end;    // Frozen high-water mark of clean pre-dropout HD audio
  uint64_t hd_last_bad_pos; // Last HD ring position containing an errored frame
  uint32_t last_seen_bad_count;
  int64_t hd_xfade_offset_delta; // signed sample delta from prev read ptr
  size_t hd_xfade_remaining;

  // Auto Time-Alignment Cross-Correlator State (output thread only)
  float *corr_ana_ds;
  float *corr_hd_ds;
  double *corr_prefix_sum;
  double *corr_prefix_sq;
  bool auto_align_enabled;
  bool align_locked;
  bool align_candidate_valid;
  int64_t align_candidate_lag;
  bool cached_lag_valid;
  int64_t cached_lag_samples;
  float cached_polarity;
  float align_corr_peak;
  float hd_polarity;                  // +1.0f or -1.0f
  int64_t aligned_signed_lag_samples; // >0: HD leads Analog; <0: Analog leads HD
  size_t align_search_cooldown;
  size_t align_wait_samples;
  size_t reacquire_cooldown_samples;
  uint32_t locked_sync_epoch;
  uint32_t last_seen_sync_epoch;
  int last_applied_nudge_ms;

  // WFM RDS (output thread only)
  LibRedseaHandle redsea;
  RdsState last_rds_state;
  RdsRTPlusEvent active_rt_plus_tags[66];
  bool active_rt_plus_tags_valid[66];
  size_t rds_display_counter;
  size_t rds_display_threshold;

  // WFM Stats (output thread only)
  size_t stat_counter;
  double accum_mag_sum;
  double accum_mag_sq_sum;
  double accum_pilot_mag_sum;
  double accum_stereo_pct_sum;
  double accum_pilot_err_sq_sum;
  size_t accum_pilot_count;
  size_t stat_rate_threshold;

  // --- Blend Engine State (output thread only) ---
  WfmHdBlendState blend_state;
  float blend_alpha;          // 0.0 = Analog (or silence on SPS), 1.0 = HD
  float blend_in_step;        // per 48 kHz sample step (aligned Analog -> HD1)
  float fallback_blend_step;  // per 48 kHz sample step (unaligned fallback)
  float active_blend_in_step; // step chosen at TO_HD entry
  float blend_out_step;       // per 48 kHz sample step (HD -> Analog/silence)
  float sps_fade_in_step;     // per 48 kHz sample step (Silence -> HD2-HD8)
  float hd_gain_smoothed; // smoothed linear HD gain
  float hd_gain_alpha;    // one-pole smoothing factor (~50 ms)
  float last_hd_l;        // decay-hold sample for glitch-free underrun fade
  float last_hd_r;
  unsigned int last_program_seen;
  size_t hd_prebuffer_samples;
  size_t blend_out_samples;

  // --- NRSC5 Branch (libnrsc5 decoder + callback-thread-exclusive buffers) ---
  nrsc5_t *nrsc5_instance;
  RingBuffer *hd_audio_rb; // Lock-free SPSC: callback thread -> output thread

  msresamp_rrrf hd_resamp_l;
  msresamp_rrrf hd_resamp_r;
  float *hd_cb_in_l;
  float *hd_cb_in_r;
  float *hd_cb_out_l;
  float *hd_cb_out_r;
  float *hd_cb_interleaved;
  size_t hd_cb_out_capacity;

  // NRSC5 Callback-Thread-Only Stats & AAS Path Buffer
  unsigned int cb_last_program;
  bool cb_seen_valid_audio;
  uint32_t cb_frame_history;
  unsigned int cb_frames_in_window;
  float ber_min;
  float ber_max;
  float ber_sum;
  float ber_count;
  unsigned int audio_packets;
  unsigned int audio_packets_valid;
  unsigned int audio_bytes;
  unsigned int audio_errors;
  unsigned int total_audio_errors;
  char filepath_buffer[APP_MAX_PATH_BUFFER];

  // --- Cross-Thread Atomic State (strictly lock-free) ---
  alignas(CACHE_LINE_PADDING) atomic_uint active_program;
  atomic_bool hd_enabled;
  atomic_bool hd_program_switch_requested;
  atomic_int align_nudge_ms; // live '[' / ']' signed offset nudge (ms)

  alignas(CACHE_LINE_PADDING) atomic_bool hd_synchronized;
  atomic_uint_least32_t hd_sync_epoch;
  atomic_uint hd_clean_streak;
  atomic_uint hd_error_streak;
  atomic_uint hd_good_pct;
  atomic_uint hd_window_frames;
  atomic_uint_least32_t hd_bad_frame_counter;
  atomic_int hd_blend_control[WFMHD_MAX_PROGRAMS];
  atomic_uint_least32_t hd_tx_gain_linear_bits[WFMHD_MAX_PROGRAMS];
  atomic_uint hd_common_delay_frames[WFMHD_MAX_PROGRAMS];
  atomic_bool hd_mer_valid;
  atomic_uint_least32_t hd_mer_lower_bits;
  atomic_uint_least32_t hd_mer_upper_bits;
} WfmHdContext;

// --- Module CLI Configuration ---
static struct {
  int program_id;
  char *aas_dir_arg;
  float deemph_us;
  float wfm_gain_val;
  float hd_gain_val;
  WfmHdStereoMode stereo_mode;
  bool force_stereo;
  bool force_mono;
  bool raw_mpx_stdout;
  bool rds_disable;
  WfmHdRdsStandard rds_standard;
  bool use_world_rds;
  bool analog_only;
  bool force_hd;
  bool no_auto_align;
  float blend_in_ms;
  float blend_out_ms;
  float analog_delay_ms;
  float hd_delay_ms;
  int hold_frames;
} s_wfmhd_config = {
    .program_id = 0,
    .aas_dir_arg = NULL,
    .deemph_us = 75.0f,
    .wfm_gain_val = 5.0f,
    .hd_gain_val = 1.0f,
    .stereo_mode = WFMHD_STEREO_AUTO,
    .force_stereo = false,
    .force_mono = false,
    .raw_mpx_stdout = false,
    .rds_disable = false,
    .rds_standard = WFMHD_RDS_RBDS,
    .use_world_rds = false,
    .analog_only = false,
    .force_hd = false,
    .no_auto_align = false,
    .blend_in_ms = WFMHD_DEFAULT_BLEND_IN_MS,
    .blend_out_ms = WFMHD_DEFAULT_BLEND_OUT_MS,
    .analog_delay_ms = 0.0f,
    .hd_delay_ms = -1.0f,
    .hold_frames = WFMHD_DEFAULT_HOLD_FRAMES,
};

// --- WFM DSP Helpers ---

static float wfmhd_angular_freq(float hertz, float sample_rate) {
  return hertz * 2.0f * (float)M_PI / sample_rate;
}

static void wfmhd_normalize_fir_dc_gain(float *coefficients,
                                        unsigned int filter_length) {
  double coefficient_sum = 0.0;
  for (unsigned int tap_index = 0; tap_index < filter_length; tap_index++) {
    coefficient_sum += (double)coefficients[tap_index];
  }
  if (fabs(coefficient_sum) > 1e-12) {
    float normalization_scale = (float)(1.0 / coefficient_sum);
    for (unsigned int tap_index = 0; tap_index < filter_length; tap_index++) {
      coefficients[tap_index] *= normalization_scale;
    }
  }
}

static void wfmhd_running_average_init(WfmHdRunningAverage *running_average) {
  for (int i = 0; i < WFMHD_WFM_BUFFER_SIZE; i++) {
    running_average->buffer[i] = 9.0f;
  }
  running_average->sum = 9.0 * (double)WFMHD_WFM_BUFFER_SIZE;
  running_average->index = 0;
}

static void wfmhd_running_average_push(WfmHdRunningAverage *running_average,
                                       float sample_value) {
  running_average->sum -= (double)running_average->buffer[running_average->index];
  running_average->buffer[running_average->index] = sample_value;
  running_average->sum += (double)sample_value;
  running_average->index = (running_average->index + 1) % WFMHD_WFM_BUFFER_SIZE;
}

static float
wfmhd_running_average_get(const WfmHdRunningAverage *running_average) {
  return (float)(running_average->sum / (double)WFMHD_WFM_BUFFER_SIZE);
}

static void wfmhd_deemphasis_init(WfmHdDeEmphasis *de, float time_constant_us,
                                  float sample_rate) {
  float cutoff =
      (1.0f / (2.0f * (float)M_PI * time_constant_us * 1e-6f)) / sample_rate;

  liquid_iirdes(LIQUID_IIRDES_BUTTER, LIQUID_IIRDES_LOWPASS, LIQUID_IIRDES_SOS,
                WFMHD_DEEMPH_ORDER, cutoff, 0.0f, 10.0f, 10.0f, de->coeff_B,
                de->coeff_A);

  int num_sections = (WFMHD_DEEMPH_ORDER + 1) / 2;
  de->iir_l = iirfilt_rrrf_create_sos(de->coeff_B, de->coeff_A, num_sections);
  de->iir_r = iirfilt_rrrf_create_sos(de->coeff_B, de->coeff_A, num_sections);
}

static void wfmhd_deemphasis_execute(WfmHdDeEmphasis *de, float in_l,
                                     float in_r, float *out_l, float *out_r) {
  iirfilt_rrrf_execute(de->iir_l, in_l, out_l);
  iirfilt_rrrf_execute(de->iir_r, in_r, out_r);
}

static void wfmhd_deemphasis_destroy(WfmHdDeEmphasis *de) {
  if (de->iir_l) {
    iirfilt_rrrf_destroy(de->iir_l);
    de->iir_l = NULL;
  }
  if (de->iir_r) {
    iirfilt_rrrf_destroy(de->iir_r);
    de->iir_r = NULL;
  }
}

static const char *wfmhd_blend_state_name(WfmHdBlendState state) {
  switch (state) {
  case WFMHD_BLEND_ANALOG:
    return "ANALOG";
  case WFMHD_BLEND_TO_HD:
    return "BLENDING->HD";
  case WFMHD_BLEND_HD:
    return "HD";
  case WFMHD_BLEND_TO_ANALOG:
    return "BLENDING->ANALOG";
  default:
    return "UNKNOWN";
  }
}

// --- NRSC5 Callback Helpers (run ONLY on libnrsc5 worker thread) ---

static void wfmhd_update_ber_stats(WfmHdContext *ctx, float cber) {
  ctx->ber_sum += cber;
  ctx->ber_count += 1.0f;
  if (cber < ctx->ber_min)
    ctx->ber_min = cber;
  if (cber > ctx->ber_max)
    ctx->ber_max = cber;

  log_info("WFMHD [HD]: BER: %f, avg: %f, min: %f, max: %f", cber,
           ctx->ber_sum / ctx->ber_count, ctx->ber_min, ctx->ber_max);
}

static void wfmhd_sanitize_aas_filename(const char *raw, char *out,
                                        size_t max_length) {
  size_t j = 0;
  if (!raw || max_length == 0) {
    if (max_length > 0)
      out[0] = '\0';
    return;
  }
  for (size_t i = 0; i < 255 && raw[i] != '\0' && j < (max_length - 1); i++) {
    unsigned char c = (unsigned char)raw[i];
    if (isalnum(c) || c == '.' || c == '-' || c == '_') {
      out[j++] = (char)c;
    }
  }
  out[j] = '\0';
}

static void wfmhd_dump_aas_file(WfmHdContext *ctx,
                                const nrsc5_event_t *event_payload) {
  if (is_shutdown_requested())
    return;

  const char *name_raw = NULL;
  const uint8_t *data = NULL;
  unsigned int size = 0;
  unsigned int number = 0;

  switch (event_payload->event) {
  case NRSC5_EVENT_LOT:
    name_raw = event_payload->lot.name;
    data = event_payload->lot.data;
    size = event_payload->lot.size;
    number = event_payload->lot.lot;
    break;
  case NRSC5_EVENT_HERE_IMAGE:
    name_raw = event_payload->here_image.name;
    data = event_payload->here_image.data;
    size = event_payload->here_image.size;
    if (event_payload->here_image.time_utc) {
      number =
          (unsigned int)platform_timegm(event_payload->here_image.time_utc);
    } else {
      number = (unsigned int)time(NULL);
    }
    break;
  default:
    return;
  }

  if (!name_raw || !data || size == 0)
    return;

  char safe_name[256];
  wfmhd_sanitize_aas_filename(name_raw, safe_name, sizeof(safe_name));

  snprintf(ctx->filepath_buffer, APP_MAX_PATH_BUFFER, "%s/%u_%s",
           s_wfmhd_config.aas_dir_arg, number, safe_name);

  FILE *image_file = platform_file_open_write(ctx->filepath_buffer);
  if (image_file) {
    size_t written = fwrite(data, 1, size, image_file);
    fclose(image_file);
    if (written == size) {
      log_info("WFMHD [HD]: AAS file saved: %s (%u bytes)",
               ctx->filepath_buffer, size);
    }
  } else {
    log_warn("WFMHD [HD]: Failed to save AAS file '%s': %s", safe_name,
             strerror(errno));
  }
}

static unsigned int wfmhd_popcount32(uint32_t v) {
  unsigned int c = 0;
  while (v) {
    v &= (v - 1U);
    c++;
  }
  return c;
}

static void wfmhd_cb_reset_quality(WfmHdContext *ctx) {
  ctx->cb_seen_valid_audio = false;
  ctx->cb_frame_history = 0U;
  ctx->cb_frames_in_window = 0U;
  atomic_store_explicit(&ctx->hd_clean_streak, 0U, memory_order_release);
  atomic_store_explicit(&ctx->hd_error_streak, 0U, memory_order_release);
  atomic_store_explicit(&ctx->hd_good_pct, 0U, memory_order_release);
  atomic_store_explicit(&ctx->hd_window_frames, 0U, memory_order_release);
}

static void wfmhd_nrsc5_event_callback(const nrsc5_event_t *event_payload,
                                       void *opaque) {
  WfmHdContext *ctx = (WfmHdContext *)opaque;
  const char *name_ptr = NULL;
  char time_str[64];

  switch (event_payload->event) {
  case NRSC5_EVENT_LOST_DEVICE:
    atomic_store_explicit(&ctx->hd_synchronized, false, memory_order_release);
    atomic_store_explicit(&ctx->hd_mer_valid, false, memory_order_release);
    wfmhd_cb_reset_quality(ctx);
    log_error("WFMHD [HD]: Lost device synchronization.");
    break;

  case NRSC5_EVENT_SYNC:
    atomic_fetch_add_explicit(&ctx->hd_sync_epoch, 1U, memory_order_acq_rel);
    atomic_store_explicit(&ctx->hd_synchronized, true, memory_order_release);
    atomic_store_explicit(&ctx->hd_mer_valid, false, memory_order_release);
    wfmhd_cb_reset_quality(ctx);
    if (ctx->hd_resamp_l)
      msresamp_rrrf_reset(ctx->hd_resamp_l);
    if (ctx->hd_resamp_r)
      msresamp_rrrf_reset(ctx->hd_resamp_r);
    log_info("WFMHD [HD]: Synchronized");
    log_info("WFMHD [HD]: Frequency offset: %.15g Hz",
             event_payload->sync.freq_offset);
    log_info("WFMHD [HD]: Primary service mode: %d", event_payload->sync.psmi);
    ctx->ber_min = 1.0f;
    ctx->ber_max = 0.0f;
    ctx->ber_sum = 0.0f;
    ctx->ber_count = 0.0f;
    break;

  case NRSC5_EVENT_LOST_SYNC:
    atomic_store_explicit(&ctx->hd_synchronized, false, memory_order_release);
    atomic_store_explicit(&ctx->hd_mer_valid, false, memory_order_release);
    wfmhd_cb_reset_quality(ctx);
    log_info("WFMHD [HD]: Lost synchronization");
    break;

  case NRSC5_EVENT_MER:
    atomic_store_explicit(&ctx->hd_mer_lower_bits,
                          float_to_bits(event_payload->mer.lower),
                          memory_order_relaxed);
    atomic_store_explicit(&ctx->hd_mer_upper_bits,
                          float_to_bits(event_payload->mer.upper),
                          memory_order_relaxed);
    atomic_store_explicit(&ctx->hd_mer_valid, true, memory_order_release);
    log_info("WFMHD [HD]: MER: %.1f dB (lower), %.1f dB (upper)",
             event_payload->mer.lower, event_payload->mer.upper);
    break;

  case NRSC5_EVENT_BER:
    wfmhd_update_ber_stats(ctx, event_payload->ber.cber);
    break;

  case NRSC5_EVENT_HDC:
    if (event_payload->hdc.program ==
        atomic_load_explicit(&ctx->active_program, memory_order_acquire)) {
      ctx->audio_bytes += event_payload->hdc.count;
      ctx->audio_packets++;

      if (event_payload->hdc.flags & NRSC5_PKT_FLAGS_CRC_ERROR) {
        ctx->audio_errors++;
        ctx->total_audio_errors++;
      } else {
        ctx->audio_packets_valid++;
      }

      if (ctx->audio_packets_valid >= 32) {
        float kbps = (float)ctx->audio_bytes * 8.0f *
                     (float)NRSC5_SAMPLE_RATE_AUDIO /
                     (float)NRSC5_AUDIO_FRAME_SAMPLES /
                     (float)ctx->audio_packets_valid / 1000.0f;
        log_info("WFMHD [HD]: Audio bit rate: %.1f kbps", kbps);
        ctx->audio_packets_valid = 0;
        ctx->audio_bytes = 0;
      }

      if (ctx->audio_packets >= 32) {
        if (ctx->audio_errors > 0) {
          log_warn("WFMHD [HD]: Audio CRC errors (recent): %u",
                   ctx->audio_errors);
          log_warn("WFMHD [HD]: Audio CRC errors (total): %u",
                   ctx->total_audio_errors);
        }
        ctx->audio_packets = 0;
        ctx->audio_errors = 0;
      }
    }
    break;

  case NRSC5_EVENT_AUDIO: {
    unsigned int active_prog =
        atomic_load_explicit(&ctx->active_program, memory_order_acquire);
    if (active_prog != ctx->cb_last_program) {
      ctx->cb_last_program = active_prog;
      if (ctx->hd_resamp_l)
        msresamp_rrrf_reset(ctx->hd_resamp_l);
      if (ctx->hd_resamp_r)
        msresamp_rrrf_reset(ctx->hd_resamp_r);
      wfmhd_cb_reset_quality(ctx);
      ctx->audio_packets = 0;
      ctx->audio_packets_valid = 0;
      ctx->audio_bytes = 0;
      ctx->audio_errors = 0;
    }
    if (event_payload->audio.program != active_prog)
      break;

    bool has_error =
        (event_payload->audio.flags &
         (NRSC5_AUDIO_FLAGS_DECODING_ERROR | NRSC5_AUDIO_FLAGS_UNAVAILABLE)) !=
        0;

    // Ignore initial startup UNAVAILABLE/error frames before the first decoded
    // audio frame arrives in a sync epoch so startup fill doesn't pollute Q% or
    // inject leading silence into the alignment ring.
    if (!ctx->cb_seen_valid_audio) {
      if (has_error || !event_payload->audio.data ||
          event_payload->audio.count < 2) {
        break;
      }
      ctx->cb_seen_valid_audio = true;
    }

    // Update 32-frame sliding-window quality score (tolerates isolated FEC hits)
    ctx->cb_frame_history =
        (ctx->cb_frame_history << 1U) | (has_error ? 0U : 1U);
    if (ctx->cb_frames_in_window < WFMHD_QUALITY_WIN_FRAMES)
      ctx->cb_frames_in_window++;
    uint32_t mask = (ctx->cb_frames_in_window >= 32U)
                        ? 0xFFFFFFFFU
                        : ((1U << ctx->cb_frames_in_window) - 1U);
    unsigned int good_bits = wfmhd_popcount32(ctx->cb_frame_history & mask);
    unsigned int good_pct = (good_bits * 100U) / ctx->cb_frames_in_window;

    // Preserve exact 48 kHz timeline even on errored/PLC frames so isolated
    // glitches never drift HD1 out of alignment with Analog WFM.
    size_t stereo_frames = 0;
    if (event_payload->audio.data && event_payload->audio.count >= 2) {
      stereo_frames = event_payload->audio.count / 2U;
      if (stereo_frames > WFMHD_MAX_NRSC5_CALLBACK_SAMPLES)
        stereo_frames = WFMHD_MAX_NRSC5_CALLBACK_SAMPLES;
      const int16_t *pcm = event_payload->audio.data;
      const float inv_s16 = 1.0f / 32768.0f;
      for (size_t i = 0; i < stereo_frames; i++) {
        ctx->hd_cb_in_l[i] = (float)pcm[i * 2U] * inv_s16;
        ctx->hd_cb_in_r[i] = (float)pcm[i * 2U + 1U] * inv_s16;
      }
    } else if (has_error) {
      stereo_frames = NRSC5_AUDIO_FRAME_SAMPLES;
      memset(ctx->hd_cb_in_l, 0, stereo_frames * sizeof(float));
      memset(ctx->hd_cb_in_r, 0, stereo_frames * sizeof(float));
    }

    if (stereo_frames > 0) {
      unsigned int out_l_count = 0;
      unsigned int out_r_count = 0;
      msresamp_rrrf_execute(ctx->hd_resamp_l, ctx->hd_cb_in_l,
                            (unsigned int)stereo_frames, ctx->hd_cb_out_l,
                            &out_l_count);
      msresamp_rrrf_execute(ctx->hd_resamp_r, ctx->hd_cb_in_r,
                            (unsigned int)stereo_frames, ctx->hd_cb_out_r,
                            &out_r_count);

      unsigned int out_frames =
          (out_l_count < out_r_count) ? out_l_count : out_r_count;
      if (out_frames > ctx->hd_cb_out_capacity)
        out_frames = (unsigned int)ctx->hd_cb_out_capacity;

      if (out_frames > 0) {
        for (unsigned int i = 0; i < out_frames; i++) {
          ctx->hd_cb_interleaved[i * 2U] = ctx->hd_cb_out_l[i];
          ctx->hd_cb_interleaved[i * 2U + 1U] = ctx->hd_cb_out_r[i];
        }
        ring_buffer_write(ctx->hd_audio_rb, ctx->hd_cb_interleaved,
                          (size_t)out_frames * 2U * sizeof(float));
      }
    }

    if (has_error) {
      atomic_store_explicit(&ctx->hd_clean_streak, 0U, memory_order_release);
      atomic_fetch_add_explicit(&ctx->hd_error_streak, 1U,
                                memory_order_acq_rel);
      atomic_fetch_add_explicit(&ctx->hd_bad_frame_counter, 1U,
                                memory_order_acq_rel);
    } else {
      atomic_store_explicit(&ctx->hd_error_streak, 0U, memory_order_release);
      unsigned int prev_clean =
          atomic_load_explicit(&ctx->hd_clean_streak, memory_order_relaxed);
      if (prev_clean < 1000000U) {
        atomic_store_explicit(&ctx->hd_clean_streak, prev_clean + 1U,
                              memory_order_release);
      }
    }
    atomic_store_explicit(&ctx->hd_good_pct, good_pct, memory_order_release);
    atomic_store_explicit(&ctx->hd_window_frames, ctx->cb_frames_in_window,
                          memory_order_release);
    break;
  }

  case NRSC5_EVENT_ID3:
    if (event_payload->id3.program ==
        atomic_load_explicit(&ctx->active_program, memory_order_acquire)) {
      if (event_payload->id3.title)
        log_info("WFMHD [HD]: Title: %s", event_payload->id3.title);
      if (event_payload->id3.artist)
        log_info("WFMHD [HD]: Artist: %s", event_payload->id3.artist);
      if (event_payload->id3.album)
        log_info("WFMHD [HD]: Album: %s", event_payload->id3.album);
      if (event_payload->id3.genre)
        log_info("WFMHD [HD]: Genre: %s", event_payload->id3.genre);
      if (event_payload->id3.xhdr.param >= 0) {
        log_info("WFMHD [HD]: XHDR: %d %08X %d", event_payload->id3.xhdr.param,
                 event_payload->id3.xhdr.mime, event_payload->id3.xhdr.lot);
      }
    }
    break;

  case NRSC5_EVENT_SIG:
    for (nrsc5_sig_service_t *svc = event_payload->sig.services; svc != NULL;
         svc = svc->next) {
      log_info("WFMHD [HD]: SIG Service: type=%s number=%d name=%s",
               svc->type == NRSC5_SIG_SERVICE_AUDIO ? "audio" : "data",
               svc->number, WFMHD_SAFE_STR(svc->name));
      for (nrsc5_sig_component_t *comp = svc->components; comp != NULL;
           comp = comp->next) {
        if (comp->type == NRSC5_SIG_SERVICE_AUDIO) {
          log_info("WFMHD [HD]:   Audio component: id=%d port=%04X type=%d "
                   "mime=%08X",
                   comp->id, comp->audio.port, comp->audio.type,
                   comp->audio.mime);
        } else {
          log_info("WFMHD [HD]:   Data component: id=%d port=%04X "
                   "service_data_type=%d type=%d mime=%08X",
                   comp->id, comp->data.port, comp->data.service_data_type,
                   comp->data.type, comp->data.mime);
        }
      }
    }
    break;

  case NRSC5_EVENT_STATION_NAME:
    log_info("WFMHD [HD]: Station name: %s",
             WFMHD_SAFE_STR(event_payload->station_name.name));
    break;

  case NRSC5_EVENT_STATION_SLOGAN:
    log_info("WFMHD [HD]: Slogan: %s",
             WFMHD_SAFE_STR(event_payload->station_slogan.slogan));
    break;

  case NRSC5_EVENT_STATION_MESSAGE:
    log_info("WFMHD [HD]: Message: %s",
             WFMHD_SAFE_STR(event_payload->station_message.message));
    break;

  case NRSC5_EVENT_STATION_ID:
    log_info("WFMHD [HD]: Country: %s, FCC facility ID: %d",
             WFMHD_SAFE_STR(event_payload->station_id.country_code),
             event_payload->station_id.fcc_facility_id);
    break;

  case NRSC5_EVENT_STATION_LOCATION:
    log_info("WFMHD [HD]: Station location: %.4f, %.4f, %dm",
             event_payload->station_location.latitude,
             event_payload->station_location.longitude,
             event_payload->station_location.altitude);
    break;

  case NRSC5_EVENT_AUDIO_SERVICE_DESCRIPTOR:
    nrsc5_program_type_name(event_payload->asd.type, &name_ptr);
    log_info("WFMHD [HD]: Audio program %u: %s, type: %s, sound experience %u",
             event_payload->asd.program,
             event_payload->asd.access == NRSC5_ACCESS_PUBLIC ? "public"
                                                              : "restricted",
             WFMHD_SAFE_STR(name_ptr), event_payload->asd.sound_exp);
    break;

  case NRSC5_EVENT_DATA_SERVICE_DESCRIPTOR:
    nrsc5_service_data_type_name(event_payload->dsd.type, &name_ptr);
    log_info("WFMHD [HD]: Data service: %s, type: %s, MIME type %03x",
             event_payload->dsd.access == NRSC5_ACCESS_PUBLIC ? "public"
                                                              : "restricted",
             WFMHD_SAFE_STR(name_ptr), event_payload->dsd.mime_type);
    break;

  case NRSC5_EVENT_AUDIO_SERVICE:
    nrsc5_program_type_name(event_payload->audio_service.type, &name_ptr);
    log_info("WFMHD [HD]: Audio service %u: %s, type: %s, codec: %u, blend: "
             "%u, gain: %d dB, delay: %u, latency: %u",
             event_payload->audio_service.program,
             event_payload->audio_service.access == NRSC5_ACCESS_PUBLIC
                 ? "public"
                 : "restricted",
             WFMHD_SAFE_STR(name_ptr), event_payload->audio_service.codec_mode,
             event_payload->audio_service.blend_control,
             event_payload->audio_service.digital_audio_gain,
             event_payload->audio_service.common_delay,
             event_payload->audio_service.latency);

    // Cache SY_IDD_1017s blend control & TX gain per program (0-7)
    if (event_payload->audio_service.program < WFMHD_MAX_PROGRAMS) {
      unsigned int prog_idx = event_payload->audio_service.program;
      int clamped_db = event_payload->audio_service.digital_audio_gain;
      if (clamped_db < -24)
        clamped_db = -24;
      if (clamped_db > 12)
        clamped_db = 12;
      float linear_gain = powf(10.0f, (float)clamped_db / 20.0f);
      atomic_store_explicit(&ctx->hd_blend_control[prog_idx],
                            (int)event_payload->audio_service.blend_control,
                            memory_order_release);
      atomic_store_explicit(&ctx->hd_tx_gain_linear_bits[prog_idx],
                            float_to_bits(linear_gain), memory_order_release);
      atomic_store_explicit(&ctx->hd_common_delay_frames[prog_idx],
                            event_payload->audio_service.common_delay,
                            memory_order_release);
    }
    break;

  case NRSC5_EVENT_EMERGENCY_ALERT:
    if (event_payload->emergency_alert.message) {
      char alert_buffer[1024];
      int offset = 0;
      offset += snprintf(alert_buffer + offset, sizeof(alert_buffer) - offset,
                         "Category=[");
      if (event_payload->emergency_alert.category1 >= 1) {
        nrsc5_alert_category_name(event_payload->emergency_alert.category1,
                                  &name_ptr);
        offset += snprintf(alert_buffer + offset, sizeof(alert_buffer) - offset,
                           "%s", WFMHD_SAFE_STR(name_ptr));
      }
      if (event_payload->emergency_alert.category2 >= 1) {
        nrsc5_alert_category_name(event_payload->emergency_alert.category2,
                                  &name_ptr);
        offset += snprintf(alert_buffer + offset, sizeof(alert_buffer) - offset,
                           ", %s", WFMHD_SAFE_STR(name_ptr));
      }
      offset +=
          snprintf(alert_buffer + offset, sizeof(alert_buffer) - offset, "] ");

      const char *format_label = NULL;
      switch (event_payload->emergency_alert.location_format) {
      case NRSC5_LOCATION_FORMAT_SAME:
        format_label = "SAME=";
        break;
      case NRSC5_LOCATION_FORMAT_FIPS:
        format_label = "FIPS=";
        break;
      case NRSC5_LOCATION_FORMAT_ZIP:
        format_label = "ZIP=";
        break;
      default:
        break;
      }
      if (format_label) {
        offset += snprintf(alert_buffer + offset, sizeof(alert_buffer) - offset,
                           "%s", format_label);
      }
      offset +=
          snprintf(alert_buffer + offset, sizeof(alert_buffer) - offset, "[");
      for (int i = 0; i < event_payload->emergency_alert.num_locations &&
                      (size_t)offset < sizeof(alert_buffer) - 16;
           i++) {
        if (i > 0) {
          offset += snprintf(alert_buffer + offset,
                             sizeof(alert_buffer) - offset, ", ");
        }
        offset += snprintf(alert_buffer + offset, sizeof(alert_buffer) - offset,
                           "%d", event_payload->emergency_alert.locations[i]);
      }
      offset +=
          snprintf(alert_buffer + offset, sizeof(alert_buffer) - offset, "]");
      log_info("WFMHD [HD]: Alert: %s %s", alert_buffer,
               WFMHD_SAFE_STR(event_payload->emergency_alert.message));
    } else {
      log_info("WFMHD [HD]: Alert ended");
    }
    break;

  case NRSC5_EVENT_HERE_IMAGE:
    if (event_payload->here_image.time_utc) {
      strftime(time_str, sizeof(time_str), "%Y-%m-%dT%H:%M:%SZ",
               event_payload->here_image.time_utc);
    } else {
      snprintf(time_str, sizeof(time_str), "UNKNOWN_TIME");
    }
    log_info("WFMHD [HD]: HERE Image: type=%s, seq=%d, n1=%d, n2=%d, time=%s, "
             "name=%s, size=%u",
             event_payload->here_image.image_type == NRSC5_HERE_IMAGE_TRAFFIC
                 ? "TRAFFIC"
                 : "WEATHER",
             event_payload->here_image.seq, event_payload->here_image.n1,
             event_payload->here_image.n2, time_str,
             WFMHD_SAFE_STR(event_payload->here_image.name),
             event_payload->here_image.size);
    if (s_wfmhd_config.aas_dir_arg)
      wfmhd_dump_aas_file(ctx, event_payload);
    break;

  case NRSC5_EVENT_LOT:
    if (event_payload->lot.expiry_utc) {
      strftime(time_str, sizeof(time_str), "%Y-%m-%dT%H:%M:%SZ",
               event_payload->lot.expiry_utc);
    } else {
      snprintf(time_str, sizeof(time_str), "UNKNOWN_TIME");
    }
    log_info("WFMHD [HD]: LOT file: port=%04X lot=%u name=%s size=%u "
             "mime=%08X expiry=%s",
             event_payload->lot.component ? event_payload->lot.component->data.port
                                          : event_payload->lot.port,
             event_payload->lot.lot, WFMHD_SAFE_STR(event_payload->lot.name),
             event_payload->lot.size, event_payload->lot.mime, time_str);
    if (s_wfmhd_config.aas_dir_arg)
      wfmhd_dump_aas_file(ctx, event_payload);
    break;

  case NRSC5_EVENT_EXCITER_INFO:
    log_info("WFMHD [HD]: Exciter: manufacturer=%s, core=%d.%d.%d.%d, "
             "status=%d, importer=%s",
             WFMHD_SAFE_STR(event_payload->exciter_info.manufacturer_id),
             event_payload->exciter_info.core_version[0],
             event_payload->exciter_info.core_version[1],
             event_payload->exciter_info.core_version[2],
             event_payload->exciter_info.core_version[3],
             event_payload->exciter_info.core_status,
             event_payload->exciter_info.importer_connected ? "connected"
                                                            : "disconnected");
    break;

  case NRSC5_EVENT_IMPORTER_INFO:
    log_info("WFMHD [HD]: Importer: manufacturer=%s, core=%d.%d.%d.%d, "
             "status=%d",
             WFMHD_SAFE_STR(event_payload->importer_info.manufacturer_id),
             event_payload->importer_info.core_version[0],
             event_payload->importer_info.core_version[1],
             event_payload->importer_info.core_version[2],
             event_payload->importer_info.core_version[3],
             event_payload->importer_info.manufacturer_status);
    break;

  case NRSC5_EVENT_LEAP_SECOND_OFFSET:
    log_info("WFMHD [HD]: GPS Leap Seconds: current=%d, pending=%d (ALFN=%u)",
             event_payload->leap_second_offset.current_offset,
             event_payload->leap_second_offset.pending_offset,
             event_payload->leap_second_offset.pending_alfn);
    break;

  case NRSC5_EVENT_LOCAL_TIME:
    log_info("WFMHD [HD]: Local Time: offset=%d min, regional DST=%d, local "
             "DST=%d, DST schedule=%d",
             event_payload->local_time.utc_offset,
             event_payload->local_time.dst_regional,
             event_payload->local_time.dst_local,
             event_payload->local_time.dst_schedule);
    break;

  default:
    break;
  }
}

// --- WFM Demodulation & RDS Helpers (run ONLY on iq_tool output thread) ---

static unsigned int wfmhd_decimate_iq_for_wfm(WfmHdContext *ctx,
                                              const ComplexFloat *input_iq,
                                              unsigned int num_frames) {
  const liquid_float_complex *in_ptr = (const liquid_float_complex *)input_iq;
  unsigned int out_count = 0;
  unsigned int idx = 0;

  // Complete any partial 3-sample group carried over from the previous chunk
  if (ctx->decim_carry_count > 0) {
    while (ctx->decim_carry_count < WFMHD_DECIM_FACTOR && idx < num_frames) {
      ctx->decim_carry[ctx->decim_carry_count++] = in_ptr[idx++];
    }
    if (ctx->decim_carry_count == WFMHD_DECIM_FACTOR) {
      if (out_count < ctx->decim_iq_capacity) {
        firdecim_crcf_execute(ctx->iq_decim, ctx->decim_carry,
                              &ctx->decim_iq_buffer[out_count++]);
      }
      ctx->decim_carry_count = 0;
    }
  }

  // Process full 3-sample triples cleanly
  unsigned int remaining = num_frames - idx;
  unsigned int full_triples = remaining / WFMHD_DECIM_FACTOR;
  if (full_triples > 0) {
    if (out_count + full_triples > ctx->decim_iq_capacity) {
      full_triples = (unsigned int)(ctx->decim_iq_capacity - out_count);
    }
    for (unsigned int t = 0; t < full_triples; t++) {
      liquid_float_complex triple[WFMHD_DECIM_FACTOR];
      triple[0] = in_ptr[idx++];
      triple[1] = in_ptr[idx++];
      triple[2] = in_ptr[idx++];
      firdecim_crcf_execute(ctx->iq_decim, triple,
                            &ctx->decim_iq_buffer[out_count++]);
    }
  }

  // Save 0-2 leftover samples for the next chunk
  while (idx < num_frames && ctx->decim_carry_count < WFMHD_DECIM_FACTOR) {
    ctx->decim_carry[ctx->decim_carry_count++] = in_ptr[idx++];
  }

  return out_count;
}

static void wfmhd_demod_fm_to_mpx(WfmHdContext *ctx, unsigned int mpx_frames) {
  for (unsigned int k = 0; k < mpx_frames; k++) {
    float mag = cabsf(ctx->decim_iq_buffer[k]);
    ctx->accum_mag_sum += mag;
    ctx->accum_mag_sq_sum += (mag * mag);
  }
  ctx->stat_counter += mpx_frames;

  freqdem_demodulate_block(ctx->fm_demod, ctx->decim_iq_buffer, mpx_frames,
                           ctx->mpx_buffer);

  if (s_wfmhd_config.raw_mpx_stdout && ctx->mpx_s16_buffer) {
    for (unsigned int k = 0; k < mpx_frames; k++) {
      float sample = ctx->mpx_buffer[k] * 32767.0f;
      if (sample > 32767.0f)
        sample = 32767.0f;
      if (sample < -32768.0f)
        sample = -32768.0f;
      ctx->mpx_s16_buffer[k] = (int16_t)sample;
    }
    fwrite(ctx->mpx_s16_buffer, sizeof(int16_t), mpx_frames, stdout);
  }
}

static void wfmhd_log_rds_data(WfmHdContext *ctx, RdsState *current) {
  char clean_rt[65];
  for (int i = 0; i < 64; i++) {
    char c = current->radiotext[i];
    if (c == 0x0D) {
      clean_rt[i] = '\0';
      break;
    }
    clean_rt[i] = c ? c : ' ';
  }
  clean_rt[64] = '\0';

  char clean_ps[9];
  for (int i = 0; i < 8; i++) {
    char c = current->ps_name[i];
    if (c == 0x0D) {
      clean_ps[i] = '\0';
      break;
    }
    clean_ps[i] = c ? c : ' ';
  }
  clean_ps[8] = '\0';

  char clean_ptyn[9];
  for (int i = 0; i < 8; i++) {
    char c = current->pty_name[i];
    if (c == 0x0D) {
      clean_ptyn[i] = '\0';
      break;
    }
    clean_ptyn[i] = c ? c : ' ';
  }
  clean_ptyn[8] = '\0';

  size_t rt_len = strlen(clean_rt);
  while (rt_len > 0 && clean_rt[rt_len - 1] == ' ')
    clean_rt[--rt_len] = '\0';
  size_t ps_len = strlen(clean_ps);
  while (ps_len > 0 && clean_ps[ps_len - 1] == ' ')
    clean_ps[--ps_len] = '\0';
  size_t ptyn_len = strlen(clean_ptyn);
  while (ptyn_len > 0 && clean_ptyn[ptyn_len - 1] == ' ')
    clean_ptyn[--ptyn_len] = '\0';

  char *rt_ptr = clean_rt;
  while (*rt_ptr == ' ')
    rt_ptr++;
  char *ps_ptr = clean_ps;
  while (*ps_ptr == ' ')
    ps_ptr++;

  const char *rds_tag = current->is_rbds ? "RBDS" : "RDS";
  char main_af_buffer[128] = "";
  if (current->alt_freq_count > 0) {
    int af_off = snprintf(main_af_buffer, sizeof(main_af_buffer), "AF: ");
    for (int f = 0; f < current->alt_freq_count &&
                    (size_t)af_off < sizeof(main_af_buffer) - 10;
         f++) {
      af_off += snprintf(main_af_buffer + af_off,
                         sizeof(main_af_buffer) - (size_t)af_off, "%.1f%s",
                         current->alt_freqs[f] / 1000.0,
                         (f < current->alt_freq_count - 1) ? ", " : "");
    }
  }

  char iso_buffer[32] = "";
  if (current->country_code[0] != '\0' && current->country_code[0] != '-') {
    snprintf(iso_buffer, sizeof(iso_buffer), " | ECC: %s",
             current->country_code);
  }
  char ptyn_buffer[32] = "";
  if (ptyn_len > 0) {
    snprintf(ptyn_buffer, sizeof(ptyn_buffer), " | PTYN: %s", clean_ptyn);
  }

  if (s_wfmhd_config.rds_standard == WFMHD_RDS_RBDS &&
      current->callsign[0] != '\0') {
    log_info("WFMHD [%s]: PI: %04X | CALL: %s%s", rds_tag, current->pi_code,
             current->callsign, iso_buffer);
  } else {
    log_info("WFMHD [%s]: PI: %04X%s", rds_tag, current->pi_code, iso_buffer);
  }

  if (main_af_buffer[0] != '\0') {
    log_info("WFMHD [%s]: %s", rds_tag, main_af_buffer);
  }

  int has_tmc = 0;
  for (int i = 0; i < 32; i++) {
    if (current->oda_app_for_group[i] == 0xCD46 ||
        current->oda_app_for_group[i] == 0xCD47) {
      has_tmc = 1;
      break;
    }
  }

  log_info("WFMHD [%s]: FLAGS: TP: %d | TA: %d | MS: %d | ST: %d | CMP: %d | "
           "DYN: %d | TMC: %d",
           rds_tag, current->tp, current->ta, current->is_music,
           current->stereo, current->compressed, current->dynamic, has_tmc);

  log_info("WFMHD [%s]: PTY: %s%s", rds_tag, current->program_type,
           ptyn_buffer);

  if (ps_ptr[0] != '\0') {
    char utf8_ps[32];
    libredsea_utility_translate_to_utf8(ps_ptr, utf8_ps, sizeof(utf8_ps));
    log_info("WFMHD [%s]: PS: %s", rds_tag, utf8_ps);
  }

  if (rt_ptr[0] != '\0') {
    char utf8_rt[256];
    libredsea_utility_translate_to_utf8(rt_ptr, utf8_rt, sizeof(utf8_rt));
    log_info("WFMHD [%s]: RT: %s", rds_tag, utf8_rt);
  }

  if (strcmp(current->radiotext, ctx->last_rds_state.radiotext) != 0) {
    memset(ctx->active_rt_plus_tags_valid, 0,
           sizeof(ctx->active_rt_plus_tags_valid));
  }
  for (int e = 0; e < current->rt_plus_event_count; e++) {
    RdsRTPlusEvent *ev = &current->rt_plus_events[e];
    if (ev->content_type < 66 && ev->text[0] != '\0') {
      size_t t_len = strlen(ev->text);
      while (t_len > 0 &&
             (ev->text[t_len - 1] == ' ' || ev->text[t_len - 1] == '\r')) {
        ev->text[--t_len] = '\0';
      }
      ctx->active_rt_plus_tags[ev->content_type] = *ev;
      ctx->active_rt_plus_tags_valid[ev->content_type] = true;
    }
  }
  for (int i = 0; i < 66; i++) {
    if (ctx->active_rt_plus_tags_valid[i]) {
      log_info("WFMHD [%s]: RT+: %s = %s", rds_tag,
               libredsea_get_rt_plus_tag_name(i),
               ctx->active_rt_plus_tags[i].text);
    }
  }

  if (current->clock_time[0] != '\0' &&
      strcmp(current->clock_time, ctx->last_rds_state.clock_time) != 0) {
    log_info("WFMHD [%s]: CT: %s", rds_tag, current->clock_time);
  }

  for (int e = 0; e < current->tmc_event_count; e++) {
    RdsTmcEvent *ev = &current->tmc_events[e];
    bool is_dup = false;
    for (int i = 0; i < e; i++) {
      if (current->tmc_events[i].location_id == ev->location_id &&
          current->tmc_events[i].event_code == ev->event_code &&
          current->tmc_events[i].supplementary_code == ev->supplementary_code) {
        is_dup = true;
        break;
      }
    }
    for (int i = 0; i < ctx->last_rds_state.tmc_event_count; i++) {
      if (ctx->last_rds_state.tmc_events[i].location_id == ev->location_id &&
          ctx->last_rds_state.tmc_events[i].event_code == ev->event_code &&
          ctx->last_rds_state.tmc_events[i].supplementary_code ==
              ev->supplementary_code) {
        is_dup = true;
        break;
      }
    }
    if (is_dup)
      continue;
    if (ev->supplementary_code > 0) {
      log_info("WFMHD [%s]: TMC: Location: %u | Event: %u %s | Supplemental: "
               "%u %s | Extent: %d | Dir: %d | Div: %d | Dur: %d",
               rds_tag, ev->location_id, ev->event_code, ev->event_description,
               ev->supplementary_code,
               get_tmc_supplementary_description(ev->supplementary_code),
               ev->extent, ev->direction, ev->diversion_advised, ev->duration);
    } else {
      log_info("WFMHD [%s]: TMC: Location: %u | Event: %u %s | Extent: %d | "
               "Dir: %d | Div: %d | Dur: %d",
               rds_tag, ev->location_id, ev->event_code, ev->event_description,
               ev->extent, ev->direction, ev->diversion_advised, ev->duration);
    }
  }

  for (int e = 0; e < current->tdc_event_count; e++) {
    RdsTdcEvent *ev = &current->tdc_events[e];
    if (ev->data_length == 4) {
      log_info("WFMHD [%s]: TDC (5A): Channel=%u | Hex=%02X %02X %02X %02X",
               rds_tag, ev->channel, ev->data[0], ev->data[1], ev->data[2],
               ev->data[3]);
    } else {
      log_info("WFMHD [%s]: TDC (5B): Channel=%u | Hex=%02X %02X", rds_tag,
               ev->channel, ev->data[0], ev->data[1]);
    }
  }

  for (int e = 0; e < current->iha_event_count; e++) {
    RdsIhaEvent *ev = &current->iha_events[e];
    if (ev->data_length == 4) {
      log_info("WFMHD [%s]: IHA (6A): Addr=%u | Hex=%02X %02X %02X %02X",
               rds_tag, ev->address, ev->data[0], ev->data[1], ev->data[2],
               ev->data[3]);
    } else {
      log_info("WFMHD [%s]: IHA (6B): Addr=%u | Hex=%02X %02X", rds_tag,
               ev->address, ev->data[0], ev->data[1]);
    }
  }

  libredsea_clear_events(ctx->redsea);

  for (int i = 0; i < MAX_EON_NETWORKS; i++) {
    if (current->eon.networks[i].is_valid &&
        current->eon.networks[i].is_update) {
      bool changed = false;
      RdsEonNetwork *cur_net = &current->eon.networks[i];
      RdsEonNetwork *last_net = &ctx->last_rds_state.eon.networks[i];
      if (!last_net->is_valid || cur_net->pi != last_net->pi ||
          strcmp(cur_net->ps, last_net->ps) != 0 ||
          cur_net->tp != last_net->tp || cur_net->ta != last_net->ta ||
          cur_net->pty != last_net->pty ||
          cur_net->mapped_freq_khz != last_net->mapped_freq_khz ||
          cur_net->alt_freq_count != last_net->alt_freq_count) {
        changed = true;
      } else {
        for (int f = 0; f < cur_net->alt_freq_count; f++) {
          if (cur_net->alt_freqs[f] != last_net->alt_freqs[f]) {
            changed = true;
            break;
          }
        }
      }
      if (!changed)
        continue;
      char af_buffer[128] = "";
      if (cur_net->mapped_freq_khz > 0) {
        snprintf(af_buffer, sizeof(af_buffer), " | AF=%.1f",
                 cur_net->mapped_freq_khz / 1000.0);
      } else if (cur_net->alt_freq_count > 0) {
        int af_off = snprintf(af_buffer, sizeof(af_buffer), " | AF=");
        for (int f = 0; f < cur_net->alt_freq_count &&
                        (size_t)af_off < sizeof(af_buffer) - 10;
             f++) {
          af_off += snprintf(af_buffer + af_off,
                             sizeof(af_buffer) - (size_t)af_off, "%.1f%s",
                             cur_net->alt_freqs[f] / 1000.0,
                             (f < cur_net->alt_freq_count - 1) ? ", " : "");
        }
      }
      char eon_ps[9];
      strncpy(eon_ps, cur_net->ps, 8);
      eon_ps[8] = '\0';
      size_t eon_len = strlen(eon_ps);
      while (eon_len > 0 &&
             (eon_ps[eon_len - 1] == ' ' || eon_ps[eon_len - 1] == '\r')) {
        eon_ps[--eon_len] = '\0';
      }
      log_info("WFMHD [%s]: EON: Network PI=0x%04X | PS: %s | TP=%d | TA=%d | "
               "PTY=%u%s",
               rds_tag, cur_net->pi, eon_ps, cur_net->tp, cur_net->ta,
               cur_net->pty, af_buffer);
      cur_net->is_update = false;
    }
  }

  ctx->last_rds_state = *current;
}

static void wfmhd_demod_rds(WfmHdContext *ctx, unsigned int mpx_frames) {
  RdsState current;
  libredsea_process_mpx(ctx->redsea, ctx->mpx_buffer, mpx_frames, &current);
  ctx->rds_display_counter += mpx_frames;
  if (ctx->rds_display_counter >= ctx->rds_display_threshold && current.valid) {
    ctx->rds_display_counter = 0;
    wfmhd_log_rds_data(ctx, &current);
  }
}

static void wfmhd_demod_dsb_stereo(WfmHdContext *ctx, unsigned int mpx_frames) {
  for (unsigned int i = 0; i < mpx_frames; i++) {
    float insample = ctx->mpx_buffer[i] * WFMHD_MPX_SCALING_FACTOR;
    liquid_float_complex pilot_mix_down;
    nco_crcf_mix_down(ctx->nco_pilot_approx, insample + 0.0f * I,
                      &pilot_mix_down);
    firfilt_crcf_push(ctx->fir_pilot, pilot_mix_down);
    liquid_float_complex fir_out;
    firfilt_crcf_execute(ctx->fir_pilot, &fir_out);
    ctx->accum_pilot_mag_sum += cabsf(fir_out);

    liquid_float_complex pilot;
    nco_crcf_mix_up(ctx->nco_pilot_approx, fir_out, &pilot);
    nco_crcf_step(ctx->nco_pilot_approx);

    float pilot_phase = nco_crcf_get_phase(ctx->nco_pilot_exact);
    nco_crcf_set_phase(ctx->nco_stereo_subcarrier, 2.0f * pilot_phase);
    liquid_float_complex pll_val;
    nco_crcf_cexpf(ctx->nco_pilot_exact, &pll_val);
    float phase_error = cargf(pilot * conjf(pll_val));
    if ((i & 3U) == 0U) {
      nco_crcf_pll_step(ctx->nco_pilot_exact, phase_error);
      ctx->accum_pilot_err_sq_sum += (phase_error * phase_error);
      ctx->accum_pilot_count++;
      wfmhd_running_average_push(&ctx->pilotnoise, phase_error * phase_error);
    }
    nco_crcf_step(ctx->nco_pilot_exact);

    float stereogain;
    if (ctx->stereo_mode == WFMHD_STEREO_FORCE_MONO) {
      stereogain = 0.0f;
    } else if (ctx->stereo_mode == WFMHD_STEREO_FORCE_STEREO) {
      stereogain = 1.0f;
    } else {
      float sep =
          WFMHD_STEREO_SEPARATION - wfmhd_running_average_get(&ctx->pilotnoise);
      stereogain = fmaxf(0.0f, fminf(1.0f, sep));
    }
    ctx->accum_stereo_pct_sum += (stereogain * 100.0f);

    firfilt_rrrf_push(ctx->fir_sum, insample);
    liquid_float_complex sc_mix;
    nco_crcf_mix_down(ctx->nco_stereo_subcarrier, insample + 0.0f * I, &sc_mix);
    firfilt_rrrf_push(ctx->fir_diff, cimagf(sc_mix));

    float sum = 0.0f;
    float diff = 0.0f;
    firfilt_rrrf_execute(ctx->fir_sum, &sum);
    firfilt_rrrf_execute(ctx->fir_diff, &diff);
    diff = 2.0f * diff * stereogain;

    float left = (sum + diff) * ctx->wfm_gain;
    float right = (sum - diff) * ctx->wfm_gain;
    wfmhd_deemphasis_execute(&ctx->deemphasis, left, right, &left, &right);
    ctx->wfm_audio_l[i] = left;
    ctx->wfm_audio_r[i] = right;
  }
}

static void wfmhd_log_reception_stats(WfmHdContext *ctx) {
  double avg_power = ctx->accum_mag_sq_sum / (double)ctx->stat_counter;
  float dbfs = utility_calculate_dbfs((float)avg_power);
  double mean_mag = ctx->accum_mag_sum / (double)ctx->stat_counter;
  float snr_db =
      10.0f * log10f((float)((mean_mag * mean_mag) /
                             fmax(1e-10, avg_power - (mean_mag * mean_mag))));
  float avg_pilot_mse = (ctx->accum_pilot_count > 0)
                            ? (float)(ctx->accum_pilot_err_sq_sum /
                                      (double)ctx->accum_pilot_count)
                            : 0.0f;
  float raw_pilot_err = sqrtf(avg_pilot_mse) * 100.0f;
  float pilot_pct = fminf(raw_pilot_err, 100.0f);
  double avg_pilot = ctx->accum_pilot_mag_sum / (double)ctx->stat_counter;
  float avg_stereo_pct =
      (float)(ctx->accum_stereo_pct_sum / (double)ctx->stat_counter);
  bool is_mono = (avg_pilot < 0.001) || (raw_pilot_err > 100.0f);
  if (avg_stereo_pct > 1.0f)
    is_mono = false;

  char stereo_buf[48];
  if (is_mono || ctx->stereo_mode == WFMHD_STEREO_FORCE_MONO) {
    snprintf(stereo_buf, sizeof(stereo_buf), "Mono");
  } else {
    snprintf(stereo_buf, sizeof(stereo_buf), "%.1f%% (PilotErr %.1f%%)",
             avg_stereo_pct, pilot_pct);
  }

  char rds_buf[36] = "";
  if (ctx->redsea) {
    const char *rds_std =
        (s_wfmhd_config.rds_standard == WFMHD_RDS_RBDS) ? "RBDS" : "RDS";
    if (libredsea_get_sync(ctx->redsea)) {
      snprintf(rds_buf, sizeof(rds_buf), " | %s BER: %.1f%%", rds_std,
               libredsea_get_bler(ctx->redsea));
    } else {
      snprintf(rds_buf, sizeof(rds_buf), " | %s: no-sync", rds_std);
    }
  }

  unsigned int prog =
      atomic_load_explicit(&ctx->active_program, memory_order_acquire);
  bool hd_sync =
      atomic_load_explicit(&ctx->hd_synchronized, memory_order_acquire);
  bool hd_en = atomic_load_explicit(&ctx->hd_enabled, memory_order_acquire);
  double hd_buf_ms = 0.0;
  if (ctx->hd_total_pushed > ctx->hd_total_consumed) {
    hd_buf_ms = (double)(ctx->hd_total_pushed - ctx->hd_total_consumed) *
                1000.0 / (double)WFMHD_AUDIO_SAMPLE_RATE;
  }
  double ana_delay_ms = (double)ctx->analog_delay_active_samples * 1000.0 /
                        (double)WFMHD_AUDIO_SAMPLE_RATE;

  char mer_buf[64] = "";
  if (atomic_load_explicit(&ctx->hd_mer_valid, memory_order_acquire)) {
    float mer_l = bits_to_float(
        atomic_load_explicit(&ctx->hd_mer_lower_bits, memory_order_relaxed));
    float mer_u = bits_to_float(
        atomic_load_explicit(&ctx->hd_mer_upper_bits, memory_order_relaxed));
    unsigned int q_pct =
        atomic_load_explicit(&ctx->hd_good_pct, memory_order_relaxed);
    snprintf(mer_buf, sizeof(mer_buf), " | MER: %.1f/%.1f dB (Q=%u%%)", mer_l,
             mer_u, q_pct);
  }

  char align_buf[64];
  if (prog > 0U) {
    snprintf(align_buf, sizeof(align_buf), "SPS (buf=%.0fms)", hd_buf_ms);
  } else if (ctx->align_locked) {
    snprintf(align_buf, sizeof(align_buf), "Align: %.0fms (r=%.2f, buf=%.0fms)",
             (double)ctx->aligned_signed_lag_samples * 1000.0 /
                 (double)WFMHD_AUDIO_SAMPLE_RATE,
             ctx->align_corr_peak, hd_buf_ms);
  } else if (ana_delay_ms > 0.5) {
    snprintf(align_buf, sizeof(align_buf), "AnalogDelay: %.0fms", ana_delay_ms);
  } else {
    snprintf(align_buf, sizeof(align_buf), "Align: %s",
             ctx->auto_align_enabled ? "searching" : "manual");
  }

  const char *mode_name =
      (prog > 0U && ctx->blend_state == WFMHD_BLEND_ANALOG)
          ? "SILENCE"
          : wfmhd_blend_state_name(ctx->blend_state);

  log_info("WFMHD: Mode: %s (HD%u %s, blend=%.0f%%) | dBFS: %.1f | WFM SNR: "
           "%.1f dB | Stereo: %s%s%s | %s",
           mode_name, prog + 1U,
           !hd_en ? "OFF" : (hd_sync ? "LOCK" : "SEARCH"),
           ctx->blend_alpha * 100.0f, dbfs, snr_db, stereo_buf, rds_buf,
           mer_buf, align_buf);

  ctx->stat_counter = 0;
  ctx->accum_mag_sum = 0.0;
  ctx->accum_mag_sq_sum = 0.0;
  ctx->accum_pilot_mag_sum = 0.0;
  ctx->accum_stereo_pct_sum = 0.0;
  ctx->accum_pilot_err_sq_sum = 0.0;
  ctx->accum_pilot_count = 0;
}

// --- Analog/HD Alignment Rings, Auto Cross-Correlator & Blend Mixer ---

static void wfmhd_drain_hd_rb_into_ring(WfmHdContext *ctx) {
  float tmp[2048]; // 1024 stereo float frames per pull
  const size_t cap = ctx->ring_capacity;

  for (;;) {
    size_t avail = ring_buffer_get_size(ctx->hd_audio_rb);
    avail = (avail / (2U * sizeof(float))) * (2U * sizeof(float));
    if (avail == 0)
      break;
    size_t chunk = (avail > sizeof(tmp)) ? sizeof(tmp) : avail;
    size_t got = ring_buffer_try_read(ctx->hd_audio_rb, tmp, chunk);
    size_t frames = got / (2U * sizeof(float));
    if (frames == 0)
      break;
    for (size_t i = 0; i < frames; i++) {
      size_t pos = (size_t)(ctx->hd_total_pushed % cap);
      ctx->hd_ring_l[pos] = tmp[i * 2U];
      ctx->hd_ring_r[pos] = tmp[i * 2U + 1U];
      ctx->hd_total_pushed++;
    }
  }

  // Keep read cursor safely inside the valid ring history
  if (ctx->hd_total_pushed > ctx->hd_total_consumed &&
      (ctx->hd_total_pushed - ctx->hd_total_consumed) >= (cap - 2048U)) {
    ctx->hd_total_consumed = ctx->hd_total_pushed - (cap / 2U);
  }
}

static void wfmhd_flush_hd_audio_rb(WfmHdContext *ctx) {
  float discard[1024];
  for (;;) {
    size_t got =
        ring_buffer_try_read(ctx->hd_audio_rb, discard, sizeof(discard));
    if (got == 0)
      break;
  }
}

static void wfmhd_read_analog_sample(WfmHdContext *ctx, uint64_t sample_idx,
                                     float *out_l, float *out_r) {
  const size_t cap = ctx->ring_capacity;
  size_t cur_delay = ctx->analog_delay_active_samples;
  float sample_l = 0.0f;
  float sample_r = 0.0f;
  if (sample_idx >= cur_delay) {
    size_t rpos = (size_t)((sample_idx - cur_delay) % cap);
    sample_l = ctx->analog_ring_l[rpos];
    sample_r = ctx->analog_ring_r[rpos];
  }

  if (ctx->analog_delay_xfade_remaining > 0 &&
      ctx->analog_delay_xfade_total > 0) {
    float prev_l = 0.0f;
    float prev_r = 0.0f;
    if (sample_idx >= ctx->analog_delay_prev_samples) {
      size_t prev_rpos =
          (size_t)((sample_idx - ctx->analog_delay_prev_samples) % cap);
      prev_l = ctx->analog_ring_l[prev_rpos];
      prev_r = ctx->analog_ring_r[prev_rpos];
    }
    float frac = (float)ctx->analog_delay_xfade_remaining /
                 (float)ctx->analog_delay_xfade_total;
    sample_l = prev_l * frac + sample_l * (1.0f - frac);
    sample_r = prev_r * frac + sample_r * (1.0f - frac);
    ctx->analog_delay_xfade_remaining--;
  }

  *out_l = sample_l;
  *out_r = sample_r;
}

static void wfmhd_read_hd_sample(WfmHdContext *ctx, float gain, float *out_l,
                                 float *out_r) {
  const size_t cap = ctx->ring_capacity;
  if (ctx->hd_total_consumed < ctx->hd_total_pushed) {
    size_t pos = (size_t)(ctx->hd_total_consumed % cap);
    float hl = ctx->hd_ring_l[pos];
    float hr = ctx->hd_ring_r[pos];

    if (ctx->hd_xfade_remaining > 0 && ctx->analog_delay_xfade_total > 0) {
      int64_t prev_idx =
          (int64_t)ctx->hd_total_consumed + ctx->hd_xfade_offset_delta;
      if (prev_idx >= 0 && (uint64_t)prev_idx < ctx->hd_total_pushed &&
          (ctx->hd_total_pushed - (uint64_t)prev_idx) < cap) {
        size_t ppos = (size_t)((uint64_t)prev_idx % cap);
        float frac = (float)ctx->hd_xfade_remaining /
                     (float)ctx->analog_delay_xfade_total;
        hl = ctx->hd_ring_l[ppos] * frac + hl * (1.0f - frac);
        hr = ctx->hd_ring_r[ppos] * frac + hr * (1.0f - frac);
      }
      ctx->hd_xfade_remaining--;
    }

    ctx->hd_total_consumed++;
    hl *= gain * ctx->hd_polarity;
    hr *= gain * ctx->hd_polarity;
    ctx->last_hd_l = hl;
    ctx->last_hd_r = hr;
    *out_l = hl;
    *out_r = hr;
  } else {
    // Exponential decay hold prevents hard click if HD starves mid-fade
    ctx->last_hd_l *= 0.992f;
    ctx->last_hd_r *= 0.992f;
    *out_l = ctx->last_hd_l;
    *out_r = ctx->last_hd_r;
  }
}

static void wfmhd_decimate_ring_ds(const float *ring_l, const float *ring_r,
                                   size_t cap, uint64_t end_written,
                                   size_t out_len, float *out_ds) {
  uint64_t start = end_written - (uint64_t)out_len * WFMHD_ALIGN_DS_FACTOR;
  const float inv_n = 0.5f / (float)WFMHD_ALIGN_DS_FACTOR;
  for (size_t m = 0; m < out_len; m++) {
    uint64_t base = start + (uint64_t)m * WFMHD_ALIGN_DS_FACTOR;
    float sum = 0.0f;
    for (unsigned int k = 0; k < WFMHD_ALIGN_DS_FACTOR; k++) {
      size_t idx = (size_t)((base + k) % cap);
      sum += ring_l[idx] + ring_r[idx];
    }
    out_ds[m] = sum * inv_n;
  }
}

static void wfmhd_build_prefix_stats(const float *x, size_t len,
                                     double *prefix_sum, double *prefix_sq) {
  prefix_sum[0] = 0.0;
  prefix_sq[0] = 0.0;
  for (size_t i = 0; i < len; i++) {
    double v = (double)x[i];
    prefix_sum[i + 1U] = prefix_sum[i] + v;
    prefix_sq[i + 1U] = prefix_sq[i] + v * v;
  }
}

static float wfmhd_fast_corr_at(const float *tmpl, double tmpl_mean,
                                double tmpl_var, const float *haystack,
                                const double *h_psum, const double *h_psq,
                                size_t offset, size_t win_len) {
  double sum_h = h_psum[offset + win_len] - h_psum[offset];
  double sq_h = h_psq[offset + win_len] - h_psq[offset];
  double mean_h = sum_h / (double)win_len;
  double var_h = sq_h - sum_h * mean_h;
  if (var_h < 1e-12 || tmpl_var < 1e-12)
    return 0.0f;

  double dot = 0.0;
  const float *h = &haystack[offset];
  for (size_t i = 0; i < win_len; i++) {
    dot += (double)tmpl[i] * (double)h[i];
  }
  double cov = dot - (double)win_len * tmpl_mean * mean_h;
  return (float)(cov / sqrt(tmpl_var * var_h));
}

static float wfmhd_norm_corr_48k(const WfmHdContext *ctx, uint64_t ana_start,
                                 uint64_t hd_start, size_t len) {
  // Single-pass LPF (~2.5 kHz, alpha=0.28) removes weak-FM high-frequency hiss
  // while preserving crisp 48 kHz single-sample time-alignment accuracy.
  const size_t cap = ctx->ring_capacity;
  const double alpha = 0.28;
  double fa = 0.0, fb = 0.0;
  double sum_a = 0.0, sum_b = 0.0;
  double sq_a = 0.0, sq_b = 0.0, dot = 0.0;
  for (size_t i = 0; i < len; i++) {
    size_t ia = (size_t)((ana_start + i) % cap);
    size_t ih = (size_t)((hd_start + i) % cap);
    double xa = 0.5 * ((double)ctx->analog_ring_l[ia] +
                       (double)ctx->analog_ring_r[ia]);
    double xb =
        0.5 * ((double)ctx->hd_ring_l[ih] + (double)ctx->hd_ring_r[ih]);
    fa += alpha * (xa - fa);
    fb += alpha * (xb - fb);
    sum_a += fa;
    sum_b += fb;
    sq_a += fa * fa;
    sq_b += fb * fb;
    dot += fa * fb;
  }
  double inv_n = 1.0 / (double)len;
  double mean_a = sum_a * inv_n;
  double mean_b = sum_b * inv_n;
  double var_a = sq_a - sum_a * mean_a;
  double var_b = sq_b - sum_b * mean_b;
  if (var_a < 1e-12 || var_b < 1e-12)
    return 0.0f;
  double cov = dot - (double)len * mean_a * mean_b;
  return (float)(cov / sqrt(var_a * var_b));
}

static float wfmhd_eval_fine_lag(const WfmHdContext *ctx, int64_t lag,
                                 size_t ana_avail, size_t hd_avail,
                                 bool *valid_out) {
  uint64_t ana_start = 0;
  uint64_t hd_start = 0;
  if (lag >= 0) {
    if ((size_t)lag + WFMHD_FINE_WIN_SAMPLES > hd_avail ||
        WFMHD_FINE_WIN_SAMPLES > ana_avail) {
      *valid_out = false;
      return 0.0f;
    }
    ana_start = ctx->analog_total_written - WFMHD_FINE_WIN_SAMPLES;
    hd_start = ctx->hd_total_pushed - (uint64_t)lag - WFMHD_FINE_WIN_SAMPLES;
  } else {
    size_t alag = (size_t)(-lag);
    if (alag + WFMHD_FINE_WIN_SAMPLES > ana_avail ||
        WFMHD_FINE_WIN_SAMPLES > hd_avail) {
      *valid_out = false;
      return 0.0f;
    }
    ana_start = ctx->analog_total_written - alag - WFMHD_FINE_WIN_SAMPLES;
    hd_start = ctx->hd_total_pushed - WFMHD_FINE_WIN_SAMPLES;
  }
  *valid_out = true;
  return wfmhd_norm_corr_48k(ctx, ana_start, hd_start, WFMHD_FINE_WIN_SAMPLES);
}

/**
 * @brief Fast local +/-60 ms verification around a previously locked lag so
 * turbulent dropouts re-acquire HD1 cleanly in <1 ms CPU without a full scan.
 */
static bool wfmhd_try_verify_cached_lag(WfmHdContext *ctx) {
  if (!ctx->cached_lag_valid)
    return false;
  const size_t cap = ctx->ring_capacity;
  size_t ana_avail = (ctx->analog_total_written < cap - 2048U)
                         ? (size_t)ctx->analog_total_written
                         : (cap - 2048U);
  size_t hd_avail = (ctx->hd_total_pushed < cap - 2048U)
                        ? (size_t)ctx->hd_total_pushed
                        : (cap - 2048U);

  int64_t center = ctx->cached_lag_samples;
  int64_t best_lag = center;
  float best_r = 0.0f;
  float best_abs = 0.0f;
  bool any_valid = false;

  // Coarse +/- 60 ms (+/- 2880 samples) in 1 ms (48-sample) steps
  for (int delta = -2880; delta <= 2880; delta += 48) {
    bool valid = false;
    float r = wfmhd_eval_fine_lag(ctx, center + delta, ana_avail, hd_avail,
                                  &valid);
    if (valid) {
      any_valid = true;
      if (fabsf(r) > best_abs) {
        best_abs = fabsf(r);
        best_r = r;
        best_lag = center + delta;
      }
    }
  }
  if (!any_valid || best_abs < 0.25f)
    return false;

  // Refine +/- 64 samples in step 4, then +/- 4 in step 1
  int64_t s4_best = best_lag;
  for (int delta = -64; delta <= 64; delta += 4) {
    bool valid = false;
    float r = wfmhd_eval_fine_lag(ctx, best_lag + delta, ana_avail, hd_avail,
                                  &valid);
    if (valid && fabsf(r) > best_abs) {
      best_abs = fabsf(r);
      best_r = r;
      s4_best = best_lag + delta;
    }
  }
  best_lag = s4_best;
  for (int delta = -4; delta <= 4; delta++) {
    bool valid = false;
    float r = wfmhd_eval_fine_lag(ctx, s4_best + delta, ana_avail, hd_avail,
                                  &valid);
    if (valid && fabsf(r) > best_abs) {
      best_abs = fabsf(r);
      best_r = r;
      best_lag = s4_best + delta;
    }
  }

  ctx->align_locked = true;
  ctx->aligned_signed_lag_samples = best_lag;
  ctx->cached_lag_samples = best_lag;
  ctx->align_corr_peak = best_r;
  ctx->hd_polarity = (best_r < -0.35f) ? -1.0f : 1.0f;
  ctx->cached_polarity = ctx->hd_polarity;
  log_info("WFMHD: Re-locked HD1 <-> Analog (cached) | lag %+.2f ms (%+lld "
           "samples) | corr %+.3f",
           (double)best_lag * 1000.0 / (double)WFMHD_AUDIO_SAMPLE_RATE,
           (long long)best_lag, best_r);
  return true;
}

/**
 * @brief Two-stage normalized cross-correlator (2 kHz coarse -> 48 kHz LPF
 * single-sample fine). Uses station SY_IDD_1017s common_delay as a fast guided
 * search window first (preventing early false locks and matching ~8 s physical
 * HD radio lock-in), widening automatically to full +/-7 s blind 2-way search,
 * with 2-hit confirmation on moderate/noisy peaks.
 */
static bool wfmhd_try_auto_align(WfmHdContext *ctx) {
  const size_t cap = ctx->ring_capacity;
  const size_t max_hist_samples =
      (size_t)WFMHD_ALIGN_MAX_HIST_DS * WFMHD_ALIGN_DS_FACTOR;

  size_t ana_avail = (ctx->analog_total_written < cap - 2048U)
                         ? (size_t)ctx->analog_total_written
                         : (cap - 2048U);
  size_t hd_avail = (ctx->hd_total_pushed < cap - 2048U)
                        ? (size_t)ctx->hd_total_pushed
                        : (cap - 2048U);
  if (ana_avail > max_hist_samples)
    ana_avail = max_hist_samples;
  if (hd_avail > max_hist_samples)
    hd_avail = max_hist_samples;

  size_t ana_ds_len = ana_avail / WFMHD_ALIGN_DS_FACTOR;
  size_t hd_ds_len = hd_avail / WFMHD_ALIGN_DS_FACTOR;

  // Check if station declared a valid common_delay for guided fast lock-in
  unsigned int cd_frames = atomic_load_explicit(
      &ctx->hd_common_delay_frames[0], memory_order_acquire);
  bool have_guided_est = false;
  int64_t guided_lag_ds = 0;
  if (cd_frames > 0U && cd_frames <= 160U) {
    double est_ms = (double)cd_frames *
                        ((double)NRSC5_AUDIO_FRAME_SAMPLES * 1000.0 /
                         (double)NRSC5_SAMPLE_RATE_AUDIO) -
                    WFMHD_COMMON_DELAY_PIPELINE_MS;
    if (est_ms >= 200.0 && est_ms <= (double)WFMHD_MAX_DELAY_MS) {
      have_guided_est = true;
      guided_lag_ds =
          (int64_t)llround((est_ms * (double)WFMHD_ALIGN_DS_RATE) / 1000.0);
    }
  }

  // While waiting for HD ring to reach the station's declared common_delay
  // window, don't prematurely run a blind search in the wrong direction!
  bool use_guided_only =
      have_guided_est && (ctx->align_wait_samples < WFMHD_ALIGN_BLIND_DELAY_SAMPLES);
  size_t win_ds = use_guided_only ? WFMHD_ALIGN_GUIDED_WIN_DS
                                  : WFMHD_ALIGN_WIN_SAMPLES_DS;

  if (ana_ds_len < win_ds + 100U || hd_ds_len < win_ds + 100U)
    return false;
  if (use_guided_only &&
      hd_ds_len < (size_t)guided_lag_ds + win_ds) {
    // Wait until hd_ring actually covers the expected common_delay lag
    return false;
  }

  wfmhd_decimate_ring_ds(ctx->analog_ring_l, ctx->analog_ring_r, cap,
                         ctx->analog_total_written, ana_ds_len,
                         ctx->corr_ana_ds);
  wfmhd_decimate_ring_ds(ctx->hd_ring_l, ctx->hd_ring_r, cap,
                         ctx->hd_total_pushed, hd_ds_len, ctx->corr_hd_ds);

  const float *ana_recent = &ctx->corr_ana_ds[ana_ds_len - win_ds];
  const float *hd_recent = &ctx->corr_hd_ds[hd_ds_len - win_ds];

  double ana_sum = 0.0, ana_sq = 0.0, hd_sum = 0.0, hd_sq = 0.0;
  for (size_t i = 0; i < win_ds; i++) {
    double a = (double)ana_recent[i];
    double h = (double)hd_recent[i];
    ana_sum += a;
    ana_sq += a * a;
    hd_sum += h;
    hd_sq += h * h;
  }
  double ana_mean = ana_sum / (double)win_ds;
  double ana_var = ana_sq - ana_sum * ana_mean;
  double hd_mean = hd_sum / (double)win_ds;
  double hd_var = hd_sq - hd_sum * hd_mean;

  if (sqrt(fmax(0.0, ana_var / (double)win_ds)) < WFMHD_ALIGN_MIN_RMS ||
      sqrt(fmax(0.0, hd_var / (double)win_ds)) < WFMHD_ALIGN_MIN_RMS) {
    return false;
  }

  float best_abs_r = 0.0f;
  float best_signed_r = 0.0f;
  int64_t best_coarse_lag_ds = 0;

  double bg_sum = 0.0;
  double bg_sq = 0.0;
  size_t bg_count = 0;

  // Direction A: HD1 leads Analog (normal broadcast common_delay)
  wfmhd_build_prefix_stats(ctx->corr_hd_ds, hd_ds_len, ctx->corr_prefix_sum,
                           ctx->corr_prefix_sq);
  size_t max_j_hd = hd_ds_len - win_ds;
  size_t j_start_hd = 0;
  size_t j_end_hd = max_j_hd;
  if (use_guided_only) {
    // lag_ds = max_j_hd - j  =>  j = max_j_hd - lag_ds
    int64_t center_j = (int64_t)max_j_hd - guided_lag_ds;
    int64_t lo = center_j - (int64_t)WFMHD_ALIGN_GUIDED_RADIUS_DS;
    int64_t hi = center_j + (int64_t)WFMHD_ALIGN_GUIDED_RADIUS_DS;
    if (lo < 0)
      lo = 0;
    if (hi > (int64_t)max_j_hd)
      hi = (int64_t)max_j_hd;
    if (lo <= hi) {
      j_start_hd = (size_t)lo;
      j_end_hd = (size_t)hi;
    }
  }

  size_t best_j_hd = j_start_hd;
  float best_r_hd = 0.0f;
  for (size_t j = j_start_hd; j <= j_end_hd; j += 4U) {
    float r = wfmhd_fast_corr_at(ana_recent, ana_mean, ana_var,
                                 ctx->corr_hd_ds, ctx->corr_prefix_sum,
                                 ctx->corr_prefix_sq, j, win_ds);
    float ar = fabsf(r);
    bg_sum += (double)ar;
    bg_sq += (double)ar * (double)ar;
    bg_count++;
    if (ar > fabsf(best_r_hd)) {
      best_r_hd = r;
      best_j_hd = j;
    }
  }
  size_t j_lo = (best_j_hd >= j_start_hd + 12U) ? (best_j_hd - 12U) : j_start_hd;
  size_t j_hi = (best_j_hd + 12U <= j_end_hd) ? (best_j_hd + 12U) : j_end_hd;
  for (size_t j = j_lo; j <= j_hi; j++) {
    float r = wfmhd_fast_corr_at(ana_recent, ana_mean, ana_var,
                                 ctx->corr_hd_ds, ctx->corr_prefix_sum,
                                 ctx->corr_prefix_sq, j, win_ds);
    if (fabsf(r) > fabsf(best_r_hd)) {
      best_r_hd = r;
      best_j_hd = j;
    }
  }
  if (fabsf(best_r_hd) > best_abs_r) {
    best_abs_r = fabsf(best_r_hd);
    best_signed_r = best_r_hd;
    best_coarse_lag_ds = (int64_t)(max_j_hd - best_j_hd);
  }

  // Direction B: Analog leads HD1 (blind search only)
  if (!use_guided_only) {
    wfmhd_build_prefix_stats(ctx->corr_ana_ds, ana_ds_len, ctx->corr_prefix_sum,
                             ctx->corr_prefix_sq);
    size_t max_j_ana = ana_ds_len - win_ds;
    size_t best_j_ana = 0;
    float best_r_ana = 0.0f;
    for (size_t j = 0; j <= max_j_ana; j += 4U) {
      float r = wfmhd_fast_corr_at(hd_recent, hd_mean, hd_var, ctx->corr_ana_ds,
                                   ctx->corr_prefix_sum, ctx->corr_prefix_sq, j,
                                   win_ds);
      float ar = fabsf(r);
      bg_sum += (double)ar;
      bg_sq += (double)ar * (double)ar;
      bg_count++;
      if (ar > fabsf(best_r_ana)) {
        best_r_ana = r;
        best_j_ana = j;
      }
    }
    size_t a_lo = (best_j_ana >= 12U) ? (best_j_ana - 12U) : 0U;
    size_t a_hi =
        (best_j_ana + 12U <= max_j_ana) ? (best_j_ana + 12U) : max_j_ana;
    for (size_t j = a_lo; j <= a_hi; j++) {
      float r = wfmhd_fast_corr_at(hd_recent, hd_mean, hd_var, ctx->corr_ana_ds,
                                   ctx->corr_prefix_sum, ctx->corr_prefix_sq, j,
                                   win_ds);
      if (fabsf(r) > fabsf(best_r_ana)) {
        best_r_ana = r;
        best_j_ana = j;
      }
    }
    if (fabsf(best_r_ana) > best_abs_r) {
      best_abs_r = fabsf(best_r_ana);
      best_signed_r = best_r_ana;
      best_coarse_lag_ds = -(int64_t)(max_j_ana - best_j_ana);
    }
  }

  float z_score = 0.0f;
  if (bg_count > 10U) {
    double bg_mean = bg_sum / (double)bg_count;
    double bg_var = fmax(0.0, (bg_sq / (double)bg_count) - bg_mean * bg_mean);
    double bg_std = fmax(sqrt(bg_var), 0.02);
    z_score = (float)(((double)best_abs_r - bg_mean) / bg_std);
  }

  bool coarse_ok =
      (best_abs_r >= WFMHD_ALIGN_INSTANT_CORR &&
       (bg_count < 40U || z_score >= 4.0f)) ||
      (best_abs_r >= WFMHD_ALIGN_MIN_CORR &&
       (bg_count < 40U || z_score >= WFMHD_ALIGN_MIN_ZSCORE));
  if (!coarse_ok)
    return false;

  // Stage 2: Fine 48 kHz LPF single-sample refinement (+/- 16 ms)
  int64_t coarse_samples = best_coarse_lag_ds * (int64_t)WFMHD_ALIGN_DS_FACTOR;
  int64_t best_fine_lag = coarse_samples;
  float best_fine_r = best_signed_r;
  float best_fine_abs = 0.0f;

  int64_t step8_best = coarse_samples;
  for (int delta = -WFMHD_FINE_SEARCH_RADIUS; delta <= WFMHD_FINE_SEARCH_RADIUS;
       delta += 8) {
    bool valid = false;
    float r = wfmhd_eval_fine_lag(ctx, coarse_samples + delta, ana_avail,
                                  hd_avail, &valid);
    if (valid && fabsf(r) > best_fine_abs) {
      best_fine_abs = fabsf(r);
      best_fine_r = r;
      step8_best = coarse_samples + delta;
      best_fine_lag = step8_best;
    }
  }

  int64_t step2_best = step8_best;
  for (int delta = -16; delta <= 16; delta += 2) {
    bool valid = false;
    float r = wfmhd_eval_fine_lag(ctx, step8_best + delta, ana_avail, hd_avail,
                                  &valid);
    if (valid && fabsf(r) > best_fine_abs) {
      best_fine_abs = fabsf(r);
      best_fine_r = r;
      step2_best = step8_best + delta;
      best_fine_lag = step2_best;
    }
  }

  for (int delta = -4; delta <= 4; delta++) {
    bool valid = false;
    float r = wfmhd_eval_fine_lag(ctx, step2_best + delta, ana_avail, hd_avail,
                                  &valid);
    if (valid && fabsf(r) > best_fine_abs) {
      best_fine_abs = fabsf(r);
      best_fine_r = r;
      best_fine_lag = step2_best + delta;
    }
  }

  if (best_fine_abs < WFMHD_ALIGN_MIN_CORR ||
      best_fine_abs < best_abs_r * 0.60f) {
    return false;
  }

  // Instant lock on unmistakable peaks (>= 0.72); require 2 consecutive
  // agreeing probes (+/- 4 ms) on moderate/noisy peaks to eliminate false locks!
  bool confirmed = (best_fine_abs >= WFMHD_ALIGN_INSTANT_CORR);
  if (!confirmed) {
    if (ctx->align_candidate_valid &&
        llabs(best_fine_lag - ctx->align_candidate_lag) <=
            WFMHD_ALIGN_CONFIRM_TOL_SAMPLES) {
      confirmed = true;
    } else {
      ctx->align_candidate_valid = true;
      ctx->align_candidate_lag = best_fine_lag;
      return false;
    }
  }

  ctx->align_locked = true;
  ctx->align_candidate_valid = false;
  ctx->aligned_signed_lag_samples = best_fine_lag;
  ctx->align_corr_peak = best_fine_r;
  ctx->hd_polarity = (best_fine_r < -0.40f) ? -1.0f : 1.0f;

  ctx->cached_lag_valid = true;
  ctx->cached_lag_samples = best_fine_lag;
  ctx->cached_polarity = ctx->hd_polarity;

  log_info("WFMHD: Auto-aligned HD1 <-> Analog%s | lag %+.2f ms (%+lld samples)"
           " | corr %+.3f (Z=%.1f) | polarity %s",
           use_guided_only ? " (guided)" : "",
           (double)best_fine_lag * 1000.0 / (double)WFMHD_AUDIO_SAMPLE_RATE,
           (long long)best_fine_lag, best_fine_r, z_score,
           (ctx->hd_polarity > 0.0f) ? "+" : "- (inverted)");
  return true;
}

static void wfmhd_apply_live_nudge(WfmHdContext *ctx) {
  int nudge_ms =
      atomic_load_explicit(&ctx->align_nudge_ms, memory_order_relaxed);
  if (nudge_ms == ctx->last_applied_nudge_ms)
    return;

  int delta_ms = nudge_ms - ctx->last_applied_nudge_ms;
  ctx->last_applied_nudge_ms = nudge_ms;
  int64_t delta_samples =
      (int64_t)(((double)delta_ms * (double)WFMHD_AUDIO_SAMPLE_RATE) / 1000.0);

  // Positive nudge slows Analog (or advances HD); Negative slows HD
  if (ctx->blend_state == WFMHD_BLEND_HD ||
      ctx->blend_state == WFMHD_BLEND_TO_HD) {
    // Shift HD read cursor with click-free 20 ms crossfade
    int64_t new_consumed = (int64_t)ctx->hd_total_consumed + delta_samples;
    int64_t min_consumed =
        (ctx->hd_total_pushed > ctx->ring_capacity - 4096U)
            ? (int64_t)(ctx->hd_total_pushed - (ctx->ring_capacity - 4096U))
            : 0;
    int64_t max_consumed = (int64_t)ctx->hd_total_pushed;
    if (new_consumed < min_consumed)
      new_consumed = min_consumed;
    if (new_consumed > max_consumed)
      new_consumed = max_consumed;
    if ((uint64_t)new_consumed != ctx->hd_total_consumed) {
      ctx->hd_xfade_offset_delta =
          (int64_t)ctx->hd_total_consumed - new_consumed;
      ctx->hd_total_consumed = (uint64_t)new_consumed;
      ctx->hd_xfade_remaining = ctx->analog_delay_xfade_total;
    }
  } else {
    int64_t new_ana =
        (int64_t)ctx->analog_delay_active_samples + delta_samples;
    if (new_ana < 0)
      new_ana = 0;
    int64_t max_ana = (int64_t)ctx->ring_capacity - 2048;
    if (new_ana > max_ana)
      new_ana = max_ana;
    if ((size_t)new_ana != ctx->analog_delay_active_samples) {
      ctx->analog_delay_prev_samples = ctx->analog_delay_active_samples;
      ctx->analog_delay_active_samples = (size_t)new_ana;
      ctx->analog_delay_xfade_remaining = ctx->analog_delay_xfade_total;
    }
  }
}

static void wfmhd_mix_and_output_audio(WfmHdContext *ctx,
                                       unsigned int num_wfm_frames,
                                       ProcessChainMode mode) {
  if (num_wfm_frames == 0)
    return;

  // 1. Push this chunk's Analog WFM stereo into the continuous 8s analog ring
  const size_t cap = ctx->ring_capacity;
  uint64_t chunk_analog_start = ctx->analog_total_written;
  for (unsigned int i = 0; i < num_wfm_frames; i++) {
    size_t pos = (size_t)(ctx->analog_total_written % cap);
    ctx->analog_ring_l[pos] = ctx->wfm_audio_l[i];
    ctx->analog_ring_r[pos] = ctx->wfm_audio_r[i];
    ctx->analog_total_written++;
  }

  // 2. Drain ALL newly arrived HD audio from lock-free SPSC RB into 8s HD ring
  uint64_t prev_hd_pushed = ctx->hd_total_pushed;
  uint32_t bad_cnt =
      atomic_load_explicit(&ctx->hd_bad_frame_counter, memory_order_acquire);
  wfmhd_drain_hd_rb_into_ring(ctx);
  bool bad_frame_arrived = (bad_cnt != ctx->last_seen_bad_count);
  if (bad_frame_arrived) {
    ctx->last_seen_bad_count = bad_cnt;
    ctx->hd_last_bad_pos = ctx->hd_total_pushed;
  }

  // 3. Apply any live '[' / ']' alignment nudge
  wfmhd_apply_live_nudge(ctx);

  // 4. Check for HD subchannel switch (0-7 keys) or new libnrsc5 sync epoch
  unsigned int active_prog =
      atomic_load_explicit(&ctx->active_program, memory_order_acquire);
  if (active_prog >= WFMHD_MAX_PROGRAMS)
    active_prog = 0U;

  uint32_t sync_epoch =
      atomic_load_explicit(&ctx->hd_sync_epoch, memory_order_acquire);
  bool new_sync_epoch = (sync_epoch != ctx->last_seen_sync_epoch);
  if (new_sync_epoch) {
    ctx->last_seen_sync_epoch = sync_epoch;
    if (ctx->blend_state == WFMHD_BLEND_ANALOG) {
      // Fresh sync while waiting in Analog: reset HD history cleanly (keep cached lag!)
      ctx->hd_total_pushed = 0;
      ctx->hd_total_consumed = 0;
      ctx->hd_clean_end = 0;
      ctx->hd_last_bad_pos = 0;
      ctx->align_locked = false;
      ctx->align_candidate_valid = false;
      ctx->align_wait_samples = 0;
      ctx->align_search_cooldown = 0;
      ctx->hd_polarity = ctx->cached_lag_valid ? ctx->cached_polarity : 1.0f;
    }
  }

  if (atomic_exchange_explicit(&ctx->hd_program_switch_requested, false,
                               memory_order_acq_rel) ||
      active_prog != ctx->last_program_seen) {
    ctx->last_program_seen = active_prog;
    wfmhd_flush_hd_audio_rb(ctx);
    ctx->hd_total_pushed = 0;
    ctx->hd_total_consumed = 0;
    ctx->hd_clean_end = 0;
    ctx->hd_last_bad_pos = 0;
    ctx->align_locked = false;
    ctx->align_candidate_valid = false;
    ctx->cached_lag_valid = false;
    ctx->align_wait_samples = 0;
    ctx->align_search_cooldown = 0;
    ctx->reacquire_cooldown_samples = 0;
    ctx->hd_polarity = 1.0f;
    ctx->blend_state = WFMHD_BLEND_ANALOG;
    ctx->blend_alpha = 0.0f;
    ctx->last_hd_l = 0.0f;
    ctx->last_hd_r = 0.0f;
  }

  if (ctx->reacquire_cooldown_samples > num_wfm_frames) {
    ctx->reacquire_cooldown_samples -= num_wfm_frames;
  } else {
    ctx->reacquire_cooldown_samples = 0;
  }

  // 5. Evaluate Physical HD Radio Blend Criteria (Si468x leaky-bucket + MER)
  bool is_mps = (active_prog == 0U);
  bool hd_en = atomic_load_explicit(&ctx->hd_enabled, memory_order_acquire);
  bool hd_sync =
      atomic_load_explicit(&ctx->hd_synchronized, memory_order_acquire);
  unsigned int clean_streak =
      atomic_load_explicit(&ctx->hd_clean_streak, memory_order_acquire);
  unsigned int error_streak =
      atomic_load_explicit(&ctx->hd_error_streak, memory_order_acquire);
  unsigned int good_pct =
      atomic_load_explicit(&ctx->hd_good_pct, memory_order_acquire);
  unsigned int win_frames =
      atomic_load_explicit(&ctx->hd_window_frames, memory_order_acquire);
  int blend_ctrl = atomic_load_explicit(&ctx->hd_blend_control[active_prog],
                                        memory_order_acquire);
  bool mer_valid =
      atomic_load_explicit(&ctx->hd_mer_valid, memory_order_acquire);
  float best_mer_db = 99.0f;
  if (mer_valid) {
    float mer_l = bits_to_float(
        atomic_load_explicit(&ctx->hd_mer_lower_bits, memory_order_relaxed));
    float mer_u = bits_to_float(
        atomic_load_explicit(&ctx->hd_mer_upper_bits, memory_order_relaxed));
    best_mer_db = (mer_l > mer_u) ? mer_l : mer_u;
  }

  bool station_allows_hd =
      (!is_mps) || s_wfmhd_config.force_hd ||
      (blend_ctrl != (int)NRSC5_BLEND_DISABLE);

  unsigned int required_hold =
      (s_wfmhd_config.hold_frames > 0)
          ? (unsigned int)s_wfmhd_config.hold_frames
          : 1U;
  if (required_hold > WFMHD_QUALITY_WIN_FRAMES)
    required_hold = WFMHD_QUALITY_WIN_FRAMES;
  if (!is_mps && required_hold > 8U)
    required_hold = 8U;

  unsigned int required_tail = (required_hold < WFMHD_MIN_CLEAN_TAIL_FRAMES)
                                   ? required_hold
                                   : WFMHD_MIN_CLEAN_TAIL_FRAMES;

  bool hd_rf_healthy =
      hd_en && hd_sync && station_allows_hd &&
      (win_frames >= required_hold) && (good_pct >= WFMHD_ENTER_GOOD_PCT) &&
      (error_streak == 0U) && (clean_streak >= required_tail) &&
      (ctx->hd_total_pushed >= ctx->hd_prebuffer_samples + num_wfm_frames) &&
      (!mer_valid || best_mer_db >= WFMHD_MER_ENTER_DB);

  bool immediate_bailout = (!hd_en) || (!station_allows_hd);
  bool rf_dropout = (!hd_sync) ||
                    (error_streak >= WFMHD_ERROR_BAILOUT_FRAMES) ||
                    (win_frames >= 8U && good_pct < WFMHD_EXIT_GOOD_PCT) ||
                    (mer_valid && best_mer_db < WFMHD_MER_EXIT_DB) ||
                    (sync_epoch != ctx->locked_sync_epoch);

  // 6. State Machine + Parallel Auto Time-Alignment Lock-In
  if (ctx->blend_state == WFMHD_BLEND_ANALOG) {
    // Run auto-alignment IN PARALLEL as soon as HD audio is arriving (don't
    // wait sequentially for hold_frames first!)
    if (is_mps && ctx->auto_align_enabled && hd_en && hd_sync &&
        station_allows_hd &&
        (!mer_valid || best_mer_db >= WFMHD_MER_ENTER_DB) &&
        ctx->hd_total_pushed > 0) {
      ctx->align_wait_samples += num_wfm_frames;
      if (!ctx->align_locked) {
        if (ctx->align_search_cooldown <= num_wfm_frames) {
          ctx->align_search_cooldown = WFMHD_ALIGN_INTERVAL_SAMPLES;
          if (!wfmhd_try_verify_cached_lag(ctx)) {
            (void)wfmhd_try_auto_align(ctx);
          }
        } else {
          ctx->align_search_cooldown -= num_wfm_frames;
        }
      }
    } else if (!hd_sync) {
      ctx->align_wait_samples = 0;
    }

    if (hd_rf_healthy && ctx->reacquire_cooldown_samples == 0U) {
      bool ready_to_blend = false;
      size_t start_hd_lag = ctx->hd_prebuffer_samples;

      if (!is_mps || !ctx->auto_align_enabled) {
        // Digital-only SPS or manual delay mode
        if (is_mps && s_wfmhd_config.hd_delay_ms >= 0.0f) {
          size_t req_hd_lag =
              (size_t)(((double)s_wfmhd_config.hd_delay_ms *
                        (double)WFMHD_AUDIO_SAMPLE_RATE) /
                       1000.0);
          if (req_hd_lag >= cap - 4096U)
            req_hd_lag = cap - 4096U;
          if (ctx->hd_total_pushed >= req_hd_lag + num_wfm_frames) {
            start_hd_lag = req_hd_lag;
            ready_to_blend = true;
          }
        } else {
          ready_to_blend = true;
        }
      } else {
        if (ctx->align_locked) {
          int64_t lag = ctx->aligned_signed_lag_samples;
          if (lag >= (int64_t)ctx->hd_prebuffer_samples) {
            start_hd_lag = (size_t)lag;
            if (start_hd_lag >= cap - 4096U)
              start_hd_lag = cap - 4096U;
            if (ctx->analog_delay_active_samples != 0U) {
              ctx->analog_delay_prev_samples = ctx->analog_delay_active_samples;
              ctx->analog_delay_active_samples = 0U;
              ctx->analog_delay_xfade_remaining = ctx->analog_delay_xfade_total;
            }
          } else {
            size_t needed_ana_delay =
                (size_t)((int64_t)ctx->hd_prebuffer_samples - lag);
            if (needed_ana_delay >= cap - 4096U)
              needed_ana_delay = cap - 4096U;
            start_hd_lag = ctx->hd_prebuffer_samples;
            if (needed_ana_delay != ctx->analog_delay_active_samples) {
              ctx->analog_delay_prev_samples = ctx->analog_delay_active_samples;
              ctx->analog_delay_active_samples = needed_ana_delay;
              ctx->analog_delay_xfade_remaining = ctx->analog_delay_xfade_total;
            }
          }
          ready_to_blend =
              (ctx->hd_total_pushed >= start_hd_lag + num_wfm_frames);
        } else if (ctx->cached_lag_valid &&
                   ctx->align_wait_samples >= (WFMHD_AUDIO_SAMPLE_RATE / 2U)) {
          // Fast turbulent recovery using known station lag even during quiet audio
          int64_t lag = ctx->cached_lag_samples;
          ctx->aligned_signed_lag_samples = lag;
          ctx->hd_polarity = ctx->cached_polarity;
          ctx->align_locked = true;
          if (lag >= (int64_t)ctx->hd_prebuffer_samples) {
            start_hd_lag = (size_t)lag;
            if (start_hd_lag >= cap - 4096U)
              start_hd_lag = cap - 4096U;
          } else {
            start_hd_lag = ctx->hd_prebuffer_samples;
          }
          ready_to_blend =
              (ctx->hd_total_pushed >= start_hd_lag + num_wfm_frames);
        } else if (ctx->align_wait_samples >= WFMHD_ALIGN_TIMEOUT_SAMPLES) {
          // Smart physical-radio fallback using station SY_IDD_1017s common_delay
          unsigned int cd_frames = atomic_load_explicit(
              &ctx->hd_common_delay_frames[0], memory_order_acquire);
          start_hd_lag = ctx->hd_prebuffer_samples;
          if (cd_frames > 0U && cd_frames <= 160U) {
            double est_ms = (double)cd_frames *
                                ((double)NRSC5_AUDIO_FRAME_SAMPLES * 1000.0 /
                                 (double)NRSC5_SAMPLE_RATE_AUDIO) -
                            WFMHD_COMMON_DELAY_PIPELINE_MS;
            if (est_ms > (double)WFMHD_HD_PREBUFFER_MS &&
                est_ms <= (double)WFMHD_MAX_DELAY_MS) {
              size_t est_samples =
                  (size_t)((est_ms * (double)WFMHD_AUDIO_SAMPLE_RATE) / 1000.0);
              if (est_samples + num_wfm_frames <= ctx->hd_total_pushed &&
                  est_samples < cap - 4096U) {
                start_hd_lag = est_samples;
              }
            }
          }
          ready_to_blend = true;
          log_info("WFMHD: Auto-align fallback (common_delay=%u -> %.0f ms HD "
                   "buffer)",
                   cd_frames,
                   (double)start_hd_lag * 1000.0 /
                       (double)WFMHD_AUDIO_SAMPLE_RATE);
        }
      }

      // Never start HD1 playback across recently errored/corrupted frames!
      if (ready_to_blend) {
        uint64_t back = (uint64_t)start_hd_lag + (uint64_t)num_wfm_frames;
        uint64_t proposed_start =
            (ctx->hd_total_pushed > back) ? (ctx->hd_total_pushed - back) : 0;
        if (proposed_start < ctx->hd_last_bad_pos) {
          ready_to_blend = false;
        } else {
          ctx->hd_total_consumed = proposed_start;
          ctx->hd_clean_end = ctx->hd_total_pushed;
          ctx->locked_sync_epoch = sync_epoch;
          ctx->blend_state = WFMHD_BLEND_TO_HD;
          // Use full silky blend-in when single-sample aligned; cap unaligned
          // fallback so misaligned audio never creates a long echo.
          float used_blend_ms = s_wfmhd_config.blend_in_ms;
          if (!is_mps) {
            ctx->active_blend_in_step = ctx->sps_fade_in_step;
            used_blend_ms = WFMHD_SPS_FADE_IN_MS;
          } else if (ctx->align_locked ||
                     s_wfmhd_config.blend_in_ms <= WFMHD_FALLBACK_BLEND_IN_MS) {
            ctx->active_blend_in_step = ctx->blend_in_step;
          } else {
            ctx->active_blend_in_step = ctx->fallback_blend_step;
            used_blend_ms = WFMHD_FALLBACK_BLEND_IN_MS;
          }
          log_info("WFMHD: Blending %s -> HD%u (%.0f ms%s%s)",
                   is_mps ? "Analog" : "Silence", active_prog + 1U,
                   used_blend_ms, mer_valid ? ", MER OK" : "",
                   ctx->align_locked ? ", time-aligned" : "");
        }
      }
    }
  } else if (ctx->blend_state == WFMHD_BLEND_TO_HD ||
             ctx->blend_state == WFMHD_BLEND_HD) {
    // Advance clean high-water mark ONLY while RF & decode stream are healthy;
    // freeze strictly BEFORE any multi-frame error burst or sync-epoch break!
    if (!rf_dropout) {
      ctx->hd_clean_end = ctx->hd_total_pushed;
    } else if (bad_frame_arrived && ctx->hd_clean_end > prev_hd_pushed) {
      ctx->hd_clean_end = prev_hd_pushed;
    }

    uint64_t hd_clean_rem = (ctx->hd_clean_end > ctx->hd_total_consumed)
                                ? (ctx->hd_clean_end - ctx->hd_total_consumed)
                                : 0;
    size_t bailout_floor =
        ctx->blend_out_samples + WFMHD_HD_BAILOUT_MARGIN_SAMPLES;

    if (immediate_bailout) {
      ctx->blend_state = WFMHD_BLEND_TO_ANALOG;
      log_info("WFMHD: Blending HD%u -> %s (%.0f ms, reason: %s)",
               active_prog + 1U, is_mps ? "Analog" : "Silence",
               s_wfmhd_config.blend_out_ms,
               !hd_en ? "HD disabled" : "station blend disable");
    } else if (ctx->hd_total_pushed <= ctx->hd_total_consumed + num_wfm_frames) {
      ctx->blend_state = WFMHD_BLEND_TO_ANALOG;
      log_info("WFMHD: Blending HD%u -> %s (%.0f ms, reason: buffer underrun)",
               active_prog + 1U, is_mps ? "Analog" : "Silence",
               s_wfmhd_config.blend_out_ms);
    } else if (rf_dropout && hd_clean_rem <= bailout_floor) {
      // Cleanly played out pre-dropout HD audio (bridge!) -> smooth fade to Analog
      ctx->blend_state = WFMHD_BLEND_TO_ANALOG;
      const char *reason = !hd_sync ? "lost sync"
                           : (error_streak >= WFMHD_ERROR_BAILOUT_FRAMES)
                               ? "decode errors"
                           : (win_frames >= 8U &&
                              good_pct < WFMHD_EXIT_GOOD_PCT)
                               ? "turbulent FER"
                           : (sync_epoch != ctx->locked_sync_epoch)
                               ? "re-sync epoch"
                               : "low MER";
      log_info("WFMHD: Blending HD%u -> %s (%.0f ms, reason: %s)",
               active_prog + 1U, is_mps ? "Analog" : "Silence",
               s_wfmhd_config.blend_out_ms, reason);
    }
  } else if (ctx->blend_state == WFMHD_BLEND_TO_ANALOG) {
    uint64_t hd_clean_rem = (ctx->hd_clean_end > ctx->hd_total_consumed)
                                ? (ctx->hd_clean_end - ctx->hd_total_consumed)
                                : 0;
    if (hd_rf_healthy && !immediate_bailout && !rf_dropout &&
        ctx->hd_total_consumed >= ctx->hd_last_bad_pos &&
        hd_clean_rem >= ctx->hd_prebuffer_samples + num_wfm_frames) {
      ctx->blend_state = WFMHD_BLEND_TO_HD;
      log_info("WFMHD: Re-acquiring HD%u during fade-out", active_prog + 1U);
    }
  }

  // Target linear HD gain = station SY_IDD_1017s TX gain * user --wfmhd-hd-gain
  float tx_gain_linear = bits_to_float(atomic_load_explicit(
      &ctx->hd_tx_gain_linear_bits[active_prog], memory_order_acquire));
  float target_hd_gain = tx_gain_linear * s_wfmhd_config.hd_gain_val;
  float ramp_in_step = (ctx->active_blend_in_step > 0.0f)
                           ? ctx->active_blend_in_step
                           : (is_mps ? ctx->blend_in_step : ctx->sps_fade_in_step);
  bool need_hd_audio = (ctx->blend_state != WFMHD_BLEND_ANALOG);

  // 7. Sample-by-sample raised-cosine blend at 48 kHz
  for (unsigned int i = 0; i < num_wfm_frames; i++) {
    float ana_l = 0.0f;
    float ana_r = 0.0f;
    wfmhd_read_analog_sample(ctx, chunk_analog_start + i, &ana_l, &ana_r);

    // Smooth HD gain slewing to prevent level-change clicks
    ctx->hd_gain_smoothed +=
        ctx->hd_gain_alpha * (target_hd_gain - ctx->hd_gain_smoothed);

    // Advance blend ramp
    if (ctx->blend_state == WFMHD_BLEND_TO_HD) {
      ctx->blend_alpha += ramp_in_step;
      if (ctx->blend_alpha >= 1.0f) {
        ctx->blend_alpha = 1.0f;
        ctx->blend_state = WFMHD_BLEND_HD;
        log_info("WFMHD: Locked on HD%u (100%% digital)", active_prog + 1U);
      }
    } else if (ctx->blend_state == WFMHD_BLEND_TO_ANALOG) {
      ctx->blend_alpha -= ctx->blend_out_step;
      if (ctx->blend_alpha <= 0.0f) {
        ctx->blend_alpha = 0.0f;
        ctx->blend_state = WFMHD_BLEND_ANALOG;
        ctx->align_locked = false;
        ctx->align_candidate_valid = false;
        ctx->align_wait_samples = 0;
        ctx->align_search_cooldown = 0;
        ctx->reacquire_cooldown_samples = WFMHD_REACQUIRE_COOLDOWN_SAMPLES;
        if (sync_epoch != ctx->locked_sync_epoch) {
          // Discard stale pre-sync ring data so new sync epoch starts clean
          ctx->hd_total_pushed = 0;
          ctx->hd_total_consumed = 0;
          ctx->hd_clean_end = 0;
          ctx->hd_last_bad_pos = 0;
        }
        log_info("WFMHD: Switched to %s",
                 is_mps ? "Analog WFM" : "Silence (waiting for HD)");
      }
    }

    float hd_l = 0.0f;
    float hd_r = 0.0f;
    if (need_hd_audio) {
      wfmhd_read_hd_sample(ctx, ctx->hd_gain_smoothed, &hd_l, &hd_r);
    }

    // Psychoacoustic dB-stretched unity-gain blend curve:
    // w_ana = (1 - c)^2 glides smoothly through -12/-27/-50 dB -> silence so
    // background analog hiss dissolves gently instead of snapping shut, while
    // keeping w_ana + w_hd == 1.0 (exact flat program loudness, click-free on
    // mid-ramp reversal).
    float c = 0.5f * (1.0f - cosf((float)M_PI * ctx->blend_alpha));
    float ana_env = 1.0f - c;
    float w_ana_curve = ana_env * ana_env;
    float w_hd = 1.0f - w_ana_curve;
    float w_ana = is_mps ? w_ana_curve : 0.0f;

    ctx->mix_out_l[i] = ana_l * w_ana + hd_l * w_hd;
    ctx->mix_out_r[i] = ana_r * w_ana + hd_r * w_hd;
  }

  // 8. Interleave 48 kHz stereo float -> S16 and write to audio output
  interleave_f32_to_s16(ctx->mix_out_l, ctx->mix_out_r, ctx->interleaved_pcm,
                        num_wfm_frames);
  audio_output_write(ctx->audio_out, ctx->interleaved_pcm,
                     (size_t)num_wfm_frames * 2U * sizeof(int16_t), mode);
}

// --- Module Interface Implementation ---

static bool output_wfmhd_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  if (!config)
    return false;

  if (s_wfmhd_config.use_world_rds) {
    s_wfmhd_config.rds_standard = WFMHD_RDS_WORLD;
  }

  // 1. Force CF32 baseband format and native FM NRSC5 rate (744,187.5 Hz)
  config->baseband_sample_format.format = CF32;

  if (config->baseband_sample_rate.source != CONFIG_SOURCE_UNSET) {
    if (fabs(config->baseband_sample_rate.rate_hz - WFMHD_INPUT_RATE_HZ) >
        0.5) {
      log_error("WFMHD: Invalid baseband rate %.15g Hz. WFMHD requires "
                "exactly %.15g Hz (native FM NRSC5 rate).",
                config->baseband_sample_rate.rate_hz, WFMHD_INPUT_RATE_HZ);
      return false;
    }
  } else {
    config->baseband_sample_rate.rate_hz = WFMHD_INPUT_RATE_HZ;
    config->baseband_sample_rate.source = CONFIG_SOURCE_MODULE_DEFAULT;
  }

  // 2. Validate program ID
  if (s_wfmhd_config.program_id < 0 || s_wfmhd_config.program_id > 7) {
    log_error("WFMHD: Invalid program ID %d. Must be 0-7 (HD1-HD8).",
              s_wfmhd_config.program_id);
    return false;
  }

  // 3. Validate WFM stereo flags
  if (s_wfmhd_config.force_stereo && s_wfmhd_config.force_mono) {
    log_error("WFMHD: Cannot force both Stereo and Mono simultaneously.");
    return false;
  }
  if (s_wfmhd_config.force_mono) {
    s_wfmhd_config.stereo_mode = WFMHD_STEREO_FORCE_MONO;
  } else if (s_wfmhd_config.force_stereo) {
    s_wfmhd_config.stereo_mode = WFMHD_STEREO_FORCE_STEREO;
  } else {
    s_wfmhd_config.stereo_mode = WFMHD_STEREO_AUTO;
  }

  // 4. Validate blend / delay parameters
  if (s_wfmhd_config.blend_in_ms < 5.0f ||
      s_wfmhd_config.blend_in_ms > WFMHD_MAX_BLEND_MS) {
    log_error("WFMHD: --wfmhd-blend-in-ms must be between 5 and %.0f ms.",
              WFMHD_MAX_BLEND_MS);
    return false;
  }
  if (s_wfmhd_config.blend_out_ms < 5.0f ||
      s_wfmhd_config.blend_out_ms > WFMHD_MAX_BLEND_MS) {
    log_error("WFMHD: --wfmhd-blend-out-ms must be between 5 and %.0f ms.",
              WFMHD_MAX_BLEND_MS);
    return false;
  }
  if (s_wfmhd_config.analog_delay_ms < 0.0f ||
      s_wfmhd_config.analog_delay_ms > (float)WFMHD_MAX_DELAY_MS) {
    log_error("WFMHD: --wfmhd-analog-delay-ms must be between 0 and %d ms.",
              WFMHD_MAX_DELAY_MS);
    return false;
  }
  if (s_wfmhd_config.hd_delay_ms >= 0.0f &&
      s_wfmhd_config.hd_delay_ms > (float)WFMHD_MAX_DELAY_MS) {
    log_error("WFMHD: --wfmhd-hd-delay-ms must be between 0 and %d ms.",
              WFMHD_MAX_DELAY_MS);
    return false;
  }
  if (s_wfmhd_config.hold_frames < 1 || s_wfmhd_config.hold_frames > 500) {
    log_error("WFMHD: --wfmhd-hold-frames must be between 1 and 500.");
    return false;
  }
  if (s_wfmhd_config.deemph_us <= 0.0f) {
    log_error("WFMHD: --wfmhd-de-emphasis-time must be > 0.");
    return false;
  }

  if (s_wfmhd_config.aas_dir_arg &&
      !platform_is_directory(s_wfmhd_config.aas_dir_arg)) {
    log_error("WFMHD: AAS directory '%s' is invalid or not a directory.",
              s_wfmhd_config.aas_dir_arg);
    return false;
  }

  return true;
}

static bool output_wfmhd_initialize(ModuleContext *context) {
  AppContext *app = context->app;

#ifdef _WIN32
  if (!wfmhd_load_nrsc5_dll())
    return false;
#endif

  if (s_wfmhd_config.raw_mpx_stdout) {
    if (!platform_set_binary_mode(stdout)) {
      log_error("WFMHD: Failed to set stdout to binary mode.");
      return false;
    }
  }

  WfmHdContext *ctx = (WfmHdContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(WfmHdContext), true);
  if (!ctx)
    return false;
  app->module.output_private_data = ctx;

  ctx->process_chain_mode = app->process_chain_mode;
  ctx->stereo_mode = s_wfmhd_config.stereo_mode;
  ctx->wfm_gain = s_wfmhd_config.wfm_gain_val;
  ctx->mpx_samplerate = (float)WFMHD_MPX_RATE_HZ;

  // 1. Initialize shared 48 kHz stereo audio output
  ctx->audio_out =
      audio_output_create(app, WFMHD_AUDIO_SAMPLE_RATE, WFMHD_AUDIO_CHANNELS,
                          app->module.input_info.demod_audio_buffer_size);
  if (!ctx->audio_out)
    return false;

  // 2. Create 3:1 anti-aliasing + IBOC-rejecting FIR decimator for WFM
  float *decim_taps = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena, WFMHD_DECIM_FIR_TAPS * sizeof(float),
      false);
  if (!decim_taps)
    return false;
  float decim_fc = WFMHD_DECIM_CUTOFF_HZ / (float)WFMHD_INPUT_RATE_HZ;
  liquid_firdes_kaiser(WFMHD_DECIM_FIR_TAPS, decim_fc, WFMHD_DECIM_ATTEN_DB,
                       0.0f, decim_taps);
  wfmhd_normalize_fir_dc_gain(decim_taps, WFMHD_DECIM_FIR_TAPS);
  ctx->iq_decim =
      firdecim_crcf_create(WFMHD_DECIM_FACTOR, decim_taps, WFMHD_DECIM_FIR_TAPS);
  if (!ctx->iq_decim)
    return false;

  // 3. Create WFM DSP chain at 248,062.5 Hz
  float mpx_rate = ctx->mpx_samplerate;
  float kf = 75000.0f / mpx_rate;
  ctx->fm_demod = freqdem_create(kf);

  ctx->nco_pilot_approx = nco_crcf_create(LIQUID_VCO);
  nco_crcf_set_frequency(ctx->nco_pilot_approx,
                         wfmhd_angular_freq(WFMHD_PILOT_HZ, mpx_rate));

  ctx->nco_pilot_exact = nco_crcf_create(LIQUID_VCO);
  nco_crcf_set_frequency(ctx->nco_pilot_exact,
                         wfmhd_angular_freq(WFMHD_PILOT_HZ, mpx_rate));
  nco_crcf_pll_set_bandwidth(ctx->nco_pilot_exact, WFMHD_PLL_BW_HZ / mpx_rate);

  ctx->nco_stereo_subcarrier = nco_crcf_create(LIQUID_VCO);
  nco_crcf_set_frequency(ctx->nco_stereo_subcarrier,
                         2.0f * wfmhd_angular_freq(WFMHD_PILOT_HZ, mpx_rate));

  unsigned int pilot_fir_half =
      (unsigned int)(mpx_rate * 1e-6f * WFMHD_PILOT_FIR_USEC);
  unsigned int pilot_fir_len = pilot_fir_half * 2U + 1U;
  float *pilot_taps = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena, pilot_fir_len * sizeof(float), false);
  if (!pilot_taps)
    return false;
  liquid_firdes_kaiser(pilot_fir_len, WFMHD_PILOT_FIR_HALFBAND / mpx_rate,
                       context->config->dsp.filter.args.attenuation, 0.0f,
                       pilot_taps);
  wfmhd_normalize_fir_dc_gain(pilot_taps, pilot_fir_len);
  ctx->fir_pilot = firfilt_crcf_create(pilot_taps, pilot_fir_len);

  unsigned int audio_fir_len =
      (unsigned int)(WFMHD_AUDIO_FIR_LEN_USEC * 1e-6f * mpx_rate);
  if ((audio_fir_len & 1U) == 0U)
    audio_fir_len++;
  float *audio_taps = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena, audio_fir_len * sizeof(float), false);
  if (!audio_taps)
    return false;
  liquid_firdes_kaiser(audio_fir_len, WFMHD_AUDIO_FIR_CUTOFF / mpx_rate,
                       context->config->dsp.filter.args.attenuation, 0.0f,
                       audio_taps);
  wfmhd_normalize_fir_dc_gain(audio_taps, audio_fir_len);
  ctx->fir_sum = firfilt_rrrf_create(audio_taps, audio_fir_len);
  ctx->fir_diff = firfilt_rrrf_create(audio_taps, audio_fir_len);

  wfmhd_deemphasis_init(&ctx->deemphasis, s_wfmhd_config.deemph_us, mpx_rate);
  wfmhd_running_average_init(&ctx->pilotnoise);

  // WFM output resamplers: 248,062.5 Hz -> 48,000 Hz
  ctx->wfm_output_resample_ratio = (float)WFMHD_AUDIO_SAMPLE_RATE / mpx_rate;
  ctx->wfm_resamp_l =
      msresamp_rrrf_create(ctx->wfm_output_resample_ratio,
                           context->config->dsp.filter.args.attenuation);
  ctx->wfm_resamp_r =
      msresamp_rrrf_create(ctx->wfm_output_resample_ratio,
                           context->config->dsp.filter.args.attenuation);

  // 4. Allocate output-thread scratch buffers from setup_arena
  size_t max_iq_samples = app->process_chain.alloc_size_samples;
  ctx->decim_iq_capacity = (max_iq_samples / WFMHD_DECIM_FACTOR) + 16U;
  size_t max_audio_out =
      (size_t)ceil((double)ctx->decim_iq_capacity *
                   (double)ctx->wfm_output_resample_ratio) +
      128U;
  size_t max_wfm_buf = (ctx->decim_iq_capacity > max_audio_out)
                           ? ctx->decim_iq_capacity
                           : max_audio_out;
  ctx->mix_buf_capacity = max_audio_out;

  ctx->decim_iq_buffer = (liquid_float_complex *)mem_arena_alloc(
      &app->process_chain.setup_arena,
      ctx->decim_iq_capacity * sizeof(liquid_float_complex), false);
  ctx->mpx_buffer = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                             max_wfm_buf * sizeof(float),
                                             false);
  ctx->wfm_audio_l = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                              max_wfm_buf * sizeof(float),
                                              false);
  ctx->wfm_audio_r = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                              max_wfm_buf * sizeof(float),
                                              false);
  ctx->mix_out_l = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                            max_audio_out * sizeof(float),
                                            false);
  ctx->mix_out_r = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                            max_audio_out * sizeof(float),
                                            false);
  ctx->interleaved_pcm = (int16_t *)mem_arena_alloc(
      &app->process_chain.setup_arena, max_audio_out * 2U * sizeof(int16_t),
      false);

  if (!ctx->decim_iq_buffer || !ctx->mpx_buffer || !ctx->wfm_audio_l ||
      !ctx->wfm_audio_r || !ctx->mix_out_l || !ctx->mix_out_r ||
      !ctx->interleaved_pcm) {
    return false;
  }

  if (s_wfmhd_config.raw_mpx_stdout) {
    ctx->mpx_s16_buffer = (int16_t *)mem_arena_alloc(
        &app->process_chain.setup_arena, max_wfm_buf * sizeof(int16_t), false);
    if (!ctx->mpx_s16_buffer)
      return false;
  }

  // 5. Allocate Shared 8-Second Analog & HD Alignment History Rings + 2kHz Scratch
  ctx->ring_capacity = WFMHD_RING_CAPACITY;
  ctx->analog_ring_l = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena, ctx->ring_capacity * sizeof(float), true);
  ctx->analog_ring_r = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena, ctx->ring_capacity * sizeof(float), true);
  ctx->hd_ring_l = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                            ctx->ring_capacity * sizeof(float),
                                            true);
  ctx->hd_ring_r = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                            ctx->ring_capacity * sizeof(float),
                                            true);
  size_t ds_buf_len = (size_t)WFMHD_ALIGN_MAX_HIST_DS + 64U;
  ctx->corr_ana_ds = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                              ds_buf_len * sizeof(float), true);
  ctx->corr_hd_ds = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                             ds_buf_len * sizeof(float), true);
  ctx->corr_prefix_sum = (double *)mem_arena_alloc(
      &app->process_chain.setup_arena, (ds_buf_len + 1U) * sizeof(double),
      true);
  ctx->corr_prefix_sq = (double *)mem_arena_alloc(
      &app->process_chain.setup_arena, (ds_buf_len + 1U) * sizeof(double),
      true);
  if (!ctx->analog_ring_l || !ctx->analog_ring_r || !ctx->hd_ring_l ||
      !ctx->hd_ring_r || !ctx->corr_ana_ds || !ctx->corr_hd_ds ||
      !ctx->corr_prefix_sum || !ctx->corr_prefix_sq) {
    return false;
  }

  // Explicit manual delay overrides auto-alignment
  bool manual_delay_requested = (s_wfmhd_config.analog_delay_ms > 0.0f) ||
                                (s_wfmhd_config.hd_delay_ms >= 0.0f);
  ctx->auto_align_enabled =
      (!s_wfmhd_config.no_auto_align) && (!manual_delay_requested);
  ctx->align_locked = false;
  ctx->hd_polarity = 1.0f;

  ctx->analog_delay_active_samples =
      (size_t)(((double)s_wfmhd_config.analog_delay_ms *
                (double)WFMHD_AUDIO_SAMPLE_RATE) /
               1000.0);
  if (ctx->analog_delay_active_samples >= ctx->ring_capacity - 2048U)
    ctx->analog_delay_active_samples = ctx->ring_capacity - 2048U;
  ctx->analog_delay_prev_samples = ctx->analog_delay_active_samples;
  ctx->analog_delay_xfade_total =
      (size_t)((WFMHD_DELAY_XFADE_MS * WFMHD_AUDIO_SAMPLE_RATE) / 1000U);
  ctx->analog_delay_xfade_remaining = 0;

  // 6. Initialize RDS decoder (unless disabled)
  if (!s_wfmhd_config.rds_disable) {
    bool is_rbds = (s_wfmhd_config.rds_standard == WFMHD_RDS_RBDS);
    ctx->redsea = libredsea_init(ctx->mpx_samplerate, is_rbds,
                                 &app->process_chain.setup_arena);
    memset(&ctx->last_rds_state, 0, sizeof(RdsState));
    ctx->rds_display_counter = 0;
    ctx->rds_display_threshold =
        (size_t)(ctx->mpx_samplerate * CONSOLE_UPDATE_INTERVAL_SEC);
  } else {
    ctx->redsea = NULL;
  }

  ctx->stat_rate_threshold =
      (size_t)(ctx->mpx_samplerate * CONSOLE_UPDATE_INTERVAL_SEC);

  // 7. Initialize Blend Engine Parameters
  ctx->blend_state = WFMHD_BLEND_ANALOG;
  ctx->blend_alpha = 0.0f;
  ctx->blend_in_step =
      1000.0f / (s_wfmhd_config.blend_in_ms * (float)WFMHD_AUDIO_SAMPLE_RATE);
  ctx->fallback_blend_step =
      1000.0f / (WFMHD_FALLBACK_BLEND_IN_MS * (float)WFMHD_AUDIO_SAMPLE_RATE);
  ctx->active_blend_in_step = ctx->blend_in_step;
  ctx->blend_out_step =
      1000.0f / (s_wfmhd_config.blend_out_ms * (float)WFMHD_AUDIO_SAMPLE_RATE);
  ctx->sps_fade_in_step =
      1000.0f / (WFMHD_SPS_FADE_IN_MS * (float)WFMHD_AUDIO_SAMPLE_RATE);
  ctx->hd_gain_smoothed = s_wfmhd_config.hd_gain_val;
  ctx->hd_gain_alpha = 1.0f - expf(-1.0f / (0.050f * (float)WFMHD_AUDIO_SAMPLE_RATE));
  ctx->last_program_seen = (unsigned int)s_wfmhd_config.program_id;
  ctx->cb_last_program = (unsigned int)s_wfmhd_config.program_id;
  ctx->hd_prebuffer_samples =
      (size_t)(((double)WFMHD_HD_PREBUFFER_MS *
                (double)WFMHD_AUDIO_SAMPLE_RATE) /
               1000.0);
  ctx->blend_out_samples =
      (size_t)ceil(((double)s_wfmhd_config.blend_out_ms *
                    (double)WFMHD_AUDIO_SAMPLE_RATE) /
                   1000.0);

  // 8. Initialize Lock-Free SPSC HD Audio RingBuffer + Callback Resamplers
  size_t hd_rb_bytes = (size_t)WFMHD_HD_RB_SECONDS *
                       (size_t)WFMHD_AUDIO_SAMPLE_RATE * 2U * sizeof(float);
  ctx->hd_audio_rb =
      ring_buffer_create(hd_rb_bytes, &app->process_chain.setup_arena);
  if (!ctx->hd_audio_rb)
    return false;

  float hd_resample_ratio =
      (float)WFMHD_AUDIO_SAMPLE_RATE / (float)WFMHD_NRSC5_AUDIO_RATE;
  ctx->hd_resamp_l = msresamp_rrrf_create(hd_resample_ratio, 60.0f);
  ctx->hd_resamp_r = msresamp_rrrf_create(hd_resample_ratio, 60.0f);
  if (!ctx->hd_resamp_l || !ctx->hd_resamp_r)
    return false;

  ctx->hd_cb_out_capacity =
      (size_t)ceil((double)WFMHD_MAX_NRSC5_CALLBACK_SAMPLES *
                   (double)hd_resample_ratio) +
      128U;
  ctx->hd_cb_in_l = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena,
      WFMHD_MAX_NRSC5_CALLBACK_SAMPLES * sizeof(float), false);
  ctx->hd_cb_in_r = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena,
      WFMHD_MAX_NRSC5_CALLBACK_SAMPLES * sizeof(float), false);
  ctx->hd_cb_out_l = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                              ctx->hd_cb_out_capacity *
                                                  sizeof(float),
                                              false);
  ctx->hd_cb_out_r = (float *)mem_arena_alloc(&app->process_chain.setup_arena,
                                              ctx->hd_cb_out_capacity *
                                                  sizeof(float),
                                              false);
  ctx->hd_cb_interleaved = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena,
      ctx->hd_cb_out_capacity * 2U * sizeof(float), false);
  if (!ctx->hd_cb_in_l || !ctx->hd_cb_in_r || !ctx->hd_cb_out_l ||
      !ctx->hd_cb_out_r || !ctx->hd_cb_interleaved) {
    return false;
  }

  // 9. Initialize Atomics BEFORE Starting libnrsc5 Thread
  atomic_store_explicit(&ctx->active_program,
                        (unsigned int)s_wfmhd_config.program_id,
                        memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_enabled, !s_wfmhd_config.analog_only,
                        memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_program_switch_requested, false,
                        memory_order_relaxed);
  atomic_store_explicit(&ctx->align_nudge_ms, 0, memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_synchronized, false, memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_sync_epoch, 0U, memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_clean_streak, 0U, memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_error_streak, 0U, memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_good_pct, 0U, memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_window_frames, 0U, memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_bad_frame_counter, 0U, memory_order_relaxed);
  for (unsigned int p = 0; p < WFMHD_MAX_PROGRAMS; p++) {
    atomic_store_explicit(&ctx->hd_blend_control[p], (int)NRSC5_BLEND_ENABLE,
                          memory_order_relaxed);
    atomic_store_explicit(&ctx->hd_tx_gain_linear_bits[p], float_to_bits(1.0f),
                          memory_order_relaxed);
    atomic_store_explicit(&ctx->hd_common_delay_frames[p], 0U,
                          memory_order_relaxed);
  }
  atomic_store_explicit(&ctx->hd_mer_valid, false, memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_mer_lower_bits, float_to_bits(0.0f),
                        memory_order_relaxed);
  atomic_store_explicit(&ctx->hd_mer_upper_bits, float_to_bits(0.0f),
                        memory_order_relaxed);

  // 10. Open and Start libnrsc5 FM Decoder Pipe
  const char *ver_str = NULL;
  nrsc5_get_version(&ver_str);
  log_info("WFMHD: libnrsc5 version %s", WFMHD_SAFE_STR(ver_str));

  if (nrsc5_open_pipe(&ctx->nrsc5_instance) != 0) {
    log_fatal("WFMHD: Failed to open NRSC5 decoder pipe.");
    return false;
  }
  if (nrsc5_set_mode(ctx->nrsc5_instance, NRSC5_MODE_FM) != 0) {
    log_fatal("WFMHD: Failed to set NRSC5 decoder mode to FM.");
    nrsc5_close(ctx->nrsc5_instance);
    ctx->nrsc5_instance = NULL;
    return false;
  }
  nrsc5_set_callback(ctx->nrsc5_instance, wfmhd_nrsc5_event_callback, ctx);
  nrsc5_start(ctx->nrsc5_instance);

  log_info("WFMHD: Hybrid FM+HD Ready | IQ %.1f Hz -> WFM %.1f Hz + NRSC5 | "
           "Audio %d Hz | Program HD%d | Blend %.0f/%.0f ms",
           WFMHD_INPUT_RATE_HZ, WFMHD_MPX_RATE_HZ, WFMHD_AUDIO_SAMPLE_RATE,
           s_wfmhd_config.program_id + 1, s_wfmhd_config.blend_in_ms,
           s_wfmhd_config.blend_out_ms);
  log_info("WFMHD: Keys: [0-7] HD1-HD8 | [h] Toggle HD/Analog | "
           "[ / ] Analog Delay +/-%d ms",
           WFMHD_DELAY_NUDGE_STEP_MS);

  return true;
}

static void output_wfmhd_reset(ModuleContext *context) {
  WfmHdContext *ctx = (WfmHdContext *)context->app->module.output_private_data;
  if (!ctx)
    return;
  ctx->decim_carry_count = 0;
  ctx->blend_state = WFMHD_BLEND_ANALOG;
  ctx->blend_alpha = 0.0f;
  ctx->last_hd_l = 0.0f;
  ctx->last_hd_r = 0.0f;
  ctx->align_locked = false;
  ctx->cached_lag_valid = false;
  ctx->align_wait_samples = 0;
  ctx->align_search_cooldown = 0;
  ctx->reacquire_cooldown_samples = 0;
  ctx->hd_polarity = 1.0f;
  ctx->analog_total_written = 0;
  ctx->hd_total_pushed = 0;
  ctx->hd_total_consumed = 0;
  ctx->hd_clean_end = 0;
  ctx->hd_last_bad_pos = 0;
  ctx->analog_delay_xfade_remaining = 0;
  ctx->hd_xfade_remaining = 0;
  if (ctx->analog_ring_l && ctx->analog_ring_r && ctx->ring_capacity > 0) {
    memset(ctx->analog_ring_l, 0, ctx->ring_capacity * sizeof(float));
    memset(ctx->analog_ring_r, 0, ctx->ring_capacity * sizeof(float));
  }
  if (ctx->hd_ring_l && ctx->hd_ring_r && ctx->ring_capacity > 0) {
    memset(ctx->hd_ring_l, 0, ctx->ring_capacity * sizeof(float));
    memset(ctx->hd_ring_r, 0, ctx->ring_capacity * sizeof(float));
  }
  if (ctx->hd_audio_rb) {
    wfmhd_flush_hd_audio_rb(ctx);
  }
}

static void output_wfmhd_flush(ModuleContext *context) {
  WfmHdContext *ctx = (WfmHdContext *)context->app->module.output_private_data;
  if (!ctx)
    return;
  if (is_shutdown_requested()) {
    if (ctx->hd_audio_rb)
      ring_buffer_shutdown(ctx->hd_audio_rb);
    if (ctx->audio_out)
      audio_output_clear(ctx->audio_out);
  } else {
    if (ctx->audio_out)
      audio_output_drain(ctx->audio_out);
  }
}

static size_t output_wfmhd_write_chunk(ModuleContext *context,
                                       const void *buffer, size_t input_bytes) {
  AppContext *app = context->app;
  WfmHdContext *ctx = (WfmHdContext *)app->module.output_private_data;
  if (!ctx || input_bytes == 0)
    return 0;

  unsigned int num_frames =
      (unsigned int)(input_bytes / app->module.output_bytes_per_iq_sample);
  if (num_frames == 0)
    return 0;

  const ComplexFloat *iq = (const ComplexFloat *)buffer;

  // 1. Feed native 744,187.5 Hz CF32 IQ to NRSC5 (only when HD isn't dead)
  if (ctx->nrsc5_instance) {
    int rc = nrsc5_pipe_samples_cf32(ctx->nrsc5_instance, (const float *)iq,
                                     num_frames * 2U);
    if (rc != 0) {
      log_error("WFMHD [HD]: Failed to pipe IQ samples to NRSC5 decoder.");
    }
  }

  // 2. Decimate 3:1 (248,062.5 Hz) with IBOC sideband rejection for WFM
  unsigned int mpx_frames = wfmhd_decimate_iq_for_wfm(ctx, iq, num_frames);
  if (mpx_frames == 0)
    return input_bytes;

  // 3. Analog WFM discriminator -> MPX baseband
  wfmhd_demod_fm_to_mpx(ctx, mpx_frames);

  // 4. 57 kHz BPSK RDS/RBDS decode
  if (ctx->redsea) {
    wfmhd_demod_rds(ctx, mpx_frames);
  }

  // 5. 38 kHz stereo DSB-SC demodulation + de-emphasis
  wfmhd_demod_dsb_stereo(ctx, mpx_frames);

  // 6. Periodic hybrid status log
  if (ctx->stat_counter >= ctx->stat_rate_threshold) {
    wfmhd_log_reception_stats(ctx);
  }

  // 7. Resample WFM stereo L/R from 248,062.5 Hz -> 48,000 Hz
  unsigned int out_l = 0;
  unsigned int out_r = 0;
  msresamp_rrrf_execute(ctx->wfm_resamp_l, ctx->wfm_audio_l, mpx_frames,
                        ctx->wfm_audio_l, &out_l);
  msresamp_rrrf_execute(ctx->wfm_resamp_r, ctx->wfm_audio_r, mpx_frames,
                        ctx->wfm_audio_r, &out_r);
  unsigned int audio_frames = (out_l < out_r) ? out_l : out_r;
  if (audio_frames > ctx->mix_buf_capacity)
    audio_frames = (unsigned int)ctx->mix_buf_capacity;

  // 8. Blend WFM (48 kHz) + HD Radio (48 kHz) and write to shared audio output
  wfmhd_mix_and_output_audio(ctx, audio_frames, app->process_chain_mode);

  return input_bytes;
}

static void output_wfmhd_cleanup(ModuleContext *context) {
  AppContext *app = context->app;
  if (!app->module.output_private_data)
    return;
  WfmHdContext *ctx = (WfmHdContext *)app->module.output_private_data;

  // CRITICAL: Stop and close libnrsc5 FIRST so its callback thread has fully
  // exited before we destroy hd_audio_rb, resamplers, or audio_out.
  if (ctx->hd_audio_rb)
    ring_buffer_shutdown(ctx->hd_audio_rb);

  if (ctx->nrsc5_instance) {
    nrsc5_stop(ctx->nrsc5_instance);
    nrsc5_close(ctx->nrsc5_instance);
    ctx->nrsc5_instance = NULL;
  }

  if (ctx->audio_out) {
    audio_output_destroy(ctx->audio_out);
    ctx->audio_out = NULL;
  }

  if (ctx->hd_audio_rb) {
    ring_buffer_destroy(ctx->hd_audio_rb);
    ctx->hd_audio_rb = NULL;
  }

  if (ctx->hd_resamp_l)
    msresamp_rrrf_destroy(ctx->hd_resamp_l);
  if (ctx->hd_resamp_r)
    msresamp_rrrf_destroy(ctx->hd_resamp_r);

  if (ctx->iq_decim)
    firdecim_crcf_destroy(ctx->iq_decim);
  if (ctx->fm_demod)
    freqdem_destroy(ctx->fm_demod);
  if (ctx->nco_pilot_approx)
    nco_crcf_destroy(ctx->nco_pilot_approx);
  if (ctx->nco_pilot_exact)
    nco_crcf_destroy(ctx->nco_pilot_exact);
  if (ctx->nco_stereo_subcarrier)
    nco_crcf_destroy(ctx->nco_stereo_subcarrier);
  if (ctx->fir_pilot)
    firfilt_crcf_destroy(ctx->fir_pilot);
  if (ctx->fir_sum)
    firfilt_rrrf_destroy(ctx->fir_sum);
  if (ctx->fir_diff)
    firfilt_rrrf_destroy(ctx->fir_diff);
  wfmhd_deemphasis_destroy(&ctx->deemphasis);
  if (ctx->wfm_resamp_l)
    msresamp_rrrf_destroy(ctx->wfm_resamp_l);
  if (ctx->wfm_resamp_r)
    msresamp_rrrf_destroy(ctx->wfm_resamp_r);

  if (ctx->redsea) {
    libredsea_free(ctx->redsea);
    ctx->redsea = NULL;
  }
}

static void output_wfmhd_on_keypress(ModuleContext *context, int key) {
  WfmHdContext *ctx = (WfmHdContext *)context->app->module.output_private_data;
  if (!ctx)
    return;

  if (key >= '0' && key <= '7') {
    unsigned int new_prog = (unsigned int)(key - '0');
    unsigned int cur_prog =
        atomic_load_explicit(&ctx->active_program, memory_order_relaxed);
    if (cur_prog != new_prog) {
      atomic_store_explicit(&ctx->active_program, new_prog,
                            memory_order_release);
      atomic_store_explicit(&ctx->hd_clean_streak, 0U, memory_order_release);
      atomic_store_explicit(&ctx->hd_error_streak, 0U, memory_order_release);
      atomic_store_explicit(&ctx->hd_good_pct, 0U, memory_order_release);
      atomic_store_explicit(&ctx->hd_window_frames, 0U, memory_order_release);
      atomic_store_explicit(&ctx->hd_program_switch_requested, true,
                            memory_order_release);
      log_info("WFMHD: Selected program %u (HD%u%s)", new_prog, new_prog + 1U,
               new_prog == 0U ? " - Hybrid FM/HD" : " - Digital SPS");
    }
  } else if (key == 'h' || key == 'H') {
    bool prev = atomic_load_explicit(&ctx->hd_enabled, memory_order_relaxed);
    bool next = !prev;
    atomic_store_explicit(&ctx->hd_enabled, next, memory_order_release);
    log_info("WFMHD: HD Radio %s",
             next ? "ENABLED (auto-blend)" : "DISABLED (forced Analog WFM)");
  } else if (key == '[') {
    int cur = atomic_load_explicit(&ctx->align_nudge_ms, memory_order_relaxed);
    int next = cur - WFMHD_DELAY_NUDGE_STEP_MS;
    if (next < -WFMHD_MAX_DELAY_MS)
      next = -WFMHD_MAX_DELAY_MS;
    atomic_store_explicit(&ctx->align_nudge_ms, next, memory_order_relaxed);
    log_info("WFMHD: Time-alignment nudge -> %+d ms", next);
  } else if (key == ']') {
    int cur = atomic_load_explicit(&ctx->align_nudge_ms, memory_order_relaxed);
    int next = cur + WFMHD_DELAY_NUDGE_STEP_MS;
    if (next > WFMHD_MAX_DELAY_MS)
      next = WFMHD_MAX_DELAY_MS;
    atomic_store_explicit(&ctx->align_nudge_ms, next, memory_order_relaxed);
    log_info("WFMHD: Time-alignment nudge -> %+d ms", next);
  }
}

static void output_wfmhd_get_summary_info(const ModuleContext *context,
                                          SummaryInfo *info) {
  (void)context;
  utility_add_summary_item(info, "Output Type",
                           "Hybrid WFM + NRSC5 (HD Radio)");
  utility_add_summary_item(info, "Audio Sample Rate", "%d Hz",
                           WFMHD_AUDIO_SAMPLE_RATE);
  utility_add_summary_item(info, "Initial Program", "%d (HD%d)",
                           s_wfmhd_config.program_id,
                           s_wfmhd_config.program_id + 1);
  utility_add_summary_item(info, "HD Blend Ramps", "%.0f ms in / %.0f ms out",
                           s_wfmhd_config.blend_in_ms,
                           s_wfmhd_config.blend_out_ms);
  bool manual_delay = (s_wfmhd_config.analog_delay_ms > 0.0f) ||
                      (s_wfmhd_config.hd_delay_ms >= 0.0f);
  if (!s_wfmhd_config.no_auto_align && !manual_delay) {
    utility_add_summary_item(info, "Time Alignment",
                             "Auto (cross-correlation)");
  } else if (s_wfmhd_config.hd_delay_ms >= 0.0f) {
    utility_add_summary_item(info, "Time Alignment", "Manual HD delay %.0f ms",
                             s_wfmhd_config.hd_delay_ms);
  } else {
    utility_add_summary_item(info, "Time Alignment",
                             "Manual Analog delay %.0f ms",
                             s_wfmhd_config.analog_delay_ms);
  }
  utility_add_summary_item(info, "De-emphasis", "%.0f us",
                           s_wfmhd_config.deemph_us);
}

// clang-format off
static const struct argparse_option output_wfmhd_cli_options[] = {
    OPT_GROUP("Hybrid WFM + HD Radio Output (wfmhd)"),
    OPT_INTEGER(0, "wfmhd-program", &s_wfmhd_config.program_id,
                "Initial HD program/subchannel (0-7, default: 0 = HD1). Press 0-7 live to switch.",
                NULL, 0, 0),
    OPT_STRING(0, "wfmhd-aas-dir", &s_wfmhd_config.aas_dir_arg,
               "Directory to dump HD Radio AAS files (logos, maps, etc).",
               NULL, 0, 0),
    OPT_FLOAT(0, "wfmhd-de-emphasis-time", &s_wfmhd_config.deemph_us,
              "Set analog FM de-emphasis time constant in microseconds (default: 75.0).",
              NULL, 0, 0),
    OPT_FLOAT(0, "wfmhd-wfm-gain", &s_wfmhd_config.wfm_gain_val,
              "Set analog WFM audio gain (default: 5.0).", NULL, 0, 0),
    OPT_FLOAT(0, "wfmhd-hd-gain", &s_wfmhd_config.hd_gain_val,
              "Set HD digital audio gain multiplier (default: 1.0, combined with TX gain).",
              NULL, 0, 0),
    OPT_BOOLEAN(0, "wfmhd-force-stereo", &s_wfmhd_config.force_stereo,
                "Force analog WFM stereo decoding.", NULL, 0, 0),
    OPT_BOOLEAN(0, "wfmhd-force-mono", &s_wfmhd_config.force_mono,
                "Force analog WFM mono output.", NULL, 0, 0),
    OPT_BOOLEAN(0, "wfmhd-raw-mpx-stdout", &s_wfmhd_config.raw_mpx_stdout,
                "Pipe raw analog MPX data (S16 Mono) to stdout while playing audio.",
                NULL, 0, 0),
    OPT_BOOLEAN(0, "wfmhd-no-rds", &s_wfmhd_config.rds_disable,
                "Disable analog RDS/RBDS decoding.", NULL, 0, 0),
    OPT_BOOLEAN(0, "wfmhd-rds", &s_wfmhd_config.use_world_rds,
                "Use World RDS standard (default: US RBDS).", NULL, 0, 0),
    OPT_BOOLEAN(0, "wfmhd-analog-only", &s_wfmhd_config.analog_only,
                "Start in forced analog WFM mode (press 'h' to toggle HD blending).",
                NULL, 0, 0),
    OPT_BOOLEAN(0, "wfmhd-force-hd", &s_wfmhd_config.force_hd,
                "Allow HD1 blending even if station transmits blend_control=DISABLE.",
                NULL, 0, 0),
    OPT_BOOLEAN(0, "wfmhd-no-auto-align", &s_wfmhd_config.no_auto_align,
                "Disable automatic HD1-to-Analog cross-correlation time alignment.",
                NULL, 0, 0),
    OPT_FLOAT(0, "wfmhd-blend-in-ms", &s_wfmhd_config.blend_in_ms,
              "Analog-to-HD blend duration in ms (default: 2000.0 when aligned).",
              NULL, 0, 0),
    OPT_FLOAT(0, "wfmhd-blend-out-ms", &s_wfmhd_config.blend_out_ms,
              "HD-to-Analog bailout blend duration in ms (default: 100.0).",
              NULL, 0, 0),
    OPT_FLOAT(0, "wfmhd-analog-delay-ms", &s_wfmhd_config.analog_delay_ms,
              "Manual Analog WFM delay in ms (0-7500; disables auto-align when >0).",
              NULL, 0, 0),
    OPT_FLOAT(0, "wfmhd-hd-delay-ms", &s_wfmhd_config.hd_delay_ms,
              "Manual HD1 audio buffer delay in ms (0-7500; disables auto-align when set).",
              NULL, 0, 0),
    OPT_INTEGER(0, "wfmhd-hold-frames", &s_wfmhd_config.hold_frames,
                "Minimum HDC frames in quality window before blending to HD1 (default: 16, ~0.75s).",
                NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *output_wfmhd_get_cli_options(int *count) {
  *count =
      sizeof(output_wfmhd_cli_options) / sizeof(output_wfmhd_cli_options[0]);
  return output_wfmhd_cli_options;
}

static void output_wfmhd_get_pipeline_requirements(
    const struct AppConfig *config, double *rate, SampleFormat *format,
    float *gain, struct OutputAgcConfig *agc) {
  *rate = config->baseband_sample_rate.rate_hz;
  *format = config->baseband_sample_format.format;
  *gain = config->dsp.baseband_gain;
  *agc = config->dsp.baseband_agc;
}

static OutputModuleInterface s_output_wfmhd_api = {
    .get_pipeline_requirements = output_wfmhd_get_pipeline_requirements,
    .validate_options = output_wfmhd_validate_options,
    .initialize = output_wfmhd_initialize,
    .write_chunk = output_wfmhd_write_chunk,
    .reset = output_wfmhd_reset,
    .flush = output_wfmhd_flush,
    .cleanup = output_wfmhd_cleanup,
    .get_summary_info = output_wfmhd_get_summary_info,
    .on_keypress = output_wfmhd_on_keypress,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "wfmhd",
      .type = MODULE_TYPE_OUTPUT,
      .payload = PAYLOAD_AUDIO,
      .api = (void *)&s_output_wfmhd_api,
      .set_default_config = NULL,
      .get_cli_options = output_wfmhd_get_cli_options,
      .requires_input_path = false,
      .requires_output_path = false,
      .module_defines_format = true,
  };
  module_registry_add(&m);
}
