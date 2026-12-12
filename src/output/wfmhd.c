/**
 * @file output/wfmhd.c
 * @brief Hybrid Wideband FM + NRSC5 (HD Radio) output module implementing
 * NRSC-5 (SY_IDD_1017s / NRSC-G203-A) and Si468x (AN649) compliant
 * analog/digital handover from a single IQ stream.
 *
 * Architecture:
 *  - Consumes native FM HD Radio CF32 baseband at 744,187.5 Hz.
 *  - Feeds 744,187.5 Hz IQ synchronously into libnrsc5 (nrsc5_open_pipe runs
 *    all decoder callbacks directly on the iq_tool output thread).
 *  - Decimates the same IQ 3:1 (248,062.5 Hz) through a 99-tap Kaiser
 *    anti-aliasing low-pass FIR (105 kHz cutoff, 70 dB stopband before the
 *    +/-129 kHz IBOC digital sidebands) for US 75 us WFM stereo + RBDS.
 *  - Resamples both paths onto a shared 48 kHz stereo timeline:
 *      * WFM:   248,062.5 Hz -> 48,000 Hz (msresamp_rrrf)
 *      * NRSC5:  44,100.0 Hz -> 48,000 Hz (resamp_rrrf with +/-100 ppm
 *        continuous RF-clock-locked drift tracking per NRSC-G203-A +/-68 us).
 *  - Runs an AN649 / SY_IDD_1017s compliant 4-state raised-cosine blend engine:
 *      * MPS Analog -> HD1: 750 ms (AN649 0x9102) after 32-frame (1 L1 frame)
 *        hold-off, <=10% FER, MER hysteresis (6.0 dB enter / 3.5 dB exit), and
 *        deterministic SY_IDD_1017s common_delay timing.
 *      * MPS HD1 -> Analog: 100 ms (AN649 0x9103) with look-ahead clean-frame
 *        bridging strictly before errored HDC frames.
 *      * SPS (HD2-HD8): digital-only fade to/from silence (750 ms up / 250 ms
 *        down per AN649 0x910B / 0x910C) and 184 ms service-switch muting
 *        (AN649 0x9112 / 0x9113) on live 0-7 subchannel changes.
 *      * Honors SY_IDD_1017s blend_control (DISABLE / SELECT / ENABLE),
 *        digital_audio_gain (with smooth slewing), and common_delay timing.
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
#include <stdalign.h>
#include <stdarg.h>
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

// --- Shared Sample-Rate & Filter Constants ---
#define WFMHD_SAFE_STR(text) ((text) ? (text) : "(null)")
#define WFMHD_AUDIO_SAMPLE_RATE 48000
#define WFMHD_AUDIO_CHANNELS 2
#define WFMHD_NRSC5_AUDIO_RATE NRSC5_SAMPLE_RATE_AUDIO
#define WFMHD_INPUT_RATE_HZ ((double)NRSC5_SAMPLE_RATE_NATIVE_FM) // 744187.5 Hz
#define WFMHD_DECIMATION_FACTOR 3U
#define WFMHD_MPX_RATE_HZ (WFMHD_INPUT_RATE_HZ / (double)WFMHD_DECIMATION_FACTOR)

// Anti-aliasing + IBOC sideband rejection FIR (passband ~90 kHz, >70 dB by 129 kHz)
#define WFMHD_DECIMATION_FIR_TAPS 99U
#define WFMHD_DECIMATION_CUTOFF_HZ 105000.0f
#define WFMHD_DECIMATION_ATTEN_DB 70.0f

// --- WFM Demodulator Constants ---
#define WFMHD_WFM_BUFFER_SIZE 8192
#define WFMHD_PILOT_HZ 19000.0f
#define WFMHD_PLL_BANDWIDTH_HZ 10.0f
#define WFMHD_PILOT_FIR_USEC 740.0f
#define WFMHD_PILOT_FIR_HALFBAND_HZ 800.0f
#define WFMHD_AUDIO_FIR_CUTOFF_HZ 16500.0f
#define WFMHD_AUDIO_FIR_LENGTH_USEC 740.0f
#define WFMHD_DEEMPH_ORDER 1
#define WFMHD_DEEMPH_US 75.0f // US/North America FM standard (NRSC-5)
#define WFMHD_WFM_GAIN 5.0f   // Calibrated to match NRSC-5 HD audio level
#define WFMHD_STEREO_SEPARATION 1.2f
#define WFMHD_MPX_SCALING_FACTOR 0.15f

// --- NRSC-5 (SY_IDD_1017s / NRSC-G203-A) & Si468x (AN649) Blend Constants ---
#define WFMHD_DEFAULT_BLEND_IN_MS 750.0f      // AN649 0x9102 default
#define WFMHD_DEFAULT_BLEND_OUT_MS 100.0f     // AN649 0x9103 default
#define WFMHD_SPS_RAMP_UP_MS 750.0f           // AN649 0x910B default
#define WFMHD_SPS_RAMP_DOWN_MS 250.0f         // AN649 0x910C default
#define WFMHD_SERV_SWITCH_RAMP_UP_MS 184.0f   // AN649 0x9112 default
#define WFMHD_SERV_SWITCH_RAMP_DOWN_MS 184.0f // AN649 0x9113 default

// Frame quality & RF hysteresis (AN649 0x9109 ~58 dB-Hz ~= 6.5 dB MER, US 7,953,183 <=10% FER)
#define WFMHD_DEFAULT_HOLD_FRAMES 32U      // 1 L1 frame (~1.49 s clean audio)
#define WFMHD_SPS_MAX_HOLD_FRAMES 8U       // ~0.37 s for SPS recovery/switch
#define WFMHD_MIN_CLEAN_TAIL_FRAMES 4U     // ~185 ms clean tail before blend-in
#define WFMHD_ERROR_BAILOUT_FRAMES 2U      // 2 consecutive bad frames -> bailout
#define WFMHD_MER_ENTER_DB 6.0f            // ~57.4 dB-Hz (near AN649 58 dB-Hz)
#define WFMHD_MER_EXIT_DB 3.5f             // 2.5 dB hysteresis bailout floor
#define WFMHD_QUALITY_WINDOW_FRAMES 32U    // 1 NRSC-5 L1 frame (32 HDC frames)
#define WFMHD_ENTER_GOOD_PERCENT 90U       // <=10% FER to blend in (US 7,953,183)
#define WFMHD_EXIT_GOOD_PERCENT 80U        // >20% FER hysteresis bailout
#define WFMHD_REACQUIRE_COOLDOWN_SAMPLES (WFMHD_AUDIO_SAMPLE_RATE) // 1.0 s

#define WFMHD_MAX_PROGRAMS 8U
#define WFMHD_RING_SECONDS 12U // Covers full 252-frame common_delay (11.7 s) + headroom
#define WFMHD_RING_CAPACITY ((size_t)WFMHD_RING_SECONDS * WFMHD_AUDIO_SAMPLE_RATE)
#define WFMHD_RING_HEADROOM_SAMPLES 2048U
#define WFMHD_RING_CLAMP_MARGIN_SAMPLES 16384U
#define WFMHD_MPS_PREBUFFER_MS 140.0
#define WFMHD_SPS_PREBUFFER_MS 300.0 // Covers 250 ms AN649 0x910C ramp-down
#define WFMHD_HD_BAILOUT_MARGIN_SAMPLES 1024U
#define WFMHD_DELAY_XFADE_MS 20.0
#define WFMHD_MAX_NRSC5_CALLBACK_SAMPLES 16384U

// Deterministic SY_IDD_1011s / SY_IDD_1017s FM HD Radio pipeline timing
// (no audio cross-correlation: reproduces exact receiver diversity delay so
// station alignment / misalignment matches real HD Radio hardware)
#define WFMHD_L1_FRAME_AUDIO_FRAMES 32U        // 1 L1 frame = 32 HDC frames (1.486077 s)
#define WFMHD_NRSC5_BLOCK_AUDIO_FRAMES 2U      // acquire.c: 1 L1 block = 32 sym = 2 frames
#define WFMHD_NRSC5_ACQUIRE_HALF_SYM_IQ 1080.0 // acquire.c: samperr = FFTCP_FM / 2
#define WFMHD_FAAD2_SBR_DELAY_SAMPLES 962.0    // ISO/IEC 14496-3 SBR QMF delay @ 44.1 kHz
#define WFMHD_NRSC5_IQ_SUBSLICE 64U            // 86 us IQ sub-slices (+/-43 us burst timestamp)
#define WFMHD_COMMON_DELAY_MAX_FRAMES 252U     // Full 6-bit NRSC-5 field (63 * 4)

// RF-clock-locked ASRC drift tracker (+/-100 ppm inaudible rate trim to
// compensate SDR vs transmitter crystal ppm offset on both MPS and SPS)
#define WFMHD_DRIFT_INTERVAL_SAMPLES (5U * WFMHD_AUDIO_SAMPLE_RATE) // Every 5 s
#define WFMHD_DRIFT_MAX_PPM 100.0f
#define WFMHD_DRIFT_INTEGRATOR_MAX_PPM 80.0f
#define WFMHD_DRIFT_ERROR_CLAMP_SAMPLES 2400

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
  int (*reset)(nrsc5_t *nrsc5);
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
#define nrsc5_reset s_nrsc5_api.reset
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
      {"nrsc5_reset", (void **)&s_nrsc5_api.reset},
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

// --- Enums & Internal Structs ---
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
  float coeff_b[3 * ((WFMHD_DEEMPH_ORDER + 1) / 2)];
  float coeff_a[3 * ((WFMHD_DEEMPH_ORDER + 1) / 2)];
  iirfilt_rrrf iir_left;
  iirfilt_rrrf iir_right;
} WfmHdDeEmphasis;

typedef struct {
  // Shared Audio Output (output thread only)
  AudioOutputContext *audio_out;
  size_t max_chunk_iq_frames;

  // --- WFM Branch (output thread only) ---
  firdecim_crcf iq_decimator;
  liquid_float_complex decimation_carry[WFMHD_DECIMATION_FACTOR];
  size_t decimation_carry_count;
  liquid_float_complex *decimated_iq_buffer;
  size_t decimated_iq_capacity;

  freqdem fm_demod;
  nco_crcf nco_pilot_approx;
  nco_crcf nco_pilot_exact;
  nco_crcf nco_stereo_subcarrier;
  firfilt_crcf fir_pilot;
  firfilt_rrrf fir_sum;
  firfilt_rrrf fir_diff;
  WfmHdDeEmphasis deemphasis;
  WfmHdRunningAverage pilot_noise;

  msresamp_rrrf wfm_resampler_left;
  msresamp_rrrf wfm_resampler_right;
  float wfm_output_resample_ratio;

  float mpx_samplerate;

  float *mpx_buffer;
  float *wfm_audio_left;
  float *wfm_audio_right;
  float *mix_out_left;
  float *mix_out_right;
  size_t mix_buffer_capacity;
  int16_t *interleaved_pcm;

  // --- Shared 48 kHz Analog & HD History Rings (output thread only) ---
  size_t ring_capacity;
  float *analog_ring_left;
  float *analog_ring_right;
  uint64_t analog_total_written;
  size_t analog_delay_active_samples;
  size_t analog_delay_previous_samples;
  size_t analog_delay_xfade_remaining;
  size_t analog_delay_xfade_total;

  float *hd_ring_left;
  float *hd_ring_right;
  uint64_t hd_total_pushed;
  uint64_t hd_total_consumed;
  uint64_t hd_clean_end;           // High-water mark strictly before bad burst
  uint64_t hd_first_bad_position;  // Start of current bad burst (UINT64_MAX if none)
  uint64_t hd_last_bad_position;   // End of most recent errored HD audio frame

  // --- Deterministic SY_IDD_1017s RF Timing & ASRC Drift State ---
  uint64_t iq_total_fed;                   // Exact 744,187.5 Hz IQ frames fed to nrsc5
  unsigned int callback_audio_frames_in_slice;
  uint64_t callback_slice_iq_midpoint;     // Midpoint IQ index of current 64-sample slice
  bool hd_last_burst_valid;                // True once frame-0 of output_advance burst lands
  uint64_t hd_last_burst_ring_position;    // hd_ring write pos at start of burst frame 0
  uint64_t hd_last_burst_iq_position;      // RF IQ sample index at start of burst frame 0
  unsigned int audio_fir_length;           // Actual fir_sum length for exact DSP delay
  double analog_minus_hd_dsp_delay_sec;

  int64_t active_hd_delay_samples;         // Active SY_IDD_1017s post-decode delay
  bool locked_with_spec_delay;             // Latched at blend-in to prevent late-SIG ASRC pegging
  size_t reacquire_cooldown_samples;
  uint32_t locked_sync_epoch;
  uint32_t last_seen_sync_epoch;

  // Continuous RF-clock-locked ASRC drift tracking (SDR vs TX crystal ppm)
  float hd_nominal_rate;
  float hd_rate_trim_ppm;
  float drift_ppm_integrator;
  size_t drift_check_samples;

  // --- WFM RBDS & Deduplication State (output thread only) ---
  RdsDecoder *rds_decoder;
  RdsState last_rds_state;
  bool rds_has_logged;
  char last_rds_ps[32];
  char last_rds_rt[256];
  char last_rds_callsign[64];
  char last_rds_pty[32];
  char last_rds_ptyn[16];
  uint16_t last_rds_pi;
  RdsRtPlusEvent active_rt_plus_tags[RDS_RT_PLUS_TAG_COUNT];
  bool active_rt_plus_tags_valid[RDS_RT_PLUS_TAG_COUNT];
  size_t rds_display_counter;
  size_t rds_display_threshold;

  // --- Reception Stats (output thread only) ---
  size_t stat_counter;
  size_t pilot_stats_counter;
  double accum_magnitude_sum;
  double accum_magnitude_sq_sum;
  double accum_pilot_magnitude_sum;
  double accum_stereo_percent_sum;
  double accum_pilot_error_sq_sum;
  size_t accum_pilot_count;
  size_t stat_rate_threshold;

  // --- Blend Engine State (output thread only) ---
  WfmHdBlendState blend_state;
  float blend_alpha;              // 0.0 = Analog (or silence on SPS), 1.0 = HD
  float mps_analog_envelope;      // Smooth 184 ms analog mute env for MPS<->SPS switch
  float blend_in_step;            // MPS Analog -> HD1 (AN649 0x9102)
  float blend_out_step;           // MPS HD1 -> Analog (AN649 0x9103)
  float sps_ramp_up_step;         // SPS Silence -> HD (AN649 0x910B)
  float sps_ramp_down_step;       // SPS HD -> Silence (AN649 0x910C)
  float service_switch_up_step;   // Service switch unmute (AN649 0x9112)
  float service_switch_down_step; // Service switch mute (AN649 0x9113)
  float active_blend_in_step;
  float active_blend_out_step;

  float hd_gain_smoothed;
  float hd_gain_alpha;
  float last_hd_left;
  float last_hd_right;

  unsigned int active_program;
  bool program_switch_pending;
  unsigned int pending_program;
  bool just_switched_program;
  bool hd_enabled_local;

  size_t mps_prebuffer_samples;
  size_t sps_prebuffer_samples;
  size_t mps_blend_out_samples;
  size_t sps_ramp_down_samples;

  // --- NRSC5 Decoder & Callback State (synchronous on output thread!) ---
  nrsc5_t *nrsc5_instance;
  resamp_rrrf hd_resampler_left;
  resamp_rrrf hd_resampler_right;
  float *hd_callback_in_left;
  float *hd_callback_in_right;
  float *hd_callback_out_left;
  float *hd_callback_out_right;
  size_t hd_callback_out_capacity;

  bool hd_synchronized;
  uint32_t hd_sync_epoch;
  bool callback_seen_valid_audio;
  uint32_t callback_frame_history;
  unsigned int callback_frames_in_window;
  unsigned int hd_healthy_frames;
  unsigned int hd_clean_streak;
  unsigned int hd_error_streak;
  unsigned int hd_good_percent;
  int hd_blend_control[WFMHD_MAX_PROGRAMS];
  float hd_tx_gain_linear[WFMHD_MAX_PROGRAMS];
  unsigned int hd_common_delay_frames[WFMHD_MAX_PROGRAMS];
  unsigned int hd_latency_frames[WFMHD_MAX_PROGRAMS];
  bool hd_service_info_valid[WFMHD_MAX_PROGRAMS];
  bool hd_mer_valid;
  float hd_mer_lower;
  float hd_mer_upper;

  // NRSC5 telemetry & log deduplication (output thread only)
  float ber_min;
  float ber_max;
  float ber_sum;
  float ber_count;
  unsigned int audio_packets;
  unsigned int audio_packets_valid;
  unsigned int audio_bytes;
  unsigned int audio_errors;
  unsigned int total_audio_errors;
  char last_hd_station[64];
  char last_hd_slogan[128];
  char last_hd_message[256];
  char last_hd_id3[384];
  char filepath_buffer[APP_MAX_PATH_BUFFER];

  // --- Cross-Thread Atomics (ONLY keyboard thread -> output thread) ---
  alignas(CACHE_LINE_PADDING) atomic_uint requested_program;
  atomic_bool requested_hd_enabled;
} WfmHdContext;

// --- Module CLI Configuration ---
static struct {
  int program_id;
  char *aas_dir_arg;
} s_wfmhd_config = {
    .program_id = 0,
    .aas_dir_arg = NULL,
};

// --- Safe String, Math & DSP Primitives ---

static size_t wfmhd_buffer_appendf(char *buffer, size_t capacity, size_t offset,
                                   const char *format, ...)
    __attribute__((format(printf, 4, 5)));

static size_t wfmhd_buffer_appendf(char *buffer, size_t capacity, size_t offset,
                                   const char *format, ...) {
  if (capacity == 0 || offset >= capacity - 1U)
    return (capacity > 0) ? (capacity - 1U) : 0U;

  va_list args;
  va_start(args, format);
  int written = vsnprintf(buffer + offset, capacity - offset, format, args);
  va_end(args);

  if (written < 0)
    return offset;
  size_t next_offset = offset + (size_t)written;
  return (next_offset >= capacity) ? (capacity - 1U) : next_offset;
}

static void wfmhd_trim_string(const char *source, char *destination,
                              size_t destination_capacity) {
  if (destination_capacity == 0)
    return;
  if (!source) {
    destination[0] = '\0';
    return;
  }
  while (*source && isspace((unsigned char)*source))
    source++;

  size_t length = strlen(source);
  while (length > 0 && isspace((unsigned char)source[length - 1U]))
    length--;
  if (length >= destination_capacity)
    length = destination_capacity - 1U;

  if (length > 0)
    memcpy(destination, source, length);
  destination[length] = '\0';
}

static bool wfmhd_update_dedup_string(char *previous, size_t previous_capacity,
                                      const char *candidate) {
  char trimmed[384];
  wfmhd_trim_string(candidate, trimmed, sizeof(trimmed));
  if (trimmed[0] == '\0')
    return false;
  if (strcmp(previous, trimmed) == 0)
    return false;
  snprintf(previous, previous_capacity, "%s", trimmed);
  return true;
}

static void wfmhd_format_utc_time(const struct tm *utc_time,
                                  char *output_buffer, size_t buffer_size) {
  if (utc_time) {
    strftime(output_buffer, buffer_size, "%Y-%m-%dT%H:%M:%SZ", utc_time);
  } else {
    snprintf(output_buffer, buffer_size, "UNKNOWN_TIME");
  }
}

static void wfmhd_format_af_list(const int *alt_freqs, int count,
                                 const char *prefix, char *output_buffer,
                                 size_t buffer_size) {
  size_t offset = wfmhd_buffer_appendf(output_buffer, buffer_size, 0, "%s",
                                       prefix);
  for (int freq_index = 0; freq_index < count && offset + 10U < buffer_size;
       freq_index++) {
    offset = wfmhd_buffer_appendf(output_buffer, buffer_size, offset, "%.1f%s",
                                  alt_freqs[freq_index] / 1000.0,
                                  (freq_index < count - 1) ? ", " : "");
  }
}

static unsigned int wfmhd_popcount32(uint32_t value) {
  unsigned int bit_count = 0;
  while (value) {
    value &= (value - 1U);
    bit_count++;
  }
  return bit_count;
}

static float wfmhd_clamp_float(float value, float min_value, float max_value) {
  if (value < min_value)
    return min_value;
  if (value > max_value)
    return max_value;
  return value;
}

static int64_t wfmhd_clamp_int64(int64_t value, int64_t min_value,
                                 int64_t max_value) {
  if (value < min_value)
    return min_value;
  if (value > max_value)
    return max_value;
  return value;
}

static float wfmhd_raised_cosine(float normalized_phase) {
  return 0.5f * (1.0f - cosf((float)M_PI * normalized_phase));
}

static float wfmhd_ramp_step_from_ms(float duration_ms) {
  return 1000.0f / (duration_ms * (float)WFMHD_AUDIO_SAMPLE_RATE);
}

static size_t wfmhd_ms_to_samples(double duration_ms) {
  return (size_t)ceil((duration_ms * (double)WFMHD_AUDIO_SAMPLE_RATE) / 1000.0);
}

static float wfmhd_angular_frequency(float hertz, float sample_rate) {
  return hertz * 2.0f * (float)M_PI / sample_rate;
}

static void wfmhd_normalize_fir_dc_gain(float *coefficients,
                                        unsigned int filter_length) {
  double coefficient_sum = 0.0;
  for (unsigned int index = 0; index < filter_length; index++) {
    coefficient_sum += (double)coefficients[index];
  }
  if (fabs(coefficient_sum) > 1e-12) {
    float scale = (float)(1.0 / coefficient_sum);
    for (unsigned int index = 0; index < filter_length; index++) {
      coefficients[index] *= scale;
    }
  }
}

static float *wfmhd_design_normalized_kaiser_fir(MemoryArena *arena,
                                                 unsigned int filter_length,
                                                 float normalized_cutoff,
                                                 float attenuation_db) {
  float *taps = (float *)mem_arena_alloc(
      arena, filter_length * sizeof(float), false);
  if (!taps)
    return NULL;
  liquid_firdes_kaiser(filter_length, normalized_cutoff, attenuation_db, 0.0f,
                       taps);
  wfmhd_normalize_fir_dc_gain(taps, filter_length);
  return taps;
}

static void wfmhd_running_average_init(WfmHdRunningAverage *average) {
  for (int index = 0; index < WFMHD_WFM_BUFFER_SIZE; index++) {
    average->buffer[index] = 9.0f;
  }
  average->sum = 9.0 * (double)WFMHD_WFM_BUFFER_SIZE;
  average->index = 0;
}

static void wfmhd_running_average_push(WfmHdRunningAverage *average,
                                       float value) {
  average->sum -= (double)average->buffer[average->index];
  average->buffer[average->index] = value;
  average->sum += (double)value;
  average->index = (average->index + 1) % WFMHD_WFM_BUFFER_SIZE;
}

static float wfmhd_running_average_get(const WfmHdRunningAverage *average) {
  return (float)(average->sum / (double)WFMHD_WFM_BUFFER_SIZE);
}

static bool wfmhd_deemphasis_init(WfmHdDeEmphasis *deemphasis,
                                  float time_constant_us, float sample_rate) {
  float cutoff =
      (1.0f / (2.0f * (float)M_PI * time_constant_us * 1e-6f)) / sample_rate;
  liquid_iirdes(LIQUID_IIRDES_BUTTER, LIQUID_IIRDES_LOWPASS, LIQUID_IIRDES_SOS,
                WFMHD_DEEMPH_ORDER, cutoff, 0.0f, 10.0f, 10.0f,
                deemphasis->coeff_b, deemphasis->coeff_a);

  int num_sections = (WFMHD_DEEMPH_ORDER + 1) / 2;
  deemphasis->iir_left =
      iirfilt_rrrf_create_sos(deemphasis->coeff_b, deemphasis->coeff_a,
                              num_sections);
  deemphasis->iir_right =
      iirfilt_rrrf_create_sos(deemphasis->coeff_b, deemphasis->coeff_a,
                              num_sections);
  return (deemphasis->iir_left != NULL && deemphasis->iir_right != NULL);
}

static void wfmhd_deemphasis_execute(WfmHdDeEmphasis *deemphasis,
                                     float input_left, float input_right,
                                     float *output_left, float *output_right) {
  iirfilt_rrrf_execute(deemphasis->iir_left, input_left, output_left);
  iirfilt_rrrf_execute(deemphasis->iir_right, input_right, output_right);
}

static void wfmhd_deemphasis_reset(WfmHdDeEmphasis *deemphasis) {
  if (deemphasis->iir_left)
    iirfilt_rrrf_reset(deemphasis->iir_left);
  if (deemphasis->iir_right)
    iirfilt_rrrf_reset(deemphasis->iir_right);
}

static void wfmhd_deemphasis_destroy(WfmHdDeEmphasis *deemphasis) {
  if (deemphasis->iir_left) {
    iirfilt_rrrf_destroy(deemphasis->iir_left);
    deemphasis->iir_left = NULL;
  }
  if (deemphasis->iir_right) {
    iirfilt_rrrf_destroy(deemphasis->iir_right);
    deemphasis->iir_right = NULL;
  }
}

// --- State & Reset Helpers ---

static const char *wfmhd_blend_state_name(WfmHdBlendState state) {
  switch (state) {
  case WFMHD_BLEND_ANALOG:
    return "ANALOG";
  case WFMHD_BLEND_TO_HD:
    return "BLEND->HD";
  case WFMHD_BLEND_HD:
    return "HD";
  case WFMHD_BLEND_TO_ANALOG:
    return "BLEND->ANA";
  default:
    return "UNKNOWN";
  }
}

static void wfmhd_reset_hd_rate_trim(WfmHdContext *wfmhd) {
  wfmhd->hd_rate_trim_ppm = 0.0f;
  wfmhd->drift_ppm_integrator = 0.0f;
  wfmhd->drift_check_samples = 0;
  if (wfmhd->hd_resampler_left)
    resamp_rrrf_set_rate(wfmhd->hd_resampler_left, wfmhd->hd_nominal_rate);
  if (wfmhd->hd_resampler_right)
    resamp_rrrf_set_rate(wfmhd->hd_resampler_right, wfmhd->hd_nominal_rate);
}

static void wfmhd_reset_hd_resamplers(WfmHdContext *wfmhd) {
  if (wfmhd->hd_resampler_left)
    resamp_rrrf_reset(wfmhd->hd_resampler_left);
  if (wfmhd->hd_resampler_right)
    resamp_rrrf_reset(wfmhd->hd_resampler_right);
}

static void wfmhd_reset_hd_quality(WfmHdContext *wfmhd) {
  wfmhd->callback_seen_valid_audio = false;
  wfmhd->callback_frame_history = 0U;
  wfmhd->callback_frames_in_window = 0U;
  wfmhd->hd_healthy_frames = 0U;
  wfmhd->hd_clean_streak = 0U;
  wfmhd->hd_error_streak = 0U;
  wfmhd->hd_good_percent = 0U;
}

static void wfmhd_reset_hd_ring_state(WfmHdContext *wfmhd) {
  wfmhd->hd_total_pushed = 0;
  wfmhd->hd_total_consumed = 0;
  wfmhd->hd_clean_end = 0;
  wfmhd->hd_first_bad_position = UINT64_MAX;
  wfmhd->hd_last_bad_position = 0;
  wfmhd->hd_last_burst_valid = false;
  wfmhd->hd_last_burst_ring_position = 0;
  wfmhd->hd_last_burst_iq_position = 0;
}

static void wfmhd_reset_hd_stream_state(WfmHdContext *wfmhd, bool reset_ring) {
  if (reset_ring)
    wfmhd_reset_hd_ring_state(wfmhd);
  wfmhd_reset_hd_quality(wfmhd);
  wfmhd_reset_hd_rate_trim(wfmhd);
  wfmhd_reset_hd_resamplers(wfmhd);
}

static void wfmhd_reset_reception_stats(WfmHdContext *wfmhd) {
  wfmhd->stat_counter = 0;
  wfmhd->accum_magnitude_sum = 0.0;
  wfmhd->accum_magnitude_sq_sum = 0.0;
  wfmhd->accum_pilot_magnitude_sum = 0.0;
  wfmhd->accum_stereo_percent_sum = 0.0;
  wfmhd->accum_pilot_error_sq_sum = 0.0;
  wfmhd->accum_pilot_count = 0;
}

static void wfmhd_reset_service_metadata(WfmHdContext *wfmhd) {
  for (unsigned int program_index = 0; program_index < WFMHD_MAX_PROGRAMS;
       program_index++) {
    wfmhd->hd_blend_control[program_index] = (int)NRSC5_BLEND_ENABLE;
    wfmhd->hd_tx_gain_linear[program_index] = 1.0f;
    wfmhd->hd_common_delay_frames[program_index] = 0U;
    wfmhd->hd_latency_frames[program_index] = 0U;
    wfmhd->hd_service_info_valid[program_index] = false;
  }
  wfmhd->ber_min = 1.0f;
  wfmhd->ber_max = 0.0f;
  wfmhd->ber_sum = 0.0f;
  wfmhd->ber_count = 0.0f;
  wfmhd->audio_packets = 0;
  wfmhd->audio_packets_valid = 0;
  wfmhd->audio_bytes = 0;
  wfmhd->audio_errors = 0;
  wfmhd->total_audio_errors = 0;
  wfmhd->last_hd_station[0] = '\0';
  wfmhd->last_hd_slogan[0] = '\0';
  wfmhd->last_hd_message[0] = '\0';
  wfmhd->last_hd_id3[0] = '\0';
}

// --- NRSC5 Event Handlers (run synchronously on iq_tool output thread) ---

static void wfmhd_sanitize_aas_filename(const char *raw_name,
                                        char *output_buffer,
                                        size_t max_length) {
  size_t write_index = 0;
  if (!raw_name || max_length == 0) {
    if (max_length > 0)
      output_buffer[0] = '\0';
    return;
  }
  for (size_t read_index = 0;
       read_index < 255 && raw_name[read_index] != '\0' &&
       write_index < (max_length - 1);
       read_index++) {
    unsigned char character = (unsigned char)raw_name[read_index];
    if (isalnum(character) || character == '.' || character == '-' ||
        character == '_') {
      output_buffer[write_index++] = (char)character;
    }
  }
  output_buffer[write_index] = '\0';
}

static void wfmhd_dump_aas_file(WfmHdContext *wfmhd,
                                const nrsc5_event_t *event_payload) {
  if (is_shutdown_requested())
    return;

  const char *raw_name = NULL;
  const uint8_t *data = NULL;
  unsigned int size = 0;
  unsigned int number = 0;

  switch (event_payload->event) {
  case NRSC5_EVENT_LOT:
    raw_name = event_payload->lot.name;
    data = event_payload->lot.data;
    size = event_payload->lot.size;
    number = event_payload->lot.lot;
    break;
  case NRSC5_EVENT_HERE_IMAGE:
    raw_name = event_payload->here_image.name;
    data = event_payload->here_image.data;
    size = event_payload->here_image.size;
    number = event_payload->here_image.time_utc
                 ? (unsigned int)platform_timegm(
                       event_payload->here_image.time_utc)
                 : (unsigned int)time(NULL);
    break;
  default:
    return;
  }

  if (!raw_name || !data || size == 0)
    return;

  char safe_name[256];
  wfmhd_sanitize_aas_filename(raw_name, safe_name, sizeof(safe_name));
  snprintf(wfmhd->filepath_buffer, APP_MAX_PATH_BUFFER, "%s/%u_%s",
           s_wfmhd_config.aas_dir_arg, number, safe_name);

  FILE *image_file = platform_file_open_write(wfmhd->filepath_buffer);
  if (image_file) {
    size_t written = fwrite(data, 1, size, image_file);
    fclose(image_file);
    if (written == size) {
      log_info("WFMHD [HD]: AAS file saved: %s (%u bytes)",
               wfmhd->filepath_buffer, size);
    }
  } else {
    log_warn("WFMHD [HD]: Failed to save AAS file '%s': %s", safe_name,
             strerror(errno));
  }
}

static void wfmhd_handle_nrsc5_hdc(WfmHdContext *wfmhd,
                                   const nrsc5_event_t *event_payload) {
  if (event_payload->hdc.program != wfmhd->active_program)
    return;

  wfmhd->audio_packets++;
  if (event_payload->hdc.flags & NRSC5_PKT_FLAGS_CRC_ERROR) {
    wfmhd->audio_errors++;
    wfmhd->total_audio_errors++;
  } else {
    wfmhd->audio_bytes += (unsigned int)event_payload->hdc.count;
    wfmhd->audio_packets_valid++;
  }

  if (wfmhd->audio_packets_valid >= WFMHD_QUALITY_WINDOW_FRAMES) {
    float kbps = (float)wfmhd->audio_bytes * 8.0f *
                 (float)NRSC5_SAMPLE_RATE_AUDIO /
                 (float)NRSC5_AUDIO_FRAME_SAMPLES /
                 (float)wfmhd->audio_packets_valid / 1000.0f;
    log_debug("WFMHD [HD]: Audio bit rate: %.1f kbps", kbps);
    wfmhd->audio_packets_valid = 0;
    wfmhd->audio_bytes = 0;
  }

  if (wfmhd->audio_packets >= WFMHD_QUALITY_WINDOW_FRAMES) {
    if (wfmhd->audio_errors > 0U) {
      log_debug("WFMHD [HD]: Audio CRC errors: %u recent / %u total",
                wfmhd->audio_errors, wfmhd->total_audio_errors);
    }
    wfmhd->audio_packets = 0;
    wfmhd->audio_errors = 0;
  }
}

static void wfmhd_handle_nrsc5_audio(WfmHdContext *wfmhd,
                                     const nrsc5_event_t *event_payload) {
  if (!wfmhd->hd_enabled_local)
    return;
  if (event_payload->audio.program != wfmhd->active_program)
    return;

  // Track frame position inside libnrsc5's 2-frame output_advance() burst
  // BEFORE skipping startup UNAVAILABLE frames so frame 0 vs frame 1 never slips.
  unsigned int burst_frame_index = wfmhd->callback_audio_frames_in_slice++;

  bool has_error =
      (event_payload->audio.flags &
       (NRSC5_AUDIO_FLAGS_DECODING_ERROR | NRSC5_AUDIO_FLAGS_UNAVAILABLE)) != 0;

  // Ignore initial UNAVAILABLE/error startup frames before first valid audio
  if (!wfmhd->callback_seen_valid_audio) {
    if (has_error || !event_payload->audio.data ||
        event_payload->audio.count < 2) {
      return;
    }
    wfmhd->callback_seen_valid_audio = true;
  }

  // Update 32-frame (1 L1 frame) sliding-window quality score
  wfmhd->callback_frame_history =
      (wfmhd->callback_frame_history << 1U) | (has_error ? 0U : 1U);
  if (wfmhd->callback_frames_in_window < WFMHD_QUALITY_WINDOW_FRAMES)
    wfmhd->callback_frames_in_window++;
  uint32_t window_mask = (wfmhd->callback_frames_in_window >= 32U)
                             ? 0xFFFFFFFFU
                             : ((1U << wfmhd->callback_frames_in_window) - 1U);
  unsigned int good_frames =
      wfmhd_popcount32(wfmhd->callback_frame_history & window_mask);
  wfmhd->hd_good_percent =
      (good_frames * 100U) / wfmhd->callback_frames_in_window;

  // Convert S16 stereo -> float and preserve exact 48 kHz timeline even on
  // errored/PLC frames so isolated FEC glitches never drift HD vs Analog.
  size_t stereo_frames = 0;
  if (event_payload->audio.data && event_payload->audio.count >= 2) {
    stereo_frames = event_payload->audio.count / 2U;
    if (stereo_frames > WFMHD_MAX_NRSC5_CALLBACK_SAMPLES)
      stereo_frames = WFMHD_MAX_NRSC5_CALLBACK_SAMPLES;
    const int16_t *pcm = event_payload->audio.data;
    const float s16_to_float_scale = 1.0f / 32768.0f;
    for (size_t sample_index = 0; sample_index < stereo_frames; sample_index++) {
      wfmhd->hd_callback_in_left[sample_index] =
          (float)pcm[sample_index * 2U] * s16_to_float_scale;
      wfmhd->hd_callback_in_right[sample_index] =
          (float)pcm[sample_index * 2U + 1U] * s16_to_float_scale;
    }
  } else if (has_error) {
    stereo_frames = NRSC5_AUDIO_FRAME_SAMPLES;
    memset(wfmhd->hd_callback_in_left, 0, stereo_frames * sizeof(float));
    memset(wfmhd->hd_callback_in_right, 0, stereo_frames * sizeof(float));
  }

  uint64_t frame_start = wfmhd->hd_total_pushed;
  if (stereo_frames > 0) {
    unsigned int output_left_count = 0;
    unsigned int output_right_count = 0;
    resamp_rrrf_execute_block(wfmhd->hd_resampler_left,
                              wfmhd->hd_callback_in_left,
                              (unsigned int)stereo_frames,
                              wfmhd->hd_callback_out_left, &output_left_count);
    resamp_rrrf_execute_block(
        wfmhd->hd_resampler_right, wfmhd->hd_callback_in_right,
        (unsigned int)stereo_frames, wfmhd->hd_callback_out_right,
        &output_right_count);

    unsigned int output_frames = (output_left_count < output_right_count)
                                     ? output_left_count
                                     : output_right_count;
    if (output_frames > wfmhd->hd_callback_out_capacity)
      output_frames = (unsigned int)wfmhd->hd_callback_out_capacity;

    const size_t ring_capacity = wfmhd->ring_capacity;
    for (unsigned int sample_index = 0; sample_index < output_frames;
         sample_index++) {
      size_t ring_index = (size_t)(wfmhd->hd_total_pushed % ring_capacity);
      wfmhd->hd_ring_left[ring_index] =
          wfmhd->hd_callback_out_left[sample_index];
      wfmhd->hd_ring_right[ring_index] =
          wfmhd->hd_callback_out_right[sample_index];
      wfmhd->hd_total_pushed++;
    }

    // Anchor exact RF IQ timestamp on frame 0 of each 2-frame output_advance() burst
    if (burst_frame_index == 0U && output_frames > 0U) {
      wfmhd->hd_last_burst_ring_position = frame_start;
      wfmhd->hd_last_burst_iq_position = wfmhd->callback_slice_iq_midpoint;
      wfmhd->hd_last_burst_valid = true;
    }

    // Guard against ring overwrite if consumer lags past capacity
    if (wfmhd->hd_total_pushed > wfmhd->hd_total_consumed &&
        (wfmhd->hd_total_pushed - wfmhd->hd_total_consumed) >=
            (ring_capacity - WFMHD_RING_HEADROOM_SAMPLES)) {
      wfmhd->hd_total_consumed = wfmhd->hd_total_pushed - (ring_capacity / 2U);
    }
  }

  if (has_error) {
    // Mark exact start of this error burst so clean-bridge freezes BEFORE frame 1
    if (wfmhd->hd_error_streak == 0U &&
        wfmhd->hd_first_bad_position == UINT64_MAX) {
      wfmhd->hd_first_bad_position = frame_start;
    }
    wfmhd->hd_last_bad_position = wfmhd->hd_total_pushed;
    wfmhd->hd_clean_streak = 0U;
    wfmhd->hd_error_streak++;
    if (wfmhd->hd_error_streak >= WFMHD_ERROR_BAILOUT_FRAMES) {
      wfmhd->hd_healthy_frames = 0U;
    }
  } else {
    wfmhd->hd_error_streak = 0U;
    if (wfmhd->hd_clean_streak < 1000000U)
      wfmhd->hd_clean_streak++;
    if (wfmhd->hd_healthy_frames < 1000000U)
      wfmhd->hd_healthy_frames++;
  }
}

static void wfmhd_handle_nrsc5_id3(WfmHdContext *wfmhd,
                                   const nrsc5_event_t *event_payload) {
  if (!wfmhd->hd_enabled_local ||
      event_payload->id3.program != wfmhd->active_program) {
    return;
  }

  char artist[160];
  char title[160];
  char album[128];
  wfmhd_trim_string(event_payload->id3.artist, artist, sizeof(artist));
  wfmhd_trim_string(event_payload->id3.title, title, sizeof(title));
  wfmhd_trim_string(event_payload->id3.album, album, sizeof(album));

  char id3_line[384];
  size_t offset = 0;
  if (artist[0] != '\0') {
    offset = wfmhd_buffer_appendf(id3_line, sizeof(id3_line), offset, "%s",
                                  artist);
  }
  if (title[0] != '\0') {
    offset = wfmhd_buffer_appendf(id3_line, sizeof(id3_line), offset, "%s%s",
                                  (offset > 0) ? " - " : "", title);
  }
  if (album[0] != '\0') {
    offset = wfmhd_buffer_appendf(id3_line, sizeof(id3_line), offset, " [%s]",
                                  album);
  }
  if (offset > 0 && wfmhd_update_dedup_string(wfmhd->last_hd_id3,
                                              sizeof(wfmhd->last_hd_id3),
                                              id3_line)) {
    log_info("WFMHD [HD%u]: %s", wfmhd->active_program + 1U,
             wfmhd->last_hd_id3);
  }
  if (event_payload->id3.genre) {
    log_debug("WFMHD [HD%u]: Genre: %s", wfmhd->active_program + 1U,
              event_payload->id3.genre);
  }
  if (event_payload->id3.xhdr.param >= 0) {
    log_debug("WFMHD [HD%u]: XHDR: %d %08X %d", wfmhd->active_program + 1U,
              event_payload->id3.xhdr.param, event_payload->id3.xhdr.mime,
              event_payload->id3.xhdr.lot);
  }
}

static void wfmhd_handle_nrsc5_sig(const nrsc5_event_t *event_payload) {
  for (nrsc5_sig_service_t *service = event_payload->sig.services;
       service != NULL; service = service->next) {
    log_debug("WFMHD [HD]: SIG Service: type=%s number=%d name=%s",
              service->type == NRSC5_SIG_SERVICE_AUDIO ? "audio" : "data",
              service->number, WFMHD_SAFE_STR(service->name));
    for (nrsc5_sig_component_t *component = service->components;
         component != NULL; component = component->next) {
      if (component->type == NRSC5_SIG_SERVICE_AUDIO) {
        log_debug("WFMHD [HD]:   Audio component: id=%d port=%04X type=%d "
                  "mime=%08X",
                  component->id, component->audio.port, component->audio.type,
                  component->audio.mime);
      } else {
        log_debug("WFMHD [HD]:   Data component: id=%d port=%04X "
                  "service_data_type=%d type=%d mime=%08X",
                  component->id, component->data.port,
                  component->data.service_data_type, component->data.type,
                  component->data.mime);
      }
    }
  }
}

static void wfmhd_handle_nrsc5_audio_service(WfmHdContext *wfmhd,
                                             const nrsc5_event_t *event_payload) {
  const char *type_name = NULL;
  nrsc5_program_type_name(event_payload->audio_service.type, &type_name);
  log_debug("WFMHD [HD]: Audio service %u: %s, type: %s, codec: %u, blend: "
            "%u, gain: %d dB, delay: %u, latency: %u",
            event_payload->audio_service.program,
            event_payload->audio_service.access == NRSC5_ACCESS_PUBLIC
                ? "public"
                : "restricted",
            WFMHD_SAFE_STR(type_name), event_payload->audio_service.codec_mode,
            event_payload->audio_service.blend_control,
            event_payload->audio_service.digital_audio_gain,
            event_payload->audio_service.common_delay,
            event_payload->audio_service.latency);

  // Cache SY_IDD_1017s blend control, TX gain, common delay & latency per program
  if (event_payload->audio_service.program < WFMHD_MAX_PROGRAMS) {
    unsigned int program_index = event_payload->audio_service.program;
    float clamped_gain_db = wfmhd_clamp_float(
        (float)event_payload->audio_service.digital_audio_gain, -24.0f, 12.0f);
    wfmhd->hd_blend_control[program_index] =
        (int)event_payload->audio_service.blend_control;
    wfmhd->hd_tx_gain_linear[program_index] =
        powf(10.0f, clamped_gain_db / 20.0f);
    wfmhd->hd_common_delay_frames[program_index] =
        event_payload->audio_service.common_delay;
    wfmhd->hd_latency_frames[program_index] =
        event_payload->audio_service.latency;
    wfmhd->hd_service_info_valid[program_index] = true;
  }
}

static void wfmhd_handle_nrsc5_alert(const nrsc5_event_t *event_payload) {
  const char *category_name = NULL;
  if (!event_payload->emergency_alert.message) {
    log_info("WFMHD [HD]: Alert ended");
    return;
  }

  char alert_buffer[1024];
  size_t offset = 0;
  offset = wfmhd_buffer_appendf(alert_buffer, sizeof(alert_buffer), offset,
                                "Category=[");
  if (event_payload->emergency_alert.category1 >= 1) {
    nrsc5_alert_category_name(event_payload->emergency_alert.category1,
                              &category_name);
    offset = wfmhd_buffer_appendf(alert_buffer, sizeof(alert_buffer), offset,
                                  "%s", WFMHD_SAFE_STR(category_name));
  }
  if (event_payload->emergency_alert.category2 >= 1) {
    nrsc5_alert_category_name(event_payload->emergency_alert.category2,
                              &category_name);
    offset = wfmhd_buffer_appendf(alert_buffer, sizeof(alert_buffer), offset,
                                  ", %s", WFMHD_SAFE_STR(category_name));
  }
  offset = wfmhd_buffer_appendf(alert_buffer, sizeof(alert_buffer), offset,
                                "] ");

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
    offset = wfmhd_buffer_appendf(alert_buffer, sizeof(alert_buffer), offset,
                                  "%s", format_label);
  }
  offset =
      wfmhd_buffer_appendf(alert_buffer, sizeof(alert_buffer), offset, "[");
  for (int location_index = 0;
       location_index < event_payload->emergency_alert.num_locations &&
       offset + 16U < sizeof(alert_buffer);
       location_index++) {
    offset = wfmhd_buffer_appendf(
        alert_buffer, sizeof(alert_buffer), offset, "%s%d",
        (location_index > 0) ? ", " : "",
        event_payload->emergency_alert.locations[location_index]);
  }
  (void)wfmhd_buffer_appendf(alert_buffer, sizeof(alert_buffer), offset, "]");

  log_warn("WFMHD [HD]: ALERT %s %s", alert_buffer,
           WFMHD_SAFE_STR(event_payload->emergency_alert.message));
}

static void wfmhd_nrsc5_event_callback(const nrsc5_event_t *event_payload,
                                       void *opaque) {
  WfmHdContext *wfmhd = (WfmHdContext *)opaque;
  const char *service_name = NULL;
  char time_string[64];

  switch (event_payload->event) {
  case NRSC5_EVENT_LOST_DEVICE:
    wfmhd->hd_synchronized = false;
    wfmhd->hd_mer_valid = false;
    wfmhd_reset_hd_quality(wfmhd);
    log_error("WFMHD [HD]: Lost device synchronization.");
    break;

  case NRSC5_EVENT_SYNC: {
    bool reset_ring = (wfmhd->blend_state == WFMHD_BLEND_ANALOG);
    wfmhd->hd_sync_epoch++;
    wfmhd->hd_synchronized = true;
    wfmhd->hd_mer_valid = false;
    wfmhd_reset_service_metadata(wfmhd);
    wfmhd_reset_hd_stream_state(wfmhd, reset_ring);
    if (reset_ring)
      wfmhd->last_seen_sync_epoch = wfmhd->hd_sync_epoch;

    if (wfmhd->hd_enabled_local) {
      log_info("WFMHD [HD]: Synchronized (PSMI %d, freq offset %+.1f Hz)",
               event_payload->sync.psmi, event_payload->sync.freq_offset);
    } else {
      log_debug("WFMHD [HD]: Synchronized (PSMI %d, freq offset %+.1f Hz)",
                event_payload->sync.psmi, event_payload->sync.freq_offset);
    }
    break;
  }

  case NRSC5_EVENT_LOST_SYNC:
    wfmhd->hd_synchronized = false;
    wfmhd->hd_mer_valid = false;
    wfmhd_reset_hd_quality(wfmhd);
    if (wfmhd->hd_enabled_local) {
      log_info("WFMHD [HD]: Lost synchronization");
    } else {
      log_debug("WFMHD [HD]: Lost synchronization");
    }
    break;

  case NRSC5_EVENT_MER:
    wfmhd->hd_mer_lower = event_payload->mer.lower;
    wfmhd->hd_mer_upper = event_payload->mer.upper;
    wfmhd->hd_mer_valid = true;
    log_debug("WFMHD [HD]: MER: %.1f dB (lower), %.1f dB (upper)",
              event_payload->mer.lower, event_payload->mer.upper);
    break;

  case NRSC5_EVENT_BER:
    wfmhd->ber_sum += event_payload->ber.cber;
    wfmhd->ber_count += 1.0f;
    if (event_payload->ber.cber < wfmhd->ber_min)
      wfmhd->ber_min = event_payload->ber.cber;
    if (event_payload->ber.cber > wfmhd->ber_max)
      wfmhd->ber_max = event_payload->ber.cber;
    log_debug("WFMHD [HD]: BER: %f (avg %f, min %f, max %f)",
              event_payload->ber.cber, wfmhd->ber_sum / wfmhd->ber_count,
              wfmhd->ber_min, wfmhd->ber_max);
    break;

  case NRSC5_EVENT_HDC:
    wfmhd_handle_nrsc5_hdc(wfmhd, event_payload);
    break;

  case NRSC5_EVENT_AUDIO:
    wfmhd_handle_nrsc5_audio(wfmhd, event_payload);
    break;

  case NRSC5_EVENT_ID3:
    wfmhd_handle_nrsc5_id3(wfmhd, event_payload);
    break;

  case NRSC5_EVENT_SIG:
    wfmhd_handle_nrsc5_sig(event_payload);
    break;

  case NRSC5_EVENT_STATION_NAME:
    if (wfmhd->hd_enabled_local &&
        wfmhd_update_dedup_string(wfmhd->last_hd_station,
                                  sizeof(wfmhd->last_hd_station),
                                  event_payload->station_name.name)) {
      log_info("WFMHD [HD]: Station: %s", wfmhd->last_hd_station);
    }
    break;

  case NRSC5_EVENT_STATION_SLOGAN:
    if (wfmhd->hd_enabled_local &&
        wfmhd_update_dedup_string(wfmhd->last_hd_slogan,
                                  sizeof(wfmhd->last_hd_slogan),
                                  event_payload->station_slogan.slogan)) {
      log_info("WFMHD [HD]: Slogan: %s", wfmhd->last_hd_slogan);
    }
    break;

  case NRSC5_EVENT_STATION_MESSAGE:
    if (wfmhd->hd_enabled_local &&
        wfmhd_update_dedup_string(wfmhd->last_hd_message,
                                  sizeof(wfmhd->last_hd_message),
                                  event_payload->station_message.message)) {
      log_info("WFMHD [HD]: Message: %s", wfmhd->last_hd_message);
    }
    break;

  case NRSC5_EVENT_STATION_ID:
    log_debug("WFMHD [HD]: Country: %s, FCC facility ID: %d",
              WFMHD_SAFE_STR(event_payload->station_id.country_code),
              event_payload->station_id.fcc_facility_id);
    break;

  case NRSC5_EVENT_STATION_LOCATION:
    log_debug("WFMHD [HD]: Station location: %.4f, %.4f, %dm",
              event_payload->station_location.latitude,
              event_payload->station_location.longitude,
              event_payload->station_location.altitude);
    break;

  case NRSC5_EVENT_AUDIO_SERVICE_DESCRIPTOR:
    nrsc5_program_type_name(event_payload->asd.type, &service_name);
    log_debug("WFMHD [HD]: Audio program %u: %s, type: %s, sound exp %u",
              event_payload->asd.program,
              event_payload->asd.access == NRSC5_ACCESS_PUBLIC ? "public"
                                                               : "restricted",
              WFMHD_SAFE_STR(service_name), event_payload->asd.sound_exp);
    break;

  case NRSC5_EVENT_DATA_SERVICE_DESCRIPTOR:
    nrsc5_service_data_type_name(event_payload->dsd.type, &service_name);
    log_debug("WFMHD [HD]: Data service: %s, type: %s, MIME %03x",
              event_payload->dsd.access == NRSC5_ACCESS_PUBLIC ? "public"
                                                               : "restricted",
              WFMHD_SAFE_STR(service_name), event_payload->dsd.mime_type);
    break;

  case NRSC5_EVENT_AUDIO_SERVICE:
    wfmhd_handle_nrsc5_audio_service(wfmhd, event_payload);
    break;

  case NRSC5_EVENT_EMERGENCY_ALERT:
    wfmhd_handle_nrsc5_alert(event_payload);
    break;

  case NRSC5_EVENT_HERE_IMAGE:
    wfmhd_format_utc_time(event_payload->here_image.time_utc, time_string,
                          sizeof(time_string));
    log_debug("WFMHD [HD]: HERE Image: type=%s seq=%d time=%s name=%s size=%u",
              event_payload->here_image.image_type == NRSC5_HERE_IMAGE_TRAFFIC
                  ? "TRAFFIC"
                  : "WEATHER",
              event_payload->here_image.seq, time_string,
              WFMHD_SAFE_STR(event_payload->here_image.name),
              event_payload->here_image.size);
    if (s_wfmhd_config.aas_dir_arg)
      wfmhd_dump_aas_file(wfmhd, event_payload);
    break;

  case NRSC5_EVENT_LOT:
    wfmhd_format_utc_time(event_payload->lot.expiry_utc, time_string,
                          sizeof(time_string));
    log_debug("WFMHD [HD]: LOT file: port=%04X lot=%u name=%s size=%u "
              "mime=%08X expiry=%s",
              event_payload->lot.component ? event_payload->lot.component->data.port
                                           : event_payload->lot.port,
              event_payload->lot.lot, WFMHD_SAFE_STR(event_payload->lot.name),
              event_payload->lot.size, event_payload->lot.mime, time_string);
    if (s_wfmhd_config.aas_dir_arg)
      wfmhd_dump_aas_file(wfmhd, event_payload);
    break;

  case NRSC5_EVENT_EXCITER_INFO:
    log_debug("WFMHD [HD]: Exciter: %s core=%d.%d.%d.%d status=%d importer=%s",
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
    log_debug("WFMHD [HD]: Importer: %s core=%d.%d.%d.%d status=%d",
              WFMHD_SAFE_STR(event_payload->importer_info.manufacturer_id),
              event_payload->importer_info.core_version[0],
              event_payload->importer_info.core_version[1],
              event_payload->importer_info.core_version[2],
              event_payload->importer_info.core_version[3],
              event_payload->importer_info.manufacturer_status);
    break;

  case NRSC5_EVENT_LEAP_SECOND_OFFSET:
    log_debug("WFMHD [HD]: GPS Leap Seconds: current=%d pending=%d (ALFN=%u)",
              event_payload->leap_second_offset.current_offset,
              event_payload->leap_second_offset.pending_offset,
              event_payload->leap_second_offset.pending_alfn);
    break;

  case NRSC5_EVENT_LOCAL_TIME:
    log_debug("WFMHD [HD]: Local Time: offset=%d min reg_dst=%d loc_dst=%d",
              event_payload->local_time.utc_offset,
              event_payload->local_time.dst_regional,
              event_payload->local_time.dst_local);
    break;

  default:
    break;
  }
}

// --- WFM Demodulation & Change-Only RBDS Logging (output thread only) ---

static unsigned int wfmhd_decimate_iq_for_wfm(WfmHdContext *wfmhd,
                                              const ComplexFloat *input_iq,
                                              unsigned int num_frames) {
  const liquid_float_complex *input_samples =
      (const liquid_float_complex *)input_iq;
  unsigned int output_count = 0;
  unsigned int input_index = 0;

  if (wfmhd->decimation_carry_count > 0) {
    while (wfmhd->decimation_carry_count < WFMHD_DECIMATION_FACTOR &&
           input_index < num_frames) {
      wfmhd->decimation_carry[wfmhd->decimation_carry_count++] =
          input_samples[input_index++];
    }
    if (wfmhd->decimation_carry_count == WFMHD_DECIMATION_FACTOR) {
      firdecim_crcf_execute(wfmhd->iq_decimator, wfmhd->decimation_carry,
                            &wfmhd->decimated_iq_buffer[output_count++]);
      wfmhd->decimation_carry_count = 0;
    }
  }

  unsigned int remaining = num_frames - input_index;
  unsigned int full_blocks = remaining / WFMHD_DECIMATION_FACTOR;
  if (full_blocks > 0) {
    firdecim_crcf_execute_block(
        wfmhd->iq_decimator,
        (liquid_float_complex *)(input_samples + input_index), full_blocks,
        &wfmhd->decimated_iq_buffer[output_count]);
    input_index += full_blocks * WFMHD_DECIMATION_FACTOR;
    output_count += full_blocks;
  }

  while (input_index < num_frames &&
         wfmhd->decimation_carry_count < WFMHD_DECIMATION_FACTOR) {
    wfmhd->decimation_carry[wfmhd->decimation_carry_count++] =
        input_samples[input_index++];
  }

  return output_count;
}

static void wfmhd_demod_fm_to_mpx(WfmHdContext *wfmhd,
                                  unsigned int mpx_frames) {
  for (unsigned int sample_index = 0; sample_index < mpx_frames;
       sample_index++) {
    float magnitude = cabsf(wfmhd->decimated_iq_buffer[sample_index]);
    wfmhd->accum_magnitude_sum += magnitude;
    wfmhd->accum_magnitude_sq_sum += (magnitude * magnitude);
  }
  wfmhd->stat_counter += mpx_frames;

  freqdem_demodulate_block(wfmhd->fm_demod, wfmhd->decimated_iq_buffer,
                           mpx_frames, wfmhd->mpx_buffer);
}

static void wfmhd_clean_rds_field(const char *source, size_t max_chars,
                                  char *destination,
                                  size_t destination_capacity) {
  size_t limit = (max_chars < destination_capacity - 1U)
                     ? max_chars
                     : (destination_capacity - 1U);
  size_t length = 0;
  for (size_t index = 0; index < limit; index++) {
    char character = source[index];
    if (character == 0x0D)
      break;
    destination[length++] = character ? character : ' ';
  }
  while (length > 0 && destination[length - 1] == ' ')
    length--;

  size_t leading_spaces = 0;
  while (leading_spaces < length && destination[leading_spaces] == ' ')
    leading_spaces++;
  if (leading_spaces > 0) {
    memmove(destination, destination + leading_spaces, length - leading_spaces);
    length -= leading_spaces;
  }
  destination[length] = '\0';
}

static bool wfmhd_tmc_events_equal(const RdsTmcEvent *first,
                                   const RdsTmcEvent *second) {
  return (first->location_id == second->location_id) &&
         (first->event_code == second->event_code) &&
         (first->supplementary_code == second->supplementary_code);
}

static void wfmhd_log_rds_station_identity(WfmHdContext *wfmhd,
                                           const RdsState *current,
                                           const char *rds_tag,
                                           const char *clean_ptyn) {
  bool station_changed =
      (!wfmhd->rds_has_logged) || (current->pi_code != wfmhd->last_rds_pi) ||
      (strcmp(current->callsign, wfmhd->last_rds_callsign) != 0) ||
      (strcmp(current->program_type, wfmhd->last_rds_pty) != 0) ||
      (strcmp(clean_ptyn, wfmhd->last_rds_ptyn) != 0);
  if (!station_changed || current->pi_code == 0)
    return;

  char identity_buffer[256];
  size_t offset = 0;
  offset = wfmhd_buffer_appendf(identity_buffer, sizeof(identity_buffer),
                                offset, "PI: %04X", current->pi_code);
  if (current->callsign[0] != '\0') {
    offset = wfmhd_buffer_appendf(identity_buffer, sizeof(identity_buffer),
                                  offset, " | CALL: %s", current->callsign);
  }
  if (current->country_code[0] != '\0' && current->country_code[0] != '-') {
    offset = wfmhd_buffer_appendf(identity_buffer, sizeof(identity_buffer),
                                  offset, " | ECC: %s", current->country_code);
  }
  if (current->program_type[0] != '\0') {
    offset = wfmhd_buffer_appendf(identity_buffer, sizeof(identity_buffer),
                                  offset, " | PTY: %s", current->program_type);
  }
  if (clean_ptyn[0] != '\0') {
    (void)wfmhd_buffer_appendf(identity_buffer, sizeof(identity_buffer), offset,
                               " (%s)", clean_ptyn);
  }
  log_info("WFMHD [%s]: %s", rds_tag, identity_buffer);

  wfmhd->rds_has_logged = true;
  wfmhd->last_rds_pi = current->pi_code;
  snprintf(wfmhd->last_rds_callsign, sizeof(wfmhd->last_rds_callsign), "%s",
           current->callsign);
  snprintf(wfmhd->last_rds_pty, sizeof(wfmhd->last_rds_pty), "%s",
           current->program_type);
  snprintf(wfmhd->last_rds_ptyn, sizeof(wfmhd->last_rds_ptyn), "%s",
           clean_ptyn);
}

static void wfmhd_log_rds_text_and_rt_plus(WfmHdContext *wfmhd,
                                           const RdsState *current,
                                           const char *rds_tag,
                                           const char *clean_ps,
                                           const char *clean_rt) {
  if (clean_ps[0] != '\0') {
    char utf8_ps[32];
    rds_convert_to_utf8(clean_ps, utf8_ps, sizeof(utf8_ps));
    if (wfmhd_update_dedup_string(wfmhd->last_rds_ps, sizeof(wfmhd->last_rds_ps),
                                  utf8_ps)) {
      log_info("WFMHD [%s]: PS: %s", rds_tag, utf8_ps);
    }
  }

  if (clean_rt[0] != '\0') {
    char utf8_rt[256];
    rds_convert_to_utf8(clean_rt, utf8_rt, sizeof(utf8_rt));
    if (wfmhd_update_dedup_string(wfmhd->last_rds_rt, sizeof(wfmhd->last_rds_rt),
                                  utf8_rt)) {
      log_info("WFMHD [%s]: RT: %s", rds_tag, utf8_rt);
    }
  }

  for (int event_index = 0; event_index < current->rt_plus_event_count;
       event_index++) {
    const RdsRtPlusEvent *event = &current->rt_plus_events[event_index];
    if (event->content_type >= RDS_RT_PLUS_TAG_COUNT || event->text[0] == '\0')
      continue;

    RdsRtPlusEvent tag = *event;
    size_t text_length = strlen(tag.text);
    while (text_length > 0 && (tag.text[text_length - 1] == ' ' ||
                               tag.text[text_length - 1] == '\r')) {
      tag.text[--text_length] = '\0';
    }
    bool is_new =
        !wfmhd->active_rt_plus_tags_valid[tag.content_type] ||
        strcmp(wfmhd->active_rt_plus_tags[tag.content_type].text, tag.text) != 0;
    wfmhd->active_rt_plus_tags[tag.content_type] = tag;
    wfmhd->active_rt_plus_tags_valid[tag.content_type] = true;
    if (is_new && tag.text[0] != '\0') {
      log_info("WFMHD [%s]: RT+: %s = %s", rds_tag,
               rds_get_rt_plus_tag_name(tag.content_type), tag.text);
    }
  }
}

static void wfmhd_log_rds_extended_events(WfmHdContext *wfmhd,
                                          const RdsState *current,
                                          const char *rds_tag) {
  if (current->clock_time[0] != '\0' &&
      strcmp(current->clock_time, wfmhd->last_rds_state.clock_time) != 0) {
    log_debug("WFMHD [%s]: CT: %s", rds_tag, current->clock_time);
  }

  if (current->alt_freq_count > 0 &&
      current->alt_freq_count != wfmhd->last_rds_state.alt_freq_count) {
    char af_buffer[128] = "";
    wfmhd_format_af_list(current->alt_freqs, current->alt_freq_count, "AF: ",
                         af_buffer, sizeof(af_buffer));
    log_debug("WFMHD [%s]: %s", rds_tag, af_buffer);
  }

  for (int event_index = 0; event_index < current->tmc_event_count;
       event_index++) {
    const RdsTmcEvent *event = &current->tmc_events[event_index];
    bool is_duplicate = false;
    for (int previous_index = 0; previous_index < event_index;
         previous_index++) {
      if (wfmhd_tmc_events_equal(&current->tmc_events[previous_index], event)) {
        is_duplicate = true;
        break;
      }
    }
    for (int previous_index = 0;
         !is_duplicate && previous_index < wfmhd->last_rds_state.tmc_event_count;
         previous_index++) {
      if (wfmhd_tmc_events_equal(
              &wfmhd->last_rds_state.tmc_events[previous_index], event)) {
        is_duplicate = true;
        break;
      }
    }
    if (is_duplicate)
      continue;

    if (event->supplementary_code > 0) {
      log_info("WFMHD [%s]: TMC: Loc=%u | Event=%u %s | Supp=%u %s", rds_tag,
               event->location_id, event->event_code, event->event_description,
               event->supplementary_code,
               rds_get_tmc_supplementary_description(event->supplementary_code));
    } else {
      log_info("WFMHD [%s]: TMC: Loc=%u | Event=%u %s", rds_tag,
               event->location_id, event->event_code, event->event_description);
    }
  }

  for (int event_index = 0; event_index < current->tdc_event_count;
       event_index++) {
    const RdsTdcEvent *event = &current->tdc_events[event_index];
    if (event->data_length == 4) {
      log_debug("WFMHD [%s]: TDC (5A): Ch=%u %02X %02X %02X %02X", rds_tag,
                event->channel, event->data[0], event->data[1], event->data[2],
                event->data[3]);
    } else {
      log_debug("WFMHD [%s]: TDC (5B): Ch=%u %02X %02X", rds_tag,
                event->channel, event->data[0], event->data[1]);
    }
  }

  for (int event_index = 0; event_index < current->iha_event_count;
       event_index++) {
    const RdsIhaEvent *event = &current->iha_events[event_index];
    if (event->data_length == 4) {
      log_debug("WFMHD [%s]: IHA (6A): Addr=%u %02X %02X %02X %02X", rds_tag,
                event->address, event->data[0], event->data[1], event->data[2],
                event->data[3]);
    } else {
      log_debug("WFMHD [%s]: IHA (6B): Addr=%u %02X %02X", rds_tag,
                event->address, event->data[0], event->data[1]);
    }
  }

  for (int network_index = 0; network_index < RDS_MAX_EON_NETWORKS;
       network_index++) {
    const RdsEonNetwork *current_network = &current->eon_networks[network_index];
    if (!current_network->is_valid || !current_network->has_data)
      continue;
    const RdsEonNetwork *previous_network =
        &wfmhd->last_rds_state.eon_networks[network_index];
    bool changed =
        (!previous_network->is_valid ||
         current_network->pi != previous_network->pi ||
         strcmp(current_network->ps, previous_network->ps) != 0 ||
         current_network->tp != previous_network->tp ||
         current_network->ta != previous_network->ta ||
         current_network->pty != previous_network->pty ||
         current_network->mapped_freq_khz != previous_network->mapped_freq_khz ||
         current_network->alt_freq_count != previous_network->alt_freq_count);
    for (int freq_index = 0; !changed && freq_index < current_network->alt_freq_count;
         freq_index++) {
      if (current_network->alt_freqs[freq_index] !=
          previous_network->alt_freqs[freq_index]) {
        changed = true;
      }
    }
    if (!changed)
      continue;

    char af_buffer[128] = "";
    if (current_network->mapped_freq_khz > 0) {
      (void)wfmhd_buffer_appendf(af_buffer, sizeof(af_buffer), 0, " | AF=%.1f",
                                 current_network->mapped_freq_khz / 1000.0);
    } else if (current_network->alt_freq_count > 0) {
      wfmhd_format_af_list(current_network->alt_freqs,
                           current_network->alt_freq_count, " | AF=", af_buffer,
                           sizeof(af_buffer));
    }
    char eon_ps[9];
    wfmhd_clean_rds_field(current_network->ps, 8, eon_ps, sizeof(eon_ps));
    log_debug("WFMHD [%s]: EON: PI=%04X PS=%s TP=%d TA=%d PTY=%u%s", rds_tag,
              current_network->pi, eon_ps, current_network->tp,
              current_network->ta, current_network->pty, af_buffer);
  }
}

static void wfmhd_log_rds_data(WfmHdContext *wfmhd, const RdsState *current) {
  // Analog RDS describes HD1 (MPS); suppress it while listening to HD2-HD8 SPS
  if (wfmhd->active_program > 0U) {
    rds_clear_events(wfmhd->rds_decoder);
    return;
  }

  const char *rds_tag = current->is_rbds ? "RBDS" : "RDS";
  char clean_rt[65];
  char clean_ps[9];
  char clean_ptyn[9];
  wfmhd_clean_rds_field(current->radiotext, 64, clean_rt, sizeof(clean_rt));
  wfmhd_clean_rds_field(current->ps_name, 8, clean_ps, sizeof(clean_ps));
  wfmhd_clean_rds_field(current->pty_name, 8, clean_ptyn, sizeof(clean_ptyn));

  wfmhd_log_rds_station_identity(wfmhd, current, rds_tag, clean_ptyn);
  wfmhd_log_rds_text_and_rt_plus(wfmhd, current, rds_tag, clean_ps, clean_rt);
  wfmhd_log_rds_extended_events(wfmhd, current, rds_tag);

  // Snapshot before clearing so the next pass can skip repeated TMC events
  wfmhd->last_rds_state = *current;
  rds_clear_events(wfmhd->rds_decoder);
}

static void wfmhd_demod_rds(WfmHdContext *wfmhd, unsigned int mpx_frames) {
  rds_process_mpx(wfmhd->rds_decoder, wfmhd->mpx_buffer, mpx_frames);
  wfmhd->rds_display_counter += mpx_frames;
  const RdsState *rds_state = rds_get_state(wfmhd->rds_decoder);
  if (wfmhd->rds_display_counter >= wfmhd->rds_display_threshold &&
      rds_state->valid) {
    wfmhd->rds_display_counter = 0;
    wfmhd_log_rds_data(wfmhd, rds_state);
  }
}

static void wfmhd_demod_dsb_stereo(WfmHdContext *wfmhd,
                                   unsigned int mpx_frames) {
  for (unsigned int sample_index = 0; sample_index < mpx_frames;
       sample_index++) {
    float input_sample =
        wfmhd->mpx_buffer[sample_index] * WFMHD_MPX_SCALING_FACTOR;
    liquid_float_complex pilot_mix_down;
    nco_crcf_mix_down(wfmhd->nco_pilot_approx, input_sample + 0.0f * I,
                      &pilot_mix_down);
    firfilt_crcf_push(wfmhd->fir_pilot, pilot_mix_down);
    liquid_float_complex fir_output;
    firfilt_crcf_execute(wfmhd->fir_pilot, &fir_output);
    wfmhd->accum_pilot_magnitude_sum += cabsf(fir_output);

    liquid_float_complex pilot;
    nco_crcf_mix_up(wfmhd->nco_pilot_approx, fir_output, &pilot);
    nco_crcf_step(wfmhd->nco_pilot_approx);

    float pilot_phase = nco_crcf_get_phase(wfmhd->nco_pilot_exact);
    nco_crcf_set_phase(wfmhd->nco_stereo_subcarrier, 2.0f * pilot_phase);
    liquid_float_complex pll_value;
    nco_crcf_cexpf(wfmhd->nco_pilot_exact, &pll_value);
    float phase_error = cargf(pilot * conjf(pll_value));
    nco_crcf_pll_step(wfmhd->nco_pilot_exact, phase_error);
    if ((wfmhd->pilot_stats_counter++ & 3U) == 0U) {
      wfmhd->accum_pilot_error_sq_sum += (phase_error * phase_error);
      wfmhd->accum_pilot_count++;
      wfmhd_running_average_push(&wfmhd->pilot_noise,
                                 phase_error * phase_error);
    }
    nco_crcf_step(wfmhd->nco_pilot_exact);

    float separation =
        WFMHD_STEREO_SEPARATION - wfmhd_running_average_get(&wfmhd->pilot_noise);
    float stereo_gain = wfmhd_clamp_float(separation, 0.0f, 1.0f);
    wfmhd->accum_stereo_percent_sum += (stereo_gain * 100.0f);

    firfilt_rrrf_push(wfmhd->fir_sum, input_sample);
    liquid_float_complex subcarrier_mixed;
    nco_crcf_mix_down(wfmhd->nco_stereo_subcarrier, input_sample + 0.0f * I,
                      &subcarrier_mixed);
    firfilt_rrrf_push(wfmhd->fir_diff, cimagf(subcarrier_mixed));

    float sum = 0.0f;
    float diff = 0.0f;
    firfilt_rrrf_execute(wfmhd->fir_sum, &sum);
    firfilt_rrrf_execute(wfmhd->fir_diff, &diff);
    diff = 2.0f * diff * stereo_gain;

    float left = (sum + diff) * WFMHD_WFM_GAIN;
    float right = (sum - diff) * WFMHD_WFM_GAIN;
    wfmhd_deemphasis_execute(&wfmhd->deemphasis, left, right, &left, &right);
    wfmhd->wfm_audio_left[sample_index] = left;
    wfmhd->wfm_audio_right[sample_index] = right;
  }
}

static void wfmhd_log_reception_stats(WfmHdContext *wfmhd) {
  if (wfmhd->stat_counter == 0)
    return;

  double average_power =
      wfmhd->accum_magnitude_sq_sum / (double)wfmhd->stat_counter;
  float dbfs = utility_calculate_dbfs((float)average_power);

  unsigned int program = wfmhd->active_program;
  bool is_mps = (program == 0U);
  double hd_buffer_ms = 0.0;
  if (wfmhd->hd_total_pushed > wfmhd->hd_total_consumed) {
    hd_buffer_ms =
        (double)(wfmhd->hd_total_pushed - wfmhd->hd_total_consumed) * 1000.0 /
        (double)WFMHD_AUDIO_SAMPLE_RATE;
  }

  char status_line[256];
  size_t offset = 0;

  const char *state_tag =
      (!is_mps && wfmhd->blend_state == WFMHD_BLEND_ANALOG)
          ? "SILENCE"
          : wfmhd_blend_state_name(wfmhd->blend_state);
  const char *hd_tag = !wfmhd->hd_enabled_local
                           ? "OFF"
                           : (wfmhd->hd_synchronized ? "LOCK" : "SEARCH");

  if (wfmhd->blend_state == WFMHD_BLEND_TO_HD ||
      wfmhd->blend_state == WFMHD_BLEND_TO_ANALOG) {
    offset = wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                  "%s (HD%u %.0f%%)", state_tag, program + 1U,
                                  wfmhd->blend_alpha * 100.0f);
  } else if (wfmhd->blend_state == WFMHD_BLEND_HD) {
    offset = wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                  "HD%u LOCK", program + 1U);
  } else {
    offset = wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                  "%s (HD%u %s)", state_tag, program + 1U,
                                  hd_tag);
  }

  offset = wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                " | dBFS: %.1f", dbfs);

  if (is_mps) {
    double mean_magnitude =
        wfmhd->accum_magnitude_sum / (double)wfmhd->stat_counter;
    float snr_db =
        utility_calculate_envelope_snr_db(average_power, mean_magnitude);
    float average_pilot_mse =
        (wfmhd->accum_pilot_count > 0)
            ? (float)(wfmhd->accum_pilot_error_sq_sum /
                      (double)wfmhd->accum_pilot_count)
            : 0.0f;
    float raw_pilot_error = sqrtf(average_pilot_mse) * 100.0f;
    double average_pilot =
        wfmhd->accum_pilot_magnitude_sum / (double)wfmhd->stat_counter;
    float average_stereo_percent =
        (float)(wfmhd->accum_stereo_percent_sum / (double)wfmhd->stat_counter);
    bool is_mono = (average_pilot < 0.001) || (raw_pilot_error > 100.0f);
    if (average_stereo_percent > 1.0f)
      is_mono = false;

    offset = wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                  " | SNR: %.1f dB", snr_db);
    if (is_mono) {
      offset = wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                    " | Mono");
    } else {
      offset = wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                    " | Stereo: %.0f%%",
                                    average_stereo_percent);
    }
    if (wfmhd->rds_decoder && wfmhd->blend_state != WFMHD_BLEND_HD &&
        rds_is_synchronized(wfmhd->rds_decoder)) {
      offset = wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                    " | RBDS BER: %.1f%%",
                                    rds_get_block_error_rate(wfmhd->rds_decoder));
    }
  }

  if (wfmhd->hd_enabled_local && wfmhd->hd_mer_valid) {
    offset = wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                  " | MER: %.1f/%.1f dB (Q=%u%%)",
                                  wfmhd->hd_mer_lower, wfmhd->hd_mer_upper,
                                  wfmhd->hd_good_percent);
  }

  if (!is_mps) {
    if (wfmhd->blend_state != WFMHD_BLEND_ANALOG) {
      (void)wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                                 " | Buf: %.0fms", hd_buffer_ms);
    }
  } else if (wfmhd->blend_state != WFMHD_BLEND_ANALOG) {
    (void)wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                               " | Delay: %.0fms",
                               (double)wfmhd->active_hd_delay_samples * 1000.0 /
                                   (double)WFMHD_AUDIO_SAMPLE_RATE);
  } else if (wfmhd->analog_delay_active_samples > 0) {
    (void)wfmhd_buffer_appendf(status_line, sizeof(status_line), offset,
                               " | AnaDelay: %.0fms",
                               (double)wfmhd->analog_delay_active_samples *
                                   1000.0 / (double)WFMHD_AUDIO_SAMPLE_RATE);
  }

  log_info("WFMHD: %s", status_line);
  wfmhd_reset_reception_stats(wfmhd);
}

// --- Alignment Rings, SY_IDD_1017s Timing & RF-Clock Drift Tracker ---

static void wfmhd_read_analog_sample(WfmHdContext *wfmhd, uint64_t sample_index,
                                     float *output_left, float *output_right) {
  const size_t ring_capacity = wfmhd->ring_capacity;
  size_t current_delay = wfmhd->analog_delay_active_samples;
  float sample_left = 0.0f;
  float sample_right = 0.0f;

  if (sample_index >= current_delay) {
    size_t read_index = (size_t)((sample_index - current_delay) % ring_capacity);
    sample_left = wfmhd->analog_ring_left[read_index];
    sample_right = wfmhd->analog_ring_right[read_index];
  }

  if (wfmhd->analog_delay_xfade_remaining > 0 &&
      wfmhd->analog_delay_xfade_total > 0) {
    float previous_left = 0.0f;
    float previous_right = 0.0f;
    if (sample_index >= wfmhd->analog_delay_previous_samples) {
      size_t previous_read_index =
          (size_t)((sample_index - wfmhd->analog_delay_previous_samples) %
                   ring_capacity);
      previous_left = wfmhd->analog_ring_left[previous_read_index];
      previous_right = wfmhd->analog_ring_right[previous_read_index];
    }
    float blend_fraction = (float)wfmhd->analog_delay_xfade_remaining /
                           (float)wfmhd->analog_delay_xfade_total;
    sample_left =
        previous_left * blend_fraction + sample_left * (1.0f - blend_fraction);
    sample_right = previous_right * blend_fraction +
                   sample_right * (1.0f - blend_fraction);
    wfmhd->analog_delay_xfade_remaining--;
  }

  *output_left = sample_left;
  *output_right = sample_right;
}

static void wfmhd_read_hd_sample(WfmHdContext *wfmhd, float gain,
                                 float *output_left, float *output_right) {
  const size_t ring_capacity = wfmhd->ring_capacity;
  if (wfmhd->hd_total_consumed < wfmhd->hd_total_pushed) {
    size_t ring_index = (size_t)(wfmhd->hd_total_consumed % ring_capacity);
    float sample_left = wfmhd->hd_ring_left[ring_index] * gain;
    float sample_right = wfmhd->hd_ring_right[ring_index] * gain;

    wfmhd->hd_total_consumed++;
    wfmhd->last_hd_left = sample_left;
    wfmhd->last_hd_right = sample_right;
    *output_left = sample_left;
    *output_right = sample_right;
  } else {
    // Exponential decay hold prevents hard click if HD starves mid-fade
    wfmhd->last_hd_left *= 0.992f;
    wfmhd->last_hd_right *= 0.992f;
    *output_left = wfmhd->last_hd_left;
    *output_right = wfmhd->last_hd_right;
  }
}

/**
 * @brief Computes the exact deterministic post-decoded HD1 delay per NRSC-5
 * (SY_IDD_1011s / SY_IDD_1017s Table 5-1), without audio cross-correlation:
 *
 *   D_post = common_delay * T_aud
 *          - (32 + latency + 2) * T_aud       [libnrsc5 L1 + elastic + block]
 *          - (1080 / 744187.5)                [libnrsc5 acquire.c samperr]
 *          - (962 / 44100)                    [FAAD2 HE-AAC/HDC SBR QMF delay]
 *          + (D_wfm_dsp - D_hd_resamp)        [wfmhd filter group delay delta]
 *
 * Because real HD Radio receivers never cross-correlate audio, any station
 * analog/digital misalignment is faithfully reproduced.
 */
static int64_t wfmhd_compute_spec_hd_delay_samples(const WfmHdContext *wfmhd,
                                                   unsigned int program) {
  if (program > 0U)
    return (int64_t)wfmhd->sps_prebuffer_samples;

  unsigned int common_delay_frames = wfmhd->hd_common_delay_frames[0];
  if (common_delay_frames == 0U ||
      common_delay_frames > WFMHD_COMMON_DELAY_MAX_FRAMES) {
    return (int64_t)wfmhd->mps_prebuffer_samples;
  }
  unsigned int latency_frames = wfmhd->hd_latency_frames[0];

  const double frame_sec =
      (double)NRSC5_AUDIO_FRAME_SAMPLES / (double)WFMHD_NRSC5_AUDIO_RATE;
  double total_target_sec = (double)common_delay_frames * frame_sec;
  double nrsc5_already_sec =
      (double)(WFMHD_L1_FRAME_AUDIO_FRAMES + latency_frames +
               WFMHD_NRSC5_BLOCK_AUDIO_FRAMES) *
          frame_sec +
      (WFMHD_NRSC5_ACQUIRE_HALF_SYM_IQ / WFMHD_INPUT_RATE_HZ) +
      (WFMHD_FAAD2_SBR_DELAY_SAMPLES / (double)WFMHD_NRSC5_AUDIO_RATE);

  double post_delay_sec =
      total_target_sec - nrsc5_already_sec +
      wfmhd->analog_minus_hd_dsp_delay_sec;
  return (int64_t)llround(post_delay_sec * (double)WFMHD_AUDIO_SAMPLE_RATE);
}

static void wfmhd_compute_aligned_delays(const WfmHdContext *wfmhd,
                                         int64_t target_lag_samples,
                                         size_t *hd_lag_out,
                                         size_t *analog_delay_out) {
  const size_t max_ring_delay =
      wfmhd->ring_capacity - WFMHD_RING_CLAMP_MARGIN_SAMPLES;
  if (target_lag_samples >= (int64_t)wfmhd->mps_prebuffer_samples) {
    size_t hd_lag = (size_t)target_lag_samples;
    if (hd_lag >= max_ring_delay)
      hd_lag = max_ring_delay;
    *hd_lag_out = hd_lag;
    *analog_delay_out = 0U;
  } else {
    size_t analog_delay =
        (size_t)((int64_t)wfmhd->mps_prebuffer_samples - target_lag_samples);
    if (analog_delay >= max_ring_delay)
      analog_delay = max_ring_delay;
    *hd_lag_out = wfmhd->mps_prebuffer_samples;
    *analog_delay_out = analog_delay;
  }
}

/**
 * @brief Computes the exact burst-compensated analog_ring index at the RF
 * instant of libnrsc5's most recent output_advance() frame-0 burst.
 */
static bool wfmhd_get_burst_analog_reference(const WfmHdContext *wfmhd,
                                             int64_t *analog_at_burst_out,
                                             int64_t *analog_since_burst_out) {
  if (!wfmhd->hd_last_burst_valid ||
      wfmhd->iq_total_fed < wfmhd->hd_last_burst_iq_position) {
    return false;
  }
  uint64_t iq_since_burst =
      wfmhd->iq_total_fed - wfmhd->hd_last_burst_iq_position;
  int64_t analog_since_burst = (int64_t)llround(
      (double)iq_since_burst *
      ((double)WFMHD_AUDIO_SAMPLE_RATE / WFMHD_INPUT_RATE_HZ));
  *analog_since_burst_out = analog_since_burst;
  *analog_at_burst_out = (int64_t)wfmhd->analog_total_written -
                         analog_since_burst;
  return true;
}

/**
 * @brief Single source of truth computing the deterministic SY_IDD_1017s
 * target HD ring read index for both initial MPS blend lock and ongoing
 * RF-clock drift tracking.
 */
static int64_t wfmhd_compute_spec_hd_target_position(
    const WfmHdContext *wfmhd, int64_t analog_at_burst,
    unsigned int rewind_wfm_frames, bool use_active_analog_delay,
    size_t *target_analog_delay_out, int64_t *effective_delay_out) {
  int64_t spec_post_delay = wfmhd_compute_spec_hd_delay_samples(wfmhd, 0U);
  size_t hd_lag_samples = 0;
  size_t target_analog_delay = 0;
  wfmhd_compute_aligned_delays(wfmhd, spec_post_delay, &hd_lag_samples,
                               &target_analog_delay);

  int64_t effective_post_delay =
      (int64_t)hd_lag_samples - (int64_t)target_analog_delay;
  size_t analog_delay_for_play = use_active_analog_delay
                                     ? wfmhd->analog_delay_active_samples
                                     : target_analog_delay;
  int64_t analog_play_position =
      (int64_t)(wfmhd->analog_total_written - rewind_wfm_frames) -
      (int64_t)analog_delay_for_play;
  int64_t hd_minus_analog = (int64_t)wfmhd->hd_last_burst_ring_position -
                            analog_at_burst - effective_post_delay;

  if (target_analog_delay_out)
    *target_analog_delay_out = target_analog_delay;
  if (effective_delay_out)
    *effective_delay_out = effective_post_delay;
  return analog_play_position + hd_minus_analog;
}

/**
 * @brief Continuous RF-clock-locked ASRC drift tracker (+/-100 ppm).
 * Compensates SDR vs transmitter crystal ppm offset so HD audio stays locked
 * to the deterministic SY_IDD_1017s buffer depth without audio correlation.
 */
static void wfmhd_track_clock_drift(WfmHdContext *wfmhd,
                                    unsigned int num_wfm_frames) {
  if (wfmhd->blend_state != WFMHD_BLEND_HD || !wfmhd->hd_synchronized) {
    wfmhd->drift_check_samples = 0;
    return;
  }

  wfmhd->drift_check_samples += num_wfm_frames;
  if (wfmhd->drift_check_samples < WFMHD_DRIFT_INTERVAL_SAMPLES)
    return;
  wfmhd->drift_check_samples = 0;

  int64_t analog_at_burst = 0;
  int64_t analog_since_burst = 0;
  if (!wfmhd_get_burst_analog_reference(wfmhd, &analog_at_burst,
                                        &analog_since_burst)) {
    return;
  }

  int64_t error_samples = 0;
  unsigned int active_program = wfmhd->active_program;
  bool use_spec_mps = (active_program == 0U) && wfmhd->locked_with_spec_delay &&
                      (wfmhd->hd_common_delay_frames[0] > 0U);

  if (use_spec_mps) {
    int64_t hd_target_position = wfmhd_compute_spec_hd_target_position(
        wfmhd, analog_at_burst, 0U, true, NULL, NULL);
    // Positive error_samples => hd_total_consumed is ahead of RF-clock target
    // => SDR clock faster than TX => increase hd_resampler rate (+ppm)
    error_samples = (int64_t)wfmhd->hd_total_consumed - hd_target_position;
  } else {
    int64_t target_buffer_samples = (active_program == 0U)
                                        ? wfmhd->active_hd_delay_samples
                                        : (int64_t)wfmhd->sps_prebuffer_samples;
    if (target_buffer_samples < (int64_t)wfmhd->mps_prebuffer_samples)
      target_buffer_samples = (int64_t)wfmhd->mps_prebuffer_samples;
    int64_t estimated_hd_pushed =
        (int64_t)wfmhd->hd_last_burst_ring_position + analog_since_burst;
    int64_t buffered_samples =
        estimated_hd_pushed - (int64_t)wfmhd->hd_total_consumed;
    // Positive error_samples => buffer shrinking (SDR faster) => increase +ppm
    error_samples = target_buffer_samples - buffered_samples;
  }

  // Clamp measurement impulse to prevent windup on transient burst jitter
  error_samples =
      wfmhd_clamp_int64(error_samples, -WFMHD_DRIFT_ERROR_CLAMP_SAMPLES,
                        WFMHD_DRIFT_ERROR_CLAMP_SAMPLES);

  wfmhd->drift_ppm_integrator = wfmhd_clamp_float(
      wfmhd->drift_ppm_integrator + (float)error_samples * 0.5f,
      -WFMHD_DRIFT_INTEGRATOR_MAX_PPM, WFMHD_DRIFT_INTEGRATOR_MAX_PPM);

  float rate_trim_ppm = wfmhd_clamp_float(
      wfmhd->drift_ppm_integrator + (float)error_samples * 2.0f,
      -WFMHD_DRIFT_MAX_PPM, WFMHD_DRIFT_MAX_PPM);
  wfmhd->hd_rate_trim_ppm = rate_trim_ppm;

  float adjusted_rate = wfmhd->hd_nominal_rate * (1.0f + rate_trim_ppm * 1e-6f);
  resamp_rrrf_set_rate(wfmhd->hd_resampler_left, adjusted_rate);
  resamp_rrrf_set_rate(wfmhd->hd_resampler_right, adjusted_rate);

  log_debug("WFMHD: RF-clock drift track | err %+lld samp | trim %+.1f ppm",
            (long long)error_samples, rate_trim_ppm);
}

// --- Blend Engine Helpers (output thread only) ---

static void wfmhd_commit_program_switch(WfmHdContext *wfmhd,
                                        unsigned int new_program) {
  wfmhd->active_program = new_program;
  wfmhd->program_switch_pending = false;
  wfmhd->just_switched_program = true;
  wfmhd->locked_with_spec_delay = false;

  wfmhd_reset_hd_stream_state(wfmhd, true);

  wfmhd->reacquire_cooldown_samples = 0;
  wfmhd->blend_state = WFMHD_BLEND_ANALOG;
  wfmhd->blend_alpha = 0.0f;
  wfmhd->last_hd_left = 0.0f;
  wfmhd->last_hd_right = 0.0f;
  wfmhd->audio_packets = 0;
  wfmhd->audio_packets_valid = 0;
  wfmhd->audio_bytes = 0;
  wfmhd->audio_errors = 0;
  wfmhd->last_hd_id3[0] = '\0';
}

static void wfmhd_apply_analog_delay(WfmHdContext *wfmhd,
                                     size_t new_delay_samples) {
  if (new_delay_samples != wfmhd->analog_delay_active_samples) {
    wfmhd->analog_delay_previous_samples = wfmhd->analog_delay_active_samples;
    wfmhd->analog_delay_active_samples = new_delay_samples;
    wfmhd->analog_delay_xfade_remaining = wfmhd->analog_delay_xfade_total;
  }
}

static void wfmhd_poll_user_requests(WfmHdContext *wfmhd) {
  bool hd_enabled = atomic_load_explicit(&wfmhd->requested_hd_enabled,
                                         memory_order_acquire);
  if (hd_enabled != wfmhd->hd_enabled_local) {
    wfmhd->hd_enabled_local = hd_enabled;
    if (hd_enabled)
      wfmhd_reset_hd_stream_state(wfmhd, true);
  }

  unsigned int requested_program =
      atomic_load_explicit(&wfmhd->requested_program, memory_order_acquire);
  if (requested_program >= WFMHD_MAX_PROGRAMS)
    requested_program = 0U;

  if (requested_program != wfmhd->active_program &&
      (!wfmhd->program_switch_pending ||
       wfmhd->pending_program != requested_program)) {
    wfmhd->program_switch_pending = true;
    wfmhd->pending_program = requested_program;
    if (wfmhd->blend_state == WFMHD_BLEND_HD ||
        wfmhd->blend_state == WFMHD_BLEND_TO_HD) {
      // Smooth AN649 0x9113 (184 ms) ramp-down before switching subchannel
      wfmhd->blend_state = WFMHD_BLEND_TO_ANALOG;
      wfmhd->active_blend_out_step = wfmhd->service_switch_down_step;
      if (requested_program > 0U && wfmhd->blend_alpha >= 0.999f) {
        // Already 100% HD: keep analog muted so fade goes cleanly to silence
        wfmhd->mps_analog_envelope = 0.0f;
      }
    } else if (wfmhd->blend_state == WFMHD_BLEND_ANALOG &&
               (wfmhd->active_program > 0U ||
                wfmhd->mps_analog_envelope <= 0.001f)) {
      wfmhd_commit_program_switch(wfmhd, requested_program);
    }
  }
}

static void wfmhd_try_begin_blend_to_hd(WfmHdContext *wfmhd,
                                        unsigned int num_wfm_frames,
                                        bool is_mps, bool is_select_direct,
                                        size_t active_prebuffer_samples) {
  const size_t ring_capacity = wfmhd->ring_capacity;
  bool ready_to_blend = false;
  bool used_spec_delay = false;
  size_t target_analog_delay = wfmhd->analog_delay_active_samples;
  bool update_analog_delay = false;
  int64_t effective_delay = (int64_t)active_prebuffer_samples;
  uint64_t proposed_start = 0;

  bool want_spec_mps =
      is_mps && !is_select_direct && (wfmhd->hd_common_delay_frames[0] > 0U);

  if (want_spec_mps) {
    int64_t analog_at_burst = 0;
    int64_t analog_since_burst = 0;
    if (wfmhd_get_burst_analog_reference(wfmhd, &analog_at_burst,
                                         &analog_since_burst)) {
      int64_t effective_post_delay = 0;
      int64_t proposed_signed = wfmhd_compute_spec_hd_target_position(
          wfmhd, analog_at_burst, num_wfm_frames, false, &target_analog_delay,
          &effective_post_delay);

      if (proposed_signed >= 0 &&
          wfmhd->hd_total_pushed >=
              (uint64_t)proposed_signed + (uint64_t)num_wfm_frames &&
          (wfmhd->hd_total_pushed - (uint64_t)proposed_signed) <
              (ring_capacity - WFMHD_RING_HEADROOM_SAMPLES)) {
        proposed_start = (uint64_t)proposed_signed;
        effective_delay = effective_post_delay;
        update_analog_delay = true;
        used_spec_delay = true;
        ready_to_blend = true;
      }
    }
  } else {
    uint64_t rewind_samples =
        (uint64_t)active_prebuffer_samples + (uint64_t)num_wfm_frames;
    if (wfmhd->hd_total_pushed >= rewind_samples) {
      proposed_start = wfmhd->hd_total_pushed - rewind_samples;
      effective_delay = (int64_t)active_prebuffer_samples;
      ready_to_blend = true;
    }
  }

  // Gate entry strictly past any recently errored HDC frames
  if (!ready_to_blend || proposed_start < wfmhd->hd_last_bad_position)
    return;

  if (update_analog_delay)
    wfmhd_apply_analog_delay(wfmhd, target_analog_delay);

  wfmhd->active_hd_delay_samples = effective_delay;
  wfmhd->locked_with_spec_delay = used_spec_delay;
  wfmhd->hd_total_consumed = proposed_start;
  wfmhd->hd_clean_end = wfmhd->hd_total_pushed;
  wfmhd->hd_first_bad_position = UINT64_MAX;
  wfmhd->locked_sync_epoch = wfmhd->hd_sync_epoch;
  wfmhd->blend_state = WFMHD_BLEND_TO_HD;

  float used_blend_ms = WFMHD_DEFAULT_BLEND_IN_MS;
  if (wfmhd->just_switched_program || is_select_direct) {
    wfmhd->active_blend_in_step = wfmhd->service_switch_up_step;
    used_blend_ms = WFMHD_SERV_SWITCH_RAMP_UP_MS;
  } else if (!is_mps) {
    wfmhd->active_blend_in_step = wfmhd->sps_ramp_up_step;
    used_blend_ms = WFMHD_SPS_RAMP_UP_MS;
  } else {
    wfmhd->active_blend_in_step = wfmhd->blend_in_step;
  }
  wfmhd->just_switched_program = false;

  if (used_spec_delay) {
    log_info("WFMHD: Blending Analog -> HD1 (%.0f ms, common_delay %u fr "
             "-> %.1f ms)",
             used_blend_ms, wfmhd->hd_common_delay_frames[0],
             (double)effective_delay * 1000.0 /
                 (double)WFMHD_AUDIO_SAMPLE_RATE);
  } else {
    log_info("WFMHD: Blending %s -> HD%u (%.0f ms%s)",
             is_mps ? "Analog" : "Silence", wfmhd->active_program + 1U,
             used_blend_ms, is_select_direct ? ", digital select" : "");
  }
}

static void wfmhd_check_hd_bailout(WfmHdContext *wfmhd,
                                   unsigned int num_wfm_frames, bool is_mps,
                                   bool immediate_bailout, bool rf_dropout) {
  // Advance clean high-water mark ONLY while error-free; freeze strictly
  // BEFORE bad frame #1 so errored audio never reaches the speakers.
  if (!rf_dropout && wfmhd->hd_error_streak == 0U) {
    wfmhd->hd_first_bad_position = UINT64_MAX;
    wfmhd->hd_clean_end = wfmhd->hd_total_pushed;
  } else if (wfmhd->hd_first_bad_position != UINT64_MAX &&
             wfmhd->hd_clean_end > wfmhd->hd_first_bad_position) {
    wfmhd->hd_clean_end = wfmhd->hd_first_bad_position;
  }

  uint64_t hd_clean_remaining =
      (wfmhd->hd_clean_end > wfmhd->hd_total_consumed)
          ? (wfmhd->hd_clean_end - wfmhd->hd_total_consumed)
          : 0;
  size_t target_out_samples =
      is_mps ? wfmhd->mps_blend_out_samples : wfmhd->sps_ramp_down_samples;
  float target_out_ms =
      is_mps ? WFMHD_DEFAULT_BLEND_OUT_MS : WFMHD_SPS_RAMP_DOWN_MS;
  float target_out_step =
      is_mps ? wfmhd->blend_out_step : wfmhd->sps_ramp_down_step;
  size_t bailout_floor = target_out_samples + WFMHD_HD_BAILOUT_MARGIN_SAMPLES;
  const char *fallback_label = is_mps ? "Analog" : "Silence";

  if (immediate_bailout) {
    wfmhd->blend_state = WFMHD_BLEND_TO_ANALOG;
    wfmhd->active_blend_out_step = target_out_step;
    log_info("WFMHD: Blending HD%u -> %s (%.0f ms, %s)",
             wfmhd->active_program + 1U, fallback_label, target_out_ms,
             !wfmhd->hd_enabled_local ? "HD disabled" : "station blend disable");
  } else if (wfmhd->hd_total_pushed <=
             wfmhd->hd_total_consumed + num_wfm_frames) {
    wfmhd->blend_state = WFMHD_BLEND_TO_ANALOG;
    wfmhd->active_blend_out_step = wfmhd->blend_out_step;
    log_info("WFMHD: Blending HD%u -> %s (%.0f ms, buffer underrun)",
             wfmhd->active_program + 1U, fallback_label,
             WFMHD_DEFAULT_BLEND_OUT_MS);
  } else if (rf_dropout && hd_clean_remaining <= bailout_floor) {
    wfmhd->blend_state = WFMHD_BLEND_TO_ANALOG;
    // Fit ramp cleanly inside remaining pre-dropout audio when shorter;
    // when <= 240 samples (~5 ms) remain, use a fast 5 ms anti-click bailout
    // rather than falling back to the slow 100-250 ms ramp through silence.
    if (hd_clean_remaining <= 240U) {
      wfmhd->active_blend_out_step = 1.0f / 240.0f;
    } else if (hd_clean_remaining < target_out_samples) {
      wfmhd->active_blend_out_step = 1.0f / (float)hd_clean_remaining;
    } else {
      wfmhd->active_blend_out_step = target_out_step;
    }
    const char *reason = !wfmhd->hd_synchronized ? "lost sync"
                         : (wfmhd->hd_error_streak >= WFMHD_ERROR_BAILOUT_FRAMES)
                             ? "decode errors"
                         : (wfmhd->callback_frames_in_window >= 8U &&
                            wfmhd->hd_good_percent < WFMHD_EXIT_GOOD_PERCENT)
                             ? "high FER"
                         : (wfmhd->hd_sync_epoch != wfmhd->locked_sync_epoch)
                             ? "re-sync"
                             : "low MER";
    log_info("WFMHD: Blending HD%u -> %s (%.0f ms, %s)",
             wfmhd->active_program + 1U, fallback_label,
             1000.0f / (wfmhd->active_blend_out_step *
                        (float)WFMHD_AUDIO_SAMPLE_RATE),
             reason);
  }
}

static void wfmhd_try_reacquire_during_fadeout(WfmHdContext *wfmhd,
                                               unsigned int num_wfm_frames,
                                               bool is_mps, bool hd_rf_healthy,
                                               bool immediate_bailout,
                                               bool rf_dropout,
                                               size_t active_prebuffer_samples) {
  if (wfmhd->program_switch_pending || immediate_bailout || rf_dropout ||
      wfmhd->hd_error_streak != 0U ||
      wfmhd->hd_total_consumed < wfmhd->hd_last_bad_position) {
    return;
  }

  wfmhd->hd_first_bad_position = UINT64_MAX;
  wfmhd->hd_clean_end = wfmhd->hd_total_pushed;
  uint64_t hd_clean_remaining =
      (wfmhd->hd_clean_end > wfmhd->hd_total_consumed)
          ? (wfmhd->hd_clean_end - wfmhd->hd_total_consumed)
          : 0;
  if (hd_rf_healthy &&
      hd_clean_remaining >= active_prebuffer_samples + num_wfm_frames) {
    wfmhd->blend_state = WFMHD_BLEND_TO_HD;
    wfmhd->active_blend_in_step =
        is_mps ? wfmhd->blend_in_step : wfmhd->sps_ramp_up_step;
    log_info("WFMHD: Re-acquiring HD%u during fade-out",
             wfmhd->active_program + 1U);
  }
}

static void wfmhd_update_blend_state_machine(WfmHdContext *wfmhd,
                                             unsigned int num_wfm_frames) {
  // 1. Poll keyboard-thread requests and handle fresh sync epochs
  wfmhd_poll_user_requests(wfmhd);

  if (wfmhd->hd_sync_epoch != wfmhd->last_seen_sync_epoch) {
    wfmhd->last_seen_sync_epoch = wfmhd->hd_sync_epoch;
    if (wfmhd->blend_state == WFMHD_BLEND_ANALOG)
      wfmhd_reset_hd_ring_state(wfmhd);
  }

  if (wfmhd->reacquire_cooldown_samples > num_wfm_frames) {
    wfmhd->reacquire_cooldown_samples -= num_wfm_frames;
  } else {
    wfmhd->reacquire_cooldown_samples = 0;
  }

  // 2. Evaluate NRSC-5 / AN649 blend criteria
  unsigned int active_program = wfmhd->active_program;
  bool is_mps = (active_program == 0U);
  int blend_control = wfmhd->hd_blend_control[active_program];
  bool is_select_direct = is_mps &&
                          (blend_control == (int)NRSC5_BLEND_SELECT) &&
                          (wfmhd->hd_common_delay_frames[0] == 0U);
  bool station_allows_hd =
      (!is_mps) || (blend_control != (int)NRSC5_BLEND_DISABLE);

  float best_mer_db = 99.0f;
  if (wfmhd->hd_mer_valid) {
    best_mer_db = (wfmhd->hd_mer_lower > wfmhd->hd_mer_upper)
                      ? wfmhd->hd_mer_lower
                      : wfmhd->hd_mer_upper;
  }

  unsigned int required_hold =
      is_mps ? WFMHD_DEFAULT_HOLD_FRAMES : WFMHD_SPS_MAX_HOLD_FRAMES;
  unsigned int required_window = (required_hold < WFMHD_QUALITY_WINDOW_FRAMES)
                                     ? required_hold
                                     : WFMHD_QUALITY_WINDOW_FRAMES;
  unsigned int required_tail = (required_hold < WFMHD_MIN_CLEAN_TAIL_FRAMES)
                                   ? required_hold
                                   : WFMHD_MIN_CLEAN_TAIL_FRAMES;
  size_t active_prebuffer_samples =
      is_mps ? wfmhd->mps_prebuffer_samples : wfmhd->sps_prebuffer_samples;

  bool hd_rf_healthy =
      wfmhd->hd_enabled_local && wfmhd->hd_synchronized && station_allows_hd &&
      !wfmhd->program_switch_pending &&
      (wfmhd->callback_frames_in_window >= required_window) &&
      (wfmhd->hd_healthy_frames >= required_hold) &&
      (wfmhd->hd_good_percent >= WFMHD_ENTER_GOOD_PERCENT) &&
      (wfmhd->hd_error_streak == 0U) &&
      (wfmhd->hd_clean_streak >= required_tail) &&
      (wfmhd->hd_total_pushed >= active_prebuffer_samples + num_wfm_frames) &&
      (!wfmhd->hd_mer_valid || best_mer_db >= WFMHD_MER_ENTER_DB);

  bool immediate_bailout = (!wfmhd->hd_enabled_local) || (!station_allows_hd);
  bool rf_dropout =
      (!wfmhd->hd_synchronized) ||
      (wfmhd->hd_error_streak >= WFMHD_ERROR_BAILOUT_FRAMES) ||
      (wfmhd->callback_frames_in_window >= 8U &&
       wfmhd->hd_good_percent < WFMHD_EXIT_GOOD_PERCENT) ||
      (wfmhd->hd_mer_valid && best_mer_db < WFMHD_MER_EXIT_DB) ||
      (wfmhd->hd_sync_epoch != wfmhd->locked_sync_epoch);

  // 3. State transitions
  if (wfmhd->blend_state == WFMHD_BLEND_ANALOG) {
    if (!wfmhd->program_switch_pending && hd_rf_healthy &&
        wfmhd->reacquire_cooldown_samples == 0U) {
      wfmhd_try_begin_blend_to_hd(wfmhd, num_wfm_frames, is_mps,
                                  is_select_direct, active_prebuffer_samples);
    }
  } else if (wfmhd->blend_state == WFMHD_BLEND_TO_HD ||
             wfmhd->blend_state == WFMHD_BLEND_HD) {
    wfmhd_check_hd_bailout(wfmhd, num_wfm_frames, is_mps, immediate_bailout,
                           rf_dropout);
  } else if (wfmhd->blend_state == WFMHD_BLEND_TO_ANALOG) {
    wfmhd_try_reacquire_during_fadeout(wfmhd, num_wfm_frames, is_mps,
                                       hd_rf_healthy, immediate_bailout,
                                       rf_dropout, active_prebuffer_samples);
  }
}

static void wfmhd_mix_and_output_audio(WfmHdContext *wfmhd,
                                       unsigned int num_wfm_frames,
                                       ProcessChainMode mode) {
  if (num_wfm_frames == 0)
    return;

  // 1. Push Analog WFM stereo into the 10 s analog history ring
  const size_t ring_capacity = wfmhd->ring_capacity;
  uint64_t chunk_analog_start = wfmhd->analog_total_written;
  for (unsigned int sample_index = 0; sample_index < num_wfm_frames;
       sample_index++) {
    size_t ring_index = (size_t)(wfmhd->analog_total_written % ring_capacity);
    wfmhd->analog_ring_left[ring_index] = wfmhd->wfm_audio_left[sample_index];
    wfmhd->analog_ring_right[ring_index] = wfmhd->wfm_audio_right[sample_index];
    wfmhd->analog_total_written++;
  }

  // 2. Run blend state machine
  wfmhd_update_blend_state_machine(wfmhd, num_wfm_frames);

  // Target linear HD gain = station SY_IDD_1017s TX digital_audio_gain
  float target_hd_gain = wfmhd->hd_tx_gain_linear[wfmhd->active_program];
  float ramp_in_step = (wfmhd->active_blend_in_step > 0.0f)
                           ? wfmhd->active_blend_in_step
                           : wfmhd->blend_in_step;
  float ramp_out_step = (wfmhd->active_blend_out_step > 0.0f)
                            ? wfmhd->active_blend_out_step
                            : wfmhd->blend_out_step;

  // 3. Sample-by-sample raised-cosine blend at 48 kHz
  for (unsigned int sample_index = 0; sample_index < num_wfm_frames;
       sample_index++) {
    // Smooth 184 ms analog mute envelope for click-free MPS <-> SPS switching
    bool want_analog =
        (wfmhd->active_program == 0U) &&
        !(wfmhd->program_switch_pending && wfmhd->pending_program > 0U);
    if (want_analog) {
      if (wfmhd->mps_analog_envelope < 1.0f) {
        wfmhd->mps_analog_envelope += wfmhd->service_switch_up_step;
        if (wfmhd->mps_analog_envelope > 1.0f)
          wfmhd->mps_analog_envelope = 1.0f;
      }
    } else if (wfmhd->mps_analog_envelope > 0.0f) {
      wfmhd->mps_analog_envelope -= wfmhd->service_switch_down_step;
      if (wfmhd->mps_analog_envelope <= 0.0f) {
        wfmhd->mps_analog_envelope = 0.0f;
        if (wfmhd->program_switch_pending &&
            wfmhd->blend_state == WFMHD_BLEND_ANALOG) {
          wfmhd_commit_program_switch(wfmhd, wfmhd->pending_program);
        }
      }
    }

    float analog_left = 0.0f;
    float analog_right = 0.0f;
    if (wfmhd->mps_analog_envelope > 0.0f && wfmhd->blend_alpha < 1.0f) {
      wfmhd_read_analog_sample(wfmhd, chunk_analog_start + sample_index,
                               &analog_left, &analog_right);
    }

    wfmhd->hd_gain_smoothed +=
        wfmhd->hd_gain_alpha * (target_hd_gain - wfmhd->hd_gain_smoothed);

    if (wfmhd->blend_state == WFMHD_BLEND_TO_HD) {
      wfmhd->blend_alpha += ramp_in_step;
      if (wfmhd->blend_alpha >= 1.0f) {
        wfmhd->blend_alpha = 1.0f;
        wfmhd->blend_state = WFMHD_BLEND_HD;
        log_debug("WFMHD: Locked on HD%u (100%% digital)",
                  wfmhd->active_program + 1U);
      }
    } else if (wfmhd->blend_state == WFMHD_BLEND_TO_ANALOG) {
      wfmhd->blend_alpha -= ramp_out_step;
      if (wfmhd->blend_alpha <= 0.0f) {
        wfmhd->blend_alpha = 0.0f;
        wfmhd->blend_state = WFMHD_BLEND_ANALOG;
        if (wfmhd->program_switch_pending) {
          wfmhd_commit_program_switch(wfmhd, wfmhd->pending_program);
        } else {
          bool was_mps = (wfmhd->active_program == 0U);
          wfmhd->reacquire_cooldown_samples = WFMHD_REACQUIRE_COOLDOWN_SAMPLES;
          if (wfmhd->hd_sync_epoch != wfmhd->locked_sync_epoch)
            wfmhd_reset_hd_ring_state(wfmhd);
          log_debug("WFMHD: Switched to %s",
                    was_mps ? "Analog WFM" : "Silence (waiting for HD)");
        }
      }
    }

    float hd_left = 0.0f;
    float hd_right = 0.0f;
    if (wfmhd->blend_state != WFMHD_BLEND_ANALOG) {
      wfmhd_read_hd_sample(wfmhd, wfmhd->hd_gain_smoothed, &hd_left, &hd_right);
    }

    // Unity-gain raised-cosine with squared analog hiss taper:
    // analog_curve = (1 - c)^2, hd_weight = 1 - analog_curve
    float cosine_weight = wfmhd_raised_cosine(wfmhd->blend_alpha);
    float analog_envelope = 1.0f - cosine_weight;
    float analog_curve_weight = analog_envelope * analog_envelope;
    float hd_weight = 1.0f - analog_curve_weight;
    float analog_mute_weight = wfmhd_raised_cosine(wfmhd->mps_analog_envelope);
    float analog_weight = analog_mute_weight * analog_curve_weight;

    wfmhd->mix_out_left[sample_index] =
        analog_left * analog_weight + hd_left * hd_weight;
    wfmhd->mix_out_right[sample_index] =
        analog_right * analog_weight + hd_right * hd_weight;
  }

  // 4. Track continuous NRSC-G203-A clock drift AFTER both rings advance
  // identically by num_wfm_frames so analog_play and hd_play are time-coincident.
  wfmhd_track_clock_drift(wfmhd, num_wfm_frames);

  // 5. Interleave 48 kHz stereo float -> S16 and write to audio output
  interleave_f32_to_s16(wfmhd->mix_out_left, wfmhd->mix_out_right,
                        wfmhd->interleaved_pcm, num_wfm_frames);
  audio_output_write(wfmhd->audio_out, wfmhd->interleaved_pcm,
                     (size_t)num_wfm_frames * 2U * sizeof(int16_t), mode);
}

// --- Module Interface Implementation ---

static bool output_wfmhd_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  if (!config)
    return false;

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

  // 2. Validate program ID & optional AAS output directory
  if (s_wfmhd_config.program_id < 0 || s_wfmhd_config.program_id > 7) {
    log_error("WFMHD: Invalid program ID %d. Must be 0-7 (HD1-HD8).",
              s_wfmhd_config.program_id);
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

static bool wfmhd_init_wfm_dsp(WfmHdContext *wfmhd, ModuleContext *context) {
  AppContext *app = context->app;
  MemoryArena *arena = &app->process_chain.setup_arena;
  float filter_attenuation = context->config->dsp.filter.args.attenuation;

  // 3:1 anti-aliasing + IBOC-rejecting FIR decimator
  float *decimation_taps = wfmhd_design_normalized_kaiser_fir(
      arena, WFMHD_DECIMATION_FIR_TAPS,
      WFMHD_DECIMATION_CUTOFF_HZ / (float)WFMHD_INPUT_RATE_HZ,
      WFMHD_DECIMATION_ATTEN_DB);
  if (!decimation_taps)
    return false;
  wfmhd->iq_decimator = firdecim_crcf_create(
      WFMHD_DECIMATION_FACTOR, decimation_taps, WFMHD_DECIMATION_FIR_TAPS);
  if (!wfmhd->iq_decimator)
    return false;

  float mpx_rate = wfmhd->mpx_samplerate;
  float modulation_index = 75000.0f / mpx_rate;
  wfmhd->fm_demod = freqdem_create(modulation_index);
  wfmhd->nco_pilot_approx = nco_crcf_create(LIQUID_VCO);
  wfmhd->nco_pilot_exact = nco_crcf_create(LIQUID_VCO);
  wfmhd->nco_stereo_subcarrier = nco_crcf_create(LIQUID_VCO);
  if (!wfmhd->fm_demod || !wfmhd->nco_pilot_approx || !wfmhd->nco_pilot_exact ||
      !wfmhd->nco_stereo_subcarrier) {
    return false;
  }

  float pilot_rad_per_sample = wfmhd_angular_frequency(WFMHD_PILOT_HZ, mpx_rate);
  nco_crcf_set_frequency(wfmhd->nco_pilot_approx, pilot_rad_per_sample);
  nco_crcf_set_frequency(wfmhd->nco_pilot_exact, pilot_rad_per_sample);
  nco_crcf_pll_set_bandwidth(wfmhd->nco_pilot_exact,
                             WFMHD_PLL_BANDWIDTH_HZ / mpx_rate);
  nco_crcf_set_frequency(wfmhd->nco_stereo_subcarrier,
                         2.0f * pilot_rad_per_sample);

  unsigned int pilot_fir_half =
      (unsigned int)(mpx_rate * 1e-6f * WFMHD_PILOT_FIR_USEC);
  unsigned int pilot_fir_length = pilot_fir_half * 2U + 1U;
  float *pilot_taps = wfmhd_design_normalized_kaiser_fir(
      arena, pilot_fir_length, WFMHD_PILOT_FIR_HALFBAND_HZ / mpx_rate,
      filter_attenuation);
  if (!pilot_taps)
    return false;
  wfmhd->fir_pilot = firfilt_crcf_create(pilot_taps, pilot_fir_length);

  unsigned int audio_fir_length =
      (unsigned int)(WFMHD_AUDIO_FIR_LENGTH_USEC * 1e-6f * mpx_rate);
  if ((audio_fir_length & 1U) == 0U)
    audio_fir_length++;
  float *audio_taps = wfmhd_design_normalized_kaiser_fir(
      arena, audio_fir_length, WFMHD_AUDIO_FIR_CUTOFF_HZ / mpx_rate,
      filter_attenuation);
  if (!audio_taps)
    return false;
  wfmhd->audio_fir_length = audio_fir_length;
  wfmhd->fir_sum = firfilt_rrrf_create(audio_taps, audio_fir_length);
  wfmhd->fir_diff = firfilt_rrrf_create(audio_taps, audio_fir_length);

  if (!wfmhd->fir_pilot || !wfmhd->fir_sum || !wfmhd->fir_diff)
    return false;
  if (!wfmhd_deemphasis_init(&wfmhd->deemphasis, WFMHD_DEEMPH_US, mpx_rate))
    return false;
  wfmhd_running_average_init(&wfmhd->pilot_noise);

  wfmhd->wfm_output_resample_ratio = (float)WFMHD_AUDIO_SAMPLE_RATE / mpx_rate;
  wfmhd->wfm_resampler_left = msresamp_rrrf_create(
      wfmhd->wfm_output_resample_ratio, filter_attenuation);
  wfmhd->wfm_resampler_right = msresamp_rrrf_create(
      wfmhd->wfm_output_resample_ratio, filter_attenuation);
  if (!wfmhd->wfm_resampler_left || !wfmhd->wfm_resampler_right)
    return false;

  return true;
}

static bool wfmhd_init_buffers(WfmHdContext *wfmhd, AppContext *app) {
  MemoryArena *arena = &app->process_chain.setup_arena;

  size_t max_iq_samples = app->process_chain.alloc_size_samples;
  wfmhd->max_chunk_iq_frames = max_iq_samples;
  wfmhd->decimated_iq_capacity =
      (max_iq_samples / WFMHD_DECIMATION_FACTOR) + 16U;
  size_t max_audio_out =
      (size_t)ceil((double)wfmhd->decimated_iq_capacity *
                   (double)wfmhd->wfm_output_resample_ratio) +
      128U;
  size_t max_wfm_buffer_samples = (wfmhd->decimated_iq_capacity > max_audio_out)
                                      ? wfmhd->decimated_iq_capacity
                                      : max_audio_out;
  wfmhd->mix_buffer_capacity = max_audio_out;

  wfmhd->decimated_iq_buffer = (liquid_float_complex *)mem_arena_alloc(
      arena, wfmhd->decimated_iq_capacity * sizeof(liquid_float_complex), false);
  wfmhd->mpx_buffer = (float *)mem_arena_alloc(
      arena, max_wfm_buffer_samples * sizeof(float), false);
  wfmhd->wfm_audio_left = (float *)mem_arena_alloc(
      arena, max_wfm_buffer_samples * sizeof(float), false);
  wfmhd->wfm_audio_right = (float *)mem_arena_alloc(
      arena, max_wfm_buffer_samples * sizeof(float), false);
  wfmhd->mix_out_left = (float *)mem_arena_alloc(
      arena, max_audio_out * sizeof(float), false);
  wfmhd->mix_out_right = (float *)mem_arena_alloc(
      arena, max_audio_out * sizeof(float), false);
  wfmhd->interleaved_pcm = (int16_t *)mem_arena_alloc(
      arena, max_audio_out * 2U * sizeof(int16_t), false);
  if (!wfmhd->decimated_iq_buffer || !wfmhd->mpx_buffer ||
      !wfmhd->wfm_audio_left || !wfmhd->wfm_audio_right ||
      !wfmhd->mix_out_left || !wfmhd->mix_out_right ||
      !wfmhd->interleaved_pcm) {
    return false;
  }

  // 10-second analog & HD history rings (covers up to 9 s diversity delay)
  wfmhd->ring_capacity = WFMHD_RING_CAPACITY;
  wfmhd->analog_ring_left = (float *)mem_arena_alloc(
      arena, wfmhd->ring_capacity * sizeof(float), true);
  wfmhd->analog_ring_right = (float *)mem_arena_alloc(
      arena, wfmhd->ring_capacity * sizeof(float), true);
  wfmhd->hd_ring_left = (float *)mem_arena_alloc(
      arena, wfmhd->ring_capacity * sizeof(float), true);
  wfmhd->hd_ring_right = (float *)mem_arena_alloc(
      arena, wfmhd->ring_capacity * sizeof(float), true);

  // NRSC5 callback resampler buffers (sized generously for resamp_rrrf)
  wfmhd->hd_callback_out_capacity =
      (size_t)WFMHD_MAX_NRSC5_CALLBACK_SAMPLES * 2U;
  wfmhd->hd_callback_in_left = (float *)mem_arena_alloc(
      arena, WFMHD_MAX_NRSC5_CALLBACK_SAMPLES * sizeof(float), false);
  wfmhd->hd_callback_in_right = (float *)mem_arena_alloc(
      arena, WFMHD_MAX_NRSC5_CALLBACK_SAMPLES * sizeof(float), false);
  wfmhd->hd_callback_out_left = (float *)mem_arena_alloc(
      arena, wfmhd->hd_callback_out_capacity * sizeof(float), false);
  wfmhd->hd_callback_out_right = (float *)mem_arena_alloc(
      arena, wfmhd->hd_callback_out_capacity * sizeof(float), false);

  if (!wfmhd->analog_ring_left || !wfmhd->analog_ring_right ||
      !wfmhd->hd_ring_left || !wfmhd->hd_ring_right ||
      !wfmhd->hd_callback_in_left || !wfmhd->hd_callback_in_right ||
      !wfmhd->hd_callback_out_left || !wfmhd->hd_callback_out_right) {
    return false;
  }

  return true;
}

static void wfmhd_init_blend_parameters(WfmHdContext *wfmhd) {
  double wfm_dsp_delay_sec =
      ((double)(WFMHD_DECIMATION_FIR_TAPS - 1U) * 0.5 / WFMHD_INPUT_RATE_HZ) +
      (((double)(wfmhd->audio_fir_length - 1U) * 0.5 +
        (double)msresamp_rrrf_get_delay(wfmhd->wfm_resampler_left)) /
       WFMHD_MPX_RATE_HZ);
  double hd_resampler_delay_sec =
      (double)resamp_rrrf_get_delay(wfmhd->hd_resampler_left) /
      (double)WFMHD_NRSC5_AUDIO_RATE;

  wfmhd->analog_minus_hd_dsp_delay_sec =
      wfm_dsp_delay_sec - hd_resampler_delay_sec;
  wfmhd->hd_first_bad_position = UINT64_MAX;
  wfmhd->analog_delay_xfade_total = wfmhd_ms_to_samples(WFMHD_DELAY_XFADE_MS);

  wfmhd->blend_state = WFMHD_BLEND_ANALOG;
  wfmhd->blend_alpha = 0.0f;
  wfmhd->mps_analog_envelope = (wfmhd->active_program == 0U) ? 1.0f : 0.0f;
  wfmhd->blend_in_step = wfmhd_ramp_step_from_ms(WFMHD_DEFAULT_BLEND_IN_MS);
  wfmhd->blend_out_step = wfmhd_ramp_step_from_ms(WFMHD_DEFAULT_BLEND_OUT_MS);
  wfmhd->sps_ramp_up_step = wfmhd_ramp_step_from_ms(WFMHD_SPS_RAMP_UP_MS);
  wfmhd->sps_ramp_down_step = wfmhd_ramp_step_from_ms(WFMHD_SPS_RAMP_DOWN_MS);
  wfmhd->service_switch_up_step =
      wfmhd_ramp_step_from_ms(WFMHD_SERV_SWITCH_RAMP_UP_MS);
  wfmhd->service_switch_down_step =
      wfmhd_ramp_step_from_ms(WFMHD_SERV_SWITCH_RAMP_DOWN_MS);
  wfmhd->active_blend_in_step = wfmhd->blend_in_step;
  wfmhd->active_blend_out_step = wfmhd->blend_out_step;

  wfmhd->hd_gain_smoothed = 1.0f;
  wfmhd->hd_gain_alpha =
      1.0f - expf(-1.0f / (0.050f * (float)WFMHD_AUDIO_SAMPLE_RATE));
  wfmhd->mps_prebuffer_samples = wfmhd_ms_to_samples(WFMHD_MPS_PREBUFFER_MS);
  wfmhd->sps_prebuffer_samples = wfmhd_ms_to_samples(WFMHD_SPS_PREBUFFER_MS);
  wfmhd->mps_blend_out_samples = wfmhd_ms_to_samples(WFMHD_DEFAULT_BLEND_OUT_MS);
  wfmhd->sps_ramp_down_samples = wfmhd_ms_to_samples(WFMHD_SPS_RAMP_DOWN_MS);
}

static bool output_wfmhd_initialize(ModuleContext *context) {
  AppContext *app = context->app;

#ifdef _WIN32
  if (!wfmhd_load_nrsc5_dll())
    return false;
#endif

  WfmHdContext *wfmhd = (WfmHdContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(WfmHdContext), true);
  if (!wfmhd)
    return false;
  app->module.output_private_data = wfmhd;

  wfmhd->mpx_samplerate = (float)WFMHD_MPX_RATE_HZ;
  wfmhd->active_program = (unsigned int)s_wfmhd_config.program_id;
  wfmhd->hd_enabled_local = true;

  // 1. Shared 48 kHz stereo audio output
  wfmhd->audio_out =
      audio_output_create(app, WFMHD_AUDIO_SAMPLE_RATE, WFMHD_AUDIO_CHANNELS,
                          app->module.input_info.demod_audio_buffer_size);
  if (!wfmhd->audio_out)
    return false;

  // 2. WFM DSP chain + scratch/ring buffers
  if (!wfmhd_init_wfm_dsp(wfmhd, context)) {
    log_fatal("WFMHD: Failed to initialize WFM DSP chain.");
    return false;
  }
  if (!wfmhd_init_buffers(wfmhd, app)) {
    log_fatal("WFMHD: Failed to allocate processing buffers.");
    return false;
  }

  // 3. HD 44.1 kHz -> 48 kHz resamplers (resamp_rrrf supports live ppm trim)
  wfmhd->hd_nominal_rate = (float)((double)WFMHD_AUDIO_SAMPLE_RATE /
                                   (double)WFMHD_NRSC5_AUDIO_RATE);
  wfmhd->hd_resampler_left =
      resamp_rrrf_create(wfmhd->hd_nominal_rate, 7, 0.45f, 60.0f, 64);
  wfmhd->hd_resampler_right =
      resamp_rrrf_create(wfmhd->hd_nominal_rate, 7, 0.45f, 60.0f, 64);
  if (!wfmhd->hd_resampler_left || !wfmhd->hd_resampler_right) {
    log_fatal("WFMHD: Failed to initialize HD audio resamplers.");
    return false;
  }

  // 4. Deterministic SY_IDD_1017s timing & blend parameters
  wfmhd_init_blend_parameters(wfmhd);

  // 5. US RBDS decoder
  wfmhd->rds_decoder = rds_decoder_create(wfmhd->mpx_samplerate, true);
  if (!wfmhd->rds_decoder) {
    log_fatal("WFMHD: Failed to initialize the RBDS decoder.");
    return false;
  }
  memset(&wfmhd->last_rds_state, 0, sizeof(RdsState));
  wfmhd->rds_display_threshold =
      (size_t)(wfmhd->mpx_samplerate * CONSOLE_UPDATE_INTERVAL_SEC);
  wfmhd->stat_rate_threshold =
      (size_t)(wfmhd->mpx_samplerate * CONSOLE_UPDATE_INTERVAL_SEC);

  // 6. Initialize keyboard atomics and NRSC5 service defaults
  wfmhd_reset_service_metadata(wfmhd);
  atomic_init(&wfmhd->requested_program, wfmhd->active_program);
  atomic_init(&wfmhd->requested_hd_enabled, wfmhd->hd_enabled_local);

  // 7. Open and configure libnrsc5 FM decoder pipe
  const char *version_string = NULL;
  nrsc5_get_version(&version_string);
  log_debug("WFMHD: libnrsc5 version %s", WFMHD_SAFE_STR(version_string));

  if (nrsc5_open_pipe(&wfmhd->nrsc5_instance) != 0) {
    log_fatal("WFMHD: Failed to open NRSC5 decoder pipe.");
    return false;
  }
  if (nrsc5_set_mode(wfmhd->nrsc5_instance, NRSC5_MODE_FM) != 0) {
    log_fatal("WFMHD: Failed to set NRSC5 decoder mode to FM.");
    nrsc5_close(wfmhd->nrsc5_instance);
    wfmhd->nrsc5_instance = NULL;
    return false;
  }
  nrsc5_set_callback(wfmhd->nrsc5_instance, wfmhd_nrsc5_event_callback, wfmhd);
  nrsc5_start(wfmhd->nrsc5_instance);

  log_info("WFMHD: Baseband %.1f Hz -> Audio %d Hz | Program HD%d | Keys: "
           "[0-7] HD1-HD8, [h] HD toggle",
           WFMHD_INPUT_RATE_HZ, WFMHD_AUDIO_SAMPLE_RATE,
           s_wfmhd_config.program_id + 1);

  return true;
}

static void output_wfmhd_reset(ModuleContext *context) {
  WfmHdContext *wfmhd = (WfmHdContext *)context->app->module.output_private_data;
  if (!wfmhd)
    return;

  // A pending switch completes at the end of a fade; the fade is reset here, so
  // finish the switch now or the output stays muted.
  if (wfmhd->program_switch_pending)
    wfmhd_commit_program_switch(wfmhd, wfmhd->pending_program);

  wfmhd->decimation_carry_count = 0;
  wfmhd->iq_total_fed = 0;
  wfmhd->blend_state = WFMHD_BLEND_ANALOG;
  wfmhd->blend_alpha = 0.0f;
  wfmhd->mps_analog_envelope = (wfmhd->active_program == 0U) ? 1.0f : 0.0f;
  wfmhd->last_hd_left = 0.0f;
  wfmhd->last_hd_right = 0.0f;
  wfmhd->reacquire_cooldown_samples = 0;
  wfmhd->active_hd_delay_samples = 0;
  wfmhd->locked_with_spec_delay = false;
  wfmhd->analog_total_written = 0;
  wfmhd->analog_delay_active_samples = 0;
  wfmhd->analog_delay_previous_samples = 0;
  wfmhd->analog_delay_xfade_remaining = 0;
  wfmhd->pilot_stats_counter = 0;

  wfmhd_reset_hd_stream_state(wfmhd, true);
  wfmhd_reset_reception_stats(wfmhd);

  if (wfmhd->iq_decimator)
    firdecim_crcf_reset(wfmhd->iq_decimator);
  if (wfmhd->fm_demod)
    freqdem_reset(wfmhd->fm_demod);
  if (wfmhd->fir_pilot)
    firfilt_crcf_reset(wfmhd->fir_pilot);
  if (wfmhd->fir_sum)
    firfilt_rrrf_reset(wfmhd->fir_sum);
  if (wfmhd->fir_diff)
    firfilt_rrrf_reset(wfmhd->fir_diff);
  wfmhd_deemphasis_reset(&wfmhd->deemphasis);
  wfmhd_running_average_init(&wfmhd->pilot_noise);
  if (wfmhd->wfm_resampler_left)
    msresamp_rrrf_reset(wfmhd->wfm_resampler_left);
  if (wfmhd->wfm_resampler_right)
    msresamp_rrrf_reset(wfmhd->wfm_resampler_right);
  if (wfmhd->nrsc5_instance) {
    nrsc5_stop(wfmhd->nrsc5_instance);
    (void)nrsc5_reset(wfmhd->nrsc5_instance);
    nrsc5_start(wfmhd->nrsc5_instance);
  }
  wfmhd->hd_synchronized = false;
  wfmhd->hd_mer_valid = false;

  if (wfmhd->analog_ring_left && wfmhd->analog_ring_right &&
      wfmhd->ring_capacity > 0) {
    memset(wfmhd->analog_ring_left, 0, wfmhd->ring_capacity * sizeof(float));
    memset(wfmhd->analog_ring_right, 0, wfmhd->ring_capacity * sizeof(float));
  }
  if (wfmhd->hd_ring_left && wfmhd->hd_ring_right && wfmhd->ring_capacity > 0) {
    memset(wfmhd->hd_ring_left, 0, wfmhd->ring_capacity * sizeof(float));
    memset(wfmhd->hd_ring_right, 0, wfmhd->ring_capacity * sizeof(float));
  }
}

static void output_wfmhd_flush(ModuleContext *context) {
  WfmHdContext *wfmhd = (WfmHdContext *)context->app->module.output_private_data;
  if (!wfmhd || !wfmhd->audio_out)
    return;
  if (is_shutdown_requested()) {
    audio_output_clear(wfmhd->audio_out);
  } else {
    audio_output_drain(wfmhd->audio_out);
  }
}

static void wfmhd_feed_nrsc5_sub_slices(WfmHdContext *wfmhd,
                                        const ComplexFloat *iq_samples,
                                        unsigned int num_frames) {
  if (!wfmhd->nrsc5_instance) {
    wfmhd->iq_total_fed += num_frames;
    return;
  }

  // Feed native 744,187.5 Hz CF32 IQ in 64-sample sub-slices (86 us) so
  // output_advance() bursts are RF-timestamped within +/-43 us (+/-2 audio
  // samples, well inside NRSC-G203-A's +/-68 us spec).
  unsigned int iq_offset = 0;
  while (iq_offset < num_frames) {
    unsigned int subslice_frames = num_frames - iq_offset;
    if (subslice_frames > WFMHD_NRSC5_IQ_SUBSLICE)
      subslice_frames = WFMHD_NRSC5_IQ_SUBSLICE;

    wfmhd->callback_audio_frames_in_slice = 0U;
    wfmhd->callback_slice_iq_midpoint =
        wfmhd->iq_total_fed + (uint64_t)(subslice_frames / 2U);

    int result_code = nrsc5_pipe_samples_cf32(
        wfmhd->nrsc5_instance, (const float *)(iq_samples + iq_offset),
        subslice_frames * 2U);
    if (result_code != 0) {
      log_error("WFMHD [HD]: Failed to pipe IQ samples to NRSC5 decoder.");
      wfmhd->iq_total_fed += (uint64_t)(num_frames - iq_offset);
      break;
    }
    wfmhd->iq_total_fed += subslice_frames;
    iq_offset += subslice_frames;
  }
}

static void wfmhd_process_iq_slice(WfmHdContext *wfmhd,
                                   const ComplexFloat *iq_samples,
                                   unsigned int num_frames,
                                   ProcessChainMode mode) {
  // 1. Feed native 744,187.5 Hz CF32 IQ synchronously to libnrsc5
  wfmhd_feed_nrsc5_sub_slices(wfmhd, iq_samples, num_frames);

  // 2. Decimate 3:1 (248,062.5 Hz) with IBOC sideband rejection for WFM
  unsigned int mpx_frames =
      wfmhd_decimate_iq_for_wfm(wfmhd, iq_samples, num_frames);
  if (mpx_frames == 0)
    return;

  // 3. Analog WFM discriminator -> MPX baseband -> RBDS -> Stereo -> 48 kHz
  wfmhd_demod_fm_to_mpx(wfmhd, mpx_frames);

  if (wfmhd->rds_decoder)
    wfmhd_demod_rds(wfmhd, mpx_frames);

  wfmhd_demod_dsb_stereo(wfmhd, mpx_frames);

  if (wfmhd->stat_counter >= wfmhd->stat_rate_threshold)
    wfmhd_log_reception_stats(wfmhd);

  unsigned int output_left_count = 0;
  unsigned int output_right_count = 0;
  msresamp_rrrf_execute(wfmhd->wfm_resampler_left, wfmhd->wfm_audio_left,
                        mpx_frames, wfmhd->wfm_audio_left, &output_left_count);
  msresamp_rrrf_execute(wfmhd->wfm_resampler_right, wfmhd->wfm_audio_right,
                        mpx_frames, wfmhd->wfm_audio_right,
                        &output_right_count);
  unsigned int audio_frames = (output_left_count < output_right_count)
                                  ? output_left_count
                                  : output_right_count;
  if (audio_frames > wfmhd->mix_buffer_capacity)
    audio_frames = (unsigned int)wfmhd->mix_buffer_capacity;

  // 4. Blend Analog WFM (48 kHz) + HD Radio (48 kHz) and output PCM
  wfmhd_mix_and_output_audio(wfmhd, audio_frames, mode);
}

static size_t output_wfmhd_write_chunk(ModuleContext *context,
                                       const void *buffer, size_t input_bytes) {
  AppContext *app = context->app;
  WfmHdContext *wfmhd = (WfmHdContext *)app->module.output_private_data;
  if (!wfmhd || input_bytes == 0)
    return 0;

  size_t total_frames = input_bytes / app->module.output_bytes_per_iq_sample;
  if (total_frames == 0)
    return 0;

  const ComplexFloat *iq_samples = (const ComplexFloat *)buffer;
  size_t processed_frames = 0;
  while (processed_frames < total_frames) {
    size_t slice_frames = total_frames - processed_frames;
    if (slice_frames > wfmhd->max_chunk_iq_frames)
      slice_frames = wfmhd->max_chunk_iq_frames;
    wfmhd_process_iq_slice(wfmhd, iq_samples + processed_frames,
                           (unsigned int)slice_frames, app->process_chain_mode);
    processed_frames += slice_frames;
  }

  return input_bytes;
}

static void output_wfmhd_cleanup(ModuleContext *context) {
  AppContext *app = context->app;
  if (!app->module.output_private_data)
    return;
  WfmHdContext *wfmhd = (WfmHdContext *)app->module.output_private_data;

  if (wfmhd->nrsc5_instance) {
    nrsc5_stop(wfmhd->nrsc5_instance);
    nrsc5_close(wfmhd->nrsc5_instance);
    wfmhd->nrsc5_instance = NULL;
  }

  if (wfmhd->audio_out) {
    audio_output_destroy(wfmhd->audio_out);
    wfmhd->audio_out = NULL;
  }

  if (wfmhd->hd_resampler_left) {
    resamp_rrrf_destroy(wfmhd->hd_resampler_left);
    wfmhd->hd_resampler_left = NULL;
  }
  if (wfmhd->hd_resampler_right) {
    resamp_rrrf_destroy(wfmhd->hd_resampler_right);
    wfmhd->hd_resampler_right = NULL;
  }

  if (wfmhd->iq_decimator) {
    firdecim_crcf_destroy(wfmhd->iq_decimator);
    wfmhd->iq_decimator = NULL;
  }
  if (wfmhd->fm_demod) {
    freqdem_destroy(wfmhd->fm_demod);
    wfmhd->fm_demod = NULL;
  }
  if (wfmhd->nco_pilot_approx) {
    nco_crcf_destroy(wfmhd->nco_pilot_approx);
    wfmhd->nco_pilot_approx = NULL;
  }
  if (wfmhd->nco_pilot_exact) {
    nco_crcf_destroy(wfmhd->nco_pilot_exact);
    wfmhd->nco_pilot_exact = NULL;
  }
  if (wfmhd->nco_stereo_subcarrier) {
    nco_crcf_destroy(wfmhd->nco_stereo_subcarrier);
    wfmhd->nco_stereo_subcarrier = NULL;
  }
  if (wfmhd->fir_pilot) {
    firfilt_crcf_destroy(wfmhd->fir_pilot);
    wfmhd->fir_pilot = NULL;
  }
  if (wfmhd->fir_sum) {
    firfilt_rrrf_destroy(wfmhd->fir_sum);
    wfmhd->fir_sum = NULL;
  }
  if (wfmhd->fir_diff) {
    firfilt_rrrf_destroy(wfmhd->fir_diff);
    wfmhd->fir_diff = NULL;
  }
  wfmhd_deemphasis_destroy(&wfmhd->deemphasis);
  if (wfmhd->wfm_resampler_left) {
    msresamp_rrrf_destroy(wfmhd->wfm_resampler_left);
    wfmhd->wfm_resampler_left = NULL;
  }
  if (wfmhd->wfm_resampler_right) {
    msresamp_rrrf_destroy(wfmhd->wfm_resampler_right);
    wfmhd->wfm_resampler_right = NULL;
  }

  if (wfmhd->rds_decoder) {
    rds_decoder_destroy(wfmhd->rds_decoder);
    wfmhd->rds_decoder = NULL;
  }
}

static void output_wfmhd_on_keypress(ModuleContext *context, int key) {
  WfmHdContext *wfmhd = (WfmHdContext *)context->app->module.output_private_data;
  if (!wfmhd)
    return;

  if (key >= '0' && key <= '7') {
    unsigned int new_program = (unsigned int)(key - '0');
    unsigned int current_program =
        atomic_load_explicit(&wfmhd->requested_program, memory_order_relaxed);
    if (current_program != new_program) {
      atomic_store_explicit(&wfmhd->requested_program, new_program,
                            memory_order_release);
      log_info("WFMHD: Switching to program %u (HD%u%s)", new_program,
               new_program + 1U,
               new_program == 0U ? " - Hybrid FM/HD" : " - Digital SPS");
    }
  } else if (key == 'h' || key == 'H') {
    bool previous_enabled = atomic_load_explicit(&wfmhd->requested_hd_enabled,
                                                 memory_order_relaxed);
    bool next_enabled = !previous_enabled;
    atomic_store_explicit(&wfmhd->requested_hd_enabled, next_enabled,
                          memory_order_release);
    log_info("WFMHD: HD Radio %s", next_enabled
                                       ? "ENABLED (auto-blend)"
                                       : "DISABLED (forced Analog WFM)");
  }
}

static void output_wfmhd_get_summary_info(const ModuleContext *context,
                                          SummaryInfo *info) {
  (void)context;
  utility_add_summary_item(info, "Output Type",
                           "Hybrid WFM + NRSC5 (HD Radio)");
  utility_add_summary_item(info, "Audio Sample Rate", "%d Hz",
                           WFMHD_AUDIO_SAMPLE_RATE);
  utility_add_summary_item(info, "Program", "%d (HD%d)",
                           s_wfmhd_config.program_id,
                           s_wfmhd_config.program_id + 1);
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
  Module module = {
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
  module_registry_add(&module);
}
