/**
 * @file output/wfm.c
 * @brief Wideband FM stereo demodulator output module with RDS decoding.
 */

/*
 * Original Work Copyright (c) 2017-2022 windytan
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
 * Modifications Copyright (C) 2025 iq_tool
 *
 * The modifications to this file are licensed under the GNU General Public
 * License v3.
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
#include "module.h"
#include "module_registry.h"
#include "platform.h"
#include "signal_handler.h"
#include "utilities.h"
#include <complex.h>
#include <libredsea.h>
#include <liquid.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// --- Constants ---
#define WFM_BUFFER_SIZE 8192
#define WFM_PILOT_HZ 19000.0f
#define WFM_PLL_BW_HZ 10.0f
#define WFM_PILOT_FIR_USEC 740.0f
#define WFM_PILOT_FIR_HALFBAND 800.0f
#define WFM_AUDIO_FIR_CUTOFF 16500.0f
#define WFM_AUDIO_FIR_LEN_USEC 740.0f
#define WFM_DEEMPH_ORDER 1
#define WFM_STEREO_SEPARATION 1.2f

// --- RDS Configuration Enum ---
typedef enum {
  RDS_STANDARD_RBDS, // US Standard (Default)
  RDS_STANDARD_RDS   // World Standard
} RdsStandard;

// --- Gain Staging ---
// Scaling factor applied to the MPX signal after demodulation.
// Standard FM deviation (75kHz) maps to 1.0 in freqdem.
// We scale this down (~ -16.5 dB) to create headroom for the Pilot tone,
// Stereo Matrix (Sum + Diff), and De-emphasis filters.
#define WFM_MPX_SCALING_FACTOR 0.15f

// --- Audio Config ---
#define AUDIO_SAMPLE_RATE 48000
#define AUDIO_CHANNELS 2

// --- MPX Rate Constraints ---
#define WFM_MIN_MPX_RATE 192000.0
#define WFM_MAX_MPX_RATE 384000.0
#define WFM_DEFAULT_MPX_RATE 240000.0

// --- HD Canceller Config ---
// Half the HD Radio sample rate, so that an OFDM symbol is a whole number of
// samples
#define HD_CANCELLER_SAMPLE_RATE 372093.75
#define HD_NEIGHBOR_SPACING_HZ 200000.0
#define HD_SUBCARRIER_SPACING_HZ (HD_CANCELLER_SAMPLE_RATE / HD_FFT_SIZE)

enum {
  HD_FFT_SIZE = 1024,
  HD_PREFIX_LENGTH = 56,
  HD_SYMBOL_LENGTH = HD_FFT_SIZE + HD_PREFIX_LENGTH,

  // The primary sideband has the subcarriers 356 to 546, and in the extended
  // hybrid modes also those from 280 on. A few more on either side allow for
  // the frequency error of the receiver.
  HD_FIRST_SUBCARRIER = 276,
  HD_LAST_SUBCARRIER = 550,
  HD_FIRST_MAIN_SUBCARRIER = 356,
  HD_LAST_MAIN_SUBCARRIER = 546,
  HD_CENTER_SUBCARRIER = 432,
  HD_SUBCARRIER_COUNT = HD_LAST_SUBCARRIER - HD_FIRST_SUBCARRIER + 1,
  HD_MAIN_SUBCARRIER_COUNT =
      HD_LAST_MAIN_SUBCARRIER - HD_FIRST_MAIN_SUBCARRIER + 1,

  // The channel gain is measured once per block, about 0.2 s
  HD_BLOCK_SYMBOLS = 64,
  HD_BLOCK_LENGTH = HD_BLOCK_SYMBOLS * HD_SYMBOL_LENGTH,
  HD_GAIN_SMOOTHING = 3, // Subcarriers on either side

  // A block is subtracted up to its middle, the rest waits for the next one
  HD_OUTPUT_DELAY = HD_BLOCK_LENGTH * 3 / 2 + 4 * HD_SYMBOL_LENGTH,
  HD_BUFFER_LENGTH = 1 << 18, // Samples, power of two
  HD_BUFFER_MASK = HD_BUFFER_LENGTH - 1,

  // Timing acquisition
  HD_ACQUISITION_LENGTH = HD_BLOCK_LENGTH + 2 * HD_SYMBOL_LENGTH,
  HD_DECIMATION = 4,
  HD_DECIMATOR_HALF_LENGTH = 9, // Output samples
  HD_DECIMATOR_LENGTH = 2 * HD_DECIMATOR_HALF_LENGTH * HD_DECIMATION + 1,
  HD_DECIMATED_FFT_SIZE = HD_FFT_SIZE / HD_DECIMATION,
  HD_DECIMATED_PREFIX_LENGTH = HD_PREFIX_LENGTH / HD_DECIMATION,
  HD_DECIMATED_SYMBOL_LENGTH = HD_SYMBOL_LENGTH / HD_DECIMATION,
  HD_DECIMATED_BLOCK_LENGTH =
      (HD_BLOCK_SYMBOLS + 1) * HD_DECIMATED_SYMBOL_LENGTH,

  HD_CHANNEL_FILTER_LENGTH = 91,

  // Tracking the FM station, in samples: half the lengths of the two filters
  HD_FM_STATION_MPX_DELAY = 40,
  HD_FM_STATION_LEVEL_DELAY = 60,
  HD_FM_STATION_DELAY = HD_FM_STATION_MPX_DELAY + HD_FM_STATION_LEVEL_DELAY
};

#define HD_SIDEBAND_HALF_WIDTH_HZ 46000.0f
#define HD_CHANNEL_HALF_WIDTH_HZ 110000.0f
#define HD_FILTER_ATTENUATION_DB 60.0f
#define HD_FM_STATION_MPX_WIDTH_HZ 62000.0f

// Average over RMS level: 1 for FM alone, 0.89 for HD alone
#define HD_MIN_FM_STATION_STEADINESS 0.93f
#define HD_STEADINESS_AVERAGING 0.1f // Per symbol length

#define HD_MIN_PREFIX_CONTRAST 3.0f // Prefix correlation over its average
#define HD_MIN_ACQUISITION_COHERENCE 0.05f
#define HD_MIN_TRACKING_COHERENCE 0.05f // Average of the main subcarriers
#define HD_MIN_SUBCARRIER_COHERENCE 0.1f
#define HD_PHASE_TRACKING_GAIN 0.5f // Per symbol
#define HD_CLOCK_TRACKING_GAIN 0.1  // Per block

// --- Internal Structures ---

typedef struct {
  float buffer[WFM_BUFFER_SIZE];
  double sum;
  int index;
} RunningAverage;

typedef struct {
  float coeff_B[3 * ((WFM_DEEMPH_ORDER + 1) / 2)];
  float coeff_A[3 * ((WFM_DEEMPH_ORDER + 1) / 2)];
  iirfilt_rrrf iir_l;
  iirfilt_rrrf iir_r;
} DeEmphasis;

typedef enum {
  WFM_STEREO_AUTO = 0,
  WFM_STEREO_FORCE_MONO,
  WFM_STEREO_FORCE_STEREO,
} WfmStereoMode;

typedef enum {
  HD_NEIGHBOR_BELOW = 0, // Station 200 kHz below, its upper sideband
  HD_NEIGHBOR_ABOVE,     // Station 200 kHz above, its lower sideband
  HD_NEIGHBOR_COUNT
} HdNeighbor;

typedef struct {
  int64_t hd_first_sample;
  double hd_oscillator_phase; // Cycles, at the first sample
  double hd_oscillator_step;  // Cycles per sample
  float hd_timing_offset;     // Of the symbol from its first sample, in samples
  float hd_common_phase;
  float complex hd_subcarriers[HD_SUBCARRIER_COUNT]; // Received, then detected
} HdSymbol;

typedef struct {
  bool hd_is_locked;
  int64_t hd_next_acquisition; // Sample count

  double hd_next_symbol;   // Position of the next symbol, in samples
  double hd_symbol_length; // Tracks the sample clock of the station
  double hd_frequency;     // Of the center subcarrier, in cycles per sample
  double hd_oscillator_phase;
  double hd_phase_advance; // Of all subcarriers from symbol to symbol
  double hd_accumulated_phase;

  HdSymbol hd_symbols[2 * HD_BLOCK_SYMBOLS]; // Previous and current block
  bool hd_has_previous_block;
  float complex hd_previous_gain[HD_SUBCARRIER_COUNT];
  float complex hd_gain[HD_SUBCARRIER_COUNT];
  float hd_coherence[HD_SUBCARRIER_COUNT]; // 1 for clean QPSK, 0 for noise
  float hd_power[HD_SUBCARRIER_COUNT];     // Received, signal and noise

  // Statistics, summed up since they were last shown
  double hd_signal_power;
  double hd_noise_power;
  double hd_removed_power; // From the channel
  int64_t hd_removed_samples;
} HdSideband;

typedef struct {
  firfilt_rrrf hd_mpx_filter;
  firfilt_crcf hd_level_filter;
  wdelaycf hd_mpx_delay;
  wdelaycf hd_level_delay;
  float complex hd_previous_sample;
  float hd_phase;
  float hd_average_level;
  float hd_average_power;
} HdTrackedFmStation;

typedef struct {
  float complex hd_output_buffer[HD_BUFFER_LENGTH]; // The HD is removed here
  float complex hd_buffer[HD_BUFFER_LENGTH];        // The HD is read here
  HdTrackedFmStation hd_tracked_fm_station;
  wdelaycf hd_input_delay;
  int64_t hd_received;
  int64_t hd_delivered;

  // Statistics, summed up since they were last shown
  double hd_output_power;
  int64_t hd_output_samples;

  float hd_symbol_window[HD_SYMBOL_LENGTH];
  float complex hd_fft_input[HD_FFT_SIZE];
  float complex hd_fft_output[HD_FFT_SIZE];
  fftplan hd_forward_fft;
  fftplan hd_inverse_fft;

  firdecim_crcf hd_decimator;
  float complex hd_decimated[HD_DECIMATED_BLOCK_LENGTH];
  float complex hd_prefix_correlation[HD_DECIMATED_SYMBOL_LENGTH];

  firfilt_crcf hd_channel_filter;
  msresamp_crcf hd_resampler;
  HdSideband hd_sidebands[HD_NEIGHBOR_COUNT];
} HdCanceller;

typedef struct {
  // ProcessChain State
  AudioOutputContext *audio_out;

  // Removes the HD sidebands of adjacent stations, NULL unless enabled
  HdCanceller *hd_canceller;
  ComplexFloat *hd_cancelled_iq;
  bool hd_was_locked[HD_NEIGHBOR_COUNT];

  // DSP Objects (Liquid)
  freqdem fm_demod; // I/Q -> MPX

  nco_crcf nco_pilot_approx;
  nco_crcf nco_pilot_exact;
  nco_crcf nco_stereo_subcarrier;

  firfilt_crcf fir_pilot; // Complex FIR
  firfilt_rrrf fir_sum;   // Real FIR
  firfilt_rrrf fir_diff;  // Real FIR

  DeEmphasis deemphasis;
  RunningAverage pilotnoise;

  // Output Resamplers (MPX Rate -> 48k)
  msresamp_rrrf resamp_out_l;
  msresamp_rrrf resamp_out_r;
  float output_resample_ratio;

  // Processing State
  float input_samplerate;
  float gain;
  WfmStereoMode stereo_mode;

  // Scratch Buffers
  float *mpx_buffer;
  float *audio_out_l;
  float *audio_out_r;
  int16_t *interleaved_pcm;

  // Optional Buffer for Raw MPX S16 conversion
  int16_t *mpx_s16_buffer;

  // RDS
  RdsDecoder *rds_decoder;
  RdsState last_rds_state;
  RdsRtPlusEvent active_rt_plus_tags[RDS_RT_PLUS_TAG_COUNT];
  bool active_rt_plus_tags_valid[RDS_RT_PLUS_TAG_COUNT];
  size_t rds_display_counter;
  size_t rds_display_threshold;

  // Statistics & Metrics
  size_t stat_counter;
  size_t pilot_stats_counter;
  double accum_mag_sum;
  double accum_mag_sq_sum;
  double accum_pilot_mag_sum;
  double accum_stereo_pct_sum;
  double accum_pilot_err_sq_sum;
  size_t accum_pilot_count;
  size_t stat_rate_threshold;
} WfmContext;

// --- CLI Config ---
static struct {
  float deemph_us;
  float gain_val;
  WfmStereoMode stereo_mode;
  bool force_stereo;
  bool force_mono;
  bool raw_mpx_stdout;
  bool rds_disable;
  RdsStandard
      rds_standard;   // The final, resolved standard after parsing CLI flags
  bool use_world_rds; // Temporary flag from CLI to select the non-default
                      // standard
  bool rds_deep_pi;   // Search for the PI of very weak stations
  bool cancel_hd;     // Remove the HD sidebands of adjacent stations

} s_wfm_config = {
    .deemph_us = 75.0f,
    .gain_val = 5.0f,
    .stereo_mode = WFM_STEREO_AUTO,
    .force_stereo = 0,
    .force_mono = 0,
    .raw_mpx_stdout = 0,
    .rds_disable = 0,
    .rds_standard = RDS_STANDARD_RBDS, // Default to US standard
    .use_world_rds = 0,
    .rds_deep_pi = 0,
    .cancel_hd = 0,

};

// --- Helpers ---

static float angular_freq(float hertz, float sample_rate) {
  return hertz * 2.0f * (float)M_PI / sample_rate;
}

/**
 * @brief Normalizes FIR filter tap coefficients to exact unity (0 dB) DC gain.
 *
 * Per Richard G. Lyons, "Understanding Digital Signal Processing", 3rd ed.,
 * Section 5.10.1 (Eq. 5-34) and Section 6.9 (p. 276), the DC gain of an FIR
 * filter equals the sum of its impulse response coefficients. Dividing each
 * coefficient by that sum enforces exact unity passband gain at 0 Hz.
 */
static void normalize_fir_filter_dc_gain(float *coefficients,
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

static void running_average_init(RunningAverage *running_average) {
  for (int sample_index = 0; sample_index < WFM_BUFFER_SIZE; sample_index++) {
    running_average->buffer[sample_index] = 9.0f;
  }
  running_average->sum = 9.0 * (double)WFM_BUFFER_SIZE;
  running_average->index = 0;
}

static void running_average_push(RunningAverage *running_average,
                                 float sample_value) {
  running_average->sum -= (double)running_average->buffer[running_average->index];
  running_average->buffer[running_average->index] = sample_value;
  running_average->sum += (double)sample_value;
  running_average->index = (running_average->index + 1) % WFM_BUFFER_SIZE;
}

static float running_average_get(RunningAverage *running_average) {
  return (float)(running_average->sum / (double)WFM_BUFFER_SIZE);
}

static void deemphasis_init(DeEmphasis *de, float time_constant_us,
                            float sample_rate) {
  float cutoff =
      (1.0f / (2.0f * (float)M_PI * time_constant_us * 1e-6f)) / sample_rate;

  liquid_iirdes(LIQUID_IIRDES_BUTTER, LIQUID_IIRDES_LOWPASS, LIQUID_IIRDES_SOS,
                WFM_DEEMPH_ORDER, cutoff, 0.0f, 10.0f, 10.0f, de->coeff_B,
                de->coeff_A);

  int num_sections = (WFM_DEEMPH_ORDER + 1) / 2;
  de->iir_l = iirfilt_rrrf_create_sos(de->coeff_B, de->coeff_A, num_sections);
  de->iir_r = iirfilt_rrrf_create_sos(de->coeff_B, de->coeff_A, num_sections);
}

static void deemphasis_execute(DeEmphasis *de, float in_l, float in_r,
                               float *out_l, float *out_r) {
  iirfilt_rrrf_execute(de->iir_l, in_l, out_l);
  iirfilt_rrrf_execute(de->iir_r, in_r, out_r);
}

static void deemphasis_reset(DeEmphasis *de) {
  if (de->iir_l)
    iirfilt_rrrf_reset(de->iir_l);
  if (de->iir_r)
    iirfilt_rrrf_reset(de->iir_r);
}

static void deemphasis_destroy(DeEmphasis *de) {
  if (de->iir_l)
    iirfilt_rrrf_destroy(de->iir_l);
  if (de->iir_r)
    iirfilt_rrrf_destroy(de->iir_r);
}

// --- HD Canceller ---
//
// The digital sideband of an HD Radio station 200 kHz away covers half of the
// FM channel. It consists of OFDM subcarriers with QPSK symbols (NRSC-5), and
// next to a weak station it is easy to receive. Its symbols are detected, the
// sideband is generated again from them and subtracted, which leaves the FM
// station that it covered.
//
// No error correction is needed: a symbol is only subtracted as far as it is
// certain. The absolute phase of the subcarriers is not needed either, since
// an error of 90 degrees in the channel gain cancels out with the same error in
// the symbols.

static float complex hd_unit_phasor(double cycles) {
  return cexpf(2.0f * (float)M_PI * I * (float)(cycles - floor(cycles)));
}

static int hd_fft_bin(int index) {
  return (index + HD_FIRST_SUBCARRIER - HD_CENTER_SUBCARRIER) &
         (HD_FFT_SIZE - 1);
}

// A timing offset turns the phase from subcarrier to subcarrier.
static float complex hd_timing_phasor(float timing_offset, int index) {
  double cycles_per_bin = timing_offset / HD_FFT_SIZE;
  return hd_unit_phasor(cycles_per_bin *
                        (index + HD_FIRST_SUBCARRIER - HD_CENTER_SUBCARRIER));
}

// The lower sideband of the station above is the mirror image of the other one,
// so its samples are conjugated on the way in and out.
static float complex hd_read_sample(const HdCanceller *hd_canceller,
                                    HdNeighbor hd_neighbor, int64_t position) {
  float complex sample = hd_canceller->hd_buffer[position & HD_BUFFER_MASK];
  return hd_neighbor == HD_NEIGHBOR_ABOVE ? conjf(sample) : sample;
}

static void hd_subtract_sample(HdCanceller *hd_canceller,
                               HdNeighbor hd_neighbor, int64_t position,
                               float complex sample) {
  if (hd_neighbor == HD_NEIGHBOR_ABOVE)
    sample = conjf(sample);
  float complex *output =
      &hd_canceller->hd_output_buffer[position & HD_BUFFER_MASK];
  float power = crealf(*output * conjf(*output));
  *output -= sample;
  hd_canceller->hd_buffer[position & HD_BUFFER_MASK] -= sample;

  HdSideband *hd_sideband = &hd_canceller->hd_sidebands[hd_neighbor];
  hd_sideband->hd_removed_power += power - crealf(*output * conjf(*output));
  hd_sideband->hd_removed_samples++;
}

static float complex hd_fourth_power_phase(float complex value) {
  float magnitude = cabsf(value);
  if (magnitude == 0.0f)
    return 0.0f;
  float complex direction = value / magnitude;
  float complex square = direction * direction;
  return square * square;
}

static void hd_demodulate_symbol(HdCanceller *hd_canceller,
                                 HdNeighbor hd_neighbor, HdSymbol *hd_symbol) {
  float complex oscillator = hd_unit_phasor(-hd_symbol->hd_oscillator_phase);
  float complex oscillator_step =
      hd_unit_phasor(-hd_symbol->hd_oscillator_step);
  // The prefix repeats the end of the symbol, with the window both add up to 1
  memset(hd_canceller->hd_fft_input, 0, sizeof(hd_canceller->hd_fft_input));
  for (int k = 0; k < HD_SYMBOL_LENGTH; k++) {
    hd_canceller->hd_fft_input[k % HD_FFT_SIZE] +=
        hd_read_sample(hd_canceller, hd_neighbor,
                       hd_symbol->hd_first_sample + k) *
        oscillator * hd_canceller->hd_symbol_window[k];
    oscillator *= oscillator_step;
  }
  fft_execute(hd_canceller->hd_forward_fft);

  float complex common = cexpf(-I * hd_symbol->hd_common_phase) / HD_FFT_SIZE;
  for (int k = 0; k < HD_SUBCARRIER_COUNT; k++)
    hd_symbol->hd_subcarriers[k] =
        hd_canceller->hd_fft_output[hd_fft_bin(k)] * common *
        hd_timing_phasor(hd_symbol->hd_timing_offset, k);
}

static void hd_subtract_symbol(HdCanceller *hd_canceller,
                               HdNeighbor hd_neighbor,
                               const HdSymbol *hd_symbol,
                               const float complex *hd_subcarriers) {
  float complex common = cexpf(I * hd_symbol->hd_common_phase);
  memset(hd_canceller->hd_fft_input, 0, sizeof(hd_canceller->hd_fft_input));
  for (int k = 0; k < HD_SUBCARRIER_COUNT; k++)
    hd_canceller->hd_fft_input[hd_fft_bin(k)] =
        hd_subcarriers[k] * common *
        hd_timing_phasor(-hd_symbol->hd_timing_offset, k);
  fft_execute(hd_canceller->hd_inverse_fft);

  float complex oscillator = hd_unit_phasor(hd_symbol->hd_oscillator_phase);
  float complex oscillator_step = hd_unit_phasor(hd_symbol->hd_oscillator_step);
  for (int k = 0; k < HD_SYMBOL_LENGTH; k++) {
    hd_subtract_sample(hd_canceller, hd_neighbor,
                       hd_symbol->hd_first_sample + k,
                       hd_canceller->hd_fft_output[k % HD_FFT_SIZE] *
                           oscillator * hd_canceller->hd_symbol_window[k]);
    oscillator *= oscillator_step;
  }
}

static void hd_receive_block(HdCanceller *hd_canceller,
                             HdNeighbor hd_neighbor) {
  HdSideband *hd_sideband = &hd_canceller->hd_sidebands[hd_neighbor];
  for (int k = 0; k < HD_BLOCK_SYMBOLS; k++) {
    HdSymbol *hd_symbol = &hd_sideband->hd_symbols[HD_BLOCK_SYMBOLS + k];
    int64_t first_sample = llround(hd_sideband->hd_next_symbol);
    double center_cycles = fmod(
        hd_sideband->hd_next_symbol * HD_CENTER_SUBCARRIER / HD_FFT_SIZE, 1.0);
    hd_symbol->hd_first_sample = first_sample;
    hd_symbol->hd_timing_offset =
        (float)(hd_sideband->hd_next_symbol - first_sample);
    hd_symbol->hd_oscillator_phase = hd_sideband->hd_oscillator_phase;
    hd_symbol->hd_oscillator_step = hd_sideband->hd_frequency;
    hd_symbol->hd_common_phase =
        (float)(hd_sideband->hd_accumulated_phase - 2 * M_PI * center_cycles);
    hd_demodulate_symbol(hd_canceller, hd_neighbor, hd_symbol);

    hd_sideband->hd_next_symbol += hd_sideband->hd_symbol_length;
    double cycles =
        hd_sideband->hd_oscillator_phase +
        hd_sideband->hd_frequency *
            (double)(llround(hd_sideband->hd_next_symbol) - first_sample);
    hd_sideband->hd_oscillator_phase = cycles - floor(cycles);
    hd_sideband->hd_accumulated_phase = remainder(
        hd_sideband->hd_accumulated_phase + hd_sideband->hd_phase_advance,
        2 * M_PI);
  }
}

// The prefix of each symbol repeats its end, which gives the symbol timing, and
// the phase between the two the frequency. Returns false if there is no OFDM.
static bool hd_acquire_timing(HdCanceller *hd_canceller, HdNeighbor hd_neighbor,
                              int64_t first_sample) {
  double nominal_frequency = (HD_CENTER_SUBCARRIER * HD_SUBCARRIER_SPACING_HZ -
                              HD_NEIGHBOR_SPACING_HZ) /
                             HD_CANCELLER_SAMPLE_RATE;
  float complex oscillator = 1.0f;
  float complex oscillator_step = hd_unit_phasor(-nominal_frequency);
  firdecim_crcf_reset(hd_canceller->hd_decimator);
  for (int k = 0; k < HD_DECIMATED_BLOCK_LENGTH; k++) {
    float complex input[HD_DECIMATION];
    for (int i = 0; i < HD_DECIMATION; i++) {
      input[i] = hd_read_sample(hd_canceller, hd_neighbor,
                                first_sample + k * HD_DECIMATION + i) *
                 oscillator;
      oscillator *= oscillator_step;
    }
    oscillator /= cabsf(oscillator);
    firdecim_crcf_execute(hd_canceller->hd_decimator, input,
                          &hd_canceller->hd_decimated[k]);
  }

  memset(hd_canceller->hd_prefix_correlation, 0,
         sizeof(hd_canceller->hd_prefix_correlation));
  for (int k = 0; k + HD_DECIMATED_FFT_SIZE < HD_DECIMATED_BLOCK_LENGTH; k++)
    hd_canceller->hd_prefix_correlation[k % HD_DECIMATED_SYMBOL_LENGTH] +=
        hd_canceller->hd_decimated[k + HD_DECIMATED_FFT_SIZE] *
        conjf(hd_canceller->hd_decimated[k]);

  float complex peak = 0.0f;
  int peak_position = 0;
  float average = 0.0f;
  for (int position = 0; position < HD_DECIMATED_SYMBOL_LENGTH; position++) {
    float complex sum = 0.0f;
    for (int k = 0; k < HD_DECIMATED_PREFIX_LENGTH; k++) {
      int index = (position + k) % HD_DECIMATED_SYMBOL_LENGTH;
      sum += hd_canceller->hd_prefix_correlation[index];
    }
    average += cabsf(sum) / HD_DECIMATED_SYMBOL_LENGTH;
    if (cabsf(sum) > cabsf(peak)) {
      peak = sum;
      peak_position = position;
    }
  }
  if (cabsf(peak) < HD_MIN_PREFIX_CONTRAST * average)
    return false;

  HdSideband *hd_sideband = &hd_canceller->hd_sidebands[hd_neighbor];
  hd_sideband->hd_next_symbol =
      (double)first_sample +
      (peak_position - HD_DECIMATOR_HALF_LENGTH + HD_DECIMATED_SYMBOL_LENGTH) %
          HD_DECIMATED_SYMBOL_LENGTH * HD_DECIMATION;
  hd_sideband->hd_symbol_length = HD_SYMBOL_LENGTH;
  hd_sideband->hd_frequency =
      nominal_frequency + cargf(peak) / (2 * M_PI * HD_FFT_SIZE);
  hd_sideband->hd_oscillator_phase = 0.0;
  hd_sideband->hd_phase_advance = 0.0;
  hd_sideband->hd_accumulated_phase = 0.0;
  return true;
}

// Phase noise lowers the coherence of the fourth power to exp(-4 / MER), a
// ratio, not dB
static float hd_subcarrier_mer(float coherence) {
  if (coherence < HD_MIN_SUBCARRIER_COHERENCE)
    return 0.0f;
  return -4.0f / logf(fminf(coherence, 0.99f));
}

// The fourth power removes the QPSK data, so each block tells the channel gain
// by itself, and a subcarrier that has faded out is found again right away.
// Only multiples of 90 degrees stay open. They are chosen to continue the
// previous block and the subcarrier before.
static void hd_measure_gain(HdSideband *hd_sideband) {
  const HdSymbol *hd_symbols = &hd_sideband->hd_symbols[HD_BLOCK_SYMBOLS];
  float complex fourth_powers[HD_SUBCARRIER_COUNT];
  float *power = hd_sideband->hd_power;
  for (int k = 0; k < HD_SUBCARRIER_COUNT; k++) {
    fourth_powers[k] = 0.0f;
    power[k] = 0.0f;
    for (int s = 0; s < HD_BLOCK_SYMBOLS; s++) {
      float complex received = hd_symbols[s].hd_subcarriers[k];
      fourth_powers[k] -= hd_fourth_power_phase(received) / HD_BLOCK_SYMBOLS;
      power[k] += crealf(received * conjf(received)) / HD_BLOCK_SYMBOLS;
    }
  }

  memcpy(hd_sideband->hd_previous_gain, hd_sideband->hd_gain,
         sizeof(hd_sideband->hd_gain));
  float complex weighted_neighbor = 0.0f;
  for (int k = 0; k < HD_SUBCARRIER_COUNT; k++) {
    int first = k > HD_GAIN_SMOOTHING ? k - HD_GAIN_SMOOTHING : 0;
    int last = k + HD_GAIN_SMOOTHING;
    if (last >= HD_SUBCARRIER_COUNT)
      last = HD_SUBCARRIER_COUNT - 1;
    float complex average = 0.0f;
    for (int i = first; i <= last; i++)
      average += fourth_powers[i] / (last - first + 1);

    float complex expected =
        hd_sideband->hd_previous_gain[k] * hd_sideband->hd_coherence[k] +
        weighted_neighbor;
    float quarter_turn = (float)M_PI / 2;
    float phase = cargf(average) / 4;
    phase += quarter_turn * roundf((cargf(expected) - phase) / quarter_turn);
    hd_sideband->hd_coherence[k] = cabsf(average);
    float mer = hd_subcarrier_mer(hd_sideband->hd_coherence[k]);
    hd_sideband->hd_gain[k] =
        sqrtf(power[k] * mer / (1.0f + mer)) * cexpf(I * phase);
    weighted_neighbor = hd_sideband->hd_gain[k] * hd_sideband->hd_coherence[k];
  }
}

// The fourth power removes the QPSK data. What is left of the phase turns with
// the timing error from subcarrier to subcarrier, and with the frequency error
// from symbol to symbol.
static bool hd_acquire_phase(HdCanceller *hd_canceller,
                             HdNeighbor hd_neighbor) {
  HdSideband *hd_sideband = &hd_canceller->hd_sidebands[hd_neighbor];
  const HdSymbol *hd_symbols = &hd_sideband->hd_symbols[HD_BLOCK_SYMBOLS];
  double block_start = hd_sideband->hd_next_symbol;

  hd_receive_block(hd_canceller, hd_neighbor);
  float complex hd_across_subcarriers = 0.0f;
  for (int s = 0; s < HD_BLOCK_SYMBOLS; s++) {
    for (int k = 1; k < HD_SUBCARRIER_COUNT; k++)
      hd_across_subcarriers +=
          hd_fourth_power_phase(hd_symbols[s].hd_subcarriers[k]) *
          conjf(hd_fourth_power_phase(hd_symbols[s].hd_subcarriers[k - 1]));
  }
  double timing_error =
      cargf(hd_across_subcarriers) / 4 / (2 * M_PI) * HD_FFT_SIZE;

  hd_sideband->hd_next_symbol = block_start - timing_error;
  hd_sideband->hd_oscillator_phase = 0.0;
  hd_receive_block(hd_canceller, hd_neighbor);
  float complex hd_across_symbols = 0.0f;
  for (int s = 1; s < HD_BLOCK_SYMBOLS; s++) {
    for (int k = HD_FIRST_MAIN_SUBCARRIER - HD_FIRST_SUBCARRIER;
         k <= HD_LAST_MAIN_SUBCARRIER - HD_FIRST_SUBCARRIER; k++)
      hd_across_symbols +=
          hd_fourth_power_phase(hd_symbols[s].hd_subcarriers[k]) *
          conjf(hd_fourth_power_phase(hd_symbols[s - 1].hd_subcarriers[k]));
  }
  int product_count = (HD_BLOCK_SYMBOLS - 1) * HD_MAIN_SUBCARRIER_COUNT;
  if (cabsf(hd_across_symbols) < HD_MIN_ACQUISITION_COHERENCE * product_count)
    return false;

  hd_sideband->hd_next_symbol = block_start - timing_error;
  hd_sideband->hd_oscillator_phase = 0.0;
  hd_sideband->hd_phase_advance = cargf(hd_across_symbols) / 4;
  hd_receive_block(hd_canceller, hd_neighbor);
  memset(hd_sideband->hd_gain, 0, sizeof(hd_sideband->hd_gain));
  memset(hd_sideband->hd_coherence, 0, sizeof(hd_sideband->hd_coherence));
  hd_measure_gain(hd_sideband);
  return true;
}

static float complex hd_nearest_symbol(float complex value) {
  return (float)M_SQRT1_2 *
         (copysignf(1.0f, crealf(value)) + I * copysignf(1.0f, cimagf(value)));
}

// Tracks the phase that all subcarriers share from symbol to symbol. What it
// moves in a block gives the frequency error.
static void hd_track_phase(HdSideband *hd_sideband) {
  float phase = 0.0f;
  for (int s = HD_BLOCK_SYMBOLS; s < 2 * HD_BLOCK_SYMBOLS; s++) {
    HdSymbol *hd_symbol = &hd_sideband->hd_symbols[s];
    float complex rotation = cexpf(-I * phase);
    float complex error = 0.0f;
    for (int k = 0; k < HD_SUBCARRIER_COUNT; k++) {
      if (hd_sideband->hd_coherence[k] < HD_MIN_SUBCARRIER_COHERENCE)
        continue;
      float complex aligned = hd_symbol->hd_subcarriers[k] * rotation *
                              conjf(hd_sideband->hd_gain[k]);
      error += aligned * conjf(hd_nearest_symbol(aligned));
    }
    phase += HD_PHASE_TRACKING_GAIN * cargf(error);
    rotation = cexpf(-I * phase);
    hd_symbol->hd_common_phase += phase;
    for (int k = 0; k < HD_SUBCARRIER_COUNT; k++)
      hd_symbol->hd_subcarriers[k] *= rotation;
  }
  hd_sideband->hd_accumulated_phase += phase;
  hd_sideband->hd_frequency += phase / (2 * M_PI * HD_BLOCK_LENGTH);
}

// Replaces the received subcarriers by their QPSK symbols, each as large as it
// is certain, and measures the channel gain once more with them.
static void hd_detect_symbols(HdSideband *hd_sideband) {
  HdSymbol *hd_symbols = &hd_sideband->hd_symbols[HD_BLOCK_SYMBOLS];
  for (int k = 0; k < HD_SUBCARRIER_COUNT; k++) {
    float complex gain = hd_sideband->hd_gain[k];
    float complex normalizer =
        conjf(gain) / (crealf(gain * conjf(gain)) + 1e-30f);
    float slope =
        (float)M_SQRT2 * hd_subcarrier_mer(hd_sideband->hd_coherence[k]);
    float complex correlation = 0.0f;
    float energy = 0.0f;
    for (int s = 0; s < HD_BLOCK_SYMBOLS; s++) {
      float complex received = hd_symbols[s].hd_subcarriers[k];
      float complex normalized = received * normalizer;
      float complex detected =
          (float)M_SQRT1_2 * (tanhf(slope * crealf(normalized)) +
                              I * tanhf(slope * cimagf(normalized)));
      correlation += received * conjf(detected);
      energy += crealf(detected * conjf(detected));
      hd_symbols[s].hd_subcarriers[k] = detected;
    }
    if (energy > 0.0f)
      hd_sideband->hd_gain[k] = correlation / energy;
  }
}

// A symbol clock error turns the channel gain from block to block, and the more
// the higher the subcarrier.
static void hd_track_clock(HdSideband *hd_sideband) {
  float complex hd_turn_across_subcarriers = 0.0f;
  float complex previous = 0.0f;
  for (int k = 0; k < HD_SUBCARRIER_COUNT; k++) {
    float complex current = 0.0f;
    if (hd_sideband->hd_coherence[k] > HD_MIN_SUBCARRIER_COHERENCE)
      current =
          hd_sideband->hd_gain[k] * conjf(hd_sideband->hd_previous_gain[k]);
    hd_turn_across_subcarriers += current * conjf(previous);
    previous = current;
  }
  hd_sideband->hd_symbol_length -= HD_CLOCK_TRACKING_GAIN *
                                   cargf(hd_turn_across_subcarriers) /
                                   (2 * M_PI) * HD_FFT_SIZE / HD_BLOCK_SYMBOLS;
}

static bool hd_check_lock(const HdSideband *hd_sideband) {
  float sum = 0.0f;
  for (int k = HD_FIRST_MAIN_SUBCARRIER; k <= HD_LAST_MAIN_SUBCARRIER; k++)
    sum += hd_sideband->hd_coherence[k - HD_FIRST_SUBCARRIER];
  return sum > HD_MIN_TRACKING_COHERENCE * HD_MAIN_SUBCARRIER_COUNT;
}

// The main subcarriers only, since not every station has the others
static void hd_measure_mer(HdSideband *hd_sideband) {
  for (int k = HD_FIRST_MAIN_SUBCARRIER - HD_FIRST_SUBCARRIER;
       k <= HD_LAST_MAIN_SUBCARRIER - HD_FIRST_SUBCARRIER; k++) {
    float mer = hd_subcarrier_mer(hd_sideband->hd_coherence[k]);
    float noise_power = hd_sideband->hd_power[k] / (1.0f + mer);
    hd_sideband->hd_noise_power += noise_power;
    hd_sideband->hd_signal_power += mer * noise_power;
  }
}

// Subtracts from the middle of the previous block to the middle of the current
// one, with the channel gain interpolated between the two.
static void hd_subtract_block(HdCanceller *hd_canceller,
                              HdNeighbor hd_neighbor) {
  HdSideband *hd_sideband = &hd_canceller->hd_sidebands[hd_neighbor];
  int first = hd_sideband->hd_has_previous_block ? HD_BLOCK_SYMBOLS / 2
                                                 : HD_BLOCK_SYMBOLS;
  for (int s = first; s < HD_BLOCK_SYMBOLS * 3 / 2; s++) {
    float share = (s - HD_BLOCK_SYMBOLS / 2 + 0.5f) / HD_BLOCK_SYMBOLS;
    float complex hd_subcarriers[HD_SUBCARRIER_COUNT];
    for (int k = 0; k < HD_SUBCARRIER_COUNT; k++)
      hd_subcarriers[k] = hd_sideband->hd_symbols[s].hd_subcarriers[k] *
                          (hd_sideband->hd_previous_gain[k] +
                           share * (hd_sideband->hd_gain[k] -
                                    hd_sideband->hd_previous_gain[k]));
    hd_subtract_symbol(hd_canceller, hd_neighbor, &hd_sideband->hd_symbols[s],
                       hd_subcarriers);
  }
  memcpy(hd_sideband->hd_symbols, &hd_sideband->hd_symbols[HD_BLOCK_SYMBOLS],
         HD_BLOCK_SYMBOLS * sizeof(HdSymbol));
  hd_sideband->hd_has_previous_block = true;
}

static void hd_process_sideband(HdCanceller *hd_canceller,
                                HdNeighbor hd_neighbor) {
  HdSideband *hd_sideband = &hd_canceller->hd_sidebands[hd_neighbor];
  if (hd_sideband->hd_is_locked) {
    if (hd_canceller->hd_received < (int64_t)hd_sideband->hd_next_symbol +
                                        HD_BLOCK_LENGTH + HD_SYMBOL_LENGTH)
      return;
    hd_receive_block(hd_canceller, hd_neighbor);
  } else {
    if (hd_canceller->hd_received < hd_sideband->hd_next_acquisition)
      return;
    hd_sideband->hd_next_acquisition =
        hd_canceller->hd_received + HD_BLOCK_LENGTH;
    int64_t first_sample = hd_canceller->hd_received - HD_ACQUISITION_LENGTH;
    if (!hd_acquire_timing(hd_canceller, hd_neighbor, first_sample) ||
        !hd_acquire_phase(hd_canceller, hd_neighbor))
      return;
    hd_sideband->hd_has_previous_block = false;
  }

  hd_track_phase(hd_sideband);
  hd_measure_gain(hd_sideband);
  hd_detect_symbols(hd_sideband);
  hd_sideband->hd_is_locked = hd_check_lock(hd_sideband);
  if (!hd_sideband->hd_is_locked) {
    hd_sideband->hd_next_acquisition = hd_canceller->hd_received;
    return;
  }
  hd_measure_mer(hd_sideband);
  hd_track_clock(hd_sideband);
  hd_subtract_block(hd_canceller, hd_neighbor);
}

// Next to a strong station the HD is hard to read. An FM station is easy to
// track then: turned back by its own modulation it is a constant, which a
// moving average separates from the rest. Returns the station's signal
// HD_FM_STATION_DELAY samples late.
static float complex hd_track_fm_station(
    HdTrackedFmStation *hd_tracked_fm_station, float complex sample) {
  float phase_step =
      cargf(sample * conjf(hd_tracked_fm_station->hd_previous_sample));
  hd_tracked_fm_station->hd_previous_sample = sample;
  firfilt_rrrf_push(hd_tracked_fm_station->hd_mpx_filter, phase_step);
  firfilt_rrrf_execute(hd_tracked_fm_station->hd_mpx_filter, &phase_step);
  hd_tracked_fm_station->hd_phase += phase_step;
  if (fabsf(hd_tracked_fm_station->hd_phase) > (float)M_PI)
    hd_tracked_fm_station->hd_phase -=
        copysignf(2 * (float)M_PI, hd_tracked_fm_station->hd_phase);
  float complex carrier = cexpf(I * hd_tracked_fm_station->hd_phase);

  float complex level;
  wdelaycf_push(hd_tracked_fm_station->hd_mpx_delay, sample);
  wdelaycf_read(hd_tracked_fm_station->hd_mpx_delay, &sample);
  firfilt_crcf_push(hd_tracked_fm_station->hd_level_filter,
                    sample * conjf(carrier));
  firfilt_crcf_execute(hd_tracked_fm_station->hd_level_filter, &level);
  wdelaycf_push(hd_tracked_fm_station->hd_level_delay, carrier);
  wdelaycf_read(hd_tracked_fm_station->hd_level_delay, &carrier);
  return level * carrier;
}

// FM has a constant level and HD has not, so the level tells which of the two
// has more power. Returns true if it is the FM station.
static bool hd_compare_fm_power(HdTrackedFmStation *hd_tracked_fm_station,
                                const float complex *samples, size_t count) {
  float level = 0.0f;
  float power = 0.0f;
  for (size_t k = 0; k < count; k++) {
    float magnitude = cabsf(samples[k]);
    level += magnitude / (float)count;
    power += magnitude * magnitude / (float)count;
  }
  float share = HD_STEADINESS_AVERAGING * (float)count / HD_SYMBOL_LENGTH;
  hd_tracked_fm_station->hd_average_level +=
      share * (level - hd_tracked_fm_station->hd_average_level);
  hd_tracked_fm_station->hd_average_power +=
      share * (power - hd_tracked_fm_station->hd_average_power);
  return hd_tracked_fm_station->hd_average_level >
         HD_MIN_FM_STATION_STEADINESS *
             sqrtf(hd_tracked_fm_station->hd_average_power);
}

// Limits the input to the channel first, since the analog signals of adjacent
// stations are steady too, and often much stronger.
static void hd_receive_samples(HdCanceller *hd_canceller,
                               const float complex *samples, size_t count) {
  float complex channel[HD_SYMBOL_LENGTH];
  for (size_t k = 0; k < count; k++) {
    firfilt_crcf_push(hd_canceller->hd_channel_filter, samples[k]);
    firfilt_crcf_execute(hd_canceller->hd_channel_filter, &channel[k]);
  }
  bool remove_fm_station =
      hd_compare_fm_power(&hd_canceller->hd_tracked_fm_station, channel, count);
  for (size_t k = 0; k < count; k++) {
    float complex sample;
    wdelaycf_push(hd_canceller->hd_input_delay, channel[k]);
    wdelaycf_read(hd_canceller->hd_input_delay, &sample);
    int64_t position = hd_canceller->hd_received++ & HD_BUFFER_MASK;
    hd_canceller->hd_output_buffer[position] = sample;
    if (remove_fm_station)
      sample -=
          hd_track_fm_station(&hd_canceller->hd_tracked_fm_station, channel[k]);
    hd_canceller->hd_buffer[position] = sample;
  }
}

static void hd_reset_statistics(HdCanceller *hd_canceller) {
  hd_canceller->hd_output_power = 0.0;
  hd_canceller->hd_output_samples = 0;
  for (int k = 0; k < HD_NEIGHBOR_COUNT; k++) {
    HdSideband *hd_sideband = &hd_canceller->hd_sidebands[k];
    hd_sideband->hd_signal_power = 0.0;
    hd_sideband->hd_noise_power = 0.0;
    hd_sideband->hd_removed_power = 0.0;
    hd_sideband->hd_removed_samples = 0;
  }
}

static void hd_canceller_reset(HdCanceller *hd_canceller) {
  HdTrackedFmStation *hd_tracked_fm_station =
      &hd_canceller->hd_tracked_fm_station;
  firfilt_rrrf_reset(hd_tracked_fm_station->hd_mpx_filter);
  firfilt_crcf_reset(hd_tracked_fm_station->hd_level_filter);
  wdelaycf_reset(hd_tracked_fm_station->hd_mpx_delay);
  wdelaycf_reset(hd_tracked_fm_station->hd_level_delay);
  wdelaycf_reset(hd_canceller->hd_input_delay);
  hd_tracked_fm_station->hd_previous_sample = 0.0f;
  hd_tracked_fm_station->hd_phase = 0.0f;
  hd_tracked_fm_station->hd_average_level = 0.0f;
  hd_tracked_fm_station->hd_average_power = 0.0f;
  hd_canceller->hd_received = 0;
  hd_canceller->hd_delivered = 0;
  hd_reset_statistics(hd_canceller);
  firfilt_crcf_reset(hd_canceller->hd_channel_filter);
  msresamp_crcf_reset(hd_canceller->hd_resampler);
  for (int k = 0; k < HD_NEIGHBOR_COUNT; k++) {
    hd_canceller->hd_sidebands[k].hd_is_locked = false;
    hd_canceller->hd_sidebands[k].hd_next_acquisition = HD_ACQUISITION_LENGTH;
  }
}

static void hd_canceller_init(HdCanceller *hd_canceller,
                              float output_sample_rate) {
  for (int k = 0; k < HD_SYMBOL_LENGTH; k++)
    hd_canceller->hd_symbol_window[k] = 1.0f;
  for (int k = 0; k < HD_PREFIX_LENGTH; k++) {
    float edge = sinf((float)M_PI / 2 * (k + 0.5f) / HD_PREFIX_LENGTH);
    hd_canceller->hd_symbol_window[k] = edge;
    hd_canceller->hd_symbol_window[HD_SYMBOL_LENGTH - 1 - k] = edge;
  }
  hd_canceller->hd_forward_fft =
      fft_create_plan(HD_FFT_SIZE, hd_canceller->hd_fft_input,
                      hd_canceller->hd_fft_output, LIQUID_FFT_FORWARD, 0);
  hd_canceller->hd_inverse_fft =
      fft_create_plan(HD_FFT_SIZE, hd_canceller->hd_fft_input,
                      hd_canceller->hd_fft_output, LIQUID_FFT_BACKWARD, 0);

  float decimator_taps[HD_DECIMATOR_LENGTH];
  liquid_firdes_kaiser(HD_DECIMATOR_LENGTH,
                       HD_SIDEBAND_HALF_WIDTH_HZ /
                           (float)HD_CANCELLER_SAMPLE_RATE,
                       HD_FILTER_ATTENUATION_DB, 0.0f, decimator_taps);
  hd_canceller->hd_decimator =
      firdecim_crcf_create(HD_DECIMATION, decimator_taps, HD_DECIMATOR_LENGTH);

  HdTrackedFmStation *hd_tracked_fm_station =
      &hd_canceller->hd_tracked_fm_station;
  hd_tracked_fm_station->hd_mpx_filter = firfilt_rrrf_create_kaiser(
      2 * HD_FM_STATION_MPX_DELAY + 1,
      HD_FM_STATION_MPX_WIDTH_HZ / (float)HD_CANCELLER_SAMPLE_RATE,
      HD_FILTER_ATTENUATION_DB, 0.0f);
  firfilt_rrrf_set_scale(hd_tracked_fm_station->hd_mpx_filter,
                         2 * HD_FM_STATION_MPX_WIDTH_HZ /
                             (float)HD_CANCELLER_SAMPLE_RATE);
  hd_tracked_fm_station->hd_level_filter =
      firfilt_crcf_create_rect(2 * HD_FM_STATION_LEVEL_DELAY + 1);
  firfilt_crcf_set_scale(hd_tracked_fm_station->hd_level_filter,
                         1.0f / (2 * HD_FM_STATION_LEVEL_DELAY + 1));
  hd_tracked_fm_station->hd_mpx_delay =
      wdelaycf_create(HD_FM_STATION_MPX_DELAY);
  hd_tracked_fm_station->hd_level_delay =
      wdelaycf_create(HD_FM_STATION_LEVEL_DELAY);
  hd_canceller->hd_input_delay = wdelaycf_create(HD_FM_STATION_DELAY);

  hd_canceller->hd_channel_filter = firfilt_crcf_create_kaiser(
      HD_CHANNEL_FILTER_LENGTH,
      HD_CHANNEL_HALF_WIDTH_HZ / (float)HD_CANCELLER_SAMPLE_RATE,
      HD_FILTER_ATTENUATION_DB, 0.0f);
  firfilt_crcf_set_scale(hd_canceller->hd_channel_filter,
                         2 * HD_CHANNEL_HALF_WIDTH_HZ /
                             (float)HD_CANCELLER_SAMPLE_RATE);
  hd_canceller->hd_resampler =
      msresamp_crcf_create(output_sample_rate / (float)HD_CANCELLER_SAMPLE_RATE,
                           HD_FILTER_ATTENUATION_DB);
  hd_canceller_reset(hd_canceller);
}

static void hd_canceller_destroy(HdCanceller *hd_canceller) {
  if (!hd_canceller)
    return;
  fft_destroy_plan(hd_canceller->hd_forward_fft);
  fft_destroy_plan(hd_canceller->hd_inverse_fft);
  firdecim_crcf_destroy(hd_canceller->hd_decimator);
  firfilt_rrrf_destroy(hd_canceller->hd_tracked_fm_station.hd_mpx_filter);
  firfilt_crcf_destroy(hd_canceller->hd_tracked_fm_station.hd_level_filter);
  wdelaycf_destroy(hd_canceller->hd_tracked_fm_station.hd_mpx_delay);
  wdelaycf_destroy(hd_canceller->hd_tracked_fm_station.hd_level_delay);
  wdelaycf_destroy(hd_canceller->hd_input_delay);
  firfilt_crcf_destroy(hd_canceller->hd_channel_filter);
  msresamp_crcf_destroy(hd_canceller->hd_resampler);
}

// Input is the FM channel centered on 0 Hz. Returns the number of samples
// written, limited to the channel. They come 0.3 s later, so the first calls
// return none.
static size_t hd_canceller_execute(HdCanceller *hd_canceller,
                                   const ComplexFloat *input,
                                   ComplexFloat *output, size_t sample_count) {
  const float complex *input_samples = (const float complex *)input;
  float complex *output_samples = (float complex *)output;
  size_t output_count = 0;
  while (sample_count > 0) {
    size_t count =
        sample_count < HD_SYMBOL_LENGTH ? sample_count : HD_SYMBOL_LENGTH;
    hd_receive_samples(hd_canceller, input_samples, count);
    input_samples += count;
    sample_count -= count;
    for (int k = 0; k < HD_NEIGHBOR_COUNT; k++)
      hd_process_sideband(hd_canceller, (HdNeighbor)k);

    float complex channel[HD_SYMBOL_LENGTH];
    unsigned int channel_count = 0;
    while (hd_canceller->hd_delivered <
           hd_canceller->hd_received - HD_OUTPUT_DELAY) {
      int64_t position = hd_canceller->hd_delivered++ & HD_BUFFER_MASK;
      float complex sample = hd_canceller->hd_output_buffer[position];
      hd_canceller->hd_output_power += crealf(sample * conjf(sample));
      hd_canceller->hd_output_samples++;
      channel[channel_count++] = sample;
    }
    unsigned int resampled_count = 0;
    msresamp_crcf_execute(hd_canceller->hd_resampler, channel, channel_count,
                          &output_samples[output_count], &resampled_count);
    output_count += resampled_count;
  }
  return output_count;
}

// --- Module Interface Implementation ---

static bool output_wfm_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  if (!config) {
    return false;
  }
  // Resolve the user's choice from the CLI flag into our clean enum state.
  if (s_wfm_config.use_world_rds) {
    s_wfm_config.rds_standard = RDS_STANDARD_RDS;
  }

  // 1. Force ProcessChain Format to CF32
  // We need high-precision float I/Q for the FM demodulator.
  config->baseband_sample_format.format = CF32;

  // 2. Validate/Enforce MPX Rate
  if (config->baseband_sample_rate.rate_hz == 0.0) {
    // If the user didn't request a specific rate, ask the process_chain to give
    // us our default.
    config->baseband_sample_rate.rate_hz = s_wfm_config.cancel_hd
                                               ? HD_CANCELLER_SAMPLE_RATE
                                               : WFM_DEFAULT_MPX_RATE;
    config->baseband_sample_rate.source = CONFIG_SOURCE_MODULE_DEFAULT;
  } else {
    // Case B: User specified a rate. Validate range.
    double rate = config->baseband_sample_rate.rate_hz;
    if (!utility_is_finite_f64(rate) || rate < WFM_MIN_MPX_RATE ||
        rate > WFM_MAX_MPX_RATE) {
      log_error("WFM: Invalid MPX rate %.15g Hz.", rate);
      log_error("Valid range is %.15g Hz to %.15g Hz.", WFM_MIN_MPX_RATE,
                WFM_MAX_MPX_RATE);
      return false;
    }
    if (s_wfm_config.cancel_hd && rate != HD_CANCELLER_SAMPLE_RATE) {
      log_error("WFM: --wfm-cancel-hd needs an output rate of %.15g Hz.",
                HD_CANCELLER_SAMPLE_RATE);
      return false;
    }
  }

  // 2b. Validate De-emphasis Time Constant & Gain
  if (!utility_is_finite_f32(s_wfm_config.deemph_us) ||
      s_wfm_config.deemph_us <= 0.0f) {
    log_error("WFM: Invalid --wfm-de-emphasis-time %.15g us. Must be positive.",
              s_wfm_config.deemph_us);
    return false;
  }
  double deemph_cutoff_norm =
      (1.0 / (2.0 * M_PI * (double)s_wfm_config.deemph_us * 1e-6)) /
      config->baseband_sample_rate.rate_hz;
  if (!utility_is_finite_f64(deemph_cutoff_norm) ||
      deemph_cutoff_norm <= 0.0 || deemph_cutoff_norm >= 0.49) {
    log_error("WFM: --wfm-de-emphasis-time %.15g us produces out-of-range "
              "filter cutoff for %.15g Hz MPX rate.",
              s_wfm_config.deemph_us, config->baseband_sample_rate.rate_hz);
    return false;
  }
  if (!utility_is_finite_f32(s_wfm_config.gain_val) ||
      s_wfm_config.gain_val < 0.0f) {
    log_error("WFM: Invalid --wfm-gain %.15g. Must be finite and non-negative.",
              s_wfm_config.gain_val);
    return false;
  }

  // 3. Check for conflicting forced modes and resolve stereo mode
  if (s_wfm_config.force_stereo && s_wfm_config.force_mono) {
    log_error("WFM: Cannot force both Stereo and Mono simultaneously. Please "
              "choose one.");
    return false;
  }
  if (s_wfm_config.force_mono) {
    s_wfm_config.stereo_mode = WFM_STEREO_FORCE_MONO;
  } else if (s_wfm_config.force_stereo) {
    s_wfm_config.stereo_mode = WFM_STEREO_FORCE_STEREO;
  } else {
    s_wfm_config.stereo_mode = WFM_STEREO_AUTO;
  }

  return true;
}

static bool output_wfm_initialize(ModuleContext *context) {
  AppContext *app = context->app;

  // Windows: stdout defaults to text mode (\n -> \r\n), which corrupts binary
  // I/Q data. We must forcefully set it to binary if the user requested raw
  // output.
  if (s_wfm_config.raw_mpx_stdout) {
    if (!platform_set_binary_mode(stdout)) {
      log_error("WFM: Failed to set stdout to binary mode.");
      return false;
    }
  }

  WfmContext *wfm_demod = (WfmContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(WfmContext), true);
  if (!wfm_demod)
    return false;
  app->module.output_private_data = wfm_demod;
  wfm_demod->stereo_mode = s_wfm_config.stereo_mode;

  wfm_demod->audio_out =
      audio_output_create(app, AUDIO_SAMPLE_RATE, AUDIO_CHANNELS,
                          app->module.input_info.demod_audio_buffer_size);
  if (!wfm_demod->audio_out)
    return false;

  // 1. DSP Configuration
  float mpx_rate = s_wfm_config.cancel_hd
                       ? (float)WFM_DEFAULT_MPX_RATE
                       : (float)context->config->baseband_sample_rate.rate_hz;
  wfm_demod->input_samplerate = mpx_rate;
  wfm_demod->gain = s_wfm_config.gain_val;
  log_info("WFM: Baseband %.15g Hz | Audio %d Hz | De-emphasis %.15g us",
           mpx_rate, AUDIO_SAMPLE_RATE, s_wfm_config.deemph_us);

  // 2. Create Liquid Objects

  float deviation = 75000.0f;
  // Engineering Note: We use the correct modulation index math here (deviation
  // / rate). This results in a "hot" signal (75kHz = 1.0), so we apply
  // WFM_MPX_SCALING_FACTOR in the output loop to create headroom for stereo
  // processing.
  float kf = deviation / mpx_rate;
  wfm_demod->fm_demod = freqdem_create(kf);

  wfm_demod->nco_pilot_approx = nco_crcf_create(LIQUID_VCO);
  nco_crcf_set_frequency(wfm_demod->nco_pilot_approx,
                         angular_freq(WFM_PILOT_HZ, mpx_rate));

  wfm_demod->nco_pilot_exact = nco_crcf_create(LIQUID_VCO);
  nco_crcf_set_frequency(wfm_demod->nco_pilot_exact,
                         angular_freq(WFM_PILOT_HZ, mpx_rate));
  nco_crcf_pll_set_bandwidth(wfm_demod->nco_pilot_exact,
                             WFM_PLL_BW_HZ / mpx_rate);

  wfm_demod->nco_stereo_subcarrier = nco_crcf_create(LIQUID_VCO);
  nco_crcf_set_frequency(wfm_demod->nco_stereo_subcarrier,
                         2.0f * angular_freq(WFM_PILOT_HZ, mpx_rate));

  // Filters
  unsigned int pilot_fir_half_length =
      (unsigned int)(mpx_rate * 1e-6f * WFM_PILOT_FIR_USEC);
  unsigned int pilot_fir_length = pilot_fir_half_length * 2U + 1U;
  float *pilot_fir_coefficients = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena, pilot_fir_length * sizeof(float), false);
  if (!pilot_fir_coefficients)
    return false;
  liquid_firdes_kaiser(pilot_fir_length, WFM_PILOT_FIR_HALFBAND / mpx_rate,
                       context->config->dsp.filter.args.attenuation, 0.0f,
                       pilot_fir_coefficients);
  normalize_fir_filter_dc_gain(pilot_fir_coefficients, pilot_fir_length);
  wfm_demod->fir_pilot =
      firfilt_crcf_create(pilot_fir_coefficients, pilot_fir_length);

  unsigned int audio_fir_length =
      (unsigned int)(WFM_AUDIO_FIR_LEN_USEC * 1e-6f * mpx_rate);
  if (audio_fir_length % 2U == 0U)
    audio_fir_length++;
  float audio_cutoff_normalized = WFM_AUDIO_FIR_CUTOFF / mpx_rate;
  float *audio_fir_coefficients = (float *)mem_arena_alloc(
      &app->process_chain.setup_arena, audio_fir_length * sizeof(float), false);
  if (!audio_fir_coefficients)
    return false;
  liquid_firdes_kaiser(audio_fir_length, audio_cutoff_normalized,
                       context->config->dsp.filter.args.attenuation, 0.0f,
                       audio_fir_coefficients);
  normalize_fir_filter_dc_gain(audio_fir_coefficients, audio_fir_length);

  wfm_demod->fir_sum =
      firfilt_rrrf_create(audio_fir_coefficients, audio_fir_length);
  wfm_demod->fir_diff =
      firfilt_rrrf_create(audio_fir_coefficients, audio_fir_length);

  deemphasis_init(&wfm_demod->deemphasis, s_wfm_config.deemph_us, mpx_rate);
  running_average_init(&wfm_demod->pilotnoise);

  // Output Resamplers
  wfm_demod->output_resample_ratio = (float)AUDIO_SAMPLE_RATE / mpx_rate;
  wfm_demod->resamp_out_l =
      msresamp_rrrf_create(wfm_demod->output_resample_ratio,
                           context->config->dsp.filter.args.attenuation);
  wfm_demod->resamp_out_r =
      msresamp_rrrf_create(wfm_demod->output_resample_ratio,
                           context->config->dsp.filter.args.attenuation);

  // 3. Scratch Buffers (Local Elastic Allocation)
  // We calculate the maximum buffer size required for ANY stage of this
  // specific module. If upsampling (e.g. 32k -> 48k), the output buffer needs
  // more space than the input.
  size_t buffer_samples = app->process_chain.alloc_size_samples;
  size_t out_buf_samples =
      (size_t)ceil(buffer_samples * wfm_demod->output_resample_ratio) + 128;
  size_t max_dsp_samples =
      (buffer_samples > out_buf_samples) ? buffer_samples : out_buf_samples;

  wfm_demod->mpx_buffer = mem_arena_alloc(
      &app->process_chain.setup_arena, max_dsp_samples * sizeof(float), false);
  wfm_demod->audio_out_l = mem_arena_alloc(
      &app->process_chain.setup_arena, max_dsp_samples * sizeof(float), false);
  wfm_demod->audio_out_r = mem_arena_alloc(
      &app->process_chain.setup_arena, max_dsp_samples * sizeof(float), false);

  // Interleaved buffer is always sized for the output
  wfm_demod->interleaved_pcm =
      mem_arena_alloc(&app->process_chain.setup_arena,
                      out_buf_samples * 2 * sizeof(int16_t), false);

  if (!wfm_demod->mpx_buffer || !wfm_demod->audio_out_l ||
      !wfm_demod->audio_out_r || !wfm_demod->interleaved_pcm)
    return false;

  if (s_wfm_config.cancel_hd) {
    wfm_demod->hd_canceller = mem_arena_alloc(&app->process_chain.setup_arena,
                                              sizeof(HdCanceller), true);
    wfm_demod->hd_cancelled_iq =
        mem_arena_alloc(&app->process_chain.setup_arena,
                        buffer_samples * sizeof(ComplexFloat), false);
    if (wfm_demod->hd_canceller)
      hd_canceller_init(wfm_demod->hd_canceller, mpx_rate);
    if (!wfm_demod->hd_canceller || !wfm_demod->hd_cancelled_iq) {
      log_fatal("WFM: Failed to initialize the HD canceller.");
      return false;
    }
    log_info("WFM: HD canceller enabled");
  }

  // Optional: Allocate S16 buffer for MPX stdout if requested
  if (s_wfm_config.raw_mpx_stdout) {
    wfm_demod->mpx_s16_buffer =
        mem_arena_alloc(&app->process_chain.setup_arena,
                        max_dsp_samples * sizeof(int16_t), false);
    if (!wfm_demod->mpx_s16_buffer)
      return false;
  }

  // 4. Initialize RDS (Enabled unless disabled)
  if (!s_wfm_config.rds_disable) {
    bool is_rbds = (s_wfm_config.rds_standard == RDS_STANDARD_RBDS);
    wfm_demod->rds_decoder =
        rds_decoder_create(wfm_demod->input_samplerate, is_rbds,
                           s_wfm_config.rds_deep_pi);
    if (!wfm_demod->rds_decoder) {
      log_fatal("WFM: Failed to initialize the RDS decoder.");
      return false;
    }
    memset(&wfm_demod->last_rds_state, 0, sizeof(RdsState));

    wfm_demod->rds_display_counter = 0;
    wfm_demod->rds_display_threshold =
        (size_t)(wfm_demod->input_samplerate *
                 CONSOLE_UPDATE_INTERVAL_SEC); // 1 second

    log_info("WFM: RDS Decoder enabled (Standard: %s)",
             is_rbds ? "RBDS (US, Default)" : "RDS (World)");
    if (s_wfm_config.rds_deep_pi)
      log_info("WFM: Deep PI search enabled");
  } else {
    wfm_demod->rds_decoder = NULL;
  }

  wfm_demod->stat_rate_threshold =
      (size_t)(wfm_demod->input_samplerate * CONSOLE_UPDATE_INTERVAL_SEC);
  return true;
}

// Runs after an input discontinuity (e.g. an overrun). The RDS decoder isn't
// reset: it resyncs on its own.
static void output_wfm_reset(ModuleContext *context) {
  WfmContext *wfm_demod =
      (WfmContext *)context->app->module.output_private_data;
  if (!wfm_demod)
    return;

  // Back to the nominal pilot; nco_crcf_reset() would zero the frequency too
  float pilot_frequency =
      angular_freq(WFM_PILOT_HZ, wfm_demod->input_samplerate);
  if (wfm_demod->nco_pilot_approx) {
    nco_crcf_set_phase(wfm_demod->nco_pilot_approx, 0.0f);
    nco_crcf_set_frequency(wfm_demod->nco_pilot_approx, pilot_frequency);
  }
  if (wfm_demod->nco_pilot_exact) {
    nco_crcf_set_phase(wfm_demod->nco_pilot_exact, 0.0f);
    nco_crcf_set_frequency(wfm_demod->nco_pilot_exact, pilot_frequency);
  }

  if (wfm_demod->hd_canceller)
    hd_canceller_reset(wfm_demod->hd_canceller);
  if (wfm_demod->fm_demod)
    freqdem_reset(wfm_demod->fm_demod);
  if (wfm_demod->fir_pilot)
    firfilt_crcf_reset(wfm_demod->fir_pilot);
  if (wfm_demod->fir_sum)
    firfilt_rrrf_reset(wfm_demod->fir_sum);
  if (wfm_demod->fir_diff)
    firfilt_rrrf_reset(wfm_demod->fir_diff);
  deemphasis_reset(&wfm_demod->deemphasis);
  running_average_init(&wfm_demod->pilotnoise);
  if (wfm_demod->resamp_out_l)
    msresamp_rrrf_reset(wfm_demod->resamp_out_l);
  if (wfm_demod->resamp_out_r)
    msresamp_rrrf_reset(wfm_demod->resamp_out_r);
}

static void output_wfm_flush(ModuleContext *context) {
  WfmContext *wfm_demod =
      (WfmContext *)context->app->module.output_private_data;
  if (is_shutdown_requested()) {
    audio_output_clear(wfm_demod->audio_out);
  } else {
    audio_output_drain(wfm_demod->audio_out);
  }
}

static void demod_fm_to_mpx(WfmContext *wfm_demod, const ComplexFloat *buffer,
                            unsigned int num_frames) {
  liquid_float_complex *iq_ptr = (liquid_float_complex *)buffer;

  for (unsigned int k = 0; k < num_frames; k++) {
    float mag = cabsf(iq_ptr[k]);
    wfm_demod->accum_mag_sum += mag;
    wfm_demod->accum_mag_sq_sum += (mag * mag);
  }
  wfm_demod->stat_counter += num_frames;

  freqdem_demodulate_block(wfm_demod->fm_demod, iq_ptr, num_frames,
                           wfm_demod->mpx_buffer);

  if (s_wfm_config.raw_mpx_stdout && wfm_demod->mpx_s16_buffer) {
    convert_f32_to_s16(wfm_demod->mpx_buffer, wfm_demod->mpx_s16_buffer,
                       num_frames);
    fwrite(wfm_demod->mpx_s16_buffer, sizeof(int16_t), num_frames, stdout);
  }
}

static void log_rds_pi(const RdsState *current) {
  char iso_buffer[32] = "";
  if (current->country_code[0] != '\0' && current->country_code[0] != '-') {
    snprintf(iso_buffer, sizeof(iso_buffer), " | ECC: %s",
             current->country_code);
  }

  if (s_wfm_config.rds_standard == RDS_STANDARD_RBDS &&
      current->callsign[0] != '\0') {
    log_info("RBDS PI: %04X | CALL: %s%s", current->pi_code, current->callsign,
             iso_buffer);
  } else {
    log_info("RDS PI: %04X%s", current->pi_code, iso_buffer);
  }
}

static void log_rds_data(WfmContext *wfm_demod, const RdsState *current) {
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

  // Trim trailing spaces
  size_t rt_length = strlen(clean_rt);
  while (rt_length > 0 && clean_rt[rt_length - 1] == ' ') {
    clean_rt[rt_length - 1] = '\0';
    rt_length--;
  }
  size_t ps_length = strlen(clean_ps);
  while (ps_length > 0 && clean_ps[ps_length - 1] == ' ') {
    clean_ps[ps_length - 1] = '\0';
    ps_length--;
  }
  size_t ptyn_length = strlen(clean_ptyn);
  while (ptyn_length > 0 && clean_ptyn[ptyn_length - 1] == ' ') {
    clean_ptyn[ptyn_length - 1] = '\0';
    ptyn_length--;
  }

  // Trim leading spaces
  char *rt_ptr = clean_rt;
  while (*rt_ptr == ' ')
    rt_ptr++;
  char *ps_ptr = clean_ps;
  while (*ps_ptr == ' ')
    ps_ptr++;

  char main_af_buffer[128] = "";
  if (current->alt_freq_count > 0) {
    int offset = snprintf(main_af_buffer, sizeof(main_af_buffer), "AF: ");
    for (int f = 0; f < current->alt_freq_count &&
                    (size_t)offset < sizeof(main_af_buffer) - 10;
         f++) {
      offset +=
          snprintf(main_af_buffer + offset, sizeof(main_af_buffer) - offset,
                   "%.1f%s", current->alt_freqs[f] / 1000.0,
                   (f < current->alt_freq_count - 1) ? ", " : "");
    }
  }

  char ptyn_buffer[32] = "";
  if (ptyn_length > 0) {
    snprintf(ptyn_buffer, sizeof(ptyn_buffer), " | PTYN: %s", clean_ptyn);
  }

  log_rds_pi(current);

  if (main_af_buffer[0] != '\0') {
    log_info("%s %s", current->is_rbds ? "RBDS" : "RDS", main_af_buffer);
  }

  log_info("%s FLAGS: TP: %d | TA: %d | MS: %d | ST: %d | CMP: %d | DYN: "
           "%d | TMC: %d",
           current->is_rbds ? "RBDS" : "RDS", current->tp, current->ta,
           current->is_music, current->stereo, current->compressed,
           current->dynamic, current->has_tmc);

  log_info("%s PTY: %s%s", current->is_rbds ? "RBDS" : "RDS",
           current->program_type, ptyn_buffer);

  if (ps_ptr[0] != '\0') {
    char utf8_ps[32];
    rds_convert_to_utf8(ps_ptr, utf8_ps, sizeof(utf8_ps));
    log_info("%s PS: %s", current->is_rbds ? "RBDS" : "RDS", utf8_ps);
  }

  if (rt_ptr[0] != '\0') {
    char utf8_rt[256];
    rds_convert_to_utf8(rt_ptr, utf8_rt, sizeof(utf8_rt));
    log_info("%s RT: %s", current->is_rbds ? "RBDS" : "RDS", utf8_rt);
  }

  if (strcmp(current->radiotext, wfm_demod->last_rds_state.radiotext) != 0) {
    memset(wfm_demod->active_rt_plus_tags_valid, 0,
           sizeof(wfm_demod->active_rt_plus_tags_valid));
  }

  for (int e = 0; e < current->rt_plus_event_count; e++) {
    const RdsRtPlusEvent *event = &current->rt_plus_events[e];
    if (event->content_type < RDS_RT_PLUS_TAG_COUNT && event->text[0] != '\0') {
      RdsRtPlusEvent *tag = &wfm_demod->active_rt_plus_tags[event->content_type];
      *tag = *event;
      size_t t_length = strlen(tag->text);
      while (t_length > 0 && (tag->text[t_length - 1] == ' ' ||
                              tag->text[t_length - 1] == '\r')) {
        tag->text[--t_length] = '\0';
      }
      wfm_demod->active_rt_plus_tags_valid[event->content_type] = true;
    }
  }

  for (int i = 0; i < RDS_RT_PLUS_TAG_COUNT; i++) {
    if (wfm_demod->active_rt_plus_tags_valid[i]) {
      log_info("%s RT+: %s = %s", current->is_rbds ? "RBDS" : "RDS",
               rds_get_rt_plus_tag_name((uint8_t)i),
               wfm_demod->active_rt_plus_tags[i].text);
    }
  }

  if (current->clock_time[0] != '\0' &&
      strcmp(current->clock_time, wfm_demod->last_rds_state.clock_time) != 0) {
    log_info("%s CT: %s", current->is_rbds ? "RBDS" : "RDS",
             current->clock_time);
  }

  for (int e = 0; e < current->tmc_event_count; e++) {
    const RdsTmcEvent *event = &current->tmc_events[e];

    bool is_dup = false;
    for (int i = 0; i < e; i++) {
      if (current->tmc_events[i].location_id == event->location_id &&
          current->tmc_events[i].event_code == event->event_code &&
          current->tmc_events[i].supplementary_code ==
              event->supplementary_code) {
        is_dup = true;
        break;
      }
    }
    for (int i = 0; i < wfm_demod->last_rds_state.tmc_event_count; i++) {
      if (wfm_demod->last_rds_state.tmc_events[i].location_id ==
              event->location_id &&
          wfm_demod->last_rds_state.tmc_events[i].event_code ==
              event->event_code &&
          wfm_demod->last_rds_state.tmc_events[i].supplementary_code ==
              event->supplementary_code) {
        is_dup = true;
        break;
      }
    }
    if (is_dup)
      continue;

    if (event->supplementary_code > 0) {
      log_info("%s TMC: Location: %u | Event: %u %s | Supplemental: %u %s "
               "| Extent: %d | Dir: %d | Div: %d | Dur: %d",
               current->is_rbds ? "RBDS" : "RDS", event->location_id,
               event->event_code, event->event_description,
               event->supplementary_code,
               rds_get_tmc_supplementary_description(event->supplementary_code),
               event->extent, event->direction, event->diversion_advised,
               event->duration);
    } else {
      log_info("%s TMC: Location: %u | Event: %u %s | Extent: %d | Dir: %d "
               "| Div: %d | Dur: %d",
               current->is_rbds ? "RBDS" : "RDS", event->location_id,
               event->event_code, event->event_description, event->extent,
               event->direction, event->diversion_advised, event->duration);
    }
  }

  for (int e = 0; e < current->tdc_event_count; e++) {
    const RdsTdcEvent *event = &current->tdc_events[e];
    if (event->data_length == 4) {
      log_info("%s TDC (5A): Channel=%u | Hex=%02X %02X %02X %02X",
               current->is_rbds ? "RBDS" : "RDS", event->channel,
               event->data[0], event->data[1], event->data[2], event->data[3]);
    } else {
      log_info("%s TDC (5B): Channel=%u | Hex=%02X %02X",
               current->is_rbds ? "RBDS" : "RDS", event->channel,
               event->data[0], event->data[1]);
    }
  }

  for (int e = 0; e < current->iha_event_count; e++) {
    const RdsIhaEvent *event = &current->iha_events[e];
    if (event->data_length == 4) {
      log_info("%s IHA (6A): Addr=%u | Hex=%02X %02X %02X %02X",
               current->is_rbds ? "RBDS" : "RDS", event->address,
               event->data[0], event->data[1], event->data[2], event->data[3]);
    } else {
      log_info("%s IHA (6B): Addr=%u | Hex=%02X %02X",
               current->is_rbds ? "RBDS" : "RDS", event->address,
               event->data[0], event->data[1]);
    }
  }

  for (int i = 0; i < RDS_MAX_EON_NETWORKS; i++) {
    if (current->eon_networks[i].is_valid &&
        current->eon_networks[i].has_data) {
      bool changed = false;
      const RdsEonNetwork *cur_net = &current->eon_networks[i];
      const RdsEonNetwork *last_net = &wfm_demod->last_rds_state.eon_networks[i];

      if (!last_net->is_valid)
        changed = true;
      else if (cur_net->pi != last_net->pi)
        changed = true;
      else if (strcmp(cur_net->ps, last_net->ps) != 0)
        changed = true;
      else if (cur_net->tp != last_net->tp)
        changed = true;
      else if (cur_net->ta != last_net->ta)
        changed = true;
      else if (cur_net->pty != last_net->pty)
        changed = true;
      else if (cur_net->mapped_freq_khz != last_net->mapped_freq_khz)
        changed = true;
      else if (cur_net->alt_freq_count != last_net->alt_freq_count)
        changed = true;
      else {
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
      if (current->eon_networks[i].mapped_freq_khz > 0) {
        snprintf(af_buffer, sizeof(af_buffer), " | AF=%.1f",
                 current->eon_networks[i].mapped_freq_khz / 1000.0);
      } else if (current->eon_networks[i].alt_freq_count > 0) {
        int offset = snprintf(af_buffer, sizeof(af_buffer), " | AF=");
        for (int f = 0; f < current->eon_networks[i].alt_freq_count &&
                        (size_t)offset < sizeof(af_buffer) - 10;
             f++) {
          offset += snprintf(
              af_buffer + offset, sizeof(af_buffer) - offset, "%.1f%s",
              current->eon_networks[i].alt_freqs[f] / 1000.0,
              (f < current->eon_networks[i].alt_freq_count - 1) ? ", " : "");
        }
      }

      char eon_ps_buffer[9];
      strncpy(eon_ps_buffer, current->eon_networks[i].ps, 8);
      eon_ps_buffer[8] = '\0';
      size_t eon_ps_length = strlen(eon_ps_buffer);
      while (eon_ps_length > 0 && (eon_ps_buffer[eon_ps_length - 1] == ' ' ||
                                   eon_ps_buffer[eon_ps_length - 1] == '\r')) {
        eon_ps_buffer[eon_ps_length - 1] = '\0';
        eon_ps_length--;
      }

      log_info("%s EON: Network PI=0x%04X | PS: %s | TP=%d | TA=%d | PTY=%u%s",
               current->is_rbds ? "RBDS" : "RDS", current->eon_networks[i].pi,
               eon_ps_buffer, current->eon_networks[i].tp,
               current->eon_networks[i].ta, current->eon_networks[i].pty,
               af_buffer);
    }
  }

  // Snapshot before clearing so the next pass can skip repeated TMC events
  wfm_demod->last_rds_state = *current;
  rds_clear_events(wfm_demod->rds_decoder);
}

// Nothing but the PI can be read from stations this weak, so only that is shown.
static void log_deep_pi_search(const RdsState *current) {
  if (current->valid)
    log_rds_pi(current);
  log_info("%s PI search: %d, copies: %d, confidence: %.0f%%",
           current->is_rbds ? "RBDS" : "RDS", current->pi_decodes + 1,
           current->pi_copies, 100 * current->pi_confidence);
}

static void demod_bpsk_rds(WfmContext *wfm_demod, unsigned int num_frames) {
  rds_process_mpx(wfm_demod->rds_decoder, wfm_demod->mpx_buffer, num_frames);
  wfm_demod->rds_display_counter += num_frames;
  const RdsState *rds_state = rds_get_state(wfm_demod->rds_decoder);
  if (wfm_demod->rds_display_counter < wfm_demod->rds_display_threshold)
    return;
  if (s_wfm_config.rds_deep_pi) {
    wfm_demod->rds_display_counter = 0;
    log_deep_pi_search(rds_state);
  } else if (rds_state->valid) {
    wfm_demod->rds_display_counter = 0;
    log_rds_data(wfm_demod, rds_state);
  }
}

static void demod_dsb_stereo(WfmContext *wfm_demod, unsigned int num_frames) {
  for (unsigned int i = 0; i < num_frames; i++) {
    float insample = wfm_demod->mpx_buffer[i] * WFM_MPX_SCALING_FACTOR;
    liquid_float_complex pilot_mix_down;
    nco_crcf_mix_down(wfm_demod->nco_pilot_approx, insample + 0.0f * I,
                      &pilot_mix_down);
    firfilt_crcf_push(wfm_demod->fir_pilot, pilot_mix_down);
    liquid_float_complex fir_out;
    firfilt_crcf_execute(wfm_demod->fir_pilot, &fir_out);
    wfm_demod->accum_pilot_mag_sum += cabsf(fir_out);
    liquid_float_complex pilot;
    nco_crcf_mix_up(wfm_demod->nco_pilot_approx, fir_out, &pilot);
    nco_crcf_step(wfm_demod->nco_pilot_approx);
    float pilot_phase = nco_crcf_get_phase(wfm_demod->nco_pilot_exact);
    nco_crcf_set_phase(wfm_demod->nco_stereo_subcarrier, 2.0f * pilot_phase);
    liquid_float_complex pll_val;
    nco_crcf_cexpf(wfm_demod->nco_pilot_exact, &pll_val);
    float phase_error = cargf(pilot * conjf(pll_val));
    nco_crcf_pll_step(wfm_demod->nco_pilot_exact, phase_error);
    if ((wfm_demod->pilot_stats_counter++ & 3U) == 0U) {
      wfm_demod->accum_pilot_err_sq_sum += (phase_error * phase_error);
      wfm_demod->accum_pilot_count++;
      running_average_push(&wfm_demod->pilotnoise, phase_error * phase_error);
    }
    nco_crcf_step(wfm_demod->nco_pilot_exact);
    float stereogain;
    if (wfm_demod->stereo_mode == WFM_STEREO_FORCE_MONO) {
      stereogain = 0.0f;
    } else if (wfm_demod->stereo_mode == WFM_STEREO_FORCE_STEREO) {
      stereogain = 1.0f;
    } else {
      float sep =
          WFM_STEREO_SEPARATION - running_average_get(&wfm_demod->pilotnoise);
      stereogain = fmaxf(0.0f, fminf(1.0f, sep));
    }
    wfm_demod->accum_stereo_pct_sum += (stereogain * 100.0f);
    firfilt_rrrf_push(wfm_demod->fir_sum, insample);
    liquid_float_complex sc_mix;
    nco_crcf_mix_down(wfm_demod->nco_stereo_subcarrier, insample + 0.0f * I,
                      &sc_mix);
    firfilt_rrrf_push(wfm_demod->fir_diff, cimagf(sc_mix));
    float sum, diff;
    firfilt_rrrf_execute(wfm_demod->fir_sum, &sum);
    firfilt_rrrf_execute(wfm_demod->fir_diff, &diff);
    diff = 2.0f * diff * stereogain;
    float left = (sum + diff) * wfm_demod->gain;
    float right = (sum - diff) * wfm_demod->gain;
    deemphasis_execute(&wfm_demod->deemphasis, left, right, &left, &right);
    wfm_demod->audio_out_l[i] = left;
    wfm_demod->audio_out_r[i] = right;
  }
}

// The RDS part of the status line, empty when RDS is disabled
static void describe_rds_status(const RdsDecoder *rds_decoder, char *text,
                                size_t text_size) {
  const char *rds_std =
      (s_wfm_config.rds_standard == RDS_STANDARD_RBDS) ? "RBDS" : "RDS";
  if (!rds_decoder)
    text[0] = '\0';
  else if (s_wfm_config.rds_deep_pi)
    snprintf(text, text_size, " | %s: Deep PI search", rds_std);
  else if (rds_is_synchronized(rds_decoder))
    snprintf(text, text_size, " | %s BER: %.1f%%", rds_std,
             rds_get_block_error_rate(rds_decoder));
  else
    snprintf(text, text_size, " | %s BER: no-sync", rds_std);
}

// The reduction of a station is what its HD adds to the power of the channel
static void log_hd_canceller_stats(WfmContext *wfm_demod) {
  static const char *const neighbor_names[HD_NEIGHBOR_COUNT] = {
      [HD_NEIGHBOR_BELOW] = "lower adjacent",
      [HD_NEIGHBOR_ABOVE] = "upper adjacent"};
  HdCanceller *hd_canceller = wfm_demod->hd_canceller;
  double output_power =
      hd_canceller->hd_output_power / (double)hd_canceller->hd_output_samples;
  for (int k = 0; k < HD_NEIGHBOR_COUNT; k++) {
    const HdSideband *hd_sideband = &hd_canceller->hd_sidebands[k];
    if (hd_sideband->hd_is_locked != wfm_demod->hd_was_locked[k])
      log_info("HD Canceller: %s (%s)",
               hd_sideband->hd_is_locked ? "Synchronized"
                                         : "Lost synchronization",
               neighbor_names[k]);
    wfm_demod->hd_was_locked[k] = hd_sideband->hd_is_locked;
    if (!hd_sideband->hd_is_locked || hd_sideband->hd_signal_power <= 0.0)
      continue;
    double removed_power = hd_sideband->hd_removed_power /
                           (double)hd_sideband->hd_removed_samples;
    log_info("HD Canceller: MER: %.1f dB | Reduction: %.1f dB (%s)",
             10.0 * log10(hd_sideband->hd_signal_power /
                          hd_sideband->hd_noise_power),
             10.0 * log10(1.0 + removed_power / output_power),
             neighbor_names[k]);
  }
  hd_reset_statistics(hd_canceller);
}

static void log_reception_stats(WfmContext *wfm_demod) {
  double avg_power =
      wfm_demod->accum_mag_sq_sum / (double)wfm_demod->stat_counter;
  float dbfs = utility_calculate_dbfs((float)avg_power);

  double mean_mag = wfm_demod->accum_mag_sum / (double)wfm_demod->stat_counter;
  float snr_db = utility_calculate_envelope_snr_db(avg_power, mean_mag);
  float avg_pilot_mse = (wfm_demod->accum_pilot_count > 0)
                            ? (float)(wfm_demod->accum_pilot_err_sq_sum /
                                      (double)wfm_demod->accum_pilot_count)
                            : 0.0f;
  float raw_pilot_err = sqrtf(avg_pilot_mse) * 100.0f;
  float pilot_pct = fminf(raw_pilot_err, 100.0f);
  double avg_pilot =
      wfm_demod->accum_pilot_mag_sum / (double)wfm_demod->stat_counter;
  bool is_mono_station = (avg_pilot < 0.001) || (raw_pilot_err > 100.0f);
  float avg_stereo_pct = (float)(wfm_demod->accum_stereo_pct_sum /
                                 (double)wfm_demod->stat_counter);
  if (avg_stereo_pct > 1.0f)
    is_mono_station = false;

  char rds_status[48];
  describe_rds_status(wfm_demod->rds_decoder, rds_status, sizeof(rds_status));

  if (is_mono_station || wfm_demod->stereo_mode == WFM_STEREO_FORCE_MONO) {
    log_info("dBFS: %.1f | SNR: %.1f dB | Stereo: Mono%s", dbfs, snr_db,
             rds_status);
  } else {
    log_info("dBFS: %.1f | SNR: %.1f dB | Stereo: %.1f%% | Pilot Err: %.1f%%%s",
             dbfs, snr_db, avg_stereo_pct, pilot_pct, rds_status);
  }
  wfm_demod->stat_counter = 0;
  wfm_demod->accum_mag_sum = 0.0;
  wfm_demod->accum_mag_sq_sum = 0.0;
  wfm_demod->accum_pilot_mag_sum = 0.0;
  wfm_demod->accum_stereo_pct_sum = 0.0;
  wfm_demod->accum_pilot_err_sq_sum = 0.0;
  wfm_demod->accum_pilot_count = 0;
}

static void resample_and_write_stereo(WfmContext *wfm_demod,
                                      unsigned int num_frames,
                                      ProcessChainMode mode) {
  unsigned int num_resampled;
  msresamp_rrrf_execute(wfm_demod->resamp_out_l, wfm_demod->audio_out_l,
                        num_frames, wfm_demod->audio_out_l, &num_resampled);
  msresamp_rrrf_execute(wfm_demod->resamp_out_r, wfm_demod->audio_out_r,
                        num_frames, wfm_demod->audio_out_r, &num_resampled);
  interleave_f32_to_s16(wfm_demod->audio_out_l, wfm_demod->audio_out_r,
                        wfm_demod->interleaved_pcm, num_resampled);
  audio_output_write(wfm_demod->audio_out, wfm_demod->interleaved_pcm,
                     num_resampled * 2 * sizeof(int16_t), mode);
}

static size_t output_wfm_write_chunk(ModuleContext *context, const void *buffer,
                                     size_t input_bytes) {
  AppContext *app = context->app;
  WfmContext *wfm_demod = (WfmContext *)app->module.output_private_data;


  if (input_bytes == 0)
    return 0;

  unsigned int num_frames =
      input_bytes / app->module.output_bytes_per_iq_sample;

  // 1. Wideband FM discriminator -> composite MPX baseband
  const ComplexFloat *channel_iq = (const ComplexFloat *)buffer;
  if (wfm_demod->hd_canceller) {
    num_frames = (unsigned int)hd_canceller_execute(
        wfm_demod->hd_canceller, channel_iq, wfm_demod->hd_cancelled_iq,
        num_frames);
    channel_iq = wfm_demod->hd_cancelled_iq;
    if (num_frames == 0)
      return input_bytes;
  }
  demod_fm_to_mpx(wfm_demod, channel_iq, num_frames);

  // 2. 57 kHz BPSK demodulation & RDS metadata
  if (wfm_demod->rds_decoder) {
    demod_bpsk_rds(wfm_demod, num_frames);
  }

  // 3. 38 kHz DSB-SC stereo demodulation, matrixing, and de-emphasis
  demod_dsb_stereo(wfm_demod, num_frames);

  // 4. Periodic signal and reception statistics
  if (wfm_demod->stat_counter >= wfm_demod->stat_rate_threshold) {
    log_reception_stats(wfm_demod);
    if (wfm_demod->hd_canceller)
      log_hd_canceller_stats(wfm_demod);
  }

  // 5. Resample stereo L/R to 48 kHz and write to audio buffer
  resample_and_write_stereo(wfm_demod, num_frames, app->process_chain_mode);
  return input_bytes;
}

static void output_wfm_cleanup(ModuleContext *context) {
  AppContext *app = context->app;
  if (!app->module.output_private_data)
    return;
  WfmContext *wfm_demod = (WfmContext *)app->module.output_private_data;

  audio_output_destroy(wfm_demod->audio_out);

  hd_canceller_destroy(wfm_demod->hd_canceller);
  wfm_demod->hd_canceller = NULL;
  if (wfm_demod->fm_demod)
    freqdem_destroy(wfm_demod->fm_demod);
  if (wfm_demod->nco_pilot_approx)
    nco_crcf_destroy(wfm_demod->nco_pilot_approx);
  if (wfm_demod->nco_pilot_exact)
    nco_crcf_destroy(wfm_demod->nco_pilot_exact);
  if (wfm_demod->nco_stereo_subcarrier)
    nco_crcf_destroy(wfm_demod->nco_stereo_subcarrier);
  if (wfm_demod->fir_pilot)
    firfilt_crcf_destroy(wfm_demod->fir_pilot);
  if (wfm_demod->fir_sum)
    firfilt_rrrf_destroy(wfm_demod->fir_sum);
  if (wfm_demod->fir_diff)
    firfilt_rrrf_destroy(wfm_demod->fir_diff);
  deemphasis_destroy(&wfm_demod->deemphasis);
  if (wfm_demod->resamp_out_l)
    msresamp_rrrf_destroy(wfm_demod->resamp_out_l);
  if (wfm_demod->resamp_out_r)
    msresamp_rrrf_destroy(wfm_demod->resamp_out_r);

  if (wfm_demod->rds_decoder) {
    rds_decoder_destroy(wfm_demod->rds_decoder);
    wfm_demod->rds_decoder = NULL;
  }
}

static void output_wfm_get_summary_info(const ModuleContext *context,
                                        SummaryInfo *info) {
  (void)context;
  utility_add_summary_item(info, "Output Type", "WFM Stereo Audio");
  utility_add_summary_item(info, "Audio Sample Rate", "%d Hz",
                           AUDIO_SAMPLE_RATE);
  utility_add_summary_item(info, "De-emphasis", "%.0f us",
                           s_wfm_config.deemph_us);

  const char *mode = "Adaptive";
  if (s_wfm_config.stereo_mode == WFM_STEREO_FORCE_MONO)
    mode = "Forced Mono";
  else if (s_wfm_config.stereo_mode == WFM_STEREO_FORCE_STEREO)
    mode = "Forced Stereo";
  utility_add_summary_item(info, "Stereo Mode", "%s", mode);
}

// clang-format off
static const struct argparse_option output_wfm_cli_options[] = {
    OPT_GROUP("WFM Output (wfm)"),
    OPT_FLOAT(
        0, "wfm-de-emphasis-time", &s_wfm_config.deemph_us,
        "Set FM de-emphasis time constant in microseconds (default: 75.0).",
        NULL, 0, 0),
    OPT_FLOAT(0, "wfm-gain", &s_wfm_config.gain_val,
              "Set audio output gain (linear).", NULL, 0, 0),
    OPT_BOOLEAN(0, "wfm-force-stereo", &s_wfm_config.force_stereo,
                "Force stereo decoding regardless of signal quality.", NULL, 0,
                0),
    OPT_BOOLEAN(0, "wfm-force-mono", &s_wfm_config.force_mono,
                "Force mono output.", NULL, 0, 0),
    OPT_BOOLEAN(0, "wfm-raw-mpx-stdout", &s_wfm_config.raw_mpx_stdout,
                "Pipe raw MPX data (S16 Mono) to stdout while playing audio.",
                NULL, 0, 0),
    OPT_BOOLEAN(0, "wfm-no-rds", &s_wfm_config.rds_disable,
                "Disable RDS decoding (Enabled by default).", NULL, 0, 0),
    OPT_BOOLEAN(0, "wfm-rds", &s_wfm_config.use_world_rds,
                "Use World RDS standard (Default is US RBDS).", NULL, 0, 0),
    OPT_BOOLEAN(0, "wfm-rds-deep-pi", &s_wfm_config.rds_deep_pi,
                "Search for the PI code of very weak stations, over minutes. "
                "Shows no other RDS data.",
                NULL, 0, 0),
    OPT_BOOLEAN(0, "wfm-cancel-hd", &s_wfm_config.cancel_hd,
                "Remove the HD Radio sidebands of stations 200 kHz away.", NULL,
                0, 0),

};
// clang-format on

static const struct argparse_option *output_wfm_get_cli_options(int *count) {
  *count = sizeof(output_wfm_cli_options) / sizeof(output_wfm_cli_options[0]);
  return output_wfm_cli_options;
}

static void output_wfm_get_pipeline_requirements(const struct AppConfig *config,
                                                 double *rate,
                                                 SampleFormat *format,
                                                 float *gain,
                                                 struct OutputAgcConfig *agc) {
  *rate = config->baseband_sample_rate.rate_hz;
  *format = config->baseband_sample_format.format;
  *gain = config->dsp.baseband_gain;
  *agc = config->dsp.baseband_agc;
}

static OutputModuleInterface s_output_wfm_api = {
    .get_pipeline_requirements = output_wfm_get_pipeline_requirements,
    .initialize = output_wfm_initialize,
    .write_chunk = output_wfm_write_chunk,
    .reset = output_wfm_reset,
    .flush = output_wfm_flush,
    .cleanup = output_wfm_cleanup,
    .get_summary_info = output_wfm_get_summary_info,
    .validate_options = output_wfm_validate_options,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "wfm",
      .type = MODULE_TYPE_OUTPUT,
      .payload = PAYLOAD_AUDIO,
      .api = (void *)&s_output_wfm_api,
      .set_default_config = NULL,
      .get_cli_options = output_wfm_get_cli_options,
      .requires_input_path = false,
      .requires_output_path = false,
      .module_defines_format = true,
  };
  module_registry_add(&m);
}
