/**
 * @file atsc_frontend.c
 * @brief Noise blanker, pilot acquisition, carrier PLL, matched filter, symbol
 * timing and segment sync.
 *
 *   IQ -> noise blanker -> NCO (pilot to DC)
 *      -> polyphase RRC filter, sampled once per symbol
 *      -> level control -> pilot removal -> segment sync
 *
 * The polyphase filter is matched filter, resampler and timing interpolator in
 * one, so any input rate wide enough for the channel works. One complex sample
 * per symbol keeps the whole 6 MHz channel, which lets the equalizer correct
 * timing phase as well as echoes.
 *
 * Channel selection, DC removal and tuning belong to iq_tool.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_filter.h"
#include <limits.h>
#include <liquid.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// Chunk and FFT sizes up to 20 MS/s. Each doubling of the rate beyond that
// doubles them, so that the loops and the pilot search always work on about the
// same length of time.
enum { BASE_CHUNK = 64, BASE_FFT_SIZE = 8192 };
#define BASE_MAX_RATE 20e6

enum {
  PHASES = 256, // timing resolution of the polyphase filter
  FFT_AVERAGES = 16,
  MAX_SYMBOLS = 256 // symbols one chunk can produce
};

#define NOISE_BLANKER_RATIO 12.0f // times the average power
#define PILOT_SEARCH_HZ 200e3
#define PILOT_MIN_RATIO 12.0f   // pilot bin over the median bin
#define PLL_BANDWIDTH_HZ 1500.0 // with a clean pilot
#define MIN_PLL_SPEED 0.1f      // of that, with a noisy one
#define PILOT_LOST_SEC 0.25
#define PILOT_LOST_QUALITY 0.12f // noise alone reaches half of it
#define LEVEL_CHUNKS 4096        // averaging time of the level control
#define PILOT_CHUNKS 1024        // ... and of the pilot lock detector

// d(early - late)/d(timing) of the +5 -5 -5 +5 segment sync, per symbol.
#define TIMING_SLOPE 26.7f
#define MIN_SYNC_SHARE 0.1f // of the usual level, on a very weak signal

// Correlation with the segment sync, over the rms of all positions
#define SYNC_ACQUIRE_RATIO 5.0f
#define SYNC_PULL_IN_RATIO 4.0f
#define SYNC_HOLD_RATIO 3.0f
// ... and of another path over the one tracked, to move there
#define PULL_IN_MULTIPATH_RATIO 1.2f // 1.6 dB
#define MULTIPATH_RATIO 1.3f         // 2.3 dB

// Segment sync is judged on averaged segments, every CHECK_SEGMENTS.
enum {
  CHECK_SEGMENTS = 8,
  SEARCH_SEGMENTS = 16,  // before the first decision
  PULL_IN_SEGMENTS = 96, // for the timing loop to settle
  FAILED_CHECKS = 16,    // in a row before giving up
  // A signal too weak for video gets longer, 0.5 s, as it may only have faded.
  WEAK_FAILED_CHECKS = 808,
  SEARCH_AVERAGE = 8,
  AVERAGE = 16,
  // If the search takes longer than usual, the signal is very weak.
  USUAL_SEARCH_SEGMENTS = 128,
  LONGEST_SEARCH_SEGMENTS = 768, // then start over, as the clocks drift apart
  WEAK_AVERAGE = 512,
  WEAK_TIMING_SEGMENTS = 64, // between corrections of the timing
  WEAK_PULL_IN_SEGMENTS = 40 * WEAK_TIMING_SEGMENTS
};

typedef enum { SYNC_SEARCH, SYNC_PULL_IN, SYNC_TRACK } SyncState;

struct AtscFrontEnd {
  AtscReceiver *receiver;
  int chunk; // input samples per PLL update; divides IQ_BLOCK

  // NCO
  double phase, frequency; // in radians, and radians per sample
  float *nco_i, *nco_q;    // its output for one chunk

  // polyphase filter: for each phase, `taps` coefficients for i, then for q
  int taps;
  float *coefficients;
  float *mixed_i, *mixed_q; // the last `taps` samples, then the chunk

  // pilot acquisition
  bool pilot_found;
  AtscNotch *notch;
  float complex *search_samples;
  int search_count, search_length, fft_size;
  float complex *fft_in, *fft_out;
  fftplan fft;
  float *spectrum; // and room for a sorted copy

  // carrier loop
  float phase_gain, frequency_gain;
  float pilot_i, pilot_power; // smoothed, for lock detection
  float pilot_quality;        // 1 if it is clean and in phase, 0 if it is gone
  int pilot_lost;

  // level and pilot removal
  float power, mean_i, mean_q;
  int64_t level_count;

  // time, in fields
  double fields_per_sample;
  double block_end;
  double time; // of the chunk being processed

  // symbol timing: next output instant, in input samples
  double next_symbol, nominal_step, clock_error;

  // segment sync
  SyncState sync_state;
  int segment_count, segment_position, symbols_to_skip, failed_checks;
  bool sync_faded;        // the symbol clock runs on at its last speed
  bool weak;              // average everything for longer
  float timing_error_sum; // in symbols, over `timing_error_count` segments
  int timing_error_count;
  bool restart;
  float segment_i[SEGMENT_SYMBOLS], segment_q[SEGMENT_SYMBOLS];
  float segment_mean[SEGMENT_SYMBOLS];
};

// --- Setup ---

// The time is in periods of ATSC_SYMBOL_RATE / 2.
static double root_raised_cosine(double time, double rolloff) {
  if (fabs(time) < 1e-9)
    return 1.0 - rolloff + 4.0 * rolloff / M_PI;
  double divisor = 1.0 - 16.0 * rolloff * rolloff * time * time;
  if (fabs(divisor) < 1e-9)
    return rolloff / sqrt(2.0) *
           ((1 + 2 / M_PI) * sin(M_PI / (4 * rolloff)) +
            (1 - 2 / M_PI) * cos(M_PI / (4 * rolloff)));
  return (sin(M_PI * time * (1 - rolloff)) +
          4 * rolloff * time * cos(M_PI * time * (1 + rolloff))) /
         (M_PI * time * divisor);
}

// RRC centred on the channel, i.e. PILOT_OFFSET above the pilot. Coefficients
// are in the order of the samples they apply to, oldest first.
static bool make_filter(AtscFrontEnd *front_end) {
  const double half_span = 8.0;
  double sample_rate = front_end->receiver->sample_rate;
  double samples_per_period = sample_rate / (ATSC_SYMBOL_RATE / 2);
  double span = 2 * half_span * samples_per_period; // input samples
  if (span > INT_MAX / (4 * PHASES))
    return false; // absurd sample rate
  int taps = front_end->taps = round_up_taps((int)ceil(span));
  int length = taps * PHASES;
  front_end->coefficients =
      malloc(2 * (size_t)length * sizeof *front_end->coefficients);
  if (!front_end->coefficients)
    return false;
  for (int n = 0; n < length; n++) {
    double time = (n - length / 2) / (double)PHASES; // input samples
    double window = liquid_kaiser((unsigned)n, (unsigned)length, 2.0f);
    double complex value =
        window * root_raised_cosine(time / samples_per_period, ATSC_ROLLOFF) /
        samples_per_period *
        cexp(I * 2 * M_PI * ATSC_PILOT_OFFSET / sample_rate * time);
    float *row = front_end->coefficients + n % PHASES * 2 * taps;
    int tap = taps - 1 - n / PHASES;
    row[tap] = (float)creal(value);
    row[taps + tap] = (float)cimag(value);
  }
  return true;
}

// --- Pilot acquisition ---

// Find the pilot in the averaged spectrum. Returns false if nothing stands out.
static bool find_pilot(AtscFrontEnd *front_end, double *error_hz) {
  const int size = front_end->fft_size;
  double bin_hz = front_end->receiver->sample_rate / size;
  int half = (int)(PILOT_SEARCH_HZ / bin_hz);
  int centre = (int)lround(-ATSC_PILOT_OFFSET / bin_hz);
  int width = 2 * half + 1;
  float *power = front_end->spectrum, *sorted = power + width;
  memset(power, 0, (size_t)width * sizeof *power);

  for (int average = 0; average < FFT_AVERAGES; average++) {
    for (int n = 0; n < size; n++)
      front_end->fft_in[n] =
          front_end->search_samples[average * size + n] *
          (0.5f - 0.5f * cosf(2 * (float)M_PI * (float)n / (float)size));
    fft_execute(front_end->fft);
    for (int bin = 0; bin < width; bin++) {
      float complex value =
          front_end->fft_out[(centre - half + bin + size) % size];
      power[bin] +=
          crealf(value) * crealf(value) + cimagf(value) * cimagf(value);
    }
  }

  int peak_bin = 1;
  for (int bin = 1; bin < width - 1; bin++)
    if (power[bin] > power[peak_bin])
      peak_bin = bin;
  memcpy(sorted, power, (size_t)width * sizeof *sorted);
  bool found = power[peak_bin] > PILOT_MIN_RATIO * atsc_median(sorted, width) &&
               power[peak_bin] > 0;
  if (found) {
    // Parabolic interpolation on log power.
    float left = logf(power[peak_bin - 1] + 1e-30f),
          middle = logf(power[peak_bin]),
          right = logf(power[peak_bin + 1] + 1e-30f);
    float curve = left - 2 * middle + right;
    double offset = curve < 0 ? 0.5 * (left - right) / curve : 0.0;
    *error_hz =
        (centre - half + peak_bin + offset) * bin_hz + ATSC_PILOT_OFFSET;
  }
  return found;
}

// --- Segment sync ---

static void lose_segment_sync(AtscFrontEnd *front_end) {
  front_end->sync_state = SYNC_SEARCH;
  front_end->segment_count = 0;
  front_end->failed_checks = 0;
  front_end->sync_faded = false;
  front_end->restart = true;
  memset(front_end->segment_mean, 0, sizeof front_end->segment_mean);
  front_end->clock_error = 0;
  atomic_store(&front_end->receiver->stats.segment_locked, false);
}

// Move the segment boundary forward by `shift` symbols.
static void shift_boundary(AtscFrontEnd *front_end, int shift) {
  float shifted[SEGMENT_SYMBOLS];
  for (int n = 0; n < SEGMENT_SYMBOLS; n++)
    shifted[n] = front_end->segment_mean[(n + shift) % SEGMENT_SYMBOLS];
  memcpy(front_end->segment_mean, shifted, sizeof shifted);
  front_end->symbols_to_skip = shift;
  front_end->segment_count = 0;
}

static float correlate_segment_sync(const float *mean, int n) {
  return mean[n] - mean[(n + 1) % SEGMENT_SYMBOLS] -
         mean[(n + 2) % SEGMENT_SYMBOLS] + mean[(n + 3) % SEGMENT_SYMBOLS];
}

// Correlates with the segment sync at every position. The offset of the peak is
// in symbols from the sync that is tracked.
static void locate_sync(const float *mean, float *peak, int *peak_offset,
                        float *tracked, float *rms) {
  float sum = 0;
  *tracked = correlate_segment_sync(mean, 0);
  *peak = *tracked;
  *peak_offset = 0;
  for (int n = 0; n < SEGMENT_SYMBOLS; n++) {
    float correlation = correlate_segment_sync(mean, n);
    if (correlation > *peak)
      *peak = correlation, *peak_offset = n;
    sum += correlation * correlation;
  }
  *rms = sqrtf(sum / SEGMENT_SYMBOLS);
}

static void set_weak_tracking(AtscFrontEnd *front_end, bool weak) {
  front_end->weak = weak;
  front_end->timing_error_sum = 0;
  front_end->timing_error_count = 0;
}

static void track_timing(AtscFrontEnd *front_end) {
  if (front_end->sync_faded)
    return;
  const float *sync = front_end->segment_i;
  front_end->timing_error_sum +=
      (sync[2] + sync[3] - sync[0] - sync[1]) / TIMING_SLOPE; // symbols
  front_end->timing_error_count++;
  if (front_end->weak && front_end->timing_error_count < WEAK_TIMING_SEGMENTS)
    return;
  float timing_error =
      front_end->timing_error_sum / (float)front_end->timing_error_count;
  if (front_end->weak) {
    // The noise takes up most of the level, so the sync is smaller than usual.
    float share = correlate_segment_sync(front_end->segment_mean, 0) /
                  (4 * ATSC_SYNC_LEVEL);
    timing_error /= fmaxf(share, MIN_SYNC_SHARE);
  }
  timing_error = fminf(fmaxf(timing_error, -0.5f), 0.5f);
  front_end->timing_error_sum = 0;
  front_end->timing_error_count = 0;

  bool pull_in = front_end->sync_state == SYNC_PULL_IN;
  double phase_gain = pull_in ? 0.12 : 0.02,
         frequency_gain = pull_in ? 4e-3 : 1e-4;
  if (front_end->weak) { // rarely, but by an average
    phase_gain = 0.15;
    frequency_gain = 6e-3 / WEAK_TIMING_SEGMENTS;
  }
  front_end->clock_error -= frequency_gain * timing_error / SEGMENT_SYMBOLS;
  front_end->clock_error = fmin(fmax(front_end->clock_error, -300e-6), 300e-6);
  front_end->next_symbol -= phase_gain * timing_error * front_end->nominal_step;
}

static void output_segment(AtscFrontEnd *front_end) {
  SymbolSegment *output = atsc_queue_begin_write(&front_end->receiver->symbols);
  output->restart = front_end->restart;
  output->time = front_end->time;
  memcpy(output->i, front_end->segment_i, sizeof output->i);
  memcpy(output->q, front_end->segment_q, sizeof output->q);
  atsc_queue_end_write(&front_end->receiver->symbols);
  front_end->restart = false;
}

static void finish_segment(AtscFrontEnd *front_end) {
  int average = front_end->weak ? WEAK_AVERAGE : AVERAGE; // in segments
  if (front_end->sync_state == SYNC_SEARCH) {
    // While the carrier still settles, only the latest. Then all from there on.
    int settled = front_end->segment_count - USUAL_SEARCH_SEGMENTS;
    average = settled < 0 ? SEARCH_AVERAGE : settled + 1;
  }
  const float rate = 1.0f / (float)average;
  for (int n = 0; n < SEGMENT_SYMBOLS; n++)
    front_end->segment_mean[n] +=
        rate * (front_end->segment_i[n] - front_end->segment_mean[n]);
  front_end->segment_count++;

  if (front_end->sync_state != SYNC_SEARCH)
    track_timing(front_end);

  if (front_end->sync_state == SYNC_TRACK)
    output_segment(front_end);

  if (front_end->segment_count % CHECK_SEGMENTS)
    return;
  float peak, tracked, rms;
  int peak_offset;
  locate_sync(front_end->segment_mean, &peak, &peak_offset, &tracked, &rms);

  switch (front_end->sync_state) {
  case SYNC_SEARCH:
    if (front_end->segment_count >= SEARCH_SEGMENTS &&
        peak > SYNC_ACQUIRE_RATIO * rms) {
      set_weak_tracking(front_end,
                        front_end->segment_count > USUAL_SEARCH_SEGMENTS);
      front_end->sync_state = SYNC_PULL_IN;
      shift_boundary(front_end, peak_offset);
    } else if (front_end->segment_count >= LONGEST_SEARCH_SEGMENTS) {
      front_end->segment_count = 0;
    }
    break;
  case SYNC_PULL_IN:
    if (peak < SYNC_PULL_IN_RATIO * rms) {
      lose_segment_sync(front_end);
    } else if (peak > PULL_IN_MULTIPATH_RATIO * tracked) {
      shift_boundary(front_end, peak_offset);
    } else if (front_end->segment_count >=
               (front_end->weak ? WEAK_PULL_IN_SEGMENTS : PULL_IN_SEGMENTS)) {
      front_end->sync_state = SYNC_TRACK;
      front_end->segment_count = 0;
      atomic_store(&front_end->receiver->stats.likely_weak, front_end->weak);
      atomic_store(&front_end->receiver->stats.segment_locked, true);
    }
    break;
  case SYNC_TRACK:
    atomic_store(&front_end->receiver->stats.clock_ppm,
                 (float)(-front_end->clock_error * 1e6));
    // Multipath: another copy of the signal is now stronger than the one
    // tracked, so that is a better place to be. But on a signal too weak for
    // video, the equalizer does as well without the move, and starting over
    // would only cost time.
    bool sync_detected = tracked > SYNC_HOLD_RATIO * rms;
    bool multipath_dominates = peak > MULTIPATH_RATIO * tracked;
    bool below_video_threshold =
        atomic_load(&front_end->receiver->stats.below_video_threshold);
    front_end->sync_faded = below_video_threshold && !sync_detected;
    if (sync_detected && (below_video_threshold || !multipath_dominates)) {
      front_end->failed_checks = 0;
    } else if (++front_end->failed_checks >=
               (below_video_threshold ? WEAK_FAILED_CHECKS : FAILED_CHECKS)) {
      lose_segment_sync(front_end);
    } else if (front_end->failed_checks >= FAILED_CHECKS) {
      set_weak_tracking(front_end, true); // it may still find the sync
    }
    break;
  }
}

// --- Per-chunk processing ---

static void restart_acquisition(AtscFrontEnd *front_end) {
  lose_segment_sync(front_end);
  front_end->pilot_found = false;
  front_end->search_count = 0;
  atsc_notch_reset(front_end->notch); // it sees no input during the search
}

// Mix the pilot to DC.
static void mix_chunk(AtscFrontEnd *front_end, const float complex *input) {
  const int chunk = front_end->chunk;
  float *restrict nco_i = front_end->nco_i;
  float *restrict nco_q = front_end->nco_q;
  float *restrict mixed_i = front_end->mixed_i + front_end->taps;
  float *restrict mixed_q = front_end->mixed_q + front_end->taps;
  // Each round turns the wave so far onwards, which doubles its length.
  nco_i[0] = (float)cos(front_end->phase);
  nco_q[0] = (float)-sin(front_end->phase);
  float complex rotation = (float complex)cexp(-I * front_end->frequency);
  for (int length = 1; length < chunk; length *= 2, rotation *= rotation) {
    float rotation_i = crealf(rotation), rotation_q = cimagf(rotation);
    for (int n = 0; n < length; n++) {
      nco_i[length + n] = nco_i[n] * rotation_i - nco_q[n] * rotation_q;
      nco_q[length + n] = nco_i[n] * rotation_q + nco_q[n] * rotation_i;
    }
  }
  const float *samples = (const float *)input;
  for (int n = 0; n < chunk; n++) {
    float i = samples[2 * n], q = samples[2 * n + 1];
    mixed_i[n] = i * nco_i[n] - q * nco_q[n];
    mixed_q[n] = i * nco_q[n] + q * nco_i[n];
  }
  front_end->phase =
      remainder(front_end->phase + front_end->frequency * chunk, 2 * M_PI);
}

// Filter, and sample once per symbol.
static int sample_symbols(AtscFrontEnd *front_end, const float complex *input,
                          float complex symbols[MAX_SYMBOLS]) {
  const int chunk = front_end->chunk, taps = front_end->taps;
  int count = 0;
  mix_chunk(front_end, input);
  double step = front_end->nominal_step * (1.0 + front_end->clock_error);
  double next = front_end->next_symbol;
  for (; next < chunk && count < MAX_SYMBOLS; next += step) {
    double instant = next > 0 ? next : 0;
    int newest = (int)instant;
    int phase = (int)((instant - newest) * PHASES);
    const float *for_i = front_end->coefficients + phase * 2 * taps,
                *for_q = for_i + taps;
    const float *i = front_end->mixed_i + newest + 1,
                *q = front_end->mixed_q + newest + 1;
    symbols[count++] =
        dot_product(for_i, i, taps) - dot_product(for_q, q, taps) +
        I * (dot_product(for_i, q, taps) + dot_product(for_q, i, taps));
  }
  front_end->next_symbol = next - chunk;
  memmove(front_end->mixed_i, front_end->mixed_i + chunk,
          (size_t)taps * sizeof(float));
  memmove(front_end->mixed_q, front_end->mixed_q + chunk,
          (size_t)taps * sizeof(float));
  return count;
}

// The pilot is the chunk mean; nearby data barely reaches Q.
static void track_carrier(AtscFrontEnd *front_end, float complex pilot) {
  float error = cargf(pilot);
  error = fminf(fmaxf(error, -1.0f), 1.0f);
  // The noisier the pilot, the slower the loop, or it would follow the noise.
  float speed =
      fmaxf(front_end->pilot_quality * front_end->pilot_quality, MIN_PLL_SPEED);
  front_end->phase += front_end->phase_gain * speed * error;
  front_end->frequency += front_end->frequency_gain * speed * speed * error /
                          (float)front_end->chunk;
}

// Track pilot and signal level, quickly at first, then slowly. Returns the gain
// that brings the data symbols to their nominal levels.
static float track_level(AtscFrontEnd *front_end, float complex pilot,
                         float power) {
  front_end->level_count++;
  float rate = fmaxf(1.0f / (float)front_end->level_count, 1.0f / LEVEL_CHUNKS);
  front_end->power += rate * (power - front_end->power);
  front_end->mean_i += rate * (crealf(pilot) - front_end->mean_i);
  front_end->mean_q += rate * (cimagf(pilot) - front_end->mean_q);
  float variance = front_end->power - front_end->mean_i * front_end->mean_i;
  return variance > 0 ? sqrtf(ATSC_DATA_POWER / variance) : 0.0f;
}

// False once the pilot has been out of phase lock for PILOT_LOST_SEC.
static bool pilot_present(AtscFrontEnd *front_end, float complex pilot) {
  float rate = 1.0f / PILOT_CHUNKS;
  front_end->pilot_i += rate * (crealf(pilot) - front_end->pilot_i);
  front_end->pilot_power +=
      rate * (crealf(pilot) * crealf(pilot) + cimagf(pilot) * cimagf(pilot) -
              front_end->pilot_power);
  if (front_end->level_count <= LEVEL_CHUNKS)
    return true;
  front_end->pilot_quality =
      front_end->pilot_power > 0
          ? fmaxf(front_end->pilot_i, 0) / sqrtf(front_end->pilot_power)
          : 0;
  bool lost = front_end->pilot_quality < PILOT_LOST_QUALITY;
  front_end->pilot_lost = lost ? front_end->pilot_lost + 1 : 0;
  return front_end->pilot_lost * (double)front_end->chunk <=
         PILOT_LOST_SEC * front_end->receiver->sample_rate;
}

// Returns false when the pilot has been lost.
static bool process_chunk(AtscFrontEnd *front_end, const float complex *input) {
  float complex symbols[MAX_SYMBOLS];
  int count = sample_symbols(front_end, input, symbols);
  if (count == 0)
    return true;

  float complex pilot = 0;
  float power = 0;
  for (int k = 0; k < count; k++) {
    pilot += symbols[k];
    power += crealf(symbols[k]) * crealf(symbols[k]);
  }
  pilot /= (float)count;
  power /= (float)count;

  track_carrier(front_end, pilot);
  float gain = track_level(front_end, pilot, power);
  if (!pilot_present(front_end, pilot))
    return false;

  for (int k = 0; k < count; k++) {
    if (front_end->symbols_to_skip > 0) {
      front_end->symbols_to_skip--;
      continue;
    }
    front_end->segment_i[front_end->segment_position] =
        gain * (crealf(symbols[k]) - front_end->mean_i);
    front_end->segment_q[front_end->segment_position] =
        gain * (cimagf(symbols[k]) - front_end->mean_q);
    if (++front_end->segment_position == SEGMENT_SYMBOLS) {
      front_end->segment_position = 0;
      finish_segment(front_end);
    }
  }
  return true;
}

static void start_tracking(AtscFrontEnd *front_end, double error_hz) {
  double sample_rate = front_end->receiver->sample_rate;
  front_end->phase = 0;
  front_end->frequency =
      2 * M_PI * (error_hz - ATSC_PILOT_OFFSET) / sample_rate;
  memset(front_end->mixed_i, 0, (size_t)front_end->taps * sizeof(float));
  memset(front_end->mixed_q, 0, (size_t)front_end->taps * sizeof(float));
  front_end->power = front_end->mean_i = front_end->mean_q = 0;
  front_end->pilot_i = front_end->pilot_power = 0;
  front_end->pilot_quality = 1; // until it is known
  front_end->level_count = 0;
  front_end->pilot_lost = 0;
  front_end->next_symbol = 0;
  front_end->segment_position = front_end->symbols_to_skip = 0;
  front_end->pilot_found = true;
}

static double pilot_hz(const AtscFrontEnd *front_end) {
  return front_end->frequency * front_end->receiver->sample_rate / (2 * M_PI);
}

static void process_samples(AtscFrontEnd *front_end, const float complex *input,
                            int count) {
  for (int start = 0; start + front_end->chunk <= count;
       start += front_end->chunk) {
    front_end->time =
        front_end->block_end - (count - start) * front_end->fields_per_sample;
    if (!process_chunk(front_end, input + start)) {
      restart_acquisition(front_end);
      return;
    }
  }
  atomic_store(&front_end->receiver->stats.carrier_hz,
               (float)(pilot_hz(front_end) + ATSC_PILOT_OFFSET));
}

static void acquire_pilot(AtscFrontEnd *front_end, const IqBlock *block) {
  memcpy(front_end->search_samples + front_end->search_count, block->iq,
         (size_t)block->count * sizeof *front_end->search_samples);
  front_end->search_count += block->count;
  if (front_end->search_count < front_end->search_length)
    return;

  double error_hz;
  int available = front_end->search_count;
  front_end->search_count = 0;
  if (find_pilot(front_end, &error_hz)) {
    start_tracking(front_end, error_hz);
    // Demodulate what was just searched.
    process_samples(front_end, front_end->search_samples, available);
  }
}

// The noise blanker. Arcing power lines and the like make thousands of pulses a
// second, each about as long as a symbol. They would make the decoder very sure
// of wrong bits, while silence tells it nothing.
static void blank_noise(float complex *samples, int count) {
  float power = 0;
  for (int n = 0; n < count; n++)
    power += crealf(samples[n] * conjf(samples[n]));
  const float limit = NOISE_BLANKER_RATIO * power / (float)count;
  bool after_pulse = false;
  for (int n = 0; n < count; n++) {
    bool is_pulse = crealf(samples[n] * conjf(samples[n])) > limit;
    if (is_pulse && n > 0)
      samples[n - 1] = 0;
    if (is_pulse || after_pulse)
      samples[n] = 0;
    after_pulse = is_pulse;
  }
}

// --- Lifecycle ---

AtscFrontEnd *atsc_frontend_create(AtscReceiver *receiver) {
  double sample_rate = receiver->sample_rate;
  AtscFrontEnd *front_end = calloc(1, sizeof *front_end);
  if (!front_end)
    return NULL;
  front_end->receiver = receiver;
  front_end->restart = true;
  front_end->nominal_step = sample_rate / ATSC_SYMBOL_RATE;
  front_end->fields_per_sample =
      ATSC_SYMBOL_RATE / SEGMENT_SYMBOLS / (FIELD_SEGMENTS + 1) / sample_rate;
  front_end->chunk = BASE_CHUNK;
  front_end->fft_size = BASE_FFT_SIZE;
  for (double rate = sample_rate;
       rate > BASE_MAX_RATE && front_end->chunk < IQ_BLOCK; rate /= 2) {
    front_end->chunk *= 2;
    front_end->fft_size *= 2;
  }
  front_end->search_length = front_end->fft_size * FFT_AVERAGES;
  size_t fft_size = (size_t)front_end->fft_size;
  if (!make_filter(front_end)) {
    atsc_frontend_destroy(front_end);
    return NULL;
  }
  size_t chunk = (size_t)front_end->chunk,
         room = (size_t)front_end->taps + chunk;
  front_end->nco_i = malloc(2 * chunk * sizeof(float));
  front_end->nco_q = front_end->nco_i + chunk;
  front_end->mixed_i = malloc(2 * room * sizeof(float));
  front_end->mixed_q = front_end->mixed_i + room;
  front_end->search_samples =
      malloc(((size_t)front_end->search_length + IQ_BLOCK) *
             sizeof *front_end->search_samples);
  front_end->fft_in = malloc(fft_size * sizeof *front_end->fft_in);
  front_end->fft_out = malloc(fft_size * sizeof *front_end->fft_out);
  front_end->spectrum = malloc(2 * fft_size * sizeof *front_end->spectrum);
  if (front_end->fft_in && front_end->fft_out)
    front_end->fft =
        fft_create_plan((unsigned)front_end->fft_size, front_end->fft_in,
                        front_end->fft_out, LIQUID_FFT_FORWARD, 0);
  front_end->notch = atsc_notch_create(sample_rate);
  if (!front_end->notch || !front_end->nco_i || !front_end->mixed_i ||
      !front_end->search_samples || !front_end->spectrum || !front_end->fft) {
    atsc_frontend_destroy(front_end);
    return NULL;
  }

  // Second-order loop, damping 0.707.
  double bandwidth = PLL_BANDWIDTH_HZ * front_end->chunk / sample_rate / 0.53;
  front_end->phase_gain = (float)(2 * 0.707 * bandwidth);
  front_end->frequency_gain = (float)(bandwidth * bandwidth);
  return front_end;
}

void atsc_frontend_destroy(AtscFrontEnd *front_end) {
  if (!front_end)
    return;
  if (front_end->fft)
    fft_destroy_plan(front_end->fft);
  atsc_notch_destroy(front_end->notch);
  free(front_end->spectrum);
  free(front_end->fft_in);
  free(front_end->fft_out);
  free(front_end->search_samples);
  free(front_end->mixed_i);
  free(front_end->nco_i);
  free(front_end->coefficients);
  free(front_end);
}

void *atsc_frontend_run(void *arg) {
  AtscReceiver *receiver = arg;
  AtscFrontEnd *front_end = receiver->front_end;
  IqBlock *block;
  while ((block = atsc_queue_begin_read(&receiver->iq))) {
    if (block->restart) {
      restart_acquisition(front_end);
      front_end->block_end += LONGEST_DROPOUT + 1;
    }
    front_end->block_end += block->count * front_end->fields_per_sample;
    blank_noise(block->iq, block->count);
    if (front_end->pilot_found) {
      atsc_notch_run(front_end->notch, block->iq, block->count,
                     pilot_hz(front_end));
      process_samples(front_end, block->iq, block->count);
    } else {
      acquire_pilot(front_end, block);
    }
    atsc_queue_end_read(&receiver->iq);
  }
  atsc_queue_close(&receiver->symbols);
  return NULL;
}
