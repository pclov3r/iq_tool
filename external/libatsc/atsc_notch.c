/**
 * @file atsc_notch.c
 * @brief Finds narrow interference, such as harmonics of the SDR's own clock,
 * and removes it.
 *
 * TV data is spread evenly over the channel, so apart from the pilot a lasting
 * narrow peak in its spectrum is not part of it. Each one is followed and
 * subtracted, which removes a strip about 60 Hz wide: nothing of a 6 MHz
 * signal, where even a few kHz would hurt. This is done on the input, as it is
 * there that interference made by the SDR has a steady frequency.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_internal.h"
#include <liquid.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
  MAX_SPURS = 4,
  BLOCK = 1024, // samples handled at a time; divides IQ_BLOCK

  // Detection
  FFT_SIZE = 8192,
  AVERAGES = 64,
  SPACING = 4 * FFT_SIZE, // samples from one transform to the next
  NEIGHBOURS = 32,        // bins on each side to compare a peak with

  // Measuring the exact frequency, then keeping it
  MEASURE_BLOCKS = 1024,
  TRACK_BLOCKS = 512
};
#define PEAK_RATIO 4.0f // over the median; weaker ones do no harm
#define EDGE_HZ 2.8e6   // the next channel's pilot is not far beyond
#define PILOT_GUARD_HZ 20e3
#define NOTCH_HALF_WIDTH_HZ 30.0

typedef struct {
  double frequency;                 // radians per sample
  float nco_i[BLOCK], nco_q[BLOCK]; // one block of it, unit size
  float complex rotation, phase;    // per block; at the start of the next one
  float complex level, last_level;
  int measured, count; // blocks: before and after removal started
  float complex correlations[MEASURE_BLOCKS];
} Spur;

struct AtscNotch {
  double sample_rate;
  float tracking_rate; // of the level, per block
  Spur spurs[MAX_SPURS];
  int spur_count;

  fftplan fft, fine_fft;
  float complex fft_in[FFT_SIZE], fft_out[FFT_SIZE];
  float complex fine_in[MEASURE_BLOCKS], fine_out[MEASURE_BLOCKS];
  float window[FFT_SIZE], power[FFT_SIZE];
  int position, averaged;
};

AtscNotch *atsc_notch_create(double sample_rate) {
  AtscNotch *notch = calloc(1, sizeof *notch);
  if (!notch)
    return NULL;
  notch->sample_rate = sample_rate;
  notch->tracking_rate =
      (float)(2 * M_PI * NOTCH_HALF_WIDTH_HZ * BLOCK / sample_rate);
  notch->fft = fft_create_plan(FFT_SIZE, notch->fft_in, notch->fft_out,
                               LIQUID_FFT_FORWARD, 0);
  notch->fine_fft = fft_create_plan(MEASURE_BLOCKS, notch->fine_in,
                                    notch->fine_out, LIQUID_FFT_FORWARD, 0);
  for (int n = 0; n < FFT_SIZE; n++)
    notch->window[n] =
        0.5f - 0.5f * cosf(2 * (float)M_PI * (float)n / FFT_SIZE);
  return notch;
}

void atsc_notch_destroy(AtscNotch *notch) {
  if (!notch)
    return;
  fft_destroy_plan(notch->fft);
  fft_destroy_plan(notch->fine_fft);
  free(notch);
}

void atsc_notch_reset(AtscNotch *notch) {
  notch->spur_count = notch->position = notch->averaged = 0;
  memset(notch->power, 0, sizeof notch->power);
}

// --- Removal ---

static void set_frequency(Spur *spur, double frequency) {
  spur->frequency = frequency;
  for (int n = 0; n < BLOCK; n++) {
    spur->nco_i[n] = (float)cos(frequency * n);
    spur->nco_q[n] = (float)sin(frequency * n);
  }
  spur->rotation = (float complex)cexp(I * frequency * BLOCK);
}

// The detector knows the frequency to about 1 kHz; find the rest from how the
// spur turns from block to block.
static void measure_frequency(AtscNotch *notch, Spur *spur) {
  for (int n = 0; n < MEASURE_BLOCKS; n++)
    notch->fine_in[n] =
        spur->correlations[n] * notch->window[n * (FFT_SIZE / MEASURE_BLOCKS)];
  fft_execute(notch->fine_fft);
  int peak_bin = 0;
  for (int candidate = 1; candidate < MEASURE_BLOCKS; candidate++)
    if (cabsf(notch->fine_out[candidate]) > cabsf(notch->fine_out[peak_bin]))
      peak_bin = candidate;
  float left =
      cabsf(notch->fine_out[(peak_bin + MEASURE_BLOCKS - 1) % MEASURE_BLOCKS]);
  float right = cabsf(notch->fine_out[(peak_bin + 1) % MEASURE_BLOCKS]);
  float middle = cabsf(notch->fine_out[peak_bin]);
  float bin = (float)peak_bin +
              0.5f * (right - left) / (2 * middle - left - right + 1e-20f);
  if (peak_bin > MEASURE_BLOCKS / 2)
    bin -= MEASURE_BLOCKS;
  set_frequency(spur,
                spur->frequency + 2 * M_PI * bin / MEASURE_BLOCKS / BLOCK);
}

// Returns false once the spur is gone.
static bool cancel_spur(AtscNotch *notch, Spur *spur, float *i, float *q) {
  float real = 0, imaginary = 0;
  for (int n = 0; n < BLOCK; n++) {
    real += i[n] * spur->nco_i[n] + q[n] * spur->nco_q[n];
    imaginary += q[n] * spur->nco_i[n] - i[n] * spur->nco_q[n];
  }
  float complex correlation =
      (real + I * imaginary) / BLOCK * conjf(spur->phase);
  float complex phase = spur->phase;
  spur->phase *= spur->rotation;
  spur->phase /= cabsf(spur->phase);

  if (spur->measured < MEASURE_BLOCKS) {
    spur->correlations[spur->measured++] = correlation;
    if (spur->measured == MEASURE_BLOCKS)
      measure_frequency(notch, spur);
    return true;
  }

  spur->count++;
  spur->level += fmaxf(notch->tracking_rate, 1.0f / (float)spur->count) *
                 (correlation - spur->level);
  float spur_i = crealf(spur->level * phase),
        spur_q = cimagf(spur->level * phase);
  float power = 0;
  for (int n = 0; n < BLOCK; n++) {
    power += i[n] * i[n] + q[n] * q[n];
    i[n] -= spur_i * spur->nco_i[n] - spur_q * spur->nco_q[n];
    q[n] -= spur_i * spur->nco_q[n] + spur_q * spur->nco_i[n];
  }
  if (spur->count % TRACK_BLOCKS)
    return true;

  // If the level keeps turning, the frequency is off by that much.
  if (spur->count > TRACK_BLOCKS)
    set_frequency(spur, spur->frequency +
                            0.5 * cargf(spur->level * conjf(spur->last_level)) /
                                TRACK_BLOCKS / BLOCK);
  spur->last_level = spur->level;
  // Data alone would give a level of about half the tracking rate, of its
  // share.
  float level = crealf(spur->level * conjf(spur->level));
  return level > 2.0f * notch->tracking_rate * power / BLOCK / BLOCK;
}

// --- Detection ---

static int compare_float(const void *left, const void *right) {
  float first = *(const float *)left, second = *(const float *)right;
  return (first > second) - (first < second);
}

float atsc_median(float *values, int count) {
  qsort(values, (size_t)count, sizeof *values, compare_float);
  return values[count / 2];
}

static float noise_floor_at(const float *power, int bin) {
  float near[2 * NEIGHBOURS];
  int count = 0;
  for (int distance = 2; distance <= NEIGHBOURS; distance++) {
    near[count++] = power[(bin + distance) % FFT_SIZE];
    near[count++] = power[(bin - distance + FFT_SIZE) % FFT_SIZE];
  }
  return atsc_median(near, count);
}

static void find_spurs(AtscNotch *notch, double pilot_hz) {
  const float *power = notch->power;
  const double bin_hz = notch->sample_rate / FFT_SIZE;
  const int edge = (int)(EDGE_HZ / bin_hz);
  while (notch->spur_count < MAX_SPURS) {
    int peak_bin = 0;
    bool found = false;
    float peak_ratio = PEAK_RATIO;
    for (int bin = -edge; bin <= edge; bin++) {
      int index = (bin + FFT_SIZE) % FFT_SIZE;
      if (power[index] < power[(index + 1) % FFT_SIZE] ||
          power[index] < power[(index + FFT_SIZE - 1) % FFT_SIZE] ||
          fabs(bin * bin_hz - pilot_hz) < PILOT_GUARD_HZ)
        continue;
      bool tracked = false;
      for (int other = 0; other < notch->spur_count; other++)
        tracked |= fabs(notch->spurs[other].frequency * FFT_SIZE / (2 * M_PI) -
                        bin) < 3;
      if (tracked || power[index] < peak_ratio * noise_floor_at(power, index))
        continue;
      peak_ratio = power[index] / (noise_floor_at(power, index) + 1e-30f);
      peak_bin = bin;
      found = true;
    }
    if (!found)
      return;
    Spur *spur = &notch->spurs[notch->spur_count++];
    memset(spur, 0, sizeof *spur);
    spur->phase = 1;
    set_frequency(spur, 2 * M_PI * peak_bin / FFT_SIZE);
  }
}

static void update_spectrum(AtscNotch *notch, const float *i, const float *q,
                            double pilot_hz) {
  if (notch->position < FFT_SIZE)
    for (int n = 0; n < BLOCK; n++)
      notch->fft_in[notch->position + n] =
          notch->window[notch->position + n] * (i[n] + I * q[n]);
  notch->position += BLOCK;
  if (notch->position == FFT_SIZE) {
    fft_execute(notch->fft);
    for (int bin = 0; bin < FFT_SIZE; bin++)
      notch->power[bin] +=
          crealf(notch->fft_out[bin] * conjf(notch->fft_out[bin]));
    if (++notch->averaged == AVERAGES) {
      find_spurs(notch, pilot_hz);
      notch->averaged = 0;
      memset(notch->power, 0, sizeof notch->power);
    }
  }
  if (notch->position == SPACING)
    notch->position = 0;
}

void atsc_notch_run(AtscNotch *notch, float complex *iq, int count,
                    double pilot_hz) {
  float i[BLOCK], q[BLOCK];
  for (; count >= BLOCK; count -= BLOCK, iq += BLOCK) {
    for (int n = 0; n < BLOCK; n++) {
      i[n] = crealf(iq[n]);
      q[n] = cimagf(iq[n]);
    }
    for (int index = 0; index < notch->spur_count; index++)
      if (!cancel_spur(notch, &notch->spurs[index], i, q))
        notch->spurs[index--] = notch->spurs[--notch->spur_count];
    update_spectrum(notch, i, q, pilot_hz);
    if (notch->spur_count > 0)
      for (int n = 0; n < BLOCK; n++)
        iq[n] = i[n] + I * q[n];
  }
}
