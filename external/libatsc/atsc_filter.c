/**
 * @file atsc_filter.c
 * @brief Setting up the adaptive filter and adjusting its step.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_filter.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

// Per segment. Trends below STILL_TREND count as jitter.
#define TUNE_RATE 0.05f
#define STILL_TREND 0.05f
// A smaller MAX_STEP helps a little where echoes hold still, but then those
// that change at more than about 20 Hz are lost.
#define MAX_STEP 1.5e-5f
#define MIN_STEP (MAX_STEP * 0.1f)

bool atsc_filter_init(AtscFilter *filter, int future) {
  *filter = (AtscFilter){.forward_taps = FORWARD_TAPS,
                         .lookback = FORWARD_TAPS / 4,
                         .past_taps = PAST_TAPS,
                         .future_taps = future,
                         .step = MAX_STEP};
  size_t length = (size_t)(3 * MAX_TAPS + future); // training may add taps
  filter->taps = calloc(3 * length, sizeof(float));
  filter->before = filter->taps + length;
  filter->change = filter->before + length;
  return filter->taps;
}

void atsc_filter_free(AtscFilter *filter) { free(filter->taps); }

void atsc_filter_load(AtscFilter *filter, const float *taps, int count) {
  size_t length = (size_t)filter_length(filter);
  memmove(filter->taps, taps, (size_t)count * sizeof(float));
  memset(filter->taps + count, 0, (length - (size_t)count) * sizeof(float));
  memcpy(filter->before, filter->taps, length * sizeof(float));
  memset(filter->change, 0, length * sizeof(float));
  filter->step = MAX_STEP;
}

// While the channel holds still the taps only jitter around their best values,
// and a smaller step means less jitter. While it moves they keep going the same
// way from one segment to the next, and need a larger step to keep up.
void atsc_filter_tune(AtscFilter *filter) {
  float same = 0, now = 0, last = 0;
  for (int tap = 0, length = filter_length(filter); tap < length; tap++) {
    float change = filter->taps[tap] - filter->before[tap];
    same += change * filter->change[tap];
    now += change * change;
    last += filter->change[tap] * filter->change[tap];
    filter->before[tap] = filter->taps[tap];
    filter->change[tap] = change;
  }
  float trend = same / (sqrtf(now * last) + 1e-20f); // -1 to 1
  filter->step *= expf(TUNE_RATE * (trend - STILL_TREND));
  filter->step = fminf(fmaxf(filter->step, MIN_STEP), MAX_STEP);
}
