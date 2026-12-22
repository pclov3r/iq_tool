/**
 * @file atsc_filter.h
 * @brief The adaptive filter that both equalizer passes use.
 *
 * Feed-forward taps work on the complex samples and produce a real output;
 * feedback taps cancel echoes using symbol decisions: those of earlier symbols
 * and, in the second pass, of later ones too.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef ATSC_FILTER_H
#define ATSC_FILTER_H

#include "atsc_internal.h"
#include <string.h>

enum { ADAPT_BLOCK = 4 }; // symbols per tap update

// Least lengths in symbols; training adds taps where echoes need them.
enum { FORWARD_TAPS = 96, PAST_TAPS = 192 };

// As wide as the CPU's registers: wider vectors compile, but to slow code. Taps
// come in multiples of the width.
#ifdef __AVX__
enum { VECTOR_FLOATS = 8 };
#else
enum { VECTOR_FLOATS = 4 };
#endif
_Static_assert(TAPS_MULTIPLE % VECTOR_FLOATS == 0,
               "taps must fill whole vectors");
typedef float Vector __attribute__((vector_size(VECTOR_FLOATS * sizeof(float)),
                                    aligned(4), may_alias));
#define LOAD_VECTOR(p) (*(const Vector *)(p))

// Four accumulators keep the dot product from waiting on the latency of each
// addition.
static inline float dot_product(const float *left, const float *right,
                                int count) {
  Vector sum0 = {0}, sum1 = {0}, sum2 = {0}, sum3 = {0};
  int k = 0;
  for (; k + 4 * VECTOR_FLOATS <= count; k += 4 * VECTOR_FLOATS) {
    sum0 += LOAD_VECTOR(left + k) * LOAD_VECTOR(right + k);
    sum1 += LOAD_VECTOR(left + k + VECTOR_FLOATS) *
            LOAD_VECTOR(right + k + VECTOR_FLOATS);
    sum2 += LOAD_VECTOR(left + k + 2 * VECTOR_FLOATS) *
            LOAD_VECTOR(right + k + 2 * VECTOR_FLOATS);
    sum3 += LOAD_VECTOR(left + k + 3 * VECTOR_FLOATS) *
            LOAD_VECTOR(right + k + 3 * VECTOR_FLOATS);
  }
  for (; k + VECTOR_FLOATS <= count; k += VECTOR_FLOATS)
    sum0 += LOAD_VECTOR(left + k) * LOAD_VECTOR(right + k);
  sum0 += sum1 + sum2 + sum3;
  float sum = 0;
  for (int i = 0; i < VECTOR_FLOATS; i++)
    sum += sum0[i];
  for (; k < count; k++)
    sum += left[k] * right[k];
  return sum;
}

// taps[k] += sum over j of gradient[j] * samples[j + k]: ADAPT_BLOCK LMS
// updates in one pass.
static inline void add_gradient(float *taps, const float gradient[ADAPT_BLOCK],
                                const float *samples, int count) {
  for (int k = 0; k < count; k += VECTOR_FLOATS)
    *(Vector *)(taps + k) += gradient[0] * LOAD_VECTOR(samples + k) +
                             gradient[1] * LOAD_VECTOR(samples + k + 1) +
                             gradient[2] * LOAD_VECTOR(samples + k + 2) +
                             gradient[3] * LOAD_VECTOR(samples + k + 3);
}

// Around symbol n, tap k applies to sample n - lookback + k (forward), to
// decision n - past_taps + k (earlier symbols) or n + 1 + k (later symbols).
// All taps are in one block, in the order i, q, earlier, later.
typedef struct {
  int forward_taps, lookback, past_taps, future_taps;
  float *taps;
  float step;
  float *before, *change; // see atsc_filter_tune()
} AtscFilter;

bool atsc_filter_init(AtscFilter *filter, int future);
void atsc_filter_free(AtscFilter *filter);
// Take over newly trained taps; any the source lacks start at zero.
void atsc_filter_load(AtscFilter *filter, const float *taps, int count);
// Adjust the step to how fast the channel is changing; call once a segment.
void atsc_filter_tune(AtscFilter *filter);
static inline int filter_length(const AtscFilter *filter) {
  return 2 * filter->forward_taps + filter->past_taps + filter->future_taps;
}

typedef struct {
  const float *i, *q, *decided;
} FilterInput; // pointers to symbol n

// The segments that a filter works on: the current one starts at HISTORY, with
// earlier samples before it and the next segment after it.
enum { HISTORY = 1024, WINDOW = HISTORY + 2 * SEGMENT_SYMBOLS };
typedef struct {
  float i[WINDOW], q[WINDOW], decided[WINDOW];
} SymbolWindow;

// Move on by a segment, making room at the end for the next one.
static inline void window_shift(float buffer[WINDOW]) {
  memmove(buffer, buffer + SEGMENT_SYMBOLS,
          (WINDOW - SEGMENT_SYMBOLS) * sizeof(float));
}
static inline void window_append(float buffer[WINDOW],
                                 const float segment[SEGMENT_SYMBOLS]) {
  window_shift(buffer);
  memcpy(buffer + WINDOW - SEGMENT_SYMBOLS, segment,
         SEGMENT_SYMBOLS * sizeof(float));
}
static inline FilterInput window_at(const SymbolWindow *window, int position) {
  return (FilterInput){window->i + position, window->q + position,
                       window->decided + position};
}

// Working memory for training. It is part of the receiver, so that nothing has
// to be allocated while receiving.
enum {
  MOST_TAPS = 960, // 2 forward + past; more is too slow for real time
  MOST_EQUATIONS = MOST_TAPS - PAST_TAPS
};
typedef struct {
  _Alignas(64) float matrix[MOST_EQUATIONS * MOST_EQUATIONS];
  _Alignas(64) float values[MOST_EQUATIONS];
  _Alignas(64) float taps[MOST_TAPS];
} TrainingMemory;

// Measures the channel in a field sync and sets the filter's length and taps
// accordingly. `sync` points to its first symbol, with the known symbols as the
// decisions.
bool atsc_channel_train(AtscFilter *filter, FilterInput sync,
                        TrainingMemory *memory);

static inline float filter_output(const AtscFilter *filter, FilterInput input) {
  const float *past = filter->taps + 2 * filter->forward_taps;
  return dot_product(filter->taps, input.i - filter->lookback,
                     filter->forward_taps) +
         dot_product(filter->taps + filter->forward_taps,
                     input.q - filter->lookback, filter->forward_taps) +
         dot_product(past, input.decided - filter->past_taps,
                     filter->past_taps) +
         dot_product(past + filter->past_taps, input.decided + 1,
                     filter->future_taps);
}

// LMS over ADAPT_BLOCK symbols from the input on, given step * error of each.
static inline void filter_adapt(const AtscFilter *filter, FilterInput input,
                                const float gradient[ADAPT_BLOCK]) {
  float *past = filter->taps + 2 * filter->forward_taps;
  add_gradient(filter->taps, gradient, input.i - filter->lookback,
               filter->forward_taps);
  add_gradient(filter->taps + filter->forward_taps, gradient,
               input.q - filter->lookback, filter->forward_taps);
  add_gradient(past, gradient, input.decided - filter->past_taps,
               filter->past_taps);
  add_gradient(past + filter->past_taps, gradient, input.decided + 1,
               filter->future_taps);
}

#endif
