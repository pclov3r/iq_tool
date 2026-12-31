/**
 * @file atsc_filter.h
 * @brief The adaptive filter that all equalizer passes use, and its inner
 * loops.
 *
 * Feed-forward taps work on the complex samples and produce a real output;
 * feedback taps cancel echoes using symbol decisions: those of earlier symbols
 * and, in the second and third pass, of later ones too.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef ATSC_FILTER_H
#define ATSC_FILTER_H

#include "atsc_internal.h"
#include <string.h>

enum { ADAPT_BLOCK = 8 }; // symbols per tap update

// Least lengths in symbols; training adds taps where echoes need them, up to
// MAX_TAPS for the feedback.
enum { FORWARD_TAPS = 96, PAST_TAPS = 192, MAX_TAPS = 512, TAPS_MULTIPLE = 8 };
static inline int round_up_taps(int taps) {
  return (taps + TAPS_MULTIPLE - 1) / TAPS_MULTIPLE * TAPS_MULTIPLE;
}

// As wide as the CPU's registers: wider vectors compile, but to slow code.
#ifdef __AVX__
enum { VECTOR_FLOATS = 8 };
#else
enum { VECTOR_FLOATS = 4 };
#endif
typedef float Vector __attribute__((vector_size(VECTOR_FLOATS * sizeof(float)),
                                    aligned(4), may_alias));
#define LOAD_VECTOR(p) (*(const Vector *)(p))

// Four accumulators keep the dot product from waiting on the latency of each
// addition. GCC uses only one for a plain loop, which is slower.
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

// The two inner loops for a whole block. Doing its symbols side by side loads
// each tap once instead of ADAPT_BLOCK times. The compiler vectorizes both
// well, but only if the symbols are written out and the arrays can't overlap.
_Static_assert(ADAPT_BLOCK == 8, "the loops below are written out for 8");

// sums[j] += dot product of the taps and samples[j ...]
static inline void add_products(float sums[restrict ADAPT_BLOCK],
                                const float *restrict taps,
                                const float *restrict samples, int count) {
  float sum0 = 0, sum1 = 0, sum2 = 0, sum3 = 0, sum4 = 0, sum5 = 0, sum6 = 0,
        sum7 = 0;
  for (int k = 0; k < count; k++) {
    sum0 += taps[k] * samples[k];
    sum1 += taps[k] * samples[k + 1];
    sum2 += taps[k] * samples[k + 2];
    sum3 += taps[k] * samples[k + 3];
    sum4 += taps[k] * samples[k + 4];
    sum5 += taps[k] * samples[k + 5];
    sum6 += taps[k] * samples[k + 6];
    sum7 += taps[k] * samples[k + 7];
  }
  sums[0] += sum0;
  sums[1] += sum1;
  sums[2] += sum2;
  sums[3] += sum3;
  sums[4] += sum4;
  sums[5] += sum5;
  sums[6] += sum6;
  sums[7] += sum7;
}

// taps[k] += sum over j of gradient[j] * samples[j + k]
static inline void add_gradient(float *restrict taps,
                                const float gradient[restrict ADAPT_BLOCK],
                                const float *restrict samples, int count) {
  for (int k = 0; k < count; k++)
    taps[k] += gradient[0] * samples[k] + gradient[1] * samples[k + 1] +
               gradient[2] * samples[k + 2] + gradient[3] * samples[k + 3] +
               gradient[4] * samples[k + 4] + gradient[5] * samples[k + 5] +
               gradient[6] * samples[k + 6] + gradient[7] * samples[k + 7];
}

// Around symbol n, tap k applies to sample n - main_tap + k (forward), to
// decision n - past_taps + k (earlier symbols) or n + 1 + k (later symbols).
// All taps are in one block, in the order i, q, earlier, later.
typedef struct {
  int forward_taps, main_tap, past_taps, future_taps;
  float *taps;
  float step_size;
  float *last_taps, *last_change; // see atsc_filter_adapt_step_size()
} AtscFilter;

bool atsc_filter_init(AtscFilter *filter, int future);
void atsc_filter_free(AtscFilter *filter);
// Take over newly trained taps; any the source lacks start at zero.
void atsc_filter_load(AtscFilter *filter, const float *taps, int count);
// Adjust the step to how fast the channel is changing; call once a segment.
void atsc_filter_adapt_step_size(AtscFilter *filter);
static inline int filter_length(const AtscFilter *filter) {
  return 2 * filter->forward_taps + filter->past_taps + filter->future_taps;
}

typedef struct {
  const float *i, *q, *decisions;
} FilterInput; // pointers to symbol n

// The segments that a filter works on: the current one starts at HISTORY, with
// earlier samples before it and the next segment after it.
enum { HISTORY = 1024, WINDOW = HISTORY + 2 * SEGMENT_SYMBOLS };
typedef struct {
  float i[WINDOW], q[WINDOW], decisions[WINDOW];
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
                       window->decisions + position};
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

enum {
  // Delays measured, in symbols from the main path (15 and 48 us)
  MAX_PRE_ECHO = 160,
  MAX_POST_ECHO = 512,
  DELAYS = MAX_PRE_ECHO + MAX_POST_ECHO
};
// The impulse response of the channel
typedef struct {
  bool valid;                 // it holds an estimate
  float i[DELAYS], q[DELAYS]; // the main path is at MAX_PRE_ECHO
  float noise;                // power in each of i and q
} Channel;

// Measures the channel in a field sync and sets the filter's length and taps
// accordingly. `sync` points to its first symbol, with the known symbols as the
// decisions. `estimate` is that of the last time, if there is one, and is
// brought up to date. Returns false and leaves the filter alone if it fails.
bool atsc_channel_train(AtscFilter *filter, FilterInput sync, Channel *estimate,
                        TrainingMemory *memory);

// The same from the average of so many field syncs, for a signal so weak that
// feedback would do harm: it is left out. Returns false and leaves the filter
// alone if the signal is not that weak.
bool atsc_channel_train_weak(AtscFilter *filter, FilterInput sync, float syncs,
                             Channel *estimate, TrainingMemory *memory);

// Forward part of ADAPT_BLOCK outputs from the input on.
static inline void filter_forward(const AtscFilter *filter, FilterInput input,
                                  float sums[ADAPT_BLOCK]) {
  add_products(sums, filter->taps, input.i - filter->main_tap,
               filter->forward_taps);
  add_products(sums, filter->taps + filter->forward_taps,
               input.q - filter->main_tap, filter->forward_taps);
}

// ADAPT_BLOCK outputs from the input on. Decisions that are not known yet have
// to be 0.
static inline void filter_outputs(const AtscFilter *filter, FilterInput input,
                                  float outputs[ADAPT_BLOCK]) {
  const float *past = filter->taps + 2 * filter->forward_taps;
  memset(outputs, 0, ADAPT_BLOCK * sizeof *outputs);
  filter_forward(filter, input, outputs);
  add_products(outputs, past, input.decisions - filter->past_taps,
               filter->past_taps);
  add_products(outputs, past + filter->past_taps, input.decisions + 1,
               filter->future_taps);
}

static inline float filter_output(const AtscFilter *filter, FilterInput input) {
  const float *past = filter->taps + 2 * filter->forward_taps;
  return dot_product(filter->taps, input.i - filter->main_tap,
                     filter->forward_taps) +
         dot_product(filter->taps + filter->forward_taps,
                     input.q - filter->main_tap, filter->forward_taps) +
         dot_product(past, input.decisions - filter->past_taps,
                     filter->past_taps) +
         dot_product(past + filter->past_taps, input.decisions + 1,
                     filter->future_taps);
}

// LMS over ADAPT_BLOCK symbols from the input on, given step * error of each.
static inline void filter_adapt(const AtscFilter *filter, FilterInput input,
                                const float gradient[ADAPT_BLOCK]) {
  float *past = filter->taps + 2 * filter->forward_taps;
  add_gradient(filter->taps, gradient, input.i - filter->main_tap,
               filter->forward_taps);
  add_gradient(filter->taps + filter->forward_taps, gradient,
               input.q - filter->main_tap, filter->forward_taps);
  add_gradient(past, gradient, input.decisions - filter->past_taps,
               filter->past_taps);
  add_gradient(past + filter->past_taps, gradient, input.decisions + 1,
               filter->future_taps);
}

#endif
