/**
 * @file atsc_trellis.c
 * @brief Trellis (Viterbi) decoder.
 *
 * Unlike the one inside the equalizer, which has to answer at once, this one
 * looks at everything that follows a symbol before deciding, and can be told
 * bits that are already known.
 *
 * A symbol carries three bits, level = 2 * (4 Z2 + 2 Z1 + Z0) - 7. Z1 is the
 * low bit of the dibit, and Z0 the low bit of the coder's state, which then
 * moves to (Z0 << 1) | (Z1 ^ state >> 1). Z2 is the high bit, precoded: that
 * bit says whether Z2 differs from the coder's previous one.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_internal.h"
#include <math.h>
#include <string.h>

// The coders are independent, so the compiler can vectorize over them.
#define EACH_CODER for (int coder = 0; coder < TRELLIS_CODERS; coder++)

static inline float smaller(float a, float b) { return a < b ? a : b; }

// Each pair of levels that share Z1 Z0 = z lies 4 either side of this.
static inline float centre(int z) { return (float)(2 * z - 3); }

// Best path into every state, for all symbols of the window.
static void find_paths(TrellisWork *work, float metric[4][TRELLIS_CODERS]) {
  memset(metric, 0, 4 * sizeof metric[0]);
  for (int symbol = 0; symbol < TRELLIS_WINDOW; symbol++) {
    float cost[4][TRELLIS_CODERS], next[4][TRELLIS_CODERS];
    for (int branch = 0; branch < 4; branch++)
      EACH_CODER {
        float distance =
            fabsf(work->soft[symbol][coder] - centre(branch)) - 4.0f;
        cost[branch][coder] =
            distance * distance + work->bias[symbol][branch >> 1][coder];
      }
    for (int state = 0; state < 4; state++) {
      // Reached from state z0 with this Z1, or from z0 + 2 with the other.
      int z0 = state >> 1, z1 = state & 1;
      EACH_CODER {
        float cost_a = metric[z0][coder] + cost[2 * z1 + z0][coder];
        float cost_b = metric[z0 + 2][coder] + cost[2 * (z1 ^ 1) + z0][coder];
        work->came_from[symbol][state][coder] = cost_b < cost_a;
        next[state][coder] = smaller(cost_a, cost_b);
      }
    }
    EACH_CODER {
      float least = smaller(smaller(next[0][coder], next[1][coder]),
                            smaller(next[2][coder], next[3][coder]));
      metric[0][coder] = next[0][coder] - least;
      metric[1][coder] = next[1][coder] - least;
      metric[2][coder] = next[2][coder] - least;
      metric[3][coder] = next[3][coder] - least;
    }
  }
}

void atsc_trellis_decode(TrellisWork *work) {
  float metric[4][TRELLIS_CODERS];
  find_paths(work, metric);

  EACH_CODER {
    int state = 0;
    for (int candidate = 1; candidate < 4; candidate++)
      if (metric[candidate][coder] < metric[state][coder])
        state = candidate;
    unsigned later_z2 = 0, later_z1 = 0; // of the symbol after this one
    for (int symbol = TRELLIS_WINDOW - 1; symbol >= TRELLIS_WARMUP - 1;
         symbol--) {
      int from = work->came_from[symbol][state][coder];
      int z0 = state >> 1, z1 = (state & 1) ^ from;
      unsigned z2 = work->soft[symbol][coder] > centre(2 * z1 + z0);
      int dibit = symbol + 1 - TRELLIS_WARMUP;
      if (dibit < TRELLIS_PERIOD)
        work->dibits[dibit][coder] = (uint8_t)((z2 ^ later_z2) << 1 | later_z1);
      if (dibit > 0 && dibit <= TRELLIS_PERIOD)
        work->levels[dibit - 1][coder] =
            symbol_level(4 * z2 + 2 * (unsigned)z1 + (unsigned)z0);
      later_z2 = z2;
      later_z1 = (unsigned)z1;
      state = z0 + 2 * from;
    }
  }
}

// Both are off by less than 0.01, which is plenty here. Not every C library has
// exp() and log() for vectors, and one by one they are too slow.
static inline float rough_exp(float x) { // x <= 0
  float value = 1.0f + x / 256.0f;       // to the power of 256
  value = value > 0.0f ? value : 0.0f;
  for (int k = 0; k < 8; k++)
    value *= value;
  return value;
}
static inline float rough_log(float x) {
  int32_t bits;
  memcpy(&bits, &x, sizeof bits);
  float exponent = (float)((bits >> 23) - 128);
  bits = (bits & 0x7fffff) | 0x3f800000;
  float mantissa; // 1 to 2
  memcpy(&mantissa, &bits, sizeof mantissa);
  return 0.6931f *
         (exponent + (2.0247f - 0.3448f * mantissa) * mantissa - 0.6749f);
}

static inline int8_t to_weight(float one, float zero) {
  float value =
      WEIGHT_SCALE * (rough_log(one + 1e-20f) - rough_log(zero + 1e-20f));
  return (int8_t)(value > 127.0f ? 127.0f : value < -127.0f ? -127.0f : value);
}

// How likely each level is, next to the likeliest one.
static void compare_levels(TrellisWork *work, float noise) {
  const float per_noise = -0.5f / noise;
  for (int symbol = 0; symbol < TRELLIS_WINDOW; symbol++) {
    float(*likely)[4][TRELLIS_CODERS] = work->likely[symbol];
    float most[TRELLIS_CODERS];
    EACH_CODER most[coder] = -INFINITY;
    for (int z2 = 0; z2 < 2; z2++)
      for (int z = 0; z < 4; z++)
        EACH_CODER {
          float off =
              work->soft[symbol][coder] - centre(z) - (z2 ? 4.0f : -4.0f);
          float value = off * off * per_noise;
          likely[z2][z][coder] = value;
          most[coder] = value > most[coder] ? value : most[coder];
        }
    for (int z2 = 0; z2 < 2; z2++)
      for (int z = 0; z < 4; z++)
        EACH_CODER likely[z2][z][coder] =
            rough_exp(likely[z2][z][coder] - most[coder]);
  }
}

static inline void divide_by_sum(float values[][TRELLIS_CODERS], int count) {
  float sum[TRELLIS_CODERS] = {0};
  for (int k = 0; k < count; k++)
    EACH_CODER sum[coder] += values[k][coder];
  for (int k = 0; k < count; k++)
    EACH_CODER values[k][coder] /= sum[coder];
}

// How likely each bit is a 1, given everything before and after it: the sum
// over all paths through the trellis instead of just the best ones, as at a low
// SNR many are about as good.
void atsc_trellis_weigh(TrellisWork *work, float noise) {
  compare_levels(work, noise);

  for (int z2 = 0; z2 < 2; z2++)
    for (int state = 0; state < 4; state++)
      EACH_CODER work->before[0][z2][state][coder] = 1.0f;
  for (int symbol = 0; symbol < TRELLIS_WINDOW; symbol++) {
    float(*before)[4][TRELLIS_CODERS] = work->before[symbol];
    float(*next)[4][TRELLIS_CODERS] = work->before[symbol + 1];
    float(*likely)[4][TRELLIS_CODERS] = work->likely[symbol];
    for (int state = 0; state < 4; state++) {
      int z0 = state >> 1, z1 = state & 1;
      EACH_CODER {
        float from_a = before[0][z0][coder] + before[1][z0][coder];
        float from_b = before[0][z0 + 2][coder] + before[1][z0 + 2][coder];
        next[0][state][coder] = from_a * likely[0][2 * z1 + z0][coder] +
                                from_b * likely[0][2 * (z1 ^ 1) + z0][coder];
        next[1][state][coder] = from_a * likely[1][2 * z1 + z0][coder] +
                                from_b * likely[1][2 * (z1 ^ 1) + z0][coder];
      }
    }
    divide_by_sum(next[0], 8);
  }

  float after[4][TRELLIS_CODERS]; // of what follows, given each state
  for (int state = 0; state < 4; state++)
    EACH_CODER after[state][coder] = 1.0f;
  for (int symbol = TRELLIS_WINDOW - 1; symbol >= TRELLIS_WARMUP; symbol--) {
    float(*before)[4][TRELLIS_CODERS] = work->before[symbol];
    float(*likely)[4][TRELLIS_CODERS] = work->likely[symbol];
    float earlier[4][TRELLIS_CODERS] = {0};
    float low[2][TRELLIS_CODERS] = {0}, high[2][TRELLIS_CODERS] = {0};
    for (int from = 0; from < 4; from++)
      for (int z1 = 0; z1 < 2; z1++) {
        int z0 = from & 1, to = z0 << 1 | (z1 ^ from >> 1);
        EACH_CODER {
          float with_0 = likely[0][2 * z1 + z0][coder] * after[to][coder];
          float with_1 = likely[1][2 * z1 + z0][coder] * after[to][coder];
          float after_0 = before[0][from][coder],
                after_1 = before[1][from][coder];
          earlier[from][coder] += with_0 + with_1;
          low[z1][coder] += (after_0 + after_1) * (with_0 + with_1);
          // The high bit says whether Z2 changed.
          high[0][coder] += after_0 * with_0 + after_1 * with_1;
          high[1][coder] += after_0 * with_1 + after_1 * with_0;
        }
      }
    divide_by_sum(earlier, 4);
    memcpy(after, earlier, sizeof after);
    int dibit = symbol - TRELLIS_WARMUP;
    if (dibit < TRELLIS_PERIOD)
      EACH_CODER {
        work->weights[dibit][0][coder] =
            to_weight(low[1][coder], low[0][coder]);
        work->weights[dibit][1][coder] =
            to_weight(high[1][coder], high[0][coder]);
      }
  }
}
