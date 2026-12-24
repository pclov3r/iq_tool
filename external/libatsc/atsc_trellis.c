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

static inline int8_t to_weight(float value) {
  value *= 2.0f; // two neighbouring levels differ by up to 48
  return (int8_t)(value > 127.0f ? 127.0f : value < -127.0f ? -127.0f : value);
}

// For every bit, the best path through a 1 against the best through a 0.
void atsc_trellis_weigh(TrellisWork *work) {
  memset(work->metric[0], 0, sizeof work->metric[0]);
  for (int symbol = 0; symbol < TRELLIS_WINDOW; symbol++)
    for (int state = 0; state < 4; state++) {
      int z0 = state >> 1, z1 = state & 1;
      EACH_CODER {
        float received = work->soft[symbol][coder];
        float distance_a = fabsf(received - centre(2 * z1 + z0)) - 4.0f;
        float distance_b = fabsf(received - centre(2 * (z1 ^ 1) + z0)) - 4.0f;
        work->metric[symbol + 1][state][coder] = smaller(
            work->metric[symbol][z0][coder] + distance_a * distance_a,
            work->metric[symbol][z0 + 2][coder] + distance_b * distance_b);
      }
    }

  float after[4][TRELLIS_CODERS] = {0}; // best path from each state to the end
  float later_z2[TRELLIS_CODERS] = {0}, later_z1[TRELLIS_CODERS] = {0};
  for (int symbol = TRELLIS_WINDOW - 1; symbol >= TRELLIS_WARMUP - 1;
       symbol--) {
    float before[4][TRELLIS_CODERS], z1_cost[2][TRELLIS_CODERS],
        z2_cost[2][TRELLIS_CODERS];
    for (int bit = 0; bit < 2; bit++)
      EACH_CODER z1_cost[bit][coder] = z2_cost[bit][coder] = 1e9f;
    for (int from = 0; from < 4; from++)
      for (int z1 = 0; z1 < 2; z1++) {
        int z0 = from & 1, to = z0 << 1 | (z1 ^ from >> 1);
        EACH_CODER {
          float off = work->soft[symbol][coder] - centre(2 * z1 + z0);
          float low = (off + 4.0f) * (off + 4.0f) + after[to][coder];
          float high = (off - 4.0f) * (off - 4.0f) + after[to][coder];
          float least = smaller(low, high),
                so_far = work->metric[symbol][from][coder];
          before[from][coder] =
              z1 ? smaller(before[from][coder], least) : least;
          z1_cost[z1][coder] = smaller(z1_cost[z1][coder], so_far + least);
          z2_cost[0][coder] = smaller(z2_cost[0][coder], so_far + low);
          z2_cost[1][coder] = smaller(z2_cost[1][coder], so_far + high);
        }
      }
    memcpy(after, before, sizeof after);

    int dibit = symbol + 1 - TRELLIS_WARMUP;
    EACH_CODER {
      float z1_weight = z1_cost[0][coder] - z1_cost[1][coder];
      float z2_weight = z2_cost[0][coder] - z2_cost[1][coder];
      if (dibit < TRELLIS_PERIOD) {
        // The high bit says whether Z2 changed.
        float less = smaller(fabsf(z2_weight), fabsf(later_z2[coder]));
        work->weights[dibit][0][coder] = to_weight(later_z1[coder]);
        work->weights[dibit][1][coder] =
            to_weight((z2_weight > 0) == (later_z2[coder] > 0) ? -less : less);
      }
      later_z1[coder] = z1_weight;
      later_z2[coder] = z2_weight;
    }
  }
}
