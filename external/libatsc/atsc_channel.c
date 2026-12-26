/**
 * @file atsc_channel.c
 * @brief Equalizer training: measures the echoes in the field sync and
 * computes the taps that suit them.
 *
 * The field sync is too short to fit every tap of a long equalizer directly.
 * Echoes are few, though, so the channel itself can be measured well: each
 * round of a regularised least-squares fit trusts a delay only as far as the
 * round before found something there. The equalizer then follows from the
 * channel.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_filter.h"
#include <math.h>
#include <string.h>

enum {
  // Delays measured, in symbols from the main path (15 and 48 us)
  EARLIEST = 160,
  LATEST = 512,
  DELAYS = EARLIEST + LATEST,
  ROWS = SYNC_KNOWN / 8 * 8,
  ROUNDS = 3,

  // Undoing an early echo takes a series of taps, one echo delay apart.
  EARLY_REACH = 3,
  TAIL = 32 // feedback taps beyond the last echo
};
_Static_assert(SEGMENT_SYMBOLS * 2 >= SYNC_KNOWN + LATEST,
               "look-ahead too short");
_Static_assert(MOST_EQUATIONS >= (int)ROWS &&
                   MOST_EQUATIONS >= 2 * FORWARD_TAPS &&
                   MOST_TAPS >= 2 * FORWARD_TAPS + MAX_TAPS,
               "training memory too small");

// Powers relative to the main path
#define FIRST_FLOOR 3e-3f // sidelobes of the correlation
#define FLOOR 1e-4f
#define SYNC_ENERGY (ATSC_SYNC_LEVEL * ATSC_SYNC_LEVEL * SYNC_KNOWN)
#define ECHO_POWER 0.01f // echoes that the equalizer length allows for
// Of the signal in the output: with less, which is a MER of 9 dB, too many
// decisions are wrong for feedback.
#define FEEDBACK_SHARE 0.89f

typedef struct {
  float i[DELAYS], q[DELAYS]; // the main path is at EARLIEST
  float noise;                // power in each of i and q
} Channel;

// The received samples and known symbols, from the start of the field sync
typedef struct {
  const float *i, *q, *known;
} Training;

// --- Linear equations ---

// Cholesky decomposition of the lower triangle of a symmetric matrix, in
// place. The diagonal is left inverted.
static bool factor_matrix(float *matrix, int size) {
  for (int row = 0; row < size; row++)
    for (int column = 0; column <= row; column++) {
      float remainder =
          matrix[row * size + column] -
          dot_product(matrix + row * size, matrix + column * size, column);
      if (column < row)
        matrix[row * size + column] =
            remainder * matrix[column * size + column];
      else if (remainder > 0)
        matrix[row * size + row] = 1.0f / sqrtf(remainder);
      else
        return false;
    }
  return true;
}

static void solve_equations(const float *matrix, float *vector, int size) {
  for (int row = 0; row < size; row++)
    vector[row] =
        (vector[row] - dot_product(matrix + row * size, vector, row)) *
        matrix[row * size + row];
  for (int row = size - 1; row >= 0; row--) {
    vector[row] *= matrix[row * size + row];
    for (int column = 0; column < row; column++)
      vector[column] -= matrix[row * size + column] * vector[row];
  }
}

// --- Measuring the channel ---

static float path_power(const Channel *channel, int delay) {
  return channel->i[delay] * channel->i[delay] +
         channel->q[delay] * channel->q[delay];
}

static float strongest(const Channel *channel) {
  float peak = 0;
  for (int delay = 0; delay < DELAYS; delay++)
    peak = fmaxf(peak, path_power(channel, delay));
  return peak;
}

// What noise alone gives each delay.
static float noise_floor(const Channel *channel) {
  return 2 * channel->noise / SYNC_ENERGY;
}

// Rows of the field sync in which this delay brings in a known symbol.
static void known_rows(int delay, int *from, int *to) {
  int offset = delay - EARLIEST;
  *from = offset > 0 ? offset : 0;
  *to = SYNC_KNOWN + offset < ROWS ? SYNC_KNOWN + offset : ROWS;
}

// Expected power of each path, slightly spread out; 0 where nothing is seen.
static void expect_paths(const Channel *channel, float floor,
                         float power[DELAYS]) {
  float limit = fmaxf(strongest(channel) * floor, noise_floor(channel));
  for (int delay = 0; delay < DELAYS; delay++) {
    float before = delay > 0 ? path_power(channel, delay - 1) : 0;
    float after = delay + 1 < DELAYS ? path_power(channel, delay + 1) : 0;
    float spread =
        0.25f * before + 0.5f * path_power(channel, delay) + 0.25f * after;
    power[delay] = spread > limit ? spread : 0;
  }
}

static void correlate(Channel *channel, Training training) {
  for (int delay = 0; delay < DELAYS; delay++) {
    channel->i[delay] =
        dot_product(training.i + delay - EARLIEST, training.known, SYNC_KNOWN) /
        SYNC_ENERGY;
    channel->q[delay] =
        dot_product(training.q + delay - EARLIEST, training.known, SYNC_KNOWN) /
        SYNC_ENERGY;
  }
}

// What the fit leaves unexplained, giving less weight to rows that also hold
// unknown data.
static float residual(const Channel *channel, Training training,
                      const float *doubt) {
  float error_i[ROWS], error_q[ROWS], sum = 0, weights = 0;
  memcpy(error_i, training.i, sizeof error_i);
  memcpy(error_q, training.q, sizeof error_q);
  for (int delay = 0; delay < DELAYS; delay++) {
    int from, to;
    known_rows(delay, &from, &to);
    const float *known = training.known - (delay - EARLIEST);
    for (int row = from; row < to; row++) {
      error_i[row] -= channel->i[delay] * known[row];
      error_q[row] -= channel->q[delay] * known[row];
    }
  }
  for (int row = 0; row < ROWS; row++) {
    float power =
        (error_i[row] * error_i[row] + error_q[row] * error_q[row]) / 2;
    sum += power / doubt[row];
    weights += 1.0f / doubt[row];
  }
  return sum / weights;
}

// One regularised fit, given the power to expect at each delay.
static bool fit(Channel *channel, Training training, const float *expected,
                float *matrix) {
  float doubt[ROWS]; // noise and unknown data in each row
  for (int row = 0; row < ROWS; row++)
    doubt[row] = channel->noise;
  memset(matrix, 0, sizeof(float) * ROWS * ROWS);
  for (int delay = 0; delay < DELAYS; delay++) {
    if (expected[delay] == 0)
      continue;
    int from, to;
    known_rows(delay, &from, &to);
    const float *known = training.known - (delay - EARLIEST);
    for (int row = from; row < to; row++) {
      float weighted = expected[delay] * known[row];
      for (int column = from; column <= row; column++)
        matrix[row * ROWS + column] += weighted * known[column];
    }
    for (int row = 0; row < ROWS; row++)
      if (row < from || row >= to)
        doubt[row] += expected[delay] * ATSC_DATA_POWER / 2;
  }
  for (int row = 0; row < ROWS; row++)
    matrix[row * ROWS + row] += doubt[row];
  if (!factor_matrix(matrix, ROWS))
    return false;

  float solved_i[ROWS], solved_q[ROWS];
  memcpy(solved_i, training.i, sizeof solved_i);
  memcpy(solved_q, training.q, sizeof solved_q);
  solve_equations(matrix, solved_i, ROWS);
  solve_equations(matrix, solved_q, ROWS);
  for (int delay = 0; delay < DELAYS; delay++) {
    int from, to;
    known_rows(delay, &from, &to);
    const float *known = training.known - (delay - EARLIEST);
    channel->i[delay] =
        expected[delay] * dot_product(solved_i + from, known + from, to - from);
    channel->q[delay] =
        expected[delay] * dot_product(solved_q + from, known + from, to - from);
  }
  channel->noise = residual(channel, training, doubt);
  return true;
}

static bool measure(Channel *channel, Training training, float *matrix) {
  float power = (dot_product(training.i, training.i, SYNC_KNOWN) +
                 dot_product(training.q, training.q, SYNC_KNOWN)) /
                SYNC_KNOWN;
  correlate(channel, training);
  channel->noise = 0.05f * power; // to begin with
  bool ok = power > 0;
  for (int round = 0; ok && round < ROUNDS; round++) {
    float expected[DELAYS];
    expect_paths(channel, round == 0 ? FIRST_FLOOR : FLOOR, expected);
    ok = fit(channel, training, expected, matrix);
    channel->noise = fmaxf(channel->noise, 1e-4f * power);
  }
  return ok;
}

// --- Choosing the taps ---

// At least the usual lengths, and more where the echoes need it.
static void fit_length(AtscFilter *filter, const Channel *channel) {
  float limit =
      fmaxf(strongest(channel) * ECHO_POWER, 4 * noise_floor(channel));
  int first = EARLIEST, last = EARLIEST;
  for (int delay = 0; delay < DELAYS; delay++)
    if (path_power(channel, delay) > limit) {
      first = delay < first ? delay : first;
      last = delay > last ? delay : last;
    }
  int early = EARLIEST - first;
  if (early < TAPS_MULTIPLE)
    early = 0; // only the edge of the main path

  int past = round_up_taps(last - first + TAIL);
  past = past < MAX_TAPS ? past : MAX_TAPS;
  filter->past_taps = past > PAST_TAPS ? past : PAST_TAPS;

  int forward = round_up_taps(FORWARD_TAPS + (1 + EARLY_REACH) * early);
  int room =
      (MOST_TAPS - filter->past_taps) / 2 / TAPS_MULTIPLE * TAPS_MULTIPLE;
  forward = forward < room ? forward : room;
  filter->forward_taps = forward > FORWARD_TAPS ? forward : FORWARD_TAPS;
  // Few taps for later echoes: the feedback handles those.
  filter->lookback = early + FORWARD_TAPS / 4;
}

// What the symbol `offset` places after the current one contributes to the
// samples that the forward taps see.
static void contribution(const AtscFilter *filter, const Channel *channel,
                         int offset, float *values) {
  for (int tap = 0; tap < filter->forward_taps; tap++) {
    int delay = tap - filter->lookback - offset + EARLIEST;
    bool inside = delay >= 0 && delay < DELAYS;
    values[tap] = inside ? channel->i[delay] : 0.0f;
    values[filter->forward_taps + tap] = inside ? channel->q[delay] : 0.0f;
  }
}

// Finds the taps with the least mean square error; without feedback, the
// forward taps have to deal with the later echoes too. Returns the share of the
// signal in what will come out, or 0 if there is no solution.
static float compute_taps(const AtscFilter *filter, const Channel *channel,
                          bool feedback, TrainingMemory *memory) {
  const int size = 2 * filter->forward_taps;
  float *matrix = memory->matrix, *values = memory->values;
  float *taps = memory->taps;
  memset(matrix, 0, sizeof(float) * (size_t)(size * size));
  for (int offset = -filter->lookback - LATEST;
       offset < filter->forward_taps - filter->lookback + EARLIEST; offset++) {
    if (feedback && offset < 0 && offset >= -filter->past_taps)
      continue; // the feedback cancels these
    contribution(filter, channel, offset, values);
    for (int row = 0; row < size; row++) {
      float weighted = ATSC_DATA_POWER * values[row];
      if (offset == 0)
        taps[row] = weighted;
      for (int column = 0; weighted != 0 && column <= row; column++)
        matrix[row * size + column] += weighted * values[column];
    }
  }
  for (int row = 0; row < size; row++)
    matrix[row * size + row] += channel->noise;
  if (!factor_matrix(matrix, size))
    return 0;

  solve_equations(matrix, taps, size);
  for (int tap = 0; tap < filter->past_taps; tap++) {
    contribution(filter, channel, tap - filter->past_taps, values);
    taps[size + tap] = feedback ? -dot_product(taps, values, size) : 0;
  }
  contribution(filter, channel, 0, values);
  return dot_product(taps, values, size);
}

static void use_taps(AtscFilter *filter, AtscFilter fresh,
                     const TrainingMemory *memory) {
  atsc_filter_load(&fresh, memory->taps,
                   2 * fresh.forward_taps + fresh.past_taps);
  *filter = fresh;
}

bool atsc_channel_train(AtscFilter *filter, FilterInput sync,
                        TrainingMemory *memory) {
  Channel channel;
  AtscFilter fresh = *filter; // so that a failure leaves the old one intact
  if (!measure(&channel, (Training){sync.i, sync.q, sync.decided},
               memory->matrix))
    return false;
  fit_length(&fresh, &channel);
  if (compute_taps(&fresh, &channel, true, memory) <= 0)
    return false;
  use_taps(filter, fresh, memory);
  return true;
}

bool atsc_channel_train_weak(AtscFilter *filter, FilterInput sync, float syncs,
                             TrainingMemory *memory) {
  Channel channel;
  AtscFilter fresh = *filter;
  if (!measure(&channel, (Training){sync.i, sync.q, sync.decided},
               memory->matrix))
    return false;
  fit_length(&fresh, &channel);
  channel.noise *= syncs; // as in the data, which is not averaged
  float share = compute_taps(&fresh, &channel, true, memory);
  if (share <= 0 || share > FEEDBACK_SHARE ||
      compute_taps(&fresh, &channel, false, memory) <= 0)
    return false;
  use_taps(filter, fresh, memory);
  return true;
}
