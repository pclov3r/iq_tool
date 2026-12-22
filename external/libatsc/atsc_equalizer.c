/**
 * @file atsc_equalizer.c
 * @brief Field sync and equalizer, in two passes that each have a thread.
 *
 * The first pass is a decision-feedback equalizer: past symbol decisions cancel
 * later echoes. At the edge of coverage a plain 8-level slicer is wrong about
 * one time in five, so decisions come from the trellis decoder instead: after
 * every symbol its best path rewrites that coder's recent decisions. LMS
 * adaptation runs a little behind the output, where those decisions have
 * settled, and never stops, so moving echoes are tracked between field syncs.
 * The initial taps come from the echoes measured in one field sync.
 *
 * The second pass works a segment later, on settled decisions. So it can cancel
 * echoes with the decisions on both sides of a symbol instead of only the
 * earlier, partly provisional ones, and it needs less of the noise-enhancing
 * feed-forward filtering.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_filter.h"
#include <math.h>
#include <string.h>

// First pass -> second pass: one segment, once its decisions have settled.
typedef struct {
  bool restart;  // first segment after (re)acquiring field sync
  bool trained;  // the taps were computed afresh
  bool cautious; // adapt to known symbols only
  int segment;   // -1 = field sync, else 0..311
  float i[SEGMENT_SYMBOLS], q[SEGMENT_SYMBOLS]; // as received
  float decided[SEGMENT_SYMBOLS];
  int forward_taps, lookback, past_taps; // new lengths and taps, if trained
  float taps[3 * MAX_TAPS];
} DecidedSegment;

// === First pass ===

enum {
  REVISED_SYMBOLS = 8, // path symbols written back as decisions
  ADAPT_DELAY = REVISED_SYMBOLS * TRELLIS_CODERS,
};

// The longest equalizer must stay inside the buffer, even while adapting.
_Static_assert(HISTORY >= MAX_TAPS + ADAPT_DELAY + ADAPT_BLOCK &&
                   SEGMENT_SYMBOLS >= MAX_TAPS + ADAPT_BLOCK,
               "HISTORY too short for MAX_TAPS");

// Normalised correlation that counts as a field sync.
#define MIN_SYNC_CORRELATION 0.30f
#define RETRAIN_MER_DB 10.0f
// Training takes about as long as a field. Where it does not help, wait twice
// as long each time before trying again, up to this many fields.
#define MAX_RETRAIN_WAIT 32

// Where the signal is too weak to decode, so many decisions are wrong that
// adapting to them can ruin the taps. That shows in the field sync: then start
// from new taps and adapt to known symbols only. Now and then try all symbols
// again, waiting twice as long each time that fails, up to this many fields.
#define CAUTIOUS_LOSS_DB 1.0f
#define MAX_CAUTIOUS_FIELDS 400

// GCC/Clang vector types.
typedef float Float4 __attribute__((vector_size(16)));
typedef int32_t Int4 __attribute__((vector_size(16)));

typedef struct {
  Int4 path; // survivor of each state
  Float4 metric;
  uint32_t best_path;
  int positions[32]; // window index of recent symbols, by count
  uint32_t count;
} Trellis;

typedef struct {
  AtscReceiver *receiver;
  AtscQueue *decided; // to the second pass
  AtscFilter filter;
  SymbolWindow window;
  float output[WINDOW];

  int buffered; // segments in the window: 0, 1 (look-ahead only) or 2
  bool synced;
  int segment; // -1 = field sync, else 0..311
  int field;
  int sync_misses;
  int retrain_wait, fields_to_wait;
  float trained_mer; // in dB, with new taps
  int cautious;      // fields left to adapt to known symbols only
  int cautious_wait; // how many it was last time

  Trellis trellis[TRELLIS_CODERS];
  int processed; // segments since field sync was acquired, up to 2
  bool trained;  // the second pass has yet to get the new taps
  TrainingMemory training;
} FirstPass;

static float decibels(float ratio) { return 10.0f * log10f(ratio); }

// --- Trellis ---

static void trellis_reset(Trellis *trellis) {
  memset(trellis, 0, sizeof *trellis);
}

// Advance one symbol; returns the best survivor path (newest symbol lowest).
// All four states are updated at once, without branches: at low SNR the
// comparisons are coin tosses and mispredictions would dominate.
static inline uint32_t trellis_step(Trellis *trellis, float received) {
  // z = Z1 Z0 selects a pair of levels 8 apart, centred on 2z - 3. Z2 is not
  // coded, so the nearer of the two is always the right one to keep.
  Float4 offset = received - (Float4){-3, -1, 1, 3};
  Int4 upper = offset > 0;
  Float4 distance = (Float4)((Int4)offset & 0x7fffffff) - 4.0f; // |offset| - 4
  Float4 branch = distance * distance;
  Int4 symbol = (upper & 4) + (Int4){0, 1, 2, 3};

  // A symbol's Z0 is the low bit of the state it leaves from, and the next
  // state is (Z0 << 1) | (Z1 ^ state >> 1): so state `next` is reached from
  // next >> 1 and from (next >> 1) + 2.
  Float4 cost_a =
      __builtin_shufflevector(trellis->metric, trellis->metric, 0, 0, 1, 1) +
      __builtin_shufflevector(branch, branch, 0, 2, 1, 3);
  Float4 cost_b =
      __builtin_shufflevector(trellis->metric, trellis->metric, 2, 2, 3, 3) +
      __builtin_shufflevector(branch, branch, 2, 0, 3, 1);
  Int4 path_a =
      __builtin_shufflevector(trellis->path, trellis->path, 0, 0, 1, 1) << 3 |
      __builtin_shufflevector(symbol, symbol, 0, 2, 1, 3);
  Int4 path_b =
      __builtin_shufflevector(trellis->path, trellis->path, 2, 2, 3, 3) << 3 |
      __builtin_shufflevector(symbol, symbol, 2, 0, 3, 1);
  Int4 take_a = cost_a <= cost_b;
  Float4 metric = (Float4)(((Int4)cost_a & take_a) | ((Int4)cost_b & ~take_a));
  trellis->path = (path_a & take_a) | (path_b & ~take_a);

  float metric0 = metric[0], metric1 = metric[1], metric2 = metric[2],
        metric3 = metric[3];
  uint32_t path0 = (uint32_t)trellis->path[0],
           path1 = (uint32_t)trellis->path[1];
  uint32_t path2 = (uint32_t)trellis->path[2],
           path3 = (uint32_t)trellis->path[3];
  uint32_t path01 = metric1 < metric0 ? path1 : path0,
           path23 = metric3 < metric2 ? path3 : path2;
  float metric01 = metric1 < metric0 ? metric1 : metric0,
        metric23 = metric3 < metric2 ? metric3 : metric2;
  trellis->metric = metric - (metric23 < metric01 ? metric23 : metric01);
  return metric23 < metric01 ? path23 : path01;
}

static inline void decode_symbol(FirstPass *pass, int coder, int position) {
  Trellis *trellis = &pass->trellis[coder];
  uint32_t path = trellis_step(trellis, pass->output[position]);
  trellis->positions[trellis->count & 31] = position;
  pass->window.decided[position] = symbol_level(path & 7);

  // If the best path no longer extends the previous one, revise its symbols.
  uint32_t changed = ((path >> 3) ^ trellis->best_path) &
                     ((1u << (3 * (REVISED_SYMBOLS - 1))) - 1);
  if (changed) {
    int depth = trellis->count < REVISED_SYMBOLS - 1 ? (int)trellis->count
                                                     : REVISED_SYMBOLS - 1;
    for (int back = 1; back <= depth; back++)
      pass->window
          .decided[trellis->positions[(trellis->count - (unsigned)back) & 31]] =
          symbol_level((path >> (3 * back)) & 7);
  }
  trellis->best_path = path;
  trellis->count++;
}

// --- Field sync and training ---

// Correlate the unequalized segment with the fixed part of the field sync.
static float field_sync_correlation(const FirstPass *pass, int *field) {
  const float *received = pass->window.i + HISTORY,
              *reference = atsc_tables.field_sync[0];
  const int fixed = SEGMENT_SYNC + SYNC_PN511, middle = fixed + SYNC_PN63;
  float correlation = dot_product(received, reference, fixed),
        energy = dot_product(received, received, fixed);
  *field = dot_product(received + middle, reference + middle, SYNC_PN63) < 0;
  return correlation / (ATSC_SYNC_LEVEL * sqrtf((float)fixed * energy) + 1e-9f);
}

// Modulation error ratio of the output over the known field sync with the
// present taps.
static float field_sync_mer(FirstPass *pass, int field) {
  float error_sum = 0;
  memcpy(pass->window.decided + HISTORY, atsc_tables.field_sync[field],
         sizeof atsc_tables.field_sync[0]);
  for (int k = 0; k < SYNC_KNOWN; k++) {
    float error =
        filter_output(&pass->filter, window_at(&pass->window, HISTORY + k)) -
        atsc_tables.field_sync[field][k];
    error_sum += error * error;
  }
  return decibels(ATSC_DATA_POWER * SYNC_KNOWN / (error_sum + 1e-6f));
}

static bool train(FirstPass *pass, int field) {
  memcpy(pass->window.decided + HISTORY, atsc_tables.field_sync[field],
         sizeof atsc_tables.field_sync[0]);
  if (!atsc_channel_train(&pass->filter, window_at(&pass->window, HISTORY),
                          &pass->training))
    return false;
  pass->trained = true;
  pass->trained_mer = field_sync_mer(pass, field);
  return true;
}

static void lose_sync(FirstPass *pass) {
  if (pass->synced)
    atomic_fetch_add(&pass->receiver->stats.relocks, 1);
  pass->synced = false;
  atomic_store(&pass->receiver->stats.field_locked, false);
}

// Returns false if training failed.
static bool retrain(FirstPass *pass, int field) {
  if (pass->fields_to_wait > 0) {
    pass->fields_to_wait--;
    return true;
  }
  pass->fields_to_wait = pass->retrain_wait;
  pass->retrain_wait = pass->retrain_wait ? 2 * pass->retrain_wait : 1;
  if (pass->retrain_wait > MAX_RETRAIN_WAIT)
    pass->retrain_wait = MAX_RETRAIN_WAIT;
  return train(pass, field);
}

static void check_field_sync(FirstPass *pass) {
  int field;
  float correlation = field_sync_correlation(pass, &field);

  if (!pass->synced) {
    if (correlation < MIN_SYNC_CORRELATION || !train(pass, field))
      return;
    pass->synced = true;
    pass->segment = -1;
    pass->field = field;
    pass->sync_misses = 0;
    pass->processed = 0;
    for (int coder = 0; coder < TRELLIS_CODERS; coder++)
      trellis_reset(&pass->trellis[coder]);
    atomic_store(&pass->receiver->stats.field_locked, true);
  } else if (pass->segment == -1) {
    float mer = field_sync_mer(pass, pass->field);
    if (pass->cautious > 0)
      pass->cautious--;
    if (!atomic_load(&pass->receiver->stats.too_weak)) {
      pass->cautious = pass->cautious_wait = 0;
    } else if (!pass->cautious && mer < pass->trained_mer - CAUTIOUS_LOSS_DB &&
               train(pass, pass->field)) {
      int wait = 2 * pass->cautious_wait + 1;
      pass->cautious_wait =
          wait < MAX_CAUTIOUS_FIELDS ? wait : MAX_CAUTIOUS_FIELDS;
      pass->cautious = pass->cautious_wait;
      return;
    }
    if (mer >= RETRAIN_MER_DB) {
      pass->sync_misses = 0;
      pass->retrain_wait = pass->fields_to_wait = 0;
    } else if (correlation >= MIN_SYNC_CORRELATION && retrain(pass, field)) {
      pass->field = field;
      pass->sync_misses = 0;
    } else if (++pass->sync_misses >= 3) {
      lose_sync(pass);
    }
  }
}

// --- Segment processing ---

// LMS over ADAPT_BLOCK symbols, starting at `first`.
static inline void adapt(FirstPass *pass, int first) {
  float gradient[ADAPT_BLOCK];
  for (int j = 0; j < ADAPT_BLOCK; j++)
    gradient[j] = pass->filter.step *
                  (pass->window.decided[first + j] - pass->output[first + j]);
  filter_adapt(&pass->filter, window_at(&pass->window, first), gradient);
}

// Symbols of the field sync for which the feedback has only known ones too.
static inline bool all_known(const AtscFilter *filter, int segment, int first) {
  return segment < 0 && first >= filter->past_taps &&
         first + ADAPT_BLOCK + filter->future_taps <= SYNC_KNOWN;
}

// Pass on the previous segment, whose decisions no longer change.
static void send_previous(FirstPass *pass) {
  const int from = HISTORY - SEGMENT_SYMBOLS;
  DecidedSegment *output = atsc_queue_begin_write(pass->decided);
  output->restart = pass->processed == 1;
  output->segment = pass->segment < 0 ? FIELD_SEGMENTS - 1 : pass->segment - 1;
  memcpy(output->i, pass->window.i + from, sizeof output->i);
  memcpy(output->q, pass->window.q + from, sizeof output->q);
  memcpy(output->decided, pass->window.decided + from, sizeof output->decided);
  output->trained = pass->trained;
  output->cautious = pass->cautious > 0;
  if (pass->trained) {
    output->forward_taps = pass->filter.forward_taps;
    output->lookback = pass->filter.lookback;
    output->past_taps = pass->filter.past_taps;
    memcpy(output->taps, pass->filter.taps,
           (size_t)filter_length(&pass->filter) * sizeof(float));
  }
  pass->trained = false;
  atsc_queue_end_write(pass->decided);
}

static void equalize_first(FirstPass *pass) {
  const float *known = atsc_tables.field_sync[pass->field];

  for (int symbol = 0; symbol < SEGMENT_SYMBOLS; symbol++) {
    int position = HISTORY + symbol;
    float equalized = pass->output[position] =
        filter_output(&pass->filter, window_at(&pass->window, position));
    if (symbol < SEGMENT_SYNC || (pass->segment < 0 && symbol < SYNC_KNOWN))
      pass->window.decided[position] = known[symbol];
    else if (pass->segment >= 0)
      decode_symbol(pass, trellis_coder(pass->segment, symbol), position);
    else if (symbol < SEGMENT_SYMBOLS - TRELLIS_CODERS)
      pass->window.decided[position] =
          equalized > 0 ? ATSC_SYNC_LEVEL
                        : -ATSC_SYNC_LEVEL; // mode and reserved bits: 2-level
    else
      pass->window.decided[position] =
          fminf(fmaxf(2.0f * floorf(equalized * 0.5f) + 1.0f, -7.0f), 7.0f);
    int from = symbol - ADAPT_DELAY - (ADAPT_BLOCK - 1);
    if (symbol % ADAPT_BLOCK == ADAPT_BLOCK - 1 &&
        (!pass->cautious || all_known(&pass->filter, pass->segment, from)))
      adapt(pass, HISTORY + from);
  }

  if (!pass->cautious)
    atsc_filter_tune(&pass->filter);
  if (pass->processed > 0)
    send_previous(pass);
  if (pass->processed < 2)
    pass->processed++;
  if (++pass->segment == FIELD_SEGMENTS) {
    pass->segment = -1;
    pass->field ^= 1;
  }
}

static void advance(FirstPass *pass, const SymbolSegment *input) {
  window_append(pass->window.i, input->i);
  window_append(pass->window.q, input->q);
  window_shift(pass->window.decided);
  window_shift(pass->output);
  for (int coder = 0; pass->synced && coder < TRELLIS_CODERS; coder++)
    for (int k = 0; k < 32; k++)
      pass->trellis[coder].positions[k] -= SEGMENT_SYMBOLS;
}

// === Second pass ===

enum {
  NO_SEGMENT = -2,
  FUTURE_TAPS = 64,
  ERROR_SEGMENTS = 64, // averaging time of the error
  MER_FIELDS = 16      // and of the MER: 0.4 s
};
#define MAX_NOISE 0.2f // 7 dB MER; beyond that the estimate means little

typedef struct {
  AtscReceiver *receiver;
  AtscQueue *decided; // from the first pass
  AtscFilter filter;
  SymbolWindow window;

  int segment; // number of the look-ahead segment, or NO_SEGMENT
  bool restart, cautious;
  float error_power;      // smoothed squared error
  float sync_error_power; // the same for the field sync, or 0 if not known yet
} SecondPass;

// On a weak signal many decisions are wrong, and those are always near the
// output: only against known symbols does the error show how weak it is.
static void measure_mer(SecondPass *pass, const float *output) {
  const float *known = pass->window.decided + HISTORY;
  float sum = 0;
  for (int k = 0; k < SYNC_KNOWN; k++)
    sum += (known[k] - output[k]) * (known[k] - output[k]);
  float error_power = sum / SYNC_KNOWN;
  pass->sync_error_power += (error_power - pass->sync_error_power) /
                            (pass->sync_error_power > 0 ? MER_FIELDS : 1);
  atomic_store(&pass->receiver->stats.mer_db,
               decibels(ATSC_DATA_POWER / pass->sync_error_power));
}

static void equalize_second(SecondPass *pass) {
  float soft[SEGMENT_SYMBOLS], sum = 0;
  for (int symbol = 0; symbol < SEGMENT_SYMBOLS; symbol += ADAPT_BLOCK) {
    FilterInput input = window_at(&pass->window, HISTORY + symbol);
    float gradient[ADAPT_BLOCK];
    for (int j = 0; j < ADAPT_BLOCK; j++) {
      FilterInput current = {input.i + j, input.q + j, input.decided + j};
      soft[symbol + j] = filter_output(&pass->filter, current);
      float error = current.decided[0] - soft[symbol + j];
      gradient[j] = pass->filter.step * error;
      sum += error * error;
    }
    if (!pass->cautious || all_known(&pass->filter, pass->segment, symbol))
      filter_adapt(&pass->filter, input, gradient);
  }
  if (!pass->cautious)
    atsc_filter_tune(&pass->filter);
  pass->error_power +=
      (sum / SEGMENT_SYMBOLS - pass->error_power) / ERROR_SEGMENTS;
  float noise = pass->error_power / ATSC_DATA_POWER;
  if (pass->segment < 0) {
    measure_mer(pass, soft);
    return;
  }

  // A least-squares equalizer shrinks its output by the share of noise in it.
  // Undo that: the trellis decoder expects the nominal levels.
  float scale = 1.0f / (1.0f - fminf(noise, MAX_NOISE));
  SoftSegment *output = atsc_queue_begin_write(&pass->receiver->soft);
  output->restart = pass->restart;
  pass->restart = false;
  for (int symbol = 0; symbol < SEGMENT_DATA; symbol++)
    output->soft[symbol] = soft[SEGMENT_SYNC + symbol] * scale;
  atsc_queue_end_write(&pass->receiver->soft);
}

// === Both passes ===

struct AtscEqualizer {
  AtscQueue decided;
  FirstPass first;
  _Alignas(64) SecondPass second; // not in a cache line of the other thread's
};

AtscEqualizer *atsc_equalizer_create(AtscReceiver *receiver) {
  AtscEqualizer *equalizer = atsc_aligned_alloc(sizeof *equalizer);
  if (!equalizer)
    return NULL;
  memset(equalizer, 0, sizeof *equalizer);
  equalizer->first.receiver = equalizer->second.receiver = receiver;
  equalizer->first.decided = equalizer->second.decided = &equalizer->decided;
  equalizer->second.segment = NO_SEGMENT;
  if (!atsc_queue_init(&equalizer->decided, 256, 16, sizeof(DecidedSegment)) ||
      !atsc_filter_init(&equalizer->first.filter, 0) ||
      !atsc_filter_init(&equalizer->second.filter, FUTURE_TAPS)) {
    atsc_equalizer_destroy(equalizer);
    return NULL;
  }
  return equalizer;
}

void atsc_equalizer_destroy(AtscEqualizer *equalizer) {
  if (!equalizer)
    return;
  atsc_queue_free(&equalizer->decided);
  atsc_filter_free(&equalizer->first.filter);
  atsc_filter_free(&equalizer->second.filter);
  atsc_aligned_free(equalizer);
}

void *atsc_equalizer_run_first(void *arg) {
  AtscReceiver *receiver = arg;
  FirstPass *pass = &receiver->equalizer->first;
  SymbolSegment *input;
  while ((input = atsc_queue_begin_read(&receiver->symbols))) {
    if (input->restart) {
      lose_sync(pass);
      pass->buffered = 0;
      memset(&pass->window, 0, sizeof pass->window);
      memset(pass->output, 0, sizeof pass->output);
    }
    advance(pass, input);
    atsc_queue_end_read(&receiver->symbols);

    if (pass->buffered < 1) {
      pass->buffered++;
      continue;
    }
    check_field_sync(pass);
    if (pass->synced)
      equalize_first(pass);
  }
  atsc_queue_close(pass->decided);
  return NULL;
}

void *atsc_equalizer_run_second(void *arg) {
  AtscReceiver *receiver = arg;
  SecondPass *pass = &receiver->equalizer->second;
  DecidedSegment *input;
  while ((input = atsc_queue_begin_read(pass->decided))) {
    if (input->restart) {
      pass->segment = NO_SEGMENT;
      pass->restart = true;
      pass->sync_error_power = 0;
      memset(&pass->window, 0, sizeof pass->window);
    }
    window_append(pass->window.i, input->i);
    window_append(pass->window.q, input->q);
    window_append(pass->window.decided, input->decided);
    if (pass->segment != NO_SEGMENT)
      equalize_second(pass);
    pass->segment = input->segment;
    pass->cautious = input->cautious;
    if (input->trained) {
      pass->filter.forward_taps = input->forward_taps;
      pass->filter.lookback = input->lookback;
      pass->filter.past_taps = input->past_taps;
      atsc_filter_load(&pass->filter, input->taps,
                       filter_length(&pass->filter) - FUTURE_TAPS);
      pass->error_power = 1.0f;
    }
    atsc_queue_end_read(pass->decided);
  }
  atsc_queue_close(&receiver->soft);
  return NULL;
}
