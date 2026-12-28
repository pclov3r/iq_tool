/**
 * @file atsc_equalizer.c
 * @brief Field sync and equalizer, in three passes that each have a thread.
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
 * The third pass is the same again, with better decisions: a trellis decoder
 * that sees what follows each symbol makes them from the second pass's output.
 * A strong signal needs neither, so both are skipped then.
 *
 * So are they on a very weak signal, where most decisions are wrong and only do
 * harm. Then nothing uses them: the first pass has no feedback, and new taps
 * now and then instead of LMS, from the average of many field syncs. That is no
 * use for the picture, but enough for the names of the channels.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_filter.h"
#include <math.h>
#include <string.h>

enum { FUTURE_TAPS = 64 }; // for later symbols, in the second and third pass

typedef struct {
  bool restart;  // first segment after (re)acquiring field sync
  bool trained;  // it comes with taps to start from
  bool cautious; // adapt to known symbols only
  bool final;    // the later passes have nothing to add
  bool weak;     // because too many decisions are wrong
  int segment;   // -1 = field sync, else 0..311
  double time;   // when it came, in fields
} SegmentInfo;

// From one pass to the next: one segment, once its decisions have settled.
typedef struct {
  SegmentInfo info;
  float i[SEGMENT_SYMBOLS], q[SEGMENT_SYMBOLS]; // as received
  float decided[SEGMENT_SYMBOLS];
  float equalized[SEGMENT_SYMBOLS];
  // Brings `equalized` to the nominal levels; the first pass leaves it unset.
  float scale;
  int forward_taps, lookback, past_taps, tap_count; // if trained
  float taps[3 * MAX_TAPS + FUTURE_TAPS];
} DecidedSegment;

static void send_taps(DecidedSegment *output, const AtscFilter *filter) {
  output->forward_taps = filter->forward_taps;
  output->lookback = filter->lookback;
  output->past_taps = filter->past_taps;
  output->tap_count = filter_length(filter);
  memcpy(output->taps, filter->taps, (size_t)output->tap_count * sizeof(float));
}

static void receive_taps(AtscFilter *filter, const DecidedSegment *input) {
  filter->forward_taps = input->forward_taps;
  filter->lookback = input->lookback;
  filter->past_taps = input->past_taps;
  atsc_filter_load(filter, input->taps, input->tap_count);
}

// === First pass ===

enum {
  REVISED_SYMBOLS = 8, // path symbols written back as decisions
  RECENT_SYMBOLS = 32, // of each coder, whose positions are kept
  ADAPT_DELAY = REVISED_SYMBOLS * TRELLIS_CODERS,
};

// The longest equalizer must stay inside the buffer, even while adapting.
_Static_assert(HISTORY >= MAX_TAPS + ADAPT_DELAY + ADAPT_BLOCK &&
                   SEGMENT_SYMBOLS >= MAX_TAPS + ADAPT_BLOCK,
               "HISTORY too short for MAX_TAPS");

// Normalised correlation that counts as a field sync.
#define MIN_SYNC_CORRELATION 0.24f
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

// From this MER on, the later passes have nothing left to improve.
#define STRONG_MER_DB 21.0f
#define STRONG_MARGIN_DB 2.0f

enum {
  MOST_SYNC_MISSES = 3, // in a row, before looking for the field sync again
  // On a very weak signal
  MOST_WEAK_SYNC_MISSES = 40,
  WEAK_INTERVAL = 8, // fields between new taps
  WEAK_SYNCS = 16,   // of each kind that are averaged for those: 0.8 s
  // The part of a segment that counts for training, with room for echoes
  SYNC_BEFORE = 160,
  SYNC_AFTER = 1216
};

// Field syncs, averaged with their surroundings
typedef struct {
  float i[SYNC_BEFORE + SYNC_AFTER], q[SYNC_BEFORE + SYNC_AFTER];
  int count;
  float noise; // the power that is left of it
} SyncAverage;

// GCC/Clang vector types.
typedef float Float4 __attribute__((vector_size(16)));
typedef int32_t Int4 __attribute__((vector_size(16)));

typedef struct {
  Int4 path; // survivor of each state
  Float4 metric;
  uint32_t best_path;
  int positions[RECENT_SYMBOLS]; // window index of each, by count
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
  double time; // of the latest segment, in fields
  int field;
  int sync_misses;
  int retrain_wait, fields_to_wait;
  float trained_mer; // in dB, with new taps
  int cautious;      // fields left to adapt to known symbols only
  int cautious_wait; // how many it was last time

  Trellis trellis[TRELLIS_CODERS];
  int processed;           // segments since field sync was acquired, up to 2
  bool trained;            // the later passes have yet to get the taps
  bool strong;             // the later passes are not needed
  bool weak;               // without feedback
  int weak_fields;         // until new taps
  SyncAverage averages[2]; // for each of the two kinds of field sync
  TrainingMemory training;
} FirstPass;

static float decibels(float ratio) { return 10.0f * log10f(ratio); }

// --- Trellis ---

static void reset_trellises(FirstPass *pass) {
  memset(pass->trellis, 0, sizeof pass->trellis);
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

// The outputs of one block. They start out with the decisions that were there
// before it; new and revised ones are added as they come.
typedef struct {
  int position;          // of its first symbol
  const float *past_end; // just beyond the feedback tap of the last symbol
  int past_taps;
  float output[ADAPT_BLOCK];
} Block;

// Set a decision, and correct the outputs that come after symbol `now`.
static inline void decide(FirstPass *pass, Block *block, int now, int position,
                          float level) {
  float change = level - pass->window.decided[position];
  pass->window.decided[position] = level;
  // A revised one may be out of reach: a field sync can lie in between.
  int end = block->position + ADAPT_BLOCK;
  int beyond = position + block->past_taps + 1;
  end = end < beyond ? end : beyond;
  for (int later = now + 1; later < end; later++)
    block->output[later - block->position] +=
        block->past_end[position - later] * change;
}

static inline void start_block(FirstPass *pass, Block *block, int position) {
  const AtscFilter *filter = &pass->filter;
  block->position = position;
  block->past_end = filter->taps + 2 * filter->forward_taps + filter->past_taps;
  block->past_taps = filter->past_taps;
  memset(pass->window.decided + position, 0, ADAPT_BLOCK * sizeof(float));
  filter_outputs(filter, window_at(&pass->window, position), block->output);
}

static inline void decode_symbol(FirstPass *pass, Block *block, int coder,
                                 int position) {
  Trellis *trellis = &pass->trellis[coder];
  uint32_t path = trellis_step(trellis, pass->output[position]);
  trellis->positions[trellis->count % RECENT_SYMBOLS] = position;
  decide(pass, block, position, position, symbol_level(path & 7));

  // If the best path no longer extends the previous one, revise its symbols.
  uint32_t changed = ((path >> 3) ^ trellis->best_path) &
                     ((1u << (3 * (REVISED_SYMBOLS - 1))) - 1);
  if (changed) {
    int depth = trellis->count < REVISED_SYMBOLS - 1 ? (int)trellis->count
                                                     : REVISED_SYMBOLS - 1;
    for (int back = 1; back <= depth; back++)
      decide(pass, block, position,
             trellis->positions[(trellis->count - (unsigned)back) %
                                RECENT_SYMBOLS],
             symbol_level((path >> (3 * back)) & 7));
  }
  trellis->best_path = path;
  trellis->count++;
}

// --- Field sync and training ---

// Correlate the unequalized segment with the fixed part of the field sync.
static float correlate_sync(const float *received) {
  const float *reference = atsc_tables.field_sync[0];
  const int fixed = SEGMENT_SYNC + SYNC_PN511;
  float energy = dot_product(received, received, fixed);
  return dot_product(received, reference, fixed) /
         (ATSC_SYNC_LEVEL * sqrtf((float)fixed * energy) + 1e-9f);
}

// One part has the other sign in every second field.
static int identify_field(const float *received) {
  const int middle = SEGMENT_SYNC + SYNC_PN511 + SYNC_PN63;
  return dot_product(received + middle, atsc_tables.field_sync[0] + middle,
                     SYNC_PN63) < 0;
}

// Use the known symbols of the field sync as its decisions.
static void decide_field_sync(FirstPass *pass, int field) {
  memcpy(pass->window.decided + HISTORY, atsc_tables.field_sync[field],
         sizeof atsc_tables.field_sync[0]);
}

// Modulation error ratio of the output over the known field sync with the
// present taps.
static float field_sync_mer(FirstPass *pass, int field) {
  decide_field_sync(pass, field);
  float error_sum = 0;
  for (int k = 0; k < SYNC_KNOWN; k++) {
    float error =
        filter_output(&pass->filter, window_at(&pass->window, HISTORY + k)) -
        atsc_tables.field_sync[field][k];
    error_sum += error * error;
  }
  return decibels(ATSC_DATA_POWER * SYNC_KNOWN / (error_sum + 1e-6f));
}

static bool train(FirstPass *pass, int field) {
  decide_field_sync(pass, field);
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

static void average_sync(FirstPass *pass) {
  SyncAverage *average = &pass->averages[pass->field];
  average->count += average->count < WEAK_SYNCS;
  const float rate = 1.0f / (float)average->count;
  const float *i = pass->window.i + HISTORY - SYNC_BEFORE;
  const float *q = pass->window.q + HISTORY - SYNC_BEFORE;
  for (int k = 0; k < SYNC_BEFORE + SYNC_AFTER; k++) {
    average->i[k] += rate * (i[k] - average->i[k]);
    average->q[k] += rate * (q[k] - average->q[k]);
  }
  average->noise = (1 - rate) * (1 - rate) * average->noise + rate * rate;
}

// Keeps up the taps for a very weak signal. Returns whether it is one.
static bool train_weak(FirstPass *pass) {
  if (!atomic_load(&pass->receiver->stats.too_weak))
    return false;
  if (pass->weak_fields > 0) {
    pass->weak_fields--;
    return pass->weak;
  }
  pass->weak_fields = WEAK_INTERVAL;
  const SyncAverage *average = &pass->averages[pass->field];
  FilterInput sync = {average->i + SYNC_BEFORE, average->q + SYNC_BEFORE,
                      atsc_tables.field_sync[pass->field]};
  return atsc_channel_train_weak(&pass->filter, sync, 1.0f / average->noise,
                                 &pass->training);
}

static void acquire_sync(FirstPass *pass, int field) {
  if (!train(pass, field))
    return;
  pass->synced = true;
  pass->segment = -1;
  pass->field = field;
  pass->sync_misses = 0;
  pass->processed = 0;
  pass->weak = false;
  pass->weak_fields = 0;
  memset(pass->averages, 0, sizeof pass->averages);
  average_sync(pass);
  reset_trellises(pass);
  atomic_store(&pass->receiver->stats.field_locked, true);
}

static void miss_sync(FirstPass *pass, int most_misses) {
  if (++pass->sync_misses >= most_misses)
    lose_sync(pass);
}

static void check_field_sync(FirstPass *pass) {
  const float *received = pass->window.i + HISTORY;
  const int field = identify_field(received);
  bool found = correlate_sync(received) >= MIN_SYNC_CORRELATION;
  if (!pass->synced) {
    if (found)
      acquire_sync(pass, field);
    return;
  }
  if (pass->segment != -1)
    return;

  average_sync(pass);
  bool was_weak = pass->weak;
  pass->weak = train_weak(pass);
  if (pass->weak) {
    decide_field_sync(pass, pass->field);
    // Where a single one drowns in the noise, the average still tells.
    const float *average = pass->averages[pass->field].i + SYNC_BEFORE;
    if (found || correlate_sync(average) >= MIN_SYNC_CORRELATION)
      pass->sync_misses = 0;
    else
      miss_sync(pass, MOST_WEAK_SYNC_MISSES);
    return;
  }
  if (was_weak) {
    reset_trellises(pass); // they have not run since the signal got weak
    train(pass, pass->field);
  }

  float mer = field_sync_mer(pass, pass->field);
  bool strong = mer > STRONG_MER_DB - (pass->strong ? STRONG_MARGIN_DB : 0);
  if (pass->strong && !strong)
    pass->trained = true; // the later passes start from the present taps
  pass->strong = strong;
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
  } else if (found && retrain(pass, field)) {
    pass->field = field;
    pass->sync_misses = 0;
  } else {
    miss_sync(pass, MOST_SYNC_MISSES);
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
  output->info = (SegmentInfo){.restart = pass->processed == 1,
                               .trained = pass->trained,
                               .cautious = pass->cautious > 0,
                               .final = pass->strong || pass->weak,
                               .weak = pass->weak,
                               .segment = pass->segment < 0 ? FIELD_SEGMENTS - 1
                                                            : pass->segment - 1,
                               .time = pass->time};
  memcpy(output->i, pass->window.i + from, sizeof output->i);
  memcpy(output->q, pass->window.q + from, sizeof output->q);
  memcpy(output->decided, pass->window.decided + from, sizeof output->decided);
  memcpy(output->equalized, pass->output + from, sizeof output->equalized);
  if (pass->trained)
    send_taps(output, &pass->filter);
  pass->trained = false;
  atsc_queue_end_write(pass->decided);
}

// The data level nearest to an output. The limits are written out, as the
// compiler does not vectorize fminf() and fmaxf().
static inline float nearest_level(float output) {
  float level = 2.0f * floorf(output * 0.5f) + 1.0f;
  level = level > -7.0f ? level : -7.0f; // also if it is NaN
  return level < 7.0f ? level : 7.0f;
}

// For a very weak signal, which has no taps for feedback and none to adapt.
// The decisions hardly matter then: only the first ones after it use them.
static void equalize_without_feedback(FirstPass *pass) {
  float *output = pass->output + HISTORY;
  float *decided = pass->window.decided + HISTORY;
  memset(output, 0, SEGMENT_SYMBOLS * sizeof *output);
  for (int symbol = 0; symbol < SEGMENT_SYMBOLS; symbol += ADAPT_BLOCK)
    filter_forward(&pass->filter, window_at(&pass->window, HISTORY + symbol),
                   output + symbol);
  if (pass->segment < 0)
    return; // check_field_sync() has decided it already
  for (int symbol = 0; symbol < SEGMENT_SYMBOLS; symbol++)
    decided[symbol] = nearest_level(output[symbol]);
}

static void equalize_with_feedback(FirstPass *pass) {
  const float *known = atsc_tables.field_sync[pass->field];

  Block block;
  for (int symbol = 0; symbol < SEGMENT_SYMBOLS; symbol++) {
    int position = HISTORY + symbol;
    if (symbol % ADAPT_BLOCK == 0)
      start_block(pass, &block, position);
    float equalized = pass->output[position] =
        block.output[symbol % ADAPT_BLOCK];
    if (symbol < SEGMENT_SYNC || (pass->segment < 0 && symbol < SYNC_KNOWN))
      decide(pass, &block, position, position, known[symbol]);
    else if (pass->segment >= 0)
      decode_symbol(pass, &block, trellis_coder(pass->segment, symbol),
                    position);
    else if (symbol < SEGMENT_SYMBOLS - TRELLIS_CODERS)
      decide(pass, &block, position, position,
             equalized > 0 ? ATSC_SYNC_LEVEL
                           : -ATSC_SYNC_LEVEL); // mode and reserved bits
    else
      decide(pass, &block, position, position, nearest_level(equalized));
    int from = symbol - ADAPT_DELAY - (ADAPT_BLOCK - 1);
    if (symbol % ADAPT_BLOCK == ADAPT_BLOCK - 1 &&
        (!pass->cautious || all_known(&pass->filter, pass->segment, from)))
      adapt(pass, HISTORY + from);
  }
  if (!pass->cautious)
    atsc_filter_tune(&pass->filter);
}

static void equalize_first(FirstPass *pass) {
  if (pass->weak)
    equalize_without_feedback(pass);
  else
    equalize_with_feedback(pass);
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
  if (!pass->synced || pass->weak)
    return; // the trellis decoders do not run
  for (int coder = 0; coder < TRELLIS_CODERS; coder++)
    for (int k = 0; k < RECENT_SYMBOLS; k++)
      pass->trellis[coder].positions[k] -= SEGMENT_SYMBOLS;
}

// === Second and third pass ===

enum {
  ERROR_SEGMENTS = 64, // averaging time of the error
  MER_FIELDS = 16      // and of the MER: 0.4 s
};
#define MAX_NOISE 0.2f // 7 dB MER; beyond that the estimate means little
// A jump of the strength from one field to the next: as a share of it, and in
// standard deviations
#define LARGE_JUMP 0.2f
#define CLEAR_JUMP 5.0f

// Equalizes again, with the settled decisions of the pass before.
typedef struct {
  AtscFilter filter;
  SymbolWindow window; // the current segment and the one after it

  bool started;     // there is a current segment
  SegmentInfo info; // about the current segment
  float equalized[SEGMENT_SYMBOLS];
  float error_power; // average squared error
  // Of the output during field syncs, or 0 if not known yet: how much of the
  // nominal level it has, and its power.
  float sync_level, sync_power;
} Refiner;

// A least-squares equalizer shrinks its output by the share of noise in it.
// This undoes that: the trellis decoder expects the nominal levels.
static float output_scale(const Refiner *refiner) {
  return 1.0f /
         (1.0f - fminf(refiner->error_power / ATSC_DATA_POWER, MAX_NOISE));
}

static void equalize_again(Refiner *refiner) {
  const AtscFilter *filter = &refiner->filter;
  for (int symbol = 0; symbol < SEGMENT_SYMBOLS; symbol += ADAPT_BLOCK) {
    FilterInput input = window_at(&refiner->window, HISTORY + symbol);
    float output[ADAPT_BLOCK], gradient[ADAPT_BLOCK];
    filter_outputs(filter, input, output);
    for (int j = 0; j < ADAPT_BLOCK; j++)
      gradient[j] = filter->step * (input.decided[j] - output[j]);
    memcpy(refiner->equalized + symbol, output, sizeof output);
    if (!refiner->info.cautious ||
        all_known(filter, refiner->info.segment, symbol))
      filter_adapt(filter, input, gradient);
  }
  if (!refiner->info.cautious)
    atsc_filter_tune(&refiner->filter);
}

// Mean squared error of the output, over the first `count` symbols of the
// current segment.
static float mean_error_power(const Refiner *refiner, int count) {
  const float *decided = refiner->window.decided + HISTORY;
  float sum = 0;
  for (int k = 0; k < count; k++) {
    float error = decided[k] - refiner->equalized[k];
    sum += error * error;
  }
  return sum / (float)count;
}

// Look ahead to the next segment and equalize the current one. Returns false if
// there is none yet.
static bool refine(Refiner *refiner, const DecidedSegment *next) {
  if (next->info.restart) {
    refiner->started = false;
    refiner->sync_level = refiner->sync_power = 0;
    memset(&refiner->window, 0, sizeof refiner->window);
  }
  window_append(refiner->window.i, next->i);
  window_append(refiner->window.q, next->q);
  window_append(refiner->window.decided, next->decided);
  if (!refiner->started)
    return false;
  if (!refiner->info.final)
    equalize_again(refiner);
  refiner->error_power +=
      (mean_error_power(refiner, SEGMENT_SYMBOLS) - refiner->error_power) /
      ERROR_SEGMENTS;
  return true;
}

// Make the next segment the current one.
static void take_over(Refiner *refiner, const DecidedSegment *next) {
  refiner->started = true;
  refiner->info = next->info;
  memcpy(refiner->equalized, next->equalized, sizeof refiner->equalized);
  if (next->info.trained) {
    receive_taps(&refiner->filter, next);
    refiner->error_power = 1.0f;
  }
}

// === Decisions for the third pass ===

enum {
  MAX_WAITING = GROUP_SEGMENTS + 1 + 2 // with field syncs in between
};
_Static_assert(SEGMENT_ROWS >= (int)TRELLIS_WARMUP,
               "one segment is too short to look ahead");

// The trellis decoder works on a group of data segments. It has to wait for the
// segment after them too, to look ahead.
typedef struct {
  DecidedSegment waiting[MAX_WAITING]; // field syncs too
  int waiting_count, data_count;
  // Equalized data of the end of the last group, this group and the segment
  // after it, for each coder.
  float soft[TRELLIS_WARMUP + TRELLIS_PERIOD + SEGMENT_ROWS][TRELLIS_CODERS];
  TrellisWork work;
} DecisionGroup;

static void add_to_group(DecisionGroup *group, const DecidedSegment *input) {
  group->waiting[group->waiting_count++] = *input;
  if (input->info.segment < 0)
    return;
  int number = group->data_count++;
  float(*rows)[TRELLIS_CODERS] =
      group->soft + TRELLIS_WARMUP + number * SEGMENT_ROWS;
  for (int k = 0; k < SEGMENT_DATA; k++)
    rows[k / TRELLIS_CODERS][trellis_coder(number, SEGMENT_SYNC + k)] =
        input->equalized[SEGMENT_SYNC + k] * input->scale;
}

// Replace the decisions of the first pass.
static void decide_group(DecisionGroup *group) {
  TrellisWork *work = &group->work;
  memcpy(work->soft, group->soft, sizeof work->soft);
  atsc_trellis_decode(work); // work->bias stays zero: no bits are known yet
  int number = 0;
  for (int n = 0; n < group->waiting_count && number < GROUP_SEGMENTS; n++) {
    DecidedSegment *segment = &group->waiting[n];
    if (segment->info.segment < 0)
      continue;
    for (int k = 0; k < SEGMENT_DATA; k++)
      segment->decided[SEGMENT_SYNC + k] =
          work->levels[number * SEGMENT_ROWS + k / TRELLIS_CODERS]
                      [trellis_coder(number, SEGMENT_SYNC + k)];
    number++;
  }
}

// === All passes ===

struct AtscEqualizer {
  AtscQueue decided, refined; // from the first and from the second pass
  FirstPass first;
  // Each in cache lines of its own, since they belong to different threads.
  _Alignas(64) Refiner second;
  _Alignas(64) Refiner third;
  DecisionGroup group;
  bool restart; // the next data segment for the FEC is the first one
};

AtscEqualizer *atsc_equalizer_create(AtscReceiver *receiver) {
  AtscEqualizer *equalizer = atsc_aligned_alloc(sizeof *equalizer);
  if (!equalizer)
    return NULL;
  memset(equalizer, 0, sizeof *equalizer);
  equalizer->first.receiver = receiver;
  equalizer->first.decided = &equalizer->decided;
  if (!atsc_queue_init(&equalizer->decided, 256, 16, sizeof(DecidedSegment)) ||
      !atsc_queue_init(&equalizer->refined, 256, 16, sizeof(DecidedSegment)) ||
      !atsc_filter_init(&equalizer->first.filter, 0) ||
      !atsc_filter_init(&equalizer->second.filter, FUTURE_TAPS) ||
      !atsc_filter_init(&equalizer->third.filter, FUTURE_TAPS)) {
    atsc_equalizer_destroy(equalizer);
    return NULL;
  }
  return equalizer;
}

void atsc_equalizer_destroy(AtscEqualizer *equalizer) {
  if (!equalizer)
    return;
  atsc_queue_free(&equalizer->decided);
  atsc_queue_free(&equalizer->refined);
  atsc_filter_free(&equalizer->first.filter);
  atsc_filter_free(&equalizer->second.filter);
  atsc_filter_free(&equalizer->third.filter);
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
    pass->time = input->time;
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

static void send_refined(AtscEqualizer *equalizer) {
  const Refiner *refiner = &equalizer->second;
  const SymbolWindow *window = &refiner->window;
  DecidedSegment *output = atsc_queue_begin_write(&equalizer->refined);
  output->info = refiner->info;
  output->scale = output_scale(refiner);
  memcpy(output->i, window->i + HISTORY, sizeof output->i);
  memcpy(output->q, window->q + HISTORY, sizeof output->q);
  memcpy(output->decided, window->decided + HISTORY, sizeof output->decided);
  memcpy(output->equalized, refiner->equalized, sizeof output->equalized);
  if (refiner->info.trained)
    send_taps(output, &refiner->filter);
  atsc_queue_end_write(&equalizer->refined);
}

void *atsc_equalizer_run_second(void *arg) {
  AtscEqualizer *equalizer = ((AtscReceiver *)arg)->equalizer;
  DecidedSegment *input;
  while ((input = atsc_queue_begin_read(&equalizer->decided))) {
    if (refine(&equalizer->second, input))
      send_refined(equalizer);
    take_over(&equalizer->second, input);
    atsc_queue_end_read(&equalizer->decided);
  }
  atsc_queue_close(&equalizer->refined);
  return NULL;
}

// The power of the noise, when the symbols are at their nominal levels.
static float noise_power(const Refiner *refiner) {
  float signal = refiner->sync_level * refiner->sync_level;
  float noise =
      refiner->sync_power - ATSC_SYNC_LEVEL * ATSC_SYNC_LEVEL * signal;
  return fmaxf(noise, 1e-3f) / fmaxf(signal, 1e-4f);
}

// On a weak signal many decisions are wrong, and those are always near the
// output: only against known symbols does the error show how weak it is.
static void measure_mer(AtscReceiver *receiver, Refiner *refiner) {
  const float *output = refiner->equalized;
  const float *known = refiner->window.decided + HISTORY;
  const float energy = dot_product(known, known, SYNC_KNOWN);
  const float level = dot_product(output, known, SYNC_KNOWN) / energy;
  const float power = dot_product(output, output, SYNC_KNOWN) / SYNC_KNOWN;
  const float noise = power - level * level * energy / SYNC_KNOWN;
  const float change = level - refiner->sync_level;
  // Once the strength has jumped, the fields before no longer count.
  const bool has_jumped =
      fabsf(change) > LARGE_JUMP * refiner->sync_level &&
      change * change * energy > CLEAR_JUMP * CLEAR_JUMP * noise;
  const bool is_first = refiner->sync_power == 0;
  const float rate = is_first || has_jumped ? 1.0f : 1.0f / MER_FIELDS;
  refiner->sync_level += rate * change;
  refiner->sync_power += rate * (power - refiner->sync_power);
  atomic_store(&receiver->stats.mer_db,
               decibels(ATSC_DATA_POWER / noise_power(refiner)));
}

static void send_soft(AtscReceiver *receiver) {
  AtscEqualizer *equalizer = receiver->equalizer;
  const Refiner *refiner = &equalizer->third;
  float scale = refiner->info.weak ? 1.0f / fmaxf(refiner->sync_level, 0.01f)
                                   : output_scale(refiner);
  SoftSegment *output = atsc_queue_begin_write(&receiver->soft);
  output->restart = equalizer->restart;
  output->time = refiner->info.time;
  equalizer->restart = false;
  for (int k = 0; k < SEGMENT_DATA; k++)
    output->soft[k] = refiner->equalized[SEGMENT_SYNC + k] * scale;
  // Noise can change quickly: that of power lines comes in 120 bursts a second.
  output->noise =
      dot_product(output->soft, output->soft, SEGMENT_DATA) / SEGMENT_DATA -
      ATSC_DATA_POWER;
  atsc_queue_end_write(&receiver->soft);
}

static void equalize_third(AtscReceiver *receiver,
                           const DecidedSegment *input) {
  AtscEqualizer *equalizer = receiver->equalizer;
  Refiner *refiner = &equalizer->third;
  if (refine(refiner, input)) {
    if (refiner->info.segment < 0)
      measure_mer(receiver, refiner);
    else
      send_soft(receiver);
  }
  take_over(refiner, input);
  equalizer->restart |= input->info.restart;
}

// Decide and equalize what is waiting. `keep_last` leaves the last segment,
// which was only there to look ahead, for the next group.
static void finish_group(AtscReceiver *receiver, bool keep_last) {
  DecisionGroup *group = &receiver->equalizer->group;
  int done = group->waiting_count - keep_last;
  bool final = true;
  for (int n = 0; n < done; n++)
    final = final && group->waiting[n].info.final;
  if (!final)
    decide_group(group);
  for (int n = 0; n < done; n++)
    equalize_third(receiver, &group->waiting[n]);

  if (keep_last)
    group->waiting[0] = group->waiting[done];
  group->waiting_count = group->data_count = keep_last;
  memmove(group->soft, group->soft + TRELLIS_PERIOD,
          (TRELLIS_WARMUP + SEGMENT_ROWS) * sizeof group->soft[0]);
}

void *atsc_equalizer_run_third(void *arg) {
  AtscReceiver *receiver = arg;
  AtscEqualizer *equalizer = receiver->equalizer;
  DecisionGroup *group = &equalizer->group;
  DecidedSegment *input;
  while ((input = atsc_queue_begin_read(&equalizer->refined))) {
    if (input->info.restart) {
      finish_group(receiver, false);
      memset(group->soft, 0, sizeof group->soft);
    }
    add_to_group(group, input);
    atsc_queue_end_read(&equalizer->refined);
    if (group->data_count > GROUP_SEGMENTS)
      finish_group(receiver, true);
  }
  finish_group(receiver, false);
  atsc_queue_close(&receiver->soft);
  return NULL;
}
