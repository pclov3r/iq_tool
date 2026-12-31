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
 * The initial taps come from the echoes measured in one field sync, and so do
 * new ones where the channel changes faster than that.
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
 * now and then instead of LMS, from the average of many field syncs, or of a
 * few where the channel changes. That is no use for the picture, but enough for
 * the names of the channels.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_filter.h"
#include <math.h>
#include <string.h>

enum { FUTURE_TAPS = 64 }; // for later symbols, in the second and third pass

typedef struct {
  bool restart;           // first segment after (re)acquiring field sync
  bool has_new_taps;      // it comes with taps to start from
  bool training_only;     // adapt to known symbols only
  bool skip_later_passes; // the later passes have nothing to add
  bool weak;              // because too many decisions are wrong
  int segment;            // -1 = field sync, else 0..311
  double time;            // when it came, in fields
} SegmentInfo;

// From one pass to the next: one segment, once its decisions have settled.
typedef struct {
  SegmentInfo info;
  float i[SEGMENT_SYMBOLS], q[SEGMENT_SYMBOLS]; // as received
  float decisions[SEGMENT_SYMBOLS];
  float equalized[SEGMENT_SYMBOLS];
  // Brings `equalized` to the nominal levels; the first pass leaves it unset.
  float scale;
  int forward_taps, main_tap, past_taps, tap_count; // if has_new_taps
  float taps[3 * MAX_TAPS + FUTURE_TAPS];
} DecidedSegment;

static void send_taps(DecidedSegment *output, const AtscFilter *filter) {
  output->forward_taps = filter->forward_taps;
  output->main_tap = filter->main_tap;
  output->past_taps = filter->past_taps;
  output->tap_count = filter_length(filter);
  memcpy(output->taps, filter->taps, (size_t)output->tap_count * sizeof(float));
}

static void copy_taps(AtscFilter *to, const AtscFilter *from) {
  to->forward_taps = from->forward_taps;
  to->main_tap = from->main_tap;
  to->past_taps = from->past_taps;
  atsc_filter_load(to, from->taps, filter_length(from));
}

static void receive_taps(AtscFilter *filter, const DecidedSegment *input) {
  filter->forward_taps = input->forward_taps;
  filter->main_tap = input->main_tap;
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

// The channel has changed, and the equalizer is trained again, where a field
// sync has a lower MER than this, or has lost this much since the last
// training. A smaller loss may be a noise burst: then the old taps are better.
#define RETRAIN_MER_DB 10.0f
#define RETRAIN_LOSS_DB 2.0f
// Training that starts from the last channel estimate takes a third of the
// time. But a poor one, with a lower MER than this, would stay poor.
#define MIN_ESTIMATE_MER_DB 5.0f

// Where the signal is too weak to decode, so many decisions are wrong that
// adapting to them can ruin the taps. That shows in the field sync: then start
// from new taps and adapt to known symbols only. Now and then try all symbols
// again, waiting twice as long each time that fails, up to this many fields.
#define TRAINING_ONLY_LOSS_DB 1.0f
#define MAX_TRAINING_FIELDS 400

// From this MER on, the later passes have nothing left to improve.
#define STRONG_MER_DB 21.0f
#define STRONG_MARGIN_DB 2.0f

enum {
  // In a row, before looking for the field sync again: 1 s, as it may only have
  // faded
  MOST_SYNC_MISSES = 40,
  // The part of a segment that counts for training, with room for echoes
  SYNC_BEFORE = 160,
  SYNC_AFTER = 1216
};

// On a very weak signal, the taps come from averaged field syncs. A long
// average suits a static channel, a short one follows dynamic multipath. Taps
// are trained from both, and those with the higher MER are used.
enum { LONG_AVERAGE, SHORT_AVERAGE, AVERAGE_TYPES };
// In field syncs of each of the two kinds: 0.8 and 0.1 s
static const int average_lengths[AVERAGE_TYPES] = {16, 2};
enum {
  TRAINING_INTERVAL = 8,      // fields between new taps
  FAST_TRAINING_INTERVAL = 1, // ... for the short average while it is in use
  MOST_MEASURED_FIELDS = 8    // that the MER of the taps is averaged over
};

// Field syncs, averaged with their surroundings
typedef struct {
  float i[SYNC_BEFORE + SYNC_AFTER], q[SYNC_BEFORE + SYNC_AFTER];
  int count;
  float noise; // the power that is left of it
} SyncAverage;

// The training from a long or a short average
typedef struct {
  SyncAverage averages[2]; // for each of the two kinds of field sync
  Channel channel;
  AtscFilter filter;
  bool trained; // the filter has taps for a very weak signal
  int taps_age; // in fields
  float mer;    // over field syncs that came after the taps, in dB
} AveragedTraining;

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
  AtscQueue *to_second_pass;
  AtscFilter filter;
  SymbolWindow window;
  float output[WINDOW];

  int buffered; // segments in the window: 0, 1 (look-ahead only) or 2
  bool synced;
  int segment; // -1 = field sync, else 0..311
  double time; // of the latest segment, in fields
  int field;
  int sync_misses;
  Channel channel;          // estimate of the last training
  float trained_mer;        // in dB, with new taps
  int training_fields;      // fields left to adapt to known symbols only
  int last_training_fields; // how many it was last time

  Trellis trellis[TRELLIS_CODERS];
  int processed;     // segments since field sync was acquired, up to 2
  bool has_new_taps; // the later passes have yet to get the taps
  bool strong;       // the later passes are not needed
  bool weak;         // without feedback
  AveragedTraining averaged_training[AVERAGE_TYPES];
  bool channel_is_dynamic; // so the short average is in use
  int measured_fields;     // in the MER of the taps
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
static inline void set_decision(FirstPass *pass, Block *block, int now,
                                int position, float level) {
  float change = level - pass->window.decisions[position];
  pass->window.decisions[position] = level;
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
  memset(pass->window.decisions + position, 0, ADAPT_BLOCK * sizeof(float));
  filter_outputs(filter, window_at(&pass->window, position), block->output);
}

static inline void decode_symbol(FirstPass *pass, Block *block, int coder,
                                 int position) {
  Trellis *trellis = &pass->trellis[coder];
  uint32_t path = trellis_step(trellis, pass->output[position]);
  trellis->positions[trellis->count % RECENT_SYMBOLS] = position;
  set_decision(pass, block, position, position, symbol_level(path & 7));

  // If the best path no longer extends the previous one, revise its symbols.
  uint32_t changed = ((path >> 3) ^ trellis->best_path) &
                     ((1u << (3 * (REVISED_SYMBOLS - 1))) - 1);
  if (changed) {
    int depth = trellis->count < REVISED_SYMBOLS - 1 ? (int)trellis->count
                                                     : REVISED_SYMBOLS - 1;
    for (int back = 1; back <= depth; back++)
      set_decision(pass, block, position,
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
  memcpy(pass->window.decisions + HISTORY, atsc_tables.field_sync[field],
         sizeof atsc_tables.field_sync[0]);
}

// Modulation error ratio of a filter's output over the known field sync.
static float field_sync_mer(FirstPass *pass, const AtscFilter *filter,
                            int field) {
  decide_field_sync(pass, field);
  float error_sum = 0;
  for (int k = 0; k < SYNC_KNOWN; k++) {
    float error = filter_output(filter, window_at(&pass->window, HISTORY + k)) -
                  atsc_tables.field_sync[field][k];
    error_sum += error * error;
  }
  return decibels(ATSC_DATA_POWER * SYNC_KNOWN / (error_sum + 1e-6f));
}

static bool train(FirstPass *pass, int field) {
  if (pass->trained_mer < MIN_ESTIMATE_MER_DB)
    pass->channel.valid = false;
  decide_field_sync(pass, field);
  if (!atsc_channel_train(&pass->filter, window_at(&pass->window, HISTORY),
                          &pass->channel, &pass->training))
    return false;
  pass->has_new_taps = true;
  pass->trained_mer = field_sync_mer(pass, &pass->filter, field);
  return true;
}

static void lose_sync(FirstPass *pass) {
  if (pass->synced)
    atomic_fetch_add(&pass->receiver->stats.lock_losses, 1);
  pass->synced = false;
  atomic_store(&pass->receiver->stats.field_locked, false);
}

static void update_average(FirstPass *pass, SyncAverage *average, int length) {
  average->count += average->count < length;
  const float rate = 1.0f / (float)average->count;
  const float *i = pass->window.i + HISTORY - SYNC_BEFORE;
  const float *q = pass->window.q + HISTORY - SYNC_BEFORE;
  for (int k = 0; k < SYNC_BEFORE + SYNC_AFTER; k++) {
    average->i[k] += rate * (i[k] - average->i[k]);
    average->q[k] += rate * (q[k] - average->q[k]);
  }
  average->noise = (1 - rate) * (1 - rate) * average->noise + rate * rate;
}

static void update_averages(FirstPass *pass) {
  for (int type = 0; type < AVERAGE_TYPES; type++)
    update_average(pass, &pass->averaged_training[type].averages[pass->field],
                   average_lengths[type]);
}

static void reset_averaged_training(FirstPass *pass) {
  for (int type = 0; type < AVERAGE_TYPES; type++) {
    AveragedTraining *training = &pass->averaged_training[type];
    training->channel.valid = training->trained = false;
    training->taps_age = TRAINING_INTERVAL; // so that new ones are due
    training->mer = 0;
  }
  pass->channel_is_dynamic = false;
  pass->measured_fields = 0;
}

// Measures the taps from both averages on a new field sync, which is not part
// of the averages yet.
static void measure_taps_mer(FirstPass *pass) {
  // Old taps from the short average say nothing about how good new ones are.
  if (!pass->weak ||
      pass->averaged_training[SHORT_AVERAGE].taps_age > FAST_TRAINING_INTERVAL)
    return;
  pass->measured_fields += pass->measured_fields < MOST_MEASURED_FIELDS;
  for (int type = 0; type < AVERAGE_TYPES; type++) {
    AveragedTraining *training = &pass->averaged_training[type];
    float mer = field_sync_mer(pass, &training->filter, pass->field);
    training->mer += (mer - training->mer) / (float)pass->measured_fields;
  }
}

static void train_from_average(FirstPass *pass, AveragedTraining *training,
                               int interval) {
  if (training->taps_age++ < interval)
    return;
  training->taps_age = 0;
  const SyncAverage *average = &training->averages[pass->field];
  FilterInput sync = {average->i + SYNC_BEFORE, average->q + SYNC_BEFORE,
                      atsc_tables.field_sync[pass->field]};
  training->trained =
      atsc_channel_train_weak(&training->filter, sync, 1.0f / average->noise,
                              &training->channel, &pass->training);
}

// Keeps up the taps for a very weak signal. Returns whether it is one.
static bool train_weak(FirstPass *pass) {
  if (!atomic_load(&pass->receiver->stats.below_video_threshold)) {
    reset_averaged_training(pass);
    return false;
  }
  AveragedTraining *long_average = &pass->averaged_training[LONG_AVERAGE];
  AveragedTraining *short_average = &pass->averaged_training[SHORT_AVERAGE];
  train_from_average(pass, long_average, TRAINING_INTERVAL);
  train_from_average(pass, short_average,
                     pass->channel_is_dynamic ? FAST_TRAINING_INTERVAL
                                              : TRAINING_INTERVAL);
  if (!long_average->trained)
    return false;
  pass->channel_is_dynamic =
      short_average->trained && short_average->mer > long_average->mer;
  copy_taps(&pass->filter, pass->channel_is_dynamic ? &short_average->filter
                                                    : &long_average->filter);
  return true;
}

static bool detect_channel_change(const FirstPass *pass, float mer) {
  return mer < RETRAIN_MER_DB ||
         (mer < STRONG_MER_DB && mer < pass->trained_mer - RETRAIN_LOSS_DB);
}

static void acquire_sync(FirstPass *pass, int field) {
  pass->channel.valid = false;
  if (!train(pass, field))
    return;
  pass->synced = true;
  pass->segment = -1;
  pass->field = field;
  pass->sync_misses = 0;
  pass->processed = 0;
  pass->weak = false;
  for (int type = 0; type < AVERAGE_TYPES; type++)
    memset(pass->averaged_training[type].averages, 0,
           sizeof pass->averaged_training[type].averages);
  reset_averaged_training(pass);
  update_averages(pass);
  reset_trellises(pass);
  atomic_store(&pass->receiver->stats.field_locked, true);
}

static void miss_sync(FirstPass *pass) {
  if (++pass->sync_misses >= MOST_SYNC_MISSES)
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

  measure_taps_mer(pass);
  update_averages(pass);
  bool was_weak = pass->weak;
  pass->weak = train_weak(pass);
  if (pass->weak) {
    decide_field_sync(pass, pass->field);
    // Where a single one drowns in the noise, the average still tells.
    const SyncAverage *average =
        &pass->averaged_training[LONG_AVERAGE].averages[pass->field];
    if (found ||
        correlate_sync(average->i + SYNC_BEFORE) >= MIN_SYNC_CORRELATION)
      pass->sync_misses = 0;
    else
      miss_sync(pass);
    return;
  }
  if (was_weak) {
    reset_trellises(pass); // they have not run since the signal got weak
    pass->channel.valid = false;
    train(pass, pass->field);
  }

  float mer = field_sync_mer(pass, &pass->filter, pass->field);
  bool strong = mer > STRONG_MER_DB - (pass->strong ? STRONG_MARGIN_DB : 0);
  if (pass->strong && !strong)
    pass->has_new_taps = true; // the later passes start from the present taps
  pass->strong = strong;
  if (pass->training_fields > 0)
    pass->training_fields--;
  if (!atomic_load(&pass->receiver->stats.below_video_threshold)) {
    pass->training_fields = pass->last_training_fields = 0;
  } else if (!pass->training_fields &&
             mer < pass->trained_mer - TRAINING_ONLY_LOSS_DB &&
             train(pass, pass->field)) {
    int wait = 2 * pass->last_training_fields + 1;
    pass->last_training_fields =
        wait < MAX_TRAINING_FIELDS ? wait : MAX_TRAINING_FIELDS;
    pass->training_fields = pass->last_training_fields;
    return;
  }
  if (found && mer < RETRAIN_MER_DB)
    pass->field = field;
  // Train even if the field sync was not found: where the main path fades, the
  // others are still there, and its position is known.
  bool training_failed =
      detect_channel_change(pass, mer) && !train(pass, pass->field);
  if (mer >= RETRAIN_MER_DB || (found && !training_failed))
    pass->sync_misses = 0;
  else
    miss_sync(pass);
}

// --- Segment processing ---

// LMS over ADAPT_BLOCK symbols, starting at `first`.
static inline void adapt(FirstPass *pass, int first) {
  float gradient[ADAPT_BLOCK];
  for (int j = 0; j < ADAPT_BLOCK; j++)
    gradient[j] = pass->filter.step_size *
                  (pass->window.decisions[first + j] - pass->output[first + j]);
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
  DecidedSegment *output = atsc_queue_begin_write(pass->to_second_pass);
  output->info = (SegmentInfo){.restart = pass->processed == 1,
                               .has_new_taps = pass->has_new_taps,
                               .training_only = pass->training_fields > 0,
                               .skip_later_passes = pass->strong || pass->weak,
                               .weak = pass->weak,
                               .segment = pass->segment < 0 ? FIELD_SEGMENTS - 1
                                                            : pass->segment - 1,
                               .time = pass->time};
  memcpy(output->i, pass->window.i + from, sizeof output->i);
  memcpy(output->q, pass->window.q + from, sizeof output->q);
  memcpy(output->decisions, pass->window.decisions + from,
         sizeof output->decisions);
  memcpy(output->equalized, pass->output + from, sizeof output->equalized);
  if (pass->has_new_taps)
    send_taps(output, &pass->filter);
  pass->has_new_taps = false;
  atsc_queue_end_write(pass->to_second_pass);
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
  float *decisions = pass->window.decisions + HISTORY;
  memset(output, 0, SEGMENT_SYMBOLS * sizeof *output);
  for (int symbol = 0; symbol < SEGMENT_SYMBOLS; symbol += ADAPT_BLOCK)
    filter_forward(&pass->filter, window_at(&pass->window, HISTORY + symbol),
                   output + symbol);
  if (pass->segment < 0)
    return; // check_field_sync() has set the decisions
  for (int symbol = 0; symbol < SEGMENT_SYMBOLS; symbol++)
    decisions[symbol] = nearest_level(output[symbol]);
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
      set_decision(pass, &block, position, position, known[symbol]);
    else if (pass->segment >= 0)
      decode_symbol(pass, &block, trellis_coder(pass->segment, symbol),
                    position);
    else if (symbol < SEGMENT_SYMBOLS - TRELLIS_CODERS)
      set_decision(pass, &block, position, position,
                   equalized > 0 ? ATSC_SYNC_LEVEL
                                 : -ATSC_SYNC_LEVEL); // mode and reserved bits
    else
      set_decision(pass, &block, position, position, nearest_level(equalized));
    int from = symbol - ADAPT_DELAY - (ADAPT_BLOCK - 1);
    if (symbol % ADAPT_BLOCK == ADAPT_BLOCK - 1 &&
        (!pass->training_fields ||
         all_known(&pass->filter, pass->segment, from)))
      adapt(pass, HISTORY + from);
  }
  if (!pass->training_fields)
    atsc_filter_adapt_step_size(&pass->filter);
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

static void append_segment(FirstPass *pass, const SymbolSegment *input) {
  window_append(pass->window.i, input->i);
  window_append(pass->window.q, input->q);
  window_shift(pass->window.decisions);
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
// A sudden change of the signal level from one field to the next: as a share of
// it, and in standard deviations
#define MIN_LEVEL_CHANGE 0.2f
#define MIN_CHANGE_SIGMAS 5.0f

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
} LaterPass;

// A least-squares equalizer shrinks its output by the share of noise in it.
// This undoes that: the trellis decoder expects the nominal levels.
static float output_scale(const LaterPass *pass) {
  return 1.0f / (1.0f - fminf(pass->error_power / ATSC_DATA_POWER, MAX_NOISE));
}

static void equalize_again(LaterPass *pass) {
  const AtscFilter *filter = &pass->filter;
  for (int symbol = 0; symbol < SEGMENT_SYMBOLS; symbol += ADAPT_BLOCK) {
    FilterInput input = window_at(&pass->window, HISTORY + symbol);
    float output[ADAPT_BLOCK], gradient[ADAPT_BLOCK];
    filter_outputs(filter, input, output);
    for (int j = 0; j < ADAPT_BLOCK; j++)
      gradient[j] = filter->step_size * (input.decisions[j] - output[j]);
    memcpy(pass->equalized + symbol, output, sizeof output);
    if (!pass->info.training_only ||
        all_known(filter, pass->info.segment, symbol))
      filter_adapt(filter, input, gradient);
  }
  if (!pass->info.training_only)
    atsc_filter_adapt_step_size(&pass->filter);
}

// Mean squared error of the output, over the first `count` symbols of the
// current segment.
static float mean_error_power(const LaterPass *pass, int count) {
  const float *decisions = pass->window.decisions + HISTORY;
  float sum = 0;
  for (int k = 0; k < count; k++) {
    float error = decisions[k] - pass->equalized[k];
    sum += error * error;
  }
  return sum / (float)count;
}

// Look ahead to the next segment and equalize the current one. Returns false if
// there is none yet.
static bool run_later_pass(LaterPass *pass, const DecidedSegment *next) {
  if (next->info.restart) {
    pass->started = false;
    pass->sync_level = pass->sync_power = 0;
    memset(&pass->window, 0, sizeof pass->window);
  }
  window_append(pass->window.i, next->i);
  window_append(pass->window.q, next->q);
  window_append(pass->window.decisions, next->decisions);
  if (!pass->started)
    return false;
  if (!pass->info.skip_later_passes)
    equalize_again(pass);
  pass->error_power +=
      (mean_error_power(pass, SEGMENT_SYMBOLS) - pass->error_power) /
      ERROR_SEGMENTS;
  return true;
}

// Make the next segment the current one.
static void make_current(LaterPass *pass, const DecidedSegment *next) {
  pass->started = true;
  pass->info = next->info;
  memcpy(pass->equalized, next->equalized, sizeof pass->equalized);
  if (next->info.has_new_taps) {
    receive_taps(&pass->filter, next);
    pass->error_power = 1.0f;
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
  float soft_symbols[TRELLIS_WARMUP + TRELLIS_PERIOD + SEGMENT_ROWS]
                    [TRELLIS_CODERS];
  TrellisWork work;
} DecisionGroup;

static void add_to_group(DecisionGroup *group, const DecidedSegment *input) {
  group->waiting[group->waiting_count++] = *input;
  if (input->info.segment < 0)
    return;
  int number = group->data_count++;
  float(*rows)[TRELLIS_CODERS] =
      group->soft_symbols + TRELLIS_WARMUP + number * SEGMENT_ROWS;
  for (int k = 0; k < SEGMENT_DATA; k++)
    rows[k / TRELLIS_CODERS][trellis_coder(number, SEGMENT_SYNC + k)] =
        input->equalized[SEGMENT_SYNC + k] * input->scale;
}

// Replace the decisions of the first pass.
static void decide_group(DecisionGroup *group) {
  TrellisWork *work = &group->work;
  memcpy(work->soft_symbols, group->soft_symbols, sizeof work->soft_symbols);
  // No bits are known yet: work->known_bit_cost stays 0.
  atsc_trellis_decode(work);
  int number = 0;
  for (int n = 0; n < group->waiting_count && number < GROUP_SEGMENTS; n++) {
    DecidedSegment *segment = &group->waiting[n];
    if (segment->info.segment < 0)
      continue;
    for (int k = 0; k < SEGMENT_DATA; k++)
      segment->decisions[SEGMENT_SYNC + k] =
          work->levels[number * SEGMENT_ROWS + k / TRELLIS_CODERS]
                      [trellis_coder(number, SEGMENT_SYNC + k)];
    number++;
  }
}

// === All passes ===

struct AtscEqualizer {
  AtscQueue to_second_pass, to_third_pass;
  FirstPass first;
  // Each in cache lines of its own, since they belong to different threads.
  _Alignas(64) LaterPass second;
  _Alignas(64) LaterPass third;
  DecisionGroup group;
  bool restart; // the next data segment for the FEC is the first one
};

AtscEqualizer *atsc_equalizer_create(AtscReceiver *receiver) {
  AtscEqualizer *equalizer = atsc_aligned_alloc(sizeof *equalizer);
  if (!equalizer)
    return NULL;
  memset(equalizer, 0, sizeof *equalizer);
  equalizer->first.receiver = receiver;
  equalizer->first.to_second_pass = &equalizer->to_second_pass;
  if (!atsc_queue_init(&equalizer->to_second_pass, 256, 16,
                       sizeof(DecidedSegment)) ||
      !atsc_queue_init(&equalizer->to_third_pass, 256, 16,
                       sizeof(DecidedSegment)) ||
      !atsc_filter_init(&equalizer->first.filter, 0) ||
      !atsc_filter_init(
          &equalizer->first.averaged_training[LONG_AVERAGE].filter, 0) ||
      !atsc_filter_init(
          &equalizer->first.averaged_training[SHORT_AVERAGE].filter, 0) ||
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
  atsc_queue_free(&equalizer->to_second_pass);
  atsc_queue_free(&equalizer->to_third_pass);
  atsc_filter_free(&equalizer->first.filter);
  for (int type = 0; type < AVERAGE_TYPES; type++)
    atsc_filter_free(&equalizer->first.averaged_training[type].filter);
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
    append_segment(pass, input);
    atsc_queue_end_read(&receiver->symbols);

    if (pass->buffered < 1) {
      pass->buffered++;
      continue;
    }
    check_field_sync(pass);
    if (pass->synced)
      equalize_first(pass);
  }
  atsc_queue_close(pass->to_second_pass);
  return NULL;
}

static void send_to_third_pass(AtscEqualizer *equalizer) {
  const LaterPass *pass = &equalizer->second;
  const SymbolWindow *window = &pass->window;
  DecidedSegment *output = atsc_queue_begin_write(&equalizer->to_third_pass);
  output->info = pass->info;
  output->scale = output_scale(pass);
  memcpy(output->i, window->i + HISTORY, sizeof output->i);
  memcpy(output->q, window->q + HISTORY, sizeof output->q);
  memcpy(output->decisions, window->decisions + HISTORY,
         sizeof output->decisions);
  memcpy(output->equalized, pass->equalized, sizeof output->equalized);
  if (pass->info.has_new_taps)
    send_taps(output, &pass->filter);
  atsc_queue_end_write(&equalizer->to_third_pass);
}

void *atsc_equalizer_run_second(void *arg) {
  AtscEqualizer *equalizer = ((AtscReceiver *)arg)->equalizer;
  DecidedSegment *input;
  while ((input = atsc_queue_begin_read(&equalizer->to_second_pass))) {
    if (run_later_pass(&equalizer->second, input))
      send_to_third_pass(equalizer);
    make_current(&equalizer->second, input);
    atsc_queue_end_read(&equalizer->to_second_pass);
  }
  atsc_queue_close(&equalizer->to_third_pass);
  return NULL;
}

// The power of the noise, when the symbols are at their nominal levels.
static float noise_power(const LaterPass *pass) {
  float signal = pass->sync_level * pass->sync_level;
  float noise = pass->sync_power - ATSC_SYNC_LEVEL * ATSC_SYNC_LEVEL * signal;
  return fmaxf(noise, 1e-3f) / fmaxf(signal, 1e-4f);
}

// On a weak signal many decisions are wrong, and those are always near the
// output: only against known symbols does the error show how weak it is.
static void measure_mer(AtscReceiver *receiver, LaterPass *pass) {
  const float *output = pass->equalized;
  const float *known = pass->window.decisions + HISTORY;
  const float energy = dot_product(known, known, SYNC_KNOWN);
  const float level = dot_product(output, known, SYNC_KNOWN) / energy;
  const float power = dot_product(output, output, SYNC_KNOWN) / SYNC_KNOWN;
  const float noise = power - level * level * energy / SYNC_KNOWN;
  const float change = level - pass->sync_level;
  // After a sudden change, the fields before it no longer count.
  const bool level_changed =
      fabsf(change) > MIN_LEVEL_CHANGE * pass->sync_level &&
      change * change * energy > MIN_CHANGE_SIGMAS * MIN_CHANGE_SIGMAS * noise;
  const bool is_first = pass->sync_power == 0;
  const float rate = is_first || level_changed ? 1.0f : 1.0f / MER_FIELDS;
  pass->sync_level += rate * change;
  pass->sync_power += rate * (power - pass->sync_power);
  atomic_store(&receiver->stats.mer_db,
               decibels(ATSC_DATA_POWER / noise_power(pass)));
}

static void send_soft(AtscReceiver *receiver) {
  AtscEqualizer *equalizer = receiver->equalizer;
  const LaterPass *pass = &equalizer->third;
  float scale = pass->info.weak ? 1.0f / fmaxf(pass->sync_level, 0.01f)
                                : output_scale(pass);
  SoftSegment *output = atsc_queue_begin_write(&receiver->soft_segments);
  output->restart = equalizer->restart;
  output->time = pass->info.time;
  equalizer->restart = false;
  for (int k = 0; k < SEGMENT_DATA; k++)
    output->soft_symbols[k] = pass->equalized[SEGMENT_SYNC + k] * scale;
  // Noise can change quickly: that of power lines comes in 120 bursts a second.
  output->noise =
      dot_product(output->soft_symbols, output->soft_symbols, SEGMENT_DATA) /
          SEGMENT_DATA -
      ATSC_DATA_POWER;
  atsc_queue_end_write(&receiver->soft_segments);
}

static void equalize_third(AtscReceiver *receiver,
                           const DecidedSegment *input) {
  AtscEqualizer *equalizer = receiver->equalizer;
  LaterPass *pass = &equalizer->third;
  if (run_later_pass(pass, input)) {
    if (pass->info.segment < 0)
      measure_mer(receiver, pass);
    else
      send_soft(receiver);
  }
  make_current(pass, input);
  equalizer->restart |= input->info.restart;
}

// Decide and equalize what is waiting. `keep_last` leaves the last segment,
// which was only there to look ahead, for the next group.
static void finish_group(AtscReceiver *receiver, bool keep_last) {
  DecisionGroup *group = &receiver->equalizer->group;
  int done = group->waiting_count - keep_last;
  bool skip_later_passes = true;
  for (int n = 0; n < done; n++)
    skip_later_passes =
        skip_later_passes && group->waiting[n].info.skip_later_passes;
  if (!skip_later_passes)
    decide_group(group);
  for (int n = 0; n < done; n++)
    equalize_third(receiver, &group->waiting[n]);

  if (keep_last)
    group->waiting[0] = group->waiting[done];
  group->waiting_count = group->data_count = keep_last;
  memmove(group->soft_symbols, group->soft_symbols + TRELLIS_PERIOD,
          (TRELLIS_WARMUP + SEGMENT_ROWS) * sizeof group->soft_symbols[0]);
}

void *atsc_equalizer_run_third(void *arg) {
  AtscReceiver *receiver = arg;
  AtscEqualizer *equalizer = receiver->equalizer;
  DecisionGroup *group = &equalizer->group;
  DecidedSegment *input;
  while ((input = atsc_queue_begin_read(&equalizer->to_third_pass))) {
    if (input->info.restart) {
      finish_group(receiver, false);
      memset(group->soft_symbols, 0, sizeof group->soft_symbols);
    }
    add_to_group(group, input);
    atsc_queue_end_read(&equalizer->to_third_pass);
    if (group->data_count > GROUP_SEGMENTS)
      finish_group(receiver, true);
  }
  finish_group(receiver, false);
  atsc_queue_close(&receiver->soft_segments);
  return NULL;
}
