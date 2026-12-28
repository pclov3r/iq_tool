/**
 * @file atsc_id_reader.c
 * @brief Reads the station ID from signals too weak to find any packet in.
 *
 * Far below the noise no packet can be told from another. But a lot is known
 * about the one with the program association table. Stations send it like
 * clockwork, about 12 times a second. Most count their programs up from 1 or 3,
 * at PIDs that follow from the numbers, and then there is only filler. And
 * a counter in the packet goes up by one each time.
 *
 * So first find the interval, by adding up how much each packet looks like such
 * a table. From then on only a short window around each time it is due matters.
 * Every packet in there is added to a sum, as far as it is likely to be the
 * table. Such a sum still has errors in almost every byte, but only the ID and
 * the version are really unknown, and the parity and the checksum depend on
 * them. So all of them can be tried: only the right ones fit everywhere.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
  // The table
  LAST_NUMBER = 63, // of a program
  FIRST_PID = 3,    // of the table of a program, times 16
  GUESSES = 2 * MOST_PROGRAMS,
  IDS = 1 << 16,
  VERSIONS = 32,

  // IDs are rated in blocks that fit into the first level cache. The lowest 8
  // bits of an ID are its row in the block, and the next 4 its column.
  ROWS = 256,
  COLUMNS = 16, // side by side, for SIMD
  BLOCK_IDS = ROWS * COLUMNS,

  // Packets that look like it: an empty one, any that ends with filler, and
  // those with the table of a program. The filler can start at many places.
  EMPTY = 0,
  FIRST_END = 20,
  END_STEP = 4,
  ENDS = 25,
  LOOKALIKES = 1 + 2 * ENDS,

  // Looking for the interval, in bins of a few packets
  PACKETS_PER_SECOND = 12894,
  BIN_PACKETS = 4,
  BINS_PER_SECOND = PACKETS_PER_SECOND / BIN_PACKETS,
  SHORTEST_INTERVAL = 480 / BIN_PACKETS, // 37 ms
  LONGEST_INTERVAL = 1440 / BIN_PACKETS, // 112 ms; A/53 allows 100
  JITTER = 5,                            // over which the tables spread out
  HISTORY = 40 * BINS_PER_SECOND,
  RECENT_HISTORY = 15 * BINS_PER_SECOND, // to follow a known interval
  FIRST_CHECK = 10 * PACKETS_PER_SECOND,
  CHECK_PACKETS = 5 * PACKETS_PER_SECOND,
  MOST_UNCLEAR_CHECKS = 4, // in a row, before starting over

  // Adding up
  WINDOW = 65,        // packets
  USUAL_WINDOWS = 10, // that the usual shares of lookalikes count for
  FIRST_READING = 32, // windows
  WINDOWS_PER_READING = 8,
  TRIED_GUESSES = 4,    // the best ones
  MOST_PER_INTERVAL = 2 // tables, some stations send more than one
};
#define MIN_CLARITY 7.0f       // of the interval, in standard deviations
#define MAX_SCORE 30.0f        // of a packet, so that none outweighs all others
#define USUAL_EMPTY_SHARE 0.2f // of all packets
#define USUAL_LOOKALIKE_SHARE 0.001f
#define SKIPPED_NUMBER_COST 4.0f // LLR, against such a list of programs
#define ODD_PROGRAM_COST 10.0f
// For an ID, the LLR from the checksum and the parity. With the wrong programs,
// another ID can lead as well, but it does not really fit.
#define MIN_LEAD 15.0f // over the second best ID
#define MIN_PROOF 20.0f

struct AtscIdReader {
  int64_t next_packet;

  float scores[HISTORY]; // how much each bin looks like the table, latest ones
  float ordered_scores[HISTORY];
  int64_t next_check;
  int unclear_checks;
  double interval; // packets, or 0 if it is not known
  double due;      // the middle of the present window

  float window[WINDOW][CODEWORD_BITS]; // confidence in each bit
  int windows;
  int64_t turn; // counts the intervals, also those without a window
  float seen_lookalikes[LOOKALIKES];

  // By guess: each number of programs, counted from 1 and from 3 on
  float fits[GUESSES];            // LLRs
  float seen_at[GUESSES][WINDOW]; // how often the table was in each place
  // The LLR of each bit. The counter in the packet is the same only every 16th
  // time, so there is one sum for each turn.
  float sums[GUESSES][COUNTERS][CODEWORD_BITS];
};

static int first_number(int guess) { return guess % 2 ? 3 : 1; }
static int program_count(int guess) { return guess / 2 + 1; }
static int list_end(int programs) {
  return PROGRAM_LIST_START + programs * PROGRAM_BYTES;
}

// --- What a packet looks like ---

// The LLR of a byte: the sum of log(1 + x) over its bits, where x is always
// small on a weak signal.
static float match_byte(const float *confidence, uint8_t value, uint8_t known) {
  float sum = 0;
  for (int bit = 0; bit < 8; bit++) {
    float one = (known >> (7 - bit) & 1) ? confidence[bit] : 0;
    float match = (value >> (7 - bit) & 1) ? one : -one;
    sum += match - match * match / 2;
  }
  return sum;
}

static float match_bytes(const float *confidence, const CommonByte *bytes,
                         int count) {
  float sum = 0;
  for (int k = 0; k < count; k++)
    sum += match_byte(confidence + k * 8, bytes[k].value, bytes[k].known);
  return sum;
}

// The LLR that there is only filler from each byte on
static void match_filler(const float confidence[CODEWORD_BITS],
                         float filler[PACKET_DATA + 1]) {
  filler[PACKET_DATA] = 0;
  for (int byte = PACKET_DATA - 1; byte >= 0; byte--)
    filler[byte] =
        filler[byte + 1] + match_byte(confidence + byte * 8, 0xff, 0xff);
}

// A program in the list: its number, and the usual PID of its own table
static void write_program(uint8_t entry[PROGRAM_BYTES], int number, int first) {
  int pid = (number - first + FIRST_PID) << 4;
  entry[0] = 0;
  entry[1] = (uint8_t)number;
  entry[2] = (uint8_t)(0xe0 | pid >> 8);
  entry[3] = (uint8_t)pid;
}

static void match_guesses(const float confidence[CODEWORD_BITS],
                          const float filler[PACKET_DATA + 1],
                          float fits[GUESSES]) {
  float start =
      match_bytes(confidence, atsc_program_table_start, PROGRAM_LIST_START);
  float lists[2] = {0, 0}; // counted from 1 and from 3 on
  for (int guess = 0; guess < GUESSES; guess++) {
    const int programs = program_count(guess), first = first_number(guess);
    const float *last = confidence + list_end(programs - 1) * 8;
    uint8_t entry[PROGRAM_BYTES];
    write_program(entry, first + programs - 1, first);
    for (int k = 0; k < PROGRAM_BYTES; k++)
      lists[guess % 2] += match_byte(last + k * 8, entry[k], 0xff);
    fits[guess] = start + lists[guess % 2] +
                  match_byte(confidence + LENGTH_BYTE * 8,
                             program_table_length(programs), 0xff) +
                  filler[list_end(programs) + CHECKSUM_BYTES];
  }
}

// The LLR of a lookalike instead of just any packet, given how common each kind
// is. Adds to how often they were seen.
static float match_lookalikes(const float confidence[CODEWORD_BITS],
                              const float filler[PACKET_DATA + 1],
                              const float shares[LOOKALIKES],
                              float seen[LOOKALIKES]) {
  static const CommonByte empty_start[] = {
      {0x1f, 0xff}, {0xff, 0xff}, {0x10, 0xf0}};
  static const CommonByte program_start[] = {
      {0x40, 0xff}, {0x00, 0x0f}, {0x10, 0xf0}, {0x00, 0xff}, // packet
      {0x02, 0xff}, {0xb0, 0xff}, {0x00, 0x00},               // table, length
      {0x00, 0xff}, {0x00, 0xe0},                             // number
      {0xc1, 0xc1}, {0x00, 0xff}, {0x00, 0xff}, // version, sections
      {0xe0, 0xff}, {0x00, 0x0f},               // PID of the clock
      {0xf0, 0xff}, {0x00, 0xe0}};              // length of the description
  enum {
    EMPTY_START = sizeof empty_start / sizeof *empty_start,
    PROGRAM_START = sizeof program_start / sizeof *program_start
  };
  float likely[LOOKALIKES], sum = 1;
  float program = expf(match_bytes(confidence, program_start, PROGRAM_START));
  likely[EMPTY] = expf(match_bytes(confidence, empty_start, EMPTY_START) +
                       filler[EMPTY_START]);
  for (int k = 0; k < ENDS; k++) {
    float rest = expf(filler[FIRST_END + k * END_STEP]);
    likely[1 + k] = rest;
    likely[1 + ENDS + k] = rest * program;
  }
  for (int kind = 0; kind < LOOKALIKES; kind++)
    sum += shares[kind] * (likely[kind] - 1);
  for (int kind = 0; kind < LOOKALIKES; kind++)
    seen[kind] += shares[kind] * likely[kind] / sum;
  return logf(sum);
}

static float usual_share(int kind) {
  return kind == EMPTY ? USUAL_EMPTY_SHARE : USUAL_LOOKALIKE_SHARE;
}

// --- The interval ---

static void score_packet(AtscIdReader *reader, int64_t packet,
                         const float confidence[CODEWORD_BITS]) {
  float filler[PACKET_DATA + 1], fits[GUESSES];
  float shares[LOOKALIKES], seen[LOOKALIKES] = {0};
  for (int kind = 0; kind < LOOKALIKES; kind++)
    shares[kind] = usual_share(kind);
  match_filler(confidence, filler);
  match_guesses(confidence, filler, fits);
  float lookalike = match_lookalikes(confidence, filler, shares, seen);
  float sum = 0;
  for (int guess = 0; guess < GUESSES; guess++)
    sum += expf(fits[guess] - lookalike) / GUESSES;

  // Start with empty bins, also where packets were left out.
  int64_t bin = (reader->next_packet + BIN_PACKETS - 1) / BIN_PACKETS;
  for (; bin <= packet / BIN_PACKETS; bin++)
    reader->scores[bin % HISTORY] = 0;
  reader->scores[packet / BIN_PACKETS % HISTORY] += fminf(sum, MAX_SCORE);
}

// Puts the latest scores in order, less their average, and each with those
// before it that belong to the same table. Returns how many there are.
static int order_scores(AtscIdReader *reader, int most) {
  float *ordered = reader->ordered_scores, sum = 0;
  int64_t end = reader->next_packet / BIN_PACKETS;
  int count = end < most ? (int)end : most;
  for (int bin = 0; bin < count; bin++)
    sum += ordered[bin] = reader->scores[(end - count + bin) % HISTORY];
  for (int bin = 0; bin < count; bin++)
    ordered[bin] -= sum / (float)count;
  for (int bin = count - 1; bin >= JITTER; bin--)
    for (int k = 1; k < JITTER; k++)
      ordered[bin] += ordered[bin - k];
  return count;
}

// The interval with the highest autocorrelation of the scores, in whole bins
static int find_rough_interval(const float *scores, int count) {
  float autocorrelation[LONGEST_INTERVAL + 1];
  int best = SHORTEST_INTERVAL;
  for (int interval = best; interval <= LONGEST_INTERVAL; interval++) {
    autocorrelation[interval] = 0;
    for (int bin = interval; bin < count; bin++)
      autocorrelation[interval] += scores[bin] * scores[bin - interval];
    if (autocorrelation[interval] > autocorrelation[best])
      best = interval;
  }
  // After twice the interval they are just as much alike.
  if (best / 2 >= SHORTEST_INTERVAL &&
      autocorrelation[best / 2] > 0.7f * autocorrelation[best])
    best /= 2;
  return best;
}

// Folds the scores: cuts them into pieces as long as the interval and adds
// those up, as astronomers do to find pulsars. Only with the right interval the
// tables all end up in the same place. Returns the highest sum.
static float fold_scores(const float *scores, int count, double interval,
                         int *place) {
  float sums[LONGEST_INTERVAL + JITTER] = {0};
  double phase = 0;
  for (int bin = 0; bin < count; bin++) {
    sums[(int)phase] += scores[bin];
    phase += 1;
    if (phase >= interval)
      phase -= interval;
  }
  *place = 0;
  for (int k = 1; k < (int)interval; k++)
    if (sums[k] > sums[*place])
      *place = k;
  return sums[*place];
}

static void reset_search(AtscIdReader *reader) {
  reader->interval = 0;
  reader->unclear_checks = 0;
  reader->windows = 0;
  memset(reader->seen_lookalikes, 0, sizeof reader->seen_lookalikes);
  memset(reader->fits, 0, sizeof reader->fits);
  memset(reader->seen_at, 0, sizeof reader->seen_at);
  memset(reader->sums, 0, sizeof reader->sums);
}

// Tries all intervals up to `most_wrong` from this one. Returns the highest
// sum, with its interval and its place in it.
static float find_exact_interval(const float *scores, int count,
                                 double most_wrong, double *interval,
                                 int *place) {
  const double from = *interval - most_wrong, to = *interval + most_wrong;
  const double step = *interval * JITTER / count; // moves the end by one table
  float highest = 0;
  for (double tried = from; tried <= to; tried += step) {
    int tried_place;
    float sum = fold_scores(scores, count, tried, &tried_place);
    if (sum > highest) {
      highest = sum;
      *place = tried_place;
      *interval = tried;
    }
  }
  return highest;
}

// Finds the interval. Once it is known, keeps it up to date, as few stations
// are really exact.
static void find_interval(AtscIdReader *reader) {
  const bool known = reader->interval > 0;
  const float *scores = reader->ordered_scores;
  int count = order_scores(reader, known ? RECENT_HISTORY : HISTORY), place = 0;
  double interval = known ? reader->interval / BIN_PACKETS
                          : find_rough_interval(scores, count);
  float highest =
      find_exact_interval(scores, count, known ? 0.5 : 2, &interval, &place);
  float power = 0;
  for (int bin = 0; bin < count; bin++)
    power += scores[bin] * scores[bin];
  if (highest < MIN_CLARITY * sqrtf(power / (float)interval)) {
    if (known && ++reader->unclear_checks == MOST_UNCLEAR_CHECKS)
      reset_search(reader);
    return;
  }
  reader->unclear_checks = 0;

  // When the table came last: the middle of the bins that were added up
  double last =
      reader->next_packet / BIN_PACKETS - count + place + 1 - JITTER / 2.0;
  last += floor((count - place) / interval) * interval;
  last *= BIN_PACKETS;
  // The turns go on as before.
  reader->due =
      known ? reader->due + remainder(last - reader->due, reader->interval)
            : last;
  reader->interval = interval * BIN_PACKETS;
}

// --- Adding up ---

// The next one, still without any packets
static void begin_window(AtscIdReader *reader) {
  reader->due += reader->interval;
  reader->turn++;
  memset(reader->window, 0, sizeof reader->window);
}

// How likely is the table in which place of the window, by each guess?
static void add_window(AtscIdReader *reader) {
  float fits[WINDOW][GUESSES], lookalikes[WINDOW], shares[LOOKALIKES];
  float packets = (float)(reader->windows + USUAL_WINDOWS) * WINDOW;
  for (int kind = 0; kind < LOOKALIKES; kind++)
    shares[kind] = (reader->seen_lookalikes[kind] +
                    usual_share(kind) * USUAL_WINDOWS * WINDOW) /
                   packets;
  for (int place = 0; place < WINDOW; place++) {
    const float *confidence = reader->window[place];
    float filler[PACKET_DATA + 1];
    match_filler(confidence, filler);
    match_guesses(confidence, filler, fits[place]);
    lookalikes[place] =
        match_lookalikes(confidence, filler, shares, reader->seen_lookalikes);
  }

  for (int guess = 0; guess < GUESSES; guess++) {
    float *seen_at = reader->seen_at[guess];
    float *sum = reader->sums[guess][reader->turn % COUNTERS];
    float probabilities[WINDOW], best = -INFINITY, total = 0;
    for (int place = 0; place < WINDOW; place++) {
      probabilities[place] =
          fits[place][guess] - lookalikes[place] +
          logf((seen_at[place] + 1) / (float)(reader->windows + WINDOW));
      best = fmaxf(best, probabilities[place]);
    }
    for (int place = 0; place < WINDOW; place++)
      total += probabilities[place] = expf(probabilities[place] - best);
    reader->fits[guess] += best + logf(total);
    for (int place = 0; place < WINDOW; place++) {
      float probability = probabilities[place] / total;
      seen_at[place] += probability;
      // The LLR of a bit is about twice the confidence in it.
      for (int bit = 0; bit < CODEWORD_BITS; bit++)
        sum[bit] += 2 * probability * reader->window[place][bit];
    }
  }
  reader->windows++;
}

// The guess that fits best, or second best, and so on
static int ranked_guess(const AtscIdReader *reader, int rank) {
  bool taken[GUESSES] = {false};
  int best;
  do {
    best = -1;
    for (int guess = 0; guess < GUESSES; guess++)
      if (!taken[guess] &&
          (best < 0 || reader->fits[guess] > reader->fits[best]))
        best = guess;
    taken[best] = true;
  } while (rank-- > 0);
  return best;
}

// The sum of all turns, if the counter in the packet started like this and went
// up by `step` each time. The code is linear: a certain change of the counter
// always flips the same bits.
static void combine_counters(const AtscIdReader *reader, int guess, int counter,
                             int step, float llr[CODEWORD_BITS]) {
  memset(llr, 0, CODEWORD_BITS * sizeof *llr);
  for (int turn = 0; turn < COUNTERS; turn++) {
    const float *sum = reader->sums[guess][turn];
    uint8_t flips[SEGMENT_BYTES] = {
        [PACKET_HEADER - 1] = (uint8_t)((counter + turn * step) % COUNTERS)};
    atsc_rs_parity(flips, flips + PACKET_DATA);
    for (int bit = 0; bit < CODEWORD_BITS; bit++)
      llr[bit] += bit_at(flips, bit) ? -sum[bit] : sum[bit];
  }
}

// --- Reading ---

// The LLR that these bytes are there, and not just any others. A clear bit that
// is wrong counts more than one that is right.
static float compare_bytes(const float *llr, const uint8_t *bytes, int count) {
  float sum = 0;
  for (int bit = 0; bit < count * 8; bit++)
    sum += logf(2 / (1 + expf(bit_at(bytes, bit) ? -llr[bit] : llr[bit])));
  return sum;
}

// Which programs there are. Some numbers can be left out, and a few stations
// have programs in any order.
static void read_programs(const float llr[CODEWORD_BITS], int guess,
                          uint8_t codeword[SEGMENT_BYTES]) {
  const int first = first_number(guess);
  int expected = first;
  for (int k = 0; k < program_count(guess); k++) {
    const float *bits = llr + list_end(k) * 8;
    uint8_t *entry = codeword + list_end(k), tried[PROGRAM_BYTES];
    float best = -INFINITY;
    for (int number = expected; number <= LAST_NUMBER; number++) {
      write_program(tried, number, first);
      float fit = compare_bytes(bits, tried, PROGRAM_BYTES) -
                  (number == expected ? 0 : SKIPPED_NUMBER_COST);
      if (fit > best) {
        best = fit;
        memcpy(entry, tried, sizeof tried);
      }
    }
    write_program(tried, 0, FIRST_PID);
    for (int bit = 0; bit < 8; bit++) {
      tried[1] |= (uint8_t)((bits[1 * 8 + bit] > 0) << (7 - bit));
      tried[3] |= (uint8_t)((bits[3 * 8 + bit] > 0) << (7 - bit));
    }
    if (compare_bytes(bits, tried, PROGRAM_BYTES) - ODD_PROGRAM_COST > best)
      memcpy(entry, tried, sizeof tried);
    expected = entry[1] + 1;
  }
}

// Completes a packet that has the list of programs in it.
static void write_table(uint8_t codeword[SEGMENT_BYTES], int programs, int id,
                        int version) {
  for (int byte = 0; byte < PROGRAM_LIST_START; byte++)
    codeword[byte] = atsc_program_table_start[byte].value;
  codeword[LENGTH_BYTE] = program_table_length(programs);
  codeword[LENGTH_BYTE + 1] = (uint8_t)(id >> 8);
  codeword[LENGTH_BYTE + 2] = (uint8_t)id;
  codeword[LENGTH_BYTE + 3] |= (uint8_t)(version << 1);
  const int end = list_end(programs);
  uint32_t checksum = atsc_crc32(codeword + SECTION_START, end - SECTION_START);
  for (int k = 0; k < CHECKSUM_BYTES; k++)
    codeword[end + k] = (uint8_t)(checksum >> (24 - 8 * k));
  memset(codeword + end + CHECKSUM_BYTES, 0xff,
         (size_t)(PACKET_DATA - end - CHECKSUM_BYTES));
  atsc_rs_parity(codeword, codeword + PACKET_DATA);
}

// Which bits of the ID flip a bit of the codeword, and the LLR of that bit as
// it is with ID 0
typedef struct {
  uint16_t flipped_by;
  float llr;
} IdBit;

// The LLR counts as negative if the ID flips the bit an odd number of times.
static float id_sign(int flipped_by, int id) {
  return __builtin_parity((unsigned)(flipped_by & id)) ? -1.0f : 1.0f;
}

// Replaces the values in each column by their sums, one for each row. In each,
// a value counts with the sign for its own row and that one, see id_sign().
// This is the fast Walsh-Hadamard transform.
static void add_with_signs(float values[BLOCK_IDS]) {
  for (int half = BLOCK_IDS / 2; half >= COLUMNS; half /= 2)
    for (int first = 0; first < BLOCK_IDS; first += 2 * half) {
      float *restrict lower = values + first, *restrict upper = lower + half;
      for (int k = 0; k < half; k++) {
        float sum = lower[k] + upper[k];
        upper[k] = lower[k] - upper[k];
        lower[k] = sum;
      }
    }
}

static float highest_value(const float values[BLOCK_IDS]) {
  float highest[COLUMNS];
  memcpy(highest, values, sizeof highest);
  for (int first = COLUMNS; first < BLOCK_IDS; first += COLUMNS)
    for (int k = 0; k < COLUMNS; k++)
      highest[k] =
          values[first + k] > highest[k] ? values[first + k] : highest[k];
  for (int k = 1; k < COLUMNS; k++)
    highest[0] = fmaxf(highest[0], highest[k]);
  return highest[0];
}

// Adds up the LLRs for each ID of a block.
static void rate_ids(const IdBit *bits, int count, int block,
                     float fits[BLOCK_IDS]) {
  float signs[COLUMNS][COLUMNS];
  for (int flips = 0; flips < COLUMNS; flips++)
    for (int column = 0; column < COLUMNS; column++)
      signs[flips][column] = id_sign(flips, column);

  memset(fits, 0, BLOCK_IDS * sizeof *fits);
  for (int k = 0; k < count; k++) {
    const int flipped_by = bits[k].flipped_by;
    const float llr = bits[k].llr * id_sign(flipped_by, block * BLOCK_IDS);
    const float *sign = signs[flipped_by / ROWS % COLUMNS];
    float *row = fits + flipped_by % ROWS * COLUMNS;
    for (int column = 0; column < COLUMNS; column++)
      row[column] += sign[column] * llr;
  }
  add_with_signs(fits);
}

// The table that fits best of all that were tried, and how well the second best
// fits
typedef struct {
  float best, second;
  int id, version, counter;
} Ranking;

// Tries all IDs with one version and counter.
static void rank_ids(Ranking *ranking, const IdBit *bits, int count,
                     int version, int counter) {
  for (int block = 0; block < IDS / BLOCK_IDS; block++) {
    float fits[BLOCK_IDS];
    rate_ids(bits, count, block, fits);
    float highest = highest_value(fits);
    if (highest > ranking->best) {
      int place = 0;
      while (fits[place] < highest)
        place++;
      const int row = place / COLUMNS, column = place % COLUMNS;
      ranking->second = ranking->best;
      ranking->best = highest;
      ranking->id = block * BLOCK_IDS + column * ROWS + row;
      ranking->version = version;
      ranking->counter = counter;
      fits[place] = -INFINITY;
      highest = highest_value(fits);
    }
    ranking->second = fmaxf(ranking->second, highest);
  }
}

// Tries all IDs, versions and counters. Returns whether one is surely right.
static bool read_table(AtscIdReader *reader, int guess, int step,
                       uint8_t table[PACKET_DATA]) {
  const int programs = program_count(guess), end = list_end(programs);
  float llr[CODEWORD_BITS];
  uint8_t codeword[SEGMENT_BYTES], changed[SEGMENT_BYTES];
  combine_counters(reader, guess, 0, step, llr);
  read_programs(llr, guess, codeword);

  // The bits of the ID that flip each bit of the codeword
  uint16_t flipped_by[CODEWORD_BITS] = {0};
  write_table(codeword, programs, 0, 0);
  memcpy(changed, codeword, sizeof changed);
  for (int id = 1; id < IDS; id *= 2) {
    write_table(changed, programs, id, 0);
    for (int bit = 0; bit < CODEWORD_BITS; bit++)
      if (bit_at(changed, bit) != bit_at(codeword, bit))
        flipped_by[bit] |= (uint16_t)id;
  }

  Ranking ranking = {.best = -INFINITY, .second = -INFINITY};
  for (int counter = 0; counter < COUNTERS; counter++) {
    combine_counters(reader, guess, counter, step, llr);
    for (int version = 0; version < VERSIONS; version++) {
      write_table(codeword, programs, 0, version);
      // Most bits are the same for all IDs. The first one here is their sum.
      IdBit bits[1 + CODEWORD_BITS] = {{0}};
      int count = 1;
      for (int bit = 0; bit < CODEWORD_BITS; bit++) {
        IdBit *target = flipped_by[bit] ? &bits[count++] : &bits[0];
        target->flipped_by = flipped_by[bit];
        target->llr += (bit_at(codeword, bit) ? llr[bit] : -llr[bit]) / 2;
      }
      rank_ids(&ranking, bits, count, version, counter);
    }
  }
  write_table(codeword, programs, ranking.id, ranking.version);
  memcpy(table, codeword, PACKET_DATA);
  combine_counters(reader, guess, ranking.counter, step, llr);
  float proof = compare_bytes(llr + end * 8, codeword + end, CHECKSUM_BYTES) +
                compare_bytes(llr + PACKET_DATA * 8, codeword + PACKET_DATA,
                              PARITY_BYTES);
  return ranking.best - ranking.second > MIN_LEAD && proof > MIN_PROOF;
}

// --- Interface ---

bool atsc_id_reader_add(AtscIdReader *reader, int64_t packet,
                        const float confidence[CODEWORD_BITS],
                        uint8_t table[PACKET_DATA]) {
  if (packet < reader->next_packet) { // after a gap
    reset_search(reader);
    reader->next_packet = 0;
    reader->next_check = FIRST_CHECK;
  }
  score_packet(reader, packet, confidence);
  reader->next_packet = packet + 1;
  if (reader->next_packet >= reader->next_check) {
    reader->next_check = reader->next_packet + CHECK_PACKETS;
    find_interval(reader);
  }
  if (reader->interval == 0)
    return false;

  int64_t start = (int64_t)reader->due - WINDOW / 2;
  while (start + WINDOW <= packet) { // this one was missed
    begin_window(reader);
    start = (int64_t)reader->due - WINDOW / 2;
  }
  if (packet < start)
    return false;
  memcpy(reader->window[packet - start], confidence, sizeof reader->window[0]);
  if (packet < start + WINDOW - 1)
    return false;
  add_window(reader);
  begin_window(reader);

  // It takes a while to read, so only try one possibility at a time.
  if (reader->windows < FIRST_READING ||
      reader->windows % WINDOWS_PER_READING != 0)
    return false;
  int reading = (reader->windows - FIRST_READING) / WINDOWS_PER_READING;
  int guess = ranked_guess(reader, reading % TRIED_GUESSES);
  int step = 1 + reading / TRIED_GUESSES % MOST_PER_INTERVAL;
  return read_table(reader, guess, step, table);
}

AtscIdReader *atsc_id_reader_create(void) {
  AtscIdReader *reader = calloc(1, sizeof *reader);
  if (reader)
    reader->next_check = FIRST_CHECK;
  return reader;
}

void atsc_id_reader_destroy(AtscIdReader *reader) { free(reader); }
