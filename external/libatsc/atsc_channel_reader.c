/**
 * @file atsc_channel_reader.c
 * @brief Reads the channels from signals too weak to find any packet in.
 *
 * Like the station ID, the virtual channel table comes at a fixed interval, so
 * once that is known only a short window around each time it is due matters.
 * But this table is much longer, and hardly anything of it is known before.
 *
 * It takes several packets, some stations send others in between, and how far
 * one is from the next varies, at some stations by a hundred packets. So each
 * window is searched for all of them at once. How long the table is shows only
 * later: every length that is possible is a candidate with sums of its own, and
 * the one whose sums look most like a channel table leads. Empty packets can
 * look like the start of a table, so those that a station uses are learned.
 *
 * The contents of the table are the same in each copy, but not the parity, as
 * it depends on a counter in the packet. That goes up by about the same number
 * from one copy to the next, which is enough to find the counters of all copies
 * together. Then the parity adds up too and can repair the contents. A result
 * only counts if the checksum of the table is right.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_internal.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
  // The table and the packets it takes
  MOST_PARTS = 4,
  FIRST_PART_BYTES = PACKET_DATA - SECTION_START,
  NEXT_PART_BYTES = PACKET_DATA - PACKET_HEADER,
  MOST_TABLE_BYTES = FIRST_PART_BYTES + (MOST_PARTS - 1) * NEXT_PART_BYTES,

  STREAM_ID = 3,          // in the header of the table
  CHANNEL_STREAM_ID = 22, // in each channel

  // Its channels. Some have a descriptor with a longer name before the list of
  // streams.
  NAME_HEADER = 10,
  SHORTEST_NAME = 4,
  LONGEST_NAME = 32,
  NAME_LENGTHS = LONGEST_NAME - SHORTEST_NAME + 1,
  CHANNEL_FORMS = MOST_STREAMS * (1 + NAME_LENGTHS),
  MOST_CHANNEL_BYTES =
      CHANNEL_BYTES + NAME_HEADER + LONGEST_NAME + MOST_STREAM_LIST,
  // One more channel after the longest table, so that none has to be cut off
  LAYOUT_BYTES = MOST_TABLE_BYTES + 2 * MOST_CHANNEL_BYTES,

  // Looking for the interval, in bins of a few packets
  BIN_PACKETS = 8,
  SHORTEST_INTERVAL = 2580 / BIN_PACKETS, // 200 ms
  LONGEST_INTERVAL = 5280 / BIN_PACKETS,  // 409 ms; A/65 allows 400
  EXACT_SPREAD = 3, // of the tables of a station that is exact
  LOOSE_SPREAD = 7 * EXACT_SPREAD,
  FEWEST_ROWS = 64, // of one interval each
  MOST_ROWS = 1024,
  HISTORY = MOST_ROWS * (LONGEST_INTERVAL + 1),
  PACKETS_PER_STEP = 512, // of the search
  MOST_REJECTED = 16,     // intervals to remember

  // Adding up
  EXACT_WINDOW = 49, // packets in which the first part is expected
  LOOSE_WINDOW = 257,
  REACH = 96, // most packets from one part to the next
  MOST_PLACES = LOOSE_WINDOW + (MOST_PARTS - 1) * REACH, // for the last part
  LENGTH_STEP = 23, // so that a part is a whole number of steps
  SHORTEST_TABLE = 3 * LENGTH_STEP,
  CANDIDATES = (MOST_TABLE_BYTES + 1 - SHORTEST_TABLE) / LENGTH_STEP,
  FIRST_CHECK = 192, // windows
  FIRST_READING = 64,
  WINDOWS_PER_READING = 8,

  // Finding the counters
  MOST_COPIES = 4096,
  FORGOTTEN_COPIES = 1024, // at once, the oldest
  FEWEST_COPIES = 96,
  TRIED_COPIES = 400,
  TRIED_ROUNDS = 40,
  REFINING_ROUNDS = 6,
  MOST_BITS = MOST_PARTS * VARYING_BITS, // that vary, of all parts

  KEPT_READINGS = 4, // of each part

  // Learning the usual packets
  USUAL_PACKETS = 2,
  LEARNING_STEP = 256,    // packets
  LEARNING_TIME = 1 << 16 // packets that they are learned from
};
// Packets per second, one for each data segment
#define PACKET_RATE                                                            \
  (ATSC_SYMBOL_RATE / SEGMENT_SYMBOLS * FIELD_SEGMENTS / (FIELD_SEGMENTS + 1))
// Of the video. Its packets make for many false intervals.
#define HALF_FRAME (PACKET_RATE * 1001 / 60000) // packets
#define MIN_CLARITY 6.0f // of the interval, in standard deviations
// How much an interval may differ from the same one found again, in packets
#define EXACT_CHANGE 0.5
#define LOOSE_CHANGE 4.0
// Closer than this to half a frame or some of them, or to one that was
// rejected, it does not count.
#define NEAR_FRAME 2.0
#define NEAR_REJECTED 3.0
#define MIN_LOOSE_SHARE 0.6f   // of the exact clarity; an exact station has 0.4
#define MAX_SCORE 20.0f        // of a packet, so that none outweighs all others
#define SCORE_PACKETS 16384.0f // that the averages are from
#define FILLER_SHARE 0.02f     // of the packets around the table
#define FIRST_USUAL_SHARE 0.05f // of all packets
#define MIN_SHARE 0.001f        // so that none is ruled out
// Of the channels: those with a longer name, and the last ones of a table. And
// how common it is that nothing known follows.
#define LONG_NAME_SHARE 0.2f
#define LAST_SHARE 0.2f
#define UNKNOWN_SHARE 0.01f
#define MIN_PROBABILITY 1e-4f // to be worth following
#define MAX_FILLER_LLR 10.0f  // for a table: any packet can end with filler
#define MIN_FIT 200.0f        // of the sums to a channel table
#define MIN_FIT_SHARE 0.8f    // of the best fit so far; it should only grow
#define MIN_LLR -100.0f       // that the windows hold what is expected
#define LLR_WINDOWS 512.0f    // that this is about
// How much of the time a table is late corrects when the next one is due
#define DUE_GAIN (1.0 / 16)
#define INTERVAL_GAIN (1.0 / 1024)
#define VARYING_SCALE 48.0f           // of the stored LLRs of varying bits
#define CERTAIN 50.0f                 // LLR
#define MIN_COUNTER_PROBABILITY 1e-3f // to be worth adding
// For a random start: how often the counter goes up by a certain number, by one
// more, and by any other
#define USUAL_STEP_SHARE 0.55f
#define NEXT_STEP_SHARE 0.35f
#define OTHER_STEP_SHARE 0.10f
#define FIRST_TRUST 0.15f    // in counters that are only a guess
#define MIN_TRIED_SHARE 0.7f // of the best LLR, to be worth refining

// What to expect of a table, and how well its bytes fit
typedef struct {
  float confidence[LAYOUT_BYTES * 8]; // in each bit; none after the table
  // The LLR of each piece of a table, by the byte it starts at
  float channel[LAYOUT_BYTES]; // but for the length of its descriptors
  float name[LAYOUT_BYTES];    // the header of a longer one, but for lengths
  float streams[MOST_STREAMS][LAYOUT_BYTES]; // the list, by how many
  float end[LAYOUT_BYTES];
  float number[LAYOUT_BYTES][128];    // each value of a single byte
  float characters[LAYOUT_BYTES + 1]; // that all bytes before can be text
  // The LLR of all that can follow from each byte on
  float rest[LAYOUT_BYTES];
  float probabilities[LAYOUT_BYTES]; // that a channel or the end is there
  float expected[LAYOUT_BYTES * 8];  // confidence in each bit
} Layout;

// The table, if it has one of these lengths, and the packet that follows it
typedef struct {
  int shortest, longest; // bytes
  int parts;
  float prior[MOST_PARTS][PACKET_BITS];    // LLRs before any copy
  float sums[MOST_PARTS][CODEWORD_BITS];   // and from the copies
  float expected[MOST_PARTS][PACKET_BITS]; // the confidence from both
  float seen_at[LOOSE_WINDOW];             // how often it was in each place
  float seen_after[MOST_PARTS - 1][REACH]; // each part, after the one before
  float windows, followed; // how often the same packet followed the table
  float llr;               // of it, in the latest windows
  double place;            // in the last window
  float fit;               // of the sums to a channel table
} Candidate;

// The counters of the copies, as one of the possible solutions has them
typedef struct {
  float probabilities[MOST_COPIES][COUNTERS];
  float steps[COUNTERS]; // how often it goes up by how much
  float llr;
} CounterSolution;

typedef struct {
  double interval, due; // packets
  float clarity;
} Schedule;

// A packet that a station sends all the time, such as an empty one
typedef struct {
  float expected[PACKET_BITS]; // confidence in each bit
  float sums[PACKET_BITS];     // LLRs from the packets like it
  float count, share;          // how many those are, and of all packets
} UsualPacket;

// How well a station keeps to its schedule: within some 20 packets, or 100
typedef enum { EXACT, LOOSE, TIMINGS } Timing;

struct AtscChannelReader {
  int64_t next_packet;
  float typical[MOST_TABLE_BYTES * 8]; // what to expect of any table
  float typical_first[PACKET_BITS];    // and of its first packet

  float scores[HISTORY]; // how much each bin looks like a table, latest ones
  UsualPacket usual[USUAL_PACKETS];
  int64_t learned_packets;
  float average_score,
      average_probability; // of a packet, and that it is no filler
  float rows[2][HISTORY];
  int search_step; // the interval to try next, in bins
  Schedule found[TIMINGS], last_found[TIMINGS]; // the clearest of a search
  double rejected[MOST_REJECTED];
  int rejections;

  double interval;                          // packets, or 0 if it is not known
  double due;                               // the middle of the present window
  int first_places;                         // of the window, for the first part
  int64_t window_number;                    // counts the missed ones too
  float window[MOST_PLACES][CODEWORD_BITS]; // confidence in each bit
  float background[MOST_PLACES];
  int windows;
  Candidate candidates[CANDIDATES];
  int leader;
  float best_fit;
  Layout layout;

  int copies;
  int64_t window_numbers[MOST_COPIES];
  int8_t varying[MOST_COPIES][MOST_PARTS][VARYING_BITS];
  CounterSolution counters, tried;
  float fits[MOST_COPIES][COUNTERS], forward[MOST_COPIES][COUNTERS];
  // How each counter in the first part changes the varying bits of all parts,
  // compared to a counter of 0
  float signs[COUNTERS][MOST_PARTS][VARYING_BITS];
  uint32_t random;

  uint8_t readings[MOST_PARTS][KEPT_READINGS][NEXT_PART_BYTES];
  float confidence; // how much of the table is known
};

// --- Parts ---

// The first byte of the table in each part, and that byte in the packet
static int part_start(int part) {
  return part == 0 ? 0 : FIRST_PART_BYTES + (part - 1) * NEXT_PART_BYTES;
}
static int part_header(int part) {
  return part == 0 ? SECTION_START : PACKET_HEADER;
}

// The LLR that some bits are as expected, where the confidence is small
static float match_expected(const float *restrict expected,
                            const float *restrict confidence) {
  float sum = 0;
  for (int bit = 0; bit < PACKET_BITS; bit++) {
    float match = expected[bit] * confidence[bit];
    sum += match - match * match / 2;
  }
  return sum;
}

// --- The layout of a table ---

static const CommonByte COMMON_NAME[NAME_HEADER] = {
    {0xa0, 0xff}, {0x00, 0xc0},               // descriptor, length
    {0x01, 0xff},                             // one language
    {0x60, 0xe0}, {0x60, 0xe0}, {0x60, 0xe0}, // which
    {0x01, 0xff}, {0x00, 0xff}, {0x00, 0xff}, // one segment, not compressed
    {0x00, 0xc0}};                            // length of the text

typedef struct {
  int streams, characters; // of the longer name, if there is one
} ChannelForm;

static ChannelForm channel_form(int index) {
  int name = index / MOST_STREAMS;
  return (ChannelForm){.streams = 1 + index % MOST_STREAMS,
                       .characters = name ? SHORTEST_NAME + name - 1 : 0};
}

static int name_bytes(ChannelForm form) {
  return form.characters > 0 ? NAME_HEADER + form.characters : 0;
}

static int descriptor_bytes(ChannelForm form) {
  return name_bytes(form) + STREAM_LIST_START + form.streams * STREAM_BYTES;
}

static int channel_bytes(ChannelForm form) {
  return CHANNEL_BYTES + descriptor_bytes(form);
}

static float form_share(ChannelForm form) {
  static const float by_streams[MOST_STREAMS] = {0.05f, 0.60f, 0.22f, 0.08f};
  return (1 - LAST_SHARE) * by_streams[form.streams - 1] *
         (form.characters > 0 ? LONG_NAME_SHARE / NAME_LENGTHS
                              : 1 - LONG_NAME_SHARE);
}

static float match_byte(const Layout *layout, int byte, uint8_t value,
                        uint8_t known) {
  float sum = 0;
  for (int bit = 0; bit < 8; bit++)
    if (bit_at(&known, bit)) {
      float one = KNOWN_CONFIDENCE * layout->confidence[byte * 8 + bit];
      sum += logf(1 + (bit_at(&value, bit) ? one : -one));
    }
  return sum;
}

static float match_bytes(const Layout *layout, int byte,
                         const CommonByte *common, int count) {
  float sum = 0;
  for (int k = 0; k < count; k++)
    sum += match_byte(layout, byte + k, common[k].value, common[k].known);
  return sum;
}

static void expect_byte(Layout *layout, int byte, uint8_t value, uint8_t known,
                        float probability) {
  for (int bit = 0; bit < 8; bit++)
    if (bit_at(&known, bit))
      layout->expected[byte * 8 + bit] +=
          bit_at(&value, bit) ? probability : -probability;
}

static void expect_bytes(Layout *layout, int byte, const CommonByte *common,
                         int count, float probability) {
  for (int k = 0; k < count; k++)
    expect_byte(layout, byte + k, common[k].value, common[k].known,
                probability);
}

// How well every piece of a table fits at every byte. The last channel has to
// end where the table then has one of the lengths of the candidate.
static void match_pieces(Layout *layout, const Candidate *candidate,
                         const CommonByte channel[CHANNEL_BYTES - 1]) {
  CommonByte lists[MOST_STREAMS][MOST_STREAM_LIST];
  for (int streams = 1; streams <= MOST_STREAMS; streams++)
    atsc_common_streams(streams, lists[streams - 1]);
  const int filler_end = part_start(candidate->parts);
  float filler = 0;
  layout->characters[0] = 0;
  for (int byte = 0; byte < LAYOUT_BYTES; byte++)
    layout->characters[byte + 1] =
        layout->characters[byte] + match_byte(layout, byte, 0x00, 0x80);
  for (int byte = MOST_TABLE_BYTES - 1; byte >= SECTION_HEADER; byte--) {
    layout->channel[byte] =
        match_bytes(layout, byte, channel, CHANNEL_BYTES - 1);
    layout->name[byte] = match_bytes(layout, byte, COMMON_NAME, NAME_HEADER);
    for (int streams = 1; streams <= MOST_STREAMS; streams++)
      layout->streams[streams - 1][byte] =
          match_bytes(layout, byte, lists[streams - 1],
                      STREAM_LIST_START + streams * STREAM_BYTES);
    for (int value = 0; value < 128; value++)
      layout->number[byte][value] =
          match_byte(layout, byte, (uint8_t)value, 0x7f);

    const int length = byte + TABLE_END, field = length - 3;
    if (length < filler_end)
      filler += match_byte(layout, length, 0xff, 0xff);
    layout->end[byte] = -INFINITY;
    if (length >= candidate->shortest && length <= candidate->longest)
      layout->end[byte] = match_byte(layout, byte, 0xfc, 0xff) +
                          match_byte(layout, byte + 1, 0x00, 0xff) +
                          match_byte(layout, 1, (uint8_t)(field >> 8), 0x03) +
                          match_byte(layout, 2, (uint8_t)field, 0xff) +
                          fminf(filler, MAX_FILLER_LLR);
  }
}

static float match_channel(const Layout *layout, int start, ChannelForm form) {
  int byte = start + CHANNEL_BYTES;
  float sum =
      layout->channel[start] + layout->number[byte - 1][descriptor_bytes(form)];
  if (form.characters > 0) {
    const int text = byte + NAME_HEADER, end = text + form.characters;
    sum += layout->name[byte] + layout->number[byte + 1][name_bytes(form) - 2] +
           layout->number[text - 1][form.characters] + layout->characters[end] -
           layout->characters[text];
    byte = end;
  }
  return sum + layout->streams[form.streams - 1][byte];
}

// The language of a stream or a name is nearly always one of these.
static void expect_language(Layout *layout, int byte, float probability) {
  static const char LANGUAGES[][4] = {"eng", "spa", "\0\0"};
  enum { COUNT = sizeof LANGUAGES / sizeof *LANGUAGES };
  float likely[COUNT], total = 1; // for any other
  for (int k = 0; k < COUNT; k++) {
    float match = 0;
    for (int n = 0; n < 3; n++)
      match += match_byte(layout, byte + n, (uint8_t)LANGUAGES[k][n], 0xff);
    total += likely[k] = 20 * expf(fminf(match, 60));
  }
  for (int k = 0; k < COUNT; k++)
    for (int n = 0; n < 3; n++)
      expect_byte(layout, byte + n, (uint8_t)LANGUAGES[k][n], 0xff,
                  probability * likely[k] / total);
}

// Expects some bits of a byte to be like those of another, as far as that is
// known.
static void expect_same(Layout *layout, int byte, int other, uint8_t which,
                        float probability) {
  for (int bit = 0; bit < 8; bit++)
    if (bit_at(&which, bit))
      layout->expected[byte * 8 + bit] +=
          probability * layout->confidence[other * 8 + bit];
}

// The PIDs of the streams of a channel follow from each other: the clock (PCR)
// comes with the video, and most stations count up from there.
static void expect_streams(Layout *layout, int byte, int streams,
                           float probability) {
  enum { PID = 1, LANGUAGE = 3 }; // in the entry of a stream
  CommonByte list[MOST_STREAM_LIST];
  const int pcr_pid = byte + 2, video_pid = byte + STREAM_LIST_START + PID;
  expect_bytes(layout, byte, list, atsc_common_streams(streams, list),
               probability);
  expect_same(layout, pcr_pid, video_pid, 0x0f, 0.9f * probability);
  expect_same(layout, video_pid, pcr_pid, 0x0f, 0.9f * probability);
  expect_same(layout, pcr_pid + 1, video_pid + 1, 0xff, 0.9f * probability);
  expect_same(layout, video_pid + 1, pcr_pid + 1, 0xff, 0.9f * probability);
  for (int stream = 0; stream < streams; stream++) {
    const int entry = byte + STREAM_LIST_START + stream * STREAM_BYTES;
    expect_language(layout, entry + LANGUAGE, probability);
    if (stream == 0)
      continue;
    expect_same(layout, entry + PID, video_pid, 0x0f, 0.45f * probability);
    expect_same(layout, entry + PID + 1, video_pid + 1, 0xf0,
                0.45f * probability);
    expect_byte(layout, entry + PID + 1, (uint8_t)(3 + stream), 0x0f,
                0.8f * probability);
  }
}

static void expect_channel(Layout *layout, int start, ChannelForm form,
                           const CommonByte channel[CHANNEL_BYTES - 1],
                           float probability) {
  int byte = start + CHANNEL_BYTES;
  expect_bytes(layout, start, channel, CHANNEL_BYTES - 1, probability);
  expect_byte(layout, byte - 1, (uint8_t)descriptor_bytes(form), 0xff,
              probability);
  if (form.characters > 0) {
    const int text = byte + NAME_HEADER;
    expect_bytes(layout, byte, COMMON_NAME, NAME_HEADER, probability);
    expect_byte(layout, byte + 1, (uint8_t)(name_bytes(form) - 2), 0x3f,
                probability);
    expect_language(layout, byte + 3, probability);
    expect_byte(layout, text - 1, (uint8_t)form.characters, 0x3f, probability);
    for (int k = 0; k < form.characters; k++)
      expect_byte(layout, text + k, 0x00, 0x80, probability);
    byte = text + form.characters;
  }
  expect_streams(layout, byte, form.streams, probability);
}

static void expect_end(Layout *layout, const Candidate *candidate, int byte,
                       float probability) {
  const int length = byte + TABLE_END, field = length - 3;
  expect_byte(layout, 1, (uint8_t)(field >> 8), 0x03, probability);
  expect_byte(layout, 2, (uint8_t)field, 0xff, probability);
  expect_byte(layout, byte, 0xfc, 0xff, probability);
  expect_byte(layout, byte + 1, 0x00, 0xff, probability);
  for (int rest = length; rest < part_start(candidate->parts); rest++)
    expect_byte(layout, rest, 0xff, 0xff, probability);
}

// Goes through all ways to divide the table into channels, given the sums of a
// candidate. Leaves in the layout what to expect of the table then, and returns
// the LLR that it is a channel table.
static float find_layout(Layout *layout, const Candidate *candidate,
                         int stream_id) {
  CommonByte start[SECTION_HEADER], channel[CHANNEL_BYTES - 1];
  memcpy(start, atsc_channel_table_start + SECTION_START, sizeof start);
  memcpy(channel, atsc_channel_start, sizeof channel);
  if (stream_id >= 0) {
    const CommonByte id[2] = {{(uint8_t)(stream_id >> 8), 0xff},
                              {(uint8_t)stream_id, 0xff}};
    memcpy(start + STREAM_ID, id, sizeof id);
    memcpy(channel + CHANNEL_STREAM_ID, id, sizeof id);
  }
  memset(layout, 0, sizeof *layout);
  float headers = 0;
  for (int part = 0; part < candidate->parts; part++) {
    const float *sum = candidate->sums[part];
    const int header = part_header(part);
    for (int bit = 0; bit < header * 8; bit++)
      headers += logf(1 + to_confidence(candidate->prior[part][bit]) *
                              to_confidence(sum[bit]));
    for (int bit = header * 8; bit < PACKET_BITS; bit++)
      layout->confidence[(part_start(part) - header) * 8 + bit] =
          to_confidence(sum[bit]);
  }
  match_pieces(layout, candidate, channel);

  // From the end of the table to its start
  for (int byte = MOST_TABLE_BYTES - 1; byte >= SECTION_HEADER; byte--) {
    float sum = logf(UNKNOWN_SHARE);
    if (byte > SECTION_HEADER && layout->end[byte] > -INFINITY)
      sum = add_logs(sum, logf(LAST_SHARE) + layout->end[byte]);
    for (int index = 0; index < CHANNEL_FORMS; index++) {
      const ChannelForm form = channel_form(index);
      const int next = byte + channel_bytes(form);
      sum = add_logs(sum, logf(form_share(form)) +
                              match_channel(layout, byte, form) +
                              layout->rest[next]);
    }
    layout->rest[byte] = sum;
  }

  // And back, to see how likely each way is
  expect_bytes(layout, 0, start, SECTION_HEADER, 1);
  layout->probabilities[SECTION_HEADER] = 1;
  for (int byte = SECTION_HEADER; byte < MOST_TABLE_BYTES; byte++) {
    const float start_probability = layout->probabilities[byte],
                all = layout->rest[byte];
    if (start_probability < MIN_PROBABILITY)
      continue;
    if (byte > SECTION_HEADER && layout->end[byte] > -INFINITY)
      expect_end(layout, candidate, byte,
                 start_probability * LAST_SHARE *
                     expf(layout->end[byte] - all));
    for (int index = 0; index < CHANNEL_FORMS; index++) {
      const ChannelForm form = channel_form(index);
      const int next = byte + channel_bytes(form);
      float probability =
          start_probability * form_share(form) *
          expf(match_channel(layout, byte, form) + layout->rest[next] - all);
      if (probability < MIN_PROBABILITY)
        continue;
      expect_channel(layout, byte, form, channel, probability);
      layout->probabilities[next] += probability;
    }
  }
  // Some bits are expected for more than one reason.
  for (int bit = 0; bit < LAYOUT_BYTES * 8; bit++)
    layout->expected[bit] = fmaxf(fminf(layout->expected[bit], 1), -1);
  return headers + match_bytes(layout, 0, start, SECTION_HEADER) +
         layout->rest[SECTION_HEADER];
}

// --- Candidates ---

static void expect_header(float *prior, int part) {
  static const CommonByte NEXT_START[PACKET_HEADER] = {
      {0x1f, 0xdf}, {0xfb, 0xff}, {0x10, 0xf0}};
  const CommonByte *header = part == 0 ? atsc_channel_table_start : NEXT_START;
  const float llr = to_llr(KNOWN_CONFIDENCE);
  for (int bit = 0; bit < part_header(part) * 8; bit++)
    if (bit_at(&header[bit / 8].known, bit % 8))
      prior[bit] = bit_at(&header[bit / 8].value, bit % 8) ? llr : -llr;
}

static void update_expected(Candidate *candidate) {
  for (int part = 0; part < MOST_PARTS; part++) {
    for (int bit = 0; bit < PACKET_BITS; bit++)
      candidate->expected[part][bit] = to_confidence(
          candidate->prior[part][bit] + candidate->sums[part][bit]);
    // The counter is another one each time.
    memset(candidate->expected[part] + varying_bit(0), 0,
           COUNTER_BITS * sizeof(float));
  }
}

// A table of about this length: typical channels up to its end, and then filler
// up to the end of the packet
static void begin_candidate(Candidate *candidate, const float *typical,
                            int shortest, int places) {
  memset(candidate, 0, sizeof *candidate);
  candidate->shortest = shortest;
  candidate->longest = shortest + LENGTH_STEP - 1;
  candidate->parts = 1;
  while (part_start(candidate->parts) < candidate->longest)
    candidate->parts++;
  // The bits of the length field that are the same for all of these lengths
  const int field = candidate->shortest - 3;
  int differing = 0;
  for (int k = 1; k < LENGTH_STEP; k++)
    differing |= field ^ (field + k);
  for (int part = 0; part < candidate->parts; part++) {
    float *prior = candidate->prior[part];
    expect_header(prior, part);
    for (int bit = part_header(part) * 8; bit < PACKET_BITS; bit++) {
      const int byte = part_start(part) + bit / 8 - part_header(part);
      const int place = 8 * (2 - byte) + 7 - bit % 8; // in the length field
      float expected = byte < candidate->shortest  ? typical[byte * 8 + bit % 8]
                       : byte > candidate->longest ? 1
                                                   : 0;
      if (byte >= 1 && place >= 0 && place < 10)
        expected = differing >> place & 1 ? 0 : field >> place & 1 ? 1 : -1;
      prior[bit] = to_llr(KNOWN_CONFIDENCE * expected);
    }
  }
  for (int place = 0; place < places; place++)
    candidate->seen_at[place] =
        abs(place - places / 2) <= EXACT_WINDOW / 2 ? 1 : 0.25f;
  // Half of the stations send the parts right after each other.
  for (int part = 0; part < MOST_PARTS - 1; part++)
    for (int k = 0; k < REACH; k++)
      candidate->seen_after[part][k] = (k == 0 ? 5 : 0) + 5.0f / REACH;
  candidate->windows = 2; // as if it had followed one of two tables
  candidate->followed = 1;
  update_expected(candidate);
}

// --- Usual packets ---

// Many stations send lots of empty packets, each its own kind. They start as
// all ones and all zeros.
static void expect_usual_packets(AtscChannelReader *reader) {
  memset(reader->usual, 0, sizeof reader->usual);
  reader->learned_packets = 0;
  for (int k = 0; k < USUAL_PACKETS; k++) {
    reader->usual[k].share = FIRST_USUAL_SHARE;
    for (int bit = PACKET_HEADER * 8; bit < PACKET_BITS; bit++)
      reader->usual[k].expected[bit] =
          k == 0 ? KNOWN_CONFIDENCE : -KNOWN_CONFIDENCE;
  }
}

static void learn_usual_packets(AtscChannelReader *reader) {
  const bool is_full = reader->learned_packets >= LEARNING_TIME;
  const float learned =
      is_full ? LEARNING_TIME : (float)reader->learned_packets;
  const float kept = is_full ? 1 - (float)LEARNING_STEP / LEARNING_TIME : 1;
  for (int k = 0; k < USUAL_PACKETS; k++) {
    UsualPacket *usual = &reader->usual[k];
    usual->share = fmaxf(usual->count / learned, MIN_SHARE);
    usual->count *= kept;
    for (int bit = 0; bit < PACKET_BITS; bit++) {
      usual->expected[bit] = KNOWN_CONFIDENCE * to_confidence(usual->sums[bit]);
      usual->sums[bit] *= kept;
    }
  }
}

// The LLR that it is one of the usual packets. Also learns from it.
static float match_usual_packets(AtscChannelReader *reader,
                                 const float confidence[CODEWORD_BITS]) {
  float others = 1, matches[USUAL_PACKETS], sum = FLT_MIN;
  for (int k = 0; k < USUAL_PACKETS; k++)
    others -= reader->usual[k].share;
  for (int k = 0; k < USUAL_PACKETS; k++) {
    const float match = match_expected(reader->usual[k].expected, confidence);
    matches[k] = reader->usual[k].share / fmaxf(others, MIN_SHARE) *
                 expf(fminf(match, CERTAIN));
    sum += matches[k];
  }
  for (int k = 0; k < USUAL_PACKETS; k++) {
    const float probability = matches[k] / (1 + sum);
    reader->usual[k].count += probability;
    for (int bit = 0; bit < PACKET_BITS; bit++)
      reader->usual[k].sums[bit] += 2 * probability * confidence[bit];
  }
  if (++reader->learned_packets % LEARNING_STEP == 0)
    learn_usual_packets(reader);
  return logf(sum);
}

// --- The interval ---

// Filler and usual packets look much like the start of a table, but tell
// nothing about one. So they count as much as others do on average.
// `background` is the LLR that it is one of those.
static void score_packet(AtscChannelReader *reader, int64_t packet,
                         const float confidence[CODEWORD_BITS],
                         float background) {
  // Start with empty bins, also where packets were left out.
  int64_t bin = (reader->next_packet + BIN_PACKETS - 1) / BIN_PACKETS;
  if (bin < packet / BIN_PACKETS - HISTORY)
    bin = packet / BIN_PACKETS - HISTORY;
  for (; bin <= packet / BIN_PACKETS; bin++)
    reader->scores[bin % HISTORY] = 0;
  const float match =
      match_expected(reader->typical_first, confidence) - background;
  const float score = expf(fminf(match, logf(MAX_SCORE)));
  const float probability = expf(fminf(-background, 0)); // that it is no filler
  reader->average_score += (score - reader->average_score) / SCORE_PACKETS;
  reader->average_probability +=
      (probability - reader->average_probability) / SCORE_PACKETS;
  reader->scores[packet / BIN_PACKETS % HISTORY] +=
      score +
      (1 - probability) * reader->average_score / reader->average_probability;
}

// Puts the latest scores in order, less their average, and each with those
// before it that belong to the same table.
static void order_scores(const AtscChannelReader *reader, int count,
                         float *ordered) {
  const int64_t first = reader->next_packet / BIN_PACKETS - count;
  float sum = 0;
  for (int bin = 0; bin < count; bin++)
    sum += ordered[bin] = reader->scores[(first + bin) % HISTORY];
  for (int bin = 0; bin < count; bin++)
    ordered[bin] -= sum / (float)count;
  for (int bin = count - 1; bin >= EXACT_SPREAD; bin--)
    for (int k = 1; k < EXACT_SPREAD; k++)
      ordered[bin] += ordered[bin - k];
}

// Folds the scores by all intervals from the length of a row to one bin more,
// by adding pairs of rows, then pairs of those, and so on: the fast folding
// algorithm, also made for finding pulsars. The number of rows is a power of
// two. Returns the one of the two buffers that has the sums. There, each row is
// for a longer interval.
static const float *fast_fold_scores(float buffers[2][HISTORY], int rows,
                                     int length) {
  float *from = buffers[0], *to = buffers[1];
  for (int half = 1; half < rows; half *= 2) {
    for (int first = 0; first < rows; first += 2 * half)
      for (int k = 0; k < 2 * half; k++) {
        const float *restrict early = from + (first + k / 2) * length;
        const float *restrict late = from + (first + half + k / 2) * length;
        float *restrict sum = to + (first + k) * length;
        const int shift = (k + 1) / 2 % length;
        for (int n = 0; n < length - shift; n++)
          sum[n] = early[n] + late[n + shift];
        for (int n = length - shift; n < length; n++)
          sum[n] = early[n] + late[n + shift - length];
      }
    float *swap = from;
    from = to;
    to = swap;
  }
  return from;
}

static bool is_rejected(const AtscChannelReader *reader, double interval) {
  if (fabs(remainder(interval, HALF_FRAME)) < NEAR_FRAME)
    return true;
  for (int k = 0; k < MOST_REJECTED; k++)
    if (fabs(interval - reader->rejected[k]) < NEAR_REJECTED)
      return true;
  return false;
}

static int find_highest(const float *values, int count) {
  int highest = 0;
  for (int k = 1; k < count; k++)
    if (values[k] > values[highest])
      highest = k;
  return highest;
}

// Tries all intervals of `length` to `length` + 1 bins.
static void try_intervals(AtscChannelReader *reader, int length, int rows) {
  enum { MORE = LOOSE_SPREAD - EXACT_SPREAD };
  const int count = rows * length;
  const double first = (double)(reader->next_packet / BIN_PACKETS - count);
  float power = 0;
  int folded_rows = 1;
  while (folded_rows < rows)
    folded_rows *= 2;
  order_scores(reader, count, reader->rows[0]);
  for (int bin = 0; bin < count; bin++)
    power += reader->rows[0][bin] * reader->rows[0][bin];
  memset(reader->rows[0] + count, 0,
         (size_t)(folded_rows * length - count) * sizeof(float));
  const float *sums = fast_fold_scores(reader->rows, folded_rows, length);
  for (int row = 0; row < folded_rows; row++) {
    const double interval =
        length * BIN_PACKETS + row * (double)BIN_PACKETS / (folded_rows - 1);
    if (is_rejected(reader, interval))
      continue;
    // The row goes round, so its end also comes before its start.
    float longer[MORE + LONGEST_INTERVAL], loose[LONGEST_INTERVAL] = {0};
    const float *exact = sums + row * length;
    memcpy(longer, exact + length - MORE, MORE * sizeof(float));
    memcpy(longer + MORE, exact, (size_t)length * sizeof(float));
    for (int k = 0; k < LOOSE_SPREAD; k += EXACT_SPREAD)
      for (int bin = 0; bin < length; bin++)
        loose[bin] += longer[bin + k];
    for (Timing timing = EXACT; timing < TIMINGS; timing++) {
      const float *row_sums = timing == EXACT ? exact : loose;
      const int spread = timing == EXACT ? EXACT_SPREAD : LOOSE_SPREAD;
      const int bin = find_highest(row_sums, length);
      const float clarity =
          row_sums[bin] /
          sqrtf(power * (float)(spread / EXACT_SPREAD) / (float)length);
      if (clarity > reader->found[timing].clarity)
        reader->found[timing] =
            (Schedule){.interval = interval,
                       .due = (first + bin + 1 - spread / 2.0) * BIN_PACKETS,
                       .clarity = clarity};
    }
  }
}

static double next_due(const AtscChannelReader *reader, Schedule schedule) {
  double earliest = (double)reader->next_packet + reader->first_places / 2 + 1;
  return schedule.due + ceil((earliest - schedule.due) / schedule.interval) *
                            schedule.interval;
}

static void clear_window(AtscChannelReader *reader) {
  memset(reader->window, 0, sizeof reader->window);
  memset(reader->background, 0, sizeof reader->background);
}

static void start_adding(AtscChannelReader *reader) {
  reader->windows = reader->copies = reader->leader = 0;
  reader->best_fit = reader->confidence = 0;
  clear_window(reader);
  memset(reader->readings, 0, sizeof reader->readings);
  reader->counters.llr = 0;
  for (int step = 0; step < COUNTERS; step++)
    reader->counters.steps[step] = 1.0f / COUNTERS;
  for (int k = 0; k < CANDIDATES; k++)
    begin_candidate(&reader->candidates[k], reader->typical,
                    SHORTEST_TABLE + k * LENGTH_STEP, reader->first_places);
}

// By chance something always seems to come at some interval, but not at the
// same one the next time.
static bool is_confirmed(const AtscChannelReader *reader, Timing timing) {
  const Schedule *found = &reader->found[timing];
  const double change = found->interval - reader->last_found[timing].interval;
  return found->clarity >= MIN_CLARITY &&
         fabs(change) < (timing == EXACT ? EXACT_CHANGE : LOOSE_CHANGE);
}

// Looks for the interval, a step at a time.
static void search_interval(AtscChannelReader *reader) {
  int64_t rows = reader->next_packet / BIN_PACKETS / reader->search_step;
  if (rows < FEWEST_ROWS)
    return;
  try_intervals(reader, reader->search_step,
                rows < MOST_ROWS ? (int)rows : MOST_ROWS);
  if (++reader->search_step <= LONGEST_INTERVAL)
    return;
  const Schedule exact = reader->found[EXACT], loose = reader->found[LOOSE];
  const bool is_exact = is_confirmed(reader, EXACT);
  if (is_exact || is_confirmed(reader, LOOSE)) {
    const Schedule found = is_exact ? exact : loose;
    // Even of a loose station some tables are close together.
    const bool is_loose =
        fabs(loose.interval - found.interval) < LOOSE_CHANGE &&
        loose.clarity > MIN_LOOSE_SHARE * found.clarity;
    reader->first_places = is_loose ? LOOSE_WINDOW : EXACT_WINDOW;
    reader->interval = found.interval;
    reader->due = next_due(reader, found);
    start_adding(reader);
  }
  for (Timing timing = EXACT; timing < TIMINGS; timing++) {
    reader->last_found[timing] = reader->found[timing];
    reader->found[timing].clarity = 0;
  }
  reader->search_step = SHORTEST_INTERVAL;
}

// --- Adding up ---

// The LLR of each part in each place of the window, and what follows from that,
// by the place of the part before
typedef struct {
  float later[MOST_PARTS][MOST_PLACES]; // for a part and all that come after it
  float after[MOST_PARTS][MOST_PLACES]; // for only those after it
  float probabilities[MOST_PARTS][MOST_PLACES];
} PartPlaces;

static int places_of(const AtscChannelReader *reader, int part) {
  return reader->first_places + part * REACH;
}

static float sum_values(const float *values, int count) {
  float sum = 0;
  for (int k = 0; k < count; k++)
    sum += values[k];
  return sum;
}

// The LLR of each place, from the last part to the first, by all that is known
// of each part and of how far apart they come. The packet that follows the
// table does so only sometimes.
static void estimate_places(const AtscChannelReader *reader,
                            const Candidate *candidate, int parts,
                            PartPlaces *places) {
  const float followed = candidate->followed / candidate->windows;
  for (int part = parts - 1; part >= 0; part--) {
    const float *seen = candidate->seen_after[part];
    const bool is_last = part == parts - 1;
    const bool is_sure = part + 1 < candidate->parts; // that the next one comes
    const float total = is_last ? 1 : sum_values(seen, REACH);
    for (int place = 0; place < places_of(reader, part); place++) {
      float llr =
          match_expected(candidate->expected[part], reader->window[place]) -
          reader->background[place];
      float after = 0;
      if (!is_last) {
        const float *later = places->later[part + 1] + place + 1;
        float best = is_sure ? -INFINITY : 0, sum = 0;
        for (int k = 0; k < REACH; k++)
          best = later[k] > best ? later[k] : best;
        for (int k = 0; k < REACH; k++)
          sum += seen[k] * expf(later[k] - best);
        sum /= total;
        after =
            best +
            logf(is_sure ? sum : followed * sum + (1 - followed) * expf(-best));
      }
      places->after[part][place] = after;
      places->later[part][place] = llr + after;
    }
  }
}

// Then the probabilities of each place, from the first part on
static void find_places(const AtscChannelReader *reader, Candidate *candidate,
                        int parts, PartPlaces *places) {
  const float followed = candidate->followed / candidate->windows;
  float best = -INFINITY, sum = 0;
  const float *later = places->later[0];
  const float total = sum_values(candidate->seen_at, reader->first_places);
  for (int place = 0; place < reader->first_places; place++)
    best = later[place] > best ? later[place] : best;
  for (int place = 0; place < reader->first_places; place++)
    sum += places->probabilities[0][place] =
        candidate->seen_at[place] / total * expf(later[place] - best);
  candidate->llr += best + logf(sum) - candidate->llr / LLR_WINDOWS;
  candidate->place = 0;
  for (int place = 0; place < reader->first_places; place++) {
    float probability = places->probabilities[0][place] /= sum;
    candidate->place += place * (double)probability;
    candidate->seen_at[place] += probability;
  }
  for (int part = 1; part < parts; part++) {
    float *seen = candidate->seen_after[part - 1], seen_now[REACH] = {0};
    const float share =
        (part == candidate->parts ? followed : 1) / sum_values(seen, REACH);
    memset(places->probabilities[part], 0, sizeof places->probabilities[part]);
    for (int before = 0; before < places_of(reader, part - 1); before++) {
      float probability = places->probabilities[part - 1][before];
      if (probability < MIN_PROBABILITY / 10)
        continue;
      for (int k = 0; k < REACH; k++) {
        const int place = before + 1 + k;
        float place_probability =
            probability * share * seen[k] *
            expf(places->later[part][place] - places->after[part - 1][before]);
        places->probabilities[part][place] += place_probability;
        seen_now[k] += place_probability;
      }
    }
    for (int k = 0; k < REACH; k++)
      seen[k] += seen_now[k];
    if (part == candidate->parts)
      candidate->followed += sum_values(seen_now, REACH);
  }
  candidate->windows++;
}

static void add_window(const AtscChannelReader *reader, Candidate *candidate,
                       float added[MOST_PARTS][CODEWORD_BITS]) {
  PartPlaces places;
  const int parts =
      candidate->parts < MOST_PARTS ? candidate->parts + 1 : MOST_PARTS;
  estimate_places(reader, candidate, parts, &places);
  find_places(reader, candidate, parts, &places);
  memset(added, 0, MOST_PARTS * sizeof *added);
  for (int part = 0; part < parts; part++) {
    for (int place = 0; place < places_of(reader, part); place++) {
      // The LLR of a bit is about twice the confidence in it.
      const float share = 2 * places.probabilities[part][place];
      if (share < MIN_PROBABILITY)
        continue;
      for (int bit = 0; bit < CODEWORD_BITS; bit++)
        added[part][bit] += share * reader->window[place][bit];
    }
    for (int bit = 0; bit < CODEWORD_BITS; bit++)
      candidate->sums[part][bit] += added[part][bit];
  }
  update_expected(candidate);
}

// --- Counters ---

static float random_share(AtscChannelReader *reader) {
  reader->random = reader->random * 1664525 + 1013904223;
  return (float)(reader->random >> 8) / 16777216.0f;
}

static void keep_varying(AtscChannelReader *reader,
                         float added[MOST_PARTS][CODEWORD_BITS]) {
  if (reader->copies == MOST_COPIES) {
    reader->copies -= FORGOTTEN_COPIES;
    size_t rest = (size_t)reader->copies;
    memmove(reader->window_numbers, reader->window_numbers + FORGOTTEN_COPIES,
            rest * sizeof *reader->window_numbers);
    memmove(reader->varying, reader->varying + FORGOTTEN_COPIES,
            rest * sizeof *reader->varying);
    memmove(reader->counters.probabilities,
            reader->counters.probabilities + FORGOTTEN_COPIES,
            rest * sizeof *reader->counters.probabilities);
  }
  const int copy = reader->copies++;
  reader->window_numbers[copy] = reader->window_number;
  for (int part = 0; part < MOST_PARTS; part++)
    for (int k = 0; k < VARYING_BITS; k++)
      reader->varying[copy][part][k] = (int8_t)lrintf(
          fmaxf(fminf(added[part][varying_bit(k)] * VARYING_SCALE, 127), -127));
  for (int counter = 0; counter < COUNTERS; counter++)
    reader->counters.probabilities[copy][counter] = 1.0f / COUNTERS;
}

// How the varying bits of a copy have to be turned to match the others
static void expect_signs(const AtscChannelReader *reader,
                         const float probabilities[COUNTERS], int bits,
                         float *restrict signs) {
  memset(signs, 0, (size_t)bits * sizeof *signs);
  for (int counter = 0; counter < COUNTERS; counter++) {
    const float probability = probabilities[counter],
                *turned = reader->signs[counter][0];
    if (probability > MIN_COUNTER_PROBABILITY)
      for (int k = 0; k < bits; k++)
        signs[k] += probability * turned[k];
  }
}

// Adds up the varying bits of some copies, as if all had a counter of 0.
static void add_varying(const AtscChannelReader *reader,
                        const CounterSolution *solution, int first, int end,
                        int bits, float *restrict sums) {
  float signs[MOST_BITS];
  memset(sums, 0, (size_t)bits * sizeof *sums);
  for (int copy = first; copy < end; copy++) {
    const int8_t *restrict varying = reader->varying[copy][0];
    expect_signs(reader, solution->probabilities[copy], bits, signs);
    for (int k = 0; k < bits; k++)
      sums[k] += signs[k] * varying[k];
  }
}

// Whether no window was missed since the copy before
static bool follows(const AtscChannelReader *reader, int copy) {
  return reader->window_numbers[copy] == reader->window_numbers[copy - 1] + 1;
}

// The probabilities of the counters of each copy, given how they fit it and all
// copies before, and that they go up by similar steps. Returns the LLR of that.
static float run_forward_pass(AtscChannelReader *reader,
                              const CounterSolution *solution, int first,
                              int end) {
  // Twice, so that a counter that starts over needs no special care
  float now[2 * COUNTERS], llr = 0;
  for (int copy = first; copy < end; copy++) {
    float next[COUNTERS] = {0}, sum = 0;
    if (copy == first || !follows(reader, copy))
      for (int counter = 0; counter < COUNTERS; counter++)
        next[counter] = 1.0f / COUNTERS;
    else
      for (int step = 0; step < COUNTERS; step++)
        for (int counter = 0; counter < COUNTERS; counter++)
          next[counter] +=
              solution->steps[step] * now[COUNTERS - step + counter];
    for (int counter = 0; counter < COUNTERS; counter++)
      sum += next[counter] *= reader->fits[copy][counter];
    for (int counter = 0; counter < COUNTERS; counter++)
      reader->forward[copy][counter] = now[counter] = now[counter + COUNTERS] =
          next[counter] / sum;
    llr += logf(sum);
  }
  return llr;
}

// Goes back from the last copy, so that the probabilities also take into
// account all copies after each, and finds how often the counter went up by how
// much.
static void run_backward_pass(AtscChannelReader *reader,
                              CounterSolution *solution, int first, int end) {
  float backward[COUNTERS], steps[COUNTERS];
  for (int counter = 0; counter < COUNTERS; counter++) {
    backward[counter] = 1;
    steps[counter] = 0.3f; // so that none is ruled out
  }
  for (int copy = end - 1; copy >= first; copy--) {
    float *probabilities = solution->probabilities[copy], total = 0;
    for (int counter = 0; counter < COUNTERS; counter++)
      total += probabilities[counter] =
          reader->forward[copy][counter] * backward[counter];
    for (int counter = 0; counter < COUNTERS; counter++)
      probabilities[counter] /= total;
    if (copy == first)
      break;
    if (!follows(reader, copy)) {
      for (int counter = 0; counter < COUNTERS; counter++)
        backward[counter] = 1;
      continue;
    }
    float weighted[2 * COUNTERS], earlier[COUNTERS] = {0}, by_step[COUNTERS];
    float sum = 0, scale = 0;
    for (int counter = 0; counter < COUNTERS; counter++)
      weighted[counter] = weighted[counter + COUNTERS] =
          reader->fits[copy][counter] * backward[counter];
    for (int step = 0; step < COUNTERS; step++) {
      float likely = 0;
      for (int counter = 0; counter < COUNTERS; counter++) {
        earlier[counter] += solution->steps[step] * weighted[counter + step];
        likely += reader->forward[copy - 1][counter] * weighted[counter + step];
      }
      sum += by_step[step] = solution->steps[step] * likely;
    }
    for (int step = 0; step < COUNTERS; step++)
      steps[step] += by_step[step] / sum;
    for (int counter = 0; counter < COUNTERS; counter++)
      scale += earlier[counter];
    for (int counter = 0; counter < COUNTERS; counter++)
      backward[counter] = earlier[counter] / scale * COUNTERS;
  }
  const float all_steps = sum_values(steps, COUNTERS);
  for (int step = 0; step < COUNTERS; step++)
    solution->steps[step] = steps[step] / all_steps;
}

// Goes over some of the copies a few times, weighing the counters of each by
// how well it then agrees with the others. How much that counts starts with
// `trust` and grows to 1, or the first ones would decide everything.
static void settle_counters(AtscChannelReader *reader,
                            CounterSolution *solution, int first, int end,
                            int rounds, float trust) {
  const int bits = reader->candidates[reader->leader].parts * VARYING_BITS;
  for (int round = 0; round < rounds; round++) {
    float sums[MOST_BITS], signs[MOST_BITS];
    add_varying(reader, solution, first, end, bits, sums);
    const float weight =
        fminf(trust + (1 - trust) * 1.5f * (float)round / (float)rounds, 1);
    solution->llr = 0;
    for (int copy = first; copy < end; copy++) {
      const int8_t *restrict varying = reader->varying[copy][0];
      float match[MOST_BITS], power = 0, fits[COUNTERS], best = -INFINITY;
      expect_signs(reader, solution->probabilities[copy], bits, signs);
      for (int k = 0; k < bits; k++) {
        // What the other copies say
        float others = (sums[k] - signs[k] * varying[k]) / (2 * VARYING_SCALE);
        others = others > 1 ? 1 : others < -1 ? -1 : others;
        match[k] = others * varying[k] / (2 * VARYING_SCALE);
        power += match[k] * match[k] / 2;
      }
      for (int counter = 0; counter < COUNTERS; counter++) {
        const float *turned = reader->signs[counter][0];
        float sum = 0;
        for (int k = 0; k < bits; k++)
          sum += turned[k] * match[k];
        fits[counter] = sum * weight;
        best = fmaxf(best, fits[counter]);
      }
      for (int counter = 0; counter < COUNTERS; counter++)
        reader->fits[copy][counter] = expf(fits[counter] - best);
      solution->llr += best - power;
    }
    solution->llr += run_forward_pass(reader, solution, first, end);
    run_backward_pass(reader, solution, first, end);
  }
}

// Every copy tells more about the counters of the others too. Going on from the
// last solution can lead nowhere, so also try a random one, with a few of the
// copies at first.
static void find_counters(AtscChannelReader *reader) {
  CounterSolution *counters = &reader->counters, *tried = &reader->tried;
  const int copies = reader->copies;
  if (copies < FEWEST_COPIES)
    return;
  settle_counters(reader, counters, 0, copies, 2, 1);

  const int count = copies < TRIED_COPIES ? copies : TRIED_COPIES;
  const int first = (int)(random_share(reader) * (float)(copies - count + 1));
  const int usual_step = reader->windows % COUNTERS;
  int counter = (int)(random_share(reader) * COUNTERS);
  for (int copy = 0; copy < copies; copy++)
    for (int k = 0; k < COUNTERS; k++)
      tried->probabilities[copy][k] = 1.0f / COUNTERS;
  for (int copy = first; copy < first + count; copy++) {
    memset(tried->probabilities[copy], 0, sizeof tried->probabilities[copy]);
    tried->probabilities[copy][counter] = 1;
    counter = (counter + usual_step + (random_share(reader) > 0.6f)) % COUNTERS;
  }
  for (int step = 0; step < COUNTERS; step++)
    tried->steps[step] = OTHER_STEP_SHARE / (COUNTERS - 2);
  tried->steps[usual_step] = USUAL_STEP_SHARE;
  tried->steps[(usual_step + 1) % COUNTERS] = NEXT_STEP_SHARE;
  settle_counters(reader, tried, first, first + count, TRIED_ROUNDS,
                  FIRST_TRUST);
  if (tried->llr <
      MIN_TRIED_SHARE * counters->llr * (float)count / (float)copies)
    return;
  settle_counters(reader, tried, 0, copies, REFINING_ROUNDS, 1);
  if (tried->llr > counters->llr)
    memcpy(counters, tried, sizeof *counters);
}

// --- Reading ---

// The LLR of each bit of a part, from the sums, the layout and what the copies
// say about the varying bits
static void estimate_part(const AtscChannelReader *reader, int part,
                          const float varying[VARYING_BITS],
                          float llr[CODEWORD_BITS]) {
  const Candidate *leader = &reader->candidates[reader->leader];
  const int header = part_header(part);
  for (int bit = 0; bit < PACKET_BITS; bit++) {
    const int in_table = (part_start(part) - header) * 8 + bit;
    llr[bit] =
        leader->sums[part][bit] +
        (bit < header * 8
             ? leader->prior[part][bit]
             : to_llr(KNOWN_CONFIDENCE * reader->layout.expected[in_table]));
  }
  // The counters are now those that come after one of 0. But the copies agree
  // just as well if all are off by 8, so the highest bit is left open.
  for (int k = 0; k < VARYING_BITS; k++)
    llr[varying_bit(k)] = varying[k] / VARYING_SCALE;
  for (int k = 1; k < COUNTER_BITS; k++)
    llr[varying_bit(k)] =
        part >> (COUNTER_BITS - 1 - k) & 1 ? CERTAIN : -CERTAIN;
}

static void keep_reading(uint8_t kept[KEPT_READINGS][NEXT_PART_BYTES],
                         const uint8_t *bytes, int count) {
  int same = 0;
  while (same < KEPT_READINGS - 1 &&
         memcmp(kept[same], bytes, (size_t)count) != 0)
    same++;
  memmove(kept[1], kept[0], (size_t)same * sizeof *kept);
  memcpy(kept[0], bytes, (size_t)count);
}

// Every part has to come out right only once, not all at the same time: the
// checksum tells which of the latest readings belong together.
static bool combine_readings(const AtscChannelReader *reader, int parts,
                             uint8_t section[MAX_SECTION]) {
  int combinations = 1;
  for (int part = 0; part < parts; part++)
    combinations *= KEPT_READINGS;
  for (int k = 0; k < combinations; k++) {
    for (int part = 0, rest = k; part < parts; part++, rest /= KEPT_READINGS)
      memcpy(section + part_start(part),
             reader->readings[part][rest % KEPT_READINGS],
             (size_t)(part == 0 ? FIRST_PART_BYTES : NEXT_PART_BYTES));
    const int length = section_length(section);
    if (section[0] == CHANNEL_TABLE_ID && length <= part_start(parts) &&
        atsc_crc32(section, length) == 0)
      return true;
  }
  return false;
}

static bool read_table(AtscChannelReader *reader, int stream_id,
                       uint8_t section[MAX_SECTION]) {
  const Candidate *leader = &reader->candidates[reader->leader];
  float known = 0, varying[MOST_BITS];
  find_layout(&reader->layout, leader, stream_id);
  add_varying(reader, &reader->counters, 0, reader->copies, MOST_BITS, varying);
  for (int part = 0; part < leader->parts; part++) {
    float llr[CODEWORD_BITS];
    uint8_t codeword[SEGMENT_BYTES];
    const int header = part_header(part);
    estimate_part(reader, part, varying + part * VARYING_BITS, llr);
    for (int bit = 0; bit < PACKET_BITS; bit++)
      known += fabsf(to_confidence(llr[bit]));
    atsc_rs_decode_soft(llr, codeword);
    keep_reading(reader->readings[part], codeword + header,
                 PACKET_DATA - header);
  }
  // It does not get less sure if the table turns out to be longer.
  reader->confidence =
      fmaxf(reader->confidence, known / (float)(leader->parts * PACKET_BITS));
  return combine_readings(reader, leader->parts, section);
}

// --- All windows ---

// Rates one candidate each time, as that takes a while, and lets the best lead.
static void choose_leader(AtscChannelReader *reader, int stream_id) {
  Candidate *rated = &reader->candidates[reader->windows % CANDIDATES];
  rated->fit = find_layout(&reader->layout, rated, stream_id);
  for (int k = 0; k < CANDIDATES; k++)
    if (reader->candidates[k].fit > reader->candidates[reader->leader].fit)
      reader->leader = k;
}

// Whether something other than a channel table comes at this interval
static bool is_false_interval(AtscChannelReader *reader) {
  const Candidate *leader = &reader->candidates[reader->leader];
  if (reader->windows >= CANDIDATES)
    reader->best_fit = fmaxf(reader->best_fit, leader->fit);
  return reader->windows >= FIRST_CHECK &&
         (leader->llr < MIN_LLR || leader->fit < MIN_FIT ||
          leader->fit < MIN_FIT_SHARE * reader->best_fit);
}

static int64_t window_start(const AtscChannelReader *reader) {
  return (int64_t)reader->due - reader->first_places / 2;
}

static void await_next(AtscChannelReader *reader) {
  reader->due += reader->interval;
  reader->window_number++;
}

static bool finish_window(AtscChannelReader *reader, int stream_id,
                          uint8_t section[MAX_SECTION]) {
  for (int k = 0; k < CANDIDATES; k++) {
    float added[MOST_PARTS][CODEWORD_BITS];
    add_window(reader, &reader->candidates[k], added);
    if (k == reader->leader)
      keep_varying(reader, added);
  }
  reader->windows++;
  choose_leader(reader, stream_id);
  if (is_false_interval(reader)) {
    reader->rejected[reader->rejections++ % MOST_REJECTED] = reader->interval;
    reader->interval = 0;
    return false;
  }
  // Few stations are really exact.
  const double late =
      reader->candidates[reader->leader].place - reader->first_places / 2;
  reader->due += late * DUE_GAIN;
  reader->interval += late * INTERVAL_GAIN;
  await_next(reader);
  clear_window(reader);
  find_counters(reader);
  return reader->windows >= FIRST_READING &&
         reader->windows % WINDOWS_PER_READING == 0 &&
         read_table(reader, stream_id, section);
}

// --- Interface ---

static void reset_search(AtscChannelReader *reader) {
  reader->next_packet = 0;
  reader->interval = 0;
  reader->search_step = SHORTEST_INTERVAL;
  memset(reader->found, 0, sizeof reader->found);
  memset(reader->last_found, 0, sizeof reader->last_found);
  memset(reader->rejected, 0, sizeof reader->rejected);
  reader->average_score = reader->average_probability = 1;
  expect_usual_packets(reader);
}

bool atsc_channel_reader_add(AtscChannelReader *reader, int64_t packet,
                             const float confidence[CODEWORD_BITS],
                             int stream_id, uint8_t section[MAX_SECTION]) {
  if (packet < reader->next_packet) // after a gap
    reset_search(reader);
  float filler[PACKET_DATA + 1];
  atsc_background_llr(confidence, FILLER_SHARE, filler);
  const float background =
      add_logs(filler[PACKET_DATA], match_usual_packets(reader, confidence));
  score_packet(reader, packet, confidence, background);
  reader->next_packet = packet + 1;
  if (reader->interval == 0) {
    if (packet % PACKETS_PER_STEP == 0)
      search_interval(reader);
    return false;
  }

  const int length = places_of(reader, MOST_PARTS - 1);
  int64_t start = window_start(reader);
  if (start + length <= packet) { // this one was missed
    clear_window(reader);
    while (start + length <= packet) {
      await_next(reader);
      start = window_start(reader);
    }
  }
  if (packet < start)
    return false;
  reader->background[packet - start] = background;
  memcpy(reader->window[packet - start], confidence, sizeof reader->window[0]);
  return packet == start + length - 1 &&
         finish_window(reader, stream_id, section);
}

bool atsc_channel_reader_progress(const AtscChannelReader *reader, int *copies,
                                  float *confidence) {
  *copies = reader->windows * reader->candidates[reader->leader].parts;
  *confidence = reader->confidence;
  return reader->interval > 0 && reader->windows >= FIRST_CHECK;
}

AtscChannelReader *atsc_channel_reader_create(void) {
  AtscChannelReader *reader = calloc(1, sizeof *reader);
  if (!reader)
    return NULL;
  reset_search(reader);
  reader->random = 1;
  float signs[COUNTERS][VARYING_BITS];
  atsc_init_counter_signs(signs);
  for (int counter = 0; counter < COUNTERS; counter++)
    for (int part = 0; part < MOST_PARTS; part++)
      for (int k = 0; k < VARYING_BITS; k++)
        reader->signs[counter][part][k] =
            signs[(counter + part) % COUNTERS][k] * signs[part][k];

  // What to expect without any copies, of a table that never ends
  Candidate *endless = &reader->candidates[0];
  endless->parts = MOST_PARTS;
  endless->shortest = endless->longest = LAYOUT_BYTES;
  find_layout(&reader->layout, endless, -1);
  memcpy(reader->typical, reader->layout.expected, sizeof reader->typical);
  float prior[PACKET_BITS] = {0};
  expect_header(prior, 0);
  for (int bit = 0; bit < PACKET_BITS; bit++)
    reader->typical_first[bit] =
        bit < SECTION_START * 8
            ? to_confidence(prior[bit])
            : KNOWN_CONFIDENCE * reader->typical[bit - SECTION_START * 8];
  return reader;
}

void atsc_channel_reader_destroy(AtscChannelReader *reader) { free(reader); }
