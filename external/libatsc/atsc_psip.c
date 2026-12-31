/**
 * @file atsc_psip.c
 * @brief Channel numbers and names and the ID of the station, from the virtual
 * channel table of A/65.
 *
 * Stations repeat this table about three times a second. It takes up to six
 * packets, depending on the number of channels. Each is collected by itself, so
 * its channels are known even while the next packet is still missing.
 *
 * One intact copy of a packet is enough, but where the signal is too weak for
 * even that, the damaged copies are added up: their contents are the same each
 * time and the noise is not. Long before every bit of a sum is right, its
 * Reed-Solomon code can repair the rest, and a wrong sum hardly ever passes.
 *
 * The copies have to be found first, among some 4000 other packets each. The
 * bits of every packet add up to a log-likelihood ratio (LLR): how much
 * likelier it is a copy than just any packet, as far as it is known what to
 * expect. At first that is only what all such tables have in common. But every
 * copy tells more, and once the first packet has been read it is easy to guess
 * what comes next, as the channels of a station differ in little more than
 * their names. So this works even where the noise is stronger than the signal.
 *
 * The ID of the station is also in the program association table, which comes
 * about four times as often and fits into one packet. So that is read too, and
 * what the copies of one table say about the ID counts for both.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
  PSIP_PID = 0x1ffb,
  PROGRAM_TABLE_PID = 0,
  PROGRAM_TABLE_ID = 0, // program association table

  STREAM_ID_START = SECTION_START + 3, // in the first packet of either table
  LAST_START = PACKET_DATA - 40, // of a payload that is not too short to tell

  // What the first packet of a table is expected to hold
  MOST_CHANNELS = 5, // the last one in part
  MOST_CHANNEL_BYTES = CHANNEL_BYTES + MOST_STREAM_LIST,

  MAX_COPIES = 512,
  SETTLING_ROUNDS = 8,
  KEPT_PER_COPY = 4, // packets: of the first one of a table, and behind it
  MOST_KEPT = MAX_COPIES * KEPT_PER_COPY,
  SEARCH_INTERVAL = 256,  // packets, or 20 ms, to spread out the work
  CHASE_BITS = 8,         // to try both ways
  CONTENT_CHASE_BITS = 20 // the same, where the parity is not clear
};
// In guesses from the channel before, and in filler, which is always the same:
// any less adds up over a hundred bytes
#define GUESS_CONFIDENCE 0.80f
#define FILLER_CONFIDENCE 0.999f
#define COPY_RATE 2.5e-4f        // share of all packets
#define PROGRAM_TABLE_RATE 8e-4f // the same for the program association table
#define FILLER_IN_FRONT 1e-3f    // share of the copies
#define FILLER_SHARE 0.4f        // of the packets, those with nothing else
#define EMPTY_LLR 15.0f          // a table of mostly zeros can get up to 8
#define FOLLOWING_RATE 0.5f      // of the packets right behind the last part
#define STREAM_ID_HINT 4.0f      // LLR, at most, from the other table
#define MIN_PROBABILITY 0.05f    // of being a copy, to be worth adding
#define MIN_NOISE_MARGIN -20.0f  // with less, the copies are only noise
#define MOST_CHANGED 20.0f       // bits of average confidence, by a repair
#define MAX_WRONG_BITS 4.0f      // bits, besides those that are tried both ways
#define ACCEPTED_FIT 100.0f // of all copies to a codeword; by chance up to 58
#define REJECTED_FIT -5.0f  // of the first copies, not worth trying the rest

// The damaged copies of a packet, added up
typedef struct {
  float prior[CODEWORD_BITS];    // LLR of each bit before any copy
  float sum[CODEWORD_BITS];      // and from the copies
  float expected[CODEWORD_BITS]; // the confidence that follows from both
  float llr;                     // that they are copies, in all
  float noise_margin;            // of the copies: their LLR, given their rate
  int start; // the byte where their part of the table starts
  // The latest copies: how likely each has which counter, and the LLRs of the
  // bits that vary with it.
  int copies;
  float counter_probabilities[MAX_COPIES][COUNTERS];
  float varying[MAX_COPIES][VARYING_BITS];
} CombinedPacket;

// The copies of the packet a table starts in, each with those right behind it.
// The rest of the table is in there, but what to look for is only clear once
// the first packet has been read.
typedef struct {
  PsipPacket packets[MOST_KEPT];
  int count, searched;     // those that have been searched for the next part
  int64_t latest_copy;     // number of the last copy that came in
  int64_t after_last_part; // as in AtscPsip, but among these
} KeptPackets;

struct AtscPsip {
  uint8_t table[MAX_SECTION]; // as far as it has been read, then a guess
  int table_bytes;            // read so far
  int first_bytes;            // of those, from the packet it starts in
  bool complete;

  CombinedPacket first;               // the packet a table starts in
  float typical_first[CODEWORD_BITS]; // what to expect of it at any station
  CombinedPacket next;                // the one with the next part of the table
  // The length of the part that is still missing, and what to expect of as much
  // of it as fits into a packet.
  int next_bytes;
  float next_prior[PACKET_BITS], next_expected[PACKET_BITS];
  float last_part[PACKET_BITS]; // the packet with the part before it
  int64_t after_last_part;      // number of the packet behind a copy of that
  KeptPackets kept;
  int finished_copies; // those that first and next no longer count

  // The packet with the program association table, for the stream ID that is
  // also in the channel table. Its checksum tells if it is right, so the
  // counters do not matter and it counts no copies.
  CombinedPacket program_table;
  // They read the same tables, by when they come.
  AtscIdReader *id_reader;
  AtscChannelReader *channel_reader;

  float counter_signs[COUNTERS][VARYING_BITS];
  bool is_fixed[VARYING_BITS]; // those that are 1 with any counter
  float confidence_of[256];    // by scaled LLR + 128
  uint32_t random;
};

// --- The table ---

static uint16_t stream_id(const uint8_t *section) {
  return (uint16_t)(section[3] << 8 | section[4]);
}

static int channel_length(const uint8_t *channel) {
  return CHANNEL_BYTES + ((channel[30] & 0x03) << 8 | channel[31]);
}

static int channel_count(const uint8_t *section) {
  return section[SECTION_HEADER - 1];
}

static char printable(unsigned character) {
  return character >= ' ' && character <= '~' ? (char)character : '?';
}

static void remove_final_spaces(char name[ATSC_NAME_CHARS + 1]) {
  size_t length = strnlen(name, ATSC_NAME_CHARS);
  while (length > 0 && name[length - 1] == ' ')
    name[--length] = '\0';
}

// The long name of a channel, if it has one: in the first language it comes in,
// and only if it is not compressed.
static void read_long_name(const uint8_t *channel,
                           char name[ATSC_LONG_NAME_CHARS + 1]) {
  enum { LONG_NAME_TAG = 0xa0 };
  // Bytes of the descriptor with the name
  enum { TAG, LENGTH, COMPRESSION = 7, ALPHABET, TEXT_LENGTH, TEXT };
  const uint8_t *descriptor = channel + CHANNEL_BYTES;
  int left = channel_length(channel) - CHANNEL_BYTES;
  while (left >= TEXT && descriptor[TAG] != LONG_NAME_TAG) {
    left -= 2 + descriptor[LENGTH];
    descriptor += 2 + descriptor[LENGTH];
  }
  if (left < TEXT || descriptor[COMPRESSION] != 0 || descriptor[ALPHABET] != 0)
    return;
  int length = descriptor[TEXT_LENGTH];
  if (length > left - TEXT)
    length = left - TEXT;
  if (length > ATSC_LONG_NAME_CHARS)
    length = ATSC_LONG_NAME_CHARS;
  for (int k = 0; k < length; k++)
    name[k] = printable(descriptor[TEXT + k]);
}

// Reads channels until the end of the section, or of what there is of it.
static AtscStation read_station(const uint8_t *section, int bytes) {
  AtscStation station = {.id_known = true,
                         .transport_stream_id = stream_id(section),
                         .missing_channels = channel_count(section)};
  int offset = SECTION_HEADER;
  while (station.missing_channels > 0 && offset + CHANNEL_BYTES <= bytes &&
         station.channel_count < ATSC_MAX_CHANNELS) {
    const uint8_t *entry = section + offset;

    AtscChannel channel = {
        .major = (uint16_t)((entry[14] & 0x0f) << 6 | entry[15] >> 2),
        .minor = (uint16_t)((entry[15] & 0x03) << 8 | entry[16])};
    for (int k = 0; k < ATSC_NAME_CHARS; k++) { // UTF-16, padded with zeros
      unsigned character = (unsigned)entry[2 * k] << 8 | entry[2 * k + 1];
      channel.name[k] = character == 0 ? '\0' : printable(character);
    }
    remove_final_spaces(channel.name); // some stations pad with those
    int length = channel_length(entry);
    if (offset + length <= bytes)
      read_long_name(entry, channel.long_name);
    bool hidden = entry[26] & 0x10;
    if (!hidden)
      station.channels[station.channel_count++] = channel;
    station.missing_channels--;
    offset += length;
  }
  return station;
}

uint32_t atsc_crc32(const uint8_t *bytes, int count) {
  uint32_t crc = 0xffffffff;
  while (count-- > 0) {
    crc ^= (uint32_t)*bytes++ << 24;
    for (int bit = 0; bit < 8; bit++)
      crc = crc << 1 ^ (crc >> 31 ? 0x04c11db7 : 0);
  }
  return crc;
}

// Whether these bytes are from the start of one table. All of it has a
// checksum; before that, all channels have to agree on what is not their own.
static bool is_consistent(const uint8_t *table, int bytes) {
  if (bytes < SECTION_HEADER)
    return true; // too early to tell
  // Only the first section, which has room for some 20 channels, and only what
  // applies already.
  if (section_length(table) > MAX_SECTION || !(table[5] & 1) || table[6] != 0)
    return false;
  if (SECTION_HEADER + channel_count(table) * CHANNEL_BYTES + TABLE_END >
      section_length(table))
    return false;
  if (bytes == section_length(table))
    return atsc_crc32(table, bytes) == 0;
  const uint8_t *first = table + SECTION_HEADER;
  int offset = SECTION_HEADER;
  for (int index = 0;
       index < channel_count(table) && offset + CHANNEL_BYTES <= bytes;
       index++) {
    const uint8_t *channel = table + offset;
    if (channel[17] != first[17] || // modulation
        (channel[14] ^ first[14]) & 0xf0 || (channel[30] ^ first[30]) & 0xfc)
      return false;
    offset += channel_length(channel);
  }
  return true;
}

// --- What all tables have in common ---

// Of the packet a table starts in: its header and that of the table
const CommonByte atsc_channel_table_start[SECTION_START + SECTION_HEADER] = {
    {0x5f, 0xdf},
    {0xfb, 0xff},
    {0x10, 0xf0},
    {0x00, 0xff}, // packet, pointer
    {CHANNEL_TABLE_ID, 0xff},
    {0xf0, 0xfc},
    {0, 0}, // and length
    {0, 0},
    {0, 0}, // transport stream ID
    {0xc1, 0xc1},
    {0x00, 0xff},
    {0x00, 0xff},
    {0x00, 0xff}, // version, sections
    {0x00, 0xe0}, // channel count
};
// Of a channel, up to the length of its descriptors
const CommonByte atsc_channel_start[CHANNEL_BYTES - 1] = {
    {0x00, 0xff}, {0x00, 0x80}, {0x00, 0xff}, {0x00, 0x80}, {0x00, 0xff},
    {0x00, 0x80}, {0x00, 0xff}, {0x00, 0x80}, {0x00, 0xff}, {0x00, 0x80},
    {0x00, 0xff}, {0x00, 0x80}, {0x00, 0xff}, {0x00, 0x80}, // name
    {0xf0, 0xfe}, {0x00, 0x03}, {0x00, 0xe0},               // number
    {0x04, 0xff},                                           // 8-VSB
    {0x00, 0xff}, {0x00, 0xff}, {0x00, 0xff}, {0x00, 0xff}, // frequency
    {0, 0},       {0, 0},                                   // stream ID
    {0x00, 0xff}, {0x00, 0xc0},                             // program number
    {0x01, 0x33}, {0xc2, 0xfe},                             // digital TV
    {0x00, 0xf0}, {0, 0},                                   // source ID
    {0xfc, 0xff},                                           // length, high bits
};
// The header of a packet with the next part of a table and nothing else
static const CommonByte NEXT_PART_START[PACKET_HEADER] = {
    {0x1f, 0xdf}, {0xfb, 0xff}, {0x10, 0xf0}};
// The streams: the first is the picture, the others are sound
static const CommonByte COMMON_PICTURE[] = {{0x02, 0xe6}, {0xe0, 0xf0},
                                            {0, 0},       {0x00, 0x90},
                                            {0x00, 0x90}, {0x00, 0x90}};
static const CommonByte COMMON_SOUND[] = {{0x81, 0xff}, {0xe0, 0xf0},
                                          {0, 0},       {0x60, 0xe0},
                                          {0x60, 0xe0}, {0x60, 0xe0}};
const CommonByte atsc_program_table_start[PROGRAM_LIST_START] = {
    {0x40, 0xdf}, {0x00, 0xff}, {0x10, 0xf0}, {0x00, 0xff}, // packet, pointer
    {0x00, 0xff}, {0xb0, 0xfc}, {0, 0},                     // table, length
    {0, 0},       {0, 0},                                   // stream ID
    {0xc1, 0xc1}, {0x00, 0xff}, {0x00, 0xff},               // version, sections
};
// Of each program in it: its number, and the PID of its own table
static const CommonByte COMMON_PROGRAM[PROGRAM_BYTES] = {
    {0x00, 0xff}, {0x00, 0xe0}, {0xe0, 0xff}, {0x00, 0x0f}};
#define COUNT(array) ((int)(sizeof(array) / sizeof *(array)))

int atsc_common_streams(int streams, CommonByte bytes[MOST_STREAM_LIST]) {
  const uint8_t list_bytes = (uint8_t)(3 + streams * STREAM_BYTES);
  const CommonByte start[STREAM_LIST_START] = {{0xa1, 0xff},
                                               {list_bytes, 0xff},
                                               {0xe0, 0xf0},
                                               {0, 0},
                                               {(uint8_t)streams, 0xff}};
  memcpy(bytes, start, sizeof start);
  for (int stream = 0; stream < streams && stream < MOST_STREAMS; stream++)
    memcpy(bytes + STREAM_LIST_START + stream * STREAM_BYTES,
           stream ? COMMON_SOUND : COMMON_PICTURE, sizeof COMMON_SOUND);
  return STREAM_LIST_START + streams * STREAM_BYTES;
}

// The whole of a channel that has this many streams; returns its length.
static int common_channel(int streams, CommonByte *bytes) {
  memcpy(bytes, atsc_channel_start, sizeof atsc_channel_start);
  int list_bytes = atsc_common_streams(streams, bytes + CHANNEL_BYTES);
  bytes[CHANNEL_BYTES - 1] = (CommonByte){(uint8_t)list_bytes, 0xff};
  return CHANNEL_BYTES + list_bytes;
}

// What follows the last channel: an empty list of descriptors, the checksum and
// filler up to the end of the packet.
static void common_end(CommonByte rest[PACKET_DATA]) {
  for (int k = 0; k < PACKET_DATA; k++)
    rest[k] = (CommonByte){0xff, k < 2 || k >= TABLE_END ? 0xff : 0x00};
  rest[0].value = 0xfc;
  rest[1].value = 0x00;
}

// --- Logarithm ---

/*
 * Adapted from lib/msun/src/e_logf.c of FreeBSD,
 * https://github.com/freebsd/freebsd-src. Changed for speed: no special cases,
 * the exponent split off in one step, a shorter sum without the last term Lg4.
 *
 * e_logf.c -- float version of e_log.c.
 * Conversion to float by Ian Lance Taylor, Cygnus Support, ian@cygnus.com.
 *
 * ====================================================
 * Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
 *
 * Developed at SunPro, a Sun Microsystems, Inc. business.
 * Permission to use, copy, modify, and distribute this
 * software is freely granted, provided that this notice
 * is preserved.
 * ====================================================
 */

// This is needed many millions of times per second, and the logf() that MinGW
// comes with is too slow for that. For positive numbers only, so that the
// compiler can work out several at once. The fast_log() of the trellis decoder
// is too rough here.
static inline float fast_logf(float x) {
  static const float ln2 = 0.693147181f,
                     Lg1 = 0xaaaaaa.0p-24, // 0.66666662693
                     Lg2 = 0xccce13.0p-25, // 0.40000972152
                     Lg3 = 0x91e9ee.0p-25; // 0.28498786688
  float f, s, z, R, dk;
  int32_t k, ix;

  // x = 2^k * (1+f), with 1+f between sqrt(1/2), 0x3f3504f3, and sqrt(2)
  memcpy(&ix, &x, sizeof ix);
  k = (ix - 0x3f3504f3) >> 23;
  ix -= k * (1 << 23);
  memcpy(&x, &ix, sizeof x);
  f = x - 1.0f;
  s = f / (2.0f + f);
  dk = (float)k;
  z = s * s;
  R = z * (Lg1 + z * (Lg2 + z * Lg3));
  return dk * ln2 + s * (2.0f + R);
}

// --- Matching a packet ---

// A packet as it was received, or as its copies together have it
typedef struct {
  float confidence[CODEWORD_BITS];
  float background[PACKET_DATA + 1]; // see atsc_background_llr()
} SoftPacket;

// Packets hold random bytes with a few zeros in between, and filler. How likely
// it is that one kind of byte follows another, counted at a dozen stations:
enum { RANDOM, ZEROS, ZERO_FILLER, ONES_FILLER, KINDS };
static const float NEXT_KIND[KINDS][KINDS] = {{0.978f, 0.016f, 0.002f, 0.004f},
                                              {0.310f, 0.685f, 0.000f, 0.005f},
                                              {0.010f, 0.000f, 0.990f, 0.000f},
                                              {0.010f, 0.000f, 0.000f, 0.990f}};

void atsc_background_llr(const float confidence[CODEWORD_BITS],
                         float filler_share,
                         float background[PACKET_DATA + 1]) {
  float probabilities[KINDS] = {[RANDOM] = 1 - filler_share,
                                [ZERO_FILLER] = 0.25f * filler_share,
                                [ONES_FILLER] = 0.75f * filler_share};
  memset(background, 0, (PACKET_DATA + 1) * sizeof *background);
  for (int byte = PACKET_HEADER; byte < PACKET_DATA; byte++) {
    float zeros = 1, ones = 1;
    for (int bit = byte * 8; bit < byte * 8 + 8; bit++) {
      zeros *= 1 - KNOWN_CONFIDENCE * confidence[bit];
      ones *= 1 + KNOWN_CONFIDENCE * confidence[bit];
    }
    const float fits[KINDS] = {1, zeros, zeros, ones};
    float next[KINDS] = {0}, sum = 0;
    for (int kind = 0; kind < KINDS; kind++) {
      for (int before = 0; before < KINDS; before++)
        next[kind] +=
            probabilities[before] * NEXT_KIND[before][kind] * fits[kind];
      sum += next[kind];
    }
    for (int kind = 0; kind < KINDS; kind++)
      probabilities[kind] = next[kind] / sum;
    background[byte + 1] = background[byte] + fast_logf(sum);
  }
}

// The LLR that some bytes are what is expected of them, and not just ordinary
// contents. `expected` starts with the first of them.
static float match_expected(const SoftPacket *packet, const float *expected,
                            int from, int to) {
  enum { ROWS = 16 }; // the product of as many factors never gets too small
  const float *confidence = packet->confidence + from * 8;
  float sum = packet->background[from] - packet->background[to];
  for (int row = 0; row < to - from;) {
    float product[8] = {1, 1, 1, 1, 1, 1, 1, 1};
    do
      for (int bit = 0; bit < 8; bit++)
        product[bit] *= 1 + KNOWN_CONFIDENCE * expected[row * 8 + bit] *
                                confidence[row * 8 + bit];
    while (++row < to - from && row % ROWS != 0);
    for (int bit = 0; bit < 8; bit++)
      sum += fast_logf(product[bit]);
  }
  return sum;
}

// The same for what all tables have in common, as far as the packet goes.
static float match_common(const SoftPacket *packet, int byte,
                          const CommonByte *common, int count) {
  if (count > PACKET_DATA - byte)
    count = PACKET_DATA - byte;
  if (count <= 0)
    return 0;
  float sum = packet->background[byte] - packet->background[byte + count];
  for (int k = 0; k < count; k++) {
    float product = 1;
    for (int bit = 0; bit < 8; bit++)
      if (bit_at(&common[k].known, bit)) {
        float one = KNOWN_CONFIDENCE * packet->confidence[(byte + k) * 8 + bit];
        product *= 1 + (bit_at(&common[k].value, bit) ? one : -one);
      }
    sum += logf(product);
  }
  return sum;
}

// Whether a packet is the same byte all the way, as those of some stations are
// that hold nothing. They are all alike, so if one of them were taken for a
// part of the table, the others would seem to be its copies. Zeros and ones do
// not count, as the background allows for them.
static bool is_empty(const SoftPacket *packet) {
  float sum[8] = {0}, expected[PACKET_BITS];
  for (int bit = PACKET_HEADER * 8; bit < PACKET_BITS; bit++)
    sum[bit % 8] += packet->confidence[bit];
  for (int bit = 0; bit < PACKET_BITS; bit++)
    expected[bit] = sum[bit % 8] > 0 ? 1 : -1;
  return match_expected(packet, expected, PACKET_HEADER, PACKET_DATA) >
         EMPTY_LLR;
}

// How a first packet goes on after the start of the table: for each channel the
// number of its streams, or one of these.
enum {
  UNKNOWN = 0,
  OTHER_CHANNEL = -1, // a channel with more than just a list of streams
  END = -2            // the end of the table, no channel
};
typedef int Layout[MOST_CHANNELS + 1];

// The layout that fits best from some byte on, and its LLR
typedef struct {
  bool is_known;
  float llr;
  Layout layout;
} BestLayout;

// Finds it, given how many channels come before that byte. Channels of
// different lengths often add up to the same byte, so `known` keeps what was
// found for each.
static const BestLayout *
search_layout(const SoftPacket *packet, int byte, int channels,
              BestLayout known[MOST_CHANNELS][PACKET_DATA]) {
  // How common each number of streams is, and everything else
  static const float share[MOST_STREAMS + 1] = {0.05f, 0.05f, 0.60f, 0.22f,
                                                0.08f};
  static const BestLayout no_channel = {.layout = {UNKNOWN}};
  if (byte >= PACKET_DATA || channels == MOST_CHANNELS)
    return &no_channel;
  BestLayout *best = &known[channels][byte];
  if (best->is_known)
    return best;
  *best = (BestLayout){
      .is_known = true, .llr = logf(share[0]), .layout = {UNKNOWN}};
  if (channels > 0) {
    CommonByte rest[PACKET_DATA];
    common_end(rest);
    float llr = logf(share[0]) + match_common(packet, byte, rest, PACKET_DATA);
    if (llr > best->llr) {
      best->llr = llr;
      best->layout[0] = END;
    }
  }
  float start =
      match_common(packet, byte, atsc_channel_start, COUNT(atsc_channel_start));
  if (logf(share[0]) + start > best->llr) {
    best->llr = logf(share[0]) + start;
    best->layout[0] = OTHER_CHANNEL;
  }
  if (start < best->llr)
    return best;
  for (int streams = 1; streams <= MOST_STREAMS; streams++) {
    CommonByte channel[MOST_CHANNEL_BYTES];
    int length = common_channel(streams, channel);
    const BestLayout *later =
        search_layout(packet, byte + length, channels + 1, known);
    float llr = logf(share[streams]) +
                match_common(packet, byte, channel, length) + later->llr;
    if (llr > best->llr) {
      best->llr = llr;
      best->layout[0] = streams;
      memcpy(best->layout + 1, later->layout,
             MOST_CHANNELS * sizeof *later->layout);
    }
  }
  return best;
}

// Finds the layout that fits best from the first channel on, which starts at
// this byte. Returns its LLR.
static float find_layout(const SoftPacket *packet, int byte, Layout layout) {
  BestLayout known[MOST_CHANNELS][PACKET_DATA];
  memset(known, 0, sizeof known);
  const BestLayout *best = search_layout(packet, byte, 0, known);
  memcpy(layout, best->layout, sizeof best->layout);
  return best->llr;
}

// Finds how many programs the table most likely has, and the LLR of that.
static float find_program_count(const SoftPacket *packet, int *programs) {
  float filler[PACKET_DATA + 1] = {0}; // its LLR from each byte on
  for (int byte = PACKET_DATA - 1; byte > COUNT(atsc_program_table_start);
       byte--)
    filler[byte] = filler[byte + 1] +
                   match_common(packet, byte, &(CommonByte){0xff, 0xff}, 1);
  float best = -INFINITY, list = 0;
  int end = COUNT(atsc_program_table_start);
  for (int count = 1; count <= MOST_PROGRAMS; count++) {
    const CommonByte length = {program_table_length(count), 0xff};
    list += match_common(packet, end, COMMON_PROGRAM, COUNT(COMMON_PROGRAM));
    end += COUNT(COMMON_PROGRAM);
    float llr = match_common(packet, LENGTH_BYTE, &length, 1) + list +
                filler[end + CHECKSUM_BYTES];
    if (llr > best) {
      best = llr;
      *programs = count;
    }
  }
  return best - logf(MOST_PROGRAMS);
}

// --- What to expect ---

static void expect_byte(float *prior, int byte, uint8_t value, uint8_t known,
                        float confidence) {
  const float llr = to_llr(confidence);
  for (int bit = 0; bit < 8 && byte < PACKET_DATA; bit++)
    if (bit_at(&known, bit))
      prior[byte * 8 + bit] = bit_at(&value, bit) ? llr : -llr;
}

static void expect_common(float *prior, int byte, const CommonByte *common,
                          int count) {
  for (int k = 0; k < count; k++)
    expect_byte(prior, byte + k, common[k].value, common[k].known,
                KNOWN_CONFIDENCE);
}

// log(cosh(value)), for values of any size
static float log_cosh(float value) { return add_logs(value, -value) - logf(2); }

// Behind a table there is only filler. The more of the last bytes look like it,
// the surer it is that all of them are.
static void expect_filler(float expected[PACKET_BITS]) {
  enum { FROM = PACKET_HEADER + 1 };
  // The LLR that the filler starts at each byte, and not that there is none
  float starts[PACKET_DATA], fits = 0, any_start = 0;
  for (int byte = PACKET_DATA - 1; byte >= FROM; byte--) {
    for (int bit = byte * 8; bit < byte * 8 + 8; bit++)
      fits += logf(1.000001f + expected[bit]);
    starts[byte] = logf(NEXT_KIND[RANDOM][ONES_FILLER]) + fits;
    any_start = add_logs(any_start, starts[byte]);
  }
  float probability = 0; // that it has started
  for (int byte = FROM; byte < PACKET_DATA; byte++) {
    probability += expf(starts[byte] - any_start);
    for (int bit = byte * 8; bit < byte * 8 + 8; bit++)
      expected[bit] += probability * (1 - expected[bit]);
  }
}

static void update_expected(CombinedPacket *combined) {
  for (int bit = 0; bit < CODEWORD_BITS; bit++)
    combined->expected[bit] =
        to_confidence(combined->prior[bit] + combined->sum[bit]);
  expect_filler(combined->expected);
}

static void clear_combined(CombinedPacket *combined) {
  memset(combined->sum, 0, sizeof combined->sum);
  combined->llr = 0;
  combined->noise_margin = 0;
  combined->copies = 0;
}

// The ID of the stream is at the same place in both tables, so what the copies
// of one say about it also counts for the other. But only as a hint, as some
// stations have a different ID in each.
static void share_stream_id(CombinedPacket *combined,
                            const CombinedPacket *other) {
  for (int bit = STREAM_ID_START * 8; bit < (STREAM_ID_START + 2) * 8; bit++)
    combined->prior[bit] =
        fminf(fmaxf(other->sum[bit], -STREAM_ID_HINT), STREAM_ID_HINT);
}

// What all copies together look like
static SoftPacket to_soft_packet(const CombinedPacket *combined) {
  SoftPacket packet;
  for (int bit = 0; bit < CODEWORD_BITS; bit++)
    packet.confidence[bit] = to_confidence(combined->sum[bit]);
  atsc_background_llr(packet.confidence, FILLER_SHARE, packet.background);
  return packet;
}

// The packet with the program association table, given what the copies say
// about its length. Returns false if they do not look like one at all.
static bool expect_program_table(AtscPsip *psip) {
  CombinedPacket *combined = &psip->program_table;
  const int list = COUNT(atsc_program_table_start);
  int programs = 0;
  bool is_table = true;
  if (combined->llr > 0) {
    SoftPacket packet = to_soft_packet(combined);
    // Other tables can look much the same, except for their PID and ID.
    const int id_end = SECTION_START + 1;
    float id = match_common(&packet, 0, atsc_program_table_start, id_end);
    float contents =
        match_common(&packet, id_end, atsc_program_table_start + id_end,
                     list - id_end) +
        find_program_count(&packet, &programs);
    is_table = id >= 0 && id + contents >= 0;
  }

  memset(combined->prior, 0, sizeof combined->prior);
  expect_common(combined->prior, 0, atsc_program_table_start, list);
  share_stream_id(combined, &psip->first);
  if (programs > 0) {
    const CommonByte length = {program_table_length(programs), 0xff};
    expect_common(combined->prior, LENGTH_BYTE, &length, 1);
    for (int index = 0; index < programs; index++)
      expect_common(combined->prior, list + index * COUNT(COMMON_PROGRAM),
                    COMMON_PROGRAM, COUNT(COMMON_PROGRAM));
  }
  update_expected(combined);
  return is_table;
}

// The packet a table starts in, given what the copies say about its layout.
// Returns false if they do not look like the start of a table at all.
static bool expect_first(AtscPsip *psip) {
  CombinedPacket *first = &psip->first;
  int byte = COUNT(atsc_channel_table_start);
  Layout layout = {OTHER_CHANNEL};
  bool is_table = true;
  if (first->copies > 0) {
    SoftPacket packet = to_soft_packet(first);
    // Other tables can look much the same, except for their PID and ID.
    const int id_end = SECTION_START + 1;
    float id = match_expected(&packet, psip->typical_first, 0, id_end);
    float contents = match_expected(&packet, psip->typical_first + id_end * 8,
                                    id_end, byte) +
                     find_layout(&packet, byte, layout);
    is_table = id >= 0 && id + contents >= 0;
  }

  memset(first->prior, 0, sizeof first->prior);
  expect_common(first->prior, 0, atsc_channel_table_start,
                COUNT(atsc_channel_table_start));
  share_stream_id(first, &psip->program_table);
  for (int index = 0; layout[index] != UNKNOWN; index++) {
    CommonByte common[PACKET_DATA];
    int length = PACKET_DATA;
    if (layout[index] == END) {
      common_end(common);
    } else if (layout[index] == OTHER_CHANNEL) {
      memcpy(common, atsc_channel_start, sizeof atsc_channel_start);
      length = COUNT(atsc_channel_start);
    } else {
      length = common_channel(layout[index], common);
    }
    expect_common(first->prior, byte, common, length);
    byte += length;
  }
  update_expected(first);
  return is_table;
}

// How long the next of the remaining channels should be. If they can share what
// is left of the table evenly it is that, else the same as the channel before.
// Most have just a list of their streams, of 5 bytes and 6 for each stream.
static int guess_length(const uint8_t *table, int offset, int remaining,
                        int length_before) {
  int left = section_length(table) - TABLE_END - offset;
  int streams_bytes = left / remaining - CHANNEL_BYTES - 5;
  bool plausible =
      left % remaining == 0 && streams_bytes >= 0 && streams_bytes % 6 == 0;
  return plausible ? left / remaining : length_before;
}

// Fills in what is missing of the table, by the channel before each. Returns
// where the last channel should end.
static int guess_rest(uint8_t *table, int known_bytes) {
  int before = SECTION_HEADER, offset = SECTION_HEADER;
  int count = channel_count(table);
  for (int index = 0; index < count && offset + CHANNEL_BYTES <= MAX_SECTION;
       index++) {
    uint8_t *channel = table + offset;
    bool length_known = offset + CHANNEL_BYTES <= known_bytes;
    int length = length_known ? channel_length(channel)
                              : guess_length(table, offset, count - index,
                                             offset - before);
    for (int k = 0; k < length && offset + k < MAX_SECTION; k++)
      if (offset + k >= known_bytes)
        channel[k] = table[before + k];
    if (!length_known)
      channel[CHANNEL_BYTES - 1] = (uint8_t)(length - CHANNEL_BYTES);
    before = offset;
    offset += length;
  }
  return offset;
}

// What should follow in the table.
static void expect_next(AtscPsip *psip) {
  psip->finished_copies += psip->next.copies;
  clear_combined(&psip->next);
  psip->next.start = 0;
  psip->next_bytes = 0;
  memset(psip->next_prior, 0, sizeof psip->next_prior);
  psip->kept.searched = 0;
  if (psip->complete || psip->table_bytes < SECTION_HEADER) {
    psip->kept.count = 0;
    return;
  }
  int length = section_length(psip->table);
  int end = guess_rest(psip->table, psip->table_bytes);
  if (end > length - TABLE_END)
    end = length - TABLE_END;
  psip->next_bytes = length - psip->table_bytes;
  for (int byte = psip->table_bytes; byte < end; byte++)
    expect_byte(psip->next_prior, byte - psip->table_bytes, psip->table[byte],
                0xff, GUESS_CONFIDENCE);
  for (int bit = 0; bit < PACKET_BITS; bit++)
    psip->next_expected[bit] = to_confidence(psip->next_prior[bit]);
}

// The rest of the table comes right after the header of a packet, or after a
// pointer to where the next section starts. Some stations put filler in front,
// though they should not; then it goes on until the end of the packet.
static bool is_after_pointer(const AtscPsip *psip, int start) {
  return start == PACKET_HEADER + 1 && start + psip->next_bytes < PACKET_DATA;
}

static bool can_start_at(const AtscPsip *psip, int start) {
  return start == PACKET_HEADER || is_after_pointer(psip, start) ||
         start + psip->next_bytes >= PACKET_DATA;
}

// The packet in which the rest of the table starts at this byte.
static void expect_next_at(const AtscPsip *psip, int start,
                           float prior[CODEWORD_BITS]) {
  bool pointer = is_after_pointer(psip, start);
  bool filler = start > PACKET_HEADER && !pointer;
  memset(prior, 0, CODEWORD_BITS * sizeof *prior);
  expect_common(prior, 0, NEXT_PART_START, COUNT(NEXT_PART_START));
  if (pointer) {
    expect_byte(prior, 0, 0x5f, 0xdf, KNOWN_CONFIDENCE);
    expect_byte(prior, 3, (uint8_t)psip->next_bytes, 0xff, KNOWN_CONFIDENCE);
  }
  if (filler) { // its length, some flags and only ones
    expect_byte(prior, 2, 0x30, 0xf0, KNOWN_CONFIDENCE);
    expect_byte(prior, 3, (uint8_t)(start - 4), 0xff, KNOWN_CONFIDENCE);
    expect_byte(prior, 4, 0x00, 0xff, GUESS_CONFIDENCE);
    for (int byte = 5; byte < start; byte++)
      expect_byte(prior, byte, 0xff, 0xff, FILLER_CONFIDENCE);
  }
  memcpy(prior + start * 8, psip->next_prior,
         (size_t)(PACKET_BITS - start * 8) * sizeof *prior);
  // Behind the table there is only filler, unless another section starts.
  for (int byte = start + psip->next_bytes; !pointer && byte < PACKET_DATA;
       byte++)
    expect_byte(prior, byte, 0xff, 0xff, FILLER_CONFIDENCE);
}

// --- Intact packets ---

static void set_station(AtscReceiver *receiver, AtscStation station) {
  pthread_mutex_lock(&receiver->station_lock);
  receiver->station = station;
  pthread_mutex_unlock(&receiver->station_lock);
}

// Whether a whole table starts and ends in this packet, so that its checksum
// can tell if it is right.
static bool holds_whole_table(const uint8_t packet[PACKET_DATA]) {
  return packet[0] & 0x40 && (packet[2] & 0x30) == 0x10 &&
         packet[PACKET_HEADER] == 0 &&
         SECTION_START + section_length(packet + SECTION_START) <= PACKET_DATA;
}

static bool has_checksum(const uint8_t *section) {
  return atsc_crc32(section, section_length(section)) == 0;
}

// From the program association table. The channels come with the ID too, but
// not as often.
static void read_stream_id(AtscReceiver *receiver,
                           const uint8_t packet[PACKET_DATA]) {
  const uint8_t *section = packet + SECTION_START;
  if (receiver->station.id_known || !holds_whole_table(packet) ||
      section[0] != PROGRAM_TABLE_ID || !has_checksum(section))
    return;
  set_station(receiver,
              (AtscStation){.id_known = true,
                            .transport_stream_id = stream_id(section)});
}

// Puts the next bytes of the table in place. Returns whether they fit there.
static bool extend_table(AtscReceiver *receiver, const uint8_t *bytes,
                         int count) {
  AtscPsip *psip = receiver->psip;
  int total = psip->table_bytes + count;
  if (total > MAX_SECTION)
    total = MAX_SECTION;
  memcpy(psip->table + psip->table_bytes, bytes,
         (size_t)(total - psip->table_bytes));
  int length = total < 3 ? MAX_SECTION : section_length(psip->table);
  if (total > length)
    total = length;
  if (total <= psip->table_bytes || !is_consistent(psip->table, total))
    return false;
  psip->table_bytes = total;
  psip->complete = total == length;
  expect_next(psip);

  if (total >= SECTION_HEADER)
    set_station(receiver, read_station(psip->table, total));
  return true;
}

// A repeat of the same table leaves what has been read of it alone. Returns
// whether it was a new one.
static bool start_table(AtscReceiver *receiver, const uint8_t *bytes,
                        int count) {
  AtscPsip *psip = receiver->psip;
  int known = count < psip->table_bytes ? count : psip->table_bytes;
  if (known > 0 && (psip->complete || count == psip->first_bytes) &&
      memcmp(bytes, psip->table, (size_t)known) == 0)
    return false;
  if (known > 0)
    psip->finished_copies = 0; // those were of another table
  psip->table_bytes = 0;
  bool fits = extend_table(receiver, bytes, count);
  psip->first_bytes = count;
  return fits;
}

static int payload_start(const uint8_t packet[PACKET_DATA]) {
  bool adaptation_field = packet[2] & 0x20;
  return PACKET_HEADER + (adaptation_field ? 1 + packet[PACKET_HEADER] : 0);
}

static int packet_pid(const uint8_t packet[PACKET_DATA]) {
  return (packet[0] & 0x1f) << 8 | packet[1];
}

// What to expect of more copies of a packet that has been read.
static void expect_last_part(AtscPsip *psip,
                             const uint8_t packet[PACKET_DATA]) {
  for (int bit = 0; bit < PACKET_BITS; bit++)
    psip->last_part[bit] =
        bit_at(packet, bit) ? KNOWN_CONFIDENCE : -KNOWN_CONFIDENCE;
  memset(psip->last_part + varying_bit(0), 0, COUNTER_BITS * sizeof(float));
}

static void read_packet(AtscReceiver *receiver,
                        const uint8_t packet[PACKET_DATA]) {
  AtscPsip *psip = receiver->psip;
  if (packet_pid(packet) == PROGRAM_TABLE_PID)
    read_stream_id(receiver, packet);
  if (packet_pid(packet) != PSIP_PID || !(packet[2] & 0x10))
    return;
  int position = payload_start(packet);
  if (position >= PACKET_DATA)
    return;
  // First the rest of a section, up to where the next one starts, if one does.
  int next_section = PACKET_DATA;
  bool section_starts = packet[0] & 0x40;
  if (section_starts) {
    next_section = position + 1 + packet[position];
    position++;
  }
  if (next_section > PACKET_DATA)
    return;

  int count = next_section - position;
  bool is_part = false; // one of the table that was still missing
  bool completes = psip->table_bytes + count == section_length(psip->table);
  if (psip->table_bytes > 0 && !psip->complete &&
      (completes || !section_starts))
    is_part = extend_table(receiver, packet + position, count);
  // Then the sections that start in this packet.
  while (next_section < PACKET_DATA && packet[next_section] != 0xff) {
    const uint8_t *section = packet + next_section;
    count = PACKET_DATA - next_section;
    if (count >= 3 && count > section_length(section))
      count = section_length(section);
    if (section[0] == CHANNEL_TABLE_ID && is_consistent(section, count))
      is_part |= start_table(receiver, section, count);
    next_section += count;
  }
  if (is_part)
    expect_last_part(psip, packet);
}

// --- Damaged packets ---

void atsc_init_counter_signs(float signs[COUNTERS][VARYING_BITS]) {
  for (int counter = 0; counter < COUNTERS; counter++) {
    uint8_t change[SEGMENT_BYTES] = {[PACKET_HEADER - 1] = (uint8_t)counter};
    atsc_rs_parity(change, change + PACKET_DATA);
    for (int k = 0; k < VARYING_BITS; k++)
      signs[counter][k] = bit_at(change, varying_bit(k)) ? -1 : 1;
  }
}

static void find_fixed_bits(AtscPsip *psip) {
  for (int k = 0; k < VARYING_BITS; k++) {
    psip->is_fixed[k] = true;
    for (int counter = 0; counter < COUNTERS; counter++)
      if (psip->counter_signs[counter][k] < 0)
        psip->is_fixed[k] = false;
  }
}

static void init_confidences(AtscPsip *psip) {
  for (int llr = -128; llr < 128; llr++)
    psip->confidence_of[llr + 128] = to_confidence((float)llr / LLR_SCALE);
}

// The LLR that a packet is another copy, whatever its counter is.
static float match_copy(const AtscPsip *psip, const CombinedPacket *combined,
                        const SoftPacket *packet) {
  float sum = 0;
  for (int counter = 0; counter < COUNTERS; counter++) {
    float llr = 0;
    for (int k = 0; k < VARYING_BITS; k++)
      llr +=
          fast_logf(1 + KNOWN_CONFIDENCE * combined->expected[varying_bit(k)] *
                            psip->counter_signs[counter][k] *
                            packet->confidence[varying_bit(k)]);
    sum = counter == 0 ? llr : add_logs(sum, llr);
  }
  return sum - logf(COUNTERS) +
         match_expected(packet, combined->expected, 0, PACKET_DATA);
}

// The LLR that a table starts in a packet, of whatever station.
static float match_first(const AtscPsip *psip, const SoftPacket *packet) {
  const int channels = COUNT(atsc_channel_table_start);
  float llr = match_expected(packet, psip->typical_first, 0, channels);
  // Most packets need no closer look.
  if (llr + match_expected(packet, psip->typical_first + channels * 8, channels,
                           channels + COUNT(atsc_channel_start)) <
      0)
    return 0;
  Layout layout;
  return llr + find_layout(packet, channels, layout);
}

// The LLR that the program association table is in a packet.
static float match_program_table(const SoftPacket *packet) {
  int programs;
  float llr = match_common(packet, 0, atsc_program_table_start,
                           COUNT(atsc_program_table_start));
  return llr < 0 ? 0 : llr + find_program_count(packet, &programs);
}

static float copy_probability(float llr, float rate) {
  return 1 / (1 + expf(fminf(-llr, 80)) / rate);
}

// Noise that looks like a table attracts more of the same, but not as often or
// as clearly as copies come. Every packet tells a little more about that.
static bool is_noise(CombinedPacket *combined, float llr, float rate) {
  combined->noise_margin += logf(1 + rate * (expf(fminf(llr, 80)) - 1));
  return combined->noise_margin < MIN_NOISE_MARGIN;
}

// If a packet is more like the first copy of something else, the one with the
// higher LLR stays. Returns whether that is what has been collected so far.
static bool remains_likelier(CombinedPacket *combined, float other) {
  combined->llr -= other;
  return combined->llr > 0;
}

// Adds the LLRs of one copy, as far as its counter is known. The factor is -1
// to take it out again.
static void add_varying(const AtscPsip *psip,
                        const float probabilities[COUNTERS],
                        const float llr[VARYING_BITS], float factor,
                        float sum[VARYING_BITS]) {
  float signs[VARYING_BITS] = {0};
  for (int counter = 0; counter < COUNTERS; counter++)
    for (int k = 0; k < VARYING_BITS; k++)
      signs[k] += probabilities[counter] * psip->counter_signs[counter][k];
  for (int k = 0; k < VARYING_BITS; k++)
    sum[k] += factor * signs[k] * llr[k];
}

// How likely a copy has which counter, given the sum of the others. Returns the
// LLR that it is a copy at all, but for a part that the sum does not change.
static float estimate_counters(const AtscPsip *psip,
                               const float llr[VARYING_BITS],
                               const float sum[VARYING_BITS],
                               float probabilities[COUNTERS]) {
  float match[VARYING_BITS], fits[COUNTERS], best_fit = -INFINITY;
  for (int k = 0; k < VARYING_BITS; k++)
    match[k] = llr[k] * to_confidence(sum[k]) / 2;
  for (int counter = 0; counter < COUNTERS; counter++) {
    fits[counter] = 0;
    for (int k = 0; k < VARYING_BITS; k++)
      fits[counter] += psip->counter_signs[counter][k] * match[k];
    best_fit = fmaxf(best_fit, fits[counter]);
  }
  float total = 0;
  for (int counter = 0; counter < COUNTERS; counter++)
    total += probabilities[counter] = expf(fits[counter] - best_fit);
  for (int counter = 0; counter < COUNTERS; counter++)
    probabilities[counter] /= total;
  return best_fit + logf(total / COUNTERS);
}

// Goes over all copies a few times, weighing the counters of each by how well
// they agree with the others. Returns the LLR of the outcome: how well the
// copies agree, and how little had to be assumed for that.
static float settle_counters(const AtscPsip *psip,
                             const CombinedPacket *combined,
                             float probabilities[MAX_COPIES][COUNTERS],
                             int rounds, float sum[VARYING_BITS]) {
  memset(sum, 0, VARYING_BITS * sizeof *sum);
  for (int copy = 0; copy < combined->copies; copy++)
    add_varying(psip, probabilities[copy], combined->varying[copy], 1, sum);
  for (int turn = 0; turn < rounds * combined->copies; turn++) {
    int copy = turn % combined->copies;
    add_varying(psip, probabilities[copy], combined->varying[copy], -1, sum);
    estimate_counters(psip, combined->varying[copy], sum, probabilities[copy]);
    add_varying(psip, probabilities[copy], combined->varying[copy], 1, sum);
  }
  float llr = 0;
  for (int k = 0; k < VARYING_BITS; k++)
    llr += log_cosh(sum[k] / 2);
  for (int copy = 0; copy < combined->copies; copy++)
    for (int counter = 0; counter < COUNTERS; counter++)
      llr -= probabilities[copy][counter] *
             logf(COUNTERS * probabilities[copy][counter] + 1e-20f); // not of 0
  return llr;
}

// Every copy that comes in tells more about the counters of the others too.
// Going on from the last solution can lead nowhere, so also try a random one.
static void revise_counters(AtscPsip *psip, CombinedPacket *combined) {
  float sum[VARYING_BITS], new_sum[VARYING_BITS];
  float probabilities[MAX_COPIES][COUNTERS] = {{0}};
  for (int copy = 0; copy < combined->copies; copy++) {
    psip->random = psip->random * 1664525 + 1013904223;
    probabilities[copy][psip->random >> (32 - COUNTER_BITS)] = 1;
  }
  float llr =
      settle_counters(psip, combined, combined->counter_probabilities, 1, sum);
  if (settle_counters(psip, combined, probabilities, SETTLING_ROUNDS, new_sum) >
      llr) {
    memcpy(combined->counter_probabilities, probabilities,
           (size_t)combined->copies * sizeof probabilities[0]);
    memcpy(sum, new_sum, sizeof sum);
  }
  for (int k = 0; k < VARYING_BITS; k++)
    combined->sum[varying_bit(k)] = sum[k];
}

// Adds what is the same in every copy: the contents, and the parity bits that
// no counter changes.
static void add_contents(const AtscPsip *psip, CombinedPacket *combined,
                         const int8_t bit_llrs[CODEWORD_BITS], float llr,
                         float scale) {
  combined->llr += llr;
  for (int bit = 0; bit < PACKET_BITS; bit++)
    combined->sum[bit] += scale * (float)bit_llrs[bit];
  for (int k = 0; k < VARYING_BITS; k++)
    if (psip->is_fixed[k])
      combined->sum[varying_bit(k)] += scale * (float)bit_llrs[varying_bit(k)];
}

static void add_copy(AtscPsip *psip, CombinedPacket *combined,
                     const int8_t bit_llrs[CODEWORD_BITS], float llr) {
  const float scale = copy_probability(llr, COPY_RATE) / LLR_SCALE;
  add_contents(psip, combined, bit_llrs, llr, scale);
  if (combined->copies == MAX_COPIES) { // forget the oldest
    psip->finished_copies++;
    size_t rest = (size_t)--combined->copies;
    memmove(combined->counter_probabilities,
            combined->counter_probabilities + 1,
            rest * sizeof combined->counter_probabilities[0]);
    memmove(combined->varying, combined->varying + 1,
            rest * sizeof combined->varying[0]);
  }
  int copy = combined->copies++;
  for (int counter = 0; counter < COUNTERS; counter++)
    combined->counter_probabilities[copy][counter] = 1.0f / COUNTERS;
  for (int k = 0; k < VARYING_BITS; k++)
    combined->varying[copy][k] = scale * (float)bit_llrs[varying_bit(k)];
  revise_counters(psip, combined);
}

// Once in a while the code turns a wrong sum into some other codeword. A real
// repair changes few bits, most of them doubtful anyway; that one changes many.
static bool is_plausible(const CombinedPacket *combined,
                         const uint8_t codeword[SEGMENT_BYTES]) {
  float all = 0, changed = 0;
  for (int bit = 0; bit < CODEWORD_BITS; bit++) {
    float expected = combined->expected[bit];
    all += fabsf(expected);
    if (bit_at(codeword, bit) != (expected > 0))
      changed += fabsf(expected);
  }
  return changed <= MOST_CHANGED * all / CODEWORD_BITS;
}

// Fills the codeword with the most likely value of each bit, and finds the
// least sure of those in a range.
static void decide_bits(const CombinedPacket *combined, int from, int to,
                        uint8_t codeword[SEGMENT_BYTES], int doubtful[],
                        int doubtful_count) {
  float reliability[CODEWORD_BITS];
  memset(codeword, 0, SEGMENT_BYTES);
  for (int bit = 0; bit < CODEWORD_BITS; bit++) {
    float expected = combined->expected[bit];
    codeword[bit / 8] |= (uint8_t)((expected > 0) << (7 - bit % 8));
    reliability[bit] = fabsf(expected);
  }
  for (int k = 0; k < doubtful_count; k++) {
    int least = from;
    for (int bit = from; bit < to; bit++)
      if (reliability[bit] < reliability[least])
        least = bit;
    doubtful[k] = least;
    reliability[least] = INFINITY;
  }
}

static void flip_bit(uint8_t *bytes, int bit) {
  bytes[bit / 8] ^= (uint8_t)(0x80 >> bit % 8);
}

// Flips those of the doubtful bits that are set in `flips`.
static void flip_doubtful(uint8_t *bytes, const int doubtful[],
                          uint32_t flips) {
  for (int k = 0; flips >> k; k++)
    if (flips >> k & 1)
      flip_bit(bytes, doubtful[k]);
}

// Chase decoding: try the least reliable bits both ways, until the code can
// repair what else is wrong.
static bool repair_by_parity(const CombinedPacket *combined,
                             uint8_t codeword[SEGMENT_BYTES]) {
  uint8_t received[SEGMENT_BYTES];
  int doubtful[CHASE_BITS];
  decide_bits(combined, 0, CODEWORD_BITS, received, doubtful, CHASE_BITS);
  for (uint32_t flips = 0; flips < 1u << CHASE_BITS; flips++) {
    memcpy(codeword, received, SEGMENT_BYTES);
    flip_doubtful(codeword, doubtful, flips);
    if (atsc_rs_decode(codeword) >= 0 && is_plausible(combined, codeword))
      return true;
  }
  return false;
}

// Whether all copies together fit this codeword, whatever their counters are.
// `baseline` is the part of their LLR that estimate_counters() leaves out.
static bool fits_copies(const AtscPsip *psip, const CombinedPacket *combined,
                        const uint8_t codeword[SEGMENT_BYTES],
                        const float baseline[MAX_COPIES]) {
  float expected[VARYING_BITS], probabilities[COUNTERS], llr = 0;
  for (int k = 0; k < VARYING_BITS; k++)
    expected[k] = bit_at(codeword, varying_bit(k)) ? 100 : -100;
  for (int copy = 0; copy < combined->copies; copy++) {
    llr += estimate_counters(psip, combined->varying[copy], expected,
                             probabilities) -
           baseline[copy];
    if (llr < REJECTED_FIT) // nearly all give up here
      return false;
  }
  return llr >= ACCEPTED_FIT;
}

// The parity bits that are the same with any counter, one after another
static uint32_t fixed_parity_bits(const AtscPsip *psip,
                                  const uint8_t parity[PARITY_BYTES]) {
  uint32_t bits = 0;
  for (int k = COUNTER_BITS; k < VARYING_BITS; k++) {
    if (psip->is_fixed[k])
      bits = bits << 1 | bit_at(parity, k - COUNTER_BITS);
  }
  return bits;
}

// On the weakest signals the contents are nearly right long before the counters
// of the copies are clear, and with them the parity. But the parity follows
// from the contents: so try their least reliable bits both ways, until it fits
// the copies or, for a table that ends in the same packet, its checksum is
// right. The fixed bits of the parity rule out most tries at once.
static bool repair_by_contents(const AtscPsip *psip,
                               const CombinedPacket *combined,
                               uint8_t codeword[SEGMENT_BYTES]) {
  uint8_t received[SEGMENT_BYTES], parity[PARITY_BYTES];
  int doubtful[CONTENT_CHASE_BITS];
  decide_bits(combined, PACKET_HEADER * 8, PACKET_BITS, received, doubtful,
              CONTENT_CHASE_BITS);
  float expected_errors = 0; // among the other bits
  for (int bit = PACKET_HEADER * 8; bit < PACKET_BITS; bit++)
    expected_errors += (1 - fabsf(combined->expected[bit])) / 2;
  for (int k = 0; k < CONTENT_CHASE_BITS; k++)
    expected_errors -= (1 - fabsf(combined->expected[doubtful[k]])) / 2;
  if (expected_errors > MAX_WRONG_BITS)
    return false;
  received[PACKET_HEADER - 1] &= 0xf0; // any counter will do
  atsc_rs_parity(received, parity);
  uint32_t mismatch = fixed_parity_bits(psip, received + PACKET_DATA) ^
                      fixed_parity_bits(psip, parity);
  uint32_t change[CONTENT_CHASE_BITS]; // of the fixed bits, by each flip
  for (int k = 0; k < CONTENT_CHASE_BITS; k++) {
    uint8_t flipped[PACKET_DATA] = {0};
    flip_bit(flipped, doubtful[k]);
    atsc_rs_parity(flipped, parity);
    change[k] = fixed_parity_bits(psip, parity);
  }
  float baseline[MAX_COPIES] = {0};
  for (int copy = 0; copy < combined->copies; copy++)
    for (int k = 0; k < VARYING_BITS; k++)
      baseline[copy] += log_cosh(combined->varying[copy][k] / 2);
  uint32_t flips = 0;
  for (uint32_t turn = 1;; turn++) {
    if (mismatch == 0) {
      memcpy(codeword, received, PACKET_DATA);
      flip_doubtful(codeword, doubtful, flips);
      atsc_rs_parity(codeword, codeword + PACKET_DATA);
      if (holds_whole_table(codeword)
              ? has_checksum(codeword + SECTION_START)
              : fits_copies(psip, combined, codeword, baseline))
        return true;
    }
    if (turn == 1u << CONTENT_CHASE_BITS)
      return false;
    int to_flip = 0; // a Gray code: each try differs from the last by one bit
    while (!(turn >> to_flip & 1))
      to_flip++;
    flips ^= 1u << to_flip;
    mismatch ^= change[to_flip];
  }
}

static bool repair(const AtscPsip *psip, const CombinedPacket *combined,
                   uint8_t codeword[SEGMENT_BYTES]) {
  return repair_by_parity(combined, codeword) ||
         repair_by_contents(psip, combined, codeword);
}

// Returns whether the program association table is in this packet.
static bool look_for_program_table(AtscReceiver *receiver,
                                   const int8_t bit_llrs[CODEWORD_BITS],
                                   const SoftPacket *packet) {
  AtscPsip *psip = receiver->psip;
  CombinedPacket *program_table = &psip->program_table;
  float copy = 0;
  if (program_table->llr > 0) {
    copy = match_copy(psip, program_table, packet);
    if (is_noise(program_table, copy, PROGRAM_TABLE_RATE)) {
      clear_combined(program_table);
      expect_program_table(psip);
      return false;
    }
  }
  float other = match_program_table(packet);
  float llr = fmaxf(copy, other);
  float probability = copy_probability(llr, PROGRAM_TABLE_RATE);
  if (probability < MIN_PROBABILITY)
    return false;
  if (other > copy) {
    if (remains_likelier(program_table, other))
      return true;
    clear_combined(program_table);
  }
  add_contents(psip, program_table, bit_llrs, llr, probability / LLR_SCALE);
  bool is_table = expect_program_table(psip);
  uint8_t codeword[SEGMENT_BYTES];
  bool repaired = repair_by_contents(psip, program_table, codeword);
  if (repaired)
    read_packet(receiver, codeword);
  if (repaired || !is_table) {
    clear_combined(program_table);
    expect_program_table(psip);
  }
  if (receiver->station.id_known) // which helps to read the channels
    for (int byte = STREAM_ID_START; byte < STREAM_ID_START + 2; byte++)
      expect_byte(program_table->sum, byte, codeword[byte], 0xff,
                  KNOWN_CONFIDENCE);
  return true;
}

// Gives up what has been collected of the packet a table starts in.
static void clear_first(AtscPsip *psip) {
  clear_combined(&psip->first);
  if (psip->next_bytes == 0)
    psip->kept.count = 0;
}

// Returns whether a table starts in this packet.
static bool look_for_first(AtscReceiver *receiver, int64_t number,
                           const int8_t bit_llrs[CODEWORD_BITS],
                           const SoftPacket *packet) {
  AtscPsip *psip = receiver->psip;
  CombinedPacket *first = &psip->first;
  float copy = 0;
  if (first->copies > 0) {
    copy = match_copy(psip, first, packet);
    if (is_noise(first, copy, COPY_RATE)) {
      psip->finished_copies += first->copies;
      clear_first(psip);
      expect_first(psip);
      return false;
    }
  }
  float other = match_first(psip, packet); // or the start of another table
  float llr = fmaxf(copy, other);
  if (copy_probability(llr, COPY_RATE) < MIN_PROBABILITY)
    return false;
  if (other > copy) {
    if (remains_likelier(first, other))
      return true;
    clear_first(psip);
  }
  add_copy(psip, first, bit_llrs, llr);
  psip->kept.latest_copy = number;
  bool is_table = expect_first(psip);
  uint8_t codeword[SEGMENT_BYTES];
  bool repaired = repair(psip, first, codeword);
  if (repaired) {
    psip->finished_copies += first->copies;
    read_packet(receiver, codeword);
  }
  if (repaired || !is_table) { // look out for a new one
    clear_first(psip);
    expect_first(psip);
  }
  return true;
}

// Where in this packet the rest of the table most likely starts, or 0 if it
// does not, and its LLR. If it follows right behind the last part, the PID is
// enough: another table cannot start before this one ends.
static int find_start(const AtscPsip *psip, const SoftPacket *packet,
                      bool follows, float *best_llr) {
  enum { QUICK_BYTES = 32 };
  const CombinedPacket *next = &psip->next;
  int best_start = 0;
  *best_llr = 0;
  for (int start = PACKET_HEADER; start <= LAST_START; start++) {
    if (!can_start_at(psip, start) ||
        match_expected(packet, psip->next_expected, start,
                       start + QUICK_BYTES) < 0)
      continue;
    float llr = start == PACKET_HEADER ? 0 : logf(FILLER_IN_FRONT);
    if (start == next->start) {
      llr += match_copy(psip, next, packet);
    } else {
      float expected[CODEWORD_BITS];
      expect_next_at(psip, start, expected);
      for (int bit = 0; bit < CODEWORD_BITS; bit++)
        expected[bit] = to_confidence(expected[bit]);
      llr += match_expected(packet, expected, 0, PACKET_DATA);
    }
    if (llr > *best_llr) {
      *best_llr = llr;
      best_start = start;
    }
  }
  if (!follows)
    return best_start;
  float pid_llr =
      match_common(packet, 0, NEXT_PART_START, COUNT(NEXT_PART_START));
  if (best_start == 0 || pid_llr > *best_llr) {
    *best_llr = pid_llr;
    best_start = PACKET_HEADER;
  }
  *best_llr += logf(FOLLOWING_RATE / COPY_RATE);
  return best_start;
}

// Whether this is another copy of the packet with the last part that was read
static bool is_last_part(const AtscPsip *psip, const SoftPacket *packet) {
  float llr = match_expected(packet, psip->last_part, 0, PACKET_DATA);
  return copy_probability(llr, COPY_RATE) > 0.5f;
}

// Whether a packet comes right behind a copy of the last part. Notes if it is
// one itself.
static bool follows_last_part(const AtscPsip *psip, int64_t number,
                              const SoftPacket *packet,
                              int64_t *after_last_part) {
  const bool follows = number == *after_last_part;
  if (is_last_part(psip, packet))
    *after_last_part = number + 1;
  return follows;
}

// Returns whether the next part of the table is in this packet.
static bool look_for_next(AtscReceiver *receiver,
                          const int8_t bit_llrs[CODEWORD_BITS],
                          const SoftPacket *packet, bool follows) {
  AtscPsip *psip = receiver->psip;
  CombinedPacket *next = &psip->next;
  float llr;
  int start = find_start(psip, packet, follows, &llr);
  if (copy_probability(llr, COPY_RATE) < MIN_PROBABILITY)
    return false;
  if (start != next->start) {
    if (remains_likelier(next, llr))
      return true;
    clear_combined(next);
    next->start = start;
    expect_next_at(psip, start, next->prior);
  }
  add_copy(psip, next, bit_llrs, llr);
  update_expected(next);
  uint8_t codeword[SEGMENT_BYTES];
  if (!repair(psip, next, codeword))
    return true;
  int table_bytes = psip->table_bytes;
  bool is_last =
      table_bytes + PACKET_DATA - start >= section_length(psip->table);
  read_packet(receiver, codeword);
  if (psip->table_bytes != table_bytes)
    return true;
  if (is_last && payload_start(codeword) == start)
    psip->table_bytes = 0; // the table must have changed
  expect_next(psip);
  return true;
}

// The length of a table that has only been seen in damaged copies: the average
// of all that are possible.
static float expected_length(const CombinedPacket *first) {
  const int field = (SECTION_START + 1) * 8 + 4; // see section_length()
  float length = 0;
  for (int bit = field; bit < field + 12; bit++)
    length = 2 * length + (1 + first->expected[bit]) / 2;
  return 3 + length;
}

// How much the copies add to what was expected of a packet without them.
static float learned_share(const CombinedPacket *combined) {
  if (combined->copies == 0)
    return 0;
  float learned = 0, unknown = 0;
  for (int bit = 0; bit < CODEWORD_BITS; bit++) {
    float before = fabsf(to_confidence(combined->prior[bit]));
    learned += fabsf(combined->expected[bit]) - before;
    unknown += 1 - before;
  }
  return fmaxf(learned, 0) / unknown;
}

// How much of the whole table is known: what has been read, and a share of the
// part that comes next.
static float table_confidence(const AtscPsip *psip) {
  if (psip->next_bytes == 0) {
    float length = expected_length(&psip->first);
    float part = fminf(length, PACKET_DATA - SECTION_START);
    return learned_share(&psip->first) * part / length;
  }
  int length = psip->table_bytes + psip->next_bytes;
  int start = psip->next.copies > 0 ? psip->next.start : PACKET_HEADER;
  float part = fminf((float)psip->next_bytes, (float)(PACKET_DATA - start));
  return ((float)psip->table_bytes + learned_share(&psip->next) * part) /
         (float)length;
}

static void report_progress(AtscReceiver *receiver) {
  const AtscPsip *psip = receiver->psip;
  AtscStats *stats = &receiver->stats;
  int copies = psip->finished_copies + psip->first.copies + psip->next.copies;
  float confidence = table_confidence(psip);
  int read_copies;
  float read_confidence;
  if (atsc_channel_reader_progress(psip->channel_reader, &read_copies,
                                   &read_confidence)) {
    copies = read_copies > copies ? read_copies : copies;
    confidence = fmaxf(confidence, read_confidence);
  }
  // More copies do not make it less sure, even if they show that the table is
  // longer than it seemed.
  bool same_table =
      psip->finished_copies > 0 || copies >= atomic_load(&stats->psip_copies);
  if (same_table)
    confidence = fmaxf(confidence, atomic_load(&stats->psip_confidence));
  atomic_store(&stats->psip_copies, copies);
  atomic_store(&stats->psip_confidence, confidence);
}

// Returns whether there are more copies of the table now.
static bool read_channels(AtscReceiver *receiver, int64_t number,
                          const SoftPacket *packet) {
  AtscChannelReader *reader = receiver->psip->channel_reader;
  const AtscStation *station = &receiver->station;
  uint8_t section[MAX_SECTION];
  if (atsc_channel_reader_add(
          reader, number, packet->confidence,
          station->id_known ? station->transport_stream_id : -1, section))
    start_table(receiver, section, section_length(section));
  int copies;
  float confidence;
  return atsc_channel_reader_progress(reader, &copies, &confidence) &&
         copies > atomic_load(&receiver->stats.psip_copies);
}

static void unpack(const AtscPsip *psip, const int8_t bit_llrs[CODEWORD_BITS],
                   SoftPacket *packet) {
  for (int bit = 0; bit < CODEWORD_BITS; bit++)
    packet->confidence[bit] = psip->confidence_of[bit_llrs[bit] + 128];
}

// For the match_ functions
static void prepare_to_match(SoftPacket *packet) {
  // The counter tells the others nothing by itself.
  memset(packet->confidence + varying_bit(0), 0, COUNTER_BITS * sizeof(float));
  atsc_background_llr(packet->confidence, FILLER_SHARE, packet->background);
}

static void keep_packet(AtscPsip *psip, int64_t number,
                        const int8_t bit_llrs[CODEWORD_BITS]) {
  KeptPackets *kept = &psip->kept;
  if (psip->first.copies == 0 || kept->count == MOST_KEPT ||
      number >= kept->latest_copy + KEPT_PER_COPY)
    return;
  PsipPacket *packet = &kept->packets[kept->count++];
  packet->number = number;
  memcpy(packet->bit_llrs, bit_llrs, sizeof packet->bit_llrs);
}

// Looks for the next part of the table in a few of the packets that were kept.
// Returns whether there are more copies of it now.
static bool search_kept(AtscReceiver *receiver) {
  AtscPsip *psip = receiver->psip;
  KeptPackets *kept = &psip->kept;
  bool found = false;
  for (int k = 0; k < KEPT_PER_COPY && kept->searched < kept->count; k++) {
    const PsipPacket *input = &kept->packets[kept->searched++];
    SoftPacket packet;
    unpack(psip, input->bit_llrs, &packet);
    prepare_to_match(&packet);
    bool follows =
        follows_last_part(psip, input->number, &packet, &kept->after_last_part);
    found |= look_for_next(receiver, input->bit_llrs, &packet, follows);
  }
  return found;
}

static void read_damaged_packet(AtscReceiver *receiver, int64_t number,
                                const int8_t bit_llrs[CODEWORD_BITS]) {
  AtscPsip *psip = receiver->psip;
  SoftPacket packet;
  unpack(psip, bit_llrs, &packet);
  if (!psip->complete && read_channels(receiver, number, &packet))
    report_progress(receiver);
  if (psip->next_bytes > 0 && number % SEARCH_INTERVAL == 0 &&
      search_kept(receiver))
    report_progress(receiver);
  prepare_to_match(&packet);
  uint8_t table[PACKET_DATA];
  if (!receiver->station.id_known &&
      atsc_id_reader_add(psip->id_reader, number, packet.confidence, table))
    read_packet(receiver, table);
  if (is_empty(&packet))
    return;
  if (!receiver->station.id_known &&
      look_for_program_table(receiver, bit_llrs, &packet))
    return;
  bool found = look_for_first(receiver, number, bit_llrs, &packet);
  if (psip->next_bytes > 0) {
    bool follows =
        follows_last_part(psip, number, &packet, &psip->after_last_part);
    found = found || look_for_next(receiver, bit_llrs, &packet, follows);
  } else if (!psip->complete) {
    keep_packet(psip, number, bit_llrs);
  }
  if (found)
    report_progress(receiver);
}

// --- Interface ---

void atsc_psip_send(AtscReceiver *receiver, const uint8_t packet[PACKET_DATA]) {
  if (packet_pid(packet) != PROGRAM_TABLE_PID && packet_pid(packet) != PSIP_PID)
    return;
  PsipPacket *output = atsc_queue_begin_write(&receiver->packets);
  output->intact = true;
  memcpy(output->bytes, packet, sizeof output->bytes);
  atsc_queue_end_write(&receiver->packets);
}

void atsc_psip_send_damaged(AtscReceiver *receiver, int64_t number,
                            const int8_t bit_llrs[CODEWORD_BITS]) {
  PsipPacket *output = atsc_queue_begin_write(&receiver->packets);
  output->intact = false;
  output->number = number;
  memcpy(output->bit_llrs, bit_llrs, sizeof output->bit_llrs);
  atsc_queue_end_write(&receiver->packets);
}

void *atsc_psip_run(void *arg) {
  AtscReceiver *receiver = arg;
  PsipPacket *input;
  while ((input = atsc_queue_begin_read(&receiver->packets))) {
    // Once stopped, only keep the queue moving so the other stages can end.
    if (!atomic_load(&receiver->stop)) {
      if (input->intact)
        read_packet(receiver, input->bytes);
      else
        read_damaged_packet(receiver, input->number, input->bit_llrs);
    }
    atsc_queue_end_read(&receiver->packets);
  }
  return NULL;
}

AtscPsip *atsc_psip_create(void) {
  AtscPsip *psip = calloc(1, sizeof *psip);
  if (!psip)
    return NULL;
  psip->id_reader = atsc_id_reader_create();
  psip->channel_reader = atsc_channel_reader_create();
  if (!psip->id_reader || !psip->channel_reader) {
    atsc_psip_destroy(psip);
    return NULL;
  }
  init_confidences(psip);
  atsc_init_counter_signs(psip->counter_signs);
  find_fixed_bits(psip);
  expect_first(psip);
  memcpy(psip->typical_first, psip->first.expected, sizeof psip->typical_first);
  expect_program_table(psip);
  return psip;
}

void atsc_psip_destroy(AtscPsip *psip) {
  if (!psip)
    return;
  atsc_id_reader_destroy(psip->id_reader);
  atsc_channel_reader_destroy(psip->channel_reader);
  free(psip);
}
