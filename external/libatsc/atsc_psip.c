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
 * Reed-Solomon code can repair the rest, and tell for sure that it did.
 *
 * A damaged first packet is recognised by the bits that every such table has in
 * common. Other packets can look alike, so copies that resemble each other are
 * added up in groups. From there on it is known what to look for, as the
 * channels of a station differ in little more than their names.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
  PSIP_PID = 0x1ffb,
  TABLE_ID = 0xc8, // terrestrial virtual channel table
  MAX_SECTION = 1024,
  SECTION_HEADER = 10, // bytes before the first channel
  CHANNEL_BYTES = 32,  // of each channel, before its descriptors
  TABLE_END = 6,       // bytes after the last channel, mostly the checksum

  PACKET_BITS = PACKET_DATA * 8,
  CODEWORD_BITS = SEGMENT_BYTES * 8,
  PACKET_HEADER = 3, // the sync byte is not counted
  HEADER_BITS = PACKET_HEADER * 8,
  SECTION_START = PACKET_HEADER + 1, // in a packet that starts with a table
  LAST_START = PACKET_DATA - 40, // of a payload that is not too short to tell
  COMMON_BITS = 32 * 8, // at the start of a packet, much alike in other tables
  GROUPS = 32,
  COUNTERS = 16, // values of the continuity counter in the header
  DOUBTFUL = 8,  // bits to try both ways
};
// For a copy to be considered, in standard deviations
#define MIN_FIRST_SCORE 3.0f
#define MIN_NEXT_SCORE 4.0f
#define MIN_MOVED_SCORE 6.0f // there are many places to try
#define MIN_BALANCE 0.3f     // between the zeros and the ones of a score
#define MIN_ALIKE 0.6f       // between the scores of copies of the same packet
#define MIN_MATCH 0.1f       // correlation of a copy with the others
#define MIN_SURE 2.5f        // to take a bit as wrong, in standard deviations

// What a packet should look like, or its payload
typedef struct {
  int8_t bits[PACKET_BITS]; // -1 or 1 for a 0 or 1, 0 if it can be either
  float trust;              // in these, in standard deviations of a sum
} Pattern;

// Damaged copies of what seems to be the same packet
typedef struct {
  const Pattern *pattern; // what they look like
  int start;              // the byte of a packet where the pattern starts
  int copies;
  uint32_t born;                      // by number of groups started
  float typical_score, typical_match; // of its copies
  float sum[CODEWORD_BITS];
  float power; // of the noise in the sum, at most
  bool done;   // it could be repaired, so more copies add nothing
} Group;

struct AtscPsip {
  uint8_t table[MAX_SECTION]; // as far as it has been read, then a guess
  int table_bytes;            // read so far
  int first_bytes;            // of those, from the packet it starts in
  bool complete;

  Pattern first, next;
  Group first_groups[GROUPS];
  Group next_groups[LAST_START + 1]; // by the byte that the payload starts at
  // -1 for the bits that change with the continuity counter, 1 for the others
  int8_t counter_signs[COUNTERS][CODEWORD_BITS];
  uint32_t groups_started;
};

// --- The table ---

static int section_length(const uint8_t *section) {
  return 3 + ((section[1] & 0x0f) << 8 | section[2]);
}

static int channel_length(const uint8_t *channel) {
  return CHANNEL_BYTES + ((channel[30] & 0x03) << 8 | channel[31]);
}

static int channel_count(const uint8_t *section) {
  return section[SECTION_HEADER - 1];
}

// Reads channels until the end of the section, or of what there is of it.
static AtscStation read_station(const uint8_t *section, int bytes) {
  AtscStation station = {.missing_channels = channel_count(section)};
  station.transport_stream_id = (uint16_t)(section[3] << 8 | section[4]);
  int offset = SECTION_HEADER;
  while (station.missing_channels > 0 && offset + CHANNEL_BYTES <= bytes &&
         station.channel_count < ATSC_MAX_CHANNELS) {
    const uint8_t *entry = section + offset;

    AtscChannel channel = {
        .major = (uint16_t)((entry[14] & 0x0f) << 6 | entry[15] >> 2),
        .minor = (uint16_t)((entry[15] & 0x03) << 8 | entry[16])};
    for (int k = 0; k < ATSC_NAME_CHARS; k++) { // UTF-16, padded with zeros
      unsigned character = (unsigned)entry[2 * k] << 8 | entry[2 * k + 1];
      channel.name[k] = character == 0                       ? '\0'
                        : character < ' ' || character > '~' ? '?'
                                                             : (char)character;
    }
    bool hidden = entry[26] & 0x10;
    if (!hidden)
      station.channels[station.channel_count++] = channel;
    station.missing_channels--;
    offset += channel_length(entry);
  }
  return station;
}

static uint32_t crc32_mpeg(const uint8_t *bytes, int count) {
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
    return crc32_mpeg(table, bytes) == 0;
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

// --- What to look for ---

// The first bit is the highest one of the first byte.
static bool bit_at(const uint8_t *bytes, int bit) {
  return bytes[bit / 8] >> (7 - bit % 8) & 1;
}

static void expect(Pattern *pattern, int byte, uint8_t value, uint8_t mask) {
  for (int bit = 0; bit < 8; bit++)
    if (bit_at(&mask, bit))
      pattern->bits[byte * 8 + bit] = bit_at(&value, bit) ? 1 : -1;
}

static void expect_first(Pattern *pattern) {
  expect(pattern, 0, 0x40 | PSIP_PID >> 8, 0xdf);
  expect(pattern, 1, PSIP_PID & 0xff, 0xff);
  expect(pattern, 2, 0x10, 0xf0);
  expect(pattern, 3, 0, 0xff);
  const int section = SECTION_START, channel = section + SECTION_HEADER;
  expect(pattern, section, TABLE_ID, 0xff);
  expect(pattern, section + 1, 0xf0, 0xfc);
  expect(pattern, section + 5, 0xc1, 0xc1);
  for (int k = 6; k < 9; k++) // section, last section and protocol version
    expect(pattern, section + k, 0, 0xff);
  for (int k = 0; k < ATSC_NAME_CHARS; k++)
    expect(pattern, channel + 2 * k, 0, 0xff); // the names are in Latin letters
  expect(pattern, channel + 14, 0xf0, 0xf0);
  expect(pattern, channel + 17, 0x04, 0xff); // 8-VSB
  pattern->trust = 3;                        // they are certain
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

static void expect_next(AtscPsip *psip) {
  Pattern *pattern = &psip->next;
  memset(pattern, 0, sizeof *pattern);
  memset(psip->next_groups, 0, sizeof psip->next_groups);
  if (psip->complete || psip->table_bytes < SECTION_HEADER)
    return;
  int end = guess_rest(psip->table, psip->table_bytes);
  if (end > section_length(psip->table) - TABLE_END)
    end = section_length(psip->table) - TABLE_END;

  for (int byte = 0; byte < PACKET_DATA && psip->table_bytes + byte < end;
       byte++)
    expect(pattern, byte, psip->table[psip->table_bytes + byte], 0xff);
  pattern->trust = 0.5f; // about nine in ten are right
}

// How much bits look like the pattern, in standard deviations. The zeros and
// the ones both have to, and count for the same: empty packets have most of the
// zeros right too.
static float score(const Pattern *pattern, const int8_t *bits, int count) {
  int zeros = 0, zeros_sum = 0, ones = 0, ones_sum = 0, power = 0;
  for (int bit = 0; bit < count; bit++) {
    int expected = pattern->bits[bit], value = bits[bit];
    zeros += expected < 0;
    zeros_sum -= expected < 0 ? value : 0;
    ones += expected > 0;
    ones_sum += expected > 0 ? value : 0;
    power += expected ? value * value : 0;
  }
  if (zeros == 0 || ones == 0)
    return 0;
  float zeros_mean = (float)zeros_sum / (float)zeros;
  float ones_mean = (float)ones_sum / (float)ones;
  if (zeros_mean < MIN_BALANCE * ones_mean ||
      ones_mean < MIN_BALANCE * zeros_mean)
    return 0;
  float mean_power = (float)power / (float)(zeros + ones) + 1e-6f;
  return (zeros_mean + ones_mean) /
         sqrtf(mean_power * (1.0f / (float)zeros + 1.0f / (float)ones));
}

// --- Intact packets ---

// Puts the next bytes of the table in place, if that is what they are.
static void extend_table(AtscReceiver *receiver, const uint8_t *bytes,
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
    return;
  psip->table_bytes = total;
  psip->complete = total == length;
  expect_next(psip);

  if (total < SECTION_HEADER)
    return;
  AtscStation station = read_station(psip->table, total);
  pthread_mutex_lock(&receiver->station_lock);
  receiver->station = station;
  pthread_mutex_unlock(&receiver->station_lock);
}

// A repeat of the same table leaves what has been read of it alone.
static void start_table(AtscReceiver *receiver, const uint8_t *bytes,
                        int count) {
  AtscPsip *psip = receiver->psip;
  int known = count < psip->table_bytes ? count : psip->table_bytes;
  if (known > 0 && (psip->complete || count == psip->first_bytes) &&
      memcmp(bytes, psip->table, (size_t)known) == 0)
    return;
  psip->table_bytes = 0;
  extend_table(receiver, bytes, count);
  psip->first_bytes = count;
}

static int payload_start(const uint8_t packet[PACKET_DATA]) {
  bool adaptation_field = packet[2] & 0x20;
  return PACKET_HEADER + (adaptation_field ? 1 + packet[PACKET_HEADER] : 0);
}

void atsc_psip_packet(AtscReceiver *receiver,
                      const uint8_t packet[PACKET_DATA]) {
  if (((packet[0] & 0x1f) << 8 | packet[1]) != PSIP_PID || !(packet[2] & 0x10))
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

  const AtscPsip *psip = receiver->psip;
  int count = next_section - position;
  bool completes = psip->table_bytes + count == section_length(psip->table);
  if (psip->table_bytes > 0 && !psip->complete &&
      (completes || !section_starts))
    extend_table(receiver, packet + position, count);
  // Then the sections that start in this packet.
  while (next_section < PACKET_DATA && packet[next_section] != 0xff) {
    const uint8_t *section = packet + next_section;
    count = PACKET_DATA - next_section;
    if (count >= 3 && count > section_length(section))
      count = section_length(section);
    if (section[0] == TABLE_ID && is_consistent(section, count))
      start_table(receiver, section, count);
    next_section += count;
  }
}

// --- Damaged packets ---

// Correlation of a copy with the group. Leaves out the start: other tables have
// much of that in common.
static float correlate(const Group *group, const int8_t bits[CODEWORD_BITS]) {
  const float count = PACKET_BITS - COMMON_BITS;
  float group_total = 0, group_energy = 0;
  float copy_total = 0, copy_energy = 0, product = 0;
  for (int bit = COMMON_BITS; bit < PACKET_BITS; bit++) {
    float sum = group->sum[bit], value = bits[bit];
    group_total += sum;
    group_energy += sum * sum;
    copy_total += value;
    copy_energy += value * value;
    product += sum * value;
  }
  product -= group_total * copy_total / count;
  group_energy -= group_total * group_total / count;
  copy_energy -= copy_total * copy_total / count;
  return product / sqrtf(fmaxf(group_energy * copy_energy, 1e-6f));
}

// Each copy has another continuity counter, and so another parity too. But the
// code is linear: a certain change of the counter always flips the same bits.
static void init_counter_signs(AtscPsip *psip) {
  for (int counter = 0; counter < COUNTERS; counter++) {
    uint8_t change[SEGMENT_BYTES] = {[2] = (uint8_t)counter};
    atsc_rs_parity(change, change + PACKET_DATA);
    for (int bit = 0; bit < CODEWORD_BITS; bit++)
      psip->counter_signs[counter][bit] = bit_at(change, bit) ? -1 : 1;
  }
}

// The change of the counter that makes a copy fit the group best.
static const int8_t *match_counter(const AtscPsip *psip, const Group *group,
                                   const int8_t bits[CODEWORD_BITS]) {
  const int8_t *best = psip->counter_signs[0];
  float most = -INFINITY;
  for (int counter = 0; counter < COUNTERS; counter++) {
    const int8_t *signs = psip->counter_signs[counter];
    float product = 0;
    for (int bit = 0; bit < CODEWORD_BITS; bit++)
      product += group->sum[bit] * (float)(bits[bit] * signs[bit]);
    if (product > most) {
      most = product;
      best = signs;
    }
  }
  return best;
}

// Chase decoding: try the most doubtful bits both ways, until the code can
// repair what else is wrong.
static bool repair(const Group *group, uint8_t codeword[SEGMENT_BYTES]) {
  uint8_t received[SEGMENT_BYTES] = {0};
  float sureness[CODEWORD_BITS];
  const Pattern *pattern = group->pattern;
  const int first_bit = group->start * 8;
  float trust = pattern->trust * sqrtf(group->power);
  for (int bit = 0; bit < CODEWORD_BITS; bit++) {
    float value = group->sum[bit];
    if (bit >= first_bit && bit < PACKET_BITS)
      value += trust * pattern->bits[bit - first_bit];
    received[bit / 8] |= (uint8_t)((value > 0) << (7 - bit % 8));
    sureness[bit] = fabsf(value);
  }
  int doubtful[DOUBTFUL];
  for (int k = 0; k < DOUBTFUL; k++) {
    int least = 0;
    for (int bit = 0; bit < CODEWORD_BITS; bit++)
      if (sureness[bit] < sureness[least])
        least = bit;
    doubtful[k] = least;
    sureness[least] = INFINITY;
  }
  for (int flips = 0; flips < 1 << DOUBTFUL; flips++) {
    memcpy(codeword, received, SEGMENT_BYTES);
    for (int k = 0; k < DOUBTFUL; k++)
      if (flips >> k & 1)
        codeword[doubtful[k] / 8] ^= (uint8_t)(0x80 >> doubtful[k] % 8);
    if (atsc_rs_decode(codeword) >= 0)
      return true;
  }
  return false;
}

static void start_group(Group *group, const Pattern *pattern, int start,
                        float copy_score) {
  *group =
      (Group){.pattern = pattern, .start = start, .typical_score = copy_score};
}

static float mean_power(const int8_t *bits, int count) {
  int power = 0;
  for (int bit = 0; bit < count; bit++)
    power += bits[bit] * bits[bit];
  return (float)power / (float)count;
}

// Moves what is typical a bit towards the latest value.
static void follow(float *typical, float latest) {
  *typical += (latest - *typical) / 8;
}

// Returns true once the sum has turned into an intact packet.
static bool add_copy(const AtscPsip *psip, Group *group,
                     const int8_t bits[CODEWORD_BITS], float copy_score,
                     uint8_t codeword[SEGMENT_BYTES]) {
  const int8_t *signs = match_counter(psip, group, bits);
  for (int bit = 0; bit < CODEWORD_BITS; bit++)
    group->sum[bit] += (float)(bits[bit] * signs[bit]);
  group->power += mean_power(bits, CODEWORD_BITS);
  group->copies++;
  follow(&group->typical_score, copy_score);
  if (group->copies == 1 || group->done)
    return false;
  group->done = repair(group, codeword);
  return group->done;
}

static bool are_alike(float one_score, float other_score) {
  return one_score >= MIN_ALIKE * other_score &&
         other_score >= MIN_ALIKE * one_score;
}

// A group can be of some other packet that starts much like the table. Then it
// has expected bits wrong, and a real copy is told apart by having those right.
static bool belongs(const Group *group, const int8_t bits[CODEWORD_BITS]) {
  const Pattern *pattern = group->pattern;
  float sure = MIN_SURE * sqrtf(group->power);
  int right = 0;
  for (int bit = 0; bit < PACKET_BITS; bit++)
    if (group->sum[bit] * pattern->bits[bit] < -sure)
      right += pattern->bits[bit] * bits[bit];
  return right <= 0;
}

// The group that a copy of a first packet belongs to, or else a new one in
// place of the one that is missed least.
static Group *find_group(AtscPsip *psip, const int8_t bits[CODEWORD_BITS],
                         float copy_score) {
  Group *best = NULL, *least = psip->first_groups;
  float best_match = MIN_MATCH;
  for (int index = 0; index < GROUPS; index++) {
    Group *group = &psip->first_groups[index];
    if (group->copies < least->copies ||
        (group->copies == least->copies && group->born < least->born))
      least = group;
    if (group->copies == 0 || !are_alike(copy_score, group->typical_score))
      continue;
    float match = correlate(group, bits);
    if (match > best_match && match > group->typical_match / 2 &&
        belongs(group, bits)) {
      best_match = match;
      best = group;
    }
  }
  if (best) {
    if (best->copies == 1)
      best->typical_match = best_match;
    follow(&best->typical_match, best_match);
    return best;
  }
  start_group(least, &psip->first, 0, copy_score);
  least->born = ++psip->groups_started;
  return least;
}

static void look_for_first(AtscReceiver *receiver,
                           const int8_t bits[CODEWORD_BITS]) {
  AtscPsip *psip = receiver->psip;
  uint8_t codeword[SEGMENT_BYTES];
  float copy_score = score(&psip->first, bits, PACKET_BITS);
  if (copy_score < MIN_FIRST_SCORE)
    return;
  Group *group = find_group(psip, bits, copy_score);
  if (add_copy(psip, group, bits, copy_score, codeword))
    atsc_psip_packet(receiver, codeword);
}

// A quick look, that rules out most of the places to try.
static bool is_promising(const Pattern *pattern, const int8_t *bits, int count,
                         float power) {
  int sum = 0;
  for (int bit = 0; bit < count; bit++)
    sum += pattern->bits[bit] * bits[bit];
  return (float)sum >= MIN_MOVED_SCORE / 2 * sqrtf(power * (float)count);
}

// Where the next bytes of the table seem to start in a packet, or 0. Some
// stations put filler before them, though they should not. Then these bytes go
// on until the end of the packet.
static int find_start(const AtscPsip *psip, const int8_t bits[CODEWORD_BITS],
                      float *best_score) {
  const Pattern *pattern = &psip->next;
  *best_score = score(pattern, bits + HEADER_BITS, PACKET_BITS - HEADER_BITS);
  int best_start = *best_score >= MIN_NEXT_SCORE ? PACKET_HEADER : 0;

  int left = section_length(psip->table) - psip->table_bytes;
  float power = mean_power(bits, PACKET_BITS);
  for (int start = PACKET_HEADER + 1; start <= LAST_START; start++) {
    const int8_t *payload = bits + start * 8;
    int count = PACKET_BITS - start * 8;
    if (count > left * 8 || !is_promising(pattern, payload, count, power))
      continue;
    float moved_score = score(pattern, payload, count);
    if (moved_score >= MIN_MOVED_SCORE && moved_score > *best_score) {
      *best_score = moved_score;
      best_start = start;
    }
  }
  return best_start;
}

static void look_for_next(AtscReceiver *receiver,
                          const int8_t bits[CODEWORD_BITS]) {
  AtscPsip *psip = receiver->psip;
  if (psip->complete || psip->table_bytes < SECTION_HEADER)
    return;
  float copy_score;
  int start = find_start(psip, bits, &copy_score);
  if (start == 0)
    return;
  Group *group = &psip->next_groups[start];
  if (!are_alike(copy_score, group->typical_score)) {
    if (copy_score < group->typical_score)
      return;
    // This is a much better match: the copies so far were of something else.
    start_group(group, &psip->next, start, copy_score);
  }
  uint8_t codeword[SEGMENT_BYTES];
  if (!add_copy(psip, group, bits, copy_score, codeword))
    return;
  int table_bytes = psip->table_bytes;
  atsc_psip_packet(receiver, codeword);
  if (psip->table_bytes != table_bytes)
    return;
  bool is_last =
      table_bytes + PACKET_DATA - start >= section_length(psip->table);
  if (is_last && payload_start(codeword) == start) {
    psip->table_bytes = 0; // the table must have changed
    memset(psip->first_groups, 0, sizeof psip->first_groups);
  } else {
    memset(group, 0, sizeof *group); // it was some other packet
  }
}

void atsc_psip_damaged_packet(AtscReceiver *receiver,
                              const int8_t bits[CODEWORD_BITS]) {
  look_for_first(receiver, bits);
  look_for_next(receiver, bits);
}

// --- Lifecycle ---

AtscPsip *atsc_psip_create(void) {
  AtscPsip *psip = calloc(1, sizeof *psip);
  if (!psip)
    return NULL;
  expect_first(&psip->first);
  init_counter_signs(psip);
  return psip;
}

void atsc_psip_destroy(AtscPsip *psip) { free(psip); }
