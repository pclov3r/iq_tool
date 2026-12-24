/**
 * @file atsc_psip.c
 * @brief Channel numbers and names, from the virtual channel table of A/65.
 *
 * Stations repeat this table about three times a second. One intact copy is
 * enough, but where the signal is too weak for even that, the damaged copies
 * are added up: their contents are the same each time and the noise is not.
 *
 * A damaged copy is recognised by the bits that every such table has in common.
 * Other packets can look alike, so copies that resemble each other are added up
 * in groups. Long before every bit of a sum is right, its Reed-Solomon code can
 * repair the rest, and tell for sure that it did. That covers the channels in
 * the first packet of the table.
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
  CRC_BYTES = 4,

  PACKET_BITS = PACKET_DATA * 8,
  CODEWORD_BITS = SEGMENT_BYTES * 8,
  PACKET_HEADER = 3,                 // the sync byte is not counted
  SECTION_START = PACKET_HEADER + 1, // in a packet that starts with a table
  KNOWN_BITS = 32 * 8,               // all known bits are among the first ones
  GROUPS = 32,
  COUNTERS = 16, // values of the continuity counter in the header
  DOUBTFUL = 8,  // bits to try both ways
};
#define MIN_SCORE 3.0f // for a copy to be considered, in standard deviations
#define MIN_MATCH 0.1f // correlation of copies in a group
#define MIN_SURE 2.5f  // for a bit to be taken as wrong, in standard deviations

typedef struct {
  int copies;
  uint32_t born; // by number of copies seen
  float match;   // typical correlation of a copy with the sum
  float sum[CODEWORD_BITS], power[KNOWN_BITS];
  bool done; // it could be repaired, so more copies add nothing
} Group;

struct AtscPsip {
  bool intact; // the list came from an intact table
  uint8_t section[MAX_SECTION];
  int filled; // bytes of the section so far, or -1 while waiting for a start

  int8_t known[KNOWN_BITS]; // -1 or 1 for a 0 or 1, 0 if it can be either
  float known_weight[2];    // makes the zeros count as much as the ones
  // -1 for the bits that change with the continuity counter, 1 for the others
  int8_t counter_signs[COUNTERS][CODEWORD_BITS];
  uint32_t copies;
  Group groups[GROUPS];
};

static void publish(AtscReceiver *receiver, const AtscChannel *list,
                    int count) {
  pthread_mutex_lock(&receiver->channels_lock);
  memcpy(receiver->channels, list, (size_t)count * sizeof *list);
  receiver->channel_count = count;
  pthread_mutex_unlock(&receiver->channels_lock);
}

// Reads channels until the end of the section, or of what there is of it.
static int read_channels(const uint8_t *section, int length,
                         AtscChannel *list) {
  int count = 0, offset = SECTION_HEADER;
  for (int index = 0;
       index < section[SECTION_HEADER - 1] && count < ATSC_MAX_CHANNELS;
       index++) {
    const uint8_t *entry = section + offset;
    if (offset + CHANNEL_BYTES > length)
      break;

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
      list[count++] = channel;
    offset += CHANNEL_BYTES + ((entry[30] & 0x03) << 8 | entry[31]);
  }
  return count;
}

// --- Intact packets ---

static uint32_t crc32_mpeg(const uint8_t *bytes, int count) {
  uint32_t crc = 0xffffffff;
  while (count-- > 0) {
    crc ^= (uint32_t)*bytes++ << 24;
    for (int bit = 0; bit < 8; bit++)
      crc = crc << 1 ^ (crc >> 31 ? 0x04c11db7 : 0);
  }
  return crc;
}

static void read_section(AtscReceiver *receiver, int length) {
  AtscPsip *psip = receiver->psip;
  const uint8_t *section = psip->section;
  // Only the first section, which has room for some 20 channels.
  if (section[0] != TABLE_ID || length < SECTION_HEADER + CRC_BYTES ||
      section[6] != 0 || crc32_mpeg(section, length) != 0)
    return;
  AtscChannel list[ATSC_MAX_CHANNELS];
  publish(receiver, list, read_channels(section, length - CRC_BYTES, list));
  psip->intact = true;
}

static void add_to_section(AtscReceiver *receiver, const uint8_t *bytes,
                           int count) {
  AtscPsip *psip = receiver->psip;
  while (count > 0 && psip->filled >= 0) {
    if (psip->filled == 0 && *bytes == 0xff) { // nothing but padding follows
      psip->filled = -1;
      return;
    }
    psip->section[psip->filled++] = *bytes++;
    count--;
    if (psip->filled < 3)
      continue;
    int length = 3 + ((psip->section[1] & 0x0f) << 8 | psip->section[2]);
    if (length > MAX_SECTION) {
      psip->filled = -1;
    } else if (psip->filled == length) {
      read_section(receiver, length);
      psip->filled = 0;
    }
  }
}

void atsc_psip_packet(AtscReceiver *receiver,
                      const uint8_t packet[PACKET_DATA]) {
  if (((packet[0] & 0x1f) << 8 | packet[1]) != PSIP_PID || !(packet[2] & 0x10))
    return;
  int position = PACKET_HEADER;
  if (packet[2] & 0x20) // adaptation field
    position += 1 + packet[position];
  if (packet[0] & 0x40) { // a section starts here, after the rest of another
    if (position >= PACKET_DATA)
      return;
    int start = position + 1 + packet[position];
    if (start > PACKET_DATA)
      return;
    add_to_section(receiver, packet + position + 1, start - position - 1);
    receiver->psip->filled = 0;
    position = start;
  }
  add_to_section(receiver, packet + position, PACKET_DATA - position);
}

// --- Damaged packets ---

static void set_known(AtscPsip *psip, int byte, uint8_t value, uint8_t mask) {
  for (int bit = 0; bit < 8; bit++)
    if (mask >> (7 - bit) & 1)
      psip->known[byte * 8 + bit] = value >> (7 - bit) & 1 ? 1 : -1;
}

static void init_known(AtscPsip *psip) {
  set_known(psip, 0, 0x40 | PSIP_PID >> 8, 0xdf);
  set_known(psip, 1, PSIP_PID & 0xff, 0xff);
  set_known(psip, 2, 0x10, 0xf0);
  set_known(psip, 3, 0, 0xff);
  const int section = SECTION_START, channel = section + SECTION_HEADER;
  set_known(psip, section, TABLE_ID, 0xff);
  set_known(psip, section + 1, 0xf0, 0xfc);
  set_known(psip, section + 5, 0xc1, 0xc1);
  for (int k = 6; k < 9; k++) // section, last section and protocol version
    set_known(psip, section + k, 0, 0xff);
  for (int k = 0; k < ATSC_NAME_CHARS; k++)
    set_known(psip, channel + 2 * k, 0, 0xff); // the names are in Latin letters
  set_known(psip, channel + 14, 0xf0, 0xf0);
  set_known(psip, channel + 17, 0x04, 0xff); // 8-VSB

  int count[2] = {0};
  for (int bit = 0; bit < KNOWN_BITS; bit++)
    if (psip->known[bit])
      count[psip->known[bit] > 0]++;
  for (int value = 0; value < 2; value++) // for a standard deviation of 1
    psip->known_weight[value] =
        1.0f / ((float)count[value] *
                sqrtf(1.0f / (float)count[0] + 1.0f / (float)count[1]));
}

// How much a packet looks like the start of the table. Zeros and ones count for
// the same, or empty packets would look like it too.
static float score(const AtscPsip *psip, const int8_t bits[CODEWORD_BITS]) {
  int sum[2] = {0}, power = 0, count = 0;
  for (int bit = 0; bit < KNOWN_BITS; bit++) {
    int known = psip->known[bit];
    sum[known > 0] += known * bits[bit];
    power += known * known * bits[bit] * bits[bit];
    count += known * known;
  }
  return ((float)sum[0] * psip->known_weight[0] +
          (float)sum[1] * psip->known_weight[1]) /
         sqrtf((float)power / (float)count + 1e-6f);
}

// Leaves out where the known bits are: other tables start much like that too.
static float correlate(const Group *group, const float copy[PACKET_BITS]) {
  float mean = 0, energy = 1e-6f, product = 0;
  for (int bit = KNOWN_BITS; bit < PACKET_BITS; bit++)
    mean += group->sum[bit] / (PACKET_BITS - KNOWN_BITS);
  for (int bit = KNOWN_BITS; bit < PACKET_BITS; bit++) {
    float difference = group->sum[bit] - mean;
    energy += difference * difference;
    product += difference * copy[bit];
  }
  return product / sqrtf(energy);
}

// Each copy has another continuity counter, and so another parity too. But the
// code is linear: a certain change of the counter always flips the same bits.
static void init_counter_signs(AtscPsip *psip) {
  for (int counter = 0; counter < COUNTERS; counter++) {
    uint8_t change[SEGMENT_BYTES] = {[2] = (uint8_t)counter};
    atsc_rs_parity(change, change + PACKET_DATA);
    for (int bit = 0; bit < CODEWORD_BITS; bit++)
      psip->counter_signs[counter][bit] =
          change[bit / 8] >> (7 - bit % 8) & 1 ? -1 : 1;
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

static bool is_sure(const Group *group, int bit) {
  return group->sum[bit] * group->sum[bit] >=
         MIN_SURE * MIN_SURE * group->power[bit];
}

// A group can be of some other packet that starts much like the table. Then it
// has known bits wrong, and a real copy is told apart by having those right.
static bool belongs(const AtscPsip *psip, const Group *group,
                    const int8_t bits[CODEWORD_BITS]) {
  int right = 0;
  for (int bit = 0; bit < KNOWN_BITS; bit++)
    if (group->sum[bit] * psip->known[bit] < 0 && is_sure(group, bit))
      right += psip->known[bit] * bits[bit];
  return right <= 0;
}

// Chase decoding: try the most doubtful bits both ways, until the code can
// repair what else is wrong.
static bool repair(const AtscPsip *psip, const Group *group,
                   uint8_t codeword[SEGMENT_BYTES]) {
  uint8_t received[SEGMENT_BYTES] = {0};
  float sureness[CODEWORD_BITS];
  for (int bit = 0; bit < CODEWORD_BITS; bit++) {
    int known = bit < KNOWN_BITS ? psip->known[bit] : 0;
    bool one = known ? known > 0 : group->sum[bit] > 0;
    received[bit / 8] |= (uint8_t)(one << (7 - bit % 8));
    sureness[bit] = known ? INFINITY : fabsf(group->sum[bit]);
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

static void read_group(AtscReceiver *receiver, Group *group) {
  const AtscPsip *psip = receiver->psip;
  uint8_t codeword[SEGMENT_BYTES];
  if (group->done || !repair(psip, group, codeword))
    return;
  group->done = true;
  for (int bit = 0; bit < KNOWN_BITS; bit++)
    if (psip->known[bit] &&
        (codeword[bit / 8] >> (7 - bit % 8) & 1) != (psip->known[bit] > 0))
      return; // it is some other packet
  const uint8_t *section = codeword + SECTION_START;
  AtscChannel list[ATSC_MAX_CHANNELS];
  int length = 3 + ((section[1] & 0x0f) << 8 | section[2]) - CRC_BYTES;
  int room = PACKET_DATA - SECTION_START;
  int count = read_channels(section, length < room ? length : room, list);
  if (count > 0)
    publish(receiver, list, count);
}

bool atsc_psip_wants_damaged(const AtscReceiver *receiver) {
  return !receiver->psip->intact;
}

void atsc_psip_damaged_packet(AtscReceiver *receiver,
                              const int8_t bits[CODEWORD_BITS]) {
  AtscPsip *psip = receiver->psip;
  if (score(psip, bits) < MIN_SCORE)
    return;

  float copy[PACKET_BITS], mean = 0, energy = 1e-6f; // zero mean, unit energy
  for (int bit = KNOWN_BITS; bit < PACKET_BITS; bit++)
    mean += (float)bits[bit] / (PACKET_BITS - KNOWN_BITS);
  for (int bit = KNOWN_BITS; bit < PACKET_BITS; bit++) {
    copy[bit] = (float)bits[bit] - mean;
    energy += copy[bit] * copy[bit];
  }
  for (int bit = KNOWN_BITS; bit < PACKET_BITS; bit++)
    copy[bit] /= sqrtf(energy);

  Group *best = NULL, *least = psip->groups;
  float match = MIN_MATCH;
  for (Group *group = psip->groups; group < psip->groups + GROUPS; group++) {
    if (group->copies < least->copies ||
        (group->copies == least->copies && group->born < least->born))
      least = group;
    float correlation = group->copies ? correlate(group, copy) : 0;
    if (correlation > match && correlation > group->match / 2 &&
        belongs(psip, group, bits)) {
      match = correlation;
      best = group;
    }
  }
  if (!best) {
    best = least;
    memset(best, 0, sizeof *best);
    best->born = psip->copies;
  } else {
    best->match += (match - best->match) / 8;
  }
  psip->copies++;
  best->copies++;
  const int8_t *signs = match_counter(psip, best, bits);
  for (int bit = 0; bit < CODEWORD_BITS; bit++)
    best->sum[bit] += (float)(bits[bit] * signs[bit]);
  for (int bit = 0; bit < KNOWN_BITS; bit++)
    best->power[bit] += (float)(bits[bit] * bits[bit]);
  if (best->copies > 1)
    read_group(receiver, best);
}

// --- Lifecycle ---

AtscPsip *atsc_psip_create(void) {
  AtscPsip *psip = calloc(1, sizeof *psip);
  if (!psip)
    return NULL;
  psip->filled = -1;
  init_known(psip);
  init_counter_signs(psip);
  return psip;
}

void atsc_psip_destroy(AtscPsip *psip) { free(psip); }
