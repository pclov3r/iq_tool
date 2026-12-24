/**
 * @file atsc_tables.c
 * @brief Tables derived from the A/53 generator definitions.
 *
 * The randomizer follows GNU Radio's atsc_randomize, Copyright 2014 Free
 * Software Foundation, Inc.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_internal.h"

AtscTables atsc_tables;

static void generate_pn(uint8_t *out, int length, unsigned polynomial,
                        unsigned state) {
  for (int i = 0; i < length; i++) {
    out[i] = state & 1u;
    state = (state >> 1) ^ (out[i] ? polynomial : 0u);
  }
}

static float sync_level(int bit) {
  return bit ? ATSC_SYNC_LEVEL : -ATSC_SYNC_LEVEL;
}

static void build_field_sync(void) {
  uint8_t pn511[SYNC_PN511], pn63[SYNC_PN63];
  generate_pn(pn511, SYNC_PN511, 0x1b6, 0x080);
  generate_pn(pn63, SYNC_PN63, 0x30, 0x07);

  for (int field = 0; field < 2; field++) {
    float *next = atsc_tables.field_sync[field];
    static const uint8_t segment_sync[SEGMENT_SYNC] = {1, 0, 0, 1};
    for (int i = 0; i < SEGMENT_SYNC; i++)
      *next++ = sync_level(segment_sync[i]);
    for (int i = 0; i < SYNC_PN511; i++)
      *next++ = sync_level(pn511[i]);
    for (int repeat = 0; repeat < 3; repeat++)
      for (int i = 0; i < SYNC_PN63; i++)
        *next++ = sync_level(pn63[i] ^ (repeat == 1 ? field : 0));
  }
}

// Bytes are handed to the 12 coders in rows of 12, in the order the coders
// appear on air at the start of that row; each byte then takes four passes,
// most significant dibit first.
static void build_dibit_map(void) {
  int column[TRELLIS_CODERS] = {0};
  for (int symbol = 0; symbol < TRELLIS_CODERS * SEGMENT_DATA; symbol++) {
    int coder = trellis_coder(symbol / SEGMENT_DATA,
                              SEGMENT_SYNC + symbol % SEGMENT_DATA);
    int dibit = symbol / TRELLIS_CODERS;
    if (dibit % 4 == 0)
      column[coder] = symbol % TRELLIS_CODERS;
    int byte = dibit / 4 * TRELLIS_CODERS + column[coder];
    atsc_tables.dibit_map[coder][dibit] =
        (uint16_t)(byte * 8 + 6 - 2 * (dibit % 4));
  }
}

static void build_randomizer(void) {
  static const uint16_t taps[8] = {0x8000, 0x2000, 0x1000, 0x0200,
                                   0x0020, 0x0010, 0x0008, 0x0004};
  unsigned state = 0x018f;
  for (int i = 0; i < FIELD_SEGMENTS * PACKET_DATA; i++) {
    unsigned value = 0;
    for (int bit = 0; bit < 8; bit++)
      if (state & taps[bit])
        value |= 1u << bit;
    atsc_tables.randomizer[i] = (uint8_t)value;
    state = (state & 1u) ? (((state ^ 0xa638u) >> 1) | 0x8000u) : state >> 1;
  }
}

void atsc_tables_init(void) {
  build_field_sync();
  build_dibit_map();
  build_randomizer();
  atsc_rs_init();
  for (int segment = 0; segment < FIELD_SEGMENTS; segment++)
    atsc_rs_parity(atsc_tables.randomizer + segment * PACKET_DATA,
                   atsc_tables.randomizer_parity + segment * PARITY_BYTES);
}
