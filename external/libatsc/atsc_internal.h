/**
 * @file atsc_internal.h
 * @brief A/53 constants and tables, and the receiver's stages.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef ATSC_INTERNAL_H
#define ATSC_INTERNAL_H

#include "atsc_queue.h"
#include "libatsc.h"
#include <math.h>
#include <stdatomic.h>

// Not every C library exposes M_PI in strict standard modes
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// --- A/53 constants ---

#define ATSC_SYMBOL_RATE (4.5e6 / 286.0 * 684.0) // 10.762 Msym/s
// The pilot sits this far below channel centre.
#define ATSC_PILOT_OFFSET (ATSC_SYMBOL_RATE / 4.0)
#define ATSC_ROLLOFF 0.1152
// Data symbols are +/-1, 3, 5, 7; sync symbols are +/-5.
#define ATSC_DATA_POWER 21.0f // mean square
#define ATSC_SYNC_LEVEL 5.0f

enum {
  SEGMENT_SYMBOLS = 832, // symbols per segment
  SEGMENT_SYNC = 4,      // of which sync, at the start
  SEGMENT_DATA = SEGMENT_SYMBOLS - SEGMENT_SYNC,
  PACKET_DATA = ATSC_TS_PACKET_BYTES - 1, // the 0x47 sync byte is not sent
  PARITY_BYTES = 20,
  SEGMENT_BYTES = PACKET_DATA + PARITY_BYTES, // RS codeword of one segment
  CODEWORD_BITS = SEGMENT_BYTES * 8,
  FIELD_SEGMENTS = 312, // data segments per field (field sync not included)

  // Field sync segment: segment sync, one PN511, three PN63, then fields that
  // may vary.
  SYNC_PN511 = 511,
  SYNC_PN63 = 63,
  SYNC_KNOWN = SEGMENT_SYNC + SYNC_PN511 + 3 * SYNC_PN63,

  TRELLIS_CODERS = 12,                          // interleaved trellis coders
  SEGMENT_ROWS = SEGMENT_DATA / TRELLIS_CODERS, // symbols of each coder
  // Symbols per coder before the byte mapping repeats, after 12 segments.
  TRELLIS_PERIOD = SEGMENT_DATA,

  INTERLEAVER_BRANCHES = 52,
  INTERLEAVER_STEP =
      4 * INTERLEAVER_BRANCHES // extra delay per branch, in bytes
};

// The trellis coder that a data symbol belongs to. The coders take turns, and
// the segment sync symbols count as turns too.
static inline int trellis_coder(int segment, int symbol) {
  return (segment * SEGMENT_SYMBOLS + symbol - SEGMENT_SYNC) % TRELLIS_CODERS;
}
static inline float symbol_level(unsigned symbol) {
  return 2.0f * (float)symbol - 7.0f;
}

// --- Tables ---

typedef struct {
  // Known field sync, +/-5, for field 0 (first) and 1 (middle PN63 inverted).
  float field_sync[2][SYNC_KNOWN];
  // Where the k-th dibit of each trellis coder goes: byte * 8 + left shift.
  // Covers 12 segments, after which the pattern repeats.
  uint16_t dibit_map[TRELLIS_CODERS][TRELLIS_PERIOD];
  // Data randomizer sequence for one field. Each segment ends with what it does
  // to the parity bytes, which the station adds after it.
  uint8_t randomizer[FIELD_SEGMENTS][SEGMENT_BYTES];
} AtscTables;

extern AtscTables atsc_tables;
void atsc_tables_init(void);

// --- Reed-Solomon ---

// Reed-Solomon (207,187): corrects up to 10 bytes in place. Returns the number
// of corrected bits, or -1 if the codeword is uncorrectable.
int atsc_rs_decode(uint8_t codeword[SEGMENT_BYTES]);
void atsc_rs_parity(const uint8_t data[PACKET_DATA],
                    uint8_t parity[PARITY_BYTES]);
void atsc_rs_init(void); // builds its tables; atsc_tables_init() calls this

// --- Trellis decoder ---

// Decodes one group of 12 segments for all coders at once. The window holds
// the group's symbols by position and coder, with some of the neighbouring
// groups' on both sides so that the trellis state is settled at the edges.
enum {
  GROUP_SEGMENTS = TRELLIS_CODERS,
  TRELLIS_WARMUP = 48,
  TRELLIS_WINDOW = TRELLIS_PERIOD + 2 * TRELLIS_WARMUP
};
typedef struct {
  float soft[TRELLIS_WINDOW][TRELLIS_CODERS];
  // Cost of the low bit of the dibit being 0 or 1: large for the value that is
  // known to be wrong, otherwise 0.
  float bias[TRELLIS_WINDOW][2][TRELLIS_CODERS];
  uint8_t dibits[TRELLIS_PERIOD][TRELLIS_CODERS]; // result
  float levels[TRELLIS_PERIOD][TRELLIS_CODERS];   // the same as symbols
  // Result of atsc_trellis_weigh(): both bits of each dibit, low bit first. The
  // logarithm of how much likelier a 1 is than a 0, times WEIGHT_SCALE.
  int8_t weights[TRELLIS_PERIOD][2][TRELLIS_CODERS];

  int32_t came_from[TRELLIS_WINDOW][4][TRELLIS_CODERS];
  // How likely each level is by the symbol alone, and each state by everything
  // before the symbol: [Z2][Z1 Z0] and [last Z2][state].
  float likely[TRELLIS_WINDOW][2][4][TRELLIS_CODERS];
  float before[TRELLIS_WINDOW + 1][2][4][TRELLIS_CODERS];
} TrellisWork;
void atsc_trellis_decode(TrellisWork *work);
// The same symbols again, for how sure each bit is. Ignores the bias. `noise`
// is the power of the noise in them.
#define WEIGHT_SCALE 32.0f
void atsc_trellis_weigh(TrellisWork *work, float noise);

// --- Removal of narrow interference ---

typedef struct AtscNotch AtscNotch;
AtscNotch *atsc_notch_create(double sample_rate);
void atsc_notch_destroy(AtscNotch *notch);
void atsc_notch_reset(AtscNotch *notch); // the input is not contiguous
// Works in place on contiguous input, given where the pilot is.
void atsc_notch_run(AtscNotch *notch, float complex *iq, int count,
                    double pilot_hz);

// The middle value; sorts them in place.
float atsc_median(float *values, int count);

// --- Receiver ---

// caller -> front end
enum { IQ_BLOCK = 16384 };
typedef struct {
  bool restart; // not contiguous with the previous block
  int count;
  float complex iq[IQ_BLOCK];
} IqBlock;

// front end -> equalizer: one segment, one complex sample per symbol, carrier
// removed (pilot was at DC and has been subtracted), segment sync at index 0.
typedef struct {
  bool restart; // not contiguous with the previous segment
  float i[SEGMENT_SYMBOLS], q[SEGMENT_SYMBOLS];
} SymbolSegment;

// equalizer -> FEC: soft symbols of one data segment, without its sync.
typedef struct {
  bool restart; // first data segment after (re)acquiring field sync
  float soft[SEGMENT_DATA];
  float noise; // its power
} SoftSegment;

// Written by the stages, read by atsc_get_status().
typedef struct {
  atomic_bool front_locked, field_locked, too_weak;
  atomic_bool likely_weak; // the segment sync was hard to find
  _Atomic float carrier_hz, clock_ppm, mer_db;
  atomic_uint_least64_t good_packets, corrected_packets, bad_packets;
  atomic_uint_least64_t decoded_bits, corrected_bits, relocks;
  atomic_int psip_copies;
  _Atomic float psip_confidence;
} AtscStats;

typedef struct AtscFrontEnd AtscFrontEnd;
typedef struct AtscEqualizer AtscEqualizer;
typedef struct AtscFec AtscFec;
typedef struct AtscPsip AtscPsip;

enum { ATSC_STAGES = 5 };

struct AtscReceiver {
  double sample_rate;
  AtscOutputFn output;
  void *user;
  AtscStats stats;
  atomic_bool stop; // the output refused data, or the receiver is going away

  AtscQueue iq, symbols, soft;
  AtscFrontEnd *front_end;
  AtscEqualizer *equalizer;
  AtscFec *fec;
  AtscPsip *psip;
  pthread_t threads[ATSC_STAGES];
  int threads_started;

  pthread_mutex_t station_lock;
  AtscStation station;

  // Used only by the thread that feeds samples.
  IqBlock *filling;
  bool gap, finished;
};

AtscFrontEnd *atsc_frontend_create(AtscReceiver *receiver);
void atsc_frontend_destroy(AtscFrontEnd *front_end);
void *atsc_frontend_run(void *receiver);

AtscEqualizer *atsc_equalizer_create(AtscReceiver *receiver);
void atsc_equalizer_destroy(AtscEqualizer *equalizer);
void *atsc_equalizer_run_first(void *receiver);
void *atsc_equalizer_run_second(void *receiver);
void *atsc_equalizer_run_third(void *receiver);

AtscFec *atsc_fec_create(void);
void atsc_fec_destroy(AtscFec *fec);
void *atsc_fec_run(void *receiver);

// Used by the FEC thread. Packets come without their sync byte.
AtscPsip *atsc_psip_create(void);
void atsc_psip_destroy(AtscPsip *psip);
void atsc_psip_packet(AtscReceiver *receiver,
                      const uint8_t packet[PACKET_DATA]);
// All of the codeword, with the randomizer taken out of the parity too. Bits as
// from atsc_trellis_weigh(), first bit first. The packets are numbered from 0
// after each gap.
void atsc_psip_damaged_packet(AtscReceiver *receiver, int64_t number,
                              const int8_t bits[CODEWORD_BITS]);

// --- Tables in the transport stream ---

enum {
  PACKET_HEADER = 3, // the sync byte is not included
  COUNTER_BITS = 4,  // of the continuity counter, at the end of the header
  COUNTERS = 1 << COUNTER_BITS,
  SECTION_START = PACKET_HEADER + 1, // in a packet that starts with a table
  LENGTH_BYTE = SECTION_START + 2,
  CHECKSUM_BYTES = 4, // at the end of a table
  // The program association table
  PROGRAM_LIST_START = SECTION_START + 8,
  PROGRAM_BYTES = 4, // for each one in the list
  MOST_PROGRAMS = 16 // to expect
};

// The bits of a byte that are the same for all stations
typedef struct {
  uint8_t value, known;
} CommonByte;
// Of the packet with the program association table, up to its list of programs
extern const CommonByte atsc_program_table_start[PROGRAM_LIST_START];

// Its length field: the number of bytes that come after it
static inline uint8_t program_table_length(int programs) {
  return (uint8_t)(PROGRAM_LIST_START - LENGTH_BYTE - 1 +
                   programs * PROGRAM_BYTES + CHECKSUM_BYTES);
}

uint32_t atsc_crc32(const uint8_t *bytes, int count);

// The first bit is the highest one of the first byte.
static inline bool bit_at(const uint8_t *bytes, int bit) {
  return bytes[bit / 8] >> (7 - bit % 8) & 1;
}

// --- Station ID from the weakest signals ---

typedef struct AtscIdReader AtscIdReader;
AtscIdReader *atsc_id_reader_create(void);
void atsc_id_reader_destroy(AtscIdReader *reader);
// Takes the confidence in each bit of a packet, from -1 for a 0 to 1 for a 1.
// The packets are numbered from 0 after each gap. Returns true once it has read
// the program association table.
bool atsc_id_reader_add(AtscIdReader *reader, int64_t packet,
                        const float confidence[CODEWORD_BITS],
                        uint8_t table[PACKET_DATA]);

#endif
