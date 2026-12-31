/**
 * @file atsc_fec.c
 * @brief Error correction and packet output.
 *
 * The trellis decoder and Reed-Solomon take turns: the packets that come out
 * right are known data for the trellis decoder's next pass, and as each packet
 * is spread over 52 segments that helps all of its neighbours.
 *
 * Segments are handled in groups of 12, after which the trellis coders' byte
 * mapping repeats. Each pass works GROUPS_BEHIND groups behind the one before:
 * there, every packet with bytes in the group has been through that one.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
  PASSES = 4, // tries per packet
  GROUP_BYTES = GROUP_SEGMENTS * SEGMENT_BYTES,
  // Segments after a packet's first until its last byte has arrived.
  INTERLEAVER_SEGMENTS =
      ((INTERLEAVER_BRANCHES - 1) * INTERLEAVER_STEP + SEGMENT_BYTES - 1) /
      SEGMENT_BYTES,
  GROUPS_BEHIND =
      (INTERLEAVER_SEGMENTS + 2 * GROUP_SEGMENTS - 2) / GROUP_SEGMENTS,
  RING_GROUPS = 32,
  RING_SEGMENTS = RING_GROUPS * GROUP_SEGMENTS,
  RING_BYTES = RING_SEGMENTS * SEGMENT_BYTES,
  THRESHOLD_PACKETS = 6400,               // packets, about half a second
  BATCH_BYTES = 32 * ATSC_TS_PACKET_BYTES // handed over together, ~2.5 ms
};
_Static_assert(RING_GROUPS > GROUPS_BEHIND * PASSES + 2, "ring too short");

enum { NOT_DECODED = -1 };
#define KNOWN_BIT_COST 1e6f
#define MIN_NOISE 1.0f // no signal is trusted more than at a MER of 13 dB

// The field syncs of a station come a whole number of fields apart, also after
// a dropout. Those of another station hardly ever fit in.
#define FIELD_PHASE_TOLERANCE 0.02 // fields
#define CLOCK_TOLERANCE 50e-6      // more, for each field of the dropout

struct AtscFec {
  int64_t first_packet; // the number of the first one since then
  double time;          // when the last segment came, in fields
  int64_t segments;     // since field sync was acquired
  int64_t end;          // how many of them are real, not padding
  float soft_symbols[RING_GROUPS][TRELLIS_PERIOD][TRELLIS_CODERS];
  float noise[RING_GROUPS][GROUP_SEGMENTS]; // the power of it, by segment
  uint8_t bytes[RING_BYTES];                // still interleaved
  bool known[RING_BYTES];                   // part of a corrected packet
  int8_t decoded_in[RING_SEGMENTS]; // by packet: which pass, or NOT_DECODED
  bool had_errors[RING_SEGMENTS];   // by packet: it had errors to correct
  int64_t last_run[PASSES];         // latest group each pass has worked on
  int8_t bit_llrs[RING_BYTES][8]; // of each bit, lowest first; on weak signals
  int64_t soft_decoded_from;      // the groups since this one have them
  TrellisWork work;

  uint8_t batch[BATCH_BYTES];
  size_t batched;
  bool started; // stay quiet until the first good packet after a lock

  int checked, checked_bad; // packets since the last check
};

AtscFec *atsc_fec_create(void) {
  AtscFec *fec = atsc_aligned_alloc(sizeof *fec);
  if (!fec)
    return NULL;
  memset(fec, 0, sizeof *fec);
  return fec;
}

void atsc_fec_destroy(AtscFec *fec) {
  if (fec)
    atsc_aligned_free(fec);
}

static void deliver(AtscReceiver *receiver) {
  AtscFec *fec = receiver->fec;
  if (fec->batched > 0 && !atomic_load(&receiver->stop) &&
      !receiver->output(fec->batch, fec->batched, receiver->user))
    atomic_store(&receiver->stop, true);
  fec->batched = 0;
}

// --- Trellis ---

// Where a dibit of a coder goes, in the ring of bytes.
static inline int dibit_byte(int64_t group, int coder, int dibit, int *shift) {
  int map = atsc_tables.dibit_map[coder][dibit];
  *shift = map % 8;
  return (int)(group % RING_GROUPS) * GROUP_BYTES + map / 8;
}

static void decode_group(AtscFec *fec, int64_t group, bool use_known) {
  TrellisWork *work = &fec->work;
  if (!use_known)
    memset(work->known_bit_cost, 0, sizeof work->known_bit_cost);
  for (int symbol = 0; symbol < TRELLIS_WINDOW; symbol++) {
    int64_t position = group * TRELLIS_PERIOD + symbol - TRELLIS_WARMUP;
    if (position < 0) {
      memset(work->soft_symbols[symbol], 0, sizeof work->soft_symbols[symbol]);
      memset(work->known_bit_cost[symbol], 0,
             sizeof work->known_bit_cost[symbol]);
      work->noise[symbol] = MIN_NOISE;
      continue;
    }
    int64_t from_group = position / TRELLIS_PERIOD;
    int dibit = (int)(position % TRELLIS_PERIOD);
    memcpy(work->soft_symbols[symbol],
           fec->soft_symbols[from_group % RING_GROUPS][dibit],
           sizeof work->soft_symbols[symbol]);
    work->noise[symbol] =
        fec->noise[from_group % RING_GROUPS][dibit / SEGMENT_ROWS];
    for (int coder = 0; use_known && coder < TRELLIS_CODERS; coder++) {
      int shift, byte = dibit_byte(from_group, coder, dibit, &shift);
      float cost = fec->known[byte] ? KNOWN_BIT_COST : 0.0f;
      int bit = (fec->bytes[byte] >> shift) & 1;
      work->known_bit_cost[symbol][bit][coder] = 0.0f;
      work->known_bit_cost[symbol][!bit][coder] = cost;
    }
  }
  atsc_trellis_decode(work);

  uint8_t *bytes = fec->bytes + group % RING_GROUPS * GROUP_BYTES;
  const bool *known = fec->known + group % RING_GROUPS * GROUP_BYTES;
  uint8_t new_bytes[GROUP_BYTES] = {0};
  for (int dibit = 0; dibit < TRELLIS_PERIOD; dibit++)
    for (int coder = 0; coder < TRELLIS_CODERS; coder++) {
      int map = atsc_tables.dibit_map[coder][dibit];
      new_bytes[map / 8] |= (uint8_t)(work->dibits[dibit][coder] << map % 8);
    }
  for (int byte = 0; byte < GROUP_BYTES; byte++)
    if (!known[byte])
      bytes[byte] = new_bytes[byte];
}

static void decode_group_soft(AtscFec *fec, int64_t group) {
  atsc_trellis_decode_soft(&fec->work);
  for (int dibit = 0; dibit < TRELLIS_PERIOD; dibit++)
    for (int coder = 0; coder < TRELLIS_CODERS; coder++) {
      int shift, byte = dibit_byte(group, coder, dibit, &shift);
      fec->bit_llrs[byte][shift] = fec->work.bit_llrs[dibit][0][coder];
      fec->bit_llrs[byte][shift + 1] = fec->work.bit_llrs[dibit][1][coder];
    }
}

// --- Reed-Solomon ---

// Where a byte of a packet is in the ring. Each branch of the interleaver
// delays its bytes by INTERLEAVER_STEP more than the branch before.
static inline int packet_byte(int64_t packet, int index) {
  int64_t stream_byte = packet * SEGMENT_BYTES + index;
  return (int)((stream_byte +
                stream_byte % INTERLEAVER_BRANCHES * INTERLEAVER_STEP) %
               RING_BYTES);
}

// Repairs what the station sent, whatever that may be. While this receiver was
// being tested, it was Story Television explaining, in all seriousness, how
// dinosaurs had sex. No error correction can help with that.
// This really happened.
static bool decode_packet(AtscReceiver *receiver, int64_t packet) {
  AtscFec *fec = receiver->fec;
  int places[SEGMENT_BYTES];
  uint8_t codeword[SEGMENT_BYTES];
  for (int k = 0; k < SEGMENT_BYTES; k++) {
    places[k] = packet_byte(packet, k);
    codeword[k] = fec->bytes[places[k]];
  }
  int fixed = atsc_rs_decode(codeword);
  if (fixed != 0)
    fec->had_errors[packet % RING_SEGMENTS] = true;
  if (fixed < 0)
    return false;
  // All zeros is what the trellis decoder makes of no signal. It is a valid
  // codeword, but the randomizer keeps real packets from looking like that.
  static const uint8_t zeros[SEGMENT_BYTES];
  if (memcmp(codeword, zeros, sizeof zeros) == 0)
    return false;
  atomic_fetch_add(&receiver->stats.decoded_bits, CODEWORD_BITS);
  atomic_fetch_add(&receiver->stats.corrected_bits, (unsigned)fixed);
  for (int k = 0; k < SEGMENT_BYTES; k++) {
    fec->bytes[places[k]] = codeword[k];
    fec->known[places[k]] = true;
  }
  return true;
}

// The rest is lost, but its channel list may still be of use.
static void send_damaged_packet(AtscReceiver *receiver, int64_t packet) {
  AtscFec *fec = receiver->fec;
  const uint8_t *randomizer = atsc_tables.randomizer[packet % FIELD_SEGMENTS];
  int8_t bits[CODEWORD_BITS];
  for (int byte = 0; byte < SEGMENT_BYTES; byte++) {
    const int8_t *bit_llrs = fec->bit_llrs[packet_byte(packet, byte)];
    for (int bit = 0; bit < 8; bit++)
      bits[byte * 8 + 7 - bit] =
          (int8_t)(randomizer[byte] >> bit & 1 ? -bit_llrs[bit]
                                               : bit_llrs[bit]);
  }
  atsc_psip_send_damaged(receiver, fec->first_packet + packet, bits);
}

// Below the video threshold hardly any packet comes out right.
static void check_video_threshold(AtscReceiver *receiver, bool good) {
  AtscFec *fec = receiver->fec;
  fec->checked_bad += !good;
  if (++fec->checked < THRESHOLD_PACKETS)
    return;
  atomic_store(&receiver->stats.below_video_threshold,
               fec->checked_bad > THRESHOLD_PACKETS / 10 * 9);
  fec->checked = fec->checked_bad = 0;
}

static void output_packet(AtscReceiver *receiver, int64_t index) {
  AtscFec *fec = receiver->fec;
  bool good = fec->decoded_in[index % RING_SEGMENTS] != NOT_DECODED;
  if (!good)
    atomic_fetch_add(&receiver->stats.bad_packets, 1);
  else if (fec->had_errors[index % RING_SEGMENTS])
    atomic_fetch_add(&receiver->stats.corrected_packets, 1);
  else
    atomic_fetch_add(&receiver->stats.good_packets, 1);
  check_video_threshold(receiver, good);
  if (good)
    fec->started = true;
  // A stream of nothing but errors is of no use.
  if (!good &&
      (!fec->started || atomic_load(&receiver->stats.below_video_threshold)))
    return;

  const uint8_t *randomizer = atsc_tables.randomizer[index % FIELD_SEGMENTS];
  uint8_t *packet = fec->batch + fec->batched;
  packet[0] = 0x47;
  for (int k = 0; k < PACKET_DATA; k++)
    packet[k + 1] = fec->bytes[packet_byte(index, k)] ^ randomizer[k];
  if (good)
    atsc_psip_send(receiver, packet + 1);
  else
    packet[1] |= 0x80; // transport_error_indicator
  fec->batched += ATSC_TS_PACKET_BYTES;
  if (fec->batched == BATCH_BYTES)
    deliver(receiver);
}

// --- Passes ---

static bool any_decoded_in(const AtscFec *fec, int pass, int64_t first,
                           int64_t last) {
  for (int64_t packet = first < 0 ? 0 : first; packet <= last; packet++)
    if (fec->decoded_in[packet % RING_SEGMENTS] == pass)
      return true;
  return false;
}

// One pass over a group, then over the packets that end in it.
static void run_pass(AtscReceiver *receiver, int pass, int64_t group) {
  AtscFec *fec = receiver->fec;
  int64_t first = group * GROUP_SEGMENTS - INTERLEAVER_SEGMENTS;
  int64_t last = group * GROUP_SEGMENTS + GROUP_SEGMENTS - 1;
  // A repeat needs something to repair and something new to go by.
  if (pass == 0 || (any_decoded_in(fec, NOT_DECODED, first, last) &&
                    any_decoded_in(fec, pass - 1, first, last))) {
    decode_group(fec, group, pass > 0);
    fec->last_run[pass] = group;
  }
  if (pass == 0) {
    if (atomic_load(&receiver->stats.below_video_threshold))
      decode_group_soft(fec, group);
    else
      fec->soft_decoded_from = group + 1;
  }
  bool changed = group - fec->last_run[pass] <= GROUPS_BEHIND;
  for (int64_t packet = first; packet < first + GROUP_SEGMENTS; packet++) {
    if (packet < 0 || packet + INTERLEAVER_SEGMENTS >= fec->end)
      continue;
    int8_t *decoded_in = &fec->decoded_in[packet % RING_SEGMENTS];
    if (pass == 0) {
      *decoded_in = NOT_DECODED;
      fec->had_errors[packet % RING_SEGMENTS] = false;
    }
    if (*decoded_in == NOT_DECODED && changed &&
        decode_packet(receiver, packet))
      *decoded_in = (int8_t)pass;
    else if (pass == 0 && packet >= fec->soft_decoded_from * GROUP_SEGMENTS)
      send_damaged_packet(receiver, packet);
    if (pass == PASSES - 1)
      output_packet(receiver, packet);
  }
}

// Without any input it adds an empty one.
static void add_segment(AtscReceiver *receiver, const SoftSegment *input) {
  AtscFec *fec = receiver->fec;
  int in_group = (int)(fec->segments % GROUP_SEGMENTS);
  int64_t group = fec->segments / GROUP_SEGMENTS;
  float(*target)[TRELLIS_CODERS] =
      fec->soft_symbols[group % RING_GROUPS] + in_group * SEGMENT_ROWS;
  for (int symbol = 0; symbol < SEGMENT_DATA; symbol++)
    target[symbol / TRELLIS_CODERS]
          [trellis_coder(in_group, SEGMENT_SYNC + symbol)] =
              input ? input->soft_symbols[symbol] : 0.0f;
  fec->noise[group % RING_GROUPS][in_group] =
      input ? fmaxf(input->noise, MIN_NOISE) : MIN_NOISE;
  fec->segments++;
  if (input)
    fec->end = fec->segments;
  if (in_group < GROUP_SEGMENTS - 1)
    return;

  memset(fec->known + group % RING_GROUPS * GROUP_BYTES, 0, GROUP_BYTES);
  // The decoder looks a little ahead, into the group that just came in.
  for (int pass = 0; pass < PASSES; pass++) {
    int64_t behind = group - 1 - pass * GROUPS_BEHIND;
    if (behind >= 0)
      run_pass(receiver, pass, behind);
  }
}

// Push everything received through all passes, then start over.
static void flush(AtscReceiver *receiver) {
  AtscFec *fec = receiver->fec;
  int64_t groups = (fec->segments + GROUP_SEGMENTS - 1) / GROUP_SEGMENTS;
  int64_t until = (groups + 1 + (PASSES - 1) * GROUPS_BEHIND) * GROUP_SEGMENTS;
  while (fec->segments > 0 && fec->segments < until)
    add_segment(receiver, NULL);
  fec->segments = fec->end = 0;
  for (int pass = 0; pass < PASSES; pass++)
    fec->last_run[pass] = -RING_GROUPS;
}

// From the first packet since the last field sync was acquired until `time`.
static double elapsed_fields(const AtscFec *fec, double time) {
  return (double)fec->end / FIELD_SEGMENTS + time - fec->time;
}

// The number of the first packet after a dropout, as if those in between had
// come too.
static int64_t next_first_packet(const AtscFec *fec, double time) {
  if (time - fec->time > LONGEST_DROPOUT)
    return 0;
  return fec->first_packet +
         FIELD_SEGMENTS * (int64_t)lrint(elapsed_fields(fec, time));
}

static bool detect_station_change(const AtscFec *fec, double time) {
  const double dropout = time - fec->time, fields = elapsed_fields(fec, time);
  return dropout <= LONGEST_DROPOUT &&
         fabs(fields - round(fields)) >
             FIELD_PHASE_TOLERANCE + CLOCK_TOLERANCE * dropout;
}

void *atsc_fec_run(void *arg) {
  AtscReceiver *receiver = arg;
  AtscFec *fec = receiver->fec;
  SoftSegment *input;
  while ((input = atsc_queue_begin_read(&receiver->soft_segments))) {
    // Once stopped, only keep the queue moving so the other stages can end.
    if (!atomic_load(&receiver->stop)) {
      if (input->restart) {
        int64_t first_packet = next_first_packet(fec, input->time);
        bool station_changed = detect_station_change(fec, input->time);
        flush(receiver);
        if (station_changed)
          atsc_psip_send_station_change(receiver, first_packet);
        fec->first_packet = first_packet;
        fec->checked = fec->checked_bad = 0;
        // Until it is known
        atomic_store(&receiver->stats.below_video_threshold,
                     atomic_load(&receiver->stats.likely_weak));
        fec->started = false;
      }
      fec->time = input->time;
      add_segment(receiver, input);
    }
    atsc_queue_end_read(&receiver->soft_segments);
  }
  if (!atomic_load(&receiver->stop))
    flush(receiver);
  deliver(receiver);
  atsc_queue_close(&receiver->packets);
  return NULL;
}
