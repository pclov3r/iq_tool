/**
 * @file libredsea_internal.h
 * @brief Private types shared by the decoder stages: demodulator -> block sync -> group decoder.
 */

/*
 * Original Work Copyright (c) 2007-2016 Oona Räisänen OH2EIQ
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of
 * this software and associated documentation files (the "Software"), to deal in
 * the Software without restriction, including without limitation the rights to
 * use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
 * the Software, and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * -----------------------------------------------------------------------------
 *
 * Modifications Copyright (C) 2026 iq_tool
 *
 * The modifications to this file are licensed under the GNU General Public License v3.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#ifndef LIBREDSEA_INTERNAL_H
#define LIBREDSEA_INTERNAL_H

#include "libredsea.h"
#include <complex.h>
#include <liquid.h>

#define RDS_PILOT_HZ 19000.0f // The 57 kHz subcarrier is its third harmonic
#define RDS_MIN_MPX_SAMPLE_RATE 120000.0f // 57 kHz subcarrier + 2.4 kHz sidebands below Nyquist

// FM clicks and multipath produce MPX spikes far above any legitimate level, which the RDS filter
// would smear over several symbols. Blanking them costs a few samples of a ~100-sample symbol.
#define RDS_SPIKE_THRESHOLD 1.2f // MPX units (90 kHz deviation), see rds_process_mpx

// --- Demodulator (rds_demodulator.c): MPX samples -> data bits ---

#define RDS_SPIKE_BLANKING_HALF_WIDTH 4U // MPX samples blanked on each side of a spike

// reliability: how far the bit was from the decision threshold (0 = a coin toss, higher = more
// certain), in the demodulator's AGC-normalized units
typedef void (*RdsBitHandler)(void *user_data, bool bit, float reliability);

typedef struct {
    // Spike blanking: the MPX is delayed so the samples just before a spike can be blanked too
    float spike_delay_line[RDS_SPIKE_BLANKING_HALF_WIDTH];
    unsigned int spike_delay_position;
    unsigned int samples_since_spike;

    resamp_rrrf resampler; // NULL when the MPX rate already equals the 171 kHz working rate
    firfilt_crcf lowpass_filter;
    agc_crcf agc;
    symsync_crcf symbol_sync;
    modemcf bpsk_modem;
    unsigned int decimation_phase;

    // Carrier recovery: the subcarrier is the pilot's third harmonic plus a tracked offset
    nco_crcf pilot_oscillator;
    double pilot_frequency;       // Radians per sample; double so the tiny loop corrections add up
    float complex pilot_baseband; // The pilot mixed down to 0 Hz and low-pass filtered
    float pilot_level;
    bool has_pilot;
    float subcarrier_offset_phase;
    float subcarrier_offset_frequency; // Radians per symbol
    float complex subcarrier_offset_rotation;

    // Biphase (Manchester) symbol pairing
    float complex previous_psk_symbol;
    float clock_history[128];
    unsigned int clock;
    unsigned int clock_polarity;

    // Differential decoding
    bool previous_biphase_bit;
    float previous_biphase_magnitude;
} RdsDemodulator;

bool rds_demodulator_init(RdsDemodulator *demodulator, float mpx_sample_rate);
void rds_demodulator_free(RdsDemodulator *demodulator);
void rds_demodulator_process(RdsDemodulator *demodulator, const float *mpx_samples, size_t sample_count,
                             RdsBitHandler bit_handler, void *user_data);

// --- Block sync (block_sync.c): data bits -> error-corrected groups, and the PI by folding ---

typedef enum {
    RDS_OFFSET_A,
    RDS_OFFSET_B,
    RDS_OFFSET_C,
    RDS_OFFSET_CPRIME,
    RDS_OFFSET_D,
    RDS_OFFSET_INVALID
} RdsOffset;

typedef enum { RDS_BLOCK_1, RDS_BLOCK_2, RDS_BLOCK_3, RDS_BLOCK_4 } RdsBlockNumber;

#define RDS_BLOCK_LENGTH 26U // 16 data bits + 10-bit checkword
#define RDS_GROUP_LENGTH (4U * RDS_BLOCK_LENGTH) // 104 bits

typedef struct {
    uint16_t data;
    bool is_received;
    bool is_corrected; // Received only after error correction
} RdsBlock;

typedef struct {
    RdsBlock blocks[4];
    // Group header, filled in by block sync once the group is complete.
    // type and is_version_b are only meaningful when block 2 was received.
    bool has_pi;
    uint16_t pi;
    uint8_t type; // 0-15
    bool is_version_b;
    // Few recent blocks failed, so an error-free block in this group is very unlikely to be a
    // garbage block that passed its checkword by chance
    bool has_low_error_rate;
} RdsGroup;

typedef struct {
    RdsOffset offset;
    uint32_t bit_position;
} RdsSyncPulse;

#define RDS_FEC_SYNDROME_COUNT 1024
#define RDS_BLOCK_ERROR_WINDOW 50

typedef struct {
    uint32_t input_register;
    float bit_reliability[RDS_BLOCK_LENGTH]; // Ring buffer of the reliabilities of the last block
    unsigned int reliability_position;
    uint32_t bit_count;
    uint32_t bits_until_next_block;
    RdsOffset expected_offset;
    bool is_in_sync;
    RdsSyncPulse sync_pulses[4]; // Recent offset-word hits while searching for sync

    uint8_t block_errors[RDS_BLOCK_ERROR_WINDOW];
    unsigned int block_error_index;
    unsigned int block_error_count;
    unsigned int blocks_in_window;

    RdsGroup current_group;
    uint32_t fec_lookup[RDS_FEC_SYNDROME_COUNT]; // Error syndrome -> burst error pattern

    // PI recovery by folding: the soft bits summed modulo one group length
    float folded_bits[RDS_GROUP_LENGTH];
    unsigned int folding_position;
    uint16_t folded_pi_candidate;
    unsigned int folded_pi_candidate_position;
    unsigned int folded_pi_confirmations;
} RdsBlockSync;

void rds_block_sync_init(RdsBlockSync *sync);
// Returns true when the bit completes a group, which is then written to *completed_group.
bool rds_block_sync_push_bit(RdsBlockSync *sync, bool bit, float reliability, RdsGroup *completed_group);
// True once folding has found the same PI enough times in a row; works below the decoding threshold
bool rds_block_sync_get_folded_pi(const RdsBlockSync *sync, uint16_t *pi);

// --- Deep PI search (deep_pi.c): MPX samples -> PI of very weak stations ---

typedef struct RdsDeepPi RdsDeepPi;

RdsDeepPi *rds_deep_pi_create(float mpx_sample_rate);
void rds_deep_pi_destroy(RdsDeepPi *deep_pi);
void rds_deep_pi_process(RdsDeepPi *deep_pi, const float *mpx_samples, size_t sample_count);
// Returns false until a PI has been found.
bool rds_deep_pi_get(const RdsDeepPi *deep_pi, uint16_t *pi);
// PIs found so far. The search starts over after each one.
int rds_deep_pi_decodes(const RdsDeepPi *deep_pi);
// Copies of the PI block added up since then, and how certain the best PI is, from 0 to 1
int rds_deep_pi_copies(const RdsDeepPi *deep_pi);
float rds_deep_pi_confidence(const RdsDeepPi *deep_pi);

// --- Group decoder (group_decoder.c): groups -> RdsState ---

typedef struct {
    bool ps_segment_received[4];
    int alt_freq_expected;
} RdsEonAssembly;

// A text segment that could be wrong, waiting for a matching second reception
typedef struct {
    uint16_t characters;
    bool is_set;
} RdsPendingSegment;

typedef struct {
    RdsState state;

    // The PI and PS waiting for a confirming reception
    uint16_t previous_pi;
    bool has_previous_pi;
    RdsPendingSegment ps_pending_segments[4];

    uint16_t oda_application_for_group[32]; // Indexed by (group type << 1) | version B
    int radiotext_ab_flag;                  // -1 until the first 2A/2B group
    int pty_name_ab_flag;                   // -1 until the first 10A group
    int alt_freq_expected;

    // TMC multi-group message reassembly
    uint8_t tmc_continuity_index;
    uint16_t tmc_message_parts[5][2];
    bool tmc_message_part_received[5];

    RdsEonAssembly eon_assembly[RDS_MAX_EON_NETWORKS];
} RdsGroupDecoder;

void rds_group_decoder_init(RdsGroupDecoder *decoder, bool is_rbds);
void rds_group_decoder_process(RdsGroupDecoder *decoder, const RdsGroup *group);
// Sets the station's PI code (and, for RBDS, its call sign)
void rds_group_decoder_set_pi(RdsGroupDecoder *decoder, uint16_t pi);

#endif // LIBREDSEA_INTERNAL_H
