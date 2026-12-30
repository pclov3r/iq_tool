/**
 * @file libredsea.h
 * @brief Public API of the FM RDS/RBDS decoder (MPX in, decoded station data out).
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

#ifndef LIBREDSEA_H
#define LIBREDSEA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RDS_MAX_EVENTS 16 // Per event type between rds_clear_events() calls (~11.4 groups/s max)
#define RDS_MAX_EON_NETWORKS 16
#define RDS_MAX_ALT_FREQS 25 // AF method A announces at most 25 frequencies
#define RDS_RT_PLUS_TAG_COUNT 64 // RT+ content types are 6 bits wide

// Group 5A/5B: Transparent Data Channel
typedef struct {
    uint8_t channel;
    uint8_t data[4];
    int data_length;
} RdsTdcEvent;

// Group 6A/6B: In-House Application
typedef struct {
    uint8_t address;
    uint8_t data[4];
    int data_length;
} RdsIhaEvent;

// RadioText+ tag: a typed substring of the current RadioText
typedef struct {
    uint8_t content_type;
    char text[65];
} RdsRtPlusEvent;

// Group 8A: Traffic Message Channel user message
typedef struct {
    uint16_t location_id;
    uint16_t event_code;
    uint8_t extent;
    uint8_t direction;
    uint16_t duration;
    uint16_t supplementary_code;
    bool diversion_advised;
    const char *event_description; // Static string, never NULL
} RdsTmcEvent;

// Group 14A/14B: Enhanced Other Networks
typedef struct {
    bool is_valid; // Slot is in use
    bool has_data; // PS, AF, mapped frequency, PTY or TA has been received
    uint16_t pi;
    bool tp;
    bool ta;
    uint8_t pty;
    char ps[9];
    int mapped_freq_khz;
    int alt_freqs[RDS_MAX_ALT_FREQS];
    int alt_freq_count;
} RdsEonNetwork;

typedef struct {
    // Station identification
    bool valid; // pi_code holds a confirmed PI code
    bool is_rbds;
    uint16_t pi_code;
    char callsign[64]; // RBDS only
    char country_code[3];

    // Deep PI search, zero unless enabled
    int pi_decodes;      // The search starts over after each one
    int pi_copies;       // Copies of the PI block added up since then
    float pi_confidence; // How certain the best PI is, from 0 to 1

    // Program information
    char ps_name[9];
    char radiotext[65];
    char program_type[32];
    char pty_name[9]; // PTYN
    char clock_time[128];
    int alt_freqs[RDS_MAX_ALT_FREQS];
    int alt_freq_count;

    // Flags
    bool tp;
    bool ta;
    bool is_music;
    bool stereo;
    bool compressed;
    bool dynamic;
    bool binaural;
    bool has_tmc; // Station announced a TMC Open Data Application

    RdsEonNetwork eon_networks[RDS_MAX_EON_NETWORKS];

    // Events accumulated since the last rds_clear_events()
    RdsTmcEvent tmc_events[RDS_MAX_EVENTS];
    int tmc_event_count;
    RdsTdcEvent tdc_events[RDS_MAX_EVENTS];
    int tdc_event_count;
    RdsIhaEvent iha_events[RDS_MAX_EVENTS];
    int iha_event_count;
    RdsRtPlusEvent rt_plus_events[RDS_MAX_EVENTS];
    int rt_plus_event_count;
} RdsState;

typedef struct RdsDecoder RdsDecoder;

/**
 * @brief Create a decoder for an FM MPX stream.
 * @param mpx_sample_rate MPX sample rate in Hz; must be at least 120 kHz to carry the 57 kHz subcarrier
 * @param is_rbds True for North American RBDS, false for world RDS
 * @param deep_pi True to also search for the PI of very weak stations over many minutes. Needs about 50 MB.
 * @return New decoder, or NULL on invalid sample rate or allocation failure
 */
RdsDecoder *rds_decoder_create(float mpx_sample_rate, bool is_rbds, bool deep_pi);
void rds_decoder_destroy(RdsDecoder *decoder);

/**
 * @brief Decode FM multiplex (MPX) samples.
 * @param mpx_samples Demodulated MPX scaled so that 1.0 is 75 kHz deviation, as liquid's freqdem
 *                    gives with kf = 75 kHz / sample rate. The pilot detector and spike blanking
 *                    rely on this scale.
 */
void rds_process_mpx(RdsDecoder *decoder, const float *mpx_samples, size_t sample_count);

/**
 * @brief Current decoded state. The pointer stays valid until the decoder is destroyed;
 * its contents change on every rds_process_mpx() and rds_clear_events() call.
 */
const RdsState *rds_get_state(const RdsDecoder *decoder);

// Empty the event lists. Call after consuming events so the buffers don't fill up.
void rds_clear_events(RdsDecoder *decoder);

bool rds_is_synchronized(const RdsDecoder *decoder);

// Percentage of blocks with errors over the last 50 blocks (0-100).
float rds_get_block_error_rate(const RdsDecoder *decoder);

const char *rds_get_rt_plus_tag_name(uint8_t content_type);
const char *rds_get_tmc_event_description(uint16_t event_code);
const char *rds_get_tmc_supplementary_description(uint16_t supplementary_code);

// Convert RDS text (EBU Latin character set) to UTF-8. Output is truncated on a whole character.
void rds_convert_to_utf8(const char *rds_text, char *utf8_output, size_t utf8_output_size);

#endif // LIBREDSEA_H
