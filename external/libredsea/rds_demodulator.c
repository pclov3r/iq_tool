/**
 * @file rds_demodulator.c
 * @brief 57 kHz RDS subcarrier demodulator: MPX samples -> differentially decoded data bits.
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

#include "libredsea_internal.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define WORKING_SAMPLE_RATE 171000.0f // 3 x 57 kHz
#define PILOT_HZ 19000.0f             // The 57 kHz subcarrier is its third harmonic

// 171 kHz / (1187.5 bit/s * 2 biphase symbols per bit * 3 samples per symbol)
#define DECIMATION_FACTOR 24U
#define SAMPLES_PER_SYMBOL 3U
#define DECIMATED_SAMPLE_RATE (WORKING_SAMPLE_RATE / DECIMATION_FACTOR) // 7125 Hz
#define SYMBOL_RATE (DECIMATED_SAMPLE_RATE / SAMPLES_PER_SYMBOL)        // 2375 biphase symbols/s

// FM clicks and multipath produce MPX spikes far above any legitimate level, which the RDS filter
// would smear over several symbols. Blanking them costs a few samples of a ~100-sample symbol.
#define SPIKE_THRESHOLD 1.2f // MPX units (90 kHz deviation), see rds_process_mpx

#define RESAMPLER_FILTER_DELAY 13U
#define RESAMPLER_CUTOFF 0.45f
#define RESAMPLER_STOPBAND_DB 60.0f
#define RESAMPLER_FILTER_BANKS 32U

#define LOWPASS_TAPS 255U
#define LOWPASS_CUTOFF_HZ 2400.0f
#define LOWPASS_STOPBAND_DB 60.0f

#define AGC_BANDWIDTH_HZ 21.0f // Runs on the decimated signal

#define SYMBOL_SYNC_FILTER_DELAY 3U
#define SYMBOL_SYNC_EXCESS_BANDWIDTH 0.8f
#define SYMBOL_SYNC_FILTER_BANKS 32U
// liquid updates the timing loop once per symbol. The bit clock is a fixed division of the
// subcarrier, so it is stable: a narrow loop is enough and coasts through fades instead of
// slipping bits.
#define SYMBOL_SYNC_LOOP_BANDWIDTH_HZ 2.8f

// Carrier recovery. On stereo transmissions the subcarrier is locked to the third harmonic of the
// pilot (IEC 62106). The pilot is a strong, clean tone, so a PLL on it holds the subcarrier's
// frequency and phase through fades where the RDS signal itself drops out. A second loop tracks
// the subcarrier's offset from that harmonic: a fixed phase on compliant stations, a drift on
// encoders not locked to the pilot, and the whole carrier on mono stations, which have no pilot.
#define LOOP_DAMPING 0.707f
#define PILOT_FILTER_CUTOFF_HZ 150.0f
#define PILOT_LOOP_NATURAL_FREQUENCY_HZ 2.0f
#define SUBCARRIER_LOOP_NATURAL_FREQUENCY_HZ 3.0f
// Pilot amplitude in MPX units (see rds_process_mpx; a standard pilot is 0.09), with hysteresis
#define PILOT_PRESENT_LEVEL 0.03f
#define PILOT_ABSENT_LEVEL 0.015f
#define PILOT_LEVEL_TIME_CONSTANT_S 0.3f

#define CLOCK_HISTORY_LENGTH 128U

typedef struct {
    float phase_gain;     // Phase correction per update, per radian of error
    float frequency_gain; // Frequency correction per update, per radian of error
} LoopGains;

// Gains of a second-order phase-locked loop updated `update_rate` times per second
static LoopGains loop_gains(float natural_frequency_hz, float update_rate) {
    float natural_frequency = 2.0f * (float)M_PI * natural_frequency_hz / update_rate;
    return (LoopGains){.phase_gain = 2.0f * LOOP_DAMPING * natural_frequency,
                       .frequency_gain = natural_frequency * natural_frequency};
}

static float pilot_angular_frequency(void) {
    return 2.0f * (float)M_PI * PILOT_HZ / WORKING_SAMPLE_RATE;
}

bool rds_demodulator_init(RdsDemodulator *demodulator, float mpx_sample_rate) {
    memset(demodulator, 0, sizeof(*demodulator));

    float resample_ratio = WORKING_SAMPLE_RATE / mpx_sample_rate;
    if (resample_ratio != 1.0f) {
        // Scale the cutoff when downsampling so FM noise above the new Nyquist (e.g. 114 kHz)
        // cannot alias onto the 57 kHz subcarrier.
        float cutoff = (resample_ratio < 1.0f) ? RESAMPLER_CUTOFF * resample_ratio : RESAMPLER_CUTOFF;
        demodulator->resampler = resamp_rrrf_create(resample_ratio, RESAMPLER_FILTER_DELAY, cutoff,
                                                    RESAMPLER_STOPBAND_DB, RESAMPLER_FILTER_BANKS);
        if (!demodulator->resampler)
            return false;
    }

    demodulator->pilot_oscillator = nco_crcf_create(LIQUID_VCO);
    demodulator->lowpass_filter = firfilt_crcf_create_kaiser(LOWPASS_TAPS, LOWPASS_CUTOFF_HZ / WORKING_SAMPLE_RATE,
                                                             LOWPASS_STOPBAND_DB, 0.0f);
    demodulator->agc = agc_crcf_create();
    demodulator->symbol_sync =
        symsync_crcf_create_rnyquist(LIQUID_FIRFILT_RRC, SAMPLES_PER_SYMBOL, SYMBOL_SYNC_FILTER_DELAY,
                                     SYMBOL_SYNC_EXCESS_BANDWIDTH, SYMBOL_SYNC_FILTER_BANKS);
    demodulator->bpsk_modem = modemcf_create(LIQUID_MODEM_PSK2);
    if (!demodulator->pilot_oscillator || !demodulator->lowpass_filter || !demodulator->agc ||
        !demodulator->symbol_sync || !demodulator->bpsk_modem)
        return false;

    demodulator->samples_since_spike = 2U * RDS_SPIKE_BLANKING_HALF_WIDTH + 1U; // No spike yet
    demodulator->pilot_frequency = pilot_angular_frequency();
    nco_crcf_set_frequency(demodulator->pilot_oscillator, (float)demodulator->pilot_frequency);
    demodulator->subcarrier_offset_rotation = 1.0f;
    agc_crcf_set_bandwidth(demodulator->agc, AGC_BANDWIDTH_HZ / DECIMATED_SAMPLE_RATE);
    symsync_crcf_set_lf_bw(demodulator->symbol_sync, SYMBOL_SYNC_LOOP_BANDWIDTH_HZ / SYMBOL_RATE);
    symsync_crcf_set_output_rate(demodulator->symbol_sync, 1);
    return true;
}

void rds_demodulator_free(RdsDemodulator *demodulator) {
    if (demodulator->resampler)
        resamp_rrrf_destroy(demodulator->resampler);
    if (demodulator->pilot_oscillator)
        nco_crcf_destroy(demodulator->pilot_oscillator);
    if (demodulator->lowpass_filter)
        firfilt_crcf_destroy(demodulator->lowpass_filter);
    if (demodulator->agc)
        agc_crcf_destroy(demodulator->agc);
    if (demodulator->symbol_sync)
        symsync_crcf_destroy(demodulator->symbol_sync);
    if (demodulator->bpsk_modem)
        modemcf_destroy(demodulator->bpsk_modem);
    memset(demodulator, 0, sizeof(*demodulator));
}

// Returns the MPX delayed by RDS_SPIKE_BLANKING_HALF_WIDTH samples, zeroed when a spike is within
// that many samples of it on either side.
static float blank_spikes(RdsDemodulator *demodulator, float sample) {
    const unsigned int blanking_width = 2U * RDS_SPIKE_BLANKING_HALF_WIDTH;
    if (fabsf(sample) > SPIKE_THRESHOLD)
        demodulator->samples_since_spike = 0;
    else if (demodulator->samples_since_spike <= blanking_width)
        demodulator->samples_since_spike++;

    float delayed = demodulator->spike_delay_line[demodulator->spike_delay_position];
    demodulator->spike_delay_line[demodulator->spike_delay_position] = sample;
    demodulator->spike_delay_position = (demodulator->spike_delay_position + 1U) % RDS_SPIKE_BLANKING_HALF_WIDTH;
    return (demodulator->samples_since_spike <= blanking_width) ? 0.0f : delayed;
}

// Mixes a working-rate sample down from the subcarrier (the pilot's third harmonic plus the
// tracked offset), and feeds the pilot filter on the way.
static float complex mix_down_subcarrier(RdsDemodulator *demodulator, float sample) {
    float complex pilot;
    nco_crcf_cexpf(demodulator->pilot_oscillator, &pilot);
    nco_crcf_step(demodulator->pilot_oscillator);

    float complex pilot_down = conjf(pilot);
    const float filter_coefficient = 2.0f * (float)M_PI * PILOT_FILTER_CUTOFF_HZ / WORKING_SAMPLE_RATE;
    demodulator->pilot_baseband += filter_coefficient * (sample * pilot_down - demodulator->pilot_baseband);
    return sample * pilot_down * pilot_down * pilot_down * demodulator->subcarrier_offset_rotation;
}

// Pilot PLL, updated at the decimated rate. Without a pilot the oscillator free-runs at 19 kHz
// and the subcarrier loop does all the tracking.
static void track_pilot(RdsDemodulator *demodulator) {
    float amplitude = 2.0f * cabsf(demodulator->pilot_baseband); // A tone mixes down to half amplitude
    demodulator->pilot_level +=
        (amplitude - demodulator->pilot_level) / (PILOT_LEVEL_TIME_CONSTANT_S * DECIMATED_SAMPLE_RATE);
    if (demodulator->has_pilot ? demodulator->pilot_level < PILOT_ABSENT_LEVEL
                               : demodulator->pilot_level > PILOT_PRESENT_LEVEL)
        demodulator->has_pilot = !demodulator->has_pilot;

    if (demodulator->has_pilot) {
        LoopGains gains = loop_gains(PILOT_LOOP_NATURAL_FREQUENCY_HZ, DECIMATED_SAMPLE_RATE);
        float phase_error = cargf(demodulator->pilot_baseband);
        // The oscillator's frequency is per sample, the loop runs once per DECIMATION_FACTOR samples
        demodulator->pilot_frequency += gains.frequency_gain / DECIMATION_FACTOR * phase_error;
        nco_crcf_adjust_phase(demodulator->pilot_oscillator, gains.phase_gain * phase_error);
    } else {
        demodulator->pilot_frequency = pilot_angular_frequency();
    }
    nco_crcf_set_frequency(demodulator->pilot_oscillator, (float)demodulator->pilot_frequency);
}

// Subcarrier offset loop, updated once per symbol from the BPSK phase error
static void track_subcarrier(RdsDemodulator *demodulator, float phase_error) {
    LoopGains gains = loop_gains(SUBCARRIER_LOOP_NATURAL_FREQUENCY_HZ, SYMBOL_RATE);
    demodulator->subcarrier_offset_frequency += gains.frequency_gain * phase_error;
    float advanced_phase = demodulator->subcarrier_offset_phase + demodulator->subcarrier_offset_frequency +
                           gains.phase_gain * phase_error;
    demodulator->subcarrier_offset_phase = remainderf(advanced_phase, 2.0f * (float)M_PI);
    demodulator->subcarrier_offset_rotation = cexpf(-I * demodulator->subcarrier_offset_phase);
}

// Each data bit is two PSK symbols of opposite phase. Their difference is the biphase symbol;
// which symbol pairs form a bit is decided by comparing energy on even vs. odd clock positions.
// *biphase_value is the soft decision: its sign is the bit, its magnitude the confidence.
static bool biphase_decode(RdsDemodulator *demodulator, float complex psk_symbol, float *biphase_value) {
    float complex biphase_symbol = (psk_symbol - demodulator->previous_psk_symbol) * 0.5f;
    bool has_bit = (demodulator->clock % 2U == demodulator->clock_polarity);
    *biphase_value = crealf(biphase_symbol);

    demodulator->previous_psk_symbol = psk_symbol;
    demodulator->clock_history[demodulator->clock] = fabsf(*biphase_value);
    demodulator->clock++;

    if (demodulator->clock == CLOCK_HISTORY_LENGTH) {
        float even_sum = 0.0f;
        float odd_sum = 0.0f;
        for (unsigned int i = 0; i < CLOCK_HISTORY_LENGTH; i += 2) {
            even_sum += demodulator->clock_history[i];
            odd_sum += demodulator->clock_history[i + 1];
        }
        if (even_sum > odd_sum)
            demodulator->clock_polarity = 0;
        else if (odd_sum > even_sum)
            demodulator->clock_polarity = 1;

        memset(demodulator->clock_history, 0, sizeof(demodulator->clock_history));
        demodulator->clock = 0;
    }
    return has_bit;
}

static void process_working_rate_sample(RdsDemodulator *demodulator, float sample, RdsBitHandler bit_handler,
                                        void *user_data) {
    firfilt_crcf_push(demodulator->lowpass_filter, mix_down_subcarrier(demodulator, sample));

    if (demodulator->decimation_phase == 0) {
        track_pilot(demodulator);

        float complex filtered;
        firfilt_crcf_execute(demodulator->lowpass_filter, &filtered);
        agc_crcf_execute(demodulator->agc, filtered, &filtered);

        float complex symbols[4];
        unsigned int symbol_count = 0;
        symsync_crcf_execute(demodulator->symbol_sync, &filtered, 1, symbols, &symbol_count);

        for (unsigned int i = 0; i < symbol_count; i++) {
            unsigned int unused_symbol;
            modemcf_demodulate(demodulator->bpsk_modem, symbols[i], &unused_symbol);

            float phase_error = modemcf_get_demodulator_phase_error(demodulator->bpsk_modem);
            if (phase_error > M_PI)
                phase_error = M_PI;
            if (phase_error < -M_PI)
                phase_error = -M_PI;
            track_subcarrier(demodulator, phase_error);

            float biphase_value;
            if (biphase_decode(demodulator, symbols[i], &biphase_value)) {
                bool biphase_bit = biphase_value >= 0.0f;
                float magnitude = fabsf(biphase_value);
                bool data_bit = (biphase_bit != demodulator->previous_biphase_bit);
                // A differentially decoded bit is only as certain as the weaker of its two symbols
                float reliability = fminf(magnitude, demodulator->previous_biphase_magnitude);
                demodulator->previous_biphase_bit = biphase_bit;
                demodulator->previous_biphase_magnitude = magnitude;
                bit_handler(user_data, data_bit, reliability);
            }
        }
    }
    demodulator->decimation_phase = (demodulator->decimation_phase + 1U) % DECIMATION_FACTOR;
}

void rds_demodulator_process(RdsDemodulator *demodulator, const float *mpx_samples, size_t sample_count,
                             RdsBitHandler bit_handler, void *user_data) {
    for (size_t i = 0; i < sample_count; i++) {
        float sample = blank_spikes(demodulator, mpx_samples[i]);
        if (!demodulator->resampler) {
            process_working_rate_sample(demodulator, sample, bit_handler, user_data);
            continue;
        }
        // The MPX rate is at least 120 kHz, so the upsampling ratio is below 1.5 and at most
        // 2 samples come out per input sample.
        float resampled[4];
        unsigned int resampled_count = 0;
        resamp_rrrf_execute(demodulator->resampler, sample, resampled, &resampled_count);
        for (unsigned int j = 0; j < resampled_count; j++)
            process_working_rate_sample(demodulator, resampled[j], bit_handler, user_data);
    }
}
