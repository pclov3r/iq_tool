/**
 * @file deep_pi.c
 * @brief Finds the PI code of stations far too weak for the normal decoder.
 *
 * The PI code comes with every group, 11.4 times a second, and never changes. So the received signal of the last
 * 20 minutes is kept, and the products of each bit with those shortly after it are added up over all groups. Unlike
 * the bits themselves, their products do not depend on the sign that a group happens to have after differential
 * coding. One transform then rates all 65536 PI codes together with their checkwords.
 *
 * Bit timing, carrier phase and frequency offset are worked out afterwards, from the whole recording, so nothing is
 * lost while they are not known yet. This also works for mono stations, which have no pilot, and for stations whose
 * RDS signal is not locked to it. Each segment then counts by how strong the station and the noise were at the time.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "libredsea_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SUBCARRIER_HZ (3.0 * RDS_PILOT_HZ)
#define BIT_RATE ((double)RDS_PILOT_HZ / SAMPLES_PER_BIT)

// Block coding, IEC 62106
#define GENERATOR_POLYNOMIAL 0x5B9U
#define OFFSET_WORD_A 0x0FCU

enum {
    PI_LENGTH = 16,
    PI_COUNT = 1 << PI_LENGTH,
    CHECKWORD_LENGTH = 10,
    BITS_PER_GROUP = RDS_GROUP_LENGTH, // Signed

    SAMPLES_PER_BIT = 16, // One per pilot period
    MATCHED_FILTER_TAPS = 3 * SAMPLES_PER_BIT,
    MATCHED_FILTER_FREQUENCIES = 200, // Added up to work out the taps

    // The recording is divided into segments of 0.1 s, short enough for any carrier offset
    BITS_PER_SEGMENT = 119,
    SAMPLES_PER_SEGMENT = BITS_PER_SEGMENT * SAMPLES_PER_BIT,
    SEGMENTS_PER_MINUTE = 599,

    // Search windows, in segments
    LONGEST_WINDOW = 20 * SEGMENTS_PER_MINUTE,
    MEDIUM_WINDOW = 300,
    SHORT_WINDOW = 100,
    BURST_WINDOW = 40,
    SHORTEST_WINDOW = 25,
    SEARCH_INTERVAL = 10,
    RECORDING_LENGTH = LONGEST_WINDOW + SEGMENTS_PER_MINUTE / 2, // A search takes seconds, and must not be overtaken

    // Averaging, in segments. Smoothing uses this many before and after.
    PILOT_AVERAGING = 200,
    PILOT_SMOOTHING = 10,
    NOISE_SMOOTHING = 20,
    SIGNAL_SMOOTHING = 4,

    // The search goes on by one step with each received bit, which takes about 0.1 ms on a PC
    OFFSETS_PER_STEP = 8,
    SEGMENTS_PER_STEP = 16,

    // Products of the PI block's bits and the one before it, which differential coding needs
    MAX_LAG = RDS_BLOCK_LENGTH,
    PRODUCTS_PER_BLOCK = MAX_LAG * (MAX_LAG + 1) / 2,
    WALSH_LENGTH = 64,   // A power of 4 below PI_COUNT
    SCORE_ALIGNMENT = 64 // Bytes. The transform takes half as long again if vectors of scores straddle cache lines
};

#define MIN_PILOT_SIGMAS 3.5f         // Pilot detection, in standard deviations of noise
#define PILOT_PHASE_GAIN 0.05         // Phase correction per segment
#define MAX_SAMPLE_LEVEL 2.0f         // Relative to the average, so that one click does not outweigh many seconds
#define SAMPLE_SCALE 60.0f            // Average level of the stored 8-bit samples
#define MAX_CARRIER_OFFSET_PPM 20.0   // From the pilot's third harmonic, or from 57 kHz without a pilot
#define WIDE_CARRIER_OFFSET_PPM 110.0 // The 6 Hz that the standard allows, for windows short enough to search it all
#define MAX_CLOCK_ERROR_PPM 6.0       // The bit clock should follow the carrier, but not all encoders do that
#define CARRIER_STEP_CYCLES 0.1       // Over the whole window
#define SMALLEST_DIVISOR 1e-20f       // Added where digital silence would make it zero

// Scores, in standard deviations of noise. Over a few groups noise has more outliers, so the first two rise by an
// allowance divided by the square root of the number of groups.
#define NOISE_SCORE 5.5f // What the best of all PI codes reaches in noise alone
#define NOISE_SCORE_ALLOWANCE 10.0f
#define MIN_SCORE 8.0f
#define MIN_SCORE_ALLOWANCE 20.0f
#define MIN_SHARE_OF_EXPECTED 0.35f // Of the score that fits the strength of the RDS signal. Fading costs a lot of it
#define MIN_LEAD 1.5f               // Over the second best PI

typedef struct {
    int longest_window; // Segments
    bool is_free_running;
} SearchPlan;

// Most stations derive carrier and bit clock from the pilot, so all of the recording can be added up, which reaches
// deepest. A free-running carrier gives noise more chances, and does not keep its offset for long. The short windows
// are for stations that have just come up. With sporadic E some are gone again after seconds, so every other search is
// for those.
static const SearchPlan search_plans[] = {
    {LONGEST_WINDOW, false},
    {BURST_WINDOW, false},
    {SHORT_WINDOW, true},
    {BURST_WINDOW, true},
    {LONGEST_WINDOW, false},
    {BURST_WINDOW, false},
    {2 * SEGMENTS_PER_MINUTE, true},
    {BURST_WINDOW, true},
    {MEDIUM_WINDOW, false},
    {BURST_WINDOW, false},
    {5 * SEGMENTS_PER_MINUTE, true},
    {BURST_WINDOW, true},
};
enum { SEARCH_PLAN_COUNT = sizeof(search_plans) / sizeof(search_plans[0]) };

typedef struct {
    int8_t i, q;
} Sample;

typedef struct {
    Sample samples[SAMPLES_PER_SEGMENT];         // After the matched filter
    float complex squared_sums[SAMPLES_PER_BIT]; // Sums of the squared samples, for each bit timing
    float agc_level;                             // What the samples were divided by to store them
    float mean_power;                            // Before that. With a weak signal nearly all of it is noise
    float complex pilot;                         // Relative to the oscillator; 0 without a pilot
    float complex carrier;                       // Subcarrier phase relative to the oscillator, from the pilot
} Segment;

typedef struct {
    double carrier_offset_ppm;
    double clock_offset_ppm;
    int bit_timing; // Samples
    float carrier_phase;
    float correlation; // Weighted sum of the squared samples that line up
} Synchronization;

typedef struct {
    uint16_t pi;
    float score; // In standard deviations of noise
    float second_best_score;
    float noise_score; // What noise alone reaches
    float required_score;
} Candidate;

typedef enum { SEARCH_IDLE, SEARCH_CARRIER, SEARCH_CLOCK, SEARCH_PRODUCTS, SEARCH_PI } SearchState;

struct RdsDeepPi {
    // 19 kHz oscillator, following the pilot if there is one. Phases in cycles.
    double oscillator_step; // Per MPX sample
    double oscillator_phase;
    double frequency_offset; // From 19 kHz, in cycles per cycle
    double phase_offset;
    float complex pilot_sum; // Over the current segment
    float complex previous_pilot;
    float complex pilot_correlation; // Of each segment with the one before
    float pilot_power;
    int averaged_pilots;

    // The subcarrier mixed down, one value per pilot period. The raised cosine window over two periods removes the
    // audio and the pilot.
    float complex lowpass_sum;
    float complex next_lowpass_sum;
    float complex delay_line[MATCHED_FILTER_TAPS];
    float matched_filter[MATCHED_FILTER_TAPS];
    int delay_line_fill;
    float average_power;

    Segment recording[RECORDING_LENGTH]; // Ring buffer
    int64_t sample_count;
    int64_t oldest_segment; // What came before was cleared after a decode

    // Current search
    SearchState state;
    int step;
    int search_count;
    int64_t next_search;
    int64_t window_start; // Segment
    int window_length;    // Segments
    bool is_noise_smoothed;
    Synchronization sync;
    bool is_half_bit_later;

    // Of each segment in the window, see weigh_by_noise and weigh_by_phase
    float segment_weights[LONGEST_WINDOW];
    float in_phase_powers[LONGEST_WINDOW];
    float inverse_variances[LONGEST_WINDOW]; // Of the in-phase powers
    float fading[LONGEST_WINDOW];            // Signal power above or below the average
    float weighted_signal_power;             // Sum over the window

    float products[BITS_PER_GROUP][MAX_LAG + 1];
    float recent_soft_bits[MAX_LAG + 1];
    int bit_count;
    double product_noise_power;  // Of one product, summed over the bits
    double squared_noise_powers; // Of the products of each segment, squared and summed up
    float walsh_functions[WALSH_LENGTH][WALSH_LENGTH];
    float score_buffer[PI_COUNT + SCORE_ALIGNMENT / sizeof(float)];
    float *scores; // In the buffer, aligned
    Candidate candidate;
    Candidate best_candidate;

    float plan_confidences[SEARCH_PLAN_COUNT];
    int decode_count;
    uint16_t decoded_pi; // The last one

    // For each bit of the PI block after differential coding: the PI bits that invert it, and its sign for PI 0
    uint16_t pi_masks[MAX_LAG + 1];
    int signs[MAX_LAG + 1];
};

static Segment *get_segment(RdsDeepPi *deep_pi, int64_t segment_number) {
    return &deep_pi->recording[segment_number % RECORDING_LENGTH];
}

static Segment *get_window_segment(RdsDeepPi *deep_pi, int segment_index) {
    return get_segment(deep_pi, deep_pi->window_start + segment_index);
}

static int64_t count_recorded_segments(const RdsDeepPi *deep_pi) { return deep_pi->sample_count / SAMPLES_PER_SEGMENT; }

static float cycles_to_radians(double cycles) { return 2 * (float)M_PI * (float)(cycles - floor(cycles)); }

// --- Demodulator ---

// Biphase symbol after the cosine filters of transmitter and receiver, both down to 2400 Hz (IEC 62106)
static void init_matched_filter(RdsDeepPi *deep_pi) {
    double taps[MATCHED_FILTER_TAPS];
    double energy = 0;
    for (int tap = 0; tap < MATCHED_FILTER_TAPS; tap++) {
        double time = (tap + 0.5 - MATCHED_FILTER_TAPS / 2) / SAMPLES_PER_BIT; // Bits
        taps[tap] = 0;
        for (int step = 0; step < MATCHED_FILTER_FREQUENCIES; step++) {
            double frequency = 2 * (step + 0.5) / MATCHED_FILTER_FREQUENCIES; // Relative to the bit rate
            taps[tap] += cos(M_PI * frequency / 4) * sin(M_PI * frequency / 2) * sin(2 * M_PI * frequency * time);
        }
        energy += taps[tap] * taps[tap];
    }
    for (int tap = 0; tap < MATCHED_FILTER_TAPS; tap++)
        deep_pi->matched_filter[tap] = (float)(taps[tap] / sqrt(energy));
}

// FM keeps the level of the RDS signal the same while the station fades, only the noise on it grows. So the average
// power tells how much noise there is, and with it how much a segment is worth.
static void store_sample(RdsDeepPi *deep_pi, float complex sample) {
    float power = crealf(sample * conjf(sample));
    deep_pi->average_power +=
        (power - deep_pi->average_power) / fminf((float)(deep_pi->sample_count + 1), RDS_PILOT_HZ);
    float average_level = sqrtf(deep_pi->average_power) + SMALLEST_DIVISOR;
    float level = sqrtf(power) / average_level;
    if (level > MAX_SAMPLE_LEVEL)
        sample *= MAX_SAMPLE_LEVEL / level;
    sample *= SAMPLE_SCALE / average_level;

    Segment *segment = get_segment(deep_pi, count_recorded_segments(deep_pi));
    int position = (int)(deep_pi->sample_count++ % SAMPLES_PER_SEGMENT);
    if (position == 0) {
        memset(segment->squared_sums, 0, sizeof(segment->squared_sums));
        segment->mean_power = 0;
    }
    segment->mean_power += power / SAMPLES_PER_SEGMENT;
    Sample stored = {(int8_t)lrintf(crealf(sample)), (int8_t)lrintf(cimagf(sample))};
    segment->samples[position] = stored;
    sample = (float)stored.i + I * (float)stored.q;
    segment->squared_sums[position % SAMPLES_PER_BIT] += sample * sample;
    if (position == SAMPLES_PER_SEGMENT - 1)
        segment->agc_level = average_level;
}

static void apply_matched_filter(RdsDeepPi *deep_pi, float complex input) {
    memmove(deep_pi->delay_line, deep_pi->delay_line + 1, (MATCHED_FILTER_TAPS - 1) * sizeof(deep_pi->delay_line[0]));
    deep_pi->delay_line[MATCHED_FILTER_TAPS - 1] = input;
    if (deep_pi->delay_line_fill < MATCHED_FILTER_TAPS) { // Half a pulse would start the average power far too low
        deep_pi->delay_line_fill++;
        return;
    }
    float complex output = 0;
    for (int tap = 0; tap < MATCHED_FILTER_TAPS; tap++)
        output += deep_pi->delay_line[tap] * deep_pi->matched_filter[tap];
    store_sample(deep_pi, output);
}

// Once per segment. The frequencies of pilot and receiver both come from crystals, so the phase advance from one
// segment to the next can be averaged over many seconds. In noise it is random, so its average also tells whether
// there is a pilot. Without one the oscillator is left alone.
static void track_pilot(RdsDeepPi *deep_pi, Segment *segment) {
    double phase = deep_pi->phase_offset - deep_pi->frequency_offset * SAMPLES_PER_SEGMENT / 2; // Mid-segment
    float complex pilot = deep_pi->pilot_sum * cexpf(I * cycles_to_radians(phase));
    if (deep_pi->averaged_pilots < PILOT_AVERAGING)
        deep_pi->averaged_pilots++;
    float averaging_factor = 1.0f / (float)deep_pi->averaged_pilots;
    deep_pi->pilot_correlation +=
        averaging_factor * (pilot * conjf(deep_pi->previous_pilot) - deep_pi->pilot_correlation);
    deep_pi->pilot_power += averaging_factor * (crealf(pilot * conjf(pilot)) - deep_pi->pilot_power);
    deep_pi->previous_pilot = pilot;

    segment->pilot = 0;
    segment->carrier = 1;
    float noise_correlation = sqrtf(averaging_factor) * deep_pi->pilot_power;
    if (cabsf(deep_pi->pilot_correlation) > MIN_PILOT_SIGMAS * noise_correlation) {
        segment->pilot = deep_pi->pilot_sum;
        double correction = PILOT_PHASE_GAIN * cargf(deep_pi->pilot_sum) / (2 * M_PI);
        deep_pi->oscillator_phase += correction;
        deep_pi->phase_offset += correction;
        deep_pi->frequency_offset = cargf(deep_pi->pilot_correlation) / (2 * M_PI * SAMPLES_PER_SEGMENT);
    }
    deep_pi->pilot_sum = 0;
}

// Segments whose carrier phase is known
static int64_t count_finished_segments(const RdsDeepPi *deep_pi) {
    return count_recorded_segments(deep_pi) - PILOT_SMOOTHING;
}

// The pilots of some stations wander. The pilot just before and after a segment tells the phase in between much
// better than a phase-locked loop, which only has the past to go by.
static void smooth_carrier(RdsDeepPi *deep_pi) {
    int64_t middle = count_finished_segments(deep_pi) - 1;
    if (middle < PILOT_SMOOTHING)
        return;
    float complex pilot = 0;
    for (int64_t nearby = middle - PILOT_SMOOTHING; nearby <= middle + PILOT_SMOOTHING; nearby++)
        pilot += get_segment(deep_pi, nearby)->pilot;
    if (cabsf(pilot) == 0.0f)
        return;
    pilot /= cabsf(pilot);

    Segment *segment = get_segment(deep_pi, middle);
    segment->carrier = pilot * pilot * pilot; // Third harmonic
    for (int timing = 0; timing < SAMPLES_PER_BIT; timing++)
        segment->squared_sums[timing] *= conjf(segment->carrier * segment->carrier);
}

static void demodulate(RdsDeepPi *deep_pi, float mpx_sample) {
    if (fabsf(mpx_sample) > RDS_SPIKE_THRESHOLD)
        mpx_sample = 0;
    float phase = (float)deep_pi->oscillator_phase;
    float complex oscillator = cexpf(-2 * (float)M_PI * I * phase);
    float complex subcarrier = mpx_sample * oscillator * oscillator * oscillator;
    float sine = sinf((float)M_PI / 2 * phase);
    float window_gain = sine * sine; // Rising half of the raised cosine
    deep_pi->lowpass_sum += (1 - window_gain) * subcarrier;
    deep_pi->next_lowpass_sum += window_gain * subcarrier;
    deep_pi->pilot_sum += mpx_sample * oscillator;

    deep_pi->oscillator_phase += deep_pi->oscillator_step * (1 + deep_pi->frequency_offset);
    if (deep_pi->oscillator_phase < 1)
        return;
    deep_pi->oscillator_phase -= 1;
    deep_pi->phase_offset += deep_pi->frequency_offset;
    apply_matched_filter(deep_pi, deep_pi->lowpass_sum);
    deep_pi->lowpass_sum = deep_pi->next_lowpass_sum;
    deep_pi->next_lowpass_sum = 0;

    if (deep_pi->sample_count > 0 && deep_pi->sample_count % SAMPLES_PER_SEGMENT == 0) {
        track_pilot(deep_pi, get_segment(deep_pi, count_recorded_segments(deep_pi) - 1));
        smooth_carrier(deep_pi);
    }
}

// --- Synchronization ---

static double segments_to_seconds(double segments) { return segments * BITS_PER_SEGMENT / BIT_RATE; }

static double calculate_carrier_cycles(double offset_ppm, double seconds) {
    return SUBCARRIER_HZ * 1e-6 * offset_ppm * seconds;
}

// Samples by which the bits have moved. A faster clock brings them earlier.
static long calculate_timing_shift(double offset_ppm, double seconds) {
    return lround(-RDS_PILOT_HZ * 1e-6 * offset_ppm * seconds);
}

// Weight of the samples of a segment as they were stored
static float calculate_weight(const Segment *segment, float noise_power) {
    return segment->agc_level / (noise_power + SMALLEST_DIVISOR);
}

static int find_first_nearby(int segment_index, int smoothing) {
    return segment_index > smoothing ? segment_index - smoothing : 0;
}

static int find_last_nearby(const RdsDeepPi *deep_pi, int segment_index, int smoothing) {
    int last_segment = deep_pi->window_length - 1;
    return segment_index < last_segment - smoothing ? segment_index + smoothing : last_segment;
}

// For finding the carrier. The more noise, the less a segment counts. But a segment can also be quiet because another
// station was there, so the search is done twice: with the noise of each segment, and with its average over seconds.
static void weigh_by_noise(RdsDeepPi *deep_pi) {
    int smoothing = deep_pi->is_noise_smoothed ? NOISE_SMOOTHING : 0;
    for (int k = 0; k < deep_pi->window_length; k++) {
        int first = find_first_nearby(k, smoothing);
        int last = find_last_nearby(deep_pi, k, smoothing);
        float power_sum = 0;
        for (int nearby = first; nearby <= last; nearby++)
            power_sum += get_window_segment(deep_pi, nearby)->mean_power;
        float noise_power = power_sum / (float)(last - first + 1);
        deep_pi->segment_weights[k] = calculate_weight(get_window_segment(deep_pi, k), noise_power);
    }
}

// Squaring removes the data. With the right offsets the squares of the whole window add up.
static void try_offsets(RdsDeepPi *deep_pi, double carrier_offset_ppm, double clock_offset_ppm) {
    float complex sums[2 * SAMPLES_PER_BIT] = {0}; // Two bits long, so that shifting needs no wrap-around
    double cycles = calculate_carrier_cycles(carrier_offset_ppm, segments_to_seconds(0.5));
    double complex rotation = cexp(-4 * M_PI * I * cycles); // Mid-segment
    double complex rotation_step = rotation * rotation;
    for (int k = 0; k < deep_pi->window_length; k++) {
        const Segment *segment = get_window_segment(deep_pi, k);
        float weight = deep_pi->segment_weights[k];
        long shift = calculate_timing_shift(clock_offset_ppm, segments_to_seconds(k + 0.5)) & (SAMPLES_PER_BIT - 1);
        float complex *shifted_sums = &sums[SAMPLES_PER_BIT - shift];
        float complex weighted_rotation = weight * weight * (float complex)rotation;
        for (int timing = 0; timing < SAMPLES_PER_BIT; timing++)
            shifted_sums[timing] += segment->squared_sums[timing] * weighted_rotation;
        rotation *= rotation_step;
    }
    for (int timing = 0; timing < SAMPLES_PER_BIT; timing++) {
        float complex sum = sums[timing] + sums[timing + SAMPLES_PER_BIT];
        if (cabsf(sum) > deep_pi->sync.correlation)
            deep_pi->sync = (Synchronization){carrier_offset_ppm, clock_offset_ppm, timing, cargf(sum) / 2, cabsf(sum)};
    }
}

// Tries all carrier offsets, with the bit clock following the carrier. Returns true when done.
static bool search_carrier(RdsDeepPi *deep_pi) {
    double max_offset_ppm = deep_pi->window_length <= SHORT_WINDOW ? WIDE_CARRIER_OFFSET_PPM : MAX_CARRIER_OFFSET_PPM;
    double offset_step = CARRIER_STEP_CYCLES / calculate_carrier_cycles(1, segments_to_seconds(deep_pi->window_length));
    int steps = (int)(2 * max_offset_ppm / offset_step);
    for (int k = 0; k < OFFSETS_PER_STEP && deep_pi->step <= steps; k++) {
        double offset_ppm = deep_pi->step++ * offset_step - max_offset_ppm;
        try_offsets(deep_pi, offset_ppm, offset_ppm);
    }
    return deep_pi->step > steps;
}

// Tries other bit clocks with the carrier that was found. Returns true when done.
static bool search_clock(RdsDeepPi *deep_pi) {
    // One sample over the whole window
    double offset_step = 1 / (RDS_PILOT_HZ * 1e-6 * segments_to_seconds(deep_pi->window_length));
    int steps = (int)(2 * MAX_CLOCK_ERROR_PPM / offset_step);
    double carrier_offset_ppm = deep_pi->sync.carrier_offset_ppm;
    for (int k = 0; k < OFFSETS_PER_STEP && deep_pi->step <= steps; k++)
        try_offsets(deep_pi, carrier_offset_ppm,
                    carrier_offset_ppm + deep_pi->step++ * offset_step - MAX_CLOCK_ERROR_PPM);
    return deep_pi->step > steps;
}

static float calculate_carrier_phase(const RdsDeepPi *deep_pi, double seconds) {
    double cycles = calculate_carrier_cycles(deep_pi->sync.carrier_offset_ppm, seconds);
    return deep_pi->sync.carrier_phase + cycles_to_radians(cycles);
}

// The squared samples of a segment, turned so that the signal is on the real axis
static float complex derotate_segment(const RdsDeepPi *deep_pi, const Segment *segment, double seconds) {
    long timing = deep_pi->sync.bit_timing + calculate_timing_shift(deep_pi->sync.clock_offset_ppm, seconds);
    float phase = calculate_carrier_phase(deep_pi, seconds);
    return segment->squared_sums[timing & (SAMPLES_PER_BIT - 1)] * cexpf(-2 * I * phase);
}

// For adding up the bits. BPSK keeps the signal on one phase axis, while noise is on all of them. So the in-phase part
// of a segment tells how strong the station was then. The best weight for the products of a segment is its signal power
// divided by the square of its noise power.
static void weigh_by_phase(RdsDeepPi *deep_pi) {
    double in_phase_sum = 0;
    double inverse_variance_sum = 0;
    double quadrature_sum = 0;
    for (int k = 0; k < deep_pi->window_length; k++) {
        const Segment *segment = get_window_segment(deep_pi, k);
        float weight = calculate_weight(segment, segment->mean_power);
        float complex power = weight * weight * derotate_segment(deep_pi, segment, segments_to_seconds(k + 0.5));
        float noise_variance = segment->mean_power * segment->mean_power + SMALLEST_DIVISOR;
        deep_pi->in_phase_powers[k] = crealf(power);
        deep_pi->inverse_variances[k] = 1 / noise_variance;
        in_phase_sum += crealf(power);
        inverse_variance_sum += deep_pi->inverse_variances[k];
        quadrature_sum += cimagf(power) * cimagf(power) * noise_variance;
    }
    double average_signal_power = fmax(in_phase_sum / inverse_variance_sum, 0);

    double measured_variation = 0;
    double noise_variation = 0; // What noise alone would show, from the quadrature part, which has no signal
    for (int k = 0; k < deep_pi->window_length; k++) {
        double nearby_in_phase_sum = 0;
        double nearby_inverse_variance_sum = 0;
        int last = find_last_nearby(deep_pi, k, SIGNAL_SMOOTHING);
        for (int nearby = find_first_nearby(k, SIGNAL_SMOOTHING); nearby <= last; nearby++) {
            nearby_in_phase_sum += deep_pi->in_phase_powers[nearby];
            nearby_inverse_variance_sum += deep_pi->inverse_variances[nearby];
        }
        double fading = nearby_in_phase_sum / nearby_inverse_variance_sum - average_signal_power;
        deep_pi->fading[k] = (float)fading;
        measured_variation += deep_pi->inverse_variances[k] * fading * fading;
        noise_variation += deep_pi->inverse_variances[k] / nearby_inverse_variance_sum;
    }
    noise_variation *= quadrature_sum / deep_pi->window_length;

    double fading_share = fmax(0, 1 - noise_variation / (measured_variation + SMALLEST_DIVISOR));
    deep_pi->weighted_signal_power = 0;
    for (int k = 0; k < deep_pi->window_length; k++) {
        const Segment *segment = get_window_segment(deep_pi, k);
        float signal_power = (float)fmax(0, average_signal_power + fading_share * deep_pi->fading[k]);
        deep_pi->segment_weights[k] = sqrtf(signal_power) * calculate_weight(segment, segment->mean_power);
        deep_pi->weighted_signal_power += signal_power * deep_pi->in_phase_powers[k];
    }
}

// --- PI ---

static uint32_t encode_pi_block(uint16_t pi) {
    uint32_t data = (uint32_t)pi << CHECKWORD_LENGTH;
    uint32_t remainder = data;
    for (int bit = PI_LENGTH - 1; bit >= 0; bit--) {
        if ((remainder >> (bit + CHECKWORD_LENGTH)) & 1U)
            remainder ^= GENERATOR_POLYNOMIAL << bit;
    }
    return data | (remainder ^ OFFSET_WORD_A);
}

static void init_pi_masks(RdsDeepPi *deep_pi) {
    uint32_t block_of_pi_0 = encode_pi_block(0);
    deep_pi->signs[0] = 1;
    for (int bit = 1; bit <= MAX_LAG; bit++) {
        int position = MAX_LAG - bit;
        deep_pi->signs[bit] = ((block_of_pi_0 >> position) & 1U) ? -deep_pi->signs[bit - 1] : deep_pi->signs[bit - 1];
        uint32_t mask = 0;
        for (int pi_bit = 0; pi_bit < PI_LENGTH; pi_bit++) {
            uint32_t inverted = encode_pi_block((uint16_t)(1U << pi_bit)) ^ block_of_pi_0;
            mask |= ((inverted >> position) & 1U) << pi_bit;
        }
        deep_pi->pi_masks[bit] = (uint16_t)(deep_pi->pi_masks[bit - 1] ^ mask);
    }
}

static void clear_products(RdsDeepPi *deep_pi) {
    memset(deep_pi->products, 0, sizeof(deep_pi->products));
    memset(deep_pi->recent_soft_bits, 0, sizeof(deep_pi->recent_soft_bits));
    deep_pi->bit_count = 0;
    deep_pi->product_noise_power = 0;
    deep_pi->squared_noise_powers = 0;
}

// Adds the bits of one segment to products[position][lag]: each bit of the group times the one `lag` bits before it.
static void add_products(RdsDeepPi *deep_pi, int segment_index) {
    float energy = 0;
    for (int k = 0; k < BITS_PER_SEGMENT; k++) {
        int bit = segment_index * BITS_PER_SEGMENT + k;
        double seconds = bit / BIT_RATE;
        int64_t position = (int64_t)bit * SAMPLES_PER_BIT + deep_pi->sync.bit_timing +
                           calculate_timing_shift(deep_pi->sync.clock_offset_ppm, seconds);
        if (position < 0 || position >= (int64_t)deep_pi->window_length * SAMPLES_PER_SEGMENT)
            continue;
        int received_segment = (int)(position / SAMPLES_PER_SEGMENT); // The bit clock can move it to the next one
        const Segment *segment = get_window_segment(deep_pi, received_segment);
        Sample sample = segment->samples[position % SAMPLES_PER_SEGMENT];
        float complex carrier = segment->carrier * cexpf(I * calculate_carrier_phase(deep_pi, seconds));
        float soft_bit =
            deep_pi->segment_weights[received_segment] * (sample.i * crealf(carrier) + sample.q * cimagf(carrier));

        memmove(deep_pi->recent_soft_bits + 1, deep_pi->recent_soft_bits,
                MAX_LAG * sizeof(deep_pi->recent_soft_bits[0]));
        deep_pi->recent_soft_bits[0] = soft_bit;
        float *products = deep_pi->products[deep_pi->bit_count % BITS_PER_GROUP];
        for (int lag = 0; lag <= MAX_LAG; lag++)
            products[lag] += soft_bit * deep_pi->recent_soft_bits[lag];
        energy += soft_bit * soft_bit;
        deep_pi->bit_count++;
    }
    double noise_power = (double)energy * energy / BITS_PER_SEGMENT;
    deep_pi->product_noise_power += noise_power;
    deep_pi->squared_noise_powers += noise_power * noise_power;
}

static void init_walsh_functions(RdsDeepPi *deep_pi) {
    for (int mask = 0; mask < WALSH_LENGTH; mask++) {
        for (int pi = 0; pi < WALSH_LENGTH; pi++) {
            bool is_odd = false;
            for (int common_bits = mask & pi; common_bits; common_bits >>= 1)
                is_odd ^= common_bits & 1;
            deep_pi->walsh_functions[mask][pi] = is_odd ? -1 : 1;
        }
    }
}

// The transform below starts with only a few hundred values. So its steps for the lower bits of the PI are done here,
// for each value by itself.
static void add_to_scores(RdsDeepPi *deep_pi, int mask, float value) {
    float *scores = &deep_pi->scores[mask / WALSH_LENGTH * WALSH_LENGTH];
    const float *walsh_function = deep_pi->walsh_functions[mask % WALSH_LENGTH];
    for (int pi = 0; pi < WALSH_LENGTH; pi++)
        scores[pi] += value * walsh_function[pi];
}

// Fast Walsh-Hadamard transform: from the sum for each mask to the score of each PI. It does two steps at once, for
// half the trips through memory.
static void transform_scores(float scores[PI_COUNT]) {
    for (int quarter = WALSH_LENGTH; quarter < PI_COUNT; quarter *= 4) {
        for (int start = 0; start < PI_COUNT; start += 4 * quarter) {
            float *restrict first = &scores[start];
            float *restrict second = first + quarter;
            float *restrict third = second + quarter;
            float *restrict fourth = third + quarter;
            for (int k = 0; k < quarter; k++) {
                float lower_sum = first[k] + second[k];
                float lower_difference = first[k] - second[k];
                float upper_sum = third[k] + fourth[k];
                float upper_difference = third[k] - fourth[k];
                first[k] = lower_sum + upper_sum;
                second[k] = lower_difference + upper_difference;
                third[k] = lower_sum - upper_sum;
                fourth[k] = lower_difference - upper_difference;
            }
        }
    }
}

static float find_highest(const float *values, int count) {
    float highest = 0;
    for (int k = 0; k < count; k++)
        highest = fmaxf(highest, values[k]);
    return highest;
}

// Standard deviation of a PI's score before scaling, in noise alone
static float calculate_score_noise(const RdsDeepPi *deep_pi) {
    return (float)sqrt(deep_pi->product_noise_power * PRODUCTS_PER_BLOCK / BITS_PER_GROUP) + SMALLEST_DIVISOR;
}

// Rates all PI codes for one position of the PI block in the group.
static void score_position(RdsDeepPi *deep_pi, int position) {
    float noise = calculate_score_noise(deep_pi);
    memset(deep_pi->scores, 0, PI_COUNT * sizeof(float));
    for (int second = 1; second <= MAX_LAG; second++) {
        const float *products = deep_pi->products[(position + second) % BITS_PER_GROUP];
        for (int first = 0; first < second; first++) {
            float sign = (float)(deep_pi->signs[first] * deep_pi->signs[second]);
            add_to_scores(deep_pi, deep_pi->pi_masks[first] ^ deep_pi->pi_masks[second],
                          sign * products[second - first] / noise);
        }
    }
    transform_scores(deep_pi->scores);

    Candidate *candidate = &deep_pi->candidate;
    for (int block = 0; block < PI_COUNT; block += WALSH_LENGTH) {
        if (find_highest(&deep_pi->scores[block], WALSH_LENGTH) <= candidate->second_best_score)
            continue; // Most of them
        for (int pi = block; pi < block + WALSH_LENGTH; pi++) {
            float score = deep_pi->scores[pi];
            if (score > candidate->score) {
                candidate->second_best_score = candidate->score;
                candidate->score = score;
                candidate->pi = (uint16_t)pi;
            } else if (score > candidate->second_best_score) {
                candidate->second_best_score = score;
            }
        }
    }
}

static Candidate create_candidate(const RdsDeepPi *deep_pi) {
    // Fewer segments than the window has, if some hardly count
    double effective_segments = deep_pi->product_noise_power * deep_pi->product_noise_power /
                                (deep_pi->squared_noise_powers + SMALLEST_DIVISOR);
    float groups = (float)(effective_segments * BITS_PER_SEGMENT + 1) / BITS_PER_GROUP;
    float above_noise = MIN_SCORE + MIN_SCORE_ALLOWANCE / sqrtf(groups);
    // A wrong PI that happens to match part of the block stays far below the score that fits the signal strength
    float expected =
        deep_pi->weighted_signal_power * PRODUCTS_PER_BLOCK / BITS_PER_GROUP / calculate_score_noise(deep_pi);
    return (Candidate){.noise_score = NOISE_SCORE + NOISE_SCORE_ALLOWANCE / sqrtf(groups),
                       .required_score = fmaxf(above_noise, MIN_SHARE_OF_EXPECTED * expected - 1.0f)};
}

// 0 for what noise alone reaches, 1 when the PI can be trusted
static float calculate_confidence(const Candidate *candidate) {
    float score_progress =
        (candidate->score - candidate->noise_score) / (candidate->required_score - candidate->noise_score);
    float lead_progress = (candidate->score - candidate->second_best_score) / MIN_LEAD;
    return fmaxf(0.0f, fminf(1.0f, fminf(score_progress, lead_progress)));
}

// --- Search ---

static void set_state(RdsDeepPi *deep_pi, SearchState state) {
    deep_pi->state = state;
    deep_pi->step = 0;
}

static const SearchPlan *get_current_plan(const RdsDeepPi *deep_pi) {
    return &search_plans[deep_pi->search_count % SEARCH_PLAN_COUNT];
}

static void start_synchronization(RdsDeepPi *deep_pi, bool is_noise_smoothed) {
    deep_pi->is_noise_smoothed = is_noise_smoothed;
    deep_pi->is_half_bit_later = false;
    deep_pi->sync = (Synchronization){0};
    clear_products(deep_pi);
    weigh_by_noise(deep_pi);
    if (get_current_plan(deep_pi)->is_free_running) {
        set_state(deep_pi, SEARCH_CARRIER);
    } else {
        try_offsets(deep_pi, 0, 0);
        set_state(deep_pi, SEARCH_PRODUCTS);
    }
}

static void start_search(RdsDeepPi *deep_pi, int64_t segments) {
    const SearchPlan *plan = get_current_plan(deep_pi);
    int64_t available = segments - deep_pi->oldest_segment;
    deep_pi->window_length = available < plan->longest_window ? (int)available : plan->longest_window;
    deep_pi->window_start = segments - deep_pi->window_length;
    deep_pi->next_search = segments + SEARCH_INTERVAL;
    deep_pi->best_candidate = (Candidate){0};
    start_synchronization(deep_pi, false);
}

static void finish_search(RdsDeepPi *deep_pi) {
    float confidence = calculate_confidence(&deep_pi->best_candidate);
    deep_pi->plan_confidences[deep_pi->search_count++ % SEARCH_PLAN_COUNT] = confidence;
    if (confidence >= 1.0f) {
        deep_pi->decode_count++;
        deep_pi->decoded_pi = deep_pi->best_candidate.pi;
        // Start over, so that the next station does not have to stand out from the copies of this one
        deep_pi->oldest_segment = count_recorded_segments(deep_pi);
        memset(deep_pi->plan_confidences, 0, sizeof(deep_pi->plan_confidences));
    }
    set_state(deep_pi, SEARCH_IDLE);
}

// The matched filter output looks much the same half a bit later, so both timings are searched.
static void finish_bit_timing(RdsDeepPi *deep_pi) {
    if (deep_pi->candidate.score > deep_pi->best_candidate.score)
        deep_pi->best_candidate = deep_pi->candidate;
    if (deep_pi->is_half_bit_later) {
        if (deep_pi->is_noise_smoothed)
            finish_search(deep_pi);
        else
            start_synchronization(deep_pi, true);
        return;
    }
    deep_pi->is_half_bit_later = true;
    deep_pi->sync.bit_timing = (deep_pi->sync.bit_timing + SAMPLES_PER_BIT / 2) % SAMPLES_PER_BIT;
    clear_products(deep_pi);
    set_state(deep_pi, SEARCH_PRODUCTS);
}

// Does a small part of the search, so that the audio never has to wait for it.
static void advance_search(RdsDeepPi *deep_pi) {
    int64_t segments = count_finished_segments(deep_pi);
    switch (deep_pi->state) {
    case SEARCH_IDLE:
        if (segments >= deep_pi->oldest_segment + SHORTEST_WINDOW && segments >= deep_pi->next_search)
            start_search(deep_pi, segments);
        break;
    case SEARCH_CARRIER:
        if (search_carrier(deep_pi))
            set_state(deep_pi, SEARCH_CLOCK);
        break;
    case SEARCH_CLOCK:
        if (search_clock(deep_pi))
            set_state(deep_pi, SEARCH_PRODUCTS);
        break;
    case SEARCH_PRODUCTS:
        if (deep_pi->step == 0 && !deep_pi->is_half_bit_later)
            weigh_by_phase(deep_pi);
        for (int k = 0; k < SEGMENTS_PER_STEP && deep_pi->step < deep_pi->window_length; k++)
            add_products(deep_pi, deep_pi->step++);
        if (deep_pi->step == deep_pi->window_length) {
            deep_pi->candidate = create_candidate(deep_pi);
            set_state(deep_pi, SEARCH_PI);
        }
        break;
    case SEARCH_PI:
        score_position(deep_pi, deep_pi->step++);
        if (deep_pi->step == BITS_PER_GROUP)
            finish_bit_timing(deep_pi);
        break;
    }
}

RdsDeepPi *rds_deep_pi_create(float mpx_sample_rate) {
    RdsDeepPi *deep_pi = calloc(1, sizeof(*deep_pi));
    if (!deep_pi)
        return NULL;
    deep_pi->oscillator_step = (double)RDS_PILOT_HZ / mpx_sample_rate;
    init_matched_filter(deep_pi);
    init_pi_masks(deep_pi);
    init_walsh_functions(deep_pi);
    size_t misalignment = (uintptr_t)deep_pi->score_buffer % SCORE_ALIGNMENT;
    deep_pi->scores = deep_pi->score_buffer + (SCORE_ALIGNMENT - misalignment) / sizeof(float);
    return deep_pi;
}

void rds_deep_pi_destroy(RdsDeepPi *deep_pi) { free(deep_pi); }

void rds_deep_pi_process(RdsDeepPi *deep_pi, const float *mpx_samples, size_t sample_count) {
    for (size_t i = 0; i < sample_count; i++) {
        int64_t bits = deep_pi->sample_count / SAMPLES_PER_BIT;
        demodulate(deep_pi, mpx_samples[i]);
        if (deep_pi->sample_count / SAMPLES_PER_BIT != bits)
            advance_search(deep_pi);
    }
}

bool rds_deep_pi_get(const RdsDeepPi *deep_pi, uint16_t *pi) {
    *pi = deep_pi->decoded_pi;
    return deep_pi->decode_count > 0;
}

int rds_deep_pi_decodes(const RdsDeepPi *deep_pi) { return deep_pi->decode_count; }

int rds_deep_pi_copies(const RdsDeepPi *deep_pi) {
    int64_t segments = count_recorded_segments(deep_pi) - deep_pi->oldest_segment;
    if (segments > LONGEST_WINDOW)
        segments = LONGEST_WINDOW;
    return (int)(segments * BITS_PER_SEGMENT / BITS_PER_GROUP);
}

float rds_deep_pi_confidence(const RdsDeepPi *deep_pi) {
    return find_highest(deep_pi->plan_confidences, SEARCH_PLAN_COUNT);
}
