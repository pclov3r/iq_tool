/**
 * @file dsp/filter.h
 * @brief Lowpass filter design, shared by the filter and the resampler.
 */

#ifndef DSP_FILTER_H_
#define DSP_FILTER_H_

#include "mem_arena.h"

/**
 * @brief Designs a lowpass with a Kaiser window and a gain of one.
 *
 * The one from liquid-dsp needs hundreds of logarithms for each tap, and those
 * are so slow on Windows that long filters would take over a second.
 *
 * @param arena Holds the filter taps.
 * @param filter_length Number of filter taps, at least 2.
 * @param cutoff Cutoff frequency as a fraction of the sample rate.
 * @param attenuation_db Stop-band attenuation in dB.
 * @return The filter taps, or NULL if there is not enough memory.
 */
float *filter_design_lowpass(MemoryArena *arena, unsigned int filter_length,
                             float cutoff, float attenuation_db);

#endif // DSP_FILTER_H_
