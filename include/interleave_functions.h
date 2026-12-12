/**
 * @file interleave_functions.h
 * @brief Functions for interleaving planar I/Q (or stereo L/R) arrays into
 * packed interleaved blocks.
 */

#ifndef INTERLEAVE_FUNCTIONS_H_
#define INTERLEAVE_FUNCTIONS_H_

#include <stddef.h>
#include <stdint.h>

// --- Interleaving Helpers (Input: Integer -> Integer) ---
void interleave_s8(const int8_t *restrict i_plane,
                   const int8_t *restrict q_plane,
                   int8_t *restrict interleaved_out, size_t num_samples);
void interleave_u8(const uint8_t *restrict i_plane,
                   const uint8_t *restrict q_plane,
                   uint8_t *restrict interleaved_out, size_t num_samples);
void interleave_s16(const int16_t *restrict i_plane,
                    const int16_t *restrict q_plane,
                    int16_t *restrict interleaved_out, size_t num_samples);
void interleave_u16(const uint16_t *restrict i_plane,
                    const uint16_t *restrict q_plane,
                    uint16_t *restrict interleaved_out, size_t num_samples);

// --- Float to Integer Interleavers (Output: Float -> Integer) ---
void interleave_f32_to_s8(const float *restrict i_plane,
                          const float *restrict q_plane,
                          int8_t *restrict interleaved_out, size_t num_samples);
void interleave_f32_to_u8(const float *restrict i_plane,
                          const float *restrict q_plane,
                          uint8_t *restrict interleaved_out,
                          size_t num_samples);
void interleave_f32_to_s16(const float *restrict i_plane,
                           const float *restrict q_plane,
                           int16_t *restrict interleaved_out,
                           size_t num_samples);

// Mono float [-1, 1] to S16 with the same scaling and rounding as
// interleave_f32_to_s16(). Non-finite samples become 0.
void convert_f32_to_s16(const float *restrict in, int16_t *restrict out,
                        size_t num_samples);
void interleave_f32_to_u16(const float *restrict i_plane,
                           const float *restrict q_plane,
                           uint16_t *restrict interleaved_out,
                           size_t num_samples);
void interleave_f32_to_s24(const float *restrict i_plane,
                           const float *restrict q_plane,
                           uint8_t *restrict interleaved_out,
                           size_t num_samples);
void interleave_f32_to_u24(const float *restrict i_plane,
                           const float *restrict q_plane,
                           uint8_t *restrict interleaved_out,
                           size_t num_samples);
void interleave_f32_to_s32(const float *restrict i_plane,
                           const float *restrict q_plane,
                           int32_t *restrict interleaved_out,
                           size_t num_samples);
void interleave_f32_to_u32(const float *restrict i_plane,
                           const float *restrict q_plane,
                           uint32_t *restrict interleaved_out,
                           size_t num_samples);

#endif // INTERLEAVE_FUNCTIONS_H_
