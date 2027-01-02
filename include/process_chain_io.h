/**
 * @file process_chain_io.h
 * @brief Declares the high-speed data processing stages for the DSP
 * process_chain.
 */

#ifndef PROCESS_CHAIN_IO_H_
#define PROCESS_CHAIN_IO_H_

#include <stdbool.h>

struct AppContext;

void *process_chain_thread_input(void *arg);
void *process_chain_thread_chunker(void *arg);
void *process_chain_thread_output(void *arg);

/**
 * @brief Tells whether jumps in the input are possible: in every recording of
 * known length, whatever the output is.
 * @param app The application context.
 * @return true if process_chain_request_seek() may be called.
 */
bool process_chain_can_seek(const struct AppContext *app);

typedef enum {
  SEEK_BACKWARD = -1,
  SEEK_FORWARD = 1,
} SeekDirection;

/**
 * @brief Asks for a jump of SEEK_STEP_SECONDS in the input file, which the
 * chunker thread then carries out. Jumps asked for in quick succession add up.
 * @param app The application context.
 * @param direction Which way to jump.
 */
void process_chain_request_seek(struct AppContext *app,
                                SeekDirection direction);

// --- DSP Pipeline Stage Interface ---
struct ThreadManager;
struct DspModuleInterface;
struct Queue;
struct MemoryArena;

bool process_chain_start_dsp_stage(struct ThreadManager *tm,
                                   struct MemoryArena *arena,
                                   const struct DspModuleInterface *module,
                                   void *state, struct Queue *in_q,
                                   struct Queue *out_q,
                                   struct Queue *free_chunk_q);

#endif // PROCESS_CHAIN_IO_H_
