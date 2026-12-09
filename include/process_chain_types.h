/**
 * @file process_chain_types.h
 * @brief Defines data structures used for communication within the processing
 * process_chain.
 *
 * This header contains the definitions for the core components that enable the
 * multi-threaded process_chain architecture:
 *
 * 1.  `SampleChunk`: A structure that holds buffers and state for a single
 *     block of I/Q samples as it moves through the processing stages.
 *
 * 2.  `Queue`: A thread-safe, blocking queue used to pass pointers to
 *     `SampleChunk` objects between threads.
 */

#ifndef PROCESS_CHAIN_TYPES_H_
#define PROCESS_CHAIN_TYPES_H_

#include "common_types.h" // For ComplexFloat, etc.
#include "config/constants.h"
#include <pthread.h>
#include <stdalign.h>
#include <stdatomic.h>
#include <stddef.h>

// --- Struct Definitions ---

/**
 * @enum SampleChunkState
 * @brief Represents the lifecycle state of a SampleChunk in the pipeline.
 */
typedef enum SampleChunkState {
  CHUNK_STATE_EMPTY = 0,    ///< Uninitialized or returned to the free pool.
  CHUNK_STATE_DATA,         ///< Active chunk carrying valid sample frames.
  CHUNK_STATE_STREAM_RESET, ///< In-band stream discontinuity (e.g., SDR overrun).
  CHUNK_STATE_END_OF_STREAM ///< Final chunk signaling the end of the stream (EOF).
} SampleChunkState;

/**
 * @struct SampleChunk
 * @brief A container for a block of samples and its state as it moves through
 * the process_chain.
 *
 * An array of these structs is allocated at startup to form a memory pool.
 * Pointers to these structs are then passed between threads via queues,
 * avoiding the need for dynamic memory allocation during real-time processing.
 */
typedef struct SampleChunk {
  // --- Data Buffers ---
  alignas(MEM_ARENA_ALIGNMENT) void
      *raw_input_data; ///< Buffer for raw data from the input.
  ComplexFloat *ping_buffer;
  ComplexFloat *pong_buffer;
  ComplexFloat *current_buffer;
  unsigned char
      *final_output_data; ///< Buffer for the final, converted output data.

  // --- Memory Capacities ---
  size_t raw_input_capacity_bytes; ///< Max size of the raw_input_data buffer in
                                   ///< bytes.
  size_t complex_buffer_capacity_samples; ///< Max number of samples for all
                                          ///< complex buffers.
  size_t final_output_capacity_bytes;     ///< Max size of the final_output_data
                                          ///< buffer in bytes.

  // --- ProcessChain State ---
  int64_t frames_read; ///< Number of valid frames read from the input.
  SampleFormat packet_sample_format; ///< Original format of the raw data (for
                                     ///< live inputs).
  unsigned int
      frames_to_write; ///< Number of valid frames to be written to output.
  double sample_rate;  ///< The sample rate of this data chunk in Hz.
  size_t
      input_bytes_per_iq_sample; ///< Size of a single I/Q pair from the input.

  // --- Stream State ---
  SampleChunkState state; ///< Lifecycle state of this chunk in the pipeline.

} SampleChunk;

/**
 * @enum QueueState
 * @brief Represents the lifecycle state of a thread-safe Queue.
 */
typedef enum QueueState {
  QUEUE_STATE_UNINITIALIZED = 0, ///< Unallocated or zero-initialized.
  QUEUE_STATE_ACTIVE,   ///< Fully operational: accepts enqueues and dequeues.
  QUEUE_STATE_DRAINING, ///< Shutdown signaled: rejects enqueues, workers drain.
  QUEUE_STATE_DESTROYED ///< Mutexes destroyed: completely inert.
} QueueState;

/**
 * @struct Queue
 * @brief A standard, blocking, thread-safe queue for passing pointers between
 * threads.
 *
 * This implementation uses a mutex and condition variables to ensure safe
 * access from multiple threads and to allow threads to sleep efficiently while
 * waiting for data to become available or for space to open up.
 */
typedef struct Queue {
  void **buffer;         ///< The internal ring buffer holding pointers.
  size_t capacity;       ///< The maximum number of items the queue can hold.
  size_t count;          ///< The current number of items in the queue.
  size_t head;           ///< The index of the next item to be dequeued.
  size_t tail;           ///< The index where the next item will be enqueued.
  pthread_mutex_t mutex; ///< Mutex to protect access to the queue's state.
  pthread_cond_t
      not_empty_cond; ///< Condition variable to signal when an item is added.
  pthread_cond_t
      not_full_cond; ///< Condition variable to signal when an item is removed.
  atomic_int state;  ///< Explicit atomic lifecycle state (QueueState).
} Queue;

#endif // PROCESS_CHAIN_TYPES_H_
