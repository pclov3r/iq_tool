/**
 * @file thread_manager.h
 * @brief Generic, application-agnostic utility for managing thread lifecycles.
 */

#ifndef THREAD_MANAGER_H_
#define THREAD_MANAGER_H_

#include "config/constants.h"
#include "platform.h"
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>

typedef enum ThreadManagerState {
  THREAD_MANAGER_STATE_UNINITIALIZED = 0,
  THREAD_MANAGER_STATE_ACTIVE,
  THREAD_MANAGER_STATE_JOINING,
  THREAD_MANAGER_STATE_DESTROYED
} ThreadManagerState;

// What a new thread needs to start; the thread copies it before running.
typedef struct ThreadStart {
  char name[16];
  ThreadPriority priority;
  void *(*func)(void *);
  void *arg;
} ThreadStart;

typedef struct ThreadManager {
  pthread_t handles[MAX_MANAGED_THREADS];
  // Slot i is only reused after thread i has been joined; spawning is refused
  // while joining, so a thread never reads a start record meant for another.
  ThreadStart starts[MAX_MANAGED_THREADS];
  int num_threads_started;
  atomic_int state;
  pthread_mutex_t lock;
} ThreadManager;

/**
 * @brief Initializes the thread manager.
 * @param manager Pointer to the ThreadManager.
 */
void thread_manager_init(ThreadManager *manager);

/**
 * @brief Spawns a new thread with specified OS name and scheduling priority.
 * @param manager Pointer to the ThreadManager.
 * @param name Diagnostic name for logging and OS profilers (htop/gdb).
 * @param priority Scheduling priority to apply to the thread.
 * @param func Function to execute in thread.
 * @param arg Pointer passed as sole argument to func.
 * @return true on success, false on failure.
 */
bool thread_manager_spawn(ThreadManager *manager, const char *name,
                          ThreadPriority priority, void *(*func)(void *),
                          void *arg);

/**
 * @brief Waits for all spawned threads to complete and resets the manager.
 */
void thread_manager_join_all(ThreadManager *manager);

/**
 * @brief Waits for all spawned threads to complete and destroys manager
 * resources.
 */
void thread_manager_destroy(ThreadManager *manager);

#endif // THREAD_MANAGER_H_
