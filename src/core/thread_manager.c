/**
 * @file thread_manager.c
 * @brief Implements generic thread lifecycle management.
 */

#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#include "log.h"
#include "thread_manager.h"

static void *managed_thread_trampoline(void *arg) {
  ThreadStart start = *(const ThreadStart *)arg;

  if (start.name[0] != '\0') {
    platform_set_thread_name(start.name);
  }
  platform_set_thread_priority(start.priority,
                               start.name[0] != '\0' ? start.name : NULL);

  return start.func(start.arg);
}

static inline bool thread_manager_state_is_live(int state) {
  return state == THREAD_MANAGER_STATE_ACTIVE ||
         state == THREAD_MANAGER_STATE_JOINING;
}

void thread_manager_init(ThreadManager *manager) {
  if (!manager) {
    return;
  }
  memset(manager, 0, sizeof(ThreadManager));
  if (pthread_mutex_init(&manager->lock, NULL) != 0) {
    atomic_store_explicit(&manager->state, THREAD_MANAGER_STATE_UNINITIALIZED,
                          memory_order_release);
    return;
  }
  manager->num_threads_started = 0;
  atomic_store_explicit(&manager->state, THREAD_MANAGER_STATE_ACTIVE,
                        memory_order_release);
}


bool thread_manager_spawn(ThreadManager *manager, const char *name,
                          ThreadPriority priority, void *(*func)(void *),
                          void *arg) {
  if (!manager || !func) {
    log_error("thread_manager_spawn called with NULL arguments.");
    return false;
  }
  if (atomic_load_explicit(&manager->state, memory_order_acquire) !=
      THREAD_MANAGER_STATE_ACTIVE) {
    log_error("Cannot spawn thread: ThreadManager is not active.");
    return false;
  }

  pthread_mutex_lock(&manager->lock);

  if (atomic_load_explicit(&manager->state, memory_order_acquire) !=
      THREAD_MANAGER_STATE_ACTIVE) {
    log_error("Cannot spawn thread: ThreadManager is not active.");
    pthread_mutex_unlock(&manager->lock);
    return false;
  }

  if (manager->num_threads_started >= MAX_MANAGED_THREADS) {
    if (name && name[0] != '\0') {
      log_fatal("Cannot spawn thread '%s': capacity of %d reached.", name,
                MAX_MANAGED_THREADS);
    } else {
      log_fatal("Cannot spawn thread: capacity of %d reached.",
                MAX_MANAGED_THREADS);
    }
    pthread_mutex_unlock(&manager->lock);
    return false;
  }

  int slot = manager->num_threads_started;
  ThreadStart *start = &manager->starts[slot];
  memset(start, 0, sizeof(*start));
  if (name && name[0] != '\0') {
    strncpy(start->name, name, sizeof(start->name) - 1);
  }
  start->priority = priority;
  start->func = func;
  start->arg = arg;

  int rc = pthread_create(&manager->handles[slot], NULL,
                          managed_thread_trampoline, start);
  if (rc != 0) {
    if (start->name[0] != '\0') {
      log_fatal("Failed to create '%s' thread: %s", start->name, strerror(rc));
    } else {
      log_fatal("Failed to create thread: %s", strerror(rc));
    }
    pthread_mutex_unlock(&manager->lock);
    return false;
  }

  if (start->name[0] != '\0') {
    log_debug("Spawned thread '%s' with priority %d.", start->name,
              (int)priority);
  } else {
    log_debug("Spawned thread with priority %d.", (int)priority);
  }
  manager->num_threads_started++;
  pthread_mutex_unlock(&manager->lock);
  return true;
}

void thread_manager_join_all(ThreadManager *manager) {
  if (!manager ||
      !thread_manager_state_is_live(
          atomic_load_explicit(&manager->state, memory_order_acquire))) {
    return;
  }

  pthread_mutex_lock(&manager->lock);
  if (!thread_manager_state_is_live(
          atomic_load_explicit(&manager->state, memory_order_acquire))) {
    pthread_mutex_unlock(&manager->lock);
    return;
  }

  int count = manager->num_threads_started;
  if (count == 0) {
    pthread_mutex_unlock(&manager->lock);
    return;
  }

  atomic_store_explicit(&manager->state, THREAD_MANAGER_STATE_JOINING,
                        memory_order_release);
  log_debug("Waiting for %d thread(s) to complete...", count);

  pthread_t handles[MAX_MANAGED_THREADS];
  for (int i = 0; i < count; i++) {
    handles[i] = manager->handles[i];
  }
  manager->num_threads_started = 0;
  pthread_mutex_unlock(&manager->lock);

  for (int i = 0; i < count; i++) {
    int rc = pthread_join(handles[i], NULL);
    if (rc != 0) {
      log_warn("Error joining thread index %d: %s", i, strerror(rc));
    }
  }

  pthread_mutex_lock(&manager->lock);
  if (atomic_load_explicit(&manager->state, memory_order_acquire) ==
      THREAD_MANAGER_STATE_JOINING) {
    atomic_store_explicit(&manager->state, THREAD_MANAGER_STATE_ACTIVE,
                          memory_order_release);
  }
  pthread_mutex_unlock(&manager->lock);

  log_debug("All managed threads have joined.");
}

void thread_manager_destroy(ThreadManager *manager) {
  if (!manager ||
      !thread_manager_state_is_live(
          atomic_load_explicit(&manager->state, memory_order_acquire))) {
    return;
  }

  pthread_mutex_lock(&manager->lock);
  if (!thread_manager_state_is_live(
          atomic_load_explicit(&manager->state, memory_order_acquire))) {
    pthread_mutex_unlock(&manager->lock);
    return;
  }

  atomic_store_explicit(&manager->state, THREAD_MANAGER_STATE_DESTROYED,
                        memory_order_release);
  int count = manager->num_threads_started;
  pthread_t handles[MAX_MANAGED_THREADS];
  for (int i = 0; i < count; i++) {
    handles[i] = manager->handles[i];
  }
  manager->num_threads_started = 0;
  pthread_mutex_unlock(&manager->lock);

  for (int i = 0; i < count; i++) {
    int rc = pthread_join(handles[i], NULL);
    if (rc != 0) {
      log_warn("Error joining thread index %d: %s", i, strerror(rc));
    }
  }

  pthread_mutex_destroy(&manager->lock);
}
