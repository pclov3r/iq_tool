/**
 * @file signal_handler.c
 * @brief Platform-independent signal handling and graceful pipeline shutdown.
 */

#include "signal_handler.h"
#include "app_context.h" // Provides AppContext
#include "log.h"
#include "module.h" // Provides ModuleContext
#include "platform.h"
#include "queue.h"       // Provides queue_signal_shutdown
#include "ring_buffer.h" // Provides ring_buffer_signal_shutdown
#include "wait_event.h"
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <io.h>
#include <windows.h>
#else
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <unistd.h>
#endif

extern pthread_mutex_t g_console_mutex;
extern atomic_bool g_console_mutex_initialized;

static pthread_mutex_t g_shutdown_ctx_mutex = PTHREAD_MUTEX_INITIALIZER;
static AppContext *g_app_context_for_signal_handler = NULL;
static bool g_context_signaled = false;
static atomic_bool g_shutdown_flag = ATOMIC_VAR_INIT(false);

static void signal_app_shutdown_locked(AppContext *app) {
  if (!app || g_context_signaled) {
    return;
  }
  g_context_signaled = true;

  int expected_running = STREAM_STATE_RUNNING;
  atomic_compare_exchange_strong_explicit(
      &app->stats.stream_state, &expected_running, STREAM_STATE_STOPPED,
      memory_order_release, memory_order_relaxed);

  // Stop blocking/async hardware input BEFORE waking shutdown_event so
  // *_stop_rx() / Uninit() cannot race with main() calling *_close().
  if (app->module.input_api && app->module.input_api->stop_sample_queue_push) {
    ModuleContext context = {.config = app->config, .app = app};
    app->module.input_api->stop_sample_queue_push(&context);
  }

  // Signal the global shutdown event to wake up any sleeping input/watchdog
  // threads.
  if (app->process_chain.shutdown_event) {
    wait_event_signal(app->process_chain.shutdown_event);
  }

  // Signal all queues to drain and wake up any waiting threads.
  if (app->process_chain.free_sample_chunk_queue) {
    queue_drain(app->process_chain.free_sample_chunk_queue);
  }

  if (app->process_chain.active_queues) {
    for (int i = 0; i < app->process_chain.num_active_queues; i++) {
      if (app->process_chain.active_queues[i]) {
        queue_drain(app->process_chain.active_queues[i]);
      }
    }
  }

  // Signal all ring buffers to shut down and wake up any waiting threads.
  if (app->process_chain.input_ring_buffer) {
    ring_buffer_shutdown(app->process_chain.input_ring_buffer);
  }
  if (app->process_chain.audio_ring_buffer) {
    ring_buffer_shutdown(app->process_chain.audio_ring_buffer);
  }
}

#ifdef _WIN32
static bool g_win_handler_installed = false;

static BOOL WINAPI console_ctrl_handler(DWORD dwCtrlType) {
  switch (dwCtrlType) {
  case CTRL_C_EVENT:
  case CTRL_BREAK_EVENT:
  case CTRL_CLOSE_EVENT:
  case CTRL_SHUTDOWN_EVENT:
    if (!is_shutdown_requested()) {
      // 1. Cosmetic: Force a newline immediately so ^C doesn't mess up the next
      // log
      if (atomic_load_explicit(&g_console_mutex_initialized,
                               memory_order_acquire)) {
        pthread_mutex_lock(&g_console_mutex);
        if (_isatty(_fileno(stderr))) {
          fprintf(stderr, "\n");
        }
        pthread_mutex_unlock(&g_console_mutex);
      }

      // 2. Trigger graceful shutdown on first Ctrl+C
      request_shutdown();

      // 3. Log the event
      log_debug("Ctrl+C detected, initiating graceful shutdown...");
      return TRUE;
    }
    // Second Ctrl+C while shutting down: let OS terminate immediately.
    return FALSE;
  default:
    return FALSE;
  }
}

#else
static int g_sig_pipe[2] = {-1, -1};
static pthread_t g_signal_thread;
static bool g_signal_thread_started = false;

static void posix_signal_trampoline(int sig) {
  int saved_errno = errno;
  int fd = g_sig_pipe[1];
  if (fd >= 0) {
    uint8_t byte = (uint8_t)sig;
    ssize_t written = write(fd, &byte, 1);
    (void)written;
  }
  errno = saved_errno;
}

static void *signal_handler_thread(void *arg) {
  (void)arg;
  platform_set_thread_name("signal");

  uint8_t sig_byte = 0;
  for (;;) {
    ssize_t n = read(g_sig_pipe[0], &sig_byte, 1);
    if (n == 1) {
      break;
    }
    if (n == 0) {
      return NULL; // Pipe closed during teardown
    }
    if (errno == EINTR) {
      continue;
    }
    return NULL;
  }

  if (sig_byte == 0) {
    return NULL; // Clean teardown wakeup
  }

  int sig = (int)sig_byte;
  if (!is_shutdown_requested()) {
    // 1. Cosmetic: Force a newline immediately so ^C separates from logs.
    if (atomic_load_explicit(&g_console_mutex_initialized,
                             memory_order_acquire)) {
      pthread_mutex_lock(&g_console_mutex);
      if (isatty(fileno(stderr))) {
        fprintf(stderr, "\n");
      }
      pthread_mutex_unlock(&g_console_mutex);
    }

    // 2. Trigger graceful shutdown
    request_shutdown();

    // 3. Log the specific signal
    log_debug("Signal %d (%s) received, initiating graceful shutdown...", sig,
              strsignal(sig));
  }
  return NULL;
}
#endif

bool setup_signal_handlers(AppContext *app) {
  pthread_mutex_lock(&g_shutdown_ctx_mutex);
  g_app_context_for_signal_handler = app;
  g_context_signaled = false;
  pthread_mutex_unlock(&g_shutdown_ctx_mutex);

#ifdef _WIN32
  if (!SetConsoleCtrlHandler(console_ctrl_handler, TRUE)) {
    log_warn("Failed to register console control handler.");
    return false;
  }
  g_win_handler_installed = true;
  return true;
#else
  signal(SIGPIPE, SIG_IGN);

  if (pipe(g_sig_pipe) != 0) {
    log_fatal("Failed to create signal notification pipe.");
    return false;
  }
  (void)fcntl(g_sig_pipe[0], F_SETFD, FD_CLOEXEC);
  (void)fcntl(g_sig_pipe[1], F_SETFD, FD_CLOEXEC);
  int wr_flags = fcntl(g_sig_pipe[1], F_GETFL, 0);
  if (wr_flags >= 0) {
    (void)fcntl(g_sig_pipe[1], F_SETFL, wr_flags | O_NONBLOCK);
  }

  if (pthread_create(&g_signal_thread, NULL, signal_handler_thread, NULL) !=
      0) {
    log_fatal("Failed to create signal handler thread.");
    close(g_sig_pipe[0]);
    close(g_sig_pipe[1]);
    g_sig_pipe[0] = -1;
    g_sig_pipe[1] = -1;
    return false;
  }
  g_signal_thread_started = true;

  // SA_RESETHAND ensures a second SIGINT/SIGTERM immediately terminates the
  // process via default disposition if graceful teardown ever hangs.
  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = posix_signal_trampoline;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = SA_RESETHAND;

  if (sigaction(SIGINT, &sa, NULL) != 0 || sigaction(SIGTERM, &sa, NULL) != 0) {
    log_fatal("Failed to install POSIX signal handlers.");
    signal_handler_teardown();
    return false;
  }
  return true;
#endif
}

bool is_shutdown_requested(void) {
  return atomic_load_explicit(&g_shutdown_flag, memory_order_acquire);
}

void reset_shutdown_flag(void) {
  atomic_store_explicit(&g_shutdown_flag, false, memory_order_release);
  pthread_mutex_lock(&g_shutdown_ctx_mutex);
  g_context_signaled = false;
  pthread_mutex_unlock(&g_shutdown_ctx_mutex);
}

void signal_handler_set_context(AppContext *app) {
  pthread_mutex_lock(&g_shutdown_ctx_mutex);
  g_app_context_for_signal_handler = app;
  g_context_signaled = false;
  if (app && is_shutdown_requested()) {
    signal_app_shutdown_locked(app);
  }
  pthread_mutex_unlock(&g_shutdown_ctx_mutex);
}

void signal_handler_clear_context(void) {
  pthread_mutex_lock(&g_shutdown_ctx_mutex);
  g_app_context_for_signal_handler = NULL;
  g_context_signaled = false;
  pthread_mutex_unlock(&g_shutdown_ctx_mutex);
}

void signal_handler_teardown(void) {
  signal_handler_clear_context();
#ifdef _WIN32
  if (g_win_handler_installed) {
    SetConsoleCtrlHandler(console_ctrl_handler, FALSE);
    g_win_handler_installed = false;
  }
#else
  signal(SIGINT, SIG_DFL);
  signal(SIGTERM, SIG_DFL);

  if (g_signal_thread_started) {
    if (g_sig_pipe[1] >= 0) {
      uint8_t wake_byte = 0;
      ssize_t written = write(g_sig_pipe[1], &wake_byte, 1);
      (void)written;
    }
    pthread_join(g_signal_thread, NULL);
    g_signal_thread_started = false;
  }
  if (g_sig_pipe[0] >= 0) {
    close(g_sig_pipe[0]);
    g_sig_pipe[0] = -1;
  }
  if (g_sig_pipe[1] >= 0) {
    close(g_sig_pipe[1]);
    g_sig_pipe[1] = -1;
  }
#endif
}

void request_shutdown(void) {
  bool expected = false;
  if (!atomic_compare_exchange_strong_explicit(
          &g_shutdown_flag, &expected, true, memory_order_acq_rel,
          memory_order_acquire)) {
    return;
  }

  pthread_mutex_lock(&g_shutdown_ctx_mutex);
  signal_app_shutdown_locked(g_app_context_for_signal_handler);
  pthread_mutex_unlock(&g_shutdown_ctx_mutex);
}

void request_forceful_shutdown(const char *context_msg, AppContext *app) {
  if (!app) {
    if (context_msg) {
      log_fatal("%s", context_msg);
    }
    request_shutdown();
    return;
  }
  int current = atomic_exchange_explicit(&app->stats.stream_state,
                                         STREAM_STATE_ERROR,
                                         memory_order_acq_rel);
  if (current != STREAM_STATE_ERROR) {
    if (context_msg) {
      log_fatal("%s", context_msg);
    }
    request_shutdown();
  }
}
