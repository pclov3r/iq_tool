/**
 * @file signal_handler.h
 * @brief Defines the interface for handling process signals (e.g., Ctrl+C)
 * gracefully.
 *
 * This module provides a platform-independent way to catch signals like SIGINT
 * and SIGTERM. When a signal is caught, it initiates a graceful shutdown of the
 * application by setting a global flag and signaling all blocking components
 * (queues, buffers) to wake up and terminate.
 */

#ifndef SIGNAL_HANDLER_H_
#define SIGNAL_HANDLER_H_

#include "app_context.h" // Provides the full definition for AppContext
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>

// Held while a thread writes to the console. Defined and initialized in main.c.
extern pthread_mutex_t g_console_mutex;
extern atomic_bool g_console_mutex_initialized;

// --- Function Declarations ---

/**
 * @brief Sets up the application's signal handlers.
 *
 * This is platform-aware and will use the correct mechanism for the OS
 * (SetConsoleCtrlHandler on Windows, sigwait in a dedicated thread on POSIX).
 *
 * @param app A pointer to the main AppContext struct, which is needed
 *            by the handler to perform shutdown actions on queues and buffers.
 * @return true on success, false if signal initialization failed.
 */
bool setup_signal_handlers(AppContext *app);

/**
 * @brief Checks if a shutdown has been requested via a signal.
 *
 * This function provides a thread-safe way to check the global shutdown flag.
 *
 * @return true if a shutdown signal has been received, false otherwise.
 */
bool is_shutdown_requested(void);

/**
 * @brief Resets the internal shutdown flag to its initial state.
 */
void reset_shutdown_flag(void);

/**
 * @brief Programmatically requests a graceful shutdown.
 *
 * This function sets the internal shutdown flag and signals all queues and
 * buffers, mimicking the behavior of a Ctrl+C event. It is thread-safe and
 * can be called from any thread to terminate the application.
 */
void request_shutdown(void);

/**
 * @brief Publishes a fully initialized AppContext to the signal handler.
 *
 * If shutdown was already requested before publication, the context's queues,
 * ring buffers, and events are signaled immediately.
 */
void signal_handler_set_context(AppContext *app);

/**
 * @brief Clears the AppContext pointer held by the signal handler and waits
 * for any in-flight request_shutdown() to finish accessing it.
 */
void signal_handler_clear_context(void);

/**
 * @brief Stops and joins the signal handler thread (POSIX) or unregisters the
 * console control handler (Windows). Must be called before destroying
 * g_console_mutex.
 */
void signal_handler_teardown(void);

/**
 * @brief Handles a fatal error that occurs within any processing thread.
 *
 * This is the central, thread-safe function for reporting a fatal error.
 * It ensures the error is logged exactly once, a global error flag is set,
 * and a graceful shutdown is initiated via request_shutdown().
 *
 * @param context_msg A descriptive error message string.
 * @param app A pointer to the main AppContext struct.
 */
void request_forceful_shutdown(const char *context_msg, AppContext *app);

#endif // SIGNAL_HANDLER_H_
