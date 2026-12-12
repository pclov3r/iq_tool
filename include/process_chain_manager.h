/**
 * @file process_chain_manager.h
 * @brief Defines the public interface for running the application's DSP
 * process_chain.
 *
 * This module is the central orchestrator for the application's concurrent
 * processing. It encapsulates the entire lifecycle of creating, running, and
 * destroying the process_chain's internal components and threads.
 */

#ifndef PROCESS_CHAIN_MANAGER_H_
#define PROCESS_CHAIN_MANAGER_H_

#include <stdbool.h>

struct AppConfig;
struct AppContext;

/**
 * @brief Resolves the final process_chain configuration (output rate/format)
 * into config and allocates the process_chain buffers.
 * Must be called before initializing the output module.
 */
bool process_chain_setup_buffers(struct AppConfig *config,
                                 struct AppContext *app);

bool process_chain_init_dsp_modules(struct AppContext *app);
bool process_chain_execute(struct AppContext *app);
void process_chain_close_dsp_modules(struct AppContext *app);
void process_chain_teardown_buffers(struct AppContext *app);

#include "utilities.h" // For SummaryInfo
void process_chain_get_summary_info(const struct AppContext *app,
                                    SummaryInfo *info);

#endif // PROCESS_CHAIN_MANAGER_H_
