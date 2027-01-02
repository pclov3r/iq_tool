/**
 * @file keyboard_handler.c
 * @brief Implements interactive, non-blocking keyboard input handling.
 */

#include "keyboard_handler.h"
#include "app_context.h"
#include "log.h"
#include "module.h"
#include "platform.h"
#include "process_chain_io.h"
#include "signal_handler.h"
#include "thread_manager.h"
#include "wait_event.h"
#include <errno.h>
#include <signal.h>
#include <stdio.h>

#ifdef _WIN32
#include <conio.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif

/**
 * @brief Background thread that polls the terminal for keystrokes.
 *
 * @param arg Pointer to the AppContext.
 * @return NULL
 */
static void *keyboard_listener_thread(void *arg) {
  AppContext *app = (AppContext *)arg;
  if (!app || !app->process_chain.shutdown_event)
    return NULL;
  ModuleContext context = {.config = app->config, .app = app};

#ifndef _WIN32
  // Block background terminal signals only on this thread so headless/background
  // invocations do not stop the process or mutate process-wide dispositions.
  sigset_t tty_mask;
  sigemptyset(&tty_mask);
  sigaddset(&tty_mask, SIGTTOU);
  sigaddset(&tty_mask, SIGTTIN);
  (void)pthread_sigmask(SIG_BLOCK, &tty_mask, NULL);

  // Open the controlling terminal directly (bypasses stdin redirection)
  int tty_fd = open("/dev/tty", O_RDONLY | O_NONBLOCK);
  if (tty_fd < 0) {
    char err_buf[128];
    log_warn(
        "Could not open /dev/tty (%s). Interactive keyboard controls disabled.",
        platform_strerror(errno, err_buf, sizeof(err_buf)));
    return NULL;
  }

  // Set terminal to non-blocking raw mode
  struct termios old_term, new_term;
  if (tcgetattr(tty_fd, &old_term) != 0) {
    char err_buf[128];
    log_warn("Failed to read /dev/tty attributes (%s). Interactive keyboard "
             "controls disabled.",
             platform_strerror(errno, err_buf, sizeof(err_buf)));
    close(tty_fd);
    return NULL;
  }
  new_term = old_term;
  new_term.c_lflag &= ~(ICANON | ECHO); // Disable buffering and echo
  // Leave the terminal alone in the background, where no keys arrive, and if a
  // program in the same pipe has changed it already and so will restore it
  bool in_foreground = (tcgetpgrp(tty_fd) == getpgrp());
  bool already_changed = (new_term.c_lflag == old_term.c_lflag);
  bool term_modified = in_foreground && !already_changed &&
                       (tcsetattr(tty_fd, TCSANOW, &new_term) == 0);
#endif

#ifndef _WIN32
  // ANSI escape sequences (ESC '[' or ESC 'O', then a final byte 0x40-0x7E)
  // are dropped so keys like Home (ESC [ H) don't reach modules as letters.
  enum { KEY_NORMAL, KEY_AFTER_ESC, KEY_IN_SEQUENCE } escape_state = KEY_NORMAL;
#endif

  if (process_chain_can_seek(app))
    log_info("Press + or - to jump %d seconds forward or back.",
             SEEK_STEP_SECONDS);

  while (!is_shutdown_requested()) {
    int key = -1;

#ifdef _WIN32
    // On Windows, _kbhit() already bypasses stdin and reads the console buffer
    // directly
    if (_kbhit()) {
      key = _getch();
      // Arrow and function keys arrive as 0x00/0xE0 plus a scan code; drop
      // both so the scan code isn't taken for a letter (Up arrow is 'H').
      if (key == 0x00 || key == 0xE0) {
        (void)_getch();
        key = -1;
      }
    }
#else
    unsigned char c;
    if (read(tty_fd, &c, 1) == 1) {
      if (escape_state == KEY_IN_SEQUENCE) {
        if (c >= 0x40 && c <= 0x7E)
          escape_state = KEY_NORMAL;
      } else if (escape_state == KEY_AFTER_ESC && (c == '[' || c == 'O')) {
        escape_state = KEY_IN_SEQUENCE;
      } else if (c == 0x1B) {
        escape_state = KEY_AFTER_ESC;
      } else {
        escape_state = KEY_NORMAL;
        key = c;
      }
    }
#endif

    if (key > 0 && key != EOF) {
      log_debug("Keyboard command received: '%c' (0x%02X)", key, key);
      if (process_chain_can_seek(app)) {
        // = and _ sit on the same keys as + and -
        if (key == '+' || key == '=')
          process_chain_request_seek(app, SEEK_FORWARD);
        else if (key == '-' || key == '_')
          process_chain_request_seek(app, SEEK_BACKWARD);
      }
      // Broadcast keystroke to active modules
      if (app->module.output_api && app->module.output_api->on_keypress) {
        app->module.output_api->on_keypress(&context, key);
      }
    }

    if (wait_event_wait_timeout(app->process_chain.shutdown_event, 50) !=
        WAIT_EVENT_RESULT_TIMEOUT) {
      break;
    }
  }

#ifndef _WIN32
  // Restore terminal to normal mode only if we modified it, then close fd
  if (term_modified) {
    (void)tcsetattr(tty_fd, TCSANOW, &old_term);
  }
  close(tty_fd);
#endif

  return NULL;
}

void setup_keyboard_handler(AppContext *app) {
  if (!app)
    return;
  bool wants_keyboard =
      process_chain_can_seek(app) ||
      (app->module.output_api && app->module.output_api->on_keypress);

  if (!wants_keyboard) {
    return; // Don't steal terminal focus or trigger SIGTTOU if no modules care
  }

  thread_manager_spawn(&app->thread_manager, "keyboard", PRIORITY_NORMAL,
                       keyboard_listener_thread, app);
}
