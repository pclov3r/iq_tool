/**
 * @file platform.c
 * @brief Cross-platform system helpers, terminal controls, and thread priority
 * abstraction.
 */

#include "platform.h"
#include "config/constants.h"
#include "log.h"
#include "mem_arena.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#include <pathcch.h>
#include <shlobj.h>
#include <shlwapi.h>
#include <sys/stat.h>
#else
#include <fcntl.h>
#include <libgen.h>
#include <limits.h>
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

// --- Aligned Memory Allocation ---

void *platform_aligned_alloc(size_t alignment, size_t size) {
  if (alignment == 0 || (alignment & (alignment - 1)) != 0 || size == 0) {
    return NULL;
  }
#ifdef _WIN32
  return _aligned_malloc(size, alignment);
#else
  if (alignment < sizeof(void *)) {
    alignment = sizeof(void *);
  }
  void *ptr = NULL;
  if (posix_memalign(&ptr, alignment, size) != 0) {
    return NULL;
  }
  return ptr;
#endif
}

void platform_aligned_free(void *ptr) {
  if (!ptr)
    return;
#ifdef _WIN32
  _aligned_free(ptr);
#else
  free(ptr);
#endif
}

// --- Timing & Execution Delay ---

void platform_sleep(unsigned int duration_ms) {
#ifdef _WIN32
  Sleep((DWORD)duration_ms);
#else
  struct timespec timeout;
  timeout.tv_sec = (time_t)(duration_ms / 1000U);
  timeout.tv_nsec = (long)(duration_ms % 1000U) * 1000000L;
  while (nanosleep(&timeout, &timeout) != 0 && errno == EINTR) {
  }
#endif
}

double platform_get_time(void) {
#ifdef _WIN32
  LARGE_INTEGER freq, count;
  if (QueryPerformanceFrequency(&freq) && QueryPerformanceCounter(&count)) {
    return (double)count.QuadPart / (double)freq.QuadPart;
  }
  // Fallback to a lower-resolution timer if QPC fails
  return (double)GetTickCount64() / 1000.0;
#else
  struct timespec ts;
  if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
  }
  // Fallback for systems without clock_gettime
  return (double)time(NULL);
#endif
}

uint64_t platform_get_total_memory(void) {
#ifdef _WIN32
  MEMORYSTATUSEX status;
  status.dwLength = sizeof(status);
  if (GlobalMemoryStatusEx(&status)) {
    return (uint64_t)status.ullTotalPhys;
  }
  return 0;
#elif defined(_SC_PHYS_PAGES) && defined(_SC_PAGE_SIZE)
  long pages = sysconf(_SC_PHYS_PAGES);
  long page_size = sysconf(_SC_PAGE_SIZE);
  if (pages > 0 && page_size > 0) {
    return (uint64_t)pages * (uint64_t)page_size;
  }
  return 0;
#else
  return 0;
#endif
}

void platform_sleep_us(unsigned int duration_us) {
#ifdef _WIN32
  if (duration_us == 0) {
    Sleep(0);
  } else {
    unsigned int ms = (duration_us / 1000U) + ((duration_us % 1000U) ? 1U : 0U);
    Sleep((DWORD)ms);
  }
#else
  struct timespec timeout;
  timeout.tv_sec = (time_t)(duration_us / 1000000U);
  timeout.tv_nsec = (long)(duration_us % 1000000U) * 1000L;
  while (nanosleep(&timeout, &timeout) != 0 && errno == EINTR) {
  }
#endif
}

time_t platform_timegm(struct tm *tm) {
  if (!tm)
    return (time_t)-1;
  tm->tm_isdst = 0;
#ifdef _WIN32
  return _mkgmtime(tm);
#else
  return timegm(tm);
#endif
}

struct tm *platform_gmtime_r(const time_t *timep, struct tm *result) {
  if (!timep || !result)
    return NULL;
#ifdef _WIN32
  return (gmtime_s(result, timep) == 0) ? result : NULL;
#else
  return gmtime_r(timep, result);
#endif
}

const char *platform_strerror(int errnum, char *buf, size_t buflen) {
  if (!buf || buflen == 0)
    return "";
#ifdef _WIN32
  if (strerror_s(buf, buflen, errnum) != 0) {
    snprintf(buf, buflen, "Unknown error %d", errnum);
  }
  return buf;
#elif defined(_GNU_SOURCE) && defined(__GLIBC__)
  return strerror_r(errnum, buf, buflen);
#else
  if (strerror_r(errnum, buf, buflen) != 0) {
    snprintf(buf, buflen, "Unknown error %d", errnum);
  }
  return buf;
#endif
}

// --- File Stream & Descriptor I/O ---

bool platform_set_binary_mode(FILE *stream) {
#ifdef _WIN32
  if (!stream)
    return false;
  int fd = _fileno(stream);
  if (fd == -1)
    return false;
  return _setmode(fd, _O_BINARY) != -1;
#else
  (void)stream;
  return true;
#endif
}

bool platform_set_binary_mode_fd(int fd) {
#ifdef _WIN32
  if (fd < 0)
    return false;
  return _setmode(fd, _O_BINARY) != -1;
#else
  (void)fd;
  return true;
#endif
}

bool platform_is_fd_valid(int fd) {
  if (fd < 0)
    return false;
#ifdef _WIN32
  return _get_osfhandle(fd) != -1;
#else
  return !(fcntl(fd, F_GETFD) == -1 && errno == EBADF);
#endif
}

void platform_write_stderr(const char *buffer, size_t len) {
  if (!buffer || len == 0)
    return;
#ifdef _WIN32
  HANDLE hStdErr = GetStdHandle(STD_ERROR_HANDLE);
  if (hStdErr != INVALID_HANDLE_VALUE && hStdErr != NULL) {
    size_t offset = 0;
    while (offset < len) {
      size_t remaining = len - offset;
      DWORD chunk = (remaining > (size_t)UINT32_MAX) ? UINT32_MAX
                                                     : (DWORD)remaining;
      DWORD written = 0;
      if (!WriteFile(hStdErr, buffer + offset, chunk, &written, NULL) ||
          written == 0) {
        break;
      }
      offset += (size_t)written;
    }
  }
#else
  size_t offset = 0;
  while (offset < len) {
    ssize_t written = write(STDERR_FILENO, buffer + offset, len - offset);
    if (written > 0) {
      offset += (size_t)written;
    } else if (written < 0 && errno == EINTR) {
      continue;
    } else {
      break;
    }
  }
#endif
}

#ifdef _WIN32
static UINT s_original_console_code_page = 0;

static void restore_console_code_page(void) {
  SetConsoleOutputCP(s_original_console_code_page);
}
#endif

void platform_use_utf8_console(void) {
#ifdef _WIN32
  s_original_console_code_page = GetConsoleOutputCP(); // 0 without a console
  if (s_original_console_code_page != 0 && SetConsoleOutputCP(CP_UTF8))
    atexit(restore_console_code_page);
#endif
}

// Opens a UTF-8 path (_wfopen on Windows, fopen elsewhere).
static FILE *platform_fopen(const char *path, const char *mode) {
  if (!path || !mode)
    return NULL;
#ifdef _WIN32
  wchar_t path_w[APP_MAX_PATH_BUFFER];
  wchar_t mode_w[32];
  if (MultiByteToWideChar(CP_UTF8, 0, path, -1, path_w, APP_MAX_PATH_BUFFER) <=
      0)
    return NULL;
  if (MultiByteToWideChar(CP_UTF8, 0, mode, -1, mode_w, 32) <= 0)
    return NULL;
  return _wfopen(path_w, mode_w);
#else
  return fopen(path, mode);
#endif
}

FILE *platform_file_open_read(const char *path) {
  return platform_fopen(path, "rb");
}

FILE *platform_file_open_write(const char *path) {
  return platform_fopen(path, "wb");
}

bool platform_file_seek(FILE *file, int64_t offset) {
#ifdef _WIN32
  return _fseeki64(file, offset, SEEK_SET) == 0;
#else
  return fseeko(file, (off_t)offset, SEEK_SET) == 0;
#endif
}

FILE *platform_open_tty(void) {
#ifdef _WIN32
  return fopen("CONIN$", "r");
#else
  return fopen("/dev/tty", "r");
#endif
}

int64_t platform_file_size(const char *path) {
  if (!path || *path == '\0')
    return -1;
#ifdef _WIN32
  wchar_t path_w[APP_MAX_PATH_BUFFER];
  if (MultiByteToWideChar(CP_UTF8, 0, path, -1, path_w, APP_MAX_PATH_BUFFER) <=
      0)
    return -1;
  WIN32_FILE_ATTRIBUTE_DATA fad;
  if (GetFileAttributesExW(path_w, GetFileExInfoStandard, &fad)) {
    LARGE_INTEGER size;
    size.HighPart = (LONG)fad.nFileSizeHigh;
    size.LowPart = fad.nFileSizeLow;
    return (int64_t)size.QuadPart;
  }
  return -1;
#else
  struct stat st;
  if (stat(path, &st) == 0)
    return (int64_t)st.st_size;
  return -1;
#endif
}

#ifdef _WIN32
static bool platform_win_get_resolved_attrs(const wchar_t *path_w,
                                            DWORD *out_attrs) {
  DWORD attrs = GetFileAttributesW(path_w);
  if (attrs == INVALID_FILE_ATTRIBUTES)
    return false;
  if (attrs & FILE_ATTRIBUTE_REPARSE_POINT) {
    HANDLE hFile = CreateFileW(
        path_w, 0, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, NULL,
        OPEN_EXISTING, FILE_FLAG_BACKUP_SEMANTICS, NULL);
    if (hFile == INVALID_HANDLE_VALUE)
      return false;
    BY_HANDLE_FILE_INFORMATION info;
    BOOL ok = GetFileInformationByHandle(hFile, &info);
    CloseHandle(hFile);
    if (!ok)
      return false;
    *out_attrs = info.dwFileAttributes;
    return true;
  }
  *out_attrs = attrs;
  return true;
}
#endif

bool platform_is_file(const char *path) {
  if (!path || *path == '\0')
    return false;
#ifdef _WIN32
  wchar_t path_w[APP_MAX_PATH_BUFFER];
  if (MultiByteToWideChar(CP_UTF8, 0, path, -1, path_w, APP_MAX_PATH_BUFFER) <=
      0)
    return false;
  DWORD attrs = 0;
  if (!platform_win_get_resolved_attrs(path_w, &attrs))
    return false;
  return (attrs & FILE_ATTRIBUTE_DIRECTORY) == 0;
#else
  struct stat st;
  if (stat(path, &st) != 0)
    return false;
  return S_ISREG(st.st_mode);
#endif
}

bool platform_is_directory(const char *path) {
  if (!path || *path == '\0')
    return false;
#ifdef _WIN32
  wchar_t path_w[APP_MAX_PATH_BUFFER];
  if (MultiByteToWideChar(CP_UTF8, 0, path, -1, path_w, APP_MAX_PATH_BUFFER) <=
      0)
    return false;
  DWORD attrs = 0;
  if (!platform_win_get_resolved_attrs(path_w, &attrs))
    return false;
  return (attrs & FILE_ATTRIBUTE_DIRECTORY) != 0;
#else
  struct stat st;
  if (stat(path, &st) != 0)
    return false;
  return S_ISDIR(st.st_mode);
#endif
}

const char *platform_get_basename(const char *path) {
  if (!path)
    return NULL;
  const char *last_sep = strrchr(path, '/');
#ifdef _WIN32
  const char *last_backslash = strrchr(path, '\\');
  if (last_backslash && (!last_sep || last_backslash > last_sep)) {
    last_sep = last_backslash;
  }
#endif
  return last_sep ? (last_sep + 1) : path;
}

PlatformFileStatus platform_file_verify(FILE *fp) {
  if (!fp)
    return PLATFORM_FILE_STATUS_ERROR;
#ifdef _WIN32
  int fd = _fileno(fp);
  if (fd == -1)
    return PLATFORM_FILE_STATUS_ERROR;
  HANDLE hFile = (HANDLE)_get_osfhandle(fd);
  if (hFile == INVALID_HANDLE_VALUE)
    return PLATFORM_FILE_STATUS_ERROR;
  BY_HANDLE_FILE_INFORMATION info;
  if (!GetFileInformationByHandle(hFile, &info))
    return PLATFORM_FILE_STATUS_ERROR;
  if (info.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)
    return PLATFORM_FILE_IS_DIRECTORY;
  return PLATFORM_FILE_OK;
#else
  int fd = fileno(fp);
  if (fd == -1)
    return PLATFORM_FILE_STATUS_ERROR;
  struct stat st;
  if (fstat(fd, &st) != 0)
    return PLATFORM_FILE_STATUS_ERROR;
  if (S_ISDIR(st.st_mode))
    return PLATFORM_FILE_IS_DIRECTORY;
  return PLATFORM_FILE_OK;
#endif
}

// --- Thread Naming & Priority Abstraction ---

void platform_set_thread_name(const char *name) {
  if (!name || name[0] == '\0') {
    return;
  }
#ifdef _WIN32
  typedef HRESULT(WINAPI * PFN_SetThreadDescription)(HANDLE, PCWSTR);
  HMODULE hKernel = GetModuleHandleA("KernelBase.dll");
  if (!hKernel) {
    hKernel = GetModuleHandleA("kernel32.dll");
  }
  if (hKernel) {
    PFN_SetThreadDescription pfnSetThreadDescription =
        (PFN_SetThreadDescription)(uintptr_t)GetProcAddress(
            hKernel, "SetThreadDescription");
    if (pfnSetThreadDescription) {
      wchar_t wname[64];
      wname[0] = L'\0';
      MultiByteToWideChar(CP_UTF8, 0, name, -1, wname, 64);
      wname[63] = L'\0';
      pfnSetThreadDescription(GetCurrentThread(), wname);
    }
  }
#elif defined(__APPLE__)
  pthread_setname_np(name);
#elif defined(HAVE_PTHREAD_SETNAME_NP) && defined(__linux__)
  char buf[16];
  strncpy(buf, name, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  pthread_setname_np(pthread_self(), buf);
#else
  (void)name;
#endif
}

void platform_set_thread_priority(ThreadPriority priority,
                                  const char *thread_name) {
  bool has_name = (thread_name && thread_name[0] != '\0');
#ifdef _WIN32
  // --- Windows Implementation ---
  int win_prio = THREAD_PRIORITY_NORMAL;
  const char *prio_desc = "Normal";

  switch (priority) {
  case PRIORITY_REALTIME:
    win_prio = THREAD_PRIORITY_TIME_CRITICAL;
    prio_desc = "Time Critical";
    break;
  case PRIORITY_HIGHEST:
    win_prio = THREAD_PRIORITY_HIGHEST;
    prio_desc = "Highest";
    break;
  case PRIORITY_HIGH:
    win_prio = THREAD_PRIORITY_ABOVE_NORMAL;
    prio_desc = "Above Normal";
    break;
  default:
    break;
  }

  if (!SetThreadPriority(GetCurrentThread(), win_prio)) {
    if (has_name) {
      log_warn("Failed to set '%s' thread scheduling priority to %s.",
               thread_name, prio_desc);
    } else {
      log_warn("Failed to set thread scheduling priority to %s.", prio_desc);
    }
  }
#else
  // --- Linux / POSIX Implementation ---
  int policy = SCHED_OTHER;
  struct sched_param param;
  memset(&param, 0, sizeof(param));
  int nice_val = 0;
  const char *prio_desc = "Normal";

  switch (priority) {
  case PRIORITY_REALTIME:
    policy = SCHED_FIFO;
    param.sched_priority = 50;
    nice_val = -15;
    prio_desc = "Realtime (FIFO)";
    break;

  case PRIORITY_HIGHEST:
    policy = SCHED_FIFO;
    param.sched_priority = 20;
    nice_val = -10;
    prio_desc = "Highest (FIFO)";
    break;

  case PRIORITY_HIGH:
    policy = SCHED_FIFO;
    param.sched_priority = 10;
    nice_val = -5;
    prio_desc = "High (FIFO)";
    break;

  default:
    return;
  }

  // 1. Attempt FIFO Scheduling
  int fifo_err = pthread_setschedparam(pthread_self(), policy, &param);
  if (fifo_err == 0) {
    if (has_name) {
      log_debug("Set '%s' thread scheduling priority to %s.", thread_name,
                prio_desc);
    } else {
      log_debug("Set thread scheduling priority to %s.", prio_desc);
    }
    return;
  }

  // 2. Attempt Nice fallback
  bool nice_ok = false;
#if defined(__linux__) && defined(SYS_gettid)
  pid_t tid = (pid_t)syscall(SYS_gettid);
  nice_ok = (setpriority(PRIO_PROCESS, (id_t)tid, nice_val) == 0);
#elif defined(__FreeBSD__)
  nice_ok = (setpriority(PRIO_PROCESS, (id_t)pthread_getthreadid_np(),
                         nice_val) == 0);
#else
  // Note: macOS PRIO_DARWIN_THREAD only accepts 0 or PRIO_DARWIN_BG (not
  // negative nice values), so nice elevation is not supported on Darwin.
#endif

  if (nice_ok) {
    if (has_name) {
      log_debug("Set '%s' thread scheduling priority via nice fallback "
                "(nice=%d; %s unavailable).",
                thread_name, nice_val, prio_desc);
    } else {
      log_debug("Set thread scheduling priority via nice fallback "
                "(nice=%d; %s unavailable).",
                nice_val, prio_desc);
    }
    return;
  }

  // 3. Both failed - print a single, clean warning
  char err_buf[128];
  const char *err_msg = platform_strerror(fifo_err, err_buf, sizeof(err_buf));

  if (has_name) {
    log_warn("Failed to elevate '%s' thread scheduling priority to %s: %s",
             thread_name, prio_desc, err_msg);
  } else {
    log_warn("Failed to elevate thread scheduling priority to %s: %s",
             prio_desc, err_msg);
  }
#endif
}

// --- Windows Platform Helpers ---

#ifdef _WIN32

void print_win_error(const char *context, DWORD error_code) {
  LPWSTR messageBuffer = NULL;
  size_t size = FormatMessageW(
      FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM |
          FORMAT_MESSAGE_IGNORE_INSERTS,
      NULL, error_code, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT),
      (LPWSTR)&messageBuffer, 0, NULL);
  if (size > 0) {
    log_error("%s failed. Code: %lu, Message: %ls", context, error_code,
              messageBuffer);
    LocalFree(messageBuffer);
  } else {
    log_error("%s failed. Code: %lu (Could not retrieve error message)",
              context, error_code);
  }
}

static bool get_absolute_path_windows(const char *path_arg_mbcs,
                                      wchar_t *out_path_w,
                                      size_t out_path_w_size,
                                      char *out_path_utf8,
                                      size_t out_path_utf8_size) {
  if (!path_arg_mbcs || !out_path_w || !out_path_utf8)
    return false;

  wchar_t path_arg_w[APP_MAX_PATH_BUFFER];
  wchar_t path_to_canonicalize_w[APP_MAX_PATH_BUFFER];

  int required_length_w =
      MultiByteToWideChar(CP_ACP, 0, path_arg_mbcs, -1, NULL, 0);
  if (required_length_w <= 0 ||
      (size_t)required_length_w > APP_MAX_PATH_BUFFER) {
    print_win_error("MultiByteToWideChar (get size)", GetLastError());
    return false;
  }
  if (MultiByteToWideChar(CP_ACP, 0, path_arg_mbcs, -1, path_arg_w,
                          required_length_w) == 0) {
    print_win_error("MultiByteToWideChar (convert)", GetLastError());
    return false;
  }

  if (PathIsRelativeW(path_arg_w)) {
    wchar_t cwd_w[APP_MAX_PATH_BUFFER];
    DWORD cwd_length = GetCurrentDirectoryW(APP_MAX_PATH_BUFFER, cwd_w);
    if (cwd_length == 0 || cwd_length >= APP_MAX_PATH_BUFFER) {
      print_win_error("GetCurrentDirectoryW", GetLastError());
      return false;
    }
    HRESULT hr = PathCchCombineEx(path_to_canonicalize_w, APP_MAX_PATH_BUFFER,
                                  cwd_w, path_arg_w, PATHCCH_ALLOW_LONG_PATHS);
    if (FAILED(hr)) {
      log_error("PathCchCombineEx failed to combine paths.");
      return false;
    }
  } else {
    wcsncpy(path_to_canonicalize_w, path_arg_w, APP_MAX_PATH_BUFFER - 1);
    path_to_canonicalize_w[APP_MAX_PATH_BUFFER - 1] = L'\0';
  }

  required_length_w = GetFullPathNameW(path_to_canonicalize_w, 0, NULL, NULL);
  if (required_length_w == 0 || (size_t)required_length_w > out_path_w_size) {
    print_win_error("GetFullPathNameW (get size)", GetLastError());
    return false;
  }
  if (GetFullPathNameW(path_to_canonicalize_w, required_length_w, out_path_w,
                       NULL) == 0) {
    print_win_error("GetFullPathNameW (get path)", GetLastError());
    return false;
  }

  int required_length_utf8 =
      WideCharToMultiByte(CP_UTF8, 0, out_path_w, -1, NULL, 0, NULL, NULL);
  if (required_length_utf8 <= 0 ||
      (size_t)required_length_utf8 > out_path_utf8_size) {
    print_win_error("WideCharToMultiByte (get size)", GetLastError());
    return false;
  }
  if (WideCharToMultiByte(CP_UTF8, 0, out_path_w, -1, out_path_utf8,
                          required_length_utf8, NULL, NULL) == 0) {
    print_win_error("WideCharToMultiByte (convert)", GetLastError());
    return false;
  }

  return true;
}

bool platform_get_executable_dir(char *buffer, size_t buffer_size) {
  wchar_t w_path[APP_MAX_PATH_BUFFER];
  DWORD length = GetModuleFileNameW(NULL, w_path, APP_MAX_PATH_BUFFER);
  if (length == 0 || length >= APP_MAX_PATH_BUFFER) {
    log_error("GetModuleFileNameW failed or buffer too small.");
    return false;
  }
  wchar_t *last_slash = wcsrchr(w_path, L'\\');
  if (last_slash) {
    if (last_slash == w_path ||
        (last_slash == w_path + 2 && w_path[1] == L':')) {
      last_slash[1] = L'\0';
    } else {
      *last_slash = L'\0';
    }
  } else {
    wcsncpy(w_path, L".", APP_MAX_PATH_BUFFER);
    w_path[APP_MAX_PATH_BUFFER - 1] = L'\0';
  }
  if (WideCharToMultiByte(CP_UTF8, 0, w_path, -1, buffer, (int)buffer_size,
                          NULL, NULL) == 0) {
    log_error(
        "Failed to convert wide char path to UTF-8 for executable directory.");
    return false;
  }
  return true;
}

#else // !_WIN32

bool platform_get_executable_dir(char *buffer, size_t buffer_size) {
  if (!buffer || buffer_size < 2)
    return false;

  ssize_t len = readlink("/proc/self/exe", buffer, buffer_size - 1);
  if (len == (ssize_t)(buffer_size - 1)) {
    log_error("Executable path exceeds buffer size.");
    return false;
  }
  if (len > 0) {
    buffer[len] = '\0';
    char *last_slash = strrchr(buffer, '/');
    if (last_slash) {
      if (last_slash == buffer) {
        buffer[1] = '\0';
      } else {
        *last_slash = '\0';
      }
      return true;
    }
  }

  snprintf(buffer, buffer_size, ".");
  return true;
}

#endif // _WIN32

#ifdef _WIN32
char *platform_resolve_input_path(const char *path, struct MemoryArena *arena) {
  if (!path || !arena)
    return NULL;

  wchar_t path_w[APP_MAX_PATH_BUFFER];
  char utf8_path[APP_MAX_PATH_BUFFER];
  if (!get_absolute_path_windows(path, path_w, APP_MAX_PATH_BUFFER, utf8_path,
                                 APP_MAX_PATH_BUFFER))
    return NULL;

  if (!platform_is_file(utf8_path)) {
    log_error("Input file not found or path is invalid: %s", path);
    return NULL;
  }

  return mem_arena_strdup(arena, utf8_path);
}

char *platform_resolve_output_path(const char *path,
                                   struct MemoryArena *arena) {
  if (!path || path[0] == '\0' || !arena)
    return NULL;

  size_t path_len = strlen(path);
  if (path[path_len - 1] == '/' || path[path_len - 1] == '\\') {
    log_error("Output path cannot be a directory: %s", path);
    return NULL;
  }

  const char *base = platform_get_basename(path);
  if (!base || base[0] == '\0' || strcmp(base, ".") == 0 ||
      strcmp(base, "..") == 0) {
    log_error("Output path must specify a filename: %s", path);
    return NULL;
  }

  wchar_t path_w[APP_MAX_PATH_BUFFER];
  char utf8_path[APP_MAX_PATH_BUFFER];
  if (!get_absolute_path_windows(path, path_w, APP_MAX_PATH_BUFFER, utf8_path,
                                 APP_MAX_PATH_BUFFER))
    return NULL;

  wchar_t parent_dir_w[APP_MAX_PATH_BUFFER];
  wcsncpy(parent_dir_w, path_w, APP_MAX_PATH_BUFFER - 1);
  parent_dir_w[APP_MAX_PATH_BUFFER - 1] = L'\0';
  if (SUCCEEDED(PathCchRemoveFileSpec(parent_dir_w, APP_MAX_PATH_BUFFER)) &&
      parent_dir_w[0] != L'\0') {
    char parent_dir_utf8[APP_MAX_PATH_BUFFER];
    if (WideCharToMultiByte(CP_UTF8, 0, parent_dir_w, -1, parent_dir_utf8,
                            APP_MAX_PATH_BUFFER, NULL, NULL) <= 0 ||
        !platform_is_directory(parent_dir_utf8)) {
      log_error("Output directory does not exist or path is invalid: %s", path);
      return NULL;
    }
  }

  return mem_arena_strdup(arena, utf8_path);
}
#else
char *platform_resolve_input_path(const char *path, struct MemoryArena *arena) {
  if (!path || !arena)
    return NULL;

  char resolved_input_path[PATH_MAX];
  if (realpath(path, resolved_input_path) == NULL) {
    char err_buf[128];
    const char *err_msg = platform_strerror(errno, err_buf, sizeof(err_buf));
    log_error("Input file not found or path is invalid: %s (%s)", path,
              err_msg);
    return NULL;
  }
  return mem_arena_strdup(arena, resolved_input_path);
}

char *platform_resolve_output_path(const char *path,
                                   struct MemoryArena *arena) {
  if (!path || path[0] == '\0' || !arena)
    return NULL;

  size_t path_len = strlen(path);
  if (path[path_len - 1] == '/') {
    log_error("Output path cannot be a directory: %s", path);
    return NULL;
  }

  const char *base = platform_get_basename(path);
  if (!base || base[0] == '\0' || strcmp(base, ".") == 0 ||
      strcmp(base, "..") == 0) {
    log_error("Output path must specify a filename: %s", path);
    return NULL;
  }

  char *path_copy_for_dirname = mem_arena_strdup(arena, path);
  if (!path_copy_for_dirname)
    return NULL;
  char *dir = dirname(path_copy_for_dirname);
  char resolved_dir_path[PATH_MAX];
  if (realpath(dir, resolved_dir_path) == NULL) {
    char err_buf[128];
    const char *err_msg = platform_strerror(errno, err_buf, sizeof(err_buf));
    log_error("Output directory does not exist or path is invalid: %s (%s)",
              dir, err_msg);
    return NULL;
  }
  bool dir_is_root = (strcmp(resolved_dir_path, "/") == 0);
  size_t final_length =
      (dir_is_root ? 1 : strlen(resolved_dir_path) + 1) + strlen(base) + 1;
  char *resolved = (char *)mem_arena_alloc(arena, final_length, false);
  if (!resolved)
    return NULL;
  if (dir_is_root) {
    snprintf(resolved, final_length, "/%s", base);
  } else {
    snprintf(resolved, final_length, "%s/%s", resolved_dir_path, base);
  }
  return resolved;
}
#endif

// --- Dynamic Library Loading (Windows only: SDK DLLs are bound at runtime) ---

#ifdef _WIN32
static void *platform_dll_load(const char *dll_path) {
  if (!dll_path || dll_path[0] == '\0')
    return NULL;
  wchar_t dll_path_w[APP_MAX_PATH_BUFFER];
  if (MultiByteToWideChar(CP_UTF8, 0, dll_path, -1, dll_path_w,
                          APP_MAX_PATH_BUFFER) <= 0) {
    print_win_error("MultiByteToWideChar", GetLastError());
    return NULL;
  }
  HMODULE handle = LoadLibraryW(dll_path_w);
  if (!handle) {
    print_win_error("LoadLibraryW", GetLastError());
  }
  return (void *)handle;
}

static void *platform_dll_load_w(const wchar_t *dll_path) {
  HMODULE handle = LoadLibraryW(dll_path);
  if (!handle) {
    print_win_error("LoadLibraryW", GetLastError());
  }
  return (void *)handle;
}

static void *platform_dll_get_symbol(void *handle, const char *symbol_name) {
  if (!handle)
    return NULL;
  /* Cast through size_t to silence ISO C -Wpedantic warnings about converting
   * function pointers to object pointers */
  return (void *)(size_t)GetProcAddress((HMODULE)handle, symbol_name);
}

void platform_dll_unload(void *handle) {
  if (handle)
    FreeLibrary((HMODULE)handle);
}
#endif

#ifdef _WIN32
static bool platform_win_bind_symbols_internal(void *handle,
                                               const char *dll_desc,
                                               const WinDllSymbol symbols[],
                                               size_t count) {
  for (size_t i = 0; i < count; i++) {
    void *proc = platform_dll_get_symbol(handle, symbols[i].name);
    if (!proc || !symbols[i].fn) {
      log_fatal("Failed to load DLL function '%s' from %s",
                symbols[i].name ? symbols[i].name : "(null)", dll_desc);
      void *null_fn = NULL;
      for (size_t j = 0; j < i; j++) {
        if (symbols[j].fn) {
          memcpy(symbols[j].fn, &null_fn, sizeof(void *));
        }
      }
      platform_dll_unload(handle);
      return false;
    }
    memcpy(symbols[i].fn, &proc, sizeof(void *));
  }
  return true;
}

void *platform_win_load_dll(const char *dll_name, const WinDllSymbol symbols[],
                            size_t count) {
  if (!dll_name || !symbols || count == 0)
    return NULL;

  void *handle = platform_dll_load(dll_name);
  if (!handle) {
    return NULL;
  }

  if (!platform_win_bind_symbols_internal(handle, dll_name, symbols, count)) {
    return NULL;
  }

  log_debug("Successfully loaded '%s' and bound %zu symbols.", dll_name, count);
  return handle;
}

void *platform_win_load_dll_wide(const wchar_t *dll_path_wide,
                                 const WinDllSymbol symbols[], size_t count) {
  if (!dll_path_wide || !symbols || count == 0)
    return NULL;

  void *handle = platform_dll_load_w(dll_path_wide);
  if (!handle) {
    return NULL;
  }

  char desc[256];
  snprintf(desc, sizeof(desc), "%ls", dll_path_wide);
  if (!platform_win_bind_symbols_internal(handle, desc, symbols, count)) {
    return NULL;
  }

  log_debug("Successfully loaded '%ls' and bound %zu symbols.", dll_path_wide,
            count);
  return handle;
}
#endif

// --- Configuration & Search Paths ---

size_t platform_get_config_search_paths(const char **paths, size_t max_paths,
                                        struct MemoryArena *arena) {
  if (!paths || max_paths == 0)
    return 0;

  size_t count = 0;

#ifdef _WIN32
  char exe_dir[APP_MAX_PATH_BUFFER];
  if (platform_get_executable_dir(exe_dir, sizeof(exe_dir))) {
    char *exe_dir_copy = mem_arena_strdup(arena, exe_dir);
    if (exe_dir_copy) {
      if (count < max_paths)
        paths[count++] = exe_dir_copy;
    }
  }

  wchar_t *appdata_path_w = NULL;
  if (SHGetKnownFolderPath(&FOLDERID_RoamingAppData, 0, NULL,
                           &appdata_path_w) == S_OK) {
    wchar_t full_appdata_path_w[APP_MAX_PATH_BUFFER];
    HRESULT hr = PathCchCombineEx(full_appdata_path_w, APP_MAX_PATH_BUFFER,
                                  appdata_path_w, L"" APP_NAME,
                                  PATHCCH_ALLOW_LONG_PATHS);
    CoTaskMemFree(appdata_path_w);

    if (SUCCEEDED(hr)) {
      char *appdata_path_utf8 =
          arena ? (char *)mem_arena_alloc(arena, APP_MAX_PATH_BUFFER, false)
                : NULL;
      if (appdata_path_utf8) {
        if (WideCharToMultiByte(CP_UTF8, 0, full_appdata_path_w, -1,
                                appdata_path_utf8, APP_MAX_PATH_BUFFER, NULL,
                                NULL) > 0) {
          if (count < max_paths)
            paths[count++] = appdata_path_utf8;
        }
      }
    }
  }

  wchar_t *programdata_path_w = NULL;
  if (SHGetKnownFolderPath(&FOLDERID_ProgramData, 0, NULL,
                           &programdata_path_w) == S_OK) {
    wchar_t full_programdata_path_w[APP_MAX_PATH_BUFFER];
    HRESULT hr = PathCchCombineEx(full_programdata_path_w, APP_MAX_PATH_BUFFER,
                                  programdata_path_w, L"" APP_NAME,
                                  PATHCCH_ALLOW_LONG_PATHS);
    CoTaskMemFree(programdata_path_w);

    if (SUCCEEDED(hr)) {
      char *programdata_path_utf8 =
          arena ? (char *)mem_arena_alloc(arena, APP_MAX_PATH_BUFFER, false)
                : NULL;
      if (programdata_path_utf8) {
        if (WideCharToMultiByte(CP_UTF8, 0, full_programdata_path_w, -1,
                                programdata_path_utf8, APP_MAX_PATH_BUFFER,
                                NULL, NULL) > 0) {
          if (count < max_paths)
            paths[count++] = programdata_path_utf8;
        }
      }
    }
  }
#else // POSIX
  if (count < max_paths)
    paths[count++] = ".";

  const char *xdg_config_home = getenv("XDG_CONFIG_HOME");
  char *xdg_path =
      arena ? (char *)mem_arena_alloc(arena, APP_MAX_PATH_BUFFER, false) : NULL;
  if (xdg_path) {
    bool xdg_path_set = false;
    if (xdg_config_home && xdg_config_home[0] != '\0') {
      snprintf(xdg_path, APP_MAX_PATH_BUFFER, "%s/%s", xdg_config_home,
               APP_NAME);
      xdg_path_set = true;
    } else {
      const char *home_dir = getenv("HOME");
      if (home_dir) {
        snprintf(xdg_path, APP_MAX_PATH_BUFFER, "%s/.config/%s", home_dir,
                 APP_NAME);
        xdg_path_set = true;
      }
    }
    if (xdg_path_set && count < max_paths) {
      paths[count++] = xdg_path;
    }
  }

  if (count < max_paths)
    paths[count++] = "/etc/" APP_NAME;
  if (count < max_paths)
    paths[count++] = "/usr/local/etc/" APP_NAME;
#endif

  return count;
}

// --- CPU Feature Diagnostics ---

#if (defined(__GNUC__) || defined(__clang__)) &&                               \
    (defined(__x86_64__) || defined(__i386__))
__attribute__((noinline, target("no-avx,no-avx2,no-fma")))
#endif
void platform_check_cpu_features(void) {
#if (defined(__GNUC__) || defined(__clang__)) &&                               \
    (defined(__x86_64__) || defined(__i386__))
  __builtin_cpu_init();

// 1. If this is an AVX2 build, directly check if the hardware supports it
#if defined(__AVX2__)
  if (!__builtin_cpu_supports("avx2")) {
    if (__builtin_cpu_supports("avx")) {
#ifdef _WIN32
      log_fatal("This binary uses AVX2 instructions, but your processor "
                "only supports AVX. Please download the AVX release build.");
#else
      log_fatal(
          "This binary uses AVX2 instructions, but your processor only "
          "supports AVX. Please recompile the software using the default "
          "Release "
          "build option without passing any custom CPU optimization flags.");
#endif
    } else {
#ifdef _WIN32
      log_fatal("This build of the application uses AVX2 instructions, which "
                "your processor does not support. Please rebuild the software "
                "yourself without AVX optimizations to run on this machine.");
#else
      log_fatal(
          "This build of the application uses AVX2 instructions, which "
          "your processor does not support. Please recompile the software "
          "using the default Release build option without passing any custom "
          "CPU optimization flags.");
#endif
    }
    exit(EXIT_FAILURE);
  }

// 2. If this is a standard AVX build, directly check hardware and warn if they
// could upgrade
#elif defined(__AVX__)
  if (!__builtin_cpu_supports("avx")) {
#ifdef _WIN32
    log_fatal(
        "This build of the application uses AVX instructions, which "
        "your processor does not support. Please rebuild the software yourself "
        "without AVX optimizations to run on this machine.");
#else
    log_fatal("This build of the application uses AVX instructions, "
              "which your processor does not support. Please recompile the "
              "software using the default Release build option without passing "
              "any custom CPU optimization flags.");
#endif
    exit(EXIT_FAILURE);
  }
  if (__builtin_cpu_supports("avx2")) {
#ifdef _WIN32
    log_warn("Your processor supports AVX2 instructions, but you are "
             "using the AVX build. Download the AVX2 release build for better "
             "performance.");
#else
    log_warn("Your processor supports AVX2 instructions, but this "
             "binary is only using AVX instructions. Consider recompiling the "
             "software using the default Release build option without passing "
             "any custom CPU optimization flags for better performance.");
#endif
  }

// 3. If someone compiled a BASELINE build (No AVX at all)
#else
  if (__builtin_cpu_supports("avx2")) {
#ifdef _WIN32
    log_warn("Your processor supports AVX2 instructions, but this "
             "binary is not using any AVX optimizations. Download the AVX2 "
             "release build for better performance.");
#else
    log_warn(
        "Your processor supports AVX2 instructions, but this binary is "
        "not using any AVX optimizations. Consider recompiling the software "
        "using the default Release build option without passing any custom CPU "
        "optimization flags for better performance.");
#endif
  } else if (__builtin_cpu_supports("avx")) {
#ifdef _WIN32
    log_warn("Your processor supports AVX instructions, but this "
             "binary is not using any AVX optimizations. Download the AVX "
             "release build for better performance.");
#else
    log_warn(
        "Your processor supports AVX instructions, but this binary is "
        "not using any AVX optimizations. Consider recompiling the software "
        "using the default Release build option without passing any custom CPU "
        "optimization flags for better performance.");
#endif
  }
#endif

  // ARM Architecture Diagnostics (NEON)
#elif (defined(__GNUC__) || defined(__clang__)) && defined(__aarch64__) &&     \
    !defined(__ARM_NEON)
#ifdef _WIN32
  log_warn("Your processor supports NEON instructions, but this binary is not "
           "using any NEON optimizations. Download the native ARM NEON "
           "release build for better performance.");
#else
  log_warn("Your processor supports NEON instructions, but this binary is not "
           "using any NEON optimizations. Consider recompiling the software "
           "using the default Release build option without passing any custom "
           "CPU optimization flags for better performance.");
#endif
#endif
}
