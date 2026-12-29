#=======================================================================
# Project setup
#=======================================================================
cmake_minimum_required(VERSION 3.10)

# Canonicalize the CMAKE_BUILD_TYPE string so case-insensitivity is standard
if(CMAKE_BUILD_TYPE)
    string(TOUPPER "${CMAKE_BUILD_TYPE}" UPPER_BUILD_TYPE)
    if(UPPER_BUILD_TYPE STREQUAL "DEBUG")
        set(CMAKE_BUILD_TYPE "Debug" CACHE STRING "Choose the build type" FORCE)
    elseif(UPPER_BUILD_TYPE STREQUAL "RELEASE")
        set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the build type" FORCE)
    elseif(UPPER_BUILD_TYPE STREQUAL "DEBUGTSAN")
        set(CMAKE_BUILD_TYPE "DebugTSan" CACHE STRING "Choose the build type" FORCE)
    elseif(UPPER_BUILD_TYPE STREQUAL "DEBUGMSAN")
        set(CMAKE_BUILD_TYPE "DebugMSan" CACHE STRING "Choose the build type" FORCE)
    elseif(UPPER_BUILD_TYPE STREQUAL "RELWITHDEBINFO")
        set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Choose the build type" FORCE)
    elseif(UPPER_BUILD_TYPE STREQUAL "MINSIZEREL")
        set(CMAKE_BUILD_TYPE "MinSizeRel" CACHE STRING "Choose the build type" FORCE)
    endif()
endif()

# Automatic Compiler Switching for Clang-only Features
# If the user requests MSan (MemorySanitizer), we must use Clang.
if(CMAKE_BUILD_TYPE STREQUAL "DebugMSan")
    find_program(CLANG_EXECUTABLE clang)
    if(NOT CLANG_EXECUTABLE)
        message(FATAL_ERROR "Build type 'DebugMSan' requires the 'clang' compiler, but it was not found on your system. Please install clang or choose a different build type.")
    endif()
    # Attempt to force CMake to use clang (works on fresh build directories)
    set(CMAKE_C_COMPILER "${CLANG_EXECUTABLE}")
endif()

project(iq_tool C)

# Verify the compiler actually switched (if it was cached as GCC previously)
if(CMAKE_BUILD_TYPE STREQUAL "DebugMSan" AND NOT CMAKE_C_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "Build type 'DebugMSan' strictly requires Clang. Your current compiler is ${CMAKE_C_COMPILER_ID}. Please clear your build directory (rm -rf build/*) and run cmake again, or explicitly pass -DCMAKE_C_COMPILER=clang.")
endif()

# Add our local 'cmake' folder to the search path
list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake")

# Set default build type to 'Release' if not specified and not a multi-config generator
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
   set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the build type: Debug Release DebugTSan DebugMSan RelWithDebInfo MinSizeRel" FORCE)
   # Set the possible values for cmake-gui and IDE drop-down lists
   set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "DebugTSan" "DebugMSan" "MinSizeRel" "RelWithDebInfo")
   message(STATUS "Build type not specified: defaulting to 'Release'.")
endif()
message(STATUS "Build type set to '${CMAKE_BUILD_TYPE}'")

include(GNUInstallDirs)

#=======================================================================
# Options & Hardware Module Registration
#=======================================================================
# PkgConfig is required by many Find<Pkg>.cmake scripts
find_package(PkgConfig QUIET)

set(ANY_MODULE_REQUIRES_LIBUSB FALSE)
set(MODULE_SOURCES "")
set(MODULE_FFAST_MATH_SOURCES "")
set(MODULE_LIBRARIES "")
set(MODULE_DEFINITIONS "")
set(MODULE_SUMMARY_LIST "")

# A module whose code is all in this tree has NONE as its package.
macro(register_module OPTION_FLAG DESCRIPTION SUMMARY_NAME PKG_NAME SRC_FILE REQUIRES_LIBUSB NEEDS_FFAST_MATH)
    option(${OPTION_FLAG} "${DESCRIPTION}" OFF)
    if(NOT "${PKG_NAME}" STREQUAL "NONE")
        string(TOUPPER "${PKG_NAME}" PKG_UPPER)
        set(${PKG_UPPER}_INCLUDE_DIR "" CACHE PATH "Manual include path for lib${PKG_NAME}")
        set(${PKG_UPPER}_LIBRARY "" CACHE PATH "Manual library path for lib${PKG_NAME}")
    endif()

    if(${OPTION_FLAG})
        if("${PKG_NAME}" STREQUAL "NONE")
            set(LIB_STR "in-tree")
        else()
            find_package(${PKG_NAME} REQUIRED)
            include_directories(${${PKG_NAME}_INCLUDE_DIRS})
            string(REPLACE ";" " " LIB_STR "${${PKG_NAME}_LIBRARIES}")
        endif()

        if(${NEEDS_FFAST_MATH})
            list(APPEND MODULE_FFAST_MATH_SOURCES src/${SRC_FILE})
        else()
            list(APPEND MODULE_SOURCES src/${SRC_FILE})
        endif()

        if(NOT (${OPTION_FLAG} STREQUAL "WITH_SDRPLAY" AND WIN32))
            list(APPEND MODULE_LIBRARIES ${${PKG_NAME}_LIBRARIES} ${ARGN})
        endif()

        list(APPEND MODULE_DEFINITIONS ${OPTION_FLAG})

        if(${REQUIRES_LIBUSB})
            set(ANY_MODULE_REQUIRES_LIBUSB TRUE)
        endif()

        list(APPEND MODULE_SUMMARY_LIST "  ${SUMMARY_NAME} ENABLED (${LIB_STR})")
    else()
        list(APPEND MODULE_SUMMARY_LIST "  ${SUMMARY_NAME} DISABLED (use -D${OPTION_FLAG}=ON to enable)")
    endif()
endmacro()

# [CLI Flag]                     [Description]                          [Summary String]          [CMake Pkg]  [C Source File]     [LibUSB]   [FastMath]   [Extra Libs]
register_module(WITH_RTLSDR      "Enable RTL-SDR device support"        "RTL-SDR Support:    "    RtlSdr       input/rtlsdr.c      TRUE       FALSE)       # NONE
register_module(WITH_AIRSPY      "Enable Airspy device support"         "Airspy Support:     "    Airspy       input/airspy.c      TRUE       FALSE)       # NONE
register_module(WITH_AIRSPYHF    "Enable Airspy HF+ device support"     "Airspy HF+ Support: "    AirspyHF     input/airspyhf.c    TRUE       FALSE)       # NONE
register_module(WITH_HYDRASDR    "Enable HydraSDR device support"       "HydraSDR Support:   "    HydraSDR     input/hydrasdr.c    TRUE       FALSE)       # NONE
register_module(WITH_SDRPLAY     "Enable SDRplay device support"        "SDRplay Support:    "    SDRplay      input/sdrplay.c     FALSE      FALSE)       # NONE
register_module(WITH_HACKRF      "Enable HackRF device support"         "HackRF Support:     "    HackRF       input/hackrf.c      TRUE       FALSE)       # NONE
register_module(WITH_BLADERF     "Enable BladeRF device support"        "BladeRF Support:    "    BladeRF      input/bladerf.c     TRUE       FALSE)       # NONE
register_module(WITH_NRSC5       "Enable NRSC5 output support"          "NRSC5 Support:      "    NRSC5        output/nrsc5.c      FALSE      TRUE         "${CMAKE_DL_LIBS}")
register_module(WITH_ATSC        "Enable ATSC 1.0 television output"    "ATSC Support:       "    NONE         output/atsc.c       FALSE      FALSE)       # NONE
if(WITH_NRSC5)
    list(APPEND MODULE_FFAST_MATH_SOURCES src/output/wfmhd.c)
endif()

if(WITH_ATSC)
    set(LIBATSC_SOURCES
        external/libatsc/atsc_channel.c
        external/libatsc/atsc_channel_reader.c
        external/libatsc/atsc_equalizer.c
        external/libatsc/atsc_fec.c
        external/libatsc/atsc_filter.c
        external/libatsc/atsc_frontend.c
        external/libatsc/atsc_id_reader.c
        external/libatsc/atsc_notch.c
        external/libatsc/atsc_psip.c
        external/libatsc/atsc_queue.c
        external/libatsc/atsc_rs.c
        external/libatsc/atsc_tables.c
        external/libatsc/atsc_trellis.c
        external/libatsc/libatsc.c
    )
    include_directories(external/libatsc)
    list(APPEND MODULE_SOURCES ${LIBATSC_SOURCES})
endif()

if(ANY_MODULE_REQUIRES_LIBUSB)
    find_package(LibUSB REQUIRED)
    include_directories(${LibUSB_INCLUDE_DIRS})
    list(APPEND MODULE_LIBRARIES ${LibUSB_LIBRARIES})
endif()

option(BUILD_DOCUMENTATION "Enable building Doxygen documentation" OFF)

set(SNDFILE_INCLUDE_DIR "" CACHE PATH "Manual include path for libsndfile")
set(SNDFILE_LIBRARY "" CACHE PATH "Manual library path for libsndfile")
set(LIQUID_INCLUDE_DIR "" CACHE PATH "Manual include path for liquid-dsp")
set(LIQUID_LIBRARY "" CACHE PATH "Manual library path for liquid-dsp")

#=======================================================================
# Compiler Flags Setup
#=======================================================================
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CPU_TARGET_ARCHITECTURE "native" CACHE STRING "Target CPU arch (-march=...).")

add_compile_definitions(_GNU_SOURCE)
add_compile_options(-fvisibility=hidden)

# 1. Common Flags
add_compile_options(
    -Wall
    -Wextra
    -pedantic
    -Wvla
    -Wsign-compare
    -Wshadow
    -Wmissing-prototypes
)

# Optimization Flags
set(RELEASE_COMPILE_OPTIONS -O3 -ftree-vectorize -Wno-deprecated-declarations)
if(NOT CPU_TARGET_ARCHITECTURE STREQUAL "")
    list(APPEND RELEASE_COMPILE_OPTIONS "-march=${CPU_TARGET_ARCHITECTURE}")
endif()

#=======================================================================
# Dependencies
#=======================================================================
message(STATUS "Searching for required system libraries...")
find_package(SndFile REQUIRED)
find_package(LiquidDSP REQUIRED)
find_package(EXPAT REQUIRED)
find_package(Threads REQUIRED)

include(CheckSymbolExists)
set(CMAKE_REQUIRED_LIBRARIES Threads::Threads)
set(CMAKE_REQUIRED_DEFINITIONS "-D_GNU_SOURCE")
check_symbol_exists(pthread_setname_np "pthread.h" HAVE_PTHREAD_SETNAME_NP)
if(HAVE_PTHREAD_SETNAME_NP)
    add_compile_definitions(HAVE_PTHREAD_SETNAME_NP)
endif()
check_symbol_exists(sem_clockwait "semaphore.h" HAVE_SEM_CLOCKWAIT)
if(HAVE_SEM_CLOCKWAIT)
    add_compile_definitions(HAVE_SEM_CLOCKWAIT)
endif()
unset(CMAKE_REQUIRED_LIBRARIES)
unset(CMAKE_REQUIRED_DEFINITIONS)

#=======================================================================
# Sources
#=======================================================================
include_directories(include)
include_directories(src)
include_directories(external/log.c)
include_directories(external/miniaudio)
include_directories(external/argparse)
include_directories(external/libredsea)
include_directories(${SndFile_INCLUDE_DIRS})
include_directories(${LiquidDSP_INCLUDE_DIRS})
include_directories(${EXPAT_INCLUDE_DIRS})


set(COMPILE_WITH_FFAST_MATH_SOURCES
    ${MODULE_FFAST_MATH_SOURCES}
    src/dsp/filter.c
    src/dsp/iq_correction.c
    src/output/am.c
    src/output/nfm.c
    src/output/noaawx.c
    src/output/wfm.c
    src/core/sample_conversion_functions.c
    src/core/interleave_functions.c
    external/libredsea/rds_demodulator.c
    external/libredsea/deep_pi.c
)

set(NETWORK_SOURCES
    src/core/networking.c
    src/input/spyserver_client.c
)

set(OTHER_SOURCES
    ${MODULE_SOURCES}
    external/argparse/argparse.c
    external/libredsea/block_sync.c
    external/libredsea/libredsea.c
    external/libredsea/libredsea_utilities.c
    external/libredsea/group_decoder.c
    external/libredsea/tmc_events.c
    src/core/audio_output_functions.c
    src/core/cli.c
    src/core/keyboard_handler.c
    src/core/config.c
    src/dsp/agc.c
    src/dsp/dc_block.c
    src/dsp/nco.c
    src/input/rawfile.c
    src/input/stdin.c
    src/input/wav.c
    external/log.c/log.c
    src/core/main.c
    src/core/mem_arena.c
    external/miniaudio/miniaudio.c
    src/core/module_registry.c
    src/output/directpipe.c
    src/output/rawfile.c
    src/output/stdout.c
    src/output/wav.c
    src/output/wav_common.c
    src/output/wav_rf64.c
    src/core/packet_serializer.c
    src/core/process_chain_manager.c
    src/core/process_chain_io.c
    src/core/platform.c
    src/core/presets_loader.c
    src/core/queue.c
    src/dsp/resampler.c
    src/core/ring_buffer.c
    src/core/sample_format_table.c
    src/core/signal_handler.c
    src/core/thread_manager.c
    src/core/utilities.c
    src/core/utility_threads.c
    src/core/wait_event.c
)

#=======================================================================
# Target Creation
#=======================================================================
add_executable(iq_tool ${COMPILE_WITH_FFAST_MATH_SOURCES} ${NETWORK_SOURCES} ${OTHER_SOURCES} )

#=======================================================================
# Target Properties
#=======================================================================

# Manually apply definitions to the target to ensure they aren't lost
if(MINGW)
    target_compile_definitions(iq_tool PRIVATE __USE_MINGW_ANSI_STDIO=1)
endif()


if(MODULE_DEFINITIONS)
    target_compile_definitions(iq_tool PRIVATE ${MODULE_DEFINITIONS})
endif()

#=======================================================================
# System Checks & Configuration
#=======================================================================
include(CheckFunctionExists)
check_function_exists(strcasestr HAVE_STRCASESTR)
if(HAVE_STRCASESTR)
    target_compile_definitions(iq_tool PRIVATE HAVE_STRCASESTR)
endif()

include(CheckIPOSupported)
check_ipo_supported(RESULT LTO_SUPPORTED)

# Do not enable LTO in Debug, DebugTSan, or DebugMSan modes. It breaks debugging and sanitizers.
if(LTO_SUPPORTED)
    if(CMAKE_BUILD_TYPE STREQUAL "Release" OR CMAKE_BUILD_TYPE STREQUAL "RelWithDebInfo" OR CMAKE_BUILD_TYPE STREQUAL "MinSizeRel")
        set_property(TARGET iq_tool PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
        message(STATUS "Link-Time Optimization (LTO) enabled for target.")
    else()
        message(STATUS "Link-Time Optimization (LTO) disabled for Debug/Sanitizer builds.")
    endif()
endif()

# Git Versioning
find_package(Git QUIET)
if(GIT_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse --short HEAD
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE GIT_HASH
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE GIT_RESULT
        ERROR_QUIET
    )
    if(GIT_RESULT EQUAL 0)
        message(STATUS "Detected Git commit hash: ${GIT_HASH}")
        set(VERSION_INFO "${GIT_HASH}")
    else()
        set(VERSION_INFO "unknown-git-error")
    endif()
else()
    set(VERSION_INFO "unknown-no-git")
endif()
target_compile_definitions(iq_tool PRIVATE GIT_HASH="${VERSION_INFO}")
target_compile_definitions(iq_tool PRIVATE APP_NAME="${PROJECT_NAME}")

# Apply Compiler Options based on active Build Type
target_compile_options(iq_tool PRIVATE
    $<$<CONFIG:Debug>:-O0 -ggdb -fsanitize=address,undefined -fno-omit-frame-pointer>
    $<$<CONFIG:DebugTSan>:-O0 -ggdb -fsanitize=thread -fno-omit-frame-pointer>
    $<$<CONFIG:DebugMSan>:-O0 -ggdb -fsanitize=memory -fno-omit-frame-pointer>
    $<$<CONFIG:Release>:${RELEASE_COMPILE_OPTIONS}>
)

# Ensure Sanitizers are passed to the Linker as well (Critical for Sanitizers)
target_link_options(iq_tool PRIVATE
    $<$<CONFIG:Debug>:-fsanitize=address,undefined>
    $<$<CONFIG:DebugTSan>:-fsanitize=thread>
    $<$<CONFIG:DebugMSan>:-fsanitize=memory>
)

if(CMAKE_BUILD_TYPE STREQUAL "Release")
    set_source_files_properties(${COMPILE_WITH_FFAST_MATH_SOURCES} PROPERTIES COMPILE_OPTIONS "-ffast-math")
    # The receiver recovers from NaN input only if comparisons with NaN work.
    if(WITH_ATSC)
        set_source_files_properties(${LIBATSC_SOURCES} PROPERTIES COMPILE_OPTIONS "-ffast-math;-fno-finite-math-only")
    endif()
endif()

set_source_files_properties(${NETWORK_SOURCES} PROPERTIES COMPILE_OPTIONS "-fstack-protector-strong;-U_FORTIFY_SOURCE;-D_FORTIFY_SOURCE=2")

#=======================================================================
# Linking
#=======================================================================
target_link_libraries(iq_tool PRIVATE
    ${SndFile_LIBRARIES}
    ${LiquidDSP_LIBRARIES}
    EXPAT::EXPAT
    Threads::Threads
)

if(WIN32)
    target_link_libraries(iq_tool PRIVATE shlwapi pathcch shell32 ws2_32 ole32)
else()
    target_link_libraries(iq_tool PRIVATE m ${CMAKE_DL_LIBS})
endif()

if(MODULE_LIBRARIES)
    target_link_libraries(iq_tool PRIVATE ${MODULE_LIBRARIES})
endif()


#=======================================================================
# Install & Config
#=======================================================================
configure_file(iq_tool_presets.conf ${CMAKE_CURRENT_BINARY_DIR}/iq_tool_presets.conf COPYONLY)

install(TARGETS iq_tool RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

if(UNIX)
    install(FILES iq_tool_presets.conf DESTINATION ${CMAKE_INSTALL_SYSCONFDIR}/${PROJECT_NAME})
else()
    install(FILES iq_tool_presets.conf DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

if(WITH_BLADERF AND UNIX)
    install(DIRECTORY fpga DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})
endif()

if(BUILD_DOCUMENTATION)
    find_package(Doxygen REQUIRED)
    configure_file(${CMAKE_SOURCE_DIR}/doc/Doxyfile.in ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile @ONLY)
    add_custom_target(doc COMMAND ${DOXYGEN_EXECUTABLE} ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
endif()

#=======================================================================
# Summary
#=======================================================================
message(STATUS "--------------------------------------------------")
message(STATUS "Configuration Summary:")
message(STATUS "  Build Type:          ${CMAKE_BUILD_TYPE}")
message(STATUS "  CPU Target Arch:     ${CPU_TARGET_ARCHITECTURE}")
message(STATUS "  Build Target:        ${CMAKE_SYSTEM_NAME}")
get_property(LTO_ENABLED TARGET iq_tool PROPERTY INTERPROCEDURAL_OPTIMIZATION)
if(LTO_ENABLED)
    message(STATUS "  Link-Time Opt:       ENABLED")
else()
    message(STATUS "  Link-Time Opt:       DISABLED")
endif()
message(STATUS "  Install Prefix:      ${CMAKE_INSTALL_PREFIX}")
if(BUILD_DOCUMENTATION)
    message(STATUS "  Documentation:       ENABLED (run 'make doc' to generate)")
else()
    message(STATUS "  Documentation:       DISABLED (use -DBUILD_DOCUMENTATION=ON to enable)")
endif()
message(STATUS "  libsndfile:          ${SndFile_LIBRARIES}")
message(STATUS "  liquid-dsp:          ${LiquidDSP_LIBRARIES}")
message(STATUS "  Expat:               ${EXPAT_LIBRARIES}")
message(STATUS "  Threads:             Threads::Threads")

foreach(SUMMARY_MSG IN LISTS MODULE_SUMMARY_LIST)
    message(STATUS "${SUMMARY_MSG}")
endforeach()

message(STATUS "--------------------------------------------------")
