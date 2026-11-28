cmake_minimum_required(VERSION 3.25)

project(Astrolabe
    VERSION 1.0.0
    DESCRIPTION "High-Performance C++23 SDR Manufacturing RF Test Host"
    LANGUAGES C CXX
)

# ---------------------------------------------------------------------------
# Global C++23 and cross-platform settings
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(ASTROLABE_ENABLE_UHD "Build isolated Ettus UHD hardware backend (links GPLv3 libuhd)" OFF)
option(ASTROLABE_BUILD_TESTS "Build Astrolabe unit and closed-loop tests" ON)
option(ASTROLABE_ENABLE_NATIVE_SIMD "Enable host CPU SIMD optimizations (NEON/AVX2)" ON)

find_package(Threads REQUIRED)
find_package(SQLite3 REQUIRED)

add_library(astrolabe_compile_options INTERFACE)
if(MSVC)
    target_compile_options(astrolabe_compile_options INTERFACE
        /W4 /permissive- /Zc:__cplusplus /utf-8
        $<$<CONFIG:Release>:/O2>
    )
    if(ASTROLABE_ENABLE_NATIVE_SIMD)
        target_compile_options(astrolabe_compile_options INTERFACE /arch:AVX2)
    endif()
else()
    target_compile_options(astrolabe_compile_options INTERFACE
        -Wall -Wextra -Wpedantic
        $<$<CONFIG:Release>:-O3>
    )
    if(ASTROLABE_ENABLE_NATIVE_SIMD AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
        target_compile_options(astrolabe_compile_options INTERFACE -mavx2 -mfma)
    endif()
endif()

# ---------------------------------------------------------------------------
# Strict Acyclic Dependency DAG:
#   astrolabe_core     <-- astrolabe_dsp, astrolabe_cal, astrolabe_waveform
#   astrolabe_std_*    --> astrolabe_core + astrolabe_dsp  (ZERO hal/cal coupling!)
#   astrolabe_hal_*    --> astrolabe_core + astrolabe_dsp  (ZERO std/scpi coupling!)
#   astrolabe_engine   --> astrolabe_core + astrolabe_dsp + astrolabe_cal + astrolabe_waveform
#   astrolabe_scpi     --> astrolabe_engine
# ---------------------------------------------------------------------------

# 1. astrolabe_core — Pure C++23 interfaces, memory pools, RCU, thread pool, async logger, plugin loader
add_library(astrolabe_core STATIC
    src/core/thread_pool.cpp
    src/core/plugin_loader.cpp
    src/core/async_logger.cpp
)
target_include_directories(astrolabe_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(astrolabe_core PUBLIC
    astrolabe_compile_options
    Threads::Threads
    ${CMAKE_DL_LIBS}
)

# 2. astrolabe_dsp — Pure math: SIMD, pluggable FFT, SegmentedSpectrumStitcher
add_library(astrolabe_dsp STATIC
    src/dsp/simd_ops.cpp
    src/dsp/fft.cpp
    src/dsp/spectrum_stitcher.cpp
)
target_link_libraries(astrolabe_dsp PUBLIC
    astrolabe_core
)
if(APPLE)
    find_library(ACCELERATE_FRAMEWORK Accelerate REQUIRED)
    target_link_libraries(astrolabe_dsp PRIVATE ${ACCELERATE_FRAMEWORK})
    target_compile_definitions(astrolabe_dsp PRIVATE ASTROLABE_HAS_ACCELERATE=1)
endif()

# 3. astrolabe_cal — Hardware-agnostic SQLite3 WAL persistence + fixture loss
add_library(astrolabe_cal STATIC
    src/cal/sqlite_calibration_store.cpp
)
if(TARGET SQLite3::SQLite3)
    set(ASTROLABE_SQLITE_TARGET SQLite3::SQLite3)
else()
    set(ASTROLABE_SQLITE_TARGET SQLite::SQLite3)
endif()
target_link_libraries(astrolabe_cal PUBLIC
    astrolabe_core
    ${ASTROLABE_SQLITE_TARGET}
)

# 4. astrolabe_waveform — Native SigMF v1.2 + raw interleaved IQ binary codec
add_library(astrolabe_waveform STATIC
    src/waveform/sigmf.cpp
)
target_link_libraries(astrolabe_waveform PUBLIC
    astrolabe_core
)

# 5. astrolabe_engine — HostEngine orchestrator (zero concrete HAL or standard deps)
add_library(astrolabe_engine STATIC
    src/core/host_engine.cpp
)
target_link_libraries(astrolabe_engine PUBLIC
    astrolabe_core
    astrolabe_dsp
    astrolabe_cal
    astrolabe_waveform
)

# 6. astrolabe_scpi — SCPI-1999 parser, dynamic router, TCP Raw Socket & VISA HiSLIP 1.1
add_library(astrolabe_scpi STATIC
    src/scpi/scpi_parser.cpp
    src/scpi/scpi_router.cpp
    src/scpi/tcp_scpi_server.cpp
    src/scpi/hislip_server.cpp
)
target_link_libraries(astrolabe_scpi PUBLIC
    astrolabe_engine
)
if(WIN32)
    target_link_libraries(astrolabe_scpi PRIVATE ws2_32)
endif()

# 7. Pure Standard Modules — Depend ONLY on astrolabe_core + astrolabe_dsp
add_library(astrolabe_std_gprf STATIC
    src/standards/gprf/gprf_module.cpp
)
target_link_libraries(astrolabe_std_gprf PUBLIC
    astrolabe_core
    astrolabe_dsp
)

add_library(astrolabe_std_bt STATIC
    src/standards/bluetooth/bt_module.cpp
)
target_link_libraries(astrolabe_std_bt PUBLIC
    astrolabe_core
    astrolabe_dsp
)

add_library(astrolabe_std_wifi STATIC
    src/standards/wifi/wifi_coding.cpp
    src/standards/wifi/wifi_11b.cpp
    src/standards/wifi/wifi_ofdm.cpp
    src/standards/wifi/wifi_module.cpp
)
target_link_libraries(astrolabe_std_wifi PUBLIC
    astrolabe_core
    astrolabe_dsp
)

# 8. Hardware + Hardware-Specific Calibration Backends (HAL)
add_library(astrolabe_hal_virtual STATIC
    src/hal/virtual/virtual_rf_device.cpp
)
target_link_libraries(astrolabe_hal_virtual PUBLIC
    astrolabe_core
    astrolabe_dsp
)

# Strictly isolated Ettus UHD backend (GPLv3 boundary)
if(ASTROLABE_ENABLE_UHD)
    find_package(UHD 4.0 REQUIRED)
    add_library(astrolabe_hal_uhd STATIC
        src/hal/uhd/uhd_rf_device.cpp
    )
    target_include_directories(astrolabe_hal_uhd PRIVATE ${UHD_INCLUDE_DIRS})
    target_link_libraries(astrolabe_hal_uhd PUBLIC
        astrolabe_core
        astrolabe_dsp
    )
    target_link_libraries(astrolabe_hal_uhd PRIVATE ${UHD_LIBRARIES})
    target_compile_definitions(astrolabe_hal_uhd PUBLIC ASTROLABE_UHD_ENABLED=1)
endif()

# 9. Executables (astrolabe-host daemon + astrolabe-wavegen CLI)
add_executable(astrolabe-host
    src/app/astrolabe_host/main.cpp
)
target_link_libraries(astrolabe-host PRIVATE
    astrolabe_scpi
    astrolabe_std_gprf
    astrolabe_std_bt
    astrolabe_std_wifi
    astrolabe_hal_virtual
)
if(ASTROLABE_ENABLE_UHD)
    target_link_libraries(astrolabe-host PRIVATE astrolabe_hal_uhd)
    target_compile_definitions(astrolabe-host PRIVATE ASTROLABE_UHD_ENABLED=1)
endif()

add_executable(astrolabe-wavegen
    src/app/astrolabe_wavegen/main.cpp
)
target_link_libraries(astrolabe-wavegen PRIVATE
    astrolabe_waveform
    astrolabe_std_gprf
    astrolabe_std_bt
    astrolabe_std_wifi
)

# Standalone external C-ABI plugin sample (Zigbee 802.15.4 O-QPSK) — ZERO C++ runtime deps!
add_library(astrolabe_plugin_zigbee SHARED
    plugins/sample_zigbee/zigbee_plugin.c
)
target_include_directories(astrolabe_plugin_zigbee PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
if(UNIX AND NOT APPLE)
    target_link_libraries(astrolabe_plugin_zigbee PRIVATE m)
endif()
set_target_properties(astrolabe_plugin_zigbee PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/plugins"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/plugins"
)

# 10. Automated Tests (CTest)
if(ASTROLABE_BUILD_TESTS)
    enable_testing()

    add_executable(test_core_dsp_cal
        tests/unit/test_core_dsp_cal.cpp
    )
    target_link_libraries(test_core_dsp_cal PRIVATE
        astrolabe_scpi
    )
    add_test(NAME unit_core_dsp_cal COMMAND test_core_dsp_cal)

    add_executable(test_gprf_and_hotcal
        tests/loopback/test_gprf_and_hotcal.cpp
    )
    target_link_libraries(test_gprf_and_hotcal PRIVATE
        astrolabe_scpi
        astrolabe_std_gprf
        astrolabe_hal_virtual
    )
    add_test(NAME loopback_gprf_and_hotcal COMMAND test_gprf_and_hotcal)

    add_executable(test_bt_and_sigmf
        tests/loopback/test_bt_and_sigmf.cpp
    )
    target_link_libraries(test_bt_and_sigmf PRIVATE
        astrolabe_scpi
        astrolabe_std_bt
        astrolabe_hal_virtual
    )
    add_test(NAME loopback_bt_and_sigmf COMMAND test_bt_and_sigmf)

    add_executable(test_wifi_mimo_and_mask
        tests/loopback/test_wifi_mimo_and_mask.cpp
    )
    target_link_libraries(test_wifi_mimo_and_mask PRIVATE
        astrolabe_scpi
        astrolabe_std_wifi
        astrolabe_hal_virtual
    )
    add_test(NAME loopback_wifi_mimo_and_mask COMMAND test_wifi_mimo_and_mask)

    add_executable(test_phase4_wifi7_multidut_plugin
        tests/loopback/test_phase4_wifi7_multidut_plugin.cpp
    )
    target_link_libraries(test_phase4_wifi7_multidut_plugin PRIVATE
        astrolabe_scpi
        astrolabe_std_gprf
        astrolabe_std_wifi
        astrolabe_hal_virtual
    )
    target_compile_definitions(test_phase4_wifi7_multidut_plugin PRIVATE
        ASTROLABE_PLUGINS_DIR="${CMAKE_BINARY_DIR}/plugins"
    )
    add_dependencies(test_phase4_wifi7_multidut_plugin astrolabe_plugin_zigbee)
    add_test(NAME loopback_phase4_wifi7_multidut_plugin COMMAND test_phase4_wifi7_multidut_plugin)
endif()

# 11. Cross-Platform CPack Installers (macOS .pkg/.tar.gz, Linux .deb/.rpm, Windows NSIS/.zip)
include(cmake/AstrolabePackaging.cmake)
