cmake_minimum_required(VERSION 3.25)

project(Astrolabe
    VERSION 1.0.0
    DESCRIPTION "High-Performance C++23 SDR Manufacturing RF Test Host (GPLv3)"
    LANGUAGES C CXX
)

# ---------------------------------------------------------------------------
# Global C++23 and cross-platform settings
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(ASTROLABE_ENABLE_UHD "Build Ettus UHD hardware backend (libuhd)" OFF)
option(ASTROLABE_ENABLE_FFTW3 "Use FFTW3 single-precision SIMD FFT backend when available" ON)
option(ASTROLABE_BUILD_TESTS "Build Astrolabe unit and closed-loop tests" ON)
option(ASTROLABE_ENABLE_NATIVE_SIMD "Enable host CPU SIMD optimizations (NEON/AVX2)" ON)
option(ASTROLABE_ENABLE_TSAN "Enable ThreadSanitizer (-fsanitize=thread) for race detection" OFF)
option(ASTROLABE_ENABLE_ASAN "Enable AddressSanitizer + UBSan (-fsanitize=address,undefined)" OFF)
option(ASTROLABE_ENABLE_COVERAGE "Enable LLVM source-based code coverage (-fprofile-instr-generate -fcoverage-mapping)" OFF)

if(ASTROLABE_ENABLE_TSAN AND ASTROLABE_ENABLE_ASAN)
    message(FATAL_ERROR "ASTROLABE_ENABLE_TSAN and ASTROLABE_ENABLE_ASAN are mutually exclusive")
endif()

find_package(Threads REQUIRED)
find_package(SQLite3 REQUIRED)

add_library(astrolabe_compile_options INTERFACE)
if(MSVC)
    target_compile_options(astrolabe_compile_options INTERFACE
        /W4 /permissive- /Zc:__cplusplus /utf-8
        $<$<CONFIG:Release>:/O2>
    )
    if(ASTROLABE_ENABLE_NATIVE_SIMD AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
        target_compile_options(astrolabe_compile_options INTERFACE /arch:AVX2)
    endif()
else()
    target_compile_options(astrolabe_compile_options INTERFACE
        -Wall -Wextra -Wpedantic
        $<$<CONFIG:Release>:-O3>
    )
    if(ASTROLABE_ENABLE_TSAN)
        target_compile_options(astrolabe_compile_options INTERFACE
            -fsanitize=thread -g -fno-omit-frame-pointer
        )
        target_link_options(astrolabe_compile_options INTERFACE
            -fsanitize=thread
        )
    endif()
    if(ASTROLABE_ENABLE_ASAN)
        target_compile_options(astrolabe_compile_options INTERFACE
            -fsanitize=address,undefined -g -fno-omit-frame-pointer
        )
        target_link_options(astrolabe_compile_options INTERFACE
            -fsanitize=address,undefined
        )
    endif()
    if(ASTROLABE_ENABLE_COVERAGE)
        target_compile_options(astrolabe_compile_options INTERFACE
            -fprofile-instr-generate -fcoverage-mapping
        )
        target_link_options(astrolabe_compile_options INTERFACE
            -fprofile-instr-generate
        )
    endif()
    if(ASTROLABE_ENABLE_NATIVE_SIMD AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
        include(CheckCXXCompilerFlag)
        check_cxx_compiler_flag("-mavx2" ASTROLABE_COMPILER_SUPPORTS_AVX2)
        if(ASTROLABE_COMPILER_SUPPORTS_AVX2)
            target_compile_options(astrolabe_compile_options INTERFACE -mavx2 -mfma)
        endif()
    endif()
endif()

# ---------------------------------------------------------------------------
# Strict Acyclic Dependency DAG:
#   astrolabe_core     <-- astrolabe_dsp, astrolabe_cal, astrolabe_waveform, astrolabe_plugin
#   astrolabe_std_*    --> astrolabe_core + astrolabe_dsp + astrolabe_plugin (ZERO hal/cal coupling!)
#   astrolabe_hal_*    --> astrolabe_core + astrolabe_dsp                    (ZERO std/scpi/dl coupling!)
#   astrolabe_engine   --> astrolabe_core + astrolabe_dsp + astrolabe_cal + astrolabe_waveform + astrolabe_plugin
#   astrolabe_scpi     --> astrolabe_engine
#   astrolabe_web      --> astrolabe_scpi (+ astrolabe_core, astrolabe_dsp)
# ---------------------------------------------------------------------------

# 1. astrolabe_core — Pure C++23 domain types, aligned slab pools, RCU, SPSC, thread pool, async logger
add_library(astrolabe_core STATIC
    src/core/thread_pool.cpp
    src/core/async_logger.cpp
    src/core/async_logger_rotation.cpp
)
target_include_directories(astrolabe_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(astrolabe_core PUBLIC
    astrolabe_compile_options
    Threads::Threads
)

# 2. astrolabe_plugin — StandardRegistry + C-ABI dynamic plugin loader (isolates dlopen/LoadLibrary)
add_library(astrolabe_plugin STATIC
    src/plugin/plugin_loader.cpp
    src/plugin/scpi_param_rule.cpp
)
target_link_libraries(astrolabe_plugin PUBLIC
    astrolabe_core
)
target_link_libraries(astrolabe_plugin PRIVATE
    ${CMAKE_DL_LIBS}
)

# 3. astrolabe_dsp — Pure math: SIMD (NEON/AVX2), FIR filters, Resampler, FFT, Spectrum Stitcher
add_library(astrolabe_dsp STATIC
    src/dsp/simd_ops.cpp
    src/dsp/fir_filter.cpp
    src/dsp/rational_resampler.cpp
    src/dsp/fft.cpp
    src/dsp/fft_platform.cpp
    src/dsp/fft_freq_estimator.cpp
    src/dsp/spectrum_stitcher.cpp
)
target_link_libraries(astrolabe_dsp PUBLIC
    astrolabe_core
)

if(ASTROLABE_ENABLE_FFTW3)
    find_path(FFTW3_INCLUDE_DIR
        NAMES fftw3.h
        HINTS /opt/homebrew/include /usr/local/include
    )
    find_library(FFTW3F_LIBRARY
        NAMES fftw3f libfftw3f-3 fftw3f-3
        HINTS /opt/homebrew/lib /usr/local/lib
    )
    if(FFTW3_INCLUDE_DIR AND FFTW3F_LIBRARY)
        message(STATUS "Astrolabe FFT backend: FFTW3 single-precision (${FFTW3F_LIBRARY})")
        target_include_directories(astrolabe_dsp PRIVATE ${FFTW3_INCLUDE_DIR})
        target_link_libraries(astrolabe_dsp PRIVATE ${FFTW3F_LIBRARY})
        target_compile_definitions(astrolabe_dsp PUBLIC ASTROLABE_HAS_FFTW3=1)
    else()
        message(STATUS "Astrolabe: libfftw3f not found; falling back to platform FFT backend")
    endif()
endif()

if(APPLE)
    find_library(ACCELERATE_FRAMEWORK Accelerate REQUIRED)
    target_link_libraries(astrolabe_dsp PRIVATE ${ACCELERATE_FRAMEWORK})
    target_compile_definitions(astrolabe_dsp PRIVATE ASTROLABE_HAS_ACCELERATE=1)
endif()

# 4. astrolabe_cal — Hardware-agnostic SQLite3 WAL persistence + fixture loss
add_library(astrolabe_cal STATIC
    src/cal/sqlite_calibration_store.cpp
    src/cal/sqlite_fixture_store.cpp
)
if(TARGET SQLite3::SQLite3)
    set(ASTROLABE_SQLITE_TARGET SQLite3::SQLite3)
else()
    set(ASTROLABE_SQLITE_TARGET SQLite::SQLite3)
endif()
target_link_libraries(astrolabe_cal PUBLIC
    astrolabe_core
)
target_link_libraries(astrolabe_cal PRIVATE
    ${ASTROLABE_SQLITE_TARGET}
)

# 5. astrolabe_waveform — Native SigMF v1.2 + raw interleaved IQ binary codec
add_library(astrolabe_waveform STATIC
    src/waveform/sigmf.cpp
    src/waveform/sigmf_json.cpp
)
target_link_libraries(astrolabe_waveform PUBLIC
    astrolabe_core
)

# 6. astrolabe_engine — HostEngine orchestrator (zero concrete HAL or standard deps)
add_library(astrolabe_engine STATIC
    src/engine/host_engine.cpp
    src/engine/host_engine_guardrail.cpp
    src/engine/host_engine_cal.cpp
    src/engine/host_engine_cal_vsg.cpp
    src/engine/host_engine_fixture.cpp
    src/engine/host_engine_vsa.cpp
    src/engine/host_engine_vsa_spectrum.cpp
    src/engine/host_engine_vsg.cpp
    src/engine/host_engine_multidut.cpp
    src/engine/host_engine_multidut_ddc.cpp
)
target_link_libraries(astrolabe_engine PUBLIC
    astrolabe_core
    astrolabe_plugin
    astrolabe_dsp
    astrolabe_cal
    astrolabe_waveform
)

# 7. astrolabe_scpi — SCPI-1999 parser, modular router, managed TCP Raw Socket & VISA HiSLIP 1.1
add_library(astrolabe_scpi STATIC
    src/scpi/scpi_parser.cpp
    src/scpi/scpi_router.cpp
    src/scpi/scpi_sys_commands.cpp
    src/scpi/scpi_router_state.cpp
    src/scpi/scpi_router_actions.cpp
    src/scpi/scpi_route_commands.cpp
    src/scpi/scpi_cal_commands.cpp
    src/scpi/scpi_cal_vsg_commands.cpp
    src/scpi/scpi_vsa_commands.cpp
    src/scpi/scpi_vsg_commands.cpp
    src/scpi/scpi_std_fetch_commands.cpp
    src/scpi/socket_io.cpp
    src/scpi/socket_listener.cpp
    src/scpi/tcp_scpi_server.cpp
    src/scpi/hislip_wire.cpp
    src/scpi/hislip_locks.cpp
    src/scpi/hislip_server.cpp
)
target_link_libraries(astrolabe_scpi PUBLIC
    astrolabe_engine
)
if(WIN32)
    target_link_libraries(astrolabe_scpi PRIVATE ws2_32)
endif()

# 7b. astrolabe_web — Embedded HTTP/1.1 + SSE + Binary Trace Web Console
set(ASTROLABE_EMBEDDED_WEB_CPP "${CMAKE_CURRENT_BINARY_DIR}/generated/embedded_web_assets.cpp")
add_custom_command(
    OUTPUT "${ASTROLABE_EMBEDDED_WEB_CPP}"
    COMMAND ${CMAKE_COMMAND}
        -DWEB_DIR=${CMAKE_CURRENT_SOURCE_DIR}/web
        -DOUTPUT_CPP=${ASTROLABE_EMBEDDED_WEB_CPP}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/EmbedWebAssets.cmake
    DEPENDS
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/EmbedWebAssets.cmake
        ${CMAKE_CURRENT_SOURCE_DIR}/web/index.html
        ${CMAKE_CURRENT_SOURCE_DIR}/web/base.css
        ${CMAKE_CURRENT_SOURCE_DIR}/web/app.css
        ${CMAKE_CURRENT_SOURCE_DIR}/web/i18n.js
        ${CMAKE_CURRENT_SOURCE_DIR}/web/std_tables.js
        ${CMAKE_CURRENT_SOURCE_DIR}/web/std_builder.js
        ${CMAKE_CURRENT_SOURCE_DIR}/web/api.js
        ${CMAKE_CURRENT_SOURCE_DIR}/web/views.js
        ${CMAKE_CURRENT_SOURCE_DIR}/web/plots.js
        ${CMAKE_CURRENT_SOURCE_DIR}/web/cellular_plots.js
        ${CMAKE_CURRENT_SOURCE_DIR}/web/controls.js
        ${CMAKE_CURRENT_SOURCE_DIR}/web/app.js
    COMMENT "Embedding offline Astrolabe Web UI static assets into C++ binary"
    VERBATIM
)

add_library(astrolabe_web STATIC
    src/web/http_protocol.cpp
    src/web/json_codec.cpp
    src/web/trace_encoder.cpp
    src/web/web_api.cpp
    src/web/web_api_serializers.cpp
    src/web/web_api_inst.cpp
    src/web/web_api_inst_patch.cpp
    src/web/web_api_cal_diag.cpp
    src/web/web_api_fixtures_diag.cpp
    src/web/web_server.cpp
    "${ASTROLABE_EMBEDDED_WEB_CPP}"
)
target_include_directories(astrolabe_web PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/web
)
target_link_libraries(astrolabe_web PUBLIC
    astrolabe_scpi
)
target_link_libraries(astrolabe_web PRIVATE
    astrolabe_core
    astrolabe_dsp
)

# 8. Pure Standard Modules — Depend ONLY on astrolabe_core + astrolabe_dsp + astrolabe_plugin
add_library(astrolabe_std_gprf STATIC
    src/standards/gprf/gprf_module.cpp
)
target_link_libraries(astrolabe_std_gprf PUBLIC
    astrolabe_core
    astrolabe_plugin
    astrolabe_dsp
)

add_library(astrolabe_std_bt STATIC
    src/standards/bluetooth/bt_framing.cpp
    src/standards/bluetooth/bt_burst_dsp.cpp
    src/standards/bluetooth/bt_tx.cpp
    src/standards/bluetooth/bt_rx_gfsk.cpp
    src/standards/bluetooth/bt_rx_gfsk_metrics.cpp
    src/standards/bluetooth/bt_rx_edr.cpp
    src/standards/bluetooth/bt_module.cpp
)
target_link_libraries(astrolabe_std_bt PUBLIC
    astrolabe_core
    astrolabe_plugin
    astrolabe_dsp
)

add_library(astrolabe_std_wifi STATIC
    src/standards/wifi/wifi_tables.cpp
    src/standards/wifi/wifi_ltf_tables.cpp
    src/standards/wifi/wifi_ru_tables.cpp
    src/standards/wifi/wifi_mask.cpp
    src/standards/wifi/wifi_coding.cpp
    src/standards/wifi/wifi_qam.cpp
    src/standards/wifi/wifi_ldpc_matrices.cpp
    src/standards/wifi/wifi_ldpc.cpp
    src/standards/wifi/wifi_ldpc_ratematch.cpp
    src/standards/wifi/wifi_psdu_fcs.cpp
    src/standards/wifi/wifi_11b_tx.cpp
    src/standards/wifi/wifi_11b_rx_packet.cpp
    src/standards/wifi/wifi_11b_rx.cpp
    src/standards/wifi/wifi_ofdm_symbols.cpp
    src/standards/wifi/wifi_sig_codec.cpp
    src/standards/wifi/wifi_ofdma_ru_plan.cpp
    src/standards/wifi/wifi_he_sig.cpp
    src/standards/wifi/wifi_eht_sig.cpp
    src/standards/wifi/wifi_ofdm_sync.cpp
    src/standards/wifi/wifi_ofdm_eq.cpp
    src/standards/wifi/wifi_ofdm_tx_preamble.cpp
    src/standards/wifi/wifi_ofdm_tx_config.cpp
    src/standards/wifi/wifi_ofdm_tx.cpp
    src/standards/wifi/wifi_ofdm_rx_sync.cpp
    src/standards/wifi/wifi_ofdm_rx_sig.cpp
    src/standards/wifi/wifi_ofdm_rx.cpp
    src/standards/wifi/wifi_module.cpp
)
target_link_libraries(astrolabe_std_wifi PUBLIC
    astrolabe_core
    astrolabe_plugin
    astrolabe_dsp
)

add_library(astrolabe_std_3gpp_common STATIC
    src/standards/3gpp/sequences.cpp
    src/standards/3gpp/crc_and_rm.cpp
    src/standards/3gpp/modulation_llr.cpp
    src/standards/3gpp/ofdm_grid.cpp
    src/standards/3gpp/slot_sync.cpp
    src/standards/3gpp/annex_f_evm_dc.cpp
    src/standards/3gpp/annex_f_evm.cpp
    src/standards/3gpp/rf_spectrum_time.cpp
    src/standards/3gpp/rf_inband_and_time_mask.cpp
    src/standards/3gpp/ca_combiner.cpp
)
target_link_libraries(astrolabe_std_3gpp_common PUBLIC
    astrolabe_core
    astrolabe_dsp
)

add_library(astrolabe_std_lte STATIC
    src/standards/lte/lte_tables.cpp
    src/standards/lte/lte_config.cpp
    src/standards/lte/lte_fec_tbcc.cpp
    src/standards/lte/lte_fec_turbo.cpp
    src/standards/lte/lte_ul_pusch.cpp
    src/standards/lte/lte_ul_pucch.cpp
    src/standards/lte/lte_ul_prach_srs.cpp
    src/standards/lte/lte_dl_tx.cpp
    src/standards/lte/lte_module.cpp
)
target_link_libraries(astrolabe_std_lte PUBLIC
    astrolabe_core
    astrolabe_plugin
    astrolabe_dsp
    astrolabe_std_3gpp_common
)

add_library(astrolabe_std_nr STATIC
    src/standards/nr/nr_tables.cpp
    src/standards/nr/nr_config_parser.cpp
    src/standards/nr/nr_fec_polar.cpp
    src/standards/nr/nr_ldpc_tables.cpp
    src/standards/nr/nr_fec_ldpc.cpp
    src/standards/nr/nr_ul_pusch.cpp
    src/standards/nr/nr_ul_pucch_f01.cpp
    src/standards/nr/nr_ul_pucch.cpp
    src/standards/nr/nr_ul_prach_srs.cpp
    src/standards/nr/nr_dl_tx.cpp
    src/standards/nr/nr_module.cpp
)
target_link_libraries(astrolabe_std_nr PUBLIC
    astrolabe_core
    astrolabe_plugin
    astrolabe_dsp
    astrolabe_std_3gpp_common
)

# 9. Hardware + Hardware-Specific Calibration Backends (HAL)
add_library(astrolabe_hal_virtual STATIC
    src/hal/virtual/virtual_calibrator.cpp
    src/hal/virtual/virtual_rf_device.cpp
    src/hal/virtual/virtual_rf_loopback_dsp.cpp
    src/hal/virtual/virtual_rf_synth.cpp
    src/hal/virtual/virtual_rf_tx.cpp
)
target_link_libraries(astrolabe_hal_virtual PUBLIC
    astrolabe_core
    astrolabe_dsp
)

if(ASTROLABE_ENABLE_UHD)
    find_package(UHD 4.0 REQUIRED)
    add_library(astrolabe_hal_uhd STATIC
        src/hal/uhd/uhd_calibrator.cpp
        src/hal/uhd/uhd_rf_device.cpp
        src/hal/uhd/uhd_rf_tx.cpp
    )
    target_include_directories(astrolabe_hal_uhd PRIVATE
        ${UHD_INCLUDE_DIRS}
    )
    target_link_libraries(astrolabe_hal_uhd PUBLIC
        astrolabe_core
        astrolabe_dsp
    )
    target_link_libraries(astrolabe_hal_uhd PRIVATE ${UHD_LIBRARIES})
    target_compile_definitions(astrolabe_hal_uhd PUBLIC ASTROLABE_UHD_ENABLED=1)
endif()

# 10. Executables (astrolabe-host daemon + astrolabe-wavegen CLI)
add_executable(astrolabe-host
    src/app/astrolabe_host/host_cli_options.cpp
    src/app/astrolabe_host/main.cpp
)
target_link_libraries(astrolabe-host PRIVATE
    astrolabe_web
    astrolabe_std_gprf
    astrolabe_std_bt
    astrolabe_std_wifi
    astrolabe_std_lte
    astrolabe_std_nr
    astrolabe_hal_virtual
)
if(ASTROLABE_ENABLE_UHD)
    target_link_libraries(astrolabe-host PRIVATE astrolabe_hal_uhd)
endif()

add_executable(astrolabe-wavegen
    src/app/astrolabe_wavegen/main.cpp
)
target_link_libraries(astrolabe-wavegen PRIVATE
    astrolabe_waveform
    astrolabe_std_gprf
    astrolabe_std_bt
    astrolabe_std_wifi
    astrolabe_std_lte
    astrolabe_std_nr
)

# Standalone external C-ABI plugin sample (Zigbee 802.15.4 O-QPSK) — ZERO C++ runtime deps!
add_library(astrolabe_plugin_zigbee SHARED
    plugins/sample_zigbee/zigbee_plugin.c
)
target_include_directories(astrolabe_plugin_zigbee PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
if(MSVC)
    target_compile_options(astrolabe_plugin_zigbee PRIVATE /W4 /utf-8)
else()
    target_compile_options(astrolabe_plugin_zigbee PRIVATE -Wall -Wextra -Wpedantic)
    if(ASTROLABE_ENABLE_COVERAGE)
        target_compile_options(astrolabe_plugin_zigbee PRIVATE -fprofile-instr-generate -fcoverage-mapping)
        target_link_options(astrolabe_plugin_zigbee PRIVATE -fprofile-instr-generate)
    endif()
endif()
if(UNIX AND NOT APPLE)
    target_link_libraries(astrolabe_plugin_zigbee PRIVATE m)
endif()
set_target_properties(astrolabe_plugin_zigbee PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/plugins"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/plugins"
)

# 11. Automated Tests (CTest + GoogleTest)
if(ASTROLABE_BUILD_TESTS)
    enable_testing()
    include(cmake/AstrolabeGTest.cmake)

    add_executable(test_core_dsp_cal
        tests/unit/test_core_dsp_cal.cpp
    )
    target_link_libraries(test_core_dsp_cal PRIVATE
        astrolabe_scpi
        GTest::gtest_main
    )
    add_test(NAME unit_core_dsp_cal COMMAND test_core_dsp_cal)

    add_executable(test_3gpp_common
        tests/unit/test_3gpp_common.cpp
    )
    target_link_libraries(test_3gpp_common PRIVATE
        astrolabe_std_3gpp_common
        astrolabe_plugin
        GTest::gtest_main
    )
    add_test(NAME unit_3gpp_common_and_dsp COMMAND test_3gpp_common)

    add_executable(test_std_nr
        tests/unit/test_std_nr.cpp
    )
    target_include_directories(test_std_nr PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/standards/nr
    )
    target_link_libraries(test_std_nr PRIVATE
        astrolabe_std_nr
        GTest::gtest_main
    )
    add_test(NAME unit_std_nr COMMAND test_std_nr)

    add_executable(test_std_lte
        tests/unit/test_std_lte.cpp
    )
    target_include_directories(test_std_lte PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/standards/lte
    )
    target_link_libraries(test_std_lte PRIVATE
        astrolabe_std_lte
        GTest::gtest_main
    )
    add_test(NAME unit_std_lte COMMAND test_std_lte)

    add_executable(test_std_wifi
        tests/unit/test_std_wifi.cpp
    )
    target_include_directories(test_std_wifi PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/standards/wifi
    )
    target_link_libraries(test_std_wifi PRIVATE
        astrolabe_std_wifi
        GTest::gtest_main
    )
    add_test(NAME unit_std_wifi COMMAND test_std_wifi)

    add_executable(test_std_bt_gprf
        tests/unit/test_std_bt_gprf.cpp
    )
    target_include_directories(test_std_bt_gprf PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/standards/bluetooth
    )
    target_link_libraries(test_std_bt_gprf PRIVATE
        astrolabe_std_bt
        astrolabe_std_gprf
        GTest::gtest_main
    )
    add_test(NAME unit_std_bt_gprf COMMAND test_std_bt_gprf)

    add_executable(test_engine_gmock
        tests/unit/test_engine_gmock.cpp
    )
    target_link_libraries(test_engine_gmock PRIVATE
        astrolabe_engine
        astrolabe_std_gprf
        GTest::gmock_main
    )
    add_test(NAME unit_engine_gmock COMMAND test_engine_gmock)

    add_executable(test_scpi_hislip
        tests/unit/test_scpi_hislip.cpp
    )
    target_link_libraries(test_scpi_hislip PRIVATE
        astrolabe_scpi
        astrolabe_std_gprf
        astrolabe_std_lte
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    add_test(NAME unit_scpi_hislip COMMAND test_scpi_hislip)

    add_executable(test_waveform_plugin_cal
        tests/unit/test_waveform_plugin_cal.cpp
    )
    target_link_libraries(test_waveform_plugin_cal PRIVATE
        astrolabe_waveform
        astrolabe_plugin
        astrolabe_cal
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    target_compile_definitions(test_waveform_plugin_cal PRIVATE
        ASTROLABE_PLUGINS_DIR="$<TARGET_FILE_DIR:astrolabe_plugin_zigbee>"
    )
    add_dependencies(test_waveform_plugin_cal astrolabe_plugin_zigbee)
    add_test(NAME unit_waveform_plugin_cal COMMAND test_waveform_plugin_cal)

    add_executable(test_web_codecs
        tests/unit/test_web_codecs.cpp
    )
    target_include_directories(test_web_codecs PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/web
    )
    target_link_libraries(test_web_codecs PRIVATE
        astrolabe_web
        astrolabe_std_gprf
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    add_test(NAME unit_web_codecs COMMAND test_web_codecs)

    add_executable(test_gprf_and_hotcal
        tests/loopback/test_gprf_and_hotcal.cpp
    )
    target_link_libraries(test_gprf_and_hotcal PRIVATE
        astrolabe_scpi
        astrolabe_std_gprf
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    add_test(NAME loopback_gprf_and_hotcal COMMAND test_gprf_and_hotcal)

    add_executable(test_bt_and_sigmf
        tests/loopback/test_bt_and_sigmf.cpp
    )
    target_link_libraries(test_bt_and_sigmf PRIVATE
        astrolabe_scpi
        astrolabe_std_bt
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    add_test(NAME loopback_bt_and_sigmf COMMAND test_bt_and_sigmf)

    add_executable(test_wifi_mimo_and_mask
        tests/loopback/test_wifi_mimo_and_mask.cpp
    )
    target_link_libraries(test_wifi_mimo_and_mask PRIVATE
        astrolabe_scpi
        astrolabe_std_wifi
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    add_test(NAME loopback_wifi_mimo_and_mask COMMAND test_wifi_mimo_and_mask)

    add_executable(test_lte_loopback
        tests/loopback/test_lte_loopback.cpp
    )
    target_link_libraries(test_lte_loopback PRIVATE
        astrolabe_scpi
        astrolabe_std_gprf
        astrolabe_std_lte
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    add_test(NAME loopback_lte_ul_dl_ca COMMAND test_lte_loopback)

    add_executable(test_nr5g_loopback
        tests/loopback/test_nr5g_loopback.cpp
    )
    target_link_libraries(test_nr5g_loopback PRIVATE
        astrolabe_scpi
        astrolabe_std_gprf
        astrolabe_std_nr
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    add_test(NAME loopback_nr5g_fr1_ca COMMAND test_nr5g_loopback)

    add_executable(test_phase4_wifi7_multidut_plugin
        tests/loopback/test_phase4_wifi7_multidut_plugin.cpp
    )
    target_link_libraries(test_phase4_wifi7_multidut_plugin PRIVATE
        astrolabe_scpi
        astrolabe_std_gprf
        astrolabe_std_wifi
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    target_compile_definitions(test_phase4_wifi7_multidut_plugin PRIVATE
        ASTROLABE_PLUGINS_DIR="$<TARGET_FILE_DIR:astrolabe_plugin_zigbee>"
    )
    add_dependencies(test_phase4_wifi7_multidut_plugin astrolabe_plugin_zigbee)
    add_test(NAME loopback_phase4_wifi7_multidut_plugin COMMAND test_phase4_wifi7_multidut_plugin)

    add_executable(test_concurrency_and_vsg_race
        tests/unit/test_concurrency_and_vsg_race.cpp
    )
    target_link_libraries(test_concurrency_and_vsg_race PRIVATE
        astrolabe_scpi
        astrolabe_std_gprf
        astrolabe_std_bt
        astrolabe_std_wifi
        astrolabe_std_lte
        astrolabe_std_nr
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    add_test(NAME unit_concurrency_and_vsg_race COMMAND test_concurrency_and_vsg_race)

    add_executable(test_web_server
        tests/unit/test_web_server.cpp
    )
    target_link_libraries(test_web_server PRIVATE
        astrolabe_web
        astrolabe_std_gprf
        astrolabe_std_bt
        astrolabe_std_wifi
        astrolabe_std_lte
        astrolabe_std_nr
        astrolabe_hal_virtual
        GTest::gtest_main
    )
    add_test(NAME unit_web_server COMMAND test_web_server)

    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        add_test(
            NAME e2e_scpi_tcp
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/e2e/test_scpi_tcp.py
                $<TARGET_FILE:astrolabe-host>
                $<TARGET_FILE:astrolabe-wavegen>
                $<TARGET_FILE_DIR:astrolabe_plugin_zigbee>
        )
        set_tests_properties(e2e_scpi_tcp PROPERTIES RUN_SERIAL TRUE TIMEOUT 120)

        add_test(
            NAME e2e_web_console
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/e2e/test_web_console.py
                $<TARGET_FILE:astrolabe-host>
                $<TARGET_FILE_DIR:astrolabe_plugin_zigbee>
        )
        set_tests_properties(e2e_web_console PROPERTIES RUN_SERIAL TRUE TIMEOUT 120)
    endif()
endif()

# 12. Cross-Platform CPack Installers
include(cmake/AstrolabePackaging.cmake)
