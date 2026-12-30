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

find_package(Threads REQUIRED)
find_package(SQLite3 REQUIRED)
include(cmake/AstrolabeCompilerOptions.cmake)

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

set(ASTROLABE_FFTW3_ENABLED FALSE)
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
        set(ASTROLABE_FFTW3_ENABLED TRUE)
        target_include_directories(astrolabe_dsp PRIVATE ${FFTW3_INCLUDE_DIR})
        target_link_libraries(astrolabe_dsp PRIVATE ${FFTW3F_LIBRARY})
        target_compile_definitions(astrolabe_dsp PRIVATE ASTROLABE_HAS_FFTW3=1)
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
    src/waveform/sigmf_io.cpp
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
    src/engine/host_engine_multidut_plan.cpp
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
    src/scpi/scpi_std_commands.cpp
    src/scpi/scpi_fetch_commands.cpp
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
        ${CMAKE_CURRENT_SOURCE_DIR}/web/partials/view_overview.html
        ${CMAKE_CURRENT_SOURCE_DIR}/web/partials/view_results.html
        ${CMAKE_CURRENT_SOURCE_DIR}/web/partials/view_control.html
        ${CMAKE_CURRENT_SOURCE_DIR}/web/partials/view_calibration.html
        ${CMAKE_CURRENT_SOURCE_DIR}/web/partials/view_diagnostics.html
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
    src/web/json_parser.cpp
    src/web/json_writer.cpp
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
    src/standards/gprf/gprf_rx.cpp
    src/standards/gprf/gprf_tx.cpp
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
    src/standards/3gpp/param_merge.cpp
    src/standards/3gpp/sequences.cpp
    src/standards/3gpp/crc_and_rm.cpp
    src/standards/3gpp/modulation_llr.cpp
    src/standards/3gpp/ofdm_grid.cpp
    src/standards/3gpp/slot_sync_cp.cpp
    src/standards/3gpp/slot_sync_dmrs.cpp
    src/standards/3gpp/annex_f_evm_dc.cpp
    src/standards/3gpp/annex_f_evm.cpp
    src/standards/3gpp/rf_spectrum_time.cpp
    src/standards/3gpp/rf_inband_and_time_mask.cpp
    src/standards/3gpp/ca_combiner.cpp
    src/standards/3gpp/phy_common.cpp
)
target_link_libraries(astrolabe_std_3gpp_common PUBLIC
    astrolabe_core
    astrolabe_dsp
)

add_library(astrolabe_std_lte STATIC
    src/standards/lte/lte_tables.cpp
    src/standards/lte/lte_config.cpp
    src/standards/lte/lte_fec_tbcc.cpp
    src/standards/lte/lte_turbo_tables.cpp
    src/standards/lte/lte_fec_turbo.cpp
    src/standards/lte/lte_ul_pusch.cpp
    src/standards/lte/lte_ul_pucch_f12.cpp
    src/standards/lte/lte_ul_pucch_f345.cpp
    src/standards/lte/lte_ul_prach.cpp
    src/standards/lte/lte_ul_srs.cpp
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
    src/standards/nr/nr_ul_prach.cpp
    src/standards/nr/nr_ul_srs.cpp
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
add_library(astrolabe_hal_common STATIC
    src/hal/common/linear_cal_table.cpp
    src/hal/common/linear_cal_codec.cpp
    src/hal/common/hal_common.cpp
)
target_link_libraries(astrolabe_hal_common PUBLIC
    astrolabe_core
    astrolabe_dsp
)

add_library(astrolabe_hal_virtual STATIC
    src/hal/virtual/virtual_calibrator.cpp
    src/hal/virtual/virtual_rf_impairments.cpp
    src/hal/virtual/virtual_rf_device.cpp
    src/hal/virtual/virtual_rf_loopback_dsp.cpp
    src/hal/virtual/virtual_rf_synth.cpp
    src/hal/virtual/virtual_rf_tx.cpp
)
target_link_libraries(astrolabe_hal_virtual PUBLIC
    astrolabe_hal_common
)

if(ASTROLABE_ENABLE_UHD)
    find_package(UHD 4.0 REQUIRED)
    add_library(astrolabe_hal_uhd STATIC
        src/hal/uhd/uhd_calibrator.cpp
        src/hal/uhd/uhd_rf_device.cpp
        src/hal/uhd/uhd_rf_tx.cpp
    )
    target_link_libraries(astrolabe_hal_uhd PUBLIC
        astrolabe_hal_common
    )
    if(TARGET UHD::uhd)
        target_link_libraries(astrolabe_hal_uhd PRIVATE UHD::uhd)
    else()
        find_package(Boost QUIET)
        target_include_directories(astrolabe_hal_uhd PRIVATE
            ${UHD_INCLUDE_DIRS}
            ${Boost_INCLUDE_DIRS}
        )
        target_link_libraries(astrolabe_hal_uhd PRIVATE ${UHD_LIBRARIES})
    endif()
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
    plugins/sample_zigbee/zigbee_dsp.c
    plugins/sample_zigbee/zigbee_plugin.c
)
target_include_directories(astrolabe_plugin_zigbee PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
astrolabe_apply_c_plugin_options(astrolabe_plugin_zigbee)
if(UNIX AND NOT APPLE)
    target_link_libraries(astrolabe_plugin_zigbee PRIVATE m)
endif()
set_target_properties(astrolabe_plugin_zigbee PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
    C_VISIBILITY_PRESET hidden
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/plugins"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/plugins"
)

# 11. Automated Tests (CTest + GoogleTest)
if(ASTROLABE_BUILD_TESTS)
    include(cmake/AstrolabeTests.cmake)
endif()

# 12. Cross-Platform CPack Installers
include(cmake/AstrolabePackaging.cmake)
