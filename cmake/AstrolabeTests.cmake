# Automated CTest + GoogleTest / GMock + Python E2E verification suites for Astrolabe.
enable_testing()
include(cmake/AstrolabeGTest.cmake)

add_executable(test_core_dsp_cal
    tests/unit/test_core_dsp_cal.cpp
    tests/unit/test_dsp_and_cal_tables.cpp
)
target_link_libraries(test_core_dsp_cal PRIVATE
    astrolabe_scpi
    astrolabe_hal_common
    GTest::gtest_main
)
if(ASTROLABE_FFTW3_ENABLED)
    target_compile_definitions(test_core_dsp_cal PRIVATE ASTROLABE_HAS_FFTW3=1)
endif()
add_test(NAME unit_core_dsp_cal COMMAND test_core_dsp_cal)

add_executable(test_3gpp_common
    tests/unit/test_3gpp_common.cpp
    tests/unit/test_3gpp_sync_and_spectrum.cpp
)
target_link_libraries(test_3gpp_common PRIVATE
    astrolabe_std_3gpp_common
    astrolabe_plugin
    GTest::gtest_main
)
add_test(NAME unit_3gpp_common_and_dsp COMMAND test_3gpp_common)

add_executable(test_std_nr
    tests/unit/test_std_nr.cpp
    tests/unit/test_std_nr_pucch_and_config.cpp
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
    tests/unit/test_std_lte_ul_edge_cases.cpp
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
    tests/unit/test_std_wifi_sig_and_mimo.cpp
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
    tests/unit/test_engine_stitch_coercion.cpp
)
target_link_libraries(test_engine_gmock PRIVATE
    astrolabe_engine
    astrolabe_std_gprf
    GTest::gmock_main
)
add_test(NAME unit_engine_gmock COMMAND test_engine_gmock)

add_executable(test_scpi_hislip
    tests/unit/test_scpi_hislip.cpp
    tests/unit/test_hislip_server.cpp
    tests/unit/test_audit_core_scpi_hal.cpp
    src/app/astrolabe_host/host_cli_options.cpp
)
target_include_directories(test_scpi_hislip PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/app/astrolabe_host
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
    tests/loopback/test_gprf_autocal_and_saturation.cpp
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
    tests/unit/test_concurrency_network_and_inst.cpp
    tests/unit/test_scpi_tx_concurrency.cpp
    tests/unit/test_scpi_tx_recovery.cpp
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
    tests/unit/test_web_server_api_traces.cpp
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

add_executable(test_fuzz_parsers_codecs
    tests/unit/test_fuzz_parsers_codecs.cpp
)
target_include_directories(test_fuzz_parsers_codecs PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/web
)
target_link_libraries(test_fuzz_parsers_codecs PRIVATE
    astrolabe_web
    astrolabe_std_gprf
    astrolabe_std_bt
    astrolabe_std_wifi
    astrolabe_std_lte
    astrolabe_std_nr
    astrolabe_hal_virtual
    GTest::gtest_main
)
add_test(NAME unit_fuzz_parsers_codecs COMMAND test_fuzz_parsers_codecs)

add_executable(test_fuzz_rf_standards
    tests/unit/test_fuzz_rf_standards.cpp
)
target_link_libraries(test_fuzz_rf_standards PRIVATE
    astrolabe_std_gprf
    astrolabe_std_bt
    astrolabe_std_wifi
    astrolabe_std_lte
    astrolabe_std_nr
    GTest::gtest_main
)
target_compile_definitions(test_fuzz_rf_standards PRIVATE
    ASTROLABE_PLUGINS_DIR="$<TARGET_FILE_DIR:astrolabe_plugin_zigbee>"
)
add_dependencies(test_fuzz_rf_standards astrolabe_plugin_zigbee)
add_test(NAME unit_fuzz_rf_standards COMMAND test_fuzz_rf_standards)

add_executable(test_spec_truth_tables
    tests/unit/test_spec_truth_tables.cpp
    tests/unit/test_audit_rf_standards.cpp
)
target_include_directories(test_spec_truth_tables PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/standards/bluetooth
    ${CMAKE_CURRENT_SOURCE_DIR}/src/standards/lte
    ${CMAKE_CURRENT_SOURCE_DIR}/src/standards/nr
    ${CMAKE_CURRENT_SOURCE_DIR}/src/standards/wifi
)
target_link_libraries(test_spec_truth_tables PRIVATE
    astrolabe_std_gprf
    astrolabe_std_bt
    astrolabe_std_wifi
    astrolabe_std_lte
    astrolabe_std_nr
    GTest::gtest_main
)
add_test(NAME unit_spec_truth_tables COMMAND test_spec_truth_tables)

add_executable(test_soak_memory_and_perf
    tests/unit/test_soak_memory_and_perf.cpp
)
target_include_directories(test_soak_memory_and_perf PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/web
)
target_link_libraries(test_soak_memory_and_perf PRIVATE
    astrolabe_web
    astrolabe_std_gprf
    astrolabe_std_bt
    astrolabe_std_wifi
    astrolabe_std_lte
    astrolabe_std_nr
    astrolabe_hal_virtual
    GTest::gtest_main
)
if(WIN32)
    target_link_libraries(test_soak_memory_and_perf PRIVATE psapi)
endif()
target_compile_definitions(test_soak_memory_and_perf PRIVATE
    ASTROLABE_PLUGINS_DIR="$<TARGET_FILE_DIR:astrolabe_plugin_zigbee>"
)
add_dependencies(test_soak_memory_and_perf astrolabe_plugin_zigbee)
add_test(NAME unit_soak_memory_and_perf COMMAND test_soak_memory_and_perf)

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

    add_test(
        NAME e2e_golden_vectors
        COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/e2e/test_golden_vectors.py
            $<TARGET_FILE:astrolabe-host>
            $<TARGET_FILE:astrolabe-wavegen>
            $<TARGET_FILE_DIR:astrolabe_plugin_zigbee>
    )
    set_tests_properties(e2e_golden_vectors PROPERTIES RUN_SERIAL TRUE TIMEOUT 120)

    add_test(
        NAME e2e_protocol_fuzzer
        COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/e2e/test_protocol_fuzzer.py
            $<TARGET_FILE:astrolabe-host>
            $<TARGET_FILE_DIR:astrolabe_plugin_zigbee>
    )
    set_tests_properties(e2e_protocol_fuzzer PROPERTIES RUN_SERIAL TRUE TIMEOUT 120)

    add_test(
        NAME e2e_static_architecture_gate
        COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/e2e/test_architecture_guardrails.py
            ${CMAKE_CURRENT_SOURCE_DIR}
    )
    set_tests_properties(e2e_static_architecture_gate PROPERTIES TIMEOUT 30)
else()
    message(WARNING "Python3 interpreter not found: skipping 5 E2E and static architecture-gate tests")
endif()

if(NOT ASTROLABE_ENABLE_UHD)
    add_executable(test_uhd_hal_mock
        tests/unit/test_uhd_hal_mock.cpp
        src/hal/uhd/uhd_calibrator.cpp
        src/hal/uhd/uhd_rf_device.cpp
        src/hal/uhd/uhd_rf_tx.cpp
    )
    target_include_directories(test_uhd_hal_mock PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/mock_uhd
    )
    target_link_libraries(test_uhd_hal_mock PRIVATE
        astrolabe_hal_common
        GTest::gtest_main
    )
    add_test(NAME unit_uhd_hal_mock COMMAND test_uhd_hal_mock)
endif()
