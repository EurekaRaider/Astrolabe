# ---------------------------------------------------------------------------
# GoogleTest (GTest + GMock) Integration
#   - Reuses a pre-installed system GTest on non-sanitizer builds when present.
#   - Automatically fetches and compiles GoogleTest v1.15.2 from source when
#     system GTest is absent OR when TSan/ASan is enabled (so GTest shares the
#     exact sanitizer instrumentation and C++23 ABI).
#   - Forces INSTALL_GTEST=OFF so CPack installers (.pkg/.deb/.rpm/.exe) are
#     never polluted with test headers or static libraries.
# ---------------------------------------------------------------------------
include(FetchContent)

if(NOT ASTROLABE_ENABLE_TSAN AND NOT ASTROLABE_ENABLE_ASAN)
    # Probe candidate prefixes in strict precedence order before importing targets; a partial
    # system GTest (without GTest::gmock_main) would register GTest::gtest and collide with
    # FetchContent's ALIAS target fallback. Use PATHS + NO_DEFAULT_PATH + NO_CACHE so find_path
    # never prepends /include to prefixes and never pins stale cache paths.
    set(_gtest_search_roots)
    foreach(_gt_var IN ITEMS GTest_DIR GTest_ROOT)
        if(DEFINED ${_gt_var} AND NOT "${${_gt_var}}" STREQUAL "" AND NOT "${${_gt_var}}" MATCHES "-NOTFOUND$")
            list(APPEND _gtest_search_roots "${${_gt_var}}")
        endif()
    endforeach()
    foreach(_gt_env IN ITEMS GTest_DIR GTest_ROOT)
        if(DEFINED ENV{${_gt_env}} AND NOT "$ENV{${_gt_env}}" STREQUAL "")
            list(APPEND _gtest_search_roots "$ENV{${_gt_env}}")
        endif()
    endforeach()
    if(DEFINED CMAKE_PREFIX_PATH AND NOT "${CMAKE_PREFIX_PATH}" STREQUAL "")
        list(APPEND _gtest_search_roots ${CMAKE_PREFIX_PATH})
    endif()
    if(DEFINED ENV{CMAKE_PREFIX_PATH} AND NOT "$ENV{CMAKE_PREFIX_PATH}" STREQUAL "")
        cmake_path(CONVERT "$ENV{CMAKE_PREFIX_PATH}" TO_CMAKE_PATH_LIST _gtest_env_prefixes NORMALIZE)
        list(APPEND _gtest_search_roots ${_gtest_env_prefixes})
    endif()
    if(DEFINED CMAKE_INSTALL_PREFIX AND NOT "${CMAKE_INSTALL_PREFIX}" STREQUAL "")
        list(APPEND _gtest_search_roots "${CMAKE_INSTALL_PREFIX}")
    endif()
    if(DEFINED CMAKE_SYSTEM_PREFIX_PATH AND NOT "${CMAKE_SYSTEM_PREFIX_PATH}" STREQUAL "")
        list(APPEND _gtest_search_roots ${CMAKE_SYSTEM_PREFIX_PATH})
    endif()
    list(REMOVE_DUPLICATES _gtest_search_roots)

    set(_gtest_path_suffixes
        "lib/${CMAKE_LIBRARY_ARCHITECTURE}/cmake/GTest"
        lib/cmake/GTest lib64/cmake/GTest share/cmake/GTest share/gtest cmake/GTest
    )
    foreach(_gt_root IN LISTS _gtest_search_roots)
        if("${_gt_root}" STREQUAL "" OR "${_gt_root}" MATCHES "-NOTFOUND$")
            continue()
        endif()
        unset(_ASTROLABE_GTEST_CAND)
        find_path(_ASTROLABE_GTEST_CAND NAMES GTestConfig.cmake
            PATHS "${_gt_root}"
            PATH_SUFFIXES ${_gtest_path_suffixes}
            NO_DEFAULT_PATH
            NO_CACHE
        )
        if(_ASTROLABE_GTEST_CAND AND EXISTS "${_ASTROLABE_GTEST_CAND}/GTestTargets.cmake")
            file(READ "${_ASTROLABE_GTEST_CAND}/GTestTargets.cmake" _gtest_targets_txt)
            if(_gtest_targets_txt MATCHES "GTest::gmock_main")
                if(DEFINED GTest_DIR AND NOT "${GTest_DIR}" STREQUAL "${_ASTROLABE_GTEST_CAND}")
                    unset(GTest_DIR)
                    unset(GTest_DIR CACHE)
                endif()
                find_package(GTest 1.14 CONFIG QUIET PATHS "${_ASTROLABE_GTEST_CAND}" NO_DEFAULT_PATH)
                if(GTest_FOUND AND TARGET GTest::gmock_main)
                    break()
                endif()
            endif()
        endif()
    endforeach()
endif()

if(NOT GTest_FOUND OR NOT TARGET GTest::gmock_main)
    set(INSTALL_GTEST OFF CACHE BOOL "Disable GTest installation in CPack" FORCE)
    set(BUILD_GMOCK ON CACHE BOOL "Build GMock alongside GTest" FORCE)
    set(gtest_force_shared_crt ON CACHE BOOL "Use shared CRT on Windows MSVC" FORCE)

    FetchContent_Declare(
        googletest
        URL https://github.com/google/googletest/releases/download/v1.15.2/googletest-1.15.2.tar.gz
        URL_HASH SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        SYSTEM
    )
    FetchContent_MakeAvailable(googletest)

    foreach(_gt_target IN ITEMS gtest gtest_main gmock gmock_main)
        if(TARGET ${_gt_target})
            if(NOT MSVC)
                target_compile_options(${_gt_target} PRIVATE -w)
                if(ASTROLABE_ENABLE_TSAN)
                    target_compile_options(${_gt_target} PUBLIC -fsanitize=thread -g -fno-omit-frame-pointer)
                    target_link_options(${_gt_target} PUBLIC -fsanitize=thread)
                endif()
                if(ASTROLABE_ENABLE_ASAN)
                    target_compile_options(${_gt_target} PUBLIC -fsanitize=address,undefined -g -fno-omit-frame-pointer)
                    target_link_options(${_gt_target} PUBLIC -fsanitize=address,undefined)
                endif()
            else()
                target_compile_options(${_gt_target} PRIVATE /w)
                if(ASTROLABE_ENABLE_ASAN)
                    target_compile_options(${_gt_target} PUBLIC /fsanitize=address)
                endif()
            endif()
        endif()
    endforeach()
endif()
