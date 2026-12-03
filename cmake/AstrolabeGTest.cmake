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
    find_package(GTest 1.14 CONFIG QUIET)
endif()

if(NOT GTest_FOUND)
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
            endif()
        endif()
    endforeach()
endif()
