# ---------------------------------------------------------------------------
# Cross-Platform Installer & Packaging Configuration (CPack)
#   - macOS   : Native .pkg (productbuild) + .tar.gz (TGZ)
#   - Linux   : Debian .deb (DEB) + RPM .rpm (RPM) + .tar.gz (TGZ)
#   - Windows : NSIS .exe installer (NSIS) + .zip (ZIP)
# ---------------------------------------------------------------------------
include(GNUInstallDirs)

install(TARGETS astrolabe-host astrolabe-wavegen
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    COMPONENT Runtime
)

install(TARGETS astrolabe_plugin_zigbee
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/astrolabe/plugins
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}/plugins
    COMPONENT Runtime
)

# Install the self-contained C11 Plugin SDK header (external plugins have zero C++ library deps).
install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/include/astrolabe/plugin/plugin_abi.h
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/astrolabe/plugin
    COMPONENT Development
)

install(FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/LICENSE
    ${CMAKE_CURRENT_SOURCE_DIR}/README.md
    ${CMAKE_CURRENT_SOURCE_DIR}/docs/architecture/architecture_en.md
    ${CMAKE_CURRENT_SOURCE_DIR}/docs/architecture/architecture_zh.md
    DESTINATION ${CMAKE_INSTALL_DOCDIR}
    COMPONENT Runtime
)

# macOS productbuild and Windows NSIS require .txt/.rtf/.html extensions for installer dialogs
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE"
    "${CMAKE_CURRENT_BINARY_DIR}/packaging/LICENSE.txt"
    COPYONLY
)
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/README.md"
    "${CMAKE_CURRENT_BINARY_DIR}/packaging/README.txt"
    COPYONLY
)

# CPack Metadata
set(CPACK_PACKAGE_NAME "Astrolabe")
set(CPACK_PACKAGE_VENDOR "Astrolabe RF")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "High-Performance C++23 SDR Manufacturing RF Test Host")
set(CPACK_PACKAGE_DESCRIPTION "Cross-platform C++23 SDR Manufacturing RF Test Host for Ettus USRP (B200/X410) with SCPI/HiSLIP control, embedded offline Web Console (:8080), zero-restart calibration hot-reload, SigMF waveform engine, GPRF, Bluetooth BR/EDR/BLE, Wi-Fi 4/5/6/7, 3GPP LTE, and 5G NR (FR1).")
set(CPACK_PACKAGE_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(CPACK_PACKAGE_VERSION_MINOR ${PROJECT_VERSION_MINOR})
set(CPACK_PACKAGE_VERSION_PATCH ${PROJECT_VERSION_PATCH})
set(CPACK_RESOURCE_FILE_LICENSE "${CMAKE_CURRENT_BINARY_DIR}/packaging/LICENSE.txt")
set(CPACK_RESOURCE_FILE_README "${CMAKE_CURRENT_BINARY_DIR}/packaging/README.txt")
set(CPACK_PACKAGE_INSTALL_DIRECTORY "Astrolabe")
set(CPACK_STRIP_FILES TRUE)

# Platform-specific installer generators
if(APPLE)
    set(CPACK_GENERATOR "productbuild;TGZ")
    set(CPACK_PACKAGING_INSTALL_PREFIX "/usr/local")
    set(CPACK_PRODUCTBUILD_IDENTIFIER "io.astrolabe.rfhost")
elseif(WIN32)
    set(CPACK_GENERATOR "NSIS;ZIP")
    set(CPACK_NSIS_DISPLAY_NAME "Astrolabe RF Test Host")
    set(CPACK_NSIS_PACKAGE_NAME "Astrolabe")
    set(CPACK_NSIS_MODIFY_PATH ON)
    set(CPACK_NSIS_ENABLE_UNINSTALL_BEFORE_INSTALL ON)
else()
    # Linux: .deb, .rpm, and portable .tar.gz
    set(CPACK_GENERATOR "DEB;RPM;TGZ")
    set(CPACK_PACKAGING_INSTALL_PREFIX "/usr")
    set(CPACK_DEBIAN_PACKAGE_MAINTAINER "Astrolabe Contributors")
    set(CPACK_DEBIAN_PACKAGE_SECTION "science")
    set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
    set(CPACK_DEBIAN_FILE_NAME DEB-DEFAULT)
    set(CPACK_RPM_PACKAGE_LICENSE "GPL-3.0-or-later")
    set(CPACK_RPM_PACKAGE_GROUP "Applications/Engineering")
    set(CPACK_RPM_FILE_NAME RPM-DEFAULT)
endif()

set(CPACK_COMPONENTS_ALL Runtime Development)
set(CPACK_COMPONENT_RUNTIME_DISPLAY_NAME "Astrolabe Host & Wavegen Tools")
set(CPACK_COMPONENT_RUNTIME_DESCRIPTION "SCPI/HiSLIP RF Test Host with Embedded Offline Web Console (astrolabe-host) and Waveform CLI (astrolabe-wavegen)")
set(CPACK_COMPONENT_RUNTIME_REQUIRED ON)
set(CPACK_COMPONENT_DEVELOPMENT_DISPLAY_NAME "C-ABI Plugin SDK Header")
set(CPACK_COMPONENT_DEVELOPMENT_DESCRIPTION "Versioned C11 ABI header (plugin_abi.h) for developing standalone external Astrolabe standard plugins")

include(CPack)
