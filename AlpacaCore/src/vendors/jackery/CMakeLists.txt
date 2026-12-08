cmake_minimum_required(VERSION 3.20)

# Jackery Explorer power stations over Bluetooth LE through BlueZ on the system D-Bus (decision 0028). No vendor SDK:
# the protocol was read from the Jackery Android app; the only library is libsystemd's sd-bus, already a
# Build-Depends (libsystemd-dev).
set(JACKERY_SOURCES
    jackery_protocol.cpp
    jackery_bluez_link.cpp
    jackery_protocol_wrapper.cpp
    jackery_safetymonitor_driver.cpp
    jackery_switch_driver.cpp
    jackery_catalog.cpp
)

add_library(alpacacore_jackery STATIC ${JACKERY_SOURCES})

target_include_directories(alpacacore_jackery PRIVATE
    ${CMAKE_SOURCE_DIR}/include
)

find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
# The distinct JACKERY_SYSTEMD prefix keeps clear of AlpacaHTTP's SYSTEMD variables and target.
pkg_check_modules(JACKERY_SYSTEMD REQUIRED IMPORTED_TARGET libsystemd)

# Base drivers, logging and AsyncConnectable live in alpacacore; this vendor links down to it, never the reverse
# (open-astro#710). libsystemd stays PRIVATE to this library: only jackery_bluez_link.cpp includes
# <systemd/sd-bus.h> (decision 0028 rule 2).
target_link_libraries(alpacacore_jackery PRIVATE alpacacore Threads::Threads PkgConfig::JACKERY_SYSTEMD)

# The BlueZ adapter compiles again into alpacacore_jackery_c_api_tests over the fake libsystemd
# (tests/fake_jackery_bluez_bus.cpp; testing instructions, "Vendor wrappers over a fake C library"). INCLUDEDIR, not
# INCLUDE_DIRS: pkg-config strips /usr/include, so INCLUDE_DIRS is usually empty, which the test helper refuses.
set_target_properties(alpacacore_jackery PROPERTIES
    ALPACACORE_SDK_WRAPPER_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/jackery_bluez_link.cpp"
    ALPACACORE_SDK_INCLUDE_DIRS "${JACKERY_SYSTEMD_INCLUDEDIR}")
