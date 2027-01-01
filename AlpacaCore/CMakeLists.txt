cmake_minimum_required(VERSION 3.20)

# Read version from workspace VERSION file: project() takes the numeric part
# (ALPACABRIDGE_BASE_VERSION), the version defines below keep the full string
# (ALPACABRIDGE_VERSION, 5.0.0~beta1 for a beta).
include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/AlpacaBridgeVersion.cmake")
alpacabridge_read_version("${CMAKE_CURRENT_SOURCE_DIR}/../VERSION")

project(AlpacaCore VERSION ${ALPACABRIDGE_BASE_VERSION} LANGUAGES CXX)

# Expose the workspace version (from the VERSION file) to all AlpacaCore targets,
# including the per-vendor driver libraries added via add_subdirectory below, so
# that DriverVersion reflects the AlpacaBridge release instead of a hardcoded value.
# Directory-scoped so it reaches every target created after this point.
add_compile_definitions(ALPACACORE_VERSION="${ALPACABRIDGE_VERSION}")

# C++20 required
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build options
option(ALPACACORE_BUILD_TESTS "Build unit tests" ON)
option(ALPACACORE_ENABLE_ALL_VENDORS "Enable all vendor drivers" ON)
option(ALPACACORE_ENABLE_ZWO "Enable ZWO vendor support" OFF)
option(ALPACACORE_ENABLE_QHY "Enable QHY vendor support" OFF)
option(ALPACACORE_ENABLE_IOPTRON "Enable iOptron vendor support" OFF)
option(ALPACACORE_ENABLE_SYNSCAN "Enable SynScan vendor support" OFF)
option(ALPACACORE_ENABLE_SKYWATCHER "Enable SkyWatcher motor controller vendor support" OFF)
option(ALPACACORE_ENABLE_ONSTEP "Enable OnStep vendor support" OFF)
option(ALPACACORE_ENABLE_WEEWX "Enable WeeWX vendor support" OFF)
option(ALPACACORE_ENABLE_OPENMETEO "Enable Open-Meteo vendor support" OFF)
option(ALPACACORE_ENABLE_OPENWEATHER "Enable OpenWeather vendor support" OFF)
option(ALPACACORE_ENABLE_ALLSKY "Enable the allsky camera cloud cover (ObservingConditions from a published JPEG)" OFF)
option(ALPACACORE_ENABLE_REMOTEALPACA "Enable the remotealpaca upstream Alpaca client (decision 0023)" OFF)
option(ALPACACORE_ENABLE_GEMINI "Enable Gemini vendor support (focuser, flat panel)" OFF)
option(ALPACACORE_ENABLE_SVBONY "Enable SVBONY vendor support" OFF)
# The SV241 power box and the SV242 focuser speak a serial protocol and need no SDK, so they build on any Linux,
# apart from the arm64-only camera SDK above.
option(ALPACACORE_ENABLE_SVBONY_POWER "Enable SVBONY SV241 power box (Switch) support" OFF)
option(ALPACACORE_ENABLE_SVBONY_FOCUSER "Enable SVBONY SV242 focuser support" OFF)
option(ALPACACORE_ENABLE_CELESTRON "Enable Celestron NexStar vendor support" OFF)
option(ALPACACORE_ENABLE_BISQUE "Enable Bisque/Paramount (TheSkyX) telescope support" OFF)
option(ALPACACORE_ENABLE_TOUPTEK "Enable ToupTek vendor support" OFF)
option(ALPACACORE_ENABLE_ALTAIR "Enable Altair Astro camera support (requires ALPACACORE_ENABLE_TOUPTEK)" OFF)
option(ALPACACORE_ENABLE_PLAYERONE "Enable Player One vendor support" OFF)

# arm64 test builds put every function and object in its own section, so alpacacore_tests can drop the unused ones
# at link time (tests/CMakeLists.txt). The all-vendors, coverage-instrumented alpacacore_tests carries about 136 MB of
# .text on arm64, past the +/-128 MiB reach of a direct call (R_AARCH64_CALL26); adding the PrimaLuceLab tests made
# CI's link fail with "relocation truncated to fit" while upstream main still linked. With unused sections gone the
# binary is 2.5 MB smaller than main's. Directory-scoped, before the vendor libraries, so it reaches all of them; the
# .deb builds with tests off and is not changed.
if(ALPACACORE_BUILD_TESTS AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    add_compile_options(-ffunction-sections -fdata-sections)
endif()
option(ALPACACORE_ENABLE_WANDERERASTRO "Enable WandererAstro CoverCalibrator vendor support" OFF)
option(ALPACACORE_ENABLE_ASTROASIS "Enable Astroasis Oasis Focuser vendor support" OFF)
option(ALPACACORE_ENABLE_ALNITAK "Enable Alnitak protocol flat panel and dust cover (CoverCalibrator) vendor support" OFF)
option(ALPACACORE_ENABLE_DEEPSKYDAD "Enable Deep Sky Dad flat panel (CoverCalibrator) vendor support" OFF)
option(ALPACACORE_ENABLE_PEGASUSASTRO "Enable Pegasus Astro Falcon Rotator v2 vendor support" OFF)
option(ALPACACORE_ENABLE_PRIMALUCELAB "Enable PrimaLuceLab ESATTO / SESTO SENSO 3 focuser and ARCO rotator support" OFF)
option(ALPACACORE_ENABLE_RAINBOWASTRO "Enable Rainbow Astro RST/MC mount (Telescope) vendor support" OFF)
option(ALPACACORE_ENABLE_GPHOTO "Enable libgphoto2 DSLR/mirrorless camera vendor support" OFF)
option(ALPACACORE_ENABLE_JACKERY "Jackery Explorer power stations over Bluetooth LE (links libsystemd)" OFF)
option(ALPACACORE_ENABLE_CONDITIONS "Enable the conditions safety monitor (rules over ObservingConditions devices)" OFF)
# The gphoto driver links the bundled libgphoto2 built by
# scripts/build_bundled_gphoto.sh from AlpacaCore/external/libgphoto2/. PREFIX is
# where the library lives (and is loaded from) at run time; STAGE is a DESTDIR
# root prepended only to find its headers and .so files at build time.
set(ALPACACORE_GPHOTO_PREFIX "/usr/lib/alpacabridge/libgphoto2" CACHE PATH
    "Install prefix of the bundled libgphoto2 (run-time location)")
set(ALPACACORE_GPHOTO_STAGE "" CACHE PATH
    "DESTDIR root of a staged bundled libgphoto2 (build-time lookup only; empty = the real prefix)")

# If ALPACACORE_ENABLE_ALL_VENDORS is set, enable all implemented vendor drivers
# Note: Only enable vendors that are actually implemented (have source files)
if(ALPACACORE_ENABLE_ALL_VENDORS)
    set(ALPACACORE_ENABLE_ZWO ON)
    set(ALPACACORE_ENABLE_QHY ON)
    set(ALPACACORE_ENABLE_IOPTRON ON)
    set(ALPACACORE_ENABLE_SYNSCAN ON)
    set(ALPACACORE_ENABLE_SKYWATCHER ON)
    set(ALPACACORE_ENABLE_ONSTEP ON)
    set(ALPACACORE_ENABLE_WEEWX ON)
    set(ALPACACORE_ENABLE_OPENMETEO ON)
    set(ALPACACORE_ENABLE_OPENWEATHER ON)
    set(ALPACACORE_ENABLE_ALLSKY ON)
    set(ALPACACORE_ENABLE_REMOTEALPACA ON)
    set(ALPACACORE_ENABLE_GEMINI ON)
    set(ALPACACORE_ENABLE_SVBONY ON)
    set(ALPACACORE_ENABLE_SVBONY_POWER ON)
    set(ALPACACORE_ENABLE_SVBONY_FOCUSER ON)
    set(ALPACACORE_ENABLE_CELESTRON ON)
    set(ALPACACORE_ENABLE_BISQUE ON)
    set(ALPACACORE_ENABLE_TOUPTEK ON)
    set(ALPACACORE_ENABLE_ALTAIR ON)
    set(ALPACACORE_ENABLE_PLAYERONE ON)
    set(ALPACACORE_ENABLE_WANDERERASTRO ON)
    set(ALPACACORE_ENABLE_ASTROASIS ON)
    set(ALPACACORE_ENABLE_ALNITAK ON)
    set(ALPACACORE_ENABLE_DEEPSKYDAD ON)
    set(ALPACACORE_ENABLE_PEGASUSASTRO ON)
    set(ALPACACORE_ENABLE_PRIMALUCELAB ON)
    set(ALPACACORE_ENABLE_RAINBOWASTRO ON)
    set(ALPACACORE_ENABLE_GPHOTO ON)
    set(ALPACACORE_ENABLE_JACKERY ON)
    set(ALPACACORE_ENABLE_CONDITIONS ON)
endif()

# Compiler warnings (Linux)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)

# Include directories
include_directories(include)

# Core library sources
set(ALPACACORE_CORE_SOURCES
    src/core/alpaca_defs.cpp
    src/core/device_capabilities.cpp
    src/core/util/logging.cpp
    src/core/util/error_handling.cpp
    src/core/util/host_clock.cpp
    src/core/util/units.cpp
    src/core/util/device_location_store.cpp
    src/core/util/atomic_file.cpp
    src/core/util/flat_number_file.cpp
    src/core/util/power_port_state_store.cpp
    src/core/util/soft_pwm_ports.cpp
    src/core/util/http_weather_driver.cpp
    src/core/util/rotator_sync_offset_store.cpp
    src/core/util/unique_id.cpp
    src/core/util/lock_gate.cpp
    src/core/util/thermal_camera_choice.cpp
    src/catalog/device_config.cpp
    src/catalog/device_catalog.cpp
    src/catalog/attached_devices.cpp
)

# Management sources
set(ALPACACORE_MANAGEMENT_SOURCES
    src/management/device_registry.cpp
)

# Create the main library
add_library(alpacacore STATIC
    ${ALPACACORE_CORE_SOURCES}
    ${ALPACACORE_MANAGEMENT_SOURCES}
)

target_include_directories(alpacacore PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# Create namespace alias for consistent target naming
add_library(AlpacaCore::alpacacore ALIAS alpacacore)

# The libcurl implementation of util::HttpClient, the one outbound HTTP seam a
# vendor uses (decision 0023, issue #1753). Its own library so alpacacore keeps
# no curl dependency: only a vendor that speaks HTTP (WeeWX, OpenWeather, Open-Meteo) links it. Built
# whenever libcurl is found; a vendor that needs it requires it.
find_package(CURL QUIET)
if(CURL_FOUND)
    add_library(alpacacore_http_client STATIC src/core/util/http_client.cpp)
    target_link_libraries(alpacacore_http_client PUBLIC alpacacore PRIVATE CURL::libcurl)
endif()

# Built-in descriptor composition (open-astro#710): which vendor descriptors this
# build registers. Kept out of alpacacore so the core links no vendor library and
# the dependency runs one way: alpacacore <- alpacacore_<vendor> <- alpacacore_builtins.
# Every vendor schema half (src/vendors/<vendor>/<vendor>_schema.cpp) compiles here,
# in every build; the vendor links and ALPACACORE_ENABLE_<VENDOR> definitions for
# register_builtin_factories() are added per vendor below.
add_library(alpacacore_builtins STATIC
    src/catalog/builtin_catalog.cpp
    src/vendors/alnitak/alnitak_schema.cpp
    src/vendors/altair/altair_schema.cpp
    src/vendors/astroasis/astroasis_schema.cpp
    src/vendors/deepskydad/deepskydad_schema.cpp
    src/vendors/pegasusastro/pegasusastro_schema.cpp
    src/vendors/primalucelab/primalucelab_schema.cpp
    src/vendors/rainbowastro/rainbowastro_schema.cpp
    src/vendors/skywatcher/skywatcher_schema.cpp
    src/vendors/weewx/weewx_schema.cpp
    src/vendors/openmeteo/openmeteo_schema.cpp
    src/vendors/openweather/openweather_schema.cpp
    src/vendors/allsky/allsky_schema.cpp
    src/vendors/remotealpaca/remotealpaca_schema.cpp
    src/vendors/svbony/svbony_schema.cpp
    src/vendors/gphoto/gphoto_schema.cpp
    src/vendors/playerone/playerone_schema.cpp
    src/vendors/bisque/bisque_schema.cpp
    src/vendors/onstep/onstep_schema.cpp
    src/vendors/celestron/celestron_schema.cpp
    src/vendors/synscan/synscan_schema.cpp
    src/vendors/qhy/qhy_schema.cpp
    src/vendors/touptek/touptek_schema.cpp
    src/vendors/gemini/gemini_schema.cpp
    src/vendors/wandererastro/wandererastro_schema.cpp
    src/vendors/zwo/zwo_schema.cpp
    src/vendors/ioptron/ioptron_schema.cpp
    src/vendors/jackery/jackery_schema.cpp
    src/vendors/conditions/conditions_schema.cpp
)
target_link_libraries(alpacacore_builtins PUBLIC alpacacore)
add_library(AlpacaCore::alpacacore_builtins ALIAS alpacacore_builtins)

# Vendor support (conditional)
# Only add subdirectories for vendors that are actually implemented
# Check if CMakeLists.txt exists and is not empty before adding
if(ALPACACORE_ENABLE_ZWO)
    add_subdirectory(src/vendors/zwo)
    if(TARGET alpacacore_zwo)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_zwo)
        # Guards the ZWO registrations in register_builtin_factories(), the dew heater's
        # thermal camera lister among them.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_ZWO)
    endif()
endif()

if(ALPACACORE_ENABLE_QHY)
    add_subdirectory(src/vendors/qhy)
    if(TARGET alpacacore_qhy)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_qhy)
        # register_builtin_factories() guards its QHY factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_QHY)
    endif()
endif()

if(ALPACACORE_ENABLE_IOPTRON)
    add_subdirectory(src/vendors/ioptron)
    if(TARGET alpacacore_ioptron)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_ioptron)
        # register_builtin_factories() guards its iOptron factory behind this macro; the
        # schema's gpioChip check follows the second (the PowerBox needs libgpiod).
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_IOPTRON)
        if(ALPACACORE_IOPTRON_POWERBOX)
            target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_IOPTRON_POWERBOX)
        endif()
    endif()
endif()

if(ALPACACORE_ENABLE_SYNSCAN)
    add_subdirectory(src/vendors/synscan)
    if(TARGET alpacacore_synscan)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_synscan)
        # register_builtin_factories() guards its SynScan factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_SYNSCAN)
    endif()
endif()

if(ALPACACORE_ENABLE_SKYWATCHER)
    add_subdirectory(src/vendors/skywatcher)
    if(TARGET alpacacore_skywatcher)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_skywatcher)
        # Guards the Sky-Watcher factory registration in register_builtin_factories(),
        # as for Astroasis below.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_SKYWATCHER)
    endif()
endif()

if(ALPACACORE_ENABLE_ONSTEP)
    add_subdirectory(src/vendors/onstep)
    if(TARGET alpacacore_onstep)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_onstep)
        # register_builtin_factories() guards its OnStep factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_ONSTEP)
    endif()
endif()

if(ALPACACORE_ENABLE_WEEWX)
    add_subdirectory(src/vendors/weewx)
    if(TARGET alpacacore_weewx)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_weewx)
        # register_builtin_factories() (src/catalog/builtin_catalog.cpp) guards its
        # WeeWX factory registration behind this macro. Without it the
        # registration compiles empty even though alpacacore_weewx links fine.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_WEEWX)
    endif()
endif()

if(ALPACACORE_ENABLE_OPENMETEO)
    add_subdirectory(src/vendors/openmeteo)
    if(TARGET alpacacore_openmeteo)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_openmeteo)
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_OPENMETEO)
    endif()
endif()

if(ALPACACORE_ENABLE_OPENWEATHER)
    add_subdirectory(src/vendors/openweather)
    if(TARGET alpacacore_openweather)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_openweather)
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_OPENWEATHER)
    endif()
endif()

# Allsky camera cloud cover from the camera's published JPEG (issue #3761).
if(ALPACACORE_ENABLE_ALLSKY)
    add_subdirectory(src/vendors/allsky)
    if(TARGET alpacacore_allsky)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_allsky)
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_ALLSKY)
    endif()
endif()

# The remotealpaca proxied devices over the upstream Alpaca client (issue #1753).
if(ALPACACORE_ENABLE_REMOTEALPACA)
    add_subdirectory(src/vendors/remotealpaca)
    if(TARGET alpacacore_remotealpaca)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_remotealpaca)
        # register_builtin_factories() guards its remotealpaca factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_REMOTEALPACA)
    endif()
endif()

if(ALPACACORE_ENABLE_GEMINI)
    add_subdirectory(src/vendors/gemini)
    if(TARGET alpacacore_gemini)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_gemini)
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_GEMINI)
    endif()
endif()

# Jackery Explorer power stations over Bluetooth LE through BlueZ (decision 0028); links libsystemd PRIVATE.
if(ALPACACORE_ENABLE_JACKERY)
    add_subdirectory(src/vendors/jackery)
    if(TARGET alpacacore_jackery)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_jackery)
        # register_builtin_factories() guards its Jackery factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_JACKERY)
    endif()
endif()

# The conditions safety monitor: rules over this bridge's own ObservingConditions devices (issue #3631).
if(ALPACACORE_ENABLE_CONDITIONS)
    add_subdirectory(src/vendors/conditions)
    if(TARGET alpacacore_conditions)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_conditions)
        # register_builtin_factories() guards its conditions factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_CONDITIONS)
    endif()
endif()

if(ALPACACORE_ENABLE_WANDERERASTRO)
    add_subdirectory(src/vendors/wandererastro)
    if(TARGET alpacacore_wandererastro)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_wandererastro)
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_WANDERERASTRO)
    endif()
endif()

if(ALPACACORE_ENABLE_SVBONY OR ALPACACORE_ENABLE_SVBONY_POWER OR ALPACACORE_ENABLE_SVBONY_FOCUSER)
    add_subdirectory(src/vendors/svbony)
    if(TARGET alpacacore_svbony)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_svbony)
        # register_builtin_factories() guards its SVBONY factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_SVBONY)
    endif()
    if(TARGET alpacacore_svbony_power)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_svbony_power)
        # register_builtin_factories() guards its SV241 factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_SVBONY_POWER)
    endif()
    if(TARGET alpacacore_svbony_focuser)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_svbony_focuser)
        # register_builtin_factories() guards its SV242 factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_SVBONY_FOCUSER)
    endif()
endif()

if(ALPACACORE_ENABLE_GPHOTO)
    add_subdirectory(src/vendors/gphoto)
    if(TARGET alpacacore_gphoto)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_gphoto)
        # register_builtin_factories() guards its gphoto factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_GPHOTO)
    endif()
endif()

if(ALPACACORE_ENABLE_CELESTRON)
    add_subdirectory(src/vendors/celestron)
    if(TARGET alpacacore_celestron)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_celestron)
        # register_builtin_factories() guards its Celestron factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_CELESTRON)
    endif()
endif()

if(ALPACACORE_ENABLE_BISQUE)
    add_subdirectory(src/vendors/bisque)
    if(TARGET alpacacore_bisque)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_bisque)
        # register_builtin_factories() guards its Bisque factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_BISQUE)
    endif()
endif()

if(ALPACACORE_ENABLE_TOUPTEK)
    add_subdirectory(src/vendors/touptek)
    if(TARGET alpacacore_touptek)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_touptek)
        # register_builtin_factories() guards its ToupTek factory and the thermal switch's
        # camera lister behind this macro;
        # the schema's gpioChip check and the StellaVita factory follow the second.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_TOUPTEK)
        if(ALPACACORE_TOUPTEK_STELLAVITA)
            target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_TOUPTEK_STELLAVITA)
        endif()
    endif()
endif()

# Altair runs on the ToupTek camera driver, so it comes after ToupTek and its
# CMakeLists refuses to configure without alpacacore_touptek.
if(ALPACACORE_ENABLE_ALTAIR)
    add_subdirectory(src/vendors/altair)
    if(TARGET alpacacore_altair)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_altair)
        # Guards the Altair factory registration in register_builtin_factories(),
        # as for Astroasis below.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_ALTAIR)
    endif()
endif()

if(ALPACACORE_ENABLE_PLAYERONE)
    add_subdirectory(src/vendors/playerone)
    if(TARGET alpacacore_playerone)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_playerone)
        # register_builtin_factories() guards its Player One factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_PLAYERONE)
    endif()
endif()

if(ALPACACORE_ENABLE_PRIMALUCELAB)
    add_subdirectory(src/vendors/primalucelab)
    if(TARGET alpacacore_primalucelab)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_primalucelab)
        # register_builtin_factories() guards its PrimaLuceLab factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_PRIMALUCELAB)
    endif()
endif()

if(ALPACACORE_ENABLE_RAINBOWASTRO)
    add_subdirectory(src/vendors/rainbowastro)
    if(TARGET alpacacore_rainbowastro)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_rainbowastro)
        # register_builtin_factories() guards its Rainbow Astro factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_RAINBOWASTRO)
    endif()
endif()

if(ALPACACORE_ENABLE_ASTROASIS)
    add_subdirectory(src/vendors/astroasis)
    if(TARGET alpacacore_astroasis)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_astroasis)
        # register_builtin_factories() (src/catalog/builtin_catalog.cpp) guards its
        # Astroasis factory registration behind this macro. Without it the
        # registration compiles empty even though alpacacore_astroasis links fine.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_ASTROASIS)
    endif()
endif()

if(ALPACACORE_ENABLE_ALNITAK)
    add_subdirectory(src/vendors/alnitak)
    if(TARGET alpacacore_alnitak)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_alnitak)
        # register_builtin_factories() guards its Alnitak factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_ALNITAK)
    endif()
endif()

if(ALPACACORE_ENABLE_DEEPSKYDAD)
    add_subdirectory(src/vendors/deepskydad)
    if(TARGET alpacacore_deepskydad)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_deepskydad)
        # register_builtin_factories() guards its Deep Sky Dad factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_DEEPSKYDAD)
    endif()
endif()

if(ALPACACORE_ENABLE_PEGASUSASTRO)
    add_subdirectory(src/vendors/pegasusastro)
    if(TARGET alpacacore_pegasusastro)
        target_link_libraries(alpacacore_builtins PRIVATE alpacacore_pegasusastro)
        # register_builtin_factories() guards its Pegasus Astro factory behind this macro.
        target_compile_definitions(alpacacore_builtins PRIVATE ALPACACORE_ENABLE_PEGASUSASTRO)
    endif()
endif()

# Custom target to clean everything including CMake cache
# Usage: cmake --build . --target alpacacore-clean-all
# Note: Named with project prefix to avoid conflicts when used as subdirectory
if(NOT TARGET alpacacore-clean-all)
    add_custom_target(alpacacore-clean-all
        COMMAND ${CMAKE_COMMAND} --build . --target clean
        COMMAND ${CMAKE_COMMAND} -E remove_directory ${CMAKE_BINARY_DIR}/CMakeFiles
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/CMakeCache.txt
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/cmake_install.cmake
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/Makefile
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/CTestTestfile.cmake
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/DartConfiguration.tcl
        COMMAND ${CMAKE_COMMAND} -E remove_directory ${CMAKE_BINARY_DIR}/Testing
        COMMENT "Cleaning all AlpacaCore build files and CMake cache"
    )
    # Only create alias when building standalone (not as subdirectory)
    if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND NOT TARGET clean-all)
        add_custom_target(clean-all ALIAS alpacacore-clean-all)
    endif()
endif()

# Tests
if(ALPACACORE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Examples
add_subdirectory(examples)

# Installation
install(TARGETS alpacacore
    EXPORT AlpacaCoreTargets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)

install(TARGETS alpacacore_builtins
    EXPORT AlpacaCoreTargets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)

if(TARGET alpacacore_http_client)
    install(TARGETS alpacacore_http_client
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

# Install vendor libraries if they exist
if(ALPACACORE_ENABLE_ZWO AND TARGET alpacacore_zwo)
    install(TARGETS alpacacore_zwo
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_QHY AND TARGET alpacacore_qhy)
    install(TARGETS alpacacore_qhy
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_IOPTRON AND TARGET alpacacore_ioptron)
    install(TARGETS alpacacore_ioptron
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_SYNSCAN AND TARGET alpacacore_synscan)
    install(TARGETS alpacacore_synscan
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_SKYWATCHER AND TARGET alpacacore_skywatcher)
    install(TARGETS alpacacore_skywatcher
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_ONSTEP AND TARGET alpacacore_onstep)
    install(TARGETS alpacacore_onstep
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_WEEWX AND TARGET alpacacore_weewx)
    install(TARGETS alpacacore_weewx
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_OPENMETEO AND TARGET alpacacore_openmeteo)
    install(TARGETS alpacacore_openmeteo
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()
if(ALPACACORE_ENABLE_OPENWEATHER AND TARGET alpacacore_openweather)
    install(TARGETS alpacacore_openweather
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()
if(ALPACACORE_ENABLE_ALLSKY AND TARGET alpacacore_allsky)
    install(TARGETS alpacacore_allsky
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_REMOTEALPACA AND TARGET alpacacore_remotealpaca)
    install(TARGETS alpacacore_remotealpaca
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_GEMINI AND TARGET alpacacore_gemini)
    install(TARGETS alpacacore_gemini
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_JACKERY AND TARGET alpacacore_jackery)
    install(TARGETS alpacacore_jackery
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()
if(ALPACACORE_ENABLE_CONDITIONS AND TARGET alpacacore_conditions)
    install(TARGETS alpacacore_conditions
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_WANDERERASTRO AND TARGET alpacacore_wandererastro)
    install(TARGETS alpacacore_wandererastro
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_PRIMALUCELAB AND TARGET alpacacore_primalucelab)
    install(TARGETS alpacacore_primalucelab
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_RAINBOWASTRO AND TARGET alpacacore_rainbowastro)
    install(TARGETS alpacacore_rainbowastro
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_ASTROASIS AND TARGET alpacacore_astroasis)
    install(TARGETS alpacacore_astroasis
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_ALNITAK AND TARGET alpacacore_alnitak)
    install(TARGETS alpacacore_alnitak
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_DEEPSKYDAD AND TARGET alpacacore_deepskydad)
    install(TARGETS alpacacore_deepskydad
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_PEGASUSASTRO AND TARGET alpacacore_pegasusastro)
    install(TARGETS alpacacore_pegasusastro
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_SVBONY AND TARGET alpacacore_svbony)
    install(TARGETS alpacacore_svbony
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_SVBONY_POWER AND TARGET alpacacore_svbony_power)
    install(TARGETS alpacacore_svbony_power
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_SVBONY_FOCUSER AND TARGET alpacacore_svbony_focuser)
    install(TARGETS alpacacore_svbony_focuser
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_GPHOTO AND TARGET alpacacore_gphoto)
    install(TARGETS alpacacore_gphoto
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_CELESTRON AND TARGET alpacacore_celestron)
    install(TARGETS alpacacore_celestron
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_BISQUE AND TARGET alpacacore_bisque)
    install(TARGETS alpacacore_bisque
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_TOUPTEK AND TARGET alpacacore_touptek)
    install(TARGETS alpacacore_touptek
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_ALTAIR AND TARGET alpacacore_altair)
    install(TARGETS alpacacore_altair
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

if(ALPACACORE_ENABLE_PLAYERONE AND TARGET alpacacore_playerone)
    install(TARGETS alpacacore_playerone
        EXPORT AlpacaCoreTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
endif()

install(DIRECTORY include/alpacacore
    DESTINATION include
    FILES_MATCHING PATTERN "*.h"
)

install(EXPORT AlpacaCoreTargets
    FILE AlpacaCoreTargets.cmake
    NAMESPACE AlpacaCore::
    DESTINATION lib/cmake/AlpacaCore
)
