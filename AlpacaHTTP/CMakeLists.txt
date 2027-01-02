cmake_minimum_required(VERSION 3.18)

# Read version from workspace VERSION file: project() takes the numeric part
# (ALPACABRIDGE_BASE_VERSION), the version defines below keep the full string
# (ALPACABRIDGE_VERSION, 5.0.0~beta1 for a beta).
include("${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore/cmake/AlpacaBridgeVersion.cmake")
alpacabridge_read_version("${CMAKE_CURRENT_SOURCE_DIR}/../VERSION")

project(AlpacaHTTP VERSION ${ALPACABRIDGE_BASE_VERSION} LANGUAGES CXX)

# Git branch/commit for the running build, shown in the web UI so a dev build
# checked out on a feature branch doesn't read as an official release
# (VERSION stays a static release number regardless of what's checked out).
find_package(Git QUIET)
set(ALPACAHTTP_GIT_BRANCH "unknown")
set(ALPACAHTTP_GIT_COMMIT "unknown")
set(ALPACAHTTP_GIT_DIRTY "0")
if(GIT_FOUND AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../.git")
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse --abbrev-ref HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE ALPACAHTTP_GIT_BRANCH
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    execute_process(
        COMMAND ${GIT_EXECUTABLE} rev-parse --short HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE ALPACAHTTP_GIT_COMMIT
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    execute_process(
        COMMAND ${GIT_EXECUTABLE} diff --quiet HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        RESULT_VARIABLE ALPACAHTTP_GIT_DIRTY_RESULT
        ERROR_QUIET
    )
    if(NOT ALPACAHTTP_GIT_DIRTY_RESULT EQUAL 0)
        set(ALPACAHTTP_GIT_DIRTY "1")
    endif()
    if(ALPACAHTTP_GIT_BRANCH STREQUAL "")
        set(ALPACAHTTP_GIT_BRANCH "unknown")
    endif()
    if(ALPACAHTTP_GIT_COMMIT STREQUAL "")
        set(ALPACAHTTP_GIT_COMMIT "unknown")
    endif()
    # A release build is identified by sitting exactly on a vX.Y.Z tag, not by
    # branch name -- packaging checks out the tag, which is detached HEAD
    # (rev-parse --abbrev-ref HEAD returns literal "HEAD", not "main").
    execute_process(
        COMMAND ${GIT_EXECUTABLE} describe --tags --exact-match --match "v[0-9]*.[0-9]*.[0-9]*" HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        RESULT_VARIABLE ALPACAHTTP_GIT_TAG_RESULT
        OUTPUT_QUIET
        ERROR_QUIET
    )
    if(ALPACAHTTP_GIT_TAG_RESULT EQUAL 0)
        set(ALPACAHTTP_GIT_IS_RELEASE "1")
    else()
        set(ALPACAHTTP_GIT_IS_RELEASE "0")
    endif()

    # Normalize the origin remote to a browsable https://github.com/<owner>/<repo>
    # URL (handles both https and ssh remote forms) so the build badge can link
    # straight to the commit, without hardcoding a fork's own path. The commit
    # and not the branch: a PR head fetched under an arbitrary local name has
    # no matching branch ref on the remote, but the commit object always
    # resolves there (see updateHeaderBuildBadge in web/app.js).
    execute_process(
        COMMAND ${GIT_EXECUTABLE} remote get-url origin
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        OUTPUT_VARIABLE ALPACAHTTP_GIT_REMOTE_RAW
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    set(ALPACAHTTP_GIT_REMOTE_URL "")
    if(ALPACAHTTP_GIT_REMOTE_RAW MATCHES "^git@github\\.com:(.+)$")
        set(ALPACAHTTP_GIT_REMOTE_URL "https://github.com/${CMAKE_MATCH_1}")
    elseif(ALPACAHTTP_GIT_REMOTE_RAW MATCHES "^(https://github\\.com/.+)$")
        set(ALPACAHTTP_GIT_REMOTE_URL "${CMAKE_MATCH_1}")
    endif()
    if(ALPACAHTTP_GIT_REMOTE_URL MATCHES "\\.git$")
        string(REGEX REPLACE "\\.git$" "" ALPACAHTTP_GIT_REMOTE_URL "${ALPACAHTTP_GIT_REMOTE_URL}")
    endif()
endif()
if(NOT DEFINED ALPACAHTTP_GIT_IS_RELEASE)
    set(ALPACAHTTP_GIT_IS_RELEASE "0")
endif()
if(NOT DEFINED ALPACAHTTP_GIT_REMOTE_URL)
    set(ALPACAHTTP_GIT_REMOTE_URL "")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build options
option(ALPACAHTTP_BUILD_TESTS "Build test suite" ON)
option(ALPACAHTTP_BUILD_FUZZERS "Build libFuzzer targets" OFF)
if(ALPACAHTTP_BUILD_FUZZERS AND NOT CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    message(FATAL_ERROR "ALPACAHTTP_BUILD_FUZZERS requires Clang with libFuzzer support")
endif()

# Find dependencies
find_package(nlohmann_json 3.2.0 QUIET)
if(NOT nlohmann_json_FOUND)
    include(FetchContent)
    FetchContent_Declare(
        nlohmann_json
        GIT_REPOSITORY https://github.com/nlohmann/json.git
        GIT_TAG v3.11.3
    )
    FetchContent_MakeAvailable(nlohmann_json)
endif()

# Find AlpacaCore
# Try to find AlpacaCore as a package first, then fall back to subdirectory
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore/CMakeLists.txt")
    # AlpacaCore is in the same workspace
    add_subdirectory(../AlpacaCore ${CMAKE_BINARY_DIR}/AlpacaCore)
    
    # Propagate AlpacaCore vendor targets as compile definitions for AlpacaHTTP
    # This keeps AlpacaHTTP in sync with the drivers that actually built.
    if(TARGET alpacacore_ioptron)
        add_definitions(-DALPACACORE_ENABLE_IOPTRON)
    endif()
    # The iMate PowerBox Switch is only compiled into the iOptron vendor lib
    # when libgpiod (>= 2.0) was available; guard the router branch to match.
    if(ALPACACORE_IOPTRON_POWERBOX)
        add_definitions(-DALPACACORE_IOPTRON_POWERBOX)
    endif()
    if(TARGET alpacacore_synscan)
        add_definitions(-DALPACACORE_ENABLE_SYNSCAN)
    endif()
    if(TARGET alpacacore_skywatcher)
        add_definitions(-DALPACACORE_ENABLE_SKYWATCHER)
    endif()
    if(TARGET alpacacore_onstep)
        add_definitions(-DALPACACORE_ENABLE_ONSTEP)
    endif()
    if(TARGET alpacacore_zwo)
        add_definitions(-DALPACACORE_ENABLE_ZWO)
    endif()
    if(TARGET alpacacore_qhy)
        add_definitions(-DALPACACORE_ENABLE_QHY)
    endif()
    if(TARGET alpacacore_weewx)
        add_definitions(-DALPACACORE_ENABLE_WEEWX)
    endif()
    if(TARGET alpacacore_openmeteo)
        add_definitions(-DALPACACORE_ENABLE_OPENMETEO)
    endif()
    if(TARGET alpacacore_openweather)
        add_definitions(-DALPACACORE_ENABLE_OPENWEATHER)
    endif()
    if(TARGET alpacacore_remotealpaca)
        add_definitions(-DALPACACORE_ENABLE_REMOTEALPACA)
    endif()
    if(TARGET alpacacore_gemini)
        add_definitions(-DALPACACORE_ENABLE_GEMINI)
    endif()
    if(TARGET alpacacore_wandererastro)
        add_definitions(-DALPACACORE_ENABLE_WANDERERASTRO)
    endif()
    if(TARGET alpacacore_svbony)
        add_definitions(-DALPACACORE_ENABLE_SVBONY)
    endif()
    if(TARGET alpacacore_svbony_power)
        add_definitions(-DALPACACORE_ENABLE_SVBONY_POWER)
    endif()
    if(TARGET alpacacore_svbony_focuser)
        add_definitions(-DALPACACORE_ENABLE_SVBONY_FOCUSER)
    endif()
    if(TARGET alpacacore_gphoto)
        add_definitions(-DALPACACORE_ENABLE_GPHOTO)
    endif()
    if(TARGET alpacacore_celestron)
        add_definitions(-DALPACACORE_ENABLE_CELESTRON)
    endif()
    if(TARGET alpacacore_bisque)
        add_definitions(-DALPACACORE_ENABLE_BISQUE)
    endif()
    if(TARGET alpacacore_touptek)
        add_definitions(-DALPACACORE_ENABLE_TOUPTEK)
    endif()
    # The StellaVita Switch is only compiled into the ToupTek vendor lib when
    # libgpiod (>= 2.0) was available; guard the router branch to match.
    if(ALPACACORE_TOUPTEK_STELLAVITA)
        add_definitions(-DALPACACORE_TOUPTEK_STELLAVITA)
    endif()
    if(TARGET alpacacore_playerone)
        add_definitions(-DALPACACORE_ENABLE_PLAYERONE)
    endif()
    if(TARGET alpacacore_astroasis)
        add_definitions(-DALPACACORE_ENABLE_ASTROASIS)
    endif()
    if(TARGET alpacacore_deepskydad)
        add_definitions(-DALPACACORE_ENABLE_DEEPSKYDAD)
    endif()
    if(TARGET alpacacore_pegasusastro)
        add_definitions(-DALPACACORE_ENABLE_PEGASUSASTRO)
    endif()
    if(TARGET alpacacore_primalucelab)
        add_definitions(-DALPACACORE_ENABLE_PRIMALUCELAB)
    endif()
    if(TARGET alpacacore_rainbowastro)
        add_definitions(-DALPACACORE_ENABLE_RAINBOWASTRO)
    endif()
    if(TARGET alpacacore_altair)
        add_definitions(-DALPACACORE_ENABLE_ALTAIR)
    endif()
    if(TARGET alpacacore_jackery)
        add_definitions(-DALPACACORE_ENABLE_JACKERY)
    endif()
    if(TARGET alpacacore_conditions)
        add_definitions(-DALPACACORE_ENABLE_CONDITIONS)
    endif()
    if(TARGET alpacacore_allsky)
        add_definitions(-DALPACACORE_ENABLE_ALLSKY)
    endif()
else()
    # AlpacaCore is installed system-wide
    find_package(AlpacaCore REQUIRED)
    # For installed packages, vendor support is determined by what was built
    # Check if vendor libraries exist (this is a best-effort check)
    if(TARGET alpacacore_ioptron)
        add_definitions(-DALPACACORE_ENABLE_IOPTRON)
    endif()
    # The iMate PowerBox Switch is only compiled into the iOptron vendor lib
    # when libgpiod (>= 2.0) was available; guard the router branch to match.
    if(ALPACACORE_IOPTRON_POWERBOX)
        add_definitions(-DALPACACORE_IOPTRON_POWERBOX)
    endif()
    if(TARGET alpacacore_synscan)
        add_definitions(-DALPACACORE_ENABLE_SYNSCAN)
    endif()
    if(TARGET alpacacore_skywatcher)
        add_definitions(-DALPACACORE_ENABLE_SKYWATCHER)
    endif()
    if(TARGET alpacacore_onstep)
        add_definitions(-DALPACACORE_ENABLE_ONSTEP)
    endif()
    if(TARGET alpacacore_zwo)
        add_definitions(-DALPACACORE_ENABLE_ZWO)
    endif()
    if(TARGET alpacacore_qhy)
        add_definitions(-DALPACACORE_ENABLE_QHY)
    endif()
    if(TARGET alpacacore_weewx)
        add_definitions(-DALPACACORE_ENABLE_WEEWX)
    endif()
    if(TARGET alpacacore_openmeteo)
        add_definitions(-DALPACACORE_ENABLE_OPENMETEO)
    endif()
    if(TARGET alpacacore_openweather)
        add_definitions(-DALPACACORE_ENABLE_OPENWEATHER)
    endif()
    if(TARGET alpacacore_remotealpaca)
        add_definitions(-DALPACACORE_ENABLE_REMOTEALPACA)
    endif()
    if(TARGET alpacacore_gemini)
        add_definitions(-DALPACACORE_ENABLE_GEMINI)
    endif()
    if(TARGET alpacacore_wandererastro)
        add_definitions(-DALPACACORE_ENABLE_WANDERERASTRO)
    endif()
    if(TARGET alpacacore_svbony)
        add_definitions(-DALPACACORE_ENABLE_SVBONY)
    endif()
    if(TARGET alpacacore_svbony_power)
        add_definitions(-DALPACACORE_ENABLE_SVBONY_POWER)
    endif()
    if(TARGET alpacacore_svbony_focuser)
        add_definitions(-DALPACACORE_ENABLE_SVBONY_FOCUSER)
    endif()
    if(TARGET alpacacore_gphoto)
        add_definitions(-DALPACACORE_ENABLE_GPHOTO)
    endif()
    if(TARGET alpacacore_celestron)
        add_definitions(-DALPACACORE_ENABLE_CELESTRON)
    endif()
    if(TARGET alpacacore_bisque)
        add_definitions(-DALPACACORE_ENABLE_BISQUE)
    endif()
    if(TARGET alpacacore_touptek)
        add_definitions(-DALPACACORE_ENABLE_TOUPTEK)
    endif()
    # The StellaVita Switch is only compiled into the ToupTek vendor lib when
    # libgpiod (>= 2.0) was available; guard the router branch to match.
    if(ALPACACORE_TOUPTEK_STELLAVITA)
        add_definitions(-DALPACACORE_TOUPTEK_STELLAVITA)
    endif()
    if(TARGET alpacacore_playerone)
        add_definitions(-DALPACACORE_ENABLE_PLAYERONE)
    endif()
    if(TARGET alpacacore_astroasis)
        add_definitions(-DALPACACORE_ENABLE_ASTROASIS)
    endif()
    if(TARGET alpacacore_deepskydad)
        add_definitions(-DALPACACORE_ENABLE_DEEPSKYDAD)
    endif()
    if(TARGET alpacacore_pegasusastro)
        add_definitions(-DALPACACORE_ENABLE_PEGASUSASTRO)
    endif()
    if(TARGET alpacacore_primalucelab)
        add_definitions(-DALPACACORE_ENABLE_PRIMALUCELAB)
    endif()
    if(TARGET alpacacore_rainbowastro)
        add_definitions(-DALPACACORE_ENABLE_RAINBOWASTRO)
    endif()
    if(TARGET alpacacore_altair)
        add_definitions(-DALPACACORE_ENABLE_ALTAIR)
    endif()
    if(TARGET alpacacore_jackery)
        add_definitions(-DALPACACORE_ENABLE_JACKERY)
    endif()
    if(TARGET alpacacore_conditions)
        add_definitions(-DALPACACORE_ENABLE_CONDITIONS)
    endif()
    if(TARGET alpacacore_allsky)
        add_definitions(-DALPACACORE_ENABLE_ALLSKY)
    endif()
endif()

# Include directories
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

if(ALPACAHTTP_BUILD_FUZZERS)
    # Compile the parser into the fuzz executable so coverage and the sanitizers
    # apply to the code under test as well as the entry point.
    # `fuzzers` builds them all. A vendor target lives in AlpacaCore/fuzz, because AlpacaHTTP includes no vendor
    # header, and compiles its wrapper rather than linking the vendor library, so no vendor SDK is needed.
    set(ALPACACORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore)
    add_custom_target(fuzzers)
    function(add_fuzzer name)
        add_executable(${name} ${ARGN})
        target_compile_options(${name} PRIVATE -fsanitize=fuzzer,address,undefined -fno-sanitize-recover=all)
        target_link_options(${name} PRIVATE -fsanitize=fuzzer,address,undefined -fno-sanitize-recover=all)
        target_link_libraries(${name} PRIVATE alpacacore)
        add_dependencies(fuzzers ${name})
    endfunction()
    function(add_vendor_fuzzer name wrapper)
        add_fuzzer(${name} ${ALPACACORE_DIR}/fuzz/${name}.cpp ${ALPACACORE_DIR}/src/vendors/${wrapper})
    endfunction()
    add_fuzzer(fuzz_request_parse fuzz/fuzz_request_parse.cpp src/core/request.cpp)
    add_fuzzer(fuzz_discovery_probe fuzz/fuzz_discovery_probe.cpp
        src/discovery/discovery.cpp src/core/config.cpp src/util/logging_adapter.cpp)
    add_vendor_fuzzer(fuzz_celestron_aux_beacon celestron/celestron_aux_beacon.cpp)
    add_vendor_fuzzer(fuzz_remote_alpaca_reply remotealpaca/remote_alpaca_client.cpp)
    add_vendor_fuzzer(fuzz_skywatcher_udp_reply skywatcher/skywatcher_protocol_wrapper.cpp)
    add_vendor_fuzzer(fuzz_ioptron_reply ioptron/ioptron_protocol_wrapper.cpp)
    add_vendor_fuzzer(fuzz_zwo_mount_reply zwo/zwo_mount_protocol_wrapper.cpp)
    add_vendor_fuzzer(fuzz_jackery_message jackery/jackery_protocol.cpp)
    add_vendor_fuzzer(fuzz_celestron_frame celestron/celestron_cgx_protocol.cpp)
    # The weather parsers live in their driver files, which build the curl client and report the version.
    foreach(weather weewx openweather)
        add_vendor_fuzzer(fuzz_${weather}_reply ${weather}/${weather}_observingconditions_driver.cpp)
        target_link_libraries(fuzz_${weather}_reply PRIVATE alpacacore_http_client)
        target_compile_definitions(fuzz_${weather}_reply PRIVATE ALPACACORE_VERSION="${ALPACABRIDGE_VERSION}")
    endforeach()
    # The allsky frame decode (the vendored stb_image, JPEG only) and the star count (issue #3761).
    add_vendor_fuzzer(fuzz_allsky_image allsky/allsky_image_analysis.cpp)
    target_include_directories(fuzz_allsky_image PRIVATE ${ALPACACORE_DIR}/external/stb)
endif()


# Source files
set(ALPACAHTTP_SOURCES
    src/core/request.cpp
    src/core/response.cpp
    src/core/config.cpp
    src/core/json_utils.cpp
    src/core/catalog_json.cpp
    src/http/router.cpp
    src/http/routes/camera_routes.cpp
    src/http/routes/covercalibrator_routes.cpp
    src/http/routes/dome_routes.cpp
    src/http/routes/filterwheel_routes.cpp
    src/http/routes/focuser_routes.cpp
    src/http/routes/observingconditions_routes.cpp
    src/http/routes/rotator_routes.cpp
    src/http/routes/safetymonitor_routes.cpp
    src/http/routes/switch_routes.cpp
    src/http/routes/telescope_routes.cpp
    src/http/client_connection_ledger.cpp
    src/http/device_call.cpp
    src/http/management_call.cpp
    src/http/persisted_config_store.cpp
    src/http/rig_busy.cpp
    src/http/secret_store.cpp
    src/http/image_payload.cpp
    src/http/request_collector.cpp
    src/http/server.cpp
    src/http/thread_join.cpp
    src/util/logging_adapter.cpp
    src/util/error_mapping.cpp
    src/util/host_timezone.cpp
    src/util/wifi_manager.cpp
    src/util/software_update.cpp
    src/util/suite_install.cpp
    src/util/tailscale.cpp
    src/util/url_password.cpp
    src/discovery/discovery.cpp
)

# Custom target to clean everything including CMake cache
# Usage: cmake --build . --target alpacahttp-clean-all
# Note: Named with project prefix to avoid conflicts with AlpacaCore subdirectory
if(NOT TARGET alpacahttp-clean-all)
    add_custom_target(alpacahttp-clean-all
        COMMAND ${CMAKE_COMMAND} --build . --target clean
        COMMAND ${CMAKE_COMMAND} -E remove_directory ${CMAKE_BINARY_DIR}/CMakeFiles
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/CMakeCache.txt
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/cmake_install.cmake
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/Makefile
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/CTestTestfile.cmake
        COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/DartConfiguration.tcl
        COMMAND ${CMAKE_COMMAND} -E remove_directory ${CMAKE_BINARY_DIR}/Testing
        COMMENT "Cleaning all AlpacaHTTP build files and CMake cache"
    )
    # Only create alias when building standalone (not as subdirectory)
    if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND NOT TARGET clean-all)
        add_custom_target(clean-all ALIAS alpacahttp-clean-all)
    endif()
endif()

# Create library
add_library(alpacahttp STATIC ${ALPACAHTTP_SOURCES})
target_compile_definitions(alpacahttp PUBLIC ALPACAHTTP_VERSION=\"${ALPACABRIDGE_VERSION}\")
# The join test hook (ScopedJoinHooksForTest) is process-wide mutable state and
# sits on every production stop()/wait() join path, so it is compiled only into
# test builds. debian/rules configures with ALPACAHTTP_BUILD_TESTS=OFF, so no
# shipped package contains it. PUBLIC because the tests include the header.
if(ALPACAHTTP_BUILD_TESTS)
    target_compile_definitions(alpacahttp PUBLIC ALPACAHTTP_ENABLE_TEST_HOOKS)
endif()
target_compile_definitions(alpacahttp PUBLIC ALPACAHTTP_GIT_BRANCH="${ALPACAHTTP_GIT_BRANCH}" ALPACAHTTP_GIT_COMMIT="${ALPACAHTTP_GIT_COMMIT}" ALPACAHTTP_GIT_DIRTY=${ALPACAHTTP_GIT_DIRTY} ALPACAHTTP_GIT_IS_RELEASE=${ALPACAHTTP_GIT_IS_RELEASE} ALPACAHTTP_GIT_REMOTE_URL=\"${ALPACAHTTP_GIT_REMOTE_URL}\")

# zlib: gzip framing for the combined log download endpoint
find_package(ZLIB REQUIRED)

# libsystemd: sd-bus client for the NetworkManager-backed wifi endpoints and
# for starting the software-update helper unit (docs/software-update.md)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SYSTEMD REQUIRED IMPORTED_TARGET libsystemd)

# libcurl: the software-update check fetches the APT Packages index
# (already a build dependency through the WeeWX driver; debian/control and
# every CI job install libcurl4-openssl-dev)
find_package(CURL REQUIRED)

target_link_libraries(alpacahttp
    PUBLIC
        nlohmann_json::nlohmann_json
        AlpacaCore::alpacacore
        AlpacaCore::alpacacore_builtins
        ZLIB::ZLIB
        PkgConfig::SYSTEMD
        CURL::libcurl
    PRIVATE
        # Asks Ara Server whether it is busy (src/util/suite_install.cpp)
        alpacacore_http_client
)

# Both QHY and ZWO SDKs define isLeapYear() at file scope — silence the
# duplicate-symbol error that arises when both vendor libs are linked together.
if(UNIX AND TARGET alpacacore_qhy AND TARGET alpacacore_zwo)
    target_link_options(alpacahttp PUBLIC "LINKER:--allow-multiple-definition")
endif()

# Install
install(TARGETS alpacahttp
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include/alpacahttp
    DESTINATION include
    FILES_MATCHING PATTERN "*.h"
)

# Example application
add_executable(alpacahttp_server examples/simple_server/main.cpp)
target_link_libraries(alpacahttp_server alpacahttp)
# --version prints alpacacore::kVersion, which needs the definition AlpacaCore sets directory-scoped.
target_compile_definitions(alpacahttp_server PRIVATE ALPACACORE_VERSION="${ALPACABRIDGE_VERSION}")

# Tests
if(ALPACAHTTP_BUILD_TESTS)
    enable_testing()
    if(TARGET alpacacore_svbony)
        add_test(NAME svbony_server_symbol_isolation
            COMMAND "${CMAKE_NM}" -D --defined-only "$<TARGET_FILE:alpacahttp_server>")
        set_tests_properties(svbony_server_symbol_isolation PROPERTIES
            FAIL_REGULAR_EXPRESSION "[ \t]libusb_")
    endif()
    if(TARGET alpacacore_zwo)
        # The ZWO EAF, EFW and CAA archives bundle hidapi; none of it may be exported for a shared SDK to bind to
        # (the Player One wheel's libPlayerOnePW defines its own, #3644).
        add_test(NAME zwo_server_symbol_isolation
            COMMAND "${CMAKE_NM}" -D --defined-only "$<TARGET_FILE:alpacahttp_server>")
        set_tests_properties(zwo_server_symbol_isolation PROPERTIES
            FAIL_REGULAR_EXPRESSION "[ \t]hid_")
    endif()
    
    # Test executables
    # test_routing's main() calls one runner per file, in order. GCC's optimizer is superlinear in
    # function size: as one ~12,900-line main() the file took 42 to over 69 min on the arm64
    # nightly (#3715), so keep each runner to about 1,000 lines (#3751).
    add_executable(test_routing tests/test_routing.cpp
        tests/test_routing_host_time_zone.cpp
        tests/test_routing_paths_and_camera_images.cpp
        tests/test_routing_requests_and_telescope_motion.cpp
        tests/test_routing_vendor_config_switches_and_serial.cpp
        tests/test_routing_zwo_config.cpp
        tests/test_routing_vendor_config_round_trips.cpp
        tests/test_routing_remote_and_serial_vendor_config.cpp
        tests/test_routing_skywatcher_config_and_site.cpp
        tests/test_routing_persisted_config_validation.cpp
        tests/test_routing_config_roundtrip_table.cpp
        tests/test_routing_configureddevices_and_static_files.cpp
        tests/test_routing_host_clock.cpp
        tests/test_routing_clock_check_wifi_and_responses.cpp
        tests/test_routing_connect_and_device_numbers.cpp
        tests/test_routing_catalog_and_attached_devices.cpp
        tests/test_routing_startup_guids_and_description.cpp
        tests/test_routing_config_file_comments_and_refusals.cpp
        tests/test_routing_http_errors_and_logs.cpp
        tests/test_routing_client_limits_and_setters.cpp)
    target_link_libraries(test_routing alpacahttp)
    # Own working directory (open-astro#274 review): the router resolves its
    # state file as the relative path config/registered_devices.json, so every
    # test binary sharing a cwd shares that file. test_routing now asserts on
    # the file's contents surviving a Router construction, while
    # test_persisted_devices_concurrency storms configuredevice/removedevice,
    # each of which rewrites the whole file -- and ctest -j runs them at the
    # same time. Separate directories make both deterministic.
    set(TEST_ROUTING_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_routing_cwd)
    file(MAKE_DIRECTORY ${TEST_ROUTING_DIR})
    add_test(NAME test_routing COMMAND test_routing WORKING_DIRECTORY ${TEST_ROUTING_DIR})
    # The attacheddevices case (#2312) builds its fake by-id/sysfs tree with
    # AlpacaCore/tests/fake_usb_serial_tree.h, the one copy both suites use.
    target_include_directories(test_routing PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore/tests)
    # open-astro#664: the devicecatalog endpoint case reads the committed
    # fixture tests/fixtures/devicecatalog.json, located from the source tree
    # the same way test_route_table finds its type-name fixture.
    target_compile_definitions(test_routing PRIVATE
        ALPACAHTTP_ROUTER_SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/src")

    # Test-only server for the hardware-free ConformU job (#2078): a test catalog
    # descriptor over the fake of one scripts/conformu_fake_runs.tsv row. Not
    # installed and not linked into alpacabridge or alpacahttp_server. The fake
    # headers live under AlpacaCore/tests, so that directory is on this target's
    # include path only. Each vendor that is built adds its hosts: the server
    # links it and gets FAKE_CONFORMU_<VENDOR>, which guards that vendor's
    # factories (one vendor per CI matrix job, conformu-fake.yml).
    add_executable(fake_conformu_server tests/fake_conformu_server.cpp)
    target_link_libraries(fake_conformu_server alpacahttp)
    target_include_directories(fake_conformu_server PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore/tests)
    if(TARGET alpacacore_skywatcher)
        target_link_libraries(fake_conformu_server alpacacore_skywatcher)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_SKYWATCHER)
    endif()
    if(TARGET alpacacore_zwo)
        target_link_libraries(fake_conformu_server alpacacore_zwo)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_ZWO)
        # The libgpiod and ioctl() stubs the two ASIAIR switch hosts run on (#2697). They define C symbols, so the
        # server compiles them once, as alpacacore_tests does.
        target_sources(fake_conformu_server PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore/tests/zwo_asiair_stubs.cpp)
    endif()
    if(TARGET alpacacore_celestron)
        target_link_libraries(fake_conformu_server alpacacore_celestron)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_CELESTRON)
    endif()
    if(TARGET alpacacore_synscan)
        target_link_libraries(fake_conformu_server alpacacore_synscan)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_SYNSCAN)
    endif()
    if(TARGET alpacacore_onstep)
        target_link_libraries(fake_conformu_server alpacacore_onstep)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_ONSTEP)
    endif()
    if(TARGET alpacacore_bisque)
        target_link_libraries(fake_conformu_server alpacacore_bisque)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_BISQUE)
    endif()
    if(TARGET alpacacore_ioptron)
        target_link_libraries(fake_conformu_server alpacacore_ioptron)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_IOPTRON)
    endif()
    if(TARGET alpacacore_astroasis)
        target_link_libraries(fake_conformu_server alpacacore_astroasis)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_ASTROASIS)
    endif()
    if(TARGET alpacacore_deepskydad)
        target_link_libraries(fake_conformu_server alpacacore_deepskydad)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_DEEPSKYDAD)
    endif()
    if(TARGET alpacacore_pegasusastro)
        target_link_libraries(fake_conformu_server alpacacore_pegasusastro)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_PEGASUSASTRO)
    endif()
    if(TARGET alpacacore_primalucelab)
        target_link_libraries(fake_conformu_server alpacacore_primalucelab)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_PRIMALUCELAB)
    endif()
    if(TARGET alpacacore_svbony_power)
        target_link_libraries(fake_conformu_server alpacacore_svbony_power)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_SVBONY_POWER)
    endif()
    if(TARGET alpacacore_svbony_focuser)
        target_link_libraries(fake_conformu_server alpacacore_svbony_focuser)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_SVBONY_FOCUSER)
    endif()
    if(TARGET alpacacore_gemini)
        target_link_libraries(fake_conformu_server alpacacore_gemini)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_GEMINI)
    endif()
    if(TARGET alpacacore_qhy)
        target_link_libraries(fake_conformu_server alpacacore_qhy)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_QHY)
    endif()
    if(TARGET alpacacore_playerone)
        target_link_libraries(fake_conformu_server alpacacore_playerone)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_PLAYERONE)
    endif()
    if(TARGET alpacacore_wandererastro)
        target_link_libraries(fake_conformu_server alpacacore_wandererastro)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_WANDERERASTRO)
    endif()
    if(TARGET alpacacore_touptek)
        target_link_libraries(fake_conformu_server alpacacore_touptek)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_TOUPTEK)
    endif()
    if(TARGET alpacacore_altair)
        target_link_libraries(fake_conformu_server alpacacore_altair)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_ALTAIR)
    endif()
    if(TARGET alpacacore_svbony)
        target_link_libraries(fake_conformu_server alpacacore_svbony)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_SVBONY)
    endif()
    if(TARGET alpacacore_gphoto)
        target_link_libraries(fake_conformu_server alpacacore_gphoto)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_GPHOTO)
    endif()
    if(TARGET alpacacore_remotealpaca)
        target_link_libraries(fake_conformu_server alpacacore_remotealpaca)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_REMOTEALPACA)
    endif()
    if(TARGET alpacacore_weewx)
        target_link_libraries(fake_conformu_server alpacacore_weewx)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_WEEWX)
    endif()
    if(TARGET alpacacore_openmeteo)
        target_link_libraries(fake_conformu_server alpacacore_openmeteo)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_OPENMETEO)
    endif()
    if(TARGET alpacacore_openweather)
        target_link_libraries(fake_conformu_server alpacacore_openweather)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_OPENWEATHER)
    endif()
    # The Jackery hosts run over fake_jackery_ble.h; the server still links the real BlueZ adapter and libsystemd
    # through alpacacore_jackery, which no host calls (decision 0028).
    if(TARGET alpacacore_jackery)
        target_link_libraries(fake_conformu_server alpacacore_jackery)
        target_compile_definitions(fake_conformu_server PRIVATE FAKE_CONFORMU_JACKERY)
    endif()

    # #646: route-table snapshot, dispatch reach and rejection fixture. Own
    # working directory for the same reason as test_routing (relative
    # config/registered_devices.json), and its own process because the
    # DeviceRegistry is process-wide and this test claims device number 4646
    # for one stub per device type.
    add_executable(test_route_table tests/test_route_table.cpp)
    target_link_libraries(test_route_table alpacahttp)
    target_compile_definitions(test_route_table PRIVATE
        ALPACAHTTP_ROUTER_SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/src")
    set(TEST_ROUTE_TABLE_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_route_table_cwd)
    file(MAKE_DIRECTORY ${TEST_ROUTE_TABLE_DIR})
    add_test(NAME test_route_table COMMAND test_route_table WORKING_DIRECTORY ${TEST_ROUTE_TABLE_DIR})

    # DeviceCall (parameters, envelope, 400-text policy) on a parsed Request:
    # no Router, no driver, no shared registry or config file.
    add_executable(test_device_call tests/test_device_call.cpp)
    target_link_libraries(test_device_call alpacahttp)
    add_test(NAME test_device_call COMMAND test_device_call)

    # ManagementCall (management ClientTransactionID, body lookup, envelope and
    # exception map, #2486) on a parsed Request: no Router.
    add_executable(test_management_call tests/test_management_call.cpp)
    target_link_libraries(test_management_call alpacahttp)
    add_test(NAME test_management_call COMMAND test_management_call)

    # Camera imagearray payload (ImageBytes and JSON ImageArray) on synthetic images.
    add_executable(test_image_payload tests/test_image_payload.cpp)
    target_link_libraries(test_image_payload alpacahttp)
    add_test(NAME test_image_payload COMMAND test_image_payload)

    # Threaded storm over the router's persisted device list (audit 3.0.1
    # follow-up): configure/remove/configureddevices from concurrent threads,
    # mirroring the per-request server threads. Most valuable under TSan, but
    # a pre-mutex router crashes/corrupts here even without it.
    add_executable(test_persisted_devices_concurrency tests/test_persisted_devices_concurrency.cpp)
    target_link_libraries(test_persisted_devices_concurrency alpacahttp)
    set(TEST_PERSISTED_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_persisted_devices_cwd)
    file(MAKE_DIRECTORY ${TEST_PERSISTED_DIR})
    add_test(NAME test_persisted_devices_concurrency COMMAND test_persisted_devices_concurrency
             WORKING_DIRECTORY ${TEST_PERSISTED_DIR})

    # open-astro#2481: the persisted config store on its own, over a temp
    # directory (src/http/persisted_config_store.h is an internal seam, hence
    # src/ on the include path): no Router, no catalog, no shared config file.
    add_executable(test_persisted_config_store tests/test_persisted_config_store.cpp)
    target_link_libraries(test_persisted_config_store alpacahttp)
    target_include_directories(test_persisted_config_store PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_test(NAME test_persisted_config_store COMMAND test_persisted_config_store)

    # The device secrets file (issue #3195), the same internal seam as the persisted store.
    add_executable(test_secret_store tests/test_secret_store.cpp)
    target_link_libraries(test_secret_store alpacahttp)
    target_include_directories(test_secret_store PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_test(NAME test_secret_store COMMAND test_secret_store)

    add_executable(test_request_collector tests/test_request_collector.cpp)
    target_link_libraries(test_request_collector alpacahttp)
    add_test(NAME test_request_collector COMMAND test_request_collector)

    # open-astro#2521: the per-client Connected bookkeeping on its own, over a
    # test clock (src/http/client_connection_ledger.h is an internal seam,
    # hence src/ on the include path): no Router, no devices.
    add_executable(test_client_connection_ledger tests/test_client_connection_ledger.cpp)
    target_link_libraries(test_client_connection_ledger alpacahttp)
    target_include_directories(test_client_connection_ledger PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_test(NAME test_client_connection_ledger COMMAND test_client_connection_ledger)

    # "Is the rig busy" on stub devices (src/http/rig_busy.h is an internal seam,
    # hence src/ on the include path): no Router, no registry.
    add_executable(test_rig_busy tests/test_rig_busy.cpp)
    target_link_libraries(test_rig_busy alpacahttp)
    target_include_directories(test_rig_busy PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_test(NAME test_rig_busy COMMAND test_rig_busy)
    
    # Socket-level tests for the Server request-read path (RequestCollector), which
    # the test_routing cases bypass. Covers the header-size (431) boundary (#129).
    # Both this target and test_thread_join need src/ on the include path
    # because http/thread_join.h is an internal seam, not public API under
    # include/.
    add_executable(test_server_socket tests/test_server_socket.cpp)
    target_link_libraries(test_server_socket alpacahttp)
    target_include_directories(test_server_socket PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_test(NAME test_server_socket COMMAND test_server_socket)

    # Fault injection stays in this standalone helper test, away from the server.
    add_executable(test_socket_send tests/test_socket_send.cpp)
    target_include_directories(test_socket_send PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_options(test_socket_send PRIVATE "-Wl,--wrap=poll" "-Wl,--wrap=sendmsg")
    foreach(send_case expired retry interrupted nonpositive three late pollerror nothing invalid drain notsock)
        add_test(NAME test_socket_send_${send_case} COMMAND test_socket_send ${send_case})
        set_tests_properties(test_socket_send_${send_case} PROPERTIES TIMEOUT 5)
    endforeach()

    # Unit tests for the join_or_abandon() fallback seam (issue #561).
    add_executable(test_thread_join tests/test_thread_join.cpp)
    target_link_libraries(test_thread_join alpacahttp)
    target_include_directories(test_thread_join PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    # It scans src/http/server.cpp for a raw .join() (decision 0002 rule 2).
    target_compile_definitions(test_thread_join PRIVATE ALPACAHTTP_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/..")
    add_test(NAME test_thread_join COMMAND test_thread_join)

    # open-astro#664: the JSON bridge of the device catalog (src/core/catalog_json.h,
    # an internal seam like thread_join.h, hence src/ on the include path).
    add_executable(test_catalog_json tests/test_catalog_json.cpp)
    target_link_libraries(test_catalog_json alpacahttp)
    target_include_directories(test_catalog_json PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    add_test(NAME test_catalog_json COMMAND test_catalog_json)

    # open-astro#765: device config cannot choose the GPIO chip, line or device node. The test
    # replaces libgpiod with recording stubs, so it needs a libgpiod board driver (ZWO ASIAIR,
    # iMate PowerBox or StellaVita) and its own working directory (relative
    # config/registered_devices.json).
    if(TARGET alpacacore_zwo OR ALPACACORE_IOPTRON_POWERBOX OR ALPACACORE_TOUPTEK_STELLAVITA)
        add_executable(test_gpio_config_pin tests/test_gpio_config_pin.cpp)
        target_link_libraries(test_gpio_config_pin alpacahttp)
        target_include_directories(test_gpio_config_pin PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
        set(TEST_GPIO_CONFIG_PIN_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_gpio_config_pin_cwd)
        file(MAKE_DIRECTORY ${TEST_GPIO_CONFIG_PIN_DIR})
        add_test(NAME test_gpio_config_pin COMMAND test_gpio_config_pin WORKING_DIRECTORY ${TEST_GPIO_CONFIG_PIN_DIR})
    endif()

    add_executable(test_url_password tests/test_url_password.cpp)
    target_link_libraries(test_url_password alpacahttp)
    add_test(NAME test_url_password COMMAND test_url_password)

    add_executable(test_json tests/test_json.cpp)
    target_link_libraries(test_json alpacahttp)
    add_test(NAME test_json COMMAND test_json)
    
    add_executable(test_discovery tests/test_discovery.cpp)
    target_link_libraries(test_discovery alpacahttp)
    add_test(NAME test_discovery COMMAND test_discovery)
    
    add_executable(test_config tests/test_config.cpp)
    target_link_libraries(test_config alpacahttp)
    add_test(NAME test_config COMMAND test_config)

    add_executable(test_log_text tests/test_log_text.cpp)
    target_link_libraries(test_log_text alpacahttp)
    add_test(NAME test_log_text COMMAND test_log_text)
    add_executable(test_log_size_cap tests/test_log_size_cap.cpp)
    target_link_libraries(test_log_size_cap alpacahttp)
    # A case picks the passwd home the fallback log directory reads.
    target_link_options(test_log_size_cap PRIVATE "-Wl,--wrap=getpwuid")
    add_test(NAME test_log_size_cap COMMAND test_log_size_cap)

    # open-astro#1333: log level of the router's line for a driver exception.
    # Own working directory, like test_routing: constructing a Router reads
    # config/registered_devices.json relative to the cwd.
    add_executable(test_router_log_level tests/test_router_log_level.cpp)
    target_link_libraries(test_router_log_level alpacahttp)
    set(TEST_ROUTER_LOG_LEVEL_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_router_log_level_cwd)
    file(MAKE_DIRECTORY ${TEST_ROUTER_LOG_LEVEL_DIR})
    add_test(NAME test_router_log_level COMMAND test_router_log_level WORKING_DIRECTORY ${TEST_ROUTER_LOG_LEVEL_DIR})

    # open-astro#1739: the shutdown and restart delayed thread is joined, not detached.
    # Own working directory, like test_router_log_level.
    add_executable(test_router_shutdown tests/test_router_shutdown.cpp)
    target_link_libraries(test_router_shutdown alpacahttp)
    set(TEST_ROUTER_SHUTDOWN_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_router_shutdown_cwd)
    file(MAKE_DIRECTORY ${TEST_ROUTER_SHUTDOWN_DIR})
    add_test(NAME test_router_shutdown COMMAND test_router_shutdown WORKING_DIRECTORY ${TEST_ROUTER_SHUTDOWN_DIR})

    # open-astro#1756: log-level spellings, ALPACAHTTP_PORT range, non-string loglevel.
    add_executable(test_loglevel_port tests/test_loglevel_port.cpp)
    target_link_libraries(test_loglevel_port alpacahttp)
    set(TEST_LOGLEVEL_PORT_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_loglevel_port_cwd)
    file(MAKE_DIRECTORY ${TEST_LOGLEVEL_PORT_DIR}/config)
    add_test(NAME test_loglevel_port COMMAND test_loglevel_port WORKING_DIRECTORY ${TEST_LOGLEVEL_PORT_DIR})

    # open-astro#1688, #1689: settings files survive a failed write and a corrupt read.
    # Own working directory: the router resolves config/ relative to the cwd.
    add_executable(test_atomic_settings tests/test_atomic_settings.cpp)
    target_link_libraries(test_atomic_settings alpacahttp)
    set(TEST_ATOMIC_SETTINGS_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_atomic_settings_cwd)
    file(MAKE_DIRECTORY ${TEST_ATOMIC_SETTINGS_DIR})
    add_test(NAME test_atomic_settings COMMAND test_atomic_settings WORKING_DIRECTORY ${TEST_ATOMIC_SETTINGS_DIR})

    add_executable(test_yaml_comment tests/test_yaml_comment.cpp)
    target_link_libraries(test_yaml_comment alpacahttp)
    add_test(NAME test_yaml_comment COMMAND test_yaml_comment)

    # Issue #2898: the manager over a fake NetworkManager bus and a fake nl80211.
    # fake_nm_bus.cpp defines every sd-bus and netlink call wifi_manager.cpp makes,
    # so this binary never reaches the host's system bus or the kernel's nl80211;
    # with --as-needed libsystemd is then not loaded at all, which a case checks.
    # fake_task_clock.h (the scan's settle wait) lives under AlpacaCore/tests.
    add_executable(test_wifi_manager tests/test_wifi_manager.cpp tests/fake_nm_bus.cpp)
    target_link_libraries(test_wifi_manager alpacahttp)
    target_link_options(test_wifi_manager PRIVATE "LINKER:--as-needed")
    target_include_directories(test_wifi_manager PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore/tests)
    add_test(NAME test_wifi_manager COMMAND test_wifi_manager)

    # Issue #2897: the router's management handlers, common device members and
    # error paths. Own working directory (the router reads config/ relative to
    # the cwd). fake_nm_bus.cpp answers the WiFi routes, so the host's system bus
    # is never reached; the host name and zlib calls are wrapped so a case can
    # make them fail. fake_usb_serial_tree.h lives under AlpacaCore/tests.
    # With ALPACACORE_ENABLE_JACKERY on, the Jackery BlueZ adapter is linked in too:
    # the sd-bus symbols fake_nm_bus.cpp defines bind to the fake, the rest to the
    # host's libsystemd. That mix is safe only while no case here connects a Jackery
    # device; a case that does belongs in alpacacore_jackery_c_api_tests (decision 0028).
    add_executable(test_router_management tests/test_router_management.cpp tests/fake_nm_bus.cpp)
    target_link_libraries(test_router_management alpacahttp)
    target_link_options(test_router_management PRIVATE "LINKER:--as-needed" "-Wl,--wrap=gethostname"
                        "-Wl,--wrap=deflate" "-Wl,--wrap=deflateInit2_")
    target_include_directories(test_router_management PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore/tests)
    set(TEST_ROUTER_MANAGEMENT_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_router_management_cwd)
    file(MAKE_DIRECTORY ${TEST_ROUTER_MANAGEMENT_DIR})
    add_test(NAME test_router_management COMMAND test_router_management
             WORKING_DIRECTORY ${TEST_ROUTER_MANAGEMENT_DIR})

    # Stub catalog entries exercise configuredevice in every vendor build (#4184).
    # Give this router its own config/ directory, as for test_router_management.
    add_executable(test_configure_outcomes tests/test_configure_outcomes.cpp)
    target_link_libraries(test_configure_outcomes alpacahttp)
    target_include_directories(test_configure_outcomes PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore/tests)
    set(TEST_CONFIGURE_OUTCOMES_DIR ${CMAKE_CURRENT_BINARY_DIR}/test_configure_outcomes_cwd)
    file(MAKE_DIRECTORY ${TEST_CONFIGURE_OUTCOMES_DIR})
    add_test(NAME test_configure_outcomes COMMAND test_configure_outcomes
             WORKING_DIRECTORY ${TEST_CONFIGURE_OUTCOMES_DIR})

    add_executable(test_wifi_ssid tests/test_wifi_ssid.cpp)
    target_link_libraries(test_wifi_ssid alpacahttp)
    add_test(NAME test_wifi_ssid COMMAND test_wifi_ssid)

    # Issue #764: the JSON sink must not throw on non-UTF-8 bytes (Wi-Fi SSIDs).
    add_executable(test_response_utf8 tests/test_response_utf8.cpp)
    target_link_libraries(test_response_utf8 alpacahttp)
    add_test(NAME test_response_utf8 COMMAND test_response_utf8)

    # Software update: dpkg version ordering, Packages index parsing and the
    # manager's policy over a scripted backend (docs/software-update.md).
    add_executable(test_software_update tests/test_software_update.cpp)
    target_link_libraries(test_software_update alpacahttp)
    # It reads debian/alpacabridge-software-update and the two unit files to
    # pin the transcript path on both sides of the root helper.
    target_compile_definitions(test_software_update PRIVATE
        ALPACAHTTP_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/..")
    add_test(NAME test_software_update COMMAND test_software_update)

    # Suite install: the transcript, the installed versions, the manager's
    # policy over scripted backends, what the rig is asked, and the shipped
    # helper, unit and polkit rule (docs/suite-install.md).
    add_executable(test_suite_install tests/test_suite_install.cpp)
    target_link_libraries(test_suite_install alpacahttp)
    # fake_http_client.h stands for Ara Server's busy question.
    target_include_directories(test_suite_install PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_CURRENT_SOURCE_DIR}/../AlpacaCore/tests)
    target_compile_definitions(test_suite_install PRIVATE
        ALPACAHTTP_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/..")
    add_test(NAME test_suite_install COMMAND test_suite_install)

    # Remote access: Tailscale's status, the helper's transcript, the
    # manager's policy over scripted units, the socket, and the shipped helper,
    # unit and polkit rule (docs/remote-access.md).
    add_executable(test_tailscale tests/test_tailscale.cpp)
    target_link_libraries(test_tailscale alpacahttp)
    target_compile_definitions(test_tailscale PRIVATE
        ALPACAHTTP_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/..")
    add_test(NAME test_tailscale COMMAND test_tailscale)

    # Issue #1015: the server binary's command line. --help and --version must
    # print and exit before anything starts (TIMEOUT: a regression that starts
    # the server hangs, so it fails instead); a flag it does not know and an
    # unreadable config path must exit non-zero.
    # PASS_REGULAR_EXPRESSION would make CTest ignore the exit status, so every
    # case goes through sh and pins the exact exit status and the stream.
    # $1 server, $2 expected exit status, $3 expected text, rest the arguments.
    set(SERVER_CLI_EXPECT_OUT [=[server=$1; want=$2; text=$3; shift 3
out=$("$server" "$@" 2>/dev/null); rc=$?
test "$rc" = "$want" && printf '%s' "$out" | tr '\n' ' ' | grep -q -- "$text"]=])
    set(SERVER_CLI_EXPECT [=[server=$1; want=$2; text=$3; shift 3
err=$("$server" "$@" 2>&1 >/dev/null); rc=$?
test "$rc" = "$want" && printf '%s' "$err" | grep -q -- "$text"]=])
    add_test(NAME server_cli_help
        COMMAND sh -c "${SERVER_CLI_EXPECT_OUT}" sh $<TARGET_FILE:alpacahttp_server> 0 "Usage: alpacabridge.*ALPACAHTTP_PORT" --help)
    add_test(NAME server_cli_help_short
        COMMAND sh -c "${SERVER_CLI_EXPECT_OUT}" sh $<TARGET_FILE:alpacahttp_server> 0 "Usage: alpacabridge" -h)
    add_test(NAME server_cli_version
        COMMAND sh -c "${SERVER_CLI_EXPECT_OUT}" sh $<TARGET_FILE:alpacahttp_server> 0 "^[0-9]*[.][0-9]*[.][0-9]*" --version)
    set_tests_properties(server_cli_help server_cli_help_short server_cli_version PROPERTIES TIMEOUT 20)
    add_test(NAME server_cli_unknown_option
        COMMAND sh -c "${SERVER_CLI_EXPECT}" sh $<TARGET_FILE:alpacahttp_server> 2 "unknown option '--bogus'" --bogus)
    add_test(NAME server_cli_extra_argument
        COMMAND sh -c "${SERVER_CLI_EXPECT}" sh $<TARGET_FILE:alpacahttp_server> 2 "at most one" a b)
    add_test(NAME server_cli_missing_config
        COMMAND sh -c "${SERVER_CLI_EXPECT}" sh $<TARGET_FILE:alpacahttp_server> 1 "cannot read config file"
            ${CMAKE_CURRENT_BINARY_DIR}/no_such_config.yaml)
    # Issue #2088: a stop nobody asked for (here the first bind failing) exits 1 for systemd.
    # Issue #3918: a SIGTERM around a restart from the web UI exits 0.
    find_program(ALPACAHTTP_PYTHON3 python3)
    if(ALPACAHTTP_PYTHON3)
        add_test(NAME server_exit_status_unrequested_stop
            COMMAND ${ALPACAHTTP_PYTHON3} -I ${CMAKE_CURRENT_SOURCE_DIR}/tests/server_exit_status.py
                $<TARGET_FILE:alpacahttp_server>)
        set_tests_properties(server_exit_status_unrequested_stop PROPERTIES TIMEOUT 150)
    endif()
    set_tests_properties(server_cli_unknown_option server_cli_extra_argument server_cli_missing_config PROPERTIES TIMEOUT 20)
endif()
