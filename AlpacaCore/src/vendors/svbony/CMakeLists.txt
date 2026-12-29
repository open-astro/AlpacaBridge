# SVBONY vendor support
# Uses vendored SDK in external/SVBONY

if(ALPACACORE_ENABLE_SVBONY)
    message(STATUS "Building SVBONY camera driver support")

    get_filename_component(ALPACACORE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
    set(SVB_SDK_ROOT "${ALPACACORE_ROOT}/external/SVBONY")
    set(SVB_SDK_INCLUDE "${SVB_SDK_ROOT}/include")

    if(NOT EXISTS "${SVB_SDK_INCLUDE}/SVBCameraSDK.h")
        message(FATAL_ERROR "SVBONY SDK header not found at ${SVB_SDK_INCLUDE}/SVBCameraSDK.h")
    endif()

    # Linux arm64 only (Raspberry Pi 4/5, Rockchip SBCs, OrangePi, iOptron iMate)
    if(NOT UNIX)
        message(FATAL_ERROR "SVBONY driver is supported on Linux only.")
    endif()
    if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
        message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}. AlpacaBridge is arm64-only.")
    endif()
    set(SVB_LIB_PATH "${SVB_SDK_ROOT}/lib/armv8/libSVBCameraSDK.a")

    if(NOT EXISTS "${SVB_LIB_PATH}")
        message(FATAL_ERROR "SVBONY SDK library not found at ${SVB_LIB_PATH}")
    endif()

    set(SVBONY_SOURCES
        svbony_sdk_wrapper.cpp
        svbony_camera_driver.cpp
        svbony_catalog.cpp
    )

    add_library(alpacacore_svbony STATIC ${SVBONY_SOURCES})

    # The source that calls the vendor C API and the SDK header, for the fake C library tests, which compile it again
    # against a fake in place of the .a (testing instructions, #2878, #2900).
    set_target_properties(alpacacore_svbony PROPERTIES
        ALPACACORE_SDK_WRAPPER_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/svbony_sdk_wrapper.cpp"
        ALPACACORE_SDK_INCLUDE_DIRS "${SVB_SDK_INCLUDE}")

    target_include_directories(alpacacore_svbony PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${SVB_SDK_INCLUDE}
    )

    # Base drivers, logging and AsyncConnectable live in alpacacore; this vendor
    # links down to it, never the reverse (open-astro#710).
    target_link_libraries(alpacacore_svbony PRIVATE alpacacore)

    target_link_libraries(alpacacore_svbony PRIVATE ${SVB_LIB_PATH})
    # Keep the SDK's bundled libusb from interposing on other vendors' shared libraries (#1211).
    target_link_options(alpacacore_svbony INTERFACE "LINKER:--exclude-libs,libSVBCameraSDK.a")

    if(UNIX)
        find_package(PkgConfig)
        if(PkgConfig_FOUND)
            pkg_check_modules(LIBUSB QUIET IMPORTED_TARGET libusb-1.0)
            pkg_check_modules(LIBUDEV QUIET IMPORTED_TARGET libudev)
        endif()

        if(LIBUSB_FOUND)
            target_include_directories(alpacacore_svbony PRIVATE ${LIBUSB_INCLUDE_DIRS})
            target_compile_options(alpacacore_svbony PRIVATE ${LIBUSB_CFLAGS_OTHER})
            if(TARGET PkgConfig::LIBUSB)
                target_link_libraries(alpacacore_svbony PRIVATE PkgConfig::LIBUSB)
            else()
                target_link_libraries(alpacacore_svbony PRIVATE ${LIBUSB_LIBRARIES})
            endif()
        else()
            find_library(LIBUSB_LIBRARY NAMES usb-1.0 libusb-1.0)
            if(LIBUSB_LIBRARY)
                target_link_libraries(alpacacore_svbony PRIVATE ${LIBUSB_LIBRARY})
            else()
                message(FATAL_ERROR "libusb-1.0 not found; install it (e.g. apt install libusb-1.0-0-dev).")
            endif()
        endif()

        if(LIBUDEV_FOUND)
            target_include_directories(alpacacore_svbony PRIVATE ${LIBUDEV_INCLUDE_DIRS})
            target_compile_options(alpacacore_svbony PRIVATE ${LIBUDEV_CFLAGS_OTHER})
            if(TARGET PkgConfig::LIBUDEV)
                target_link_libraries(alpacacore_svbony PRIVATE PkgConfig::LIBUDEV)
            else()
                target_link_libraries(alpacacore_svbony PRIVATE ${LIBUDEV_LIBRARIES})
            endif()
        else()
            find_library(LIBUDEV_LIBRARY NAMES udev libudev)
            if(LIBUDEV_LIBRARY)
                target_link_libraries(alpacacore_svbony PRIVATE ${LIBUDEV_LIBRARY})
            else()
                message(FATAL_ERROR "libudev not found; install libudev-dev.")
            endif()
        endif()

        find_package(Threads REQUIRED)
        target_link_libraries(alpacacore_svbony PRIVATE Threads::Threads rt)
    endif()
endif()

# The SV241 power box (a Switch): a binary serial protocol over USB, no SDK, so no architecture or library checks.
if(ALPACACORE_ENABLE_SVBONY_POWER)
    message(STATUS "Building SVBONY SV241 power box support")

    add_library(alpacacore_svbony_power STATIC
        svbony_sv241_protocol_wrapper.cpp
        svbony_sv241_switch_driver.cpp
        svbony_sv241_catalog.cpp
    )
    target_include_directories(alpacacore_svbony_power PRIVATE ${CMAKE_SOURCE_DIR}/include)
    # Base drivers, logging and AsyncConnectable live in alpacacore; this vendor links down to it (open-astro#710).
    target_link_libraries(alpacacore_svbony_power PRIVATE alpacacore)
    find_package(Threads REQUIRED)
    target_link_libraries(alpacacore_svbony_power PRIVATE Threads::Threads)
endif()

# The SV242 focuser: a binary serial protocol over USB, no SDK, as above.
if(ALPACACORE_ENABLE_SVBONY_FOCUSER)
    message(STATUS "Building SVBONY SV242 focuser support")

    add_library(alpacacore_svbony_focuser STATIC
        svbony_sv242_protocol_wrapper.cpp
        svbony_sv242_focuser_driver.cpp
        svbony_sv242_catalog.cpp
    )
    target_include_directories(alpacacore_svbony_focuser PRIVATE ${CMAKE_SOURCE_DIR}/include)
    target_link_libraries(alpacacore_svbony_focuser PRIVATE alpacacore)
    find_package(Threads REQUIRED)
    target_link_libraries(alpacacore_svbony_focuser PRIVATE Threads::Threads)
endif()
