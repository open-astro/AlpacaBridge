# QHY vendor support

if(ALPACACORE_ENABLE_QHY)
    message(STATUS "Building QHY camera, filter wheel, CFW3 (USB) and Q-Focuser driver support")

    get_filename_component(ALPACACORE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)

    if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
        message(FATAL_ERROR "Unsupported architecture for QHY SDK: ${CMAKE_SYSTEM_PROCESSOR}. AlpacaBridge is arm64-only.")
    endif()
    set(QHY_SDK_ROOT "${ALPACACORE_ROOT}/external/QHY/sdk_linux_arm64")

    set(QHY_SDK_INCLUDE  "${QHY_SDK_ROOT}/usr/local/include")
    set(QHY_SDK_LIB_DIR  "${QHY_SDK_ROOT}/usr/local/lib")
    # Use the shared library to avoid embedding SDK global constructors in the
    # server binary (which would run before main() and can crash if the camera
    # is not yet firmware-loaded).
    set(QHY_LIB_PATH     "${QHY_SDK_LIB_DIR}/libqhyccd.so")

    if(NOT EXISTS "${QHY_SDK_INCLUDE}/qhyccd.h")
        message(FATAL_ERROR "QHY SDK header not found at ${QHY_SDK_INCLUDE}/qhyccd.h")
    endif()

    if(NOT EXISTS "${QHY_LIB_PATH}")
        message(FATAL_ERROR "QHY SDK shared library not found at ${QHY_LIB_PATH}")
    endif()

    set(QHY_SOURCES
        qhy_sdk_wrapper.cpp
        qhy_camera_driver.cpp
        qhy_filterwheel_driver.cpp
        qhy_cfw3_protocol_wrapper.cpp
        qhy_cfw3_filterwheel_driver.cpp
        qhy_qfocuser_protocol_wrapper.cpp
        qhy_focuser_driver.cpp
        qhy_catalog.cpp
    )

    add_library(alpacacore_qhy STATIC ${QHY_SOURCES})

    # The source that calls the vendor C API and the SDK header, for the fake C library tests, which compile it again
    # against a fake in place of libqhyccd (testing instructions, #2878, #2899).
    set_target_properties(alpacacore_qhy PROPERTIES
        ALPACACORE_SDK_WRAPPER_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/qhy_sdk_wrapper.cpp"
        ALPACACORE_SDK_INCLUDE_DIRS "${QHY_SDK_INCLUDE}")

    target_include_directories(alpacacore_qhy PRIVATE
        ${CMAKE_SOURCE_DIR}/include
    )

    # Base drivers, logging and AsyncConnectable live in alpacacore; this vendor
    # links down to it, never the reverse (open-astro#710).
    target_link_libraries(alpacacore_qhy PRIVATE alpacacore)

    # SYSTEM: the vendored SDK headers trip -Werror otherwise (earlier
    # SDK releases shipped qhyccdcamdef.h with QHY26800A_MAX_WIDTH defined twice with
    # different values -- a vendor bug we don't get to fix; 26.07.28 comments
    # one pair out, and SYSTEM stays so the next header slip cannot break the build).
    target_include_directories(alpacacore_qhy SYSTEM PRIVATE
        ${QHY_SDK_INCLUDE}
    )

    # Link the shared library; also add the SDK lib dir to the RPATH so the
    # installed binary can find libqhyccd.so without LD_LIBRARY_PATH.
    target_link_libraries(alpacacore_qhy PRIVATE ${QHY_LIB_PATH})
    set_target_properties(alpacacore_qhy PROPERTIES
        BUILD_RPATH   "${QHY_SDK_LIB_DIR}"
        INSTALL_RPATH "/usr/local/lib"
    )

    if(UNIX)
        find_package(PkgConfig)
        if(PkgConfig_FOUND)
            pkg_check_modules(LIBUSB QUIET IMPORTED_TARGET libusb-1.0)
            pkg_check_modules(LIBUDEV QUIET IMPORTED_TARGET libudev)
        endif()

        if(LIBUSB_FOUND)
            target_include_directories(alpacacore_qhy PRIVATE ${LIBUSB_INCLUDE_DIRS})
            target_compile_options(alpacacore_qhy PRIVATE ${LIBUSB_CFLAGS_OTHER})
            if(TARGET PkgConfig::LIBUSB)
                target_link_libraries(alpacacore_qhy PRIVATE PkgConfig::LIBUSB)
            else()
                target_link_libraries(alpacacore_qhy PRIVATE ${LIBUSB_LIBRARIES})
            endif()
        else()
            find_library(LIBUSB_LIBRARY NAMES usb-1.0 libusb-1.0)
            if(LIBUSB_LIBRARY)
                target_link_libraries(alpacacore_qhy PRIVATE ${LIBUSB_LIBRARY})
            else()
                message(FATAL_ERROR "libusb-1.0 not found; install libusb-1.0-0-dev.")
            endif()
        endif()

        if(LIBUDEV_FOUND)
            target_include_directories(alpacacore_qhy PRIVATE ${LIBUDEV_INCLUDE_DIRS})
            target_compile_options(alpacacore_qhy PRIVATE ${LIBUDEV_CFLAGS_OTHER})
            if(TARGET PkgConfig::LIBUDEV)
                target_link_libraries(alpacacore_qhy PRIVATE PkgConfig::LIBUDEV)
            else()
                target_link_libraries(alpacacore_qhy PRIVATE ${LIBUDEV_LIBRARIES})
            endif()
        else()
            find_library(LIBUDEV_LIBRARY NAMES udev libudev)
            if(LIBUDEV_LIBRARY)
                target_link_libraries(alpacacore_qhy PRIVATE ${LIBUDEV_LIBRARY})
            else()
                message(FATAL_ERROR "libudev not found; install libudev-dev.")
            endif()
        endif()

        find_package(Threads REQUIRED)
        target_link_libraries(alpacacore_qhy PRIVATE Threads::Threads rt)
    endif()

endif()
