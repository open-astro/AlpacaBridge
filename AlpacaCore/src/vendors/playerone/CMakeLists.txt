# Player One vendor support
# Uses vendored SDKs in external/PlayerOne/PlayerOne_Camera_SDK_Linux
# (cameras) and external/PlayerOne/PlayerOne_FilterWheel_SDK_Linux
# (Phoenix filter wheel).

if(ALPACACORE_ENABLE_PLAYERONE)
    message(STATUS "Building Player One camera and filter wheel driver support")

    get_filename_component(ALPACACORE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
    set(PLAYERONE_SDK_ROOT "${ALPACACORE_ROOT}/external/PlayerOne/PlayerOne_Camera_SDK_Linux")
    set(PLAYERONE_SDK_INCLUDE "${PLAYERONE_SDK_ROOT}/include")
    set(PLAYERONE_PW_SDK_ROOT "${ALPACACORE_ROOT}/external/PlayerOne/PlayerOne_FilterWheel_SDK_Linux")
    set(PLAYERONE_PW_SDK_INCLUDE "${PLAYERONE_PW_SDK_ROOT}/include")

    if(NOT EXISTS "${PLAYERONE_SDK_INCLUDE}/PlayerOneCamera.h")
        message(FATAL_ERROR "Player One SDK header not found at ${PLAYERONE_SDK_INCLUDE}/PlayerOneCamera.h")
    endif()
    if(NOT EXISTS "${PLAYERONE_PW_SDK_INCLUDE}/PlayerOnePW.h")
        message(FATAL_ERROR "Player One filter wheel SDK header not found at ${PLAYERONE_PW_SDK_INCLUDE}/PlayerOnePW.h")
    endif()

    # Linux arm64 only (Raspberry Pi 4/5, Rockchip SBCs, OrangePi, iOptron iMate)
    if(NOT UNIX)
        message(FATAL_ERROR "Player One driver is supported on Linux only.")
    endif()
    if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
        message(FATAL_ERROR "Unsupported architecture for Player One SDK: ${CMAKE_SYSTEM_PROCESSOR}. AlpacaBridge is arm64-only.")
    endif()
    set(PLAYERONE_LIB_DIR "${PLAYERONE_SDK_ROOT}/lib/arm64")
    set(PLAYERONE_PW_LIB_DIR "${PLAYERONE_PW_SDK_ROOT}/lib/arm64")

    set(PLAYERONE_LIB_PATH "${PLAYERONE_LIB_DIR}/libPlayerOneCamera.so")
    set(PLAYERONE_PW_LIB_PATH "${PLAYERONE_PW_LIB_DIR}/libPlayerOnePW.so")

    if(NOT EXISTS "${PLAYERONE_LIB_PATH}")
        message(FATAL_ERROR "Player One SDK shared library not found at ${PLAYERONE_LIB_PATH}")
    endif()
    if(NOT EXISTS "${PLAYERONE_PW_LIB_PATH}")
        message(FATAL_ERROR "Player One filter wheel SDK shared library not found at ${PLAYERONE_PW_LIB_PATH}")
    endif()

    set(PLAYERONE_SOURCES
        playerone_sdk_wrapper.cpp
        playerone_camera_binding.cpp
        playerone_camera_driver.cpp
        playerone_switch_driver.cpp
        playerone_pw_wrapper.cpp
        playerone_filterwheel_driver.cpp
        playerone_catalog.cpp
        playerone_camera_listing.cpp
    )

    add_library(alpacacore_playerone STATIC ${PLAYERONE_SOURCES})

    # The isolated SDK tests compile both wrappers against their fake C APIs.
    set_target_properties(alpacacore_playerone PROPERTIES
        ALPACACORE_SDK_WRAPPER_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/playerone_sdk_wrapper.cpp;${CMAKE_CURRENT_SOURCE_DIR}/playerone_pw_wrapper.cpp"
        ALPACACORE_SDK_INCLUDE_DIRS "${PLAYERONE_SDK_INCLUDE};${PLAYERONE_PW_SDK_INCLUDE}")

    target_include_directories(alpacacore_playerone PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${PLAYERONE_SDK_INCLUDE}
        ${PLAYERONE_PW_SDK_INCLUDE}
    )

    # Base drivers, logging and AsyncConnectable live in alpacacore; this vendor
    # links down to it, never the reverse (open-astro#710).
    target_link_libraries(alpacacore_playerone PRIVATE alpacacore)

    # Link the shared libraries; RPATH covers both install paths used by the
    # workspace (/usr/local/lib via install_alpaca_service.sh) and the Debian
    # package (/usr/lib/alpacabridge via debian/rules).
    target_link_libraries(alpacacore_playerone PRIVATE
        ${PLAYERONE_LIB_PATH}
        ${PLAYERONE_PW_LIB_PATH}
    )
    set_target_properties(alpacacore_playerone PROPERTIES
        BUILD_RPATH   "${PLAYERONE_LIB_DIR};${PLAYERONE_PW_LIB_DIR}"
        INSTALL_RPATH "/usr/local/lib;/usr/lib/alpacabridge"
    )

    find_package(Threads REQUIRED)
    target_link_libraries(alpacacore_playerone PRIVATE Threads::Threads)
endif()
