cmake_minimum_required(VERSION 3.20)

set(WANDERERASTRO_SOURCES
    wandererastro_protocol_wrapper.cpp
    wandererastro_covercalibrator_driver.cpp
    wandererastro_rotator_protocol_wrapper.cpp
    wandererastro_rotator_driver.cpp
    wandererastro_filterwheel_protocol_wrapper.cpp
    wandererastro_filterwheel_driver.cpp
    wandererastro_box_protocol_wrapper.cpp
    wandererastro_box_switch_driver.cpp
    wandererastro_stream_session.cpp
    wandererastro_catalog.cpp
)

add_library(alpacacore_wandererastro STATIC ${WANDERERASTRO_SOURCES})

target_include_directories(alpacacore_wandererastro PRIVATE
    ${CMAKE_SOURCE_DIR}/include
)

# Base drivers, logging and AsyncConnectable live in alpacacore; this vendor
# links down to it, never the reverse (open-astro#710).
target_link_libraries(alpacacore_wandererastro PRIVATE alpacacore)

# WandererCover uses an ASCII serial protocol over a CH340 USB-serial link.
# No external SDK is required — only POSIX APIs and a reader thread.
find_package(Threads REQUIRED)
target_link_libraries(alpacacore_wandererastro PRIVATE Threads::Threads)
