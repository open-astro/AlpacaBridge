cmake_minimum_required(VERSION 3.20)

# Devices that speak the Alnitak generic commands over a serial port (9600 8N1). No vendor SDK.
set(ALNITAK_SOURCES
    alnitak_protocol_wrapper.cpp
    alnitak_covercalibrator_driver.cpp
    alnitak_catalog.cpp
)

add_library(alpacacore_alnitak STATIC ${ALNITAK_SOURCES})

target_include_directories(alpacacore_alnitak PRIVATE
    ${CMAKE_SOURCE_DIR}/include
)

find_package(Threads REQUIRED)
target_link_libraries(alpacacore_alnitak PRIVATE Threads::Threads)

# Links down to alpacacore, never the reverse (open-astro#710).
target_link_libraries(alpacacore_alnitak PRIVATE alpacacore)
