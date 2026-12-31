cmake_minimum_required(VERSION 3.20)

# Pegasus Astro Falcon Rotator v2: a plain serial protocol over the unit's USB CDC
# port (115200 8N1), from the vendor's published command list. No vendor SDK.
set(PEGASUSASTRO_SOURCES
    pegasusastro_falcon_protocol_wrapper.cpp
    pegasusastro_rotator_driver.cpp
    pegasusastro_catalog.cpp
)

add_library(alpacacore_pegasusastro STATIC ${PEGASUSASTRO_SOURCES})

target_include_directories(alpacacore_pegasusastro PRIVATE
    ${CMAKE_SOURCE_DIR}/include
)

find_package(Threads REQUIRED)
target_link_libraries(alpacacore_pegasusastro PRIVATE Threads::Threads)

# Links down to alpacacore, never the reverse (open-astro#710).
target_link_libraries(alpacacore_pegasusastro PRIVATE alpacacore)
