cmake_minimum_required(VERSION 3.20)

# PrimaLuceLab ESATTO / SESTO SENSO 3 focusers and the ARCO rotator plugged into them, over the focuser's USB port,
# and the ALTO cover motor and the GIOTTO flat panel, each on its own port: one JSON serial protocol (115200 8N1).
# No vendor SDK. Sources: PrimaLuceLab's ASCOM driver 3.7 and INDI (AlpacaCore/external/PrimaLuceLab/
# ESATTO-ARCO-protocol.md, ALTO-protocol.md and GIOTTO-protocol.md). The ECCO2 environmental module on its own USB
# port (9600 8N1, AlpacaCore/external/PrimaLuceLab/ECCO-protocol.md).
set(PRIMALUCELAB_SOURCES
    primalucelab_json.cpp
    primalucelab_transport.cpp
    primalucelab_protocol_wrapper.cpp
    primalucelab_focuser_driver.cpp
    primalucelab_rotator_driver.cpp
    primalucelab_ecco_protocol_wrapper.cpp
    primalucelab_ecco_driver.cpp
    primalucelab_unit.cpp
    primalucelab_alto_link.cpp
    primalucelab_alto_driver.cpp
    primalucelab_giotto_link.cpp
    primalucelab_giotto_driver.cpp
    primalucelab_catalog.cpp
)

add_library(alpacacore_primalucelab STATIC ${PRIMALUCELAB_SOURCES})

target_include_directories(alpacacore_primalucelab PRIVATE
    ${CMAKE_SOURCE_DIR}/include
)

find_package(Threads REQUIRED)
target_link_libraries(alpacacore_primalucelab PRIVATE Threads::Threads)

# Links down to alpacacore, never the reverse (open-astro#710).
target_link_libraries(alpacacore_primalucelab PRIVATE alpacacore)
