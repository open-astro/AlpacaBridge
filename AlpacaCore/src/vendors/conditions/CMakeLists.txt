cmake_minimum_required(VERSION 3.20)

# The conditions safety monitor: rules over the ObservingConditions devices registered on the same
# bridge (OpenWeather, WeeWX, an allsky camera, ...). No SDK and no network of its own.

set(CONDITIONS_SOURCES
    conditions_safetymonitor_driver.cpp
    conditions_catalog.cpp
)

add_library(alpacacore_conditions STATIC ${CONDITIONS_SOURCES})

target_include_directories(alpacacore_conditions PRIVATE
    ${CMAKE_SOURCE_DIR}/include
)

find_package(Threads REQUIRED)
target_link_libraries(alpacacore_conditions PRIVATE Threads::Threads)

# Links down to alpacacore, never the reverse (open-astro#710).
target_link_libraries(alpacacore_conditions PRIVATE alpacacore)
