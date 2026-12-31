# Open-Meteo vendor support
# Open-Meteo current weather over HTTPS

if(ALPACACORE_ENABLE_OPENMETEO)
    message(STATUS "Building Open-Meteo observing conditions driver support")

    find_package(CURL REQUIRED)

    set(OPENMETEO_SOURCES
        openmeteo_observingconditions_driver.cpp
        openmeteo_catalog.cpp
    )

    add_library(alpacacore_openmeteo STATIC ${OPENMETEO_SOURCES})

    target_include_directories(alpacacore_openmeteo PRIVATE
        ${CMAKE_SOURCE_DIR}/include
    )

    # Base drivers, logging and AsyncConnectable live in alpacacore; this vendor
    # links down to it, never the reverse (open-astro#710).
    target_link_libraries(alpacacore_openmeteo PRIVATE alpacacore)

    # HTTP only through util::HttpClient (decision 0023): the seam's libcurl
    # implementation is alpacacore_http_client, built when CURL is found.
    if(NOT TARGET alpacacore_http_client)
        message(FATAL_ERROR "Open-Meteo needs alpacacore_http_client, which is built only when libcurl is found "
                            "(install libcurl4-openssl-dev, or disable ALPACACORE_ENABLE_OPENMETEO)")
    endif()
    target_link_libraries(alpacacore_openmeteo PRIVATE alpacacore_http_client)

    message(STATUS "Open-Meteo driver: current weather support enabled")
endif()
