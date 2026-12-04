# OpenWeather vendor support
# OpenWeather current weather over HTTPS

if(ALPACACORE_ENABLE_OPENWEATHER)
    message(STATUS "Building OpenWeather observing conditions driver support")

    find_package(CURL REQUIRED)

    set(OPENWEATHER_SOURCES
        openweather_observingconditions_driver.cpp
        openweather_catalog.cpp
    )

    add_library(alpacacore_openweather STATIC ${OPENWEATHER_SOURCES})

    target_include_directories(alpacacore_openweather PRIVATE
        ${CMAKE_SOURCE_DIR}/include
    )

    # Base drivers, logging and AsyncConnectable live in alpacacore; this vendor
    # links down to it, never the reverse (open-astro#710).
    target_link_libraries(alpacacore_openweather PRIVATE alpacacore)

    # HTTP only through util::HttpClient (decision 0023): the seam's libcurl
    # implementation is alpacacore_http_client, built when CURL is found.
    if(NOT TARGET alpacacore_http_client)
        message(FATAL_ERROR "OpenWeather needs alpacacore_http_client, which is built only when libcurl is found "
                            "(install libcurl4-openssl-dev, or disable ALPACACORE_ENABLE_OPENWEATHER)")
    endif()
    target_link_libraries(alpacacore_openweather PRIVATE alpacacore_http_client)

    message(STATUS "OpenWeather driver: current weather support enabled")
endif()
