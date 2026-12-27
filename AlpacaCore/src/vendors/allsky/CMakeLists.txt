# Allsky camera cloud cover: the camera's published JPEG over HTTP(S), decoded by the vendored stb_image.

if(ALPACACORE_ENABLE_ALLSKY)
    message(STATUS "Building Allsky observing conditions driver support")

    # stb_image is pinned: the build stops when the vendored file is not the one AlpacaCore/external/stb/README.md
    # names (issue #3761). Update the README and this hash together.
    set(ALLSKY_STB_IMAGE "${CMAKE_CURRENT_SOURCE_DIR}/../../../external/stb/stb_image.h")
    set(ALLSKY_STB_IMAGE_SHA256 "dfc2aadda6295f67f677587773f25e5bf8c8ad427ed0db7c518525c91e72e020")
    file(SHA256 "${ALLSKY_STB_IMAGE}" allsky_stb_image_sha256)
    if(NOT allsky_stb_image_sha256 STREQUAL ALLSKY_STB_IMAGE_SHA256)
        message(FATAL_ERROR "${ALLSKY_STB_IMAGE} has sha256 ${allsky_stb_image_sha256}, not the pinned "
                            "${ALLSKY_STB_IMAGE_SHA256} (AlpacaCore/external/stb/README.md)")
    endif()

    set(ALLSKY_SOURCES
        allsky_image_analysis.cpp
        allsky_observingconditions_driver.cpp
        allsky_catalog.cpp
    )

    add_library(alpacacore_allsky STATIC ${ALLSKY_SOURCES})

    target_include_directories(alpacacore_allsky PRIVATE
        ${CMAKE_SOURCE_DIR}/include
    )
    # stb_image is included by allsky_image_analysis.cpp only, which compiles it JPEG-only and static.
    set_source_files_properties(allsky_image_analysis.cpp PROPERTIES
        INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../../external/stb")

    # Base drivers, logging and AsyncConnectable live in alpacacore; this vendor
    # links down to it, never the reverse (open-astro#710).
    target_link_libraries(alpacacore_allsky PRIVATE alpacacore)

    # HTTP only through util::HttpClient (decision 0023).
    if(NOT TARGET alpacacore_http_client)
        message(FATAL_ERROR "Allsky needs alpacacore_http_client, which is built only when libcurl is found "
                            "(install libcurl4-openssl-dev, or disable ALPACACORE_ENABLE_ALLSKY)")
    endif()
    target_link_libraries(alpacacore_allsky PRIVATE alpacacore_http_client)

    message(STATUS "Allsky driver: cloud cover support enabled")
endif()
