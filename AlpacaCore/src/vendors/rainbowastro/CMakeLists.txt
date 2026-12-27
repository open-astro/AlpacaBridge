# Rainbow Astro vendor support
# Rainbow Astro RST and MC series mounts (HUBO-i controller) use a serial or WiFi TCP LX200-style protocol
# (AlpacaCore/external/RainbowAstro/RST-protocol.md)
# No SDK required - uses standard platform serial/socket APIs

if(ALPACACORE_ENABLE_RAINBOWASTRO)
    message(STATUS "Building Rainbow Astro mount driver support")

    # rainbowastro_schema.cpp is not listed: it compiles into alpacacore_builtins in every build.
    set(RAINBOWASTRO_SOURCES
        rainbowastro_protocol_wrapper.cpp
        rainbowastro_telescope_driver.cpp
        rainbowastro_catalog.cpp
    )

    add_library(alpacacore_rainbowastro STATIC ${RAINBOWASTRO_SOURCES})

    target_include_directories(alpacacore_rainbowastro PRIVATE
        ${CMAKE_SOURCE_DIR}/include
    )

    # Base drivers, logging and AsyncConnectable live in alpacacore; this vendor
    # links down to it, never the reverse (open-astro#710).
    target_link_libraries(alpacacore_rainbowastro PRIVATE alpacacore)

    message(STATUS "Rainbow Astro driver: Serial and network connection support enabled")
endif()
