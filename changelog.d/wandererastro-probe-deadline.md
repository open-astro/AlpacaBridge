### Fixed

- **WandererAstro: a status stream that never goes quiet no longer keeps Connect or a port probe waiting past its deadline**. The Box, Cover, SFW filter wheel and Rotator wrappers read one token or line at a time and checked their deadline only when a read found the line empty. A device that kept streaming terminated tokens with no identity token, or endless overlong input, held Connect forever. The 2026-12-07 nightly hit it on arm64 under ASan: `headerless status never establishes a connection` timed out after 900 s. Each loop now stops at its deadline whatever the line does.
