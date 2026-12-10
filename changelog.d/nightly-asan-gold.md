### Changed (tooling)

- **Nightly build: the ASan + UBSan link uses gold**, CI. Both 2026-12-07 nightlies after the 6.0 merge-down (runs 47803052726 and 47830088700) failed to link the all-vendor ASan test binary: `relocation truncated to fit: R_AARCH64_CALL26` against glibc, Catch2 and the ZWO and SVBONY SDK archives. BFD ld could not reach its aarch64 long-branch stubs across a binary that large; `-fuse-ld=gold` links it, as the coverage build has done since #3273.
