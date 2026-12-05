### Fixed (CI)

- **The weekly Mull run builds again**, `.github/workflows/mutation-weekly.yml` and `AlpacaCore/tests/test_remotealpaca_client.cpp`, issue #3240. The 2026-12-05 run on `2cc63a4` failed in two rows. The five RemoteAlpaca shards stopped on a clang 18 `-Werror` error: a test lambda captured `client` and did not use it, which gcc does not report. The gphoto row stopped at the link with `cannot find -lomp`: Debian's `libraw.pc` links with `-fopenmp`, which clang resolves to LLVM's OpenMP runtime, so the row now installs `libomp-18-dev`.
