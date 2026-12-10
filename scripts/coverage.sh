#!/usr/bin/env bash
#
# Per-file line coverage, measured the way CI's coverage job measures it
# (build-vendors-shard and build-vendors in .github/workflows/ci.yml, #2906):
# --coverage -O0 -g, -fprofile-update=atomic through gcc/g++ wrappers (the
# [stress] cases are multi-threaded, and ccache must not see the option; see
# .github/scripts/coverage-compilers.sh), and gcovr with CI's excludes, filters
# and --gcov-ignore-parse-errors=all.
#
# Usage, from anywhere in the checkout:
#   scripts/coverage.sh [-j N] [--filter REGEX] [--test 'COMMAND'] [BUILD_DIR] [-- CMAKE_ARGS...]
#
#   BUILD_DIR   default AlpacaHTTP/build-coverage. Its first path component picks
#               the CMake project: AlpacaHTTP builds both suites in one tree, as
#               run_all_tests.sh does; AlpacaCore builds the core suite alone.
#               A new directory, or one this script made: a tree configured
#               without --coverage is refused (CMake caches CXXFLAGS on the first
#               configure). A second run in the same directory rebuilds
#               incrementally and clears the old counters.
#   -j N        build jobs (default nproc); ctest runs 2N, as run_all_tests.sh does.
#   --filter    gcovr --filter for the files you are working on (default CI's
#               'AlpacaCore/(src|include)/' and 'AlpacaHTTP/(src|include)/').
#   --test      command run in BUILD_DIR (default: ctest over the whole tree), e.g.
#               'AlpacaCore/tests/alpacacore_tests "[astroasis]"'.
#   CMAKE_ARGS  passed to the first configure, e.g.
#               -DALPACACORE_ENABLE_ALL_VENDORS=OFF -DALPACACORE_ENABLE_ASTROASIS=ON
#
# Writes BUILD_DIR/coverage.txt (per-file line coverage) and BUILD_DIR/coverage.json
# (gcovr JSON, the shape scripts/coverage_ratchet.py reads). Compare it with main:
#   gh run download <main push run id> --repo open-astro/AlpacaBridge -n coverage -D /tmp/main-cov
#   python3 scripts/coverage_ratchet.py --base /tmp/main-cov/combined-raw.json \
#       --pr AlpacaHTTP/build-coverage/coverage.json [--only 'AlpacaCore/src/vendors/astroasis/']
# A run of part of the suite reaches less of the shared code than CI's full run,
# so restrict that comparison with --only to the files the run is about. CI's
# report (all vendors, three shards merged) stays the record. Exits non-zero when
# the build or the tests fail; the coverage files are still written after a
# test failure.
set -euo pipefail

usage() { sed -n '/^# Usage/,/^# Writes/p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT_DIR}"

jobs="$(nproc 2>/dev/null || echo 4)"
filters=()
test_cmd=""
build=""
while [ $# -gt 0 ]; do
  case "$1" in
    -j) [ $# -ge 2 ] || usage; jobs="$2"; shift 2 ;;
    --filter) [ $# -ge 2 ] || usage; filters+=(--filter "$2"); shift 2 ;;
    --test) [ $# -ge 2 ] || usage; test_cmd="$2"; shift 2 ;;
    --) shift; break ;;
    -h|--help) usage ;;
    -*) echo "unknown option: $1" >&2; usage ;;
    *) [ -z "${build}" ] || usage; build="$1"; shift ;;
  esac
done
build="${build:-AlpacaHTTP/build-coverage}"
build="${build%/}"
project="${build%%/*}"
case "${project}" in
  AlpacaHTTP) project_args=(-DALPACAHTTP_BUILD_TESTS=ON -DALPACACORE_BUILD_TESTS=ON) ;;
  AlpacaCore) project_args=(-DALPACACORE_BUILD_TESTS=ON) ;;
  *) echo "BUILD_DIR must be under AlpacaHTTP/ or AlpacaCore/ (got ${build})" >&2; exit 2 ;;
esac
[ ${#filters[@]} -gt 0 ] || filters=(--filter 'AlpacaCore/(src|include)/' --filter 'AlpacaHTTP/(src|include)/')
command -v gcovr >/dev/null || { echo "gcovr not found: sudo apt install gcovr" >&2; exit 2; }

cache="${build}/CMakeCache.txt"
if [ -f "${cache}" ] && ! grep -q '^CMAKE_CXX_FLAGS:STRING=.*--coverage' "${cache}"; then
  echo "${build} was configured without --coverage; use a new directory" >&2
  exit 2
fi

# The wrappers live in the build tree and are never deleted, because CMake
# caches their path: a rebuild (a mutation check) runs them again.
wrap="${build}/coverage-cc"
mkdir -p "${wrap}"
# ccache (CCACHE_COMPILERCHECK=content) hashes the wrapper, so it names the
# real compiler's version and the sha256 of its driver and compiler proper, as
# CI's wrapper does: a compiler upgrade changes the wrapper and the cache key.
# A wrapper is rewritten only when that text changes, so its mtime stays put.
for cc in gcc g++; do
  real="$(command -v "${cc}")"
  if [ "${cc}" = gcc ]; then proper=cc1; else proper=cc1plus; fi
  proper_path="$("${real}" -print-prog-name="${proper}")"
  text="$(
    echo '#!/bin/sh'
    echo "# $("${real}" --version | head -n1)"
    echo "# sha256 $(sha256sum "$(readlink -f "${real}")" | cut -d' ' -f1) ${cc}"
    echo "# sha256 $(sha256sum "$(readlink -f "${proper_path}")" | cut -d' ' -f1) ${proper}"
    echo "exec '$(printf '%s' "${real}" | sed "s/'/'\\\\''/g")' -fprofile-update=atomic \"\$@\""
  )"
  if [ ! -f "${wrap}/${cc}" ] || [ "$(cat "${wrap}/${cc}")" != "${text}" ]; then
    printf '%s\n' "${text}" > "${wrap}/${cc}"
    chmod +x "${wrap}/${cc}"
  fi
done

launcher=()
if command -v ccache >/dev/null; then
  launcher=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
  export CCACHE_COMPILERCHECK=content
fi

if [ ! -f "${cache}" ]; then
  CC="${ROOT_DIR}/${wrap}/gcc" CXX="${ROOT_DIR}/${wrap}/g++" \
    CXXFLAGS="--coverage -O0 -g" LDFLAGS="--coverage" \
    cmake -S "${project}" -B "${build}" -DCMAKE_BUILD_TYPE=Debug \
    "${launcher[@]}" "${project_args[@]}" "$@"
elif [ $# -gt 0 ]; then
  cmake -S "${project}" -B "${build}" "$@"
fi
cmake --build "${build}" --parallel "${jobs}"

find "${build}" -name '*.gcda' -delete
status=0
if [ -n "${test_cmd}" ]; then
  (cd "${build}" && bash -c "${test_cmd}") || status=$?
else
  ctest --test-dir "${build}" --output-on-failure --no-tests=error -j "$((jobs * 2))" || status=$?
fi
[ "${status}" -eq 0 ] || echo "tests failed (exit ${status}); coverage below is from a failing run" >&2

gcovr --root . -j "${jobs}" \
  --exclude '.*/tests/' \
  --exclude '.*/external/' \
  --exclude '.*/examples/' \
  --exclude '.*/build[^/]*/' \
  --gcov-ignore-parse-errors=all \
  --exclude-throw-branches \
  "${filters[@]}" \
  --json "${build}/coverage.json" \
  --txt "${build}/coverage.txt" \
  "${build}"
cat "${build}/coverage.txt"
echo "Wrote ${build}/coverage.txt and ${build}/coverage.json"
exit "${status}"
