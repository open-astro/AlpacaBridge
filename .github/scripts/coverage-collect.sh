#!/usr/bin/env bash
# Usage: coverage-collect.sh OUT.json
# Collects the coverage counters of the tree run_all_tests.sh builds into one
# gcovr JSON file. AlpacaHTTP/build holds AlpacaCore as a subdirectory, and both
# suites write the same .gcda files there (issue #1251). build-vendors-shard
# calls it twice, before and after the [stress] cases (issue #3371), so both
# reports have the same filters. --exclude-throw-branches drops the exception
# branches gcc emits at every call that can throw (about 30% of all branches,
# issue #2958): the branch numbers count decisions the code makes.
set -euo pipefail

out="${1:?usage: coverage-collect.sh OUT.json}"
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
mkdir -p "$(dirname "${out}")"
gcovr --root . -j "$(nproc)" \
  --exclude '.*/tests/' \
  --exclude '.*/external/' \
  --exclude '.*/examples/' \
  --exclude '.*/build[^/]*/' \
  --gcov-ignore-parse-errors=all \
  --exclude-throw-branches \
  --filter 'AlpacaCore/(src|include)/' \
  --filter 'AlpacaHTTP/(src|include)/' \
  --json "${out}" \
  AlpacaHTTP/build
