#!/usr/bin/env bash
# Mull's `--test-program` (mutation-weekly.yml, #3259): run the real test binary,
# named by MULL_TEST_BINARY, in its own memory scope: MULL_TEST_MEMORY_MAX, a
# systemd size, 3G when unset or empty (a row's `memory_max`, #3274). A mutant that
# allocates without end (gphoto's zero-length bulb poll) is then killed alone,
# which Mull counts as killed, and Mull itself runs outside any limit. Mull
# picks the mutant through an environment variable, so sudo and the scope must
# pass the environment on (--preserve-env; a scope inherits systemd-run's).
# --abort: Catch2 stops at the first failed check. One failure already kills the
# mutant, so the rest of the binary (14 minutes for Celestron) changes no verdict.
# A [!shouldfail] case that fails as expected does not count.
set -euo pipefail
exec sudo --preserve-env systemd-run --quiet --scope -p "MemoryMax=${MULL_TEST_MEMORY_MAX:-3G}" -p MemorySwapMax=0 \
  --uid="$(id -u)" --gid="$(id -g)" -- "${MULL_TEST_BINARY:?}" --abort "$@"
