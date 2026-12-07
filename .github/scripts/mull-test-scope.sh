#!/usr/bin/env bash
# Mull's `--test-program` (mutation-weekly.yml, #3259): run the real test binary,
# named by MULL_TEST_BINARY, in its own 3 GB memory scope. A mutant that
# allocates without end (gphoto's zero-length bulb poll) is then killed alone,
# which Mull counts as killed, and Mull itself runs outside any limit. Mull
# picks the mutant through an environment variable, so sudo and the scope must
# pass the environment on (--preserve-env; a scope inherits systemd-run's).
set -euo pipefail
exec sudo --preserve-env systemd-run --quiet --scope -p MemoryMax=3G -p MemorySwapMax=0 \
  --uid="$(id -u)" --gid="$(id -g)" -- "${MULL_TEST_BINARY:?}" "$@"
