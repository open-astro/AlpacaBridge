#!/usr/bin/env bash
# Fail a Mull row whose workers times memory_max is over the runner's memory
# (mutation-weekly.yml, #3516): 16 workers at the 3G default lost the 16 GB
# runner after 4.6 hours (#3274). Reads ROW (its name, for the error), WORKERS
# (empty: nproc, as the run step does) and MEMORY_MAX (empty: 3G, as
# mull-test-scope.sh does; plain bytes or a K, M, G or T suffix, base 1024 as
# systemd reads it). MEMINFO names the file MemTotal comes from, for the test
# (scripts/tests/test_mull_memory_check.py).
set -euo pipefail

row="${ROW:-this row}"
workers="${WORKERS:-$(nproc)}"
memory_max="${MEMORY_MAX:-3G}"
# Margin: Mull and the runner's own processes (the agent, systemd) stay outside every scope.
margin=$((2 * 1024 * 1024 * 1024))

if ! [[ "${workers}" =~ ^[1-9][0-9]*$ ]]; then
  echo "::error::Mull row ${row}: workers '${workers}' is not a positive integer."
  exit 1
fi
# infinity and percentages, which systemd also accepts, are refused on purpose: an uncapped row is the hazard.
if ! [[ "${memory_max}" =~ ^([0-9]+)([KMGT]?)$ ]]; then
  echo "::error::Mull row ${row}: memory_max '${memory_max}' is not bytes or a K, M, G or T size."
  exit 1
fi
case "${BASH_REMATCH[2]}" in
  K) unit=1024 ;;
  M) unit=$((1024 ** 2)) ;;
  G) unit=$((1024 ** 3)) ;;
  T) unit=$((1024 ** 4)) ;;
  *) unit=1 ;;
esac
per_run=$((10#${BASH_REMATCH[1]} * unit))  # 10#: a leading zero is decimal to systemd, octal to bash

mem_total_kb="$(awk '/^MemTotal:/ { print $2 }' "${MEMINFO:-/proc/meminfo}")"
if ! [[ "${mem_total_kb}" =~ ^[0-9]+$ ]]; then
  echo "::error::Mull row ${row}: no MemTotal in ${MEMINFO:-/proc/meminfo}."
  exit 1
fi
available=$((mem_total_kb * 1024 - margin))

need=$((workers * per_run))
if [ "${need}" -gt "${available}" ]; then
  echo "::error::Mull row ${row}: ${workers} workers at memory_max ${memory_max} can use ${need} bytes, over the ${available} this runner has after a $((margin / 1024 / 1024 / 1024)) GiB margin for Mull. Lower workers or memory_max."
  exit 1
fi
echo "Mull row ${row}: ${workers} workers at ${memory_max} need ${need} of ${available} bytes (MemTotal ${mem_total_kb} kB)."
