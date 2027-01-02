#!/usr/bin/env bash
#
# Local CI pre-flight for AlpacaBridge.
#
# Reproduces the PR gates in .github/workflows/ci.yml on this machine so a
# branch can be proven clean *before* it is pushed and a PR is opened. The
# /submit-pr skill calls this; it is also runnable by hand.
#
# The default QUICK run builds nothing. It runs the Python gates and unit
# tests, the beta VERSION split and local analysis. ShellCheck, JavaScript
# and zizmor depend on the diff. CI checks the PR's fragment requirement
# and runs the shell self-tests (CI_ONLY_STATIC_GATES in check_docs_drift.py).
# Set PR_BODY_FILE to check the PR body. The build and test gates (both
# run_all_tests.sh passes, clang-tidy and the ASan+UBSan pass) run only with
# PREFLIGHT_FULL=1 and are reported [SKIP] otherwise. CI runs every one of them on
# each PR, and the review bot waits for those CI jobs before it reviews, so a red
# build costs CI minutes, not a review round.
#
#   ./scripts/ci_preflight.sh                 # quick set, base = main
#   PREFLIGHT_FULL=1 ./scripts/ci_preflight.sh # also the build and test gates (arm64)
#   PREFLIGHT_BASE=upstream/main ./scripts/ci_preflight.sh   # fork contributors
#     (a <remote>/<branch> base is fetched first; a failed fetch or a local-branch base warns)
#     (a base that does not resolve, or shares no history with HEAD, is a hard failure)
#   PREFLIGHT_FULL=1 RUN_SANITIZERS=0 ./scripts/ci_preflight.sh # full, without ASan+UBSan
#   RUN_TSAN=1 ./scripts/ci_preflight.sh       # also run the TSan concurrency stress job
#   RUN_SCAN_BUILD=1 ./scripts/ci_preflight.sh # also run Clang Static Analyzer (advisory)
#     (RUN_TSAN and RUN_SCAN_BUILD build their own trees and work in either mode)
#   PREFLIGHT_NO_INSTALL=1 ./scripts/ci_preflight.sh         # never apt-install
#   ./scripts/ci_preflight.sh --self-test      # bash 3.2 and quick-run guards (see below)
#
# Missing analysis tools (clang-tidy, cppcheck, shellcheck, clang-format, node)
# are auto-installed via `sudo apt-get` unless PREFLIGHT_NO_INSTALL=1, in which case
# the corresponding check is reported SKIP and the run still fails loudly if a
# mandatory tool could not be obtained. CI runs these regardless, so a skip is
# never silently treated as a pass. zizmor is not in apt, so it is fetched as a
# pinned, checksum-verified release binary into a user cache (no sudo); keep
# ZIZMOR_VER / ZIZMOR_SHA256 below in sync with .github/workflows/ci.yml.
#
# Exit status: 0 only if every mandatory check passed.
#
# --self-test (issue #1453, run by the CI static-checks job) re-runs the script under
# /bin/bash -u and checks that: read_lines keeps lines literal and gives 0 elements
# on empty input; the script has no bash 4 construct; an empty diff (PREFLIGHT_BASE=HEAD)
# makes every change-scoped gate record SKIP, aborts nowhere and lists every gate; and
# a quick run records the quick-run SKIP for the build+test gates and sanitizers, and
# clang-tidy, sanitizers and both build+test gates are only reached through full_only.
# It needs no network and no compiler. It exits non-zero and names each failed check.

# Intentionally NOT using `set -e`: we want to run every gate and report a full
# summary rather than abort on the first failure. -u and pipefail still apply.
set -uo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT_DIR}" || exit 1

BASE="${PREFLIGHT_BASE:-main}"
FULL="${PREFLIGHT_FULL:-0}"

if command -v nproc >/dev/null 2>&1; then
  PARALLEL="$(nproc)"
else
  PARALLEL="4"
fi

# --- ccache (issue #529) ---------------------------------------------------
#
# run_all_tests.sh does `rm -rf` of its build tree and a full clean rebuild, and a
# PREFLIGHT_FULL=1 run runs it twice (vendors OFF, then ON) plus the ASan+UBSan
# pass, which is on by default there, plus a fourth clean build when RUN_TSAN=1,
# so every full pre-flight recompiles the whole tree 3-4 times from scratch. Route those
# compiles through ccache when it is available: CMake reads
# CMAKE_{C,CXX}_COMPILER_LAUNCHER at configure time, so exporting them here
# covers run_all_tests.sh's configures and the clang-tidy compile DB without
# editing each cmake line. Guarded on ccache being present so this is a no-op
# where it is absent, leaving CI parity unchanged. A sanitized build's objects
# have distinct cache keys and won't share with the normal builds -- CMake seeds
# CMAKE_CXX_FLAGS from the environment's CXXFLAGS at configure time, so the
# -fsanitize flags land on the compile line, and ccache hashes that line -- so
# neither the ASan+UBSan pass nor the TSan one is made cheaper by the ordinary
# builds, though successive runs of each still hit. The TSan build dir is the
# one reused across runs (the ASan pass goes through run_all_tests.sh, which
# wipes AlpacaHTTP/build every time), and there the launcher is only a cache-variable
# DEFAULT, so it is also passed explicitly (CCACHE_CMAKE_ARGS) or an older build-tsan/
# would never pick it up. Invariant: every OTHER build dir is deleted before
# it is configured (run_all_tests.sh rm -rf's AlpacaHTTP/build/, its one tree since #1251),
# which is the only reason the env var alone is enough there; a future gate
# that reuses a build tree needs "${CCACHE_CMAKE_ARGS[@]}" on its configure
# too. The scan-build gate must NOT use the launcher: a
# ccache hit returns the cached object without running c++-analyzer, so the
# second run analyzes nothing and reports 0 findings (see that gate).
CCACHE_ACTIVE=0
declare -a CCACHE_CMAKE_ARGS=()
if command -v ccache >/dev/null 2>&1; then
  export CMAKE_C_COMPILER_LAUNCHER=ccache
  export CMAKE_CXX_COMPILER_LAUNCHER=ccache
  CCACHE_CMAKE_ARGS=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
  # Zero the counters so the summary's hit rate is THIS run's, not the
  # lifetime total shared with build_and_run.sh.
  ccache --zero-stats >/dev/null 2>&1 || true
  CCACHE_ACTIVE=1
else
  # Explicitly clear the launcher so a reused build-tsan/ configured while
  # ccache WAS installed does not keep "ccache" cached and fail with
  # "ccache: command not found" after it is removed.
  CCACHE_CMAKE_ARGS=(-DCMAKE_C_COMPILER_LAUNCHER= -DCMAKE_CXX_COMPILER_LAUNCHER=)
fi

# --- result tracking -------------------------------------------------------

OVERALL=0
declare -a RESULTS=()

record() { # <status: PASS|FAIL|SKIP> <name>
  RESULTS+=("$1|$2")
  if [ "$1" = "FAIL" ]; then
    OVERALL=1
  fi
}

section() { printf '\n========== %s ==========\n' "$1"; }

# full_only <name>: true in a PREFLIGHT_FULL=1 run. In the quick run it records
# <name> as SKIP, naming how to run it and that CI always does, and returns false.
full_only() {
  if [ "${FULL}" = "1" ]; then
    return 0
  fi
  record SKIP "$1 (quick run; PREFLIGHT_FULL=1 runs it, CI always does)"
  return 1
}

# --- tool auto-install -----------------------------------------------------

APT_UPDATED=0

apt_update_once() {
  if [ "${APT_UPDATED}" != "1" ]; then
    sudo apt-get update -qq || true
    APT_UPDATED=1
  fi
}

# ensure_tool <command> <apt-package>: returns 0 if the command is available
# (installing it first when missing and allowed), non-zero otherwise.
ensure_tool() {
  local cmd="$1" pkg="$2"
  if command -v "${cmd}" >/dev/null 2>&1; then
    return 0
  fi
  if [ "${PREFLIGHT_NO_INSTALL:-0}" = "1" ]; then
    echo ">> ${cmd} missing and PREFLIGHT_NO_INSTALL=1 -- not installing."
    return 1
  fi
  if ! command -v apt-get >/dev/null 2>&1; then
    # macOS and other non-Debian hosts: never reach sudo for a tool apt cannot install.
    echo ">> ${cmd} missing and there is no apt-get here -- install ${pkg} yourself."
    return 1
  fi
  echo ">> Installing ${pkg} (provides ${cmd})..."
  apt_update_once
  sudo apt-get install -y --no-install-recommends "${pkg}" >/dev/null 2>&1
  command -v "${cmd}" >/dev/null 2>&1
}

# clang_format_pair: prints "<clang-format> <git-clang-format>". CI's format job
# runs ubuntu-24.04's clang-format 18, so the -18 pair wins when both exist; a
# newer host default formats some code differently (#1755).
clang_format_pair() {
  if command -v clang-format-18 >/dev/null 2>&1 && command -v git-clang-format-18 >/dev/null 2>&1; then
    echo "clang-format-18 git-clang-format-18"
  else
    echo "clang-format git-clang-format"
  fi
}

# Pinned PMD release for the duplication gate (keep PMD_VER / PMD_SHA256 in sync
# with the `duplication` job in .github/workflows/ci.yml; docs-drift check 2).
PMD_VER="7.31.0"
PMD_SHA256="bbffa3d79e76af8079b2c879ef47d1dff083f42b15384d08b54b15263c077925"

# ensure_pmd: prints the path of the pinned PMD launcher, downloading the
# checksum-verified release into the cache once. Never installs a JRE.
ensure_pmd() {
  local cache_dir zip launcher sum
  cache_dir="${XDG_CACHE_HOME:-${HOME}/.cache}/alpacabridge-preflight"
  launcher="${cache_dir}/pmd-bin-${PMD_VER}/bin/pmd"
  if [ -x "${launcher}" ]; then
    echo "${launcher}"
    return 0
  fi
  if [ "${PREFLIGHT_NO_INSTALL:-0}" = "1" ]; then
    return 1
  fi
  mkdir -p "${cache_dir}"
  zip="${cache_dir}/pmd-dist-${PMD_VER}-bin.zip"
  echo ">> Downloading PMD ${PMD_VER}..." >&2
  if ! curl -fsSL --retry 5 --retry-all-errors --retry-delay 10 "https://github.com/pmd/pmd/releases/download/pmd_releases%2F${PMD_VER}/pmd-dist-${PMD_VER}-bin.zip" \
      -o "${zip}"; then
    echo ">> PMD download failed." >&2
    return 1
  fi
  sum="$( (sha256sum "${zip}" 2>/dev/null || shasum -a 256 "${zip}") | cut -d' ' -f1)"
  if [ "${sum}" != "${PMD_SHA256}" ]; then
    echo ">> PMD checksum mismatch -- refusing to use the download." >&2
    rm -f "${zip}"
    return 1
  fi
  unzip -q -o "${zip}" -d "${cache_dir}" && rm -f "${zip}"
  [ -x "${launcher}" ] && echo "${launcher}"
}

# Pinned zizmor release (keep in sync with .github/workflows/ci.yml). GitHub
# release assets are immutable, so the hash is stable for a given version.
ZIZMOR_VER="1.33.1"
ZIZMOR_SHA256="aa487c792a7cbbe86e4f8dccd3b66de33b3b51813c090aaa0842d7ea08a3fc35"

# ensure_zizmor: prints a usable zizmor binary path on stdout and returns 0, or
# returns non-zero if unavailable. zizmor is not packaged in apt, so (mirroring
# CI) we download the pinned aarch64 release, verify its checksum, and cache the
# binary under the user cache dir -- no sudo, no system mutation. Progress goes
# to stderr so stdout carries only the path.
ensure_zizmor() {
  if command -v zizmor >/dev/null 2>&1; then
    command -v zizmor
    return 0
  fi
  local cache_dir bin tgz url
  cache_dir="${XDG_CACHE_HOME:-${HOME}/.cache}/alpacabridge-preflight"
  bin="${cache_dir}/zizmor-${ZIZMOR_VER}"
  # A previously cached binary needs no install, so honor it even under
  # PREFLIGHT_NO_INSTALL; that flag only blocks a fresh download.
  if [ -x "${bin}" ]; then
    echo "${bin}"
    return 0
  fi
  if [ "${PREFLIGHT_NO_INSTALL:-0}" = "1" ]; then
    return 1
  fi
  # The pinned download is the Linux aarch64 build, the one CI runs.
  if [ "$(uname -s)" != "Linux" ] || [ "$(uname -m)" != "aarch64" ]; then
    echo ">> zizmor missing; the pinned download is for Linux aarch64 only -- install zizmor ${ZIZMOR_VER} yourself." >&2
    return 1
  fi
  mkdir -p "${cache_dir}"
  tgz="${cache_dir}/zizmor-${ZIZMOR_VER}.tar.gz"
  url="https://github.com/zizmorcore/zizmor/releases/download/v${ZIZMOR_VER}/zizmor-aarch64-unknown-linux-gnu.tar.gz"
  echo ">> Downloading zizmor ${ZIZMOR_VER}..." >&2
  if ! curl -fsSL --retry 5 --retry-all-errors --retry-delay 10 "${url}" -o "${tgz}"; then
    echo ">> zizmor download failed." >&2
    return 1
  fi
  if ! echo "${ZIZMOR_SHA256}  ${tgz}" | sha256sum --check --strict - >/dev/null 2>&1; then
    echo ">> zizmor checksum mismatch -- refusing to use the download." >&2
    rm -f "${tgz}"
    return 1
  fi
  # Newer archives ship the bare `zizmor` binary at the root; fall back to a
  # full extract + search if the layout ever changes.
  if ! tar -xzf "${tgz}" -C "${cache_dir}" zizmor 2>/dev/null; then
    tar -xzf "${tgz}" -C "${cache_dir}" || { echo ">> zizmor extract failed." >&2; return 1; }
  fi
  if [ ! -f "${cache_dir}/zizmor" ]; then
    echo ">> zizmor binary not found after extraction (archive layout changed?)." >&2
    return 1
  fi
  mv "${cache_dir}/zizmor" "${bin}"
  chmod +x "${bin}"
  rm -f "${tgz}"
  echo "${bin}"
}

# --- changed-file sets -----------------------------------------------------

# read_lines <array name>: sets the named array to the lines of stdin. The bash 4
# array builtin is not used: macOS ships bash 3.2, where the quick run must work too.
read_lines() {
  local _line
  eval "$1=()"
  while IFS= read -r _line; do
    eval "$1+=(\"\${_line}\")"
  done
}

# --- self-test (issue #1453) -----------------------------------------------

# bash4_lines <file>: prints "line:text" for each bash 4 construct in <file> (the
# bracketed letters keep the pattern from matching its own line).
bash4_lines() {
  grep -nE 'map[f]ile|read[a]rray|(declare|local) +-[a-zA-Z]*[An]\b|\$\{[A-Za-z_]+(,,?|\^\^?)\}|\$\{[A-Za-z_]+\[-[0-9]+\]\}|\|[&]|[&]>>|\bco[p]roc\b' "$1"
}

# unguarded_gate_lines <file>: prints "line:text" for each gate command (a
# run_all_tests.sh, cmake -S or cmake --build call) that is not inside a top-level
# if-chain whose if/elif tests full_only, RUN_TSAN or RUN_SCAN_BUILD. Comment
# lines are ignored. Empty output means every build gate is quick-run guarded.
unguarded_gate_lines() {
  awk '
    # shortcut: function bodies are skipped (the gates run at top level), so a
    # gate call added inside a helper is not seen; widen if one ever moves there.
    /^[A-Za-z_]+\(\) *\{/ { infn = 1 }
    infn && /^\}/ { infn = 0; next }
    infn { next }
    /^if / { depth = 1; guarded = 0 }
    depth == 1 && /^(if|elif) / && /full_only|RUN_TSAN|RUN_SCAN_BUILD/ { guarded = 1 }
    /^fi([ ;]|$)/ { depth = 0; guarded = 0 }
    /^[ \t]*#/ { next }
    /run_all_tests\.sh|cmake +(--build|-S) / && !(depth == 1 && guarded) { print NR ":" $0 }
  ' "$1"
}

# Keep each tidy invocation's diagnostics private while streaming them to the caller.
check_tidy_diagnostics() (
  log="$(mktemp "${TMPDIR:-/tmp}/preflight-tidy.XXXXXX")" || exit 1
  trap 'rm -f -- "$log"' EXIT
  "$@" 2>&1 | tee "$log" || exit 1
  status=0
  grep -qE ': (warning|error):' "$log" || status=$?
  [ "$status" -eq 1 ]
)

# The single-quoted test strings are meant literally ($(...) must not expand).
# shellcheck disable=SC2016
self_test() {
  local failed=0 out n
  st_fail() { echo "SELF-TEST FAIL: $1" >&2; failed=1; }
  st_ok() { echo "SELF-TEST ok: $1"; }

  # Run under the system bash (macOS: 3.2) where one exists and is not this shell.
  if [ -x /bin/bash ] && [ "${BASH:-}" != "/bin/bash" ] && [ -z "${PREFLIGHT_SELF_TEST_REEXEC:-}" ]; then
    PREFLIGHT_SELF_TEST_REEXEC=1 exec /bin/bash "${ROOT_DIR}/scripts/ci_preflight.sh" --self-test
  fi
  echo "Self-test shell: ${BASH_VERSION:-unknown}"

  # Check 1: read_lines is literal and handles empty input.
  local -a got=()
  read_lines got < <(printf '%s\n' 'a b' '$(echo pwned)' "it's \"q\"" '`x`' '  lead' 'trail  ' 'a:b')
  if [ "${#got[@]}" -eq 7 ] && [ "${got[0]}" = 'a b' ] && [ "${got[1]}" = '$(echo pwned)' ] \
    && [ "${got[2]}" = "it's \"q\"" ] && [ "${got[3]}" = '`x`' ] \
    && [ "${got[4]}" = '  lead' ] && [ "${got[5]}" = 'trail  ' ] && [ "${got[6]}" = 'a:b' ]; then
    st_ok "read_lines keeps spaces, \$(...) and quotes literal"
  else
    st_fail "read_lines: a line differs or the count is ${#got[@]}, expected 7"
  fi
  read_lines got < <(printf '')
  if [ "${#got[@]}" -eq 0 ]; then
    st_ok "read_lines gives 0 elements on empty input"
  else
    st_fail "read_lines: empty input gave ${#got[@]} elements"
  fi

  # Check 4: no bash 4 construct anywhere in the script (the bracketed letters keep
  # this pattern from matching its own line).
  local hits
  # Each construct the pattern must catch, one per line (#2089); none may slip through.
  # Every fixture string is split with '' so this line does not match the pattern itself.
  hits="$(printf '%s\n' 'map''file -t a' 'read''array a' 'declare'' -A m' 'declare'' -n r=x' 'local'' -n r=x' \
    'echo $''{x,,}' 'echo $''{x^^}' 'echo $''{x^}' 'echo $''{x,}' 'echo $''{a[-1]}' 'cmd |''& tee' 'cmd &''>> log' \
    'co''proc cat' \
    | bash4_lines /dev/stdin | wc -l | tr -d ' ')"
  if [ "${hits}" = "13" ]; then
    st_ok "the bash 4 pattern catches each construct in its fixture"
  else
    st_fail "the bash 4 pattern caught ${hits} of 13 fixture constructs"
  fi
  if hits="$(bash4_lines "${ROOT_DIR}/scripts/ci_preflight.sh")" && [ -n "${hits}" ]; then
    st_fail "bash 4 construct in scripts/ci_preflight.sh:"
    echo "${hits}" >&2
  else
    st_ok "no bash 4 construct in scripts/ci_preflight.sh"
  fi

  # Check 2, static half: bash 3.2 aborts on an empty array expanded bare under -u
  # (bash 4.4+ does not, so the run below cannot see it). CHANGED can be empty; every
  # expansion must be the ${CHANGED[@]+"${CHANGED[@]}"} form.
  if grep -nE '(^|[^"]|[^+]")\$\{CHANGED\[[@*]\]\}' "${ROOT_DIR}/scripts/ci_preflight.sh"; then
    st_fail "CHANGED expanded without the empty-array guard"
  else
    st_ok "CHANGED is only expanded with the empty-array guard"
  fi

  # Checks 2 and 3: a quick run against an empty diff (base = HEAD).
  out="$(PREFLIGHT_BASE=HEAD PREFLIGHT_NO_INSTALL=1 PREFLIGHT_FULL=0 PREFLIGHT_SELF_TEST_REEXEC='' \
    RUN_TSAN=0 RUN_SCAN_BUILD=0 PR_BODY_FILE='' \
    /bin/bash "${ROOT_DIR}/scripts/ci_preflight.sh" 2>&1 </dev/null)" || true
  if printf '%s\n' "${out}" | grep -qE 'unbound variable|(map[f]ile|read[a]rray): command not found'; then
    st_fail "empty-diff run aborted:"
    printf '%s\n' "${out}" | grep -E 'unbound variable|(map[f]ile|read[a]rray): command not found' >&2
  else
    st_ok "empty-diff run has no unbound-variable or bash 4 builtin error"
  fi
  local summary
  summary="$(printf '%s\n' "${out}" | sed -n '/Pre-flight summary/,$p')"
  for n in 'clang-format' 'clang-tidy' 'cppcheck' 'shellcheck' 'javascript' 'zizmor'; do
    if ! printf '%s\n' "${summary}" | grep -qE "^  \[SKIP\] ${n} \(no "; then
      st_fail "empty diff: ${n} did not record SKIP (no ... changes)"
    fi
  done
  for n in 'unicode scan' 'stress-test registration' 'falsified-by' 'pr-template' 'ConformU report validation' \
    'Fake ConformU row reach' 'script self-tests' 'script unit tests' 'docs drift check' 'connect-error hook' 'serial port ownership' \
    'layering gate' 'contract sweep registration' 'vendor binaries' 'beta VERSION split' 'duplication'; do
    if ! printf '%s\n' "${summary}" | grep -qE "^  \[(PASS|SKIP|FAIL)\] ${n}"; then
      st_fail "summary does not list ${n}"
    fi
  done
  for n in 'build\+test \(vendors OFF\)' 'build\+test \(vendors ON\)' 'sanitizers'; do
    if ! printf '%s\n' "${summary}" | grep -qE "^  \[SKIP\] ${n} \(quick run; PREFLIGHT_FULL=1 runs it, CI always does\)"; then
      st_fail "quick run: ${n} did not record the quick-run SKIP"
    fi
  done
  # The inner run must not inherit the caller's RUN_TSAN, RUN_SCAN_BUILD or
  # PR_BODY_FILE: with them the self-test would build or read files (issue #2089).
  for n in 'falsified-by \(no PR body\)' 'pr-template \(no PR body\)' 'decision-records \(no PR body\)'; do
    if ! printf '%s\n' "${summary}" | grep -qE "^  \[SKIP\] ${n}"; then
      st_fail "inner quick run read the caller's PR_BODY_FILE: ${n} not recorded as SKIP"
    fi
  done
  if printf '%s\n' "${summary}" | grep -qiE '^  \[(PASS|SKIP|FAIL)\] (TSan|scan-build)'; then
    st_fail "inner quick run inherited RUN_TSAN or RUN_SCAN_BUILD from the caller"
  fi
  # Check 3, clang-tidy: the empty diff never reaches its full_only call (no C++ changes),
  # so check statically that each build gate is only run through full_only "<name>".
  for n in 'build+test (vendors OFF)' 'build+test (vendors ON)' 'clang-tidy' 'sanitizers'; do
    if ! grep -qF "full_only \"${n}\"" "${ROOT_DIR}/scripts/ci_preflight.sh"; then
      st_fail "build gate ${n} is not guarded by full_only"
    fi
  done
  # One guarded call per gate is not enough: a second build call elsewhere would
  # still pass the loop above (issue #2089). Every gate command in the script must
  # sit in a top-level if-chain that tests full_only, RUN_TSAN or RUN_SCAN_BUILD.
  hits="$(unguarded_gate_lines "${ROOT_DIR}/scripts/ci_preflight.sh")"
  if [ -n "${hits}" ]; then
    st_fail "build gate command outside a full_only branch:"
    echo "${hits}" >&2
  fi
  hits="$(printf '%s\n' 'if full_only "x"; then' '  ./run_all_tests.sh' 'fi' 'cmake --build AlpacaHTTP/build' \
    'if [ "${RUN_TSAN:-0}" = "1" ]; then' '  cmake -S AlpacaCore -B t' 'fi' | unguarded_gate_lines /dev/stdin)"
  if [ "${hits}" = "4:cmake --build AlpacaHTTP/build" ]; then
    st_ok "unguarded_gate_lines reports only the unguarded build call"
  else
    st_fail "unguarded_gate_lines fixture: expected '4:cmake --build AlpacaHTTP/build', got '${hits}'"
  fi
  # Both jobs run at once and must classify only their own diagnostics.
  local clean_pid diagnostic_pid clean_status diagnostic_status
  check_tidy_diagnostics printf '%s\n' 'clean' >/dev/null &
  clean_pid=$!
  check_tidy_diagnostics printf '%s\n' 'fixture.cpp:1:1: warning: synthetic finding' >/dev/null &
  diagnostic_pid=$!
  clean_status=0
  diagnostic_status=0
  wait "${clean_pid}" || clean_status=$?
  wait "${diagnostic_pid}" || diagnostic_status=$?
  if [ "${clean_status}" -eq 0 ] && [ "${diagnostic_status}" -eq 1 ] &&
     ! check_tidy_diagnostics false >/dev/null; then
    st_ok "parallel tidy gates isolate their diagnostics and reject command failures"
  else
    st_fail "parallel tidy gates failed to isolate their diagnostics or detect a command failure"
  fi

  # Gate 1 prefers clang-format 18, the version CI's format job runs (#1755).
  local stub_dir
  stub_dir="$(mktemp -d)"
  for n in clang-format git-clang-format clang-format-18 git-clang-format-18; do
    printf '#!/bin/sh\n' > "${stub_dir}/${n}"
    chmod +x "${stub_dir}/${n}"
  done
  if [ "$(PATH="${stub_dir}" clang_format_pair)" = "clang-format-18 git-clang-format-18" ]; then
    st_ok "clang_format_pair picks clang-format-18 when both -18 tools exist"
  else
    st_fail "clang_format_pair did not pick clang-format-18 with both -18 tools on PATH"
  fi
  rm -f "${stub_dir}/git-clang-format-18"
  if [ "$(PATH="${stub_dir}" clang_format_pair)" = "clang-format git-clang-format" ]; then
    st_ok "clang_format_pair falls back to the unversioned pair"
  else
    st_fail "clang_format_pair did not fall back to the unversioned pair"
  fi
  rm -rf "${stub_dir}"
  if [ "${failed}" -eq 0 ]; then
    st_ok "empty-diff and quick-run summary lists every gate; every build gate (build+test, clang-tidy, sanitizers) is quick-run guarded"
  fi
  return "${failed}"
}

if [ "${1:-}" = "--self-test" ]; then
  self_test
  exit $?
fi

# Refresh the base from the remote it names (issue #708). BASE is <remote>/<branch>
# when its prefix is a configured remote; a failed fetch is a warning, not fatal,
# so an offline run still diffs against the cached ref. A plain local branch
# (the default `main`) is never fetched. A base starting with '-' would reach git
# as an option (`--output=FILE` makes git log overwrite FILE), and a branch part
# holding ':' would be a refspec that writes a local ref, so both are refused.
if [[ "${BASE}" == -* || "${BASE}" == */*:* ]]; then
  echo "ERROR: PREFLIGHT_BASE='${BASE}' is not a branch name or <remote>/<branch>." >&2
  exit 1
fi
base_remote="${BASE%%/*}"
if [[ "${BASE}" == */* ]] && git remote | grep -Fxq -e "${base_remote}"; then
  if ! fetch_err="$(git fetch --no-tags -- "${base_remote}" "${BASE#*/}" 2>&1 >/dev/null)"; then
    if cached_date="$(git log -1 --format=%cI "${BASE}" 2>/dev/null)" && [[ -n "${cached_date}" ]]; then
      echo "WARNING: could not refresh '${BASE}' (${fetch_err//$'\n'/ }); using cached ref from ${cached_date}" >&2
    fi
  fi
else
  local_note=""
  if local_date="$(git log -1 --format=%cI "${BASE}" 2>/dev/null)" && [[ -n "${local_date}" ]]; then
    local_note=" (cached ref from ${local_date})"
  fi
  echo "WARNING: '${BASE}' is a local branch, not refreshed${local_note}; run git fetch or set PREFLIGHT_BASE=<remote>/<branch>" >&2
fi
# Fail fast when the base cannot be resolved (issue #601): an empty diff would
# make every change-scoped gate skip and the run end "Safe to push".
if ! git rev-parse --verify --quiet "${BASE}^{commit}" >/dev/null; then
  {
    echo "ERROR: cannot resolve the diff base '${BASE}' to a commit."
    echo "Fetch the remote it names, or set PREFLIGHT_BASE to a ref that exists, e.g.:"
    echo "  git remote add upstream https://github.com/open-astro/AlpacaBridge.git && git fetch upstream"
    echo "  PREFLIGHT_BASE=upstream/main ./scripts/ci_preflight.sh"
  } >&2
  exit 1
fi
if ! MERGE_BASE="$(git merge-base "${BASE}" HEAD 2>/dev/null)"; then
  {
    echo "ERROR: no merge-base between the diff base '${BASE}' and HEAD."
    echo "The history is probably shallow or the base is unrelated: run"
    echo "  git fetch --unshallow"
    echo "or set PREFLIGHT_BASE to a ref that shares history with HEAD."
  } >&2
  exit 1
fi
echo "Diff base: ${BASE} (merge-base ${MERGE_BASE})"

read_lines CHANGED < <(git diff --name-only "${MERGE_BASE}" HEAD)

# C/C++ files anywhere in the diff (for clang-format).
# No `grep -q` on ${CHANGED}: it exits at the first match, and with pipefail a long list then reads as no match
# (printf gets SIGPIPE), which skips the gate (#4401).
have_cpp_changes() {
  printf '%s\n' ${CHANGED[@]+"${CHANGED[@]}"} | grep -E '\.(c|cc|cpp|cxx|h|hh|hpp|hxx)$' >/dev/null
}

# C/C++ files under our authored src/include trees (for clang-tidy / cppcheck).
read_lines SRC_CPP_FILES < <(
  git diff --name-only --diff-filter=ACMR "${MERGE_BASE}" HEAD -- \
    AlpacaCore/src AlpacaCore/include AlpacaHTTP/src AlpacaHTTP/include \
    | grep -E '\.(c|cc|cpp|cxx|h|hpp|hxx)$' || true
)

# Shell scripts we author (mirrors the static-checks job's ShellCheck selection).
read_lines SH_FILES < <(
  {
    printf '%s\n' ${CHANGED[@]+"${CHANGED[@]}"} | grep -E '\.sh$' | grep -v '^AlpacaCore/external/'
    for f in debian/alpacabridge.postinst debian/alpacabridge.postrm debian/alpacabridge.prerm debian/alpacabridge-software-update debian/alpacabridge-set-update-channel debian/alpacabridge-suite-install debian/alpacabridge-tailscale; do
      printf '%s\n' ${CHANGED[@]+"${CHANGED[@]}"} | grep -x "${f}" >/dev/null && echo "${f}"
    done
  } | sort -u
)

# Hand-written web UI JavaScript (served static, no build step) and its tests.
read_lines JS_FILES < <(
  printf '%s\n' ${CHANGED[@]+"${CHANGED[@]}"} | grep -E '^(AlpacaHTTP/web/.*\.js|AlpacaHTTP/tests/web/.*\.js)$' || true
)

have_workflow_changes() {
  printf '%s\n' ${CHANGED[@]+"${CHANGED[@]}"} | grep -E '^\.github/workflows/' >/dev/null
}

# --- gate 1: clang-format (changed lines) ----------------------------------

section "clang-format (changed lines)"
if ! have_cpp_changes; then
  echo "No C/C++ changes -- skipping."
  record SKIP "clang-format (no C/C++ changes)"
elif read -r fmt_cmd gcf_cmd <<<"$(clang_format_pair)" \
     && { [ "${fmt_cmd}" = "clang-format-18" ] || ensure_tool clang-format clang-format; }; then
  echo "Using $("${fmt_cmd}" --version 2>/dev/null | head -1)"
  fmt_diff="$("${gcf_cmd}" --binary "$(command -v "${fmt_cmd}")" --commit "${MERGE_BASE}" --diff \
    --extensions c,cc,cpp,cxx,h,hh,hpp,hxx 2>/dev/null)"
  if [ "${fmt_diff}" = "no modified files to format" ] || \
     [ "${fmt_diff}" = "clang-format did not modify any files" ]; then
    echo "Formatting OK."
    record PASS "clang-format"
  else
    echo "${fmt_diff}"
    echo "Fix with: ${gcf_cmd} --binary $(command -v "${fmt_cmd}") ${MERGE_BASE}"
    record FAIL "clang-format"
  fi
else
  echo "clang-format unavailable -- CI will still enforce it."
  record SKIP "clang-format (tool missing)"
fi

# --- gate 2: unicode / Trojan-Source scan ----------------------------------

section "Unicode / Trojan-Source scan"
if python3 .github/scripts/check-unicode.py --self-test && python3 .github/scripts/check-unicode.py; then
  record PASS "unicode scan"
else
  record FAIL "unicode scan"
fi

# --- gate 2b: [stress] concurrency-suite registration ----------------------

section "Stress-test registration"
if python3 scripts/check_stress_registration.py --self-test && python3 scripts/check_stress_registration.py; then
  record PASS "stress-test registration"
else
  record FAIL "stress-test registration"
fi

# --- script tests from static-checks ----------------------------------------

section "Script self-tests"
if python3 scripts/check_adr_authorization.py --self-test \
   && python3 scripts/check_adr_scope.py --self-test \
   && python3 -I scripts/ci_build_reach.py --self-test \
   && python3 scripts/nightly_version.py --self-test \
   && python3 scripts/prune_actions_caches.py --self-test \
   && python3 scripts/close_linked_issues.py --self-test \
   && python3 scripts/scheduled_run_issue.py --self-test \
   && python3 -I scripts/mutation_survivors.py --self-test \
   && python3 scripts/check_issue_labels.py --self-test \
   && python3 scripts/stale_issues.py --self-test; then
  record PASS "script self-tests"
else
  record FAIL "script self-tests"
fi

section "Script unit tests"
if python3 -I -m unittest discover -s scripts/tests; then
  record PASS "script unit tests"
else
  record FAIL "script unit tests"
fi

# --- PR body: decision records ---------------------------------------------

section "Decision records (PR body)"
if [ -z "${PR_BODY_FILE:-}" ]; then
  record SKIP "decision-records (no PR body)"
elif [ ! -f "${PR_BODY_FILE}" ]; then
  echo "decision-records: PR_BODY_FILE is set but ${PR_BODY_FILE} does not exist"
  record FAIL "decision-records"
elif python3 scripts/check_adr_scope.py --base "${MERGE_BASE}" --body-file "${PR_BODY_FILE}"; then
  record PASS "decision-records"
else
  record FAIL "decision-records"
fi

# --- gate 2b2: Falsified by: lines for new test cases -----------------------

section "Falsified-by (PR body)"
if python3 scripts/check_falsified_by.py --self-test; then
  if [ -z "${PR_BODY_FILE:-}" ]; then
    record SKIP "falsified-by (no PR body)"
  elif [[ "$(git branch --show-current 2>/dev/null)" == merge-down/* ]] \
       && python3 scripts/merge_down.py --exempt --head-ref "$(git branch --show-current 2>/dev/null)" \
            --base-ref "${BASE}" --base-rev "${MERGE_BASE}" \
            --stable-remote "$(if [[ "${BASE}" == */* ]] && git remote | grep -Fxq -e "${base_remote}"; then echo "${base_remote}"; else echo origin; fi)"; then
    # Same exemption, same script as the falsified-by CI job: a merge down
    # (merge-down/X.Y-to-<target> against that target, nothing that is not
    # already on stable/X.Y) carries test cases already gated on their fix PRs
    # (docs/beta-channel.md). Set PREFLIGHT_BASE to the PR's base.
    record SKIP "falsified-by (merge down)"
  elif [ ! -f "${PR_BODY_FILE}" ]; then
    echo "falsified-by: PR_BODY_FILE is set but ${PR_BODY_FILE} does not exist"
    record FAIL "falsified-by"
  elif FALSIFIED_BASE="${MERGE_BASE}" python3 scripts/check_falsified_by.py --body-file "${PR_BODY_FILE}"; then
    record PASS "falsified-by"
  else
    record FAIL "falsified-by"
  fi
else
  record FAIL "falsified-by"
fi

# --- gate 2b3: PR body follows the PR template ------------------------------

section "PR template (PR body)"
if python3 scripts/check_pr_template.py --self-test; then
  if [ -z "${PR_BODY_FILE:-}" ]; then
    record SKIP "pr-template (no PR body)"
  elif [ ! -f "${PR_BODY_FILE}" ]; then
    echo "pr-template: PR_BODY_FILE is set but ${PR_BODY_FILE} does not exist"
    record FAIL "pr-template"
  elif python3 scripts/check_pr_template.py --body-file "${PR_BODY_FILE}"; then
    record PASS "pr-template"
  else
    record FAIL "pr-template"
  fi
else
  record FAIL "pr-template"
fi

# --- gate 2c: ConformU report validation ------------------------------------

section "ConformU report validation"
if python3 scripts/check_conformu_reports.py --self-test && python3 scripts/check_conformu_reports.py "${MERGE_BASE}"; then
  record PASS "ConformU report validation"
else
  record FAIL "ConformU report validation"
fi

section "Fake ConformU row reach"
if python3 -I scripts/conformu_fake_reach.py --self-test && python3 -I scripts/conformu_fake_reach.py --check; then
  record PASS "Fake ConformU row reach"
else
  record FAIL "Fake ConformU row reach"
fi

# --- gate 2d: docs drift check -----------------------------------------

section "Docs drift check"
if python3 scripts/check_docs_drift.py --self-test && python3 scripts/check_docs_drift.py \
   && python3 scripts/changelog_section.py --self-test \
   && python3 scripts/changelog_fragments.py --self-test \
   && python3 scripts/changelog_fragments.py --check \
   && python3 scripts/changelog_to_deb.py --self-test \
   && python3 scripts/release_tag.py --self-test \
   && python3 scripts/release_prune.py --self-test \
   && python3 scripts/merge_down.py --self-test \
   && python3 -I scripts/coverage_ratchet.py --self-test \
   && python3 scripts/dependency_snapshot.py --self-test \
   && python3 scripts/dependency_snapshot.py --check \
   && python3 scripts/dependency_updates.py --self-test; then
  record PASS "docs drift check"
else
  record FAIL "docs drift check"
fi

# --- gate 2e: connect-error hook -------------------------------------------

section "Connect-error hook"
if python3 scripts/check_connect_error_hook.py --self-test && python3 scripts/check_connect_error_hook.py; then
  record PASS "connect-error hook"
else
  record FAIL "connect-error hook"
fi

# --- gate 2e2: serial port ownership -------------------------------------

section "Serial port ownership"
if python3 scripts/check_serial_port_ownership.py --self-test && python3 scripts/check_serial_port_ownership.py; then
  record PASS "serial port ownership"
else
  record FAIL "serial port ownership"
fi

# --- gate 2f: layering gate ------------------------------------------------

section "Layering gate"
if python3 scripts/check_layering.py --self-test && python3 scripts/check_layering.py; then
  record PASS "layering gate"
else
  record FAIL "layering gate"
fi

# --- gate 2g: cross-driver contract sweep registration ---------------------

section "Contract sweep registration"
if python3 scripts/check_contract_sweep.py --self-test && python3 scripts/check_contract_sweep.py; then
  record PASS "contract sweep registration"
else
  record FAIL "contract sweep registration"
fi

# --- gate 2h: vendored binaries match AlpacaCore/external/SHA256SUMS -------

section "Vendor binaries"
if python3 scripts/check_vendor_binaries.py; then
  record PASS "vendor binaries"
else
  record FAIL "vendor binaries"
fi

# --- gate 3: build + unit tests, vendor-neutral ----------------------------

if full_only "build+test (vendors OFF)"; then
  section "Build + tests (vendors OFF)"
  # Catch2 probe (issue #593): without it AlpacaCore/tests/CMakeLists.txt returns
  # early and ctest can only say "No tests were found", so name the cause here.
  if ! compgen -G "/usr/lib/cmake/Catch2" >/dev/null \
     && ! compgen -G "/usr/lib/*/cmake/Catch2" >/dev/null \
     && ! compgen -G "/usr/local/lib/cmake/Catch2" >/dev/null \
     && ! compgen -G "/usr/share/cmake/Catch2" >/dev/null; then
    echo "Catch2 not found: install catch2 (apt) or the AlpacaCore tests will not configure"
  fi
  if ALPACACORE_ENABLE_ALL_VENDORS=OFF ./run_all_tests.sh; then
    record PASS "build+test (vendors OFF)"
  else
    record FAIL "build+test (vendors OFF)"
  fi
fi

# --- gate 3b: the beta VERSION split ---------------------------------------
#
# Mirrors the build-test CI step: the VERSION helper both CMakeLists include
# gives project() the base version and the version defines the full string
# (docs/beta-channel.md). cmake -P only, no configure.

section "Beta VERSION split"
if scripts/check_beta_configure.sh; then
  record PASS "beta VERSION split"
else
  record FAIL "beta VERSION split"
fi

# --- gate 4: build + unit tests, all vendors -------------------------------

if full_only "build+test (vendors ON)"; then
  section "Build + tests (vendors ON)"
  # The gphoto driver links the bundled libgphoto2 (decision 0012): hint when
  # it is not installed instead of leaving a bare CMake error.
  if [ ! -e /usr/lib/alpacabridge/libgphoto2/lib/libgphoto2.so ]; then
    echo "bundled libgphoto2 not installed: run 'sudo scripts/build_bundled_gphoto.sh' once before the vendors-ON gates"
  fi
  if ALPACACORE_ENABLE_ALL_VENDORS=ON ./run_all_tests.sh; then
    record PASS "build+test (vendors ON)"
  else
    record FAIL "build+test (vendors ON)"
  fi
fi

# --- gate 5: clang-tidy (changed lines) ------------------------------------

section "clang-tidy (changed lines)"
if [ "${#SRC_CPP_FILES[@]}" -eq 0 ]; then
  echo "No changed C/C++ source files -- skipping."
  record SKIP "clang-tidy (no source changes)"
elif ! full_only "clang-tidy"; then
  echo "Needs the all-vendors build -- skipped in the quick run."
elif ensure_tool clang-tidy clang-tidy; then
  # Compile DB covering both trees (AlpacaHTTP pulls AlpacaCore in as a subdir).
  # Vendors ON so vendor sources get real compile commands (mirrors CI; with
  # vendors OFF clang-tidy interpolates commands missing the SDK include dirs).
  # The ccache launcher exported above does NOT reach compile_commands.json:
  # CMake writes the bare compiler there (verified on CMake 3.31.6 with
  # CMAKE_CXX_COMPILER_LAUNCHER=ccache: "command": "/usr/bin/c++ ..."), and
  # clang-tidy 19 ran clean against such a tree, so nothing to strip here.
  cmake -S AlpacaHTTP -B AlpacaHTTP/build \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DALPACAHTTP_BUILD_TESTS=ON \
    -DALPACACORE_BUILD_TESTS=ON \
    -DALPACACORE_ENABLE_ALL_VENDORS=ON >/dev/null
  cmake --build AlpacaHTTP/build --parallel "${PARALLEL}" >/dev/null
  tidy_diff="$(dpkg -L clang-tidy 2>/dev/null | grep -m1 -E 'clang-tidy-diff.*\.py' || true)"
  if [ -z "${tidy_diff}" ]; then
    tidy_diff="$(find /usr -name 'clang-tidy-diff*.py' 2>/dev/null | head -1)"
  fi
  if [ -z "${tidy_diff}" ]; then
    echo "clang-tidy-diff.py not found."
    record FAIL "clang-tidy (helper missing)"
  else
    if git diff -U0 --no-color "${MERGE_BASE}" -- \
      AlpacaCore/src AlpacaCore/include AlpacaHTTP/src AlpacaHTTP/include \
      | check_tidy_diagnostics python3 "${tidy_diff}" -p1 -j "${PARALLEL}" -path AlpacaHTTP/build \
        -clang-tidy-binary clang-tidy; then
      echo "clang-tidy OK."
      record PASS "clang-tidy"
    else
      record FAIL "clang-tidy"
    fi
  fi
else
  echo "clang-tidy unavailable -- CI will still enforce it."
  record SKIP "clang-tidy (tool missing)"
fi

# --- gate 6: cppcheck (changed files) --------------------------------------
#
# Keep the --suppress list identical to the cppcheck job in
# .github/workflows/ci.yml. CI builds cppcheck 2.17.x from source to match a
# Debian Trixie dev box, so this gate and CI run the same version; the shared
# suppress list keeps them in agreement (and guards older cppcheck installs,
# which classify some checks differently).

section "cppcheck (changed files)"
if [ "${#SRC_CPP_FILES[@]}" -eq 0 ]; then
  echo "No changed C/C++ source files -- skipping."
  record SKIP "cppcheck (no source changes)"
elif ensure_tool cppcheck cppcheck; then
  if cppcheck \
      --enable=warning,performance,portability \
      --inline-suppr \
      --std=c++20 \
      --language=c++ \
      --error-exitcode=2 \
      --quiet \
      --suppress=missingInclude \
      --suppress=missingIncludeSystem \
      --suppress=normalCheckLevelMaxBranches \
      --suppress=virtualCallInConstructor \
      -I AlpacaCore/include -I AlpacaHTTP/include \
      "${SRC_CPP_FILES[@]}"; then
    echo "cppcheck OK."
    record PASS "cppcheck"
  else
    record FAIL "cppcheck"
  fi
else
  echo "cppcheck unavailable -- CI will still enforce it."
  record SKIP "cppcheck (tool missing)"
fi

# --- gate 7: shellcheck (only if shell scripts changed) --------------------

section "ShellCheck"
if [ "${#SH_FILES[@]}" -eq 0 ]; then
  echo "No authored shell scripts changed -- skipping."
  record SKIP "shellcheck (no shell changes)"
elif ensure_tool shellcheck shellcheck; then
  echo "Linting: ${SH_FILES[*]}"
  if shellcheck "${SH_FILES[@]}"; then
    echo "ShellCheck OK."
    record PASS "shellcheck"
  else
    record FAIL "shellcheck"
  fi
else
  echo "shellcheck unavailable -- CI will still enforce it."
  record SKIP "shellcheck (tool missing)"
fi

# --- gate 8: javascript syntax (only if web JS changed) --------------------

section "JavaScript syntax (node --check) + unit tests (node --test)"
if [ "${#JS_FILES[@]}" -eq 0 ]; then
  echo "No web JavaScript changed -- skipping."
  record SKIP "javascript (no JS changes)"
elif ensure_tool node nodejs; then
  js_ok=1
  for f in "${JS_FILES[@]}"; do
    if ! node --check "${f}"; then
      echo "Syntax error in ${f}"
      js_ok=0
    fi
  done
  # node --check parses; it does not execute. The pure formatting helpers in
  # web/format.js have a real contract with three fallback guards, one of which
  # renders a plausible-looking WRONG time rather than an obvious failure, so
  # they get unit tests too (open-astro#385). Kept in sync with the javascript
  # job in .github/workflows/ci.yml.
  # Explicit file list, not `node --test <dir>`: the directory form works on
  # Node 20 but Node 22 resolves the path as a module and dies with
  # MODULE_NOT_FOUND. Kept identical to the CI step for that reason.
  read_lines JS_TEST_FILES < <(git ls-files 'AlpacaHTTP/tests/web/*.test.js')
  if [ "${js_ok}" -eq 1 ] && [ "${#JS_TEST_FILES[@]}" -eq 0 ]; then
    # FAIL, not skip: CI's step exits 1 on an empty list, so skipping here
    # would let a branch that renames the tests out of the glob pass locally
    # and fail in CI -- the divergence both files' "kept in sync" comments
    # exist to prevent.
    echo "No web UI JavaScript tests matched AlpacaHTTP/tests/web/*.test.js."
    js_ok=0
  elif [ "${js_ok}" -eq 1 ] && ! node --test "${JS_TEST_FILES[@]}"; then
    echo "Web UI JavaScript unit tests failed."
    js_ok=0
  fi
  if [ "${js_ok}" -eq 1 ]; then
    echo "JavaScript syntax and unit tests OK."
    record PASS "javascript"
  else
    record FAIL "javascript"
  fi
else
  echo "node unavailable -- CI will still check it."
  record SKIP "javascript (tool missing)"
fi

# --- gate 9: zizmor (only if workflows changed) ----------------------------

section "zizmor (workflow audit)"
if ! have_workflow_changes; then
  echo "No workflow changes -- skipping."
  record SKIP "zizmor (no workflow changes)"
else
  zizmor_bin="$(ensure_zizmor)"
  if [ -n "${zizmor_bin}" ]; then
    if "${zizmor_bin}" --offline .github/workflows/; then
      record PASS "zizmor"
    else
      record FAIL "zizmor"
    fi
  else
    echo "zizmor unavailable -- CI will still audit the changed workflow(s)."
    record SKIP "zizmor (tool missing)"
  fi
fi

# --- gate 9b: duplicated-line ratchet (PMD CPD) ----------------------------
# Mirrors the duplication CI job (#1755). Needs a Java runtime, which this
# script never installs.

section "duplication (PMD CPD)"
if ! java -version >/dev/null 2>&1; then
  record SKIP "duplication (no java)"
elif ! python3 scripts/check_duplication.py --self-test >/dev/null; then
  record FAIL "duplication (self-test)"
elif pmd_bin="$(ensure_pmd)" && [ -n "${pmd_bin}" ]; then
  if python3 scripts/check_duplication.py --pmd "${pmd_bin}"; then
    record PASS "duplication"
  else
    record FAIL "duplication"
  fi
else
  echo "PMD unavailable -- CI will still run the duplication check."
  record SKIP "duplication (tool missing)"
fi

# --- sanitizers (ASan+UBSan: on by default in a full run; RUN_SANITIZERS=0 opts out) -----

if ! full_only "sanitizers"; then
  :
elif [ "${RUN_SANITIZERS:-1}" = "1" ]; then
  section "Sanitizers (ASan + UBSan, vendors OFF)"
  if CXXFLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all" \
     LDFLAGS="-fsanitize=address,undefined" \
     ASAN_OPTIONS="abort_on_error=1:detect_leaks=1" \
     LSAN_OPTIONS="suppressions=$(pwd)/scripts/lsan_suppressions.txt" \
     UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1" \
     ALPACACORE_ENABLE_ALL_VENDORS=OFF ./run_all_tests.sh; then
    record PASS "sanitizers"
  else
    record FAIL "sanitizers"
  fi
else
  record SKIP "sanitizers (RUN_SANITIZERS=${RUN_SANITIZERS})"
fi

# --- optional: ThreadSanitizer concurrency stress ---------------------------
#
# Mirrors the sanitizers-tsan CI job (issue #101): all-vendors TSan build of
# the AlpacaCore tests, then TWO filtered runs: the [stress] vendor
# connect/disconnect/operate concurrency suite, and [stress-guard] for harness
# self-tests that need TSan but are not vendor registrations (the
# StressCallGuard concurrency case). Each run has its own zero-test grep, so
# the vendor threshold cannot be satisfied by an unconditional harness test.
# The suppressions file mutes only the uninstrumented proprietary vendor
# blobs — never our code.
#
# On the two greps below: each binary's own exit code, via pipefail, is the
# pass/fail gate. The grep exists solely to catch a run that executed ZERO
# test cases, which Catch2 reports as success. [stress] is reserved for vendor
# driver registrations, so a case wearing it in an unconditionally-compiled
# test file would satisfy the vendor grep on its own and make it vacuous --
# which it silently was until the AsyncConnectable case moved to
# [stress-guard]. Harness self-tests that need TSan but are not vendor
# registrations (StressCallGuard, AsyncConnectable) run under [stress-guard]
# in their own invocation, with the same zero-test guard. See the matching
# comment in ci.yml.
#
# This prose lives here, above the `if`, rather than inside the pipeline. The
# gate used to carry it there as `# ...` command-substitution pseudo-comments,
# now retired: that form is inert only because the substitution expands to an
# empty string that word-splitting drops, so one stray backtick, $ or trailing
# backslash in the prose would have turned a comment into a live command
# inside the gate itself. Do not reintroduce it here.

if [ "${RUN_TSAN:-0}" = "1" ]; then
  section "ThreadSanitizer (concurrency stress, all vendors)"
  TSAN_BUILD_DIR="AlpacaCore/build-tsan"
  if cmake -S AlpacaCore -B "${TSAN_BUILD_DIR}" \
       -DALPACACORE_BUILD_TESTS=ON \
       -DALPACACORE_ENABLE_ALL_VENDORS=ON \
       "${CCACHE_CMAKE_ARGS[@]}" \
       -DCMAKE_CXX_FLAGS="-fsanitize=thread -fno-omit-frame-pointer -O1 -g" \
       -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=thread" \
     && cmake --build "${TSAN_BUILD_DIR}" --parallel "$(nproc)" \
     && [ -x "${TSAN_BUILD_DIR}/tests/alpacacore_tests" ] \
     && TSAN_OPTIONS="halt_on_error=1 second_deadlock_stack=1 suppressions=$(pwd)/scripts/tsan_suppressions.txt" \
        "${TSAN_BUILD_DIR}/tests/alpacacore_tests" "[stress]" | tee "${TSAN_BUILD_DIR}/stress-run.log" \
     && grep -qE '^(All tests passed \([0-9]+ assertions? in [1-9][0-9]* test cases?\)|test cases: *[1-9])' "${TSAN_BUILD_DIR}/stress-run.log" \
     && TSAN_OPTIONS="halt_on_error=1 second_deadlock_stack=1 suppressions=$(pwd)/scripts/tsan_suppressions.txt" \
        "${TSAN_BUILD_DIR}/tests/alpacacore_tests" "[stress-guard]" | tee "${TSAN_BUILD_DIR}/stress-guard-run.log" \
     && grep -qE '^(All tests passed \([0-9]+ assertions? in [1-9][0-9]* test cases?\)|test cases: *[1-9])' "${TSAN_BUILD_DIR}/stress-guard-run.log"; then
    record PASS "tsan stress"
  else
    record FAIL "tsan stress"
  fi
fi

# --- optional: scan-build (Clang Static Analyzer, advisory) -----------------
#
# Deep path-sensitive analysis over the all-vendors build (issue #106).
# ADVISORY by decision: the 2026-07-01 evaluation found 18 findings — 12 were
# unix.BlockInCriticalSection on the protocol wrappers' bounded serial/socket
# reads held under the wrapper mutex (intentional transaction-atomicity
# architecture, so that checker is disabled below) and 6 were real-but-trivial
# deadcode.DeadStores (fixed). Zero findings in the leak/use-after-free classes
# that motivated the evaluation — the analyzer doesn't see through our RAII +
# try/catch cleanup — so this is NOT a CI gate; run it locally when touching
# handle-lifecycle or error-path-cleanup code. Findings are reported, never
# fail the gate; the gate FAILs only if the analyzer itself cannot run.

if [ "${RUN_SCAN_BUILD:-0}" = "1" ]; then
  section "scan-build (Clang Static Analyzer, advisory)"
  SCAN_BIN="$(command -v scan-build || command -v scan-build-19 || true)"
  if [ -z "${SCAN_BIN}" ]; then
    record SKIP "scan-build (tool missing: apt install clang-tools)"
  else
    SCAN_DIR="AlpacaHTTP/build-scan"
    SCAN_OUT="${SCAN_DIR}/scan-report"
    # In the run's own build tree, as the tsan stress log is, so two pre-flights on one machine never share it (#2581).
    SCAN_LOG="${SCAN_DIR}/scan-build.log"
    rm -rf "${SCAN_DIR}"
    mkdir -p "${SCAN_DIR}"
    # The configure MUST run under scan-build: it exports CC/CXX pointing at
    # the ccc/c++-analyzer interposers and cmake caches that compiler. An
    # unwrapped configure caches the real compiler and the build step then
    # "succeeds" having analyzed NOTHING (verified empirically: wrapped
    # configure caches c++-analyzer in CMakeCache.txt, unwrapped caches
    # /usr/bin/c++). The grep guard turns that silent false-negative into a
    # loud failure if a future refactor drops the wrapper.
    #
    # The configure runs with the ccache launcher variables UNSET (env -u):
    # ccache keys on (compiler binary, args, preprocessed source), all stable
    # between pre-flights, so with the launcher in place the second run would
    # be served cached objects and c++-analyzer would never execute -- 0
    # reports, PASS, nothing analyzed (probed: a one-file scan-build reported
    # 1 finding on the first run and 0 on the second with ccache in the loop).
    # The launcher is only read at configure time, so unsetting it there is
    # enough; the second grep guards against a refactor that re-adds it.
    if env -u CMAKE_C_COMPILER_LAUNCHER -u CMAKE_CXX_COMPILER_LAUNCHER \
         "${SCAN_BIN}" -disable-checker unix.BlockInCriticalSection -o "${SCAN_OUT}" \
         cmake -S AlpacaHTTP -B "${SCAN_DIR}" \
         -DALPACAHTTP_BUILD_TESTS=ON -DALPACACORE_ENABLE_ALL_VENDORS=ON > "${SCAN_LOG}" 2>&1 \
       && grep -q "CMAKE_CXX_COMPILER:FILEPATH=.*analyzer" "${SCAN_DIR}/CMakeCache.txt" \
       && ! grep -q "COMPILER_LAUNCHER:.*=.*ccache" "${SCAN_DIR}/CMakeCache.txt" \
       && "${SCAN_BIN}" -disable-checker unix.BlockInCriticalSection -o "${SCAN_OUT}" \
         cmake --build "${SCAN_DIR}" --parallel "${PARALLEL}" >> "${SCAN_LOG}" 2>&1; then
      bugs="$(find "${SCAN_OUT}" -name 'report-*.html' 2>/dev/null | wc -l | tr -d ' ')"
      echo "scan-build: ${bugs} advisory finding(s); HTML reports under ${SCAN_OUT}/"
      record PASS "scan-build (${bugs} advisory findings, non-blocking)"
    else
      echo "scan-build failed; last lines of ${SCAN_LOG}:"
      tail -20 "${SCAN_LOG}" 2>/dev/null || true
      record FAIL "scan-build (analyzer run failed)"
    fi
  fi
fi

# --- summary ---------------------------------------------------------------

section "Pre-flight summary"
for entry in "${RESULTS[@]}"; do
  printf '  [%-4s] %s\n' "${entry%%|*}" "${entry#*|}"
done

if [ "${CCACHE_ACTIVE}" = "1" ]; then
  # Advisory only (never affects OVERALL): show this run's compiler-cache hit
  # rate (counters zeroed at the top) so a cold vs warm cache is visible when
  # comparing pre-flight run times (issue #529).
  echo
  ccache -s 2>/dev/null | grep -iE 'hit|miss' | sed 's/^/  ccache: /' || true
fi

echo
if [ "${OVERALL}" -eq 0 ] && [ "${FULL}" != "1" ]; then
  echo "All quick checks passed. Safe to push: CI runs the build and test gates."
elif [ "${OVERALL}" -eq 0 ]; then
  echo "All mandatory checks passed. Safe to push."
else
  echo "One or more checks FAILED -- do not push until fixed."
fi
exit "${OVERALL}"
