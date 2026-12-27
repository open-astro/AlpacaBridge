#!/usr/bin/env bash
# AlpacaBridge
# Copyright (c) 2025-2026 Joey Troy and contributors
#
# This file is part of AlpacaBridge.
#
# AlpacaBridge is licensed under the GNU Affero General Public License,
# version 3 or (at your option) any later version (AGPL-3.0-or-later),
# with an additional permission allowing combination with proprietary
# device-vendor SDKs. See the LICENSE file in this repository for the full
# license text and the vendor-SDK linking exception, or the license online at:
# https://www.gnu.org/licenses/agpl-3.0.html
#
# Self-test for scripts/build_deb.sh --sanitize (issue #3430). It runs build_deb.sh with shims on
# PATH: python3, dpkg-parsechangelog, dpkg-buildpackage and dpkg record their call and build
# nothing, so the repository is left as it was. It checks that --sanitize refuses to run under
# GitHub Actions before any build step, the one guard that keeps a sanitized .deb out of a release,
# and that outside CI it builds the +asan version with ALPACABRIDGE_SANITIZE and nostrip set. Linux
# only, where the .deb is built (macOS bash 3.2 trips build_deb.sh's empty array under set -u);
# elsewhere it prints SKIP and passes.
#
# Usage: scripts/test_build_deb.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "${OSTYPE:-}" != linux* ]]; then
  echo "SKIP: the build_deb.sh self-test runs on Linux only"
  exit 0
fi

tmp="$(mktemp -d)"
trap 'rm -rf "${tmp}"' EXIT
shims="${tmp}/bin"
mkdir -p "${shims}"
log="${tmp}/calls.log"

# Every build step records its name, arguments and the two variables debian/rules reads.
for tool in python3 dpkg-parsechangelog dpkg-buildpackage dpkg; do
  cat > "${shims}/${tool}" <<SHIM
#!/usr/bin/env bash
echo "${tool} \$* | SANITIZE=\${ALPACABRIDGE_SANITIZE:-} OPTIONS=\${DEB_BUILD_OPTIONS:-}" >> "${log}"
# changelog_fragments.py --is-beta: answer "not a beta" (rc 1), so no badge date is read.
case "\$*" in *--is-beta*) exit 1 ;; esac
exit 0
SHIM
  chmod +x "${shims}/${tool}"
done

fail=0
# check <description> <command...>: runs the command; a non-zero status fails the test.
check() {
  local what="$1"
  shift
  if "$@"; then echo "ok: ${what}"; else echo "FAIL: ${what}" >&2; fail=1; fi
}

# 1. Under GitHub Actions, --sanitize stops with rc 1 before any build step.
: > "${log}"
rc=0
err="$(PATH="${shims}:${PATH}" GITHUB_ACTIONS=true "${ROOT}/scripts/build_deb.sh" --sanitize 2>&1 >/dev/null)" || rc=$?
check "--sanitize under GITHUB_ACTIONS exits 1 (got ${rc})" [ "${rc}" -eq 1 ]
check "--sanitize under GITHUB_ACTIONS says it never runs in CI" grep -q "never runs in CI" <<<"${err}"
check "--sanitize under GITHUB_ACTIONS runs no build step" [ ! -s "${log}" ]

# 2. Outside CI, --sanitize builds the +asan version with the sanitizer variables set.
: > "${log}"
rc=0
PATH="${shims}:${PATH}" env -u GITHUB_ACTIONS DEB_BUILD_OPTIONS='' "${ROOT}/scripts/build_deb.sh" --sanitize >/dev/null 2>&1 || rc=$?
version="$(tr -d '[:space:]' < "${ROOT}/VERSION")"
check "--sanitize outside CI completes (got ${rc})" [ "${rc}" -eq 0 ]
check "--sanitize writes the changelog for ${version}+asan" grep -q "changelog_to_deb.py .*--version ${version}+asan " "${log}"
check "--sanitize builds with ALPACABRIDGE_SANITIZE=1 and nostrip" \
  grep -q "^dpkg-buildpackage -us -uc -b | SANITIZE=1 OPTIONS=nostrip\$" "${log}"

# 3. Without --sanitize, GitHub Actions builds the plain version as before.
: > "${log}"
rc=0
PATH="${shims}:${PATH}" GITHUB_ACTIONS=true DEB_BUILD_OPTIONS='' ALPACABRIDGE_SANITIZE='' \
  "${ROOT}/scripts/build_deb.sh" >/dev/null 2>&1 || rc=$?
check "a plain build under GITHUB_ACTIONS completes (got ${rc})" [ "${rc}" -eq 0 ]
check "a plain build writes the changelog for ${version}" grep -q "changelog_to_deb.py .*--version ${version} " "${log}"
check "a plain build sets neither sanitizer variable" grep -q "^dpkg-buildpackage -us -uc -b | SANITIZE= OPTIONS=\$" "${log}"

if [ "${fail}" -ne 0 ]; then
  echo "build_deb.sh self-test FAILED" >&2
  exit 1
fi
echo "build_deb.sh self-test OK"
