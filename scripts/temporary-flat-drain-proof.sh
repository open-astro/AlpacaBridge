set -euo pipefail
build=AlpacaCore/build-proof
case_name='*disconnect drops a drain queued behind an active drain*'
ctest --test-dir "$build" -R 'disconnect drops a drain queued behind an active drain' --repeat until-fail:20 --output-on-failure --no-tests=error
file=AlpacaCore/src/vendors/gemini/gemini_flatpanel_driver.cpp
cp "$file" "$file.original"
trap 'cp "$file.original" "$file"; unlink "$file.original"' EXIT
python3 - "$file" <<'PY'
from pathlib import Path
import sys
p=Path(sys.argv[1])
s=p.read_text()
old='calibrator_draining_ = true;'
assert s.count(old)==1
p.write_text(s.replace(old,'calibrator_draining_ = false;'))
PY
cmake --build "$build" -j4 --target alpacacore_tests
rc=0
"$build/tests/alpacacore_tests" "$case_name" >"$build/flat-drain-mutant.log" 2>&1 || rc=$?
cat "$build/flat-drain-mutant.log"
test "$rc" != 0
grep -q 'FAILED:' "$build/flat-drain-mutant.log"
cp "$file.original" "$file"
unlink "$file.original"
trap - EXIT
cmake --build "$build" -j4 --target alpacacore_tests
ctest --test-dir "$build" -R 'Gemini.*[Ff]lat[ -]*[Pp]anel' -j4 --output-on-failure --no-tests=error
