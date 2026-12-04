set -euo pipefail
ulimit -c 0
b="$PWD/AlpacaCore/build-proof"
p=AlpacaCore/src/vendors/wandererastro
compile() { cmake --build "$b" --target alpacacore_tests -j4; }
run_case() { "$b/tests/alpacacore_tests" "$1"; }
proof() {
 local file="$p/$1" match="$2" replacement="$3" name="$4" rc=0
 cp "$file" "$file.original"
 local restore
 printf -v restore 'cp %q %q; unlink %q' "$file.original" "$file" "$file.original"
 trap "$restore" EXIT
 python3 - "$file" "$match" "$replacement" <<'PY'
from pathlib import Path
import sys
p=Path(sys.argv[1])
s=p.read_text()
assert s.count(sys.argv[2])==1
p.write_text(s.replace(sys.argv[2],sys.argv[3]))
PY
 compile
 local output
 output=$(mktemp)
 run_case "$name" >"$output" 2>&1 || rc=$?
 cat "$output"
 if [[ "$rc" == 0 ]] || ! grep -q 'FAILED:' "$output"; then
   echo "Unexpected mutation test result: $rc" >&2
   return 1
 fi
 unlink "$output"
 echo "RED $1"
 cp "$file.original" "$file"
 rm "$file.original"
 trap - EXIT
 compile
 run_case "$name"
}
compile
proof wandererastro_filterwheel_driver.cpp 'record_disconnect_if_connect_in_flight(connected_.load())' 'record_disconnect_if_connect_in_flight(false)' '*FilterWheel Driver - a Disconnect recorded before the connect task runs keeps it down'
proof wandererastro_filterwheel_driver.cpp 'target_slot_ = prev_target;' 'target_slot_ = ((void)prev_target, 42);' '*a failed command preserves the previous move target'
