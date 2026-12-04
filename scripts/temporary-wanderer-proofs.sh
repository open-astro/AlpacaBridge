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
 if [[ "$rc" == 0 ]] || ! grep -Eq 'FAILED:|terminate called without an active exception' "$output"; then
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
for pair in 'box Box' 'filterwheel FilterWheel'; do
    read -r wrapper label <<< "$pair"
    proof "wandererastro_${wrapper}_protocol_wrapper.cpp" '            if (ec) continue;
            probed.insert(resolved);' '            if (false && ec) continue;
            probed.insert(resolved);' "*WandererAstro $label scan - lists *"
done
