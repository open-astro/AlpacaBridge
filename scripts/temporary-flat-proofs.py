import json
from pathlib import Path
import re
import resource
import subprocess
import sys

root = Path("AlpacaCore/src/vendors/gemini")
build = Path("AlpacaCore/build-proof")
binary = build / "tests/alpacacore_tests"
cases = json.loads(Path("scripts/temporary-flat-proof-cases.json").read_text())
shard = int(sys.argv[1])
compile_tests = ["cmake", "--build", str(build), "--target", "alpacacore_tests", "-j4"]
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
failures = []
for name, file, old, new, test, index in cases[shard::3]:
    source = root / file
    original = source.read_text()
    offsets = [match.start() for match in re.finditer(re.escape(old), original)]
    if index >= len(offsets):
        print("MISSING", name, flush=True)
        failures.append(name)
        continue
    at = offsets[index]
    try:
        source.write_text(original[:at] + new + original[at + len(old):])
        built = subprocess.run(compile_tests, text=True, capture_output=True)
        if built.returncode:
            print("BUILD ERROR", name, built.stdout, built.stderr, flush=True)
            failures.append(name)
            continue
        result = subprocess.run([str(binary), test], text=True, capture_output=True, timeout=90)
        output = result.stdout + result.stderr
        if name.endswith("-baseline") or name.startswith("equivalent-"):
            passed = result.returncode == 0 and "All tests passed" in output
            kind = "GREEN"
        else:
            markers = ("FAILED:", "terminate called without an active exception", "__n < this->size()")
            passed = result.returncode != 0 and any(marker in output for marker in markers)
            kind = "RED"
        print(kind if passed else "UNRESOLVED", name, result.returncode, flush=True)
        if not passed:
            print(output, flush=True)
            failures.append(name)
    except subprocess.TimeoutExpired:
        print("TIMEOUT", name, flush=True)
        failures.append(name)
    finally:
        source.write_text(original)

subprocess.run(compile_tests, check=True)
subprocess.run(["ctest", "--test-dir", str(build), "-R", "Gemini.*(Flat|flat)[ -]*(Panel|panel)",
                "--output-on-failure", "--no-tests=error", "-j4"], check=True)
print("Unresolved edits:", failures, flush=True)
raise SystemExit(bool(failures))
