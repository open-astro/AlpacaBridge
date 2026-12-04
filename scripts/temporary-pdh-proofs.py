import pathlib
import subprocess
import os

root = pathlib.Path('AlpacaCore/src/vendors/gemini')
build = pathlib.Path("AlpacaCore/build-proof").resolve()
binary = build / 'tests/alpacacore_tests'
wrapper = root / 'gemini_pdh_protocol_wrapper.cpp'
driver = root / 'gemini_pdh_switch_driver.cpp'
build_cmd = ['cmake', '--build', str(build), '-j4', '--target', 'alpacacore_tests']
wire = '*Writes go on the wire and read back as commanded*'
connect = '*an unparseable firmware or first status frame refuses the connect*'
reconnect = '*Reconnect reads each dew channel from the hub frame*'
framing = '*Accepts the longest status frame and resets overlong input*'
bounds = '*a second connect on a live wrapper is refused*'
cases = [
    (wrapper, "bool polled = false;", "bool polled = true;", "*A hub that times out the handshake*", "premature_poll_logs"),
    (wrapper, "if (state.has_value()) {\n                bool restored", "if (true) {\n                state = state.value_or(PdhState{});\n                bool restored", "*Silent hub faults the link*", "get_link_fault().empty()"),
    (wrapper, "if (hangup != nullptr && link.lost())", "if (hangup != nullptr)", "*A transient read error does not drop the link*", "wrapper.link_alive()"),
    (wrapper, 'candidates.push_back({resolved, name});', '(void)name;', '*by-id and raw nodes in order*', 'ports.size()'),
    (wrapper, 'results.push_back({candidates[i].path, candidates[i].name});', '(void)candidates[i];', '*by-id and raw nodes in order*', 'ports.size()'),
    (wrapper, 'unlisted_model_.store(strip_frame(reply) != kPdhHandshakeReply);', '(void)reply;', '*an unlisted power box connects*', 'get_name()'),
    (wrapper, 'void request_status() { send_command(">G#"); }', 'void request_status() {}', '*a post-write status request that fails keeps the write*', 'swapped.load()'),
    (wrapper, 'note_hangup_locked(err);\n                throw AlpacaException(lost_text(err)', '(void)err;\n                throw AlpacaException(lost_text(err)', '*a status frame after a write lost the port*', 'wrapper.link_alive()'),
    (wrapper, 'latch_loss_locked(lost_text(err));\n            return;', '(void)err;\n            return;', '*a status frame after a write lost the port*', 'wrapper.link_alive()'),
    (wrapper, 'if (const auto& on_probe = scan_hooks().on_probe)', 'if (const auto& on_probe = scan_hooks().on_probe; true)', '*A real handshake works without scan hooks*', 'bad_function_call'),
    (wrapper, 'for (int i = 0; i < 10;', 'for (int i = 1; i < 10;', '*by-id and raw nodes in order*', 'ports.size()'),
    (wrapper, 'if (!reply.has_value()) {\n            throw_if_lost_during_connect();', 'if (false && !reply.has_value()) {\n            throw_if_lost_during_connect();', '*Losing the port while waiting for firmware*', 'link lost during connect'),
    (driver, 'if (connected_.load()) {\n            try {', 'if (true) {\n            try {', '*Teardown is only called for a live configured link*', 'disconnects.load()'),
    (driver, 'if (connected ? live : !connected_.load())', 'if (connected ? live : false)', '*Teardown is only called for a live configured link*', 'disconnects.load()'),
    (driver, 'if (connected_.load()) {\n                teardown_locked();', 'if (true) {\n                teardown_locked();', '*Teardown is only called for a live configured link*', 'disconnects.load()'),
    (driver, 'bool auto_detected = false;', 'bool auto_detected = true;', '*Teardown is only called for a live configured link*', 'DeviceLocationStore::load'),
    (driver, '                    c.reset();', '                    (void)c;', '*Reconnect discards commanded values*', 'driver->get_switch(0)'),
]
case = cases[7]
assert "note_hangup_locked" in case[1]
cases = [(*case[:4], "reason_latched_during_write.load()")]
outdir = build.parent / 'manual-red'
outdir.mkdir(exist_ok=True)
failures = []
for i, (path, old, new, filt, assertion) in enumerate(cases, 1):
    original = path.read_text()
    if original.count(old) != 1:
        failures.append(i)
        print(f'{i} unresolved source identity: {old}', flush=True)
        continue
    try:
        path.write_text(original.replace(old, new))
        with (outdir / f'{i:02}-build.log').open('w') as log:
            compiled = subprocess.run(build_cmd, stdout=log, stderr=subprocess.STDOUT, check=False)
        if compiled.returncode:
            failures.append(i)
            print(f'{i} failed to build: {new}', flush=True)
            continue
        result = subprocess.run([str(binary), filt], capture_output=True, text=True, timeout=90)
        output = result.stdout + result.stderr
        (outdir / f'{i:02}-test.log').write_text(output)
        if result.returncode != 0 and 'FAILED' in output and assertion in output:
            print(f'{i} RED: {new}', flush=True)
        else:
            failures.append(i)
            print(f'{i} unresolved (exit {result.returncode}): {new}', flush=True)
    finally:
        path.write_text(original)
subprocess.run(build_cmd, check=True)
subprocess.run(['ctest', '--test-dir', str(build), '-R', 'Gemini PDH', '-j4', '--output-on-failure'], check=True)
print(f'Unresolved edits: {failures}', flush=True)
raise SystemExit(bool(failures))
