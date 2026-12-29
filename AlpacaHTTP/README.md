# AlpacaHTTP

AlpacaHTTP is the HTTP/1.1 + JSON transport layer for AlpacaCore, implementing the ASCOM Alpaca protocol over HTTP.

## Overview

AlpacaHTTP provides:
- HTTP/1.1 server with keep-alive support
- JSON request/response handling
- Alpaca Discovery (UDP broadcast on port 32227, plus optional multicast)
- URL routing for Alpaca API endpoints
- Transaction ID management
- Error mapping to Alpaca specification
- Configuration management

## Requirements

- C++20 compiler
- CMake 3.20+ (AlpacaCore needs 3.20; AlpacaHTTP alone needs 3.18)
- nlohmann/json
- zlib, libsystemd and libcurl (development packages), and pkgconf
- AlpacaCore library
- For a build with all vendors (the default), the vendor libraries and the bundled libgphoto2

[The development guide](../docs/development.md#prerequisites) has the `apt install` command and the libgphoto2 step.

## Building

```bash
mkdir build
cd build
cmake ..
cmake --build . --parallel
```

To force a clean rebuild:
```bash
cmake --build . --clean-first --parallel
```

### Build Options

- `ALPACAHTTP_BUILD_TESTS`: Enable test suite (default: ON)
- `ALPACAHTTP_BUILD_FUZZERS`: Build the Clang libFuzzer targets (default: OFF)

### Parser fuzzing

Each target reads its input with one parser of data from the network, without a socket.
The targets of vendor parsers are in `AlpacaCore/fuzz/`, the others in `AlpacaHTTP/fuzz/`.
The seed inputs are in `corpus/<name>/` beside them.

| Target | Parser |
| --- | --- |
| `fuzz_request_parse` | HTTP requests |
| `fuzz_discovery_probe` | Alpaca discovery datagrams |
| `fuzz_celestron_aux_beacon` | Celestron SkyPortal beacon datagrams |
| `fuzz_remote_alpaca_reply` | JSON and ImageBytes replies of an upstream Alpaca server |
| `fuzz_skywatcher_udp_reply` | Sky-Watcher motor controller replies |
| `fuzz_ioptron_reply` | iOptron mount replies |
| `fuzz_zwo_mount_reply` | ZWO mount replies |
| `fuzz_jackery_message` | Jackery Explorer Bluetooth LE adverts and notifications |
| `fuzz_celestron_frame` | Celestron AUX frames and NexStar handset replies |
| `fuzz_weewx_reply` | WeeWX JSON feed |
| `fuzz_openweather_reply` | OpenWeather current-weather replies |
| `fuzz_allsky_image` | Allsky camera JPEG frames (decode and star count) |

On Linux arm64, use Clang with its libFuzzer and sanitizer runtimes installed.
Build the targets and replay the checked-in inputs of one from the repository root.

```bash
cmake -G Ninja -S AlpacaHTTP -B AlpacaHTTP/build-fuzz \
  -DCMAKE_CXX_COMPILER=clang++ -DALPACAHTTP_BUILD_FUZZERS=ON \
  -DALPACAHTTP_BUILD_TESTS=OFF -DALPACACORE_BUILD_TESTS=OFF \
  -DALPACACORE_ENABLE_ALL_VENDORS=OFF
cmake --build AlpacaHTTP/build-fuzz --target fuzzers
AlpacaHTTP/build-fuzz/fuzz_request_parse -runs=0 AlpacaHTTP/fuzz/corpus/request_parse
```

Use a copy of the seed directory for a timed local run so libFuzzer can add
inputs without changing the checked-in files.

```bash
mkdir -p AlpacaHTTP/build-fuzz/artifacts AlpacaHTTP/build-fuzz/corpus
cp -a AlpacaHTTP/fuzz/corpus/request_parse/. AlpacaHTTP/build-fuzz/corpus/
AlpacaHTTP/build-fuzz/fuzz_request_parse -max_total_time=300 -timeout=10 \
  -artifact_prefix=AlpacaHTTP/build-fuzz/artifacts/ AlpacaHTTP/build-fuzz/corpus
```

For `fuzz_allsky_image`, use `-timeout=60` as in the Nightly Build. Large JPEG
frames can take more than 10 seconds per input under sanitizers.

The nightly workflow uploads failing inputs of each target under `<name>-fuzz-findings`.
Reproduce the failure locally with the input file as the only argument to the
fuzzer. Add the input to its `corpus/<name>/` directory in the fix PR
so CI replays it on future changes. Do not add an input that is only slow:
the fuzzer would spend its five minutes on variants of it.

## Configuration

The server reads one YAML file: the path given as its first argument, or else `config/default.yaml` in the working directory, or else `AlpacaHTTP/config/default.yaml`. The package service runs in `/var/lib/alpacabridge`, so it reads `/var/lib/alpacabridge/config/default.yaml`. The environment variables `ALPACAHTTP_PORT`, `ALPACAHTTP_DISCOVERY`, `ALPACAHTTP_DISCOVERY_PORT` and `ALPACAHTTP_LOG_LEVEL` then override the file. `Config::apply_environment_overrides` in `src/core/config.cpp` reads further `ALPACAHTTP_*` variables for the other settings.

See `config/default.yaml` for available options. The `http` section also takes `max_connections`, `max_connections_per_ip` and `keep_alive_lifetime_seconds`. `max_connections_per_ip` (default 32, 0 = off, env `ALPACAHTTP_MAX_CONNECTIONS_PER_IP`) caps the open connections one peer address may hold, and four times that is the cap of one IPv6 /64 network; a connection over either is closed at once with no response. Requests from one address use at most half of `thread_pool_size` at the same time; the others wait for their turn. A response not fully sent within 120 s or the time its size takes at 64 KiB/s, whichever is longer, or stalled for 30 s without a positive send, closes its connection.

## Usage

```cpp
#include <alpacahttp/server.h>
#include <alpacahttp/config.h>

int main() {
    alpacahttp::Config config;
    config.load("config/default.yaml");
    
    alpacahttp::Server server(config);
    server.start();
    
    return 0;
}
```

## API Endpoints

### Management API

- `GET /management/v1/description` - Server description
- `GET /management/v1/configureddevices` - List configured devices that registered
- `GET /management/v1/faileddevices` - Web UI extension (not an ASCOM path): saved devices that failed to load, in the `configureddevices` row shape with `LoadError: true`, the `UniqueID` stored in the entry (decision 0018) and the saved `Config`
- `GET /management/v1/attacheddevices` - AlpacaBridge extension (not an ASCOM path): every detected serial port, HID device and listed camera of the built vendors, each with the catalog entries it could be (`Candidates`, each with the `Config` a `configuredevice` call needs), `Configured`/`ConfiguredAs` when a configured device already uses it, and an `Errors` list for a lister that failed. Serial ports come from `/dev/serial/by-id` and sysfs; no port is opened and no serial claim is taken. Any other verb is 405 (issue #2312)
- `GET /management/v1/networkadapters?vendor=celestron` - AlpacaBridge extension (not an ASCOM path): listens 5 s for the beacons of the network adapters a vendor's devices use (the Celestron SkyPortal WiFi adapter) and lists each as `{Host, Ssid, Module}`; it sends nothing. One search runs at a time: a second request meanwhile answers `InvalidOperation` at once. An unknown vendor is `InvalidValue`, any other verb 405

### Device API

- `GET /api/v1/{devicetype}/{devicenumber}/{method}` - Get device property
- `PUT /api/v1/{devicetype}/{devicenumber}/{method}` - Set device property or call method; the names in the body are case sensitive (`Position`, not `position`), GET query names are not

## License

GNU Affero General Public License v3.0 or later (AGPL-3.0-or-later), with an additional permission allowing combination with proprietary device-vendor SDKs — see the vendor-SDK linking exception appended to the license text.
