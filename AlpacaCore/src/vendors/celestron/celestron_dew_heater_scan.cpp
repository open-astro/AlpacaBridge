// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// Auto-detect for the Celestron Smart DewHeater Controller (issue #1202 rules, serial-autodetect.instructions.md).
// The controller's USB port shares vendor 15a2 with the CGX mount's (and the by-id names look alike), so the USB
// descriptor only narrows the candidates: the identity gate is a reply from AUX device 0xBB, which a mount or a
// focus motor does not have. The probe sends only GET_VERSION and GET_MODEL to 0xBB, both read-only.

#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_scan.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_scan.h>
#include <termios.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::vendor::celestron {

namespace {

constexpr const char* kTag = "Celestron dew heater";
// One owner name for the probe and the driver's link (CelestronCgxProtocol protocol_{"Celestron dew heater"}).
constexpr const char* kSerialOwner = "Celestron dew heater";
constexpr auto kProbeExchangeTimeout = std::chrono::milliseconds(300);
// The shortest AUX frame: 0x3B, length, source, destination, command, checksum.
constexpr std::size_t kMinFrame = 6;

CelestronDewHeaterScanHooks& scan_hooks() {
    static CelestronDewHeaterScanHooks hooks;
    return hooks;
}

// One request to 0xBB and its reply payload, or nullopt for silence, a hangup or a reply that is not the one asked
// for. Frames from other devices (bus traffic) are skipped until the deadline.
std::optional<std::vector<std::uint8_t>> probe_exchange(util::SerialLink& link, dew::Cmd command) {
    const auto cmd = static_cast<std::uint8_t>(command);
    const auto request = encode_aux_frame(
        AuxFrame{.source = dew::kSource, .destination = dew::kIdentity, .command = cmd, .payload = {}});
    if (!link.write_all(request.data(), request.size(), static_cast<int>(kProbeExchangeTimeout.count()))) {
        return std::nullopt;
    }
    const auto deadline = std::chrono::steady_clock::now() + kProbeExchangeTimeout;
    std::vector<std::uint8_t> buffer;
    while (true) {
        // Take every complete frame in the buffer.
        while (true) {
            buffer.erase(buffer.begin(), std::find(buffer.begin(), buffer.end(), std::uint8_t{0x3b}));
            if (buffer.size() < 2) break;
            const std::size_t size = static_cast<std::size_t>(buffer[1]) + 3;
            if (size < kMinFrame) {
                buffer.erase(buffer.begin());
                continue;
            }
            if (buffer.size() < size) break;
            AuxFrame reply;
            try {
                reply = decode_aux_frame(std::span<const std::uint8_t>(buffer.data(), size));
            } catch (const std::invalid_argument&) {
                buffer.erase(buffer.begin());
                continue;
            }
            buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(size));
            if (reply.source == dew::kIdentity && reply.destination == dew::kSource && reply.command == cmd) {
                return reply.payload;
            }
        }
        const auto remaining =
            std::chrono::ceil<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        if (remaining.count() <= 0) return std::nullopt;
        std::uint8_t bytes[64];
        const ssize_t got = link.read(bytes, sizeof(bytes), static_cast<int>(remaining.count()));
        if (got < 0) return std::nullopt;   // a hangup or a read error: not this device
        if (got == 0) return std::nullopt;  // silence to the deadline
        buffer.insert(buffer.end(), bytes, bytes + got);
    }
}

bool probe_port(const std::string& port_path, CelestronDewHeaterInfo& info) {
    std::string error;
    util::SerialLink link = util::SerialLink::open(
        port_path, util::SerialClaimKind::Probe, kSerialOwner,
        [](struct termios& tty) { util::make_raw_8n1(tty, B115200); }, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kTag, "Not probing " + port_path + " for a dew heater: " + error);
        return false;
    }
    tcflush(link.fd(), TCIOFLUSH);
    const auto version = probe_exchange(link, dew::Cmd::GetVersion);
    if (!version) return false;
    const auto model = probe_exchange(link, dew::Cmd::GetModel);
    if (!model || model->empty() || (*model)[0] != 1) {
        if (model && !model->empty()) {
            if ((*model)[0] == 2) {
                ALPACA_LOG_WARN(kTag, port_path +
                                          " answered as a Smart DewHeater Controller model 2 (4x); only the 2x is "
                                          "supported");
            } else {
                ALPACA_LOG_DEBUG(kTag,
                                 port_path + " answered as model " + std::to_string((*model)[0]) + ", not the 2x");
            }
        }
        return false;
    }
    CelestronDewHeaterInfo found;
    found.port_path = port_path;
    found.model = (*model)[0];
    try {
        found.firmware = dew::decode_version(*version);
    } catch (const std::invalid_argument& e) {
        // Too short to decode: the identity still holds, the firmware stays unknown.
        ALPACA_LOG_DEBUG(kTag, "Firmware version from " + port_path + " not decoded: " + e.what());
    }
    info = std::move(found);
    return true;
}

}  // namespace

void set_celestron_dew_heater_scan_hooks_for_testing(CelestronDewHeaterScanHooks hooks) {
    scan_hooks() = std::move(hooks);
}

bool probe_celestron_dew_heater_port(const std::string& port_path, CelestronDewHeaterInfo& info) {
    if (const auto& on_probe = scan_hooks().on_probe) on_probe(port_path);
    return probe_port(port_path, info);
}

std::vector<std::string> enumerate_celestron_dew_heater_ports(const catalog::AttachedDeviceRoots& roots) {
    // A serial number can contain "15a2". Match that vendor ID only in the raw descriptor.
    static const std::vector<std::string> by_id{"Celestron"};
    const auto raw = [](const std::string&, const auto& descriptor) {
        return descriptor && util::usb_tty_descriptor_matches(*descriptor, celestron_dew_heater_usb_tokens());
    };
    const auto identify = [](const std::string& path) -> std::optional<CelestronDewHeaterInfo> {
        CelestronDewHeaterInfo info;
        if (!probe_celestron_dew_heater_port(path, info)) return std::nullopt;
        return info;
    };
    std::vector<std::string> results;
    for (auto& port : util::scan_serial_ports<CelestronDewHeaterInfo>(
             roots, {kSerialOwner, by_id, raw, "a Celestron Smart DewHeater Controller", identify})) {
        if (port.info) {
            const auto& firmware = port.info->firmware;
            ALPACA_LOG_INFO(kTag, "Found Celestron Smart DewHeater Controller on " + port.path + " (firmware " +
                                      (firmware.empty() ? std::string("unknown") : firmware) + ")");
        }
        results.push_back(std::move(port.path));
    }
    return results;
}

std::vector<std::string> scan_celestron_dew_heater_ports(const catalog::AttachedDeviceRoots& roots) {
    if (const auto& enumerate = scan_hooks().enumerate) return enumerate();
    return enumerate_celestron_dew_heater_ports(roots);
}

const std::vector<std::string>& celestron_dew_heater_usb_tokens() {
    static const std::vector<std::string> tokens{"15a2", "Celestron"};
    return tokens;
}

}  // namespace alpacacore::vendor::celestron
