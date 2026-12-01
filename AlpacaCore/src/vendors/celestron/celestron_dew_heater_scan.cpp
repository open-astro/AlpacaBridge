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
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_scan.h>
#include <termios.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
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

bool raw_port_looks_like_dew_heater_candidate(const std::string& port_path, const std::filesystem::path& tty_class) {
    auto descriptor = util::read_raw_tty_usb_descriptor(port_path, tty_class);
    if (!descriptor) return false;
    return util::usb_tty_descriptor_matches(*descriptor, celestron_dew_heater_usb_tokens());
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
    // Canonical paths already queued, so the raw pass never opens a port the by-id pass found.
    std::set<std::string> queued;

    struct Candidate {
        std::string path;
        std::string name;      // by-id name, empty for a raw node
        bool sibling = false;  // held by a connected dew heater: listed, never probed
    };
    std::vector<Candidate> candidates;

    // #1202: a port another kind of device holds (a connected CGX mount or focus motor) is never opened. One a
    // connected dew heater holds keeps its place unprobed.
    auto add_candidate = [&candidates](const std::string& resolved, const std::string& name) {
        switch (util::serial_candidate_use(resolved, kSerialOwner)) {
            case util::SerialCandidateUse::HeldByOther:
                ALPACA_LOG_DEBUG(kTag, "Skipping " + resolved + ": held by another connected device");
                return;
            case util::SerialCandidateUse::HeldBySibling:
                candidates.push_back({resolved, name, true});
                return;
            case util::SerialCandidateUse::Free:
                candidates.push_back({resolved, name, false});
                return;
        }
    };

    if (util::path_exists(roots.serial_by_id)) {
        for (const auto& sym : util::list_serial_by_id(roots.serial_by_id)) {
            // udev names the port after its USB strings, e.g. usb-Celestron_..._v1-if00; a CGX mount's port
            // looks the same, and the probe tells them apart.
            if (sym.name.find("Celestron") == std::string::npos) continue;
            std::error_code ec;
            std::string resolved = std::filesystem::canonical(sym.path, ec).string();
            if (ec) continue;  // unplugged mid-scan
            if (!queued.insert(resolved).second) continue;
            add_candidate(resolved, sym.name);
        }
    }

    // Raw /dev/ttyACM* pass, run unconditionally and filtered by the USB descriptor, for a port udev gave no by-id
    // name (two identical devices collide on it).
    for (int i = 0; i < 10; ++i) {
        const std::filesystem::path port = roots.dev / ("ttyACM" + std::to_string(i));
        if (!util::path_exists(port)) continue;
        std::error_code ec;
        std::string resolved = std::filesystem::canonical(port, ec).string();
        if (ec) continue;
        if (queued.count(resolved) != 0) continue;
        if (!raw_port_looks_like_dew_heater_candidate(resolved, roots.tty_class)) continue;
        queued.insert(resolved);
        add_candidate(resolved, "");
    }

    // One thread per free candidate: a silent port (a CGX mount) costs one exchange timeout, not one per port.
    std::vector<CelestronDewHeaterInfo> infos(candidates.size());
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) continue;
        ALPACA_LOG_INFO(kTag, "Probing " + c.path + (c.name.empty() ? "" : " (" + c.name + ")") +
                                  " for a Celestron Smart DewHeater Controller...");
        workers.emplace_back(
            [&, i] { found[i] = probe_celestron_dew_heater_port(candidates[i].path, infos[i]) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    std::vector<std::string> results;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) {
            ALPACA_LOG_DEBUG(kTag, "Not probing " + c.path + ": a connected dew heater holds it");
            results.push_back(c.path);
            continue;
        }
        if (!found[i]) continue;
        ALPACA_LOG_INFO(kTag, "Found Celestron Smart DewHeater Controller on " + c.path + " (firmware " +
                                  (infos[i].firmware.empty() ? std::string("unknown") : infos[i].firmware) + ")");
        results.push_back(c.path);
    }
    return results;
}

std::vector<std::string> scan_celestron_dew_heater_ports() {
    if (const auto& enumerate = scan_hooks().enumerate) return enumerate();
    return enumerate_celestron_dew_heater_ports(scan_hooks().roots);
}

const std::vector<std::string>& celestron_dew_heater_usb_tokens() {
    static const std::vector<std::string> tokens{"15a2", "Celestron"};
    return tokens;
}

}  // namespace alpacacore::vendor::celestron
