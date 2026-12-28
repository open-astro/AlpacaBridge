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

#pragma once

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/serial_scan.h>

namespace alpacacore::vendor::wandererastro::detail {

// Each wrapper retains its own identification handshake. Connected siblings keep only their path and by-id name.
template <typename Info>
std::vector<Info> scan_ports(const catalog::AttachedDeviceRoots& roots, const char* owner,
                             const std::vector<std::string>& tokens,
                             bool (*matches)(const std::string&, const std::optional<util::UsbTtyDescriptor>&),
                             bool (*probe)(const std::string&, Info&)) {
    const auto identify = [probe](const std::string& path) -> std::optional<Info> {
        Info info;
        if (!probe(path, info)) return std::nullopt;
        // DEBUG: the shared scan already logs one INFO "Found" line per device.
        ALPACA_LOG_DEBUG("WandererAstro", "Found " + info.model + " on " + path + " (firmware " +
                                              std::to_string(info.firmware_version) + ")");
        return info;
    };
    std::vector<Info> ports;
    for (auto& match :
         util::scan_serial_ports<Info>(roots, {owner, tokens, matches, owner, identify, "WandererAstro"})) {
        auto& port = ports.emplace_back(std::move(match.info).value_or(Info{}));
        port.port_path = std::move(match.path);
        port.device_id = std::move(match.by_id_name);
    }
    return ports;
}

template <typename Config, typename Info>
Config select_port(const std::vector<Info>& ports, int index, const char* device, const char* label) {
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message(device), AlpacaError::NotConnected);
    }
    if (index < 0 || static_cast<std::size_t>(index) >= ports.size()) {
        throw AlpacaException(std::string(label) + " index " + std::to_string(index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::NotConnected);
    }
    const auto& port = ports[static_cast<std::size_t>(index)];
    ALPACA_LOG_INFO("WandererAstro", "Auto-detected " + port.model + " at " + port.port_path);
    if constexpr (requires(Config c) { c.scan_frame; }) {
        // The scan's frame seeds the Connect while fresh (kScanFrameMaxAge).
        return Config{
            .serial_port = port.port_path, .scan_frame = port.scan_frame, .scan_frame_at = port.scan_frame_at};
    } else {
        return Config{.serial_port = port.port_path};
    }
}

template <typename Protocol, typename Config>
std::string connect_serial(Protocol& protocol, Config& config, bool& resolved,
                           const util::ConnectionResolver<Config>& resolver) {
    // A seed serves only the Connect whose scan read it: the remembered port can be another product's by the next one.
    // Before connect_resolved(), whose resolver sets this Connect's own seed.
    if constexpr (requires { config.scan_frame.reset(); }) config.scan_frame.reset();
    std::string model;
    util::connect_resolved(
        config, resolved, resolver,
        [&](const Config& endpoint) {
            try {
                model = protocol.connect(endpoint);
            } catch (const AlpacaException& error) {
                if (resolver && util::serial_endpoint_stale(endpoint.serial_port)) {
                    // connect_resolved marks even a sibling placeholder resolved before the link claim.
                    // Once refused, that unprobed port must not bypass index selection on a later attempt.
                    resolved = false;
                    throw util::StaleEndpoint(error.what(), error.error_code());
                }
                throw;
            }
        },
        "WandererAstro");
    return model;
}

}  // namespace alpacacore::vendor::wandererastro::detail
