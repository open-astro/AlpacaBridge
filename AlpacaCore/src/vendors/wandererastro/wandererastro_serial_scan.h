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

// The four WandererAstro auto-detect scans (cover, rotator, filter wheel, box) over the shared scan,
// util::scan_serial_ports() (decision 0029): they differ only in owner, raw-node token list, log noun, port-info type
// and probe. Private to this vendor's sources.

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_scan.h>

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::vendor::wandererastro::detail {

/**
 * @brief Find one WandererAstro product on the ports under @p roots.
 *
 * Every product sits behind a CH340/CH341 bridge (vendor 1a86), so the by-id names are matched on those tokens and
 * the raw nodes on @p raw_node_matches, which each wrapper writes over its own `<x>_usb_tokens()`, the list its
 * catalog entry registers as its USB identity. A port
 * a connected device of @p owner holds comes back as a placeholder with only its path and by-id name, so "the second
 * WandererCover" stays the second one while the first is connected; a driver that picks it is refused by its link
 * claim, which names the holder.
 */
template <typename PortInfo>
std::vector<PortInfo> scan_wanderer_ports(const catalog::AttachedDeviceRoots& roots, const char* owner,
                                          std::function<bool(const util::UsbTtyDescriptor&)> raw_node_matches,
                                          const char* what, std::function<bool(const std::string&, PortInfo&)> probe) {
    util::SerialScanSpec<PortInfo> spec;
    spec.owner = owner;
    spec.tokens = {"USB_Serial", "CH340", "CH341", "1a86"};
    spec.raw_node_matches = std::move(raw_node_matches);
    spec.what = what;
    spec.log_tag = "WandererAstro";
    spec.probe = [&probe](const std::string& port_path) -> std::optional<PortInfo> {
        PortInfo info;
        if (!probe(port_path, info)) return std::nullopt;
        return info;
    };
    std::vector<PortInfo> results;
    for (auto& entry : util::scan_serial_ports(roots, spec)) {
        PortInfo info = entry.info.value_or(PortInfo{});
        info.port_path = std::move(entry.path);
        info.device_id = std::move(entry.by_id_name);
        results.push_back(std::move(info));
    }
    return results;
}

}  // namespace alpacacore::vendor::wandererastro::detail
