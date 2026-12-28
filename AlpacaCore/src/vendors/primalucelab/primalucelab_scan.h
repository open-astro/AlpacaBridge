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

#include <alpacacore/util/serial_scan.h>

namespace alpacacore::vendor::primalucelab::detail {

// All four probes report the model in an output parameter. A sibling keeps its slot with an empty model.
template <typename PortInfo>
std::vector<PortInfo> scan_primaluce_ports(const catalog::AttachedDeviceRoots& roots, const char* owner,
                                           const std::vector<std::string>& tokens,
                                           bool (*matches)(const util::UsbTtyDescriptor&), const char* what,
                                           bool (*probe)(const std::string&, std::string&)) {
    const auto raw = [matches](const std::string&, const auto& descriptor) {
        return descriptor && matches(*descriptor);
    };
    const auto identify = [probe](const std::string& path) -> std::optional<std::string> {
        std::string model;
        if (!probe(path, model)) return std::nullopt;
        return model;
    };
    std::vector<PortInfo> results;
    for (auto& port :
         util::scan_serial_ports<std::string>(roots, {owner, tokens, raw, what, identify, "PrimaLuceLab"})) {
        results.push_back({std::move(port.path), std::move(port.by_id_name), std::move(port.info).value_or("")});
    }
    return results;
}

}  // namespace alpacacore::vendor::primalucelab::detail
