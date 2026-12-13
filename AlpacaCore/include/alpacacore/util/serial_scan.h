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

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_port_registry.h>

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <future>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace alpacacore::util {

template <typename Info>
struct SerialScanSpec {
    const char* owner = "";
    const std::vector<std::string>& tokens;
    std::function<bool(const std::string&, const std::optional<UsbTtyDescriptor>&)> raw_node_matches;
    const char* what = "";
    std::function<std::optional<Info>(const std::string&)> probe;
};

template <typename Info>
struct SerialScanResult {
    std::string path;
    std::string by_id_name;
    std::optional<Info> info;  // empty only for a connected sibling
};

/// By-id names first, then ttyUSB and ttyACM in numeric order within each family.
/// Each probe takes its own SerialLink probe claim. Driver code picks the auto-detect index.
template <typename Info>
std::vector<SerialScanResult<Info>> scan_serial_ports(const catalog::AttachedDeviceRoots& roots,
                                                      const SerialScanSpec<Info>& spec,
                                                      void (*before_probes)(std::size_t) = nullptr) {
    std::set<std::string> seen;
    struct Candidate {
        std::string path;
        std::string name;
        bool sibling = false;
        std::future<std::optional<Info>> probe;
    };
    std::vector<Candidate> candidates;
    const auto add = [&](const std::filesystem::path& path, const std::string& name) {
        std::error_code ec;
        auto resolved = std::filesystem::canonical(path, ec).string();
        if (ec || !seen.insert(resolved).second) return;
        if (name.empty() && !spec.raw_node_matches(resolved, read_raw_tty_usb_descriptor(resolved, roots.tty_class))) {
            return;
        }
        const auto use = serial_candidate_use(resolved, spec.owner);
        if (use == SerialCandidateUse::HeldByOther) return;
        candidates.push_back({std::move(resolved), name, use == SerialCandidateUse::HeldBySibling, {}});
    };
    for (const auto& entry : list_serial_by_id(roots.serial_by_id)) {
        if (by_id_name_matches(entry.name, spec.tokens)) add(entry.path, entry.name);
    }
    auto nodes = raw_tty_nodes(roots.dev);
    const auto order = [](const std::filesystem::path& path) {
        const auto name = path.filename().string();
        // Compare digits without imposing an integer size limit. Break ties by the original name.
        auto digits = name.substr(std::string_view("ttyUSB").size());
        digits.erase(0, digits.find_first_not_of('0'));
        return std::tuple{name.starts_with("ttyACM"), digits.size(), digits, name};
    };
    std::ranges::sort(nodes, {}, order);
    for (const auto& node : nodes) add(node, "");

    // Some devices reset on open. Warn once before launching any workers.
    if (before_probes) {
        const auto count = std::ranges::count(candidates, false, &Candidate::sibling);
        if (count > 0) before_probes(static_cast<std::size_t>(count));
    }
    for (auto& candidate : candidates) {
        if (candidate.sibling) continue;
        ALPACA_LOG_INFO(spec.owner, "Probing " + candidate.path +
                                        (candidate.name.empty() ? "" : " (" + candidate.name + ")") + " for " +
                                        spec.what + "...");
        candidate.probe = std::async(std::launch::async, spec.probe, candidate.path);
    }
    std::vector<SerialScanResult<Info>> results;
    for (auto& candidate : candidates) {
        std::optional<Info> info;
        if (!candidate.sibling) {
            info = candidate.probe.get();
            if (!info) continue;
        }
        results.push_back({std::move(candidate.path), std::move(candidate.name), std::move(info)});
    }
    return results;
}

}  // namespace alpacacore::util
