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

// The serial auto-detect scan every vendor's enumerate_*_ports() runs through (decision 0029, issue #3580): it turns
// plugged-in ports into the ordered list an enumeration index names. A vendor supplies its owner name, its by-id name
// tokens, its USB descriptor filter and its probe; the walk, the dedup, the decision 0017 rule 3 classification and
// the concurrent probe live here once. The module never opens a port itself: the probe does, through a
// util::SerialLink probe claim (decision 0013 section 7: no ByteChannel).

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_port_registry.h>

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::util {

/// What one product's auto-detect looks for.
template <typename Info>
struct SerialScanSpec {
    std::string owner;                // the probe and link owner name (decision 0017 rule 4), compared for siblings
    std::vector<std::string> tokens;  // a by-id name containing any of these is a candidate
    // The raw-node filter: usb_tty_descriptor_matches() over the wrapper's own <x>_usb_tokens(), the list the
    // catalog registers as the device's USB identity (check_docs_drift.py check 29).
    std::function<bool(const UsbTtyDescriptor&)> raw_node_matches;
    std::string what;     // "a PrimaLuceLab focuser": the object of the probe log line
    std::string log_tag;  // the logging component, the vendor's name
    // Runs on its own thread, one per free candidate, and opens the port only under a SerialLink probe claim.
    // nullopt: not this product. A throw counts as nullopt and is logged.
    std::function<std::optional<Info>(const std::string& port_path)> probe;
};

/// One entry of a scan, in scan order.
template <typename Info>
struct SerialScanEntry {
    std::string path;        // the canonical node, e.g. /dev/ttyUSB0
    std::string by_id_name;  // the /dev/serial/by-id name that led here, empty for a raw node
    // The probe's answer. nullopt: a connected device of this owner holds the port, so it keeps its place in the
    // auto-detect index without being opened (decision 0017 rule 3); a driver that picks it is refused by its link
    // claim, which names the holder.
    std::optional<Info> info;
};

namespace detail {

/// The `<prefix><n>` nodes directly in @p dev_dir, sorted by n, so ttyUSB10 follows ttyUSB9. Never throws: a node
/// unplugged mid-scan ends the walk with what was found.
inline std::vector<std::filesystem::path> numbered_tty_nodes(const std::filesystem::path& dev_dir,
                                                             const std::string& prefix) {
    std::vector<std::pair<unsigned long, std::filesystem::path>> found;
    std::error_code ec;
    for (auto it = std::filesystem::directory_iterator(dev_dir, ec); !ec && it != std::filesystem::directory_iterator();
         it.increment(ec)) {
        const std::string name = it->path().filename().string();
        if (name.size() <= prefix.size() || name.compare(0, prefix.size(), prefix) != 0) continue;
        const std::string digits = name.substr(prefix.size());
        if (digits.size() > 9 ||
            !std::all_of(digits.begin(), digits.end(), [](unsigned char c) { return std::isdigit(c) != 0; })) {
            continue;
        }
        found.emplace_back(std::stoul(digits), it->path());
    }
    std::sort(found.begin(), found.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<std::filesystem::path> nodes;
    nodes.reserve(found.size());
    for (auto& node : found) nodes.push_back(std::move(node.second));
    return nodes;
}

}  // namespace detail

/**
 * @brief Find @p spec's product on the serial ports under @p roots.
 *
 * Candidates are the /dev/serial/by-id entries whose name holds one of the spec's tokens, then every raw ttyUSB<n>
 * and ttyACM<n> node, in numeric order, whose USB descriptor passes the spec's filter. Udev gives only one of two
 * identical CH340-class adapters a by-id name, so the raw walk always runs; a node the by-id pass already resolved is
 * not a candidate twice, so no port is opened (and DTR-reset) twice. Each candidate is classified before anything
 * opens it (decision 0017 rule 3): a port another kind of connected device holds is skipped, one this owner holds
 * keeps its place unprobed. The free candidates are probed concurrently (issue #218), so a scan costs one probe's
 * worst case, and the results come back in candidate order whatever order the probes finish in.
 */
template <typename Info>
std::vector<SerialScanEntry<Info>> scan_serial_ports(const catalog::AttachedDeviceRoots& roots,
                                                     const SerialScanSpec<Info>& spec) {
    struct Candidate {
        std::string path;
        std::string by_id_name;
        bool sibling = false;
    };
    std::vector<Candidate> candidates;
    std::set<std::string> seen;
    auto add = [&](const std::string& path, const std::string& by_id_name) {
        switch (serial_candidate_use(path, spec.owner)) {
            case SerialCandidateUse::HeldByOther:
                ALPACA_LOG_DEBUG(spec.log_tag,
                                 spec.owner + " scan skipped " + path + ": another connected device holds it");
                return;
            case SerialCandidateUse::HeldBySibling:
                candidates.push_back({path, by_id_name, true});
                return;
            case SerialCandidateUse::Free:
                candidates.push_back({path, by_id_name, false});
                return;
        }
    };

    if (path_exists(roots.serial_by_id)) {
        for (const auto& sym : list_serial_by_id(roots.serial_by_id)) {
            const bool token = std::any_of(spec.tokens.begin(), spec.tokens.end(), [&sym](const std::string& t) {
                return sym.name.find(t) != std::string::npos;
            });
            if (!token) continue;
            std::error_code ec;
            const std::string resolved = std::filesystem::canonical(sym.path, ec).string();
            if (ec || !seen.insert(resolved).second) continue;
            add(resolved, sym.name);
        }
    }
    for (const char* prefix : {"ttyUSB", "ttyACM"}) {
        for (const auto& node : detail::numbered_tty_nodes(roots.dev, prefix)) {
            std::error_code ec;
            const std::string resolved = std::filesystem::canonical(node, ec).string();
            if (ec || seen.count(resolved) != 0) continue;
            // A refused node is logged with its reason, so a log shows that it existed and why it was not probed
            // (issue #2212).
            const auto descriptor = read_raw_tty_usb_descriptor(resolved, roots.tty_class);
            if (!descriptor) {
                ALPACA_LOG_DEBUG(spec.log_tag,
                                 spec.owner + " scan skipped " + resolved + ": USB descriptor unreadable");
                continue;
            }
            if (!spec.raw_node_matches || !spec.raw_node_matches(*descriptor)) {
                ALPACA_LOG_DEBUG(spec.log_tag, spec.owner + " scan skipped " + resolved +
                                                   ": not this device's adapter (vendor " + descriptor->vendor_id +
                                                   ", product \"" + descriptor->product + "\")");
                continue;
            }
            seen.insert(resolved);
            add(resolved, "");
        }
    }

    std::vector<std::optional<Info>> found(candidates.size());
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].sibling) continue;
        ALPACA_LOG_INFO(spec.log_tag, "Probing " + candidates[i].path + " for " + spec.what + "...");
        workers.emplace_back([&spec, &candidates, &found, i] {
            try {
                found[i] = spec.probe(candidates[i].path);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(spec.log_tag, "Probe of " + candidates[i].path + " failed: " + e.what());
            } catch (...) {
                ALPACA_LOG_WARN(spec.log_tag, "Probe of " + candidates[i].path + " failed");
            }
        });
    }
    for (auto& w : workers) w.join();

    std::vector<SerialScanEntry<Info>> results;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        auto& c = candidates[i];
        if (c.sibling) {
            ALPACA_LOG_INFO(spec.log_tag,
                            "Counted " + c.path + " without probing: a connected " + spec.owner + " link holds it");
            results.push_back({std::move(c.path), std::move(c.by_id_name), std::nullopt});
            continue;
        }
        if (!found[i]) continue;
        ALPACA_LOG_INFO(spec.log_tag, "Found " + spec.what + " on " + c.path);
        results.push_back({std::move(c.path), std::move(c.by_id_name), std::move(found[i])});
    }
    return results;
}

}  // namespace alpacacore::util
