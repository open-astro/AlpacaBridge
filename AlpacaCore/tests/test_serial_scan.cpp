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

#include <alpacacore/util/serial_scan.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "fake_usb_serial_tree.h"

namespace {
namespace util = alpacacore::util;
const std::vector<std::string> kTokens{"1234", "Probe"};

bool matches(const std::string&, const std::optional<util::UsbTtyDescriptor>& descriptor) {
    return descriptor && util::usb_tty_descriptor_matches(*descriptor, kTokens);
}
}  // namespace

TEST_CASE("Serial scan keeps one slot per matching port in by-id then numeric USB and ACM order", "[serial-scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const auto second = tree.add_port("ttyUSB0", "1234", "", "", "usb-Probe-B");
    const auto first = tree.add_port("ttyACM2", "", "", "", "usb-Probe-A");
    tree.add_by_id_link("usb-Probe-C", first);
    tree.add_by_id_link("usb-Probe-gone", first + "-gone");
    const auto ten = tree.add_port("ttyUSB10", "1234", "", "");
    const auto two = tree.add_port("ttyUSB002", "1234", "", "");
    const auto acm = tree.add_port("ttyACM11", "1234", "", "");
    const auto miss = tree.add_port("ttyACM3", "1234", "", "");
    const auto busy = tree.add_port("ttyUSB4", "1234", "", "");
    tree.add_port("ttyUSB1", "other", "", "", "usb-other");
    tree.add_port("ttyUSB42backup", "1234", "", "");
    tree.add_port("ttyACM", "1234", "", "");
    const auto holder = util::SerialPortClaim::acquire(busy, util::SerialClaimKind::Link, "Other");
    const auto sibling = util::SerialPortClaim::acquire(second, util::SerialClaimKind::Link, "Device");
    REQUIRE(holder.held());
    REQUIRE(sibling.held());

    std::mutex mutex;
    std::vector<std::string> probes;
    const auto probe = [&](const std::string& path) -> std::optional<std::string> {
        std::lock_guard lock(mutex);
        probes.push_back(path);
        if (path == miss) return std::nullopt;
        return path;
    };
    const auto ports =
        util::scan_serial_ports<std::string>(tree.roots(), {"Device", kTokens, matches, "device", probe});
    REQUIRE(ports.size() == 5);
    CHECK(ports[0].path == first);
    CHECK(ports[0].by_id_name == "usb-Probe-A");
    CHECK(ports[0].info == first);
    CHECK(ports[1].path == second);
    CHECK(ports[1].by_id_name == "usb-Probe-B");
    CHECK_FALSE(ports[1].info);
    CHECK(ports[2].path == two);
    CHECK(ports[2].by_id_name.empty());
    CHECK(ports[3].path == ten);
    CHECK(ports[4].path == acm);
    const std::vector<std::string> expected{first, two, ten, acm, miss};
    CHECK(std::is_permutation(probes.begin(), probes.end(), expected.begin(), expected.end()));
}

TEST_CASE("Serial scan starts all probes within one probe wait", "[serial-scan]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const auto first = tree.add_port("ttyUSB0", "1234", "", "");
    const auto second = tree.add_port("ttyUSB1", "1234", "", "");
    std::mutex mutex;
    std::condition_variable ready;
    int started = 0;
    const auto probe = [&](const std::string& path) -> std::optional<std::string> {
        std::unique_lock lock(mutex);
        ++started;
        ready.notify_all();
        if (!ready.wait_for(lock, std::chrono::seconds(2), [&] { return started == 2; })) return std::nullopt;
        return path;
    };
    const auto ports =
        util::scan_serial_ports<std::string>(tree.roots(), {"Device", kTokens, matches, "device", probe});
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].info == first);
    CHECK(ports[1].info == second);
}
