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

// The shared serial auto-detect scan (decision 0029, issue #3580). The fake tree's nodes are regular files and the
// probes here never open them, so these cases pin the walk, the classification and the probe pool, not a device.

#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_scan.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_usb_serial_tree.h"

namespace util = alpacacore::util;
using alpacacore::test::FakeUsbSerialTree;

namespace {

constexpr const char* kVendor = "1a86";
constexpr const char* kMaker = "QinHeng Electronics";
constexpr const char* kProduct = "USB Serial";
constexpr const char* kOwner = "Scan test device";

// A spec whose probe finds every candidate and answers the node's file name; the filter takes the CH340 vendor id.
struct Spec {
    std::mutex mutex;
    std::map<std::string, int> probes;  // node file name -> times probed
    util::SerialScanSpec<std::string> spec;

    Spec() {
        spec.owner = kOwner;
        spec.tokens = {"1a86"};
        spec.raw_node_matches = [](const util::UsbTtyDescriptor& d) {
            return util::usb_tty_descriptor_matches(d, std::vector<std::string>{"1a86"});
        };
        spec.what = "a test device";
        spec.log_tag = "ScanTest";
        spec.probe = [this](const std::string& path) -> std::optional<std::string> {
            const std::string name = std::filesystem::path(path).filename().string();
            std::lock_guard<std::mutex> lock(mutex);
            ++probes[name];
            return name;
        };
    }
};

std::vector<std::string> names_of(const std::vector<util::SerialScanEntry<std::string>>& entries) {
    std::vector<std::string> names;
    for (const auto& e : entries) names.push_back(std::filesystem::path(e.path).filename().string());
    return names;
}

}  // namespace

TEST_CASE("Serial scan - by-id candidates come first, then every raw node in numeric order, ttyUSB before ttyACM",
          "[serial_scan][unit]") {
    FakeUsbSerialTree tree;
    tree.add_port("ttyUSB10", kVendor, kMaker, kProduct);
    tree.add_port("ttyUSB9", kVendor, kMaker, kProduct);
    tree.add_port("ttyACM1", kVendor, kMaker, kProduct);
    tree.add_port("ttyUSB0", kVendor, kMaker, kProduct);
    tree.add_port("ttyUSB3", kVendor, kMaker, kProduct, "usb-1a86_USB_Serial-if00-port0");
    tree.add_port("ttyUSB2", kVendor, kMaker, kProduct);
    Spec s;

    const auto found = util::scan_serial_ports(tree.roots(), s.spec);

    CHECK(names_of(found) ==
          std::vector<std::string>{"ttyUSB3", "ttyUSB0", "ttyUSB2", "ttyUSB9", "ttyUSB10", "ttyACM1"});
    REQUIRE(found.size() == 6);
    CHECK(found[0].by_id_name == "usb-1a86_USB_Serial-if00-port0");
    CHECK(found[1].by_id_name.empty());
    CHECK(found[5].info == std::optional<std::string>("ttyACM1"));
}

TEST_CASE("Serial scan - a port found through by-id is probed once, not again on the raw pass", "[serial_scan][unit]") {
    FakeUsbSerialTree tree;
    tree.add_port("ttyUSB0", kVendor, kMaker, kProduct, "usb-1a86_USB_Serial-if00-port0");
    Spec s;

    const auto found = util::scan_serial_ports(tree.roots(), s.spec);

    CHECK(names_of(found) == std::vector<std::string>{"ttyUSB0"});
    CHECK(s.probes["ttyUSB0"] == 1);
}

TEST_CASE("Serial scan - a by-id name without a token and a raw node the descriptor filter refuses are not probed",
          "[serial_scan][unit]") {
    FakeUsbSerialTree tree;
    tree.add_port("ttyUSB0", "0403", "FTDI", "FT232R USB UART", "usb-FTDI_FT232R_USB_UART-if00-port0");
    tree.add_port("ttyACM0", "2341", "Arduino", "Uno");
    tree.add_port("ttyUSB1", kVendor, kMaker, kProduct);
    Spec s;

    const auto found = util::scan_serial_ports(tree.roots(), s.spec);

    CHECK(names_of(found) == std::vector<std::string>{"ttyUSB1"});
    CHECK(s.probes.count("ttyUSB0") == 0);
    CHECK(s.probes.count("ttyACM0") == 0);
}

TEST_CASE("Serial scan - a port a connected sibling holds keeps its place unprobed; another device's port is skipped",
          "[serial_scan][unit]") {
    FakeUsbSerialTree tree;
    tree.add_port("ttyUSB0", kVendor, kMaker, kProduct);
    const std::string sibling = tree.add_port("ttyUSB1", kVendor, kMaker, kProduct);
    const std::string other = tree.add_port("ttyUSB2", kVendor, kMaker, kProduct);
    const std::string probing = tree.add_port("ttyUSB3", kVendor, kMaker, kProduct);
    auto sibling_claim = util::SerialPortClaim::acquire(sibling, util::SerialClaimKind::Link, kOwner);
    auto other_claim = util::SerialPortClaim::acquire(other, util::SerialClaimKind::Link, "Another device");
    auto probe_claim = util::SerialPortClaim::acquire(probing, util::SerialClaimKind::Probe, "Another scan");
    Spec s;  // another scan's probe claim on ttyUSB3 is still held: that port is waited for, never skipped

    const auto found = util::scan_serial_ports(tree.roots(), s.spec);

    CHECK(names_of(found) == std::vector<std::string>{"ttyUSB0", "ttyUSB1", "ttyUSB3"});
    REQUIRE(found.size() == 3);
    CHECK(found[1].info == std::nullopt);  // the sibling's placeholder
    CHECK(s.probes.count("ttyUSB1") == 0);
    CHECK(s.probes.count("ttyUSB2") == 0);
    CHECK(s.probes["ttyUSB3"] == 1);
}

TEST_CASE("Serial scan - probes run concurrently and the results keep candidate order", "[serial_scan][unit]") {
    FakeUsbSerialTree tree;
    for (int i = 0; i < 4; ++i) tree.add_port("ttyUSB" + std::to_string(i), kVendor, kMaker, kProduct);
    Spec s;
    std::mutex m;
    std::condition_variable cv;
    int entered = 0;
    // Each probe answers only once all four are inside it, then later ones finish first. One at a time, the first
    // probe would wait out its bound alone and find nothing.
    s.spec.probe = [&](const std::string& path) -> std::optional<std::string> {
        std::unique_lock<std::mutex> lock(m);
        ++entered;
        cv.notify_all();
        if (!cv.wait_for(lock, std::chrono::seconds(10), [&] { return entered == 4; })) return std::nullopt;
        return std::filesystem::path(path).filename().string();
    };

    const auto found = util::scan_serial_ports(tree.roots(), s.spec);

    CHECK(names_of(found) == std::vector<std::string>{"ttyUSB0", "ttyUSB1", "ttyUSB2", "ttyUSB3"});
}

TEST_CASE("Serial scan - a probe that throws counts as not found and the other candidates still report",
          "[serial_scan][unit]") {
    FakeUsbSerialTree tree;
    tree.add_port("ttyUSB0", kVendor, kMaker, kProduct);
    tree.add_port("ttyUSB1", kVendor, kMaker, kProduct);
    Spec s;
    s.spec.probe = [](const std::string& path) -> std::optional<std::string> {
        const std::string name = std::filesystem::path(path).filename().string();
        if (name == "ttyUSB0") throw std::runtime_error("probe failed");
        return name;
    };

    const auto found = util::scan_serial_ports(tree.roots(), s.spec);

    CHECK(names_of(found) == std::vector<std::string>{"ttyUSB1"});
}

TEST_CASE("Serial scan - a raw node it does not probe is logged with the reason (#2212)", "[serial_scan][unit]") {
    FakeUsbSerialTree tree;
    tree.add_port("ttyUSB0", "0403", "FTDI", "FT232R USB UART");
    std::ofstream(tree.dev() / "ttyUSB1").put('\0');  // a node with no USB descriptor in sysfs
    Spec s;
    std::mutex m;
    std::vector<std::string> lines;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Debug,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           std::lock_guard<std::mutex> lock(m);
                                           lines.emplace_back(message);
                                       });

    CHECK(util::scan_serial_ports(tree.roots(), s.spec).empty());

    const auto logged = [&](const std::string& text) {
        std::lock_guard<std::mutex> lock(m);
        return std::any_of(lines.begin(), lines.end(),
                           [&](const std::string& l) { return l.find(text) != std::string::npos; });
    };
    CHECK(logged("ttyUSB0: not this device's adapter (vendor 0403, product \"FT232R USB UART\")"));
    CHECK(logged("ttyUSB1: USB descriptor unreadable"));
}

TEST_CASE("Serial scan - absent roots find nothing and throw nothing", "[serial_scan][unit]") {
    alpacacore::catalog::AttachedDeviceRoots roots;
    roots.serial_by_id = "/nonexistent/serial/by-id";
    roots.dev = "/nonexistent/dev";
    roots.tty_class = "/nonexistent/sys/class/tty";
    Spec s;

    CHECK(util::scan_serial_ports(roots, s.spec).empty());
    CHECK(s.probes.empty());
}
