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

// QHYCFW3 filter wheel: auto-detect resolves at connect time, not at
// construction (issue #659). Doubly important here: the probe DTR-resets
// every CP210x device on the box, and a wheel takes ~17 s to boot after the
// SBC powers it, so a scan at server start-up both missed it and reset its
// neighbours. Cases live in deferred_connect_cases.h; this file supplies the
// fake and the seam.

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/qhy/qhy_cfw3_filterwheel_driver.h>
#include <alpacacore/vendor/qhy/qhy_cfw3_protocol_wrapper.h>

#include <filesystem>
#include <memory>
#include <string>

#include "catch2_compat.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_qhy_cfw3.h"
#include "fake_usb_serial_tree.h"

namespace {

using Info = alpacacore::vendor::qhy::Cfw3ConnectionConfig;
using Fake = alpacacore::test::FakeQhyCfw3;

// A pty has no DTR, so no boot byte arrives; the short boot timeout lets the
// connect proceed the way test_qhy_cfw3_filterwheel.cpp does.
Info endpoint(const std::string& path) {
    Info config;
    config.serial_port = path;
    config.boot_timeout_ms = 150;
    config.reply_timeout_ms = 500;
    config.move_timeout_ms = 2000;
    return config;
}

// Construct the replacement BEFORE the old fake dies so the two never share a pty.
Info spawn(std::unique_ptr<Fake>& fake) {
    // No ok() check as the socket fakes have: PtyPair throws from the fake's
    // constructor when the pty cannot be set up (fake_pty_write.h, #387).
    auto next = std::make_unique<Fake>();
    fake = std::move(next);
    return endpoint(fake->slave_path());
}

// The CP2102 bridge's by-id name and sysfs strings, as udev and the kernel give them on the rig.
constexpr const char* kCp2102ById = "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0";

std::string add_cfw3_port(alpacacore::test::FakeUsbSerialTree& tree, const std::string& node, const Fake& wheel,
                          const std::string& by_id = "") {
    return tree.add_linked_port(node, wheel.slave_path(), "10c4", "Silicon Labs",
                                "CP2102 USB to UART Bridge Controller", by_id);
}

std::string canonical(const std::string& path) { return std::filesystem::canonical(path).string(); }

alpacacore::vendor::qhy::Cfw3Settings scan_settings() {
    alpacacore::vendor::qhy::Cfw3Settings settings;
    settings.boot_timeout_ms = 150;
    settings.reply_timeout_ms = 500;
    settings.move_timeout_ms = 2000;
    return settings;
}

alpacacore::test::DeferredFactory<Info> make_driver() {
    return [](alpacacore::util::ConnectionResolver<Info> resolver) -> std::unique_ptr<alpacacore::AlpacaDriver> {
        return alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel_deferred(0, std::move(resolver));
    };
}

}  // namespace

TEST_CASE("QHYCFW3 filter wheel auto-detect - a failed scan refuses the connect, not construction",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::check_deferred_connect_refused<Info>(make_driver(), "nothing answered the auto-detect probe");
}

TEST_CASE("QHYCFW3 filter wheel auto-detect - resolves at connect and reuses the endpoint",
          "[qhy][filterwheel][unit]") {
    std::unique_ptr<Fake> fake;
    alpacacore::test::check_deferred_connect_reuses_endpoint<Info>(make_driver(), [&fake] { return spawn(fake); });
}

TEST_CASE("QHYCFW3 filter wheel auto-detect - re-scans when the resolved endpoint dies", "[qhy][filterwheel][unit]") {
    std::unique_ptr<Fake> fake;
    alpacacore::test::check_deferred_connect_re_resolves<Info>(make_driver(), [&fake] { return spawn(fake); });
}

TEST_CASE("QHYCFW3 filter wheel auto-detect - the production factory constructs with no hardware",
          "[qhy][filterwheel][unit]") {
    {
        // Construction must not scan: a scan at start-up is the #659 bug. The
        // resolver runs only inside Connected=true, which this case never issues.
        std::unique_ptr<alpacacore::AlpacaDriver> driver;
        REQUIRE_NOTHROW(driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel_by_index(0, 0));
        REQUIRE(driver != nullptr);
        CHECK_FALSE(driver->get_connected());
    }
}

TEST_CASE("FakeUsbSerialTree - a linked port resolves to its target, whose descriptor reads back",
          "[qhy][filterwheel][unit][fake]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake wheel;
    const std::string node = add_cfw3_port(tree, "ttyUSB4", wheel, kCp2102ById);

    CHECK(canonical(node) == canonical(wheel.slave_path()));
    CHECK(canonical((tree.by_id() / kCp2102ById).string()) == canonical(wheel.slave_path()));
    const auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(canonical(node), tree.roots().tty_class);
    REQUIRE(descriptor.has_value());
    CHECK(descriptor->vendor_id == "10c4");
    CHECK(descriptor->manufacturer == "Silicon Labs");
    CHECK(descriptor->product == "CP2102 USB to UART Bridge Controller");
}

TEST_CASE("QHYCFW3 auto-detect scan - probes CP210x ports by by-id name and by raw node, in scan order",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake by_id_wheel(7);
    Fake raw_wheel(5);
    Fake ftdi;                                                 // another vendor's adapter: never opened
    add_cfw3_port(tree, "ttyUSB3", by_id_wheel, kCp2102ById);  // also a raw node: probed once
    add_cfw3_port(tree, "ttyUSB1", raw_wheel);                 // no by-id name (a colliding second CP2102)
    tree.add_linked_port("ttyUSB0", ftdi.slave_path(), "0403", "FTDI", "FT232R USB UART",
                         "usb-FTDI_FT232R_USB_UART_A10K-if00-port0");
    std::filesystem::create_symlink(tree.dev() / "ttyUSB9", tree.by_id() / "usb-Silicon_Labs_CP2102_gone-if00-port0");

    const auto ports = alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots());

    REQUIRE(ports.size() == 2);
    CHECK(ports[0].port_path == canonical(by_id_wheel.slave_path()));
    CHECK(ports[0].device_id == kCp2102ById);
    CHECK(ports[0].info.slot_count == 7);
    CHECK(ports[0].info.firmware == "20181114");
    CHECK(ports[1].port_path == canonical(raw_wheel.slave_path()));
    CHECK(ports[1].device_id.empty());
    CHECK(ports[1].info.slot_count == 5);
    CHECK(by_id_wheel.connects() == 1);
    CHECK(ftdi.commands().empty());
}

TEST_CASE("QHYCFW3 auto-detect scan - lists a port another QHYCFW3 holds unprobed, skips one another device holds",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake connected_wheel(7);
    Fake other_device(7);
    auto driver =
        alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel(0, connected_wheel.slave_path(), scan_settings());
    driver->set_connected(true);
    std::string error;
    auto other = alpacacore::util::SerialLink::open(
        other_device.slave_path(), alpacacore::util::SerialClaimKind::Link, "Other mount",
        [](struct termios& tty) { alpacacore::util::make_raw_8n1(tty, B9600); }, &error);
    REQUIRE(other);
    add_cfw3_port(tree, "ttyUSB0", connected_wheel);
    add_cfw3_port(tree, "ttyUSB1", other_device);

    const auto ports = alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots());

    REQUIRE(ports.size() == 1);  // the held sibling keeps its index; the other device's port is not listed
    CHECK(ports[0].port_path == canonical(connected_wheel.slave_path()));
    CHECK(ports[0].info.slot_count == 0);  // listed with no I/O
    CHECK(connected_wheel.connects() == 1);
    CHECK(other_device.commands().empty());
}

TEST_CASE("QHYCFW3 auto-detect scan - a CP210x node that is not a tty is not a wheel", "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    tree.add_port("ttyUSB2", "10c4", "Silicon Labs", "CP2102 USB to UART Bridge Controller", kCp2102ById);

    CHECK(alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots()).empty());
}

TEST_CASE("QHYCFW3 filter wheel auto-detect - an empty scan refuses with the auto-detect message",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    std::string message;
    CHECK(alpacacore::test::error_code_of(
              [&]() {
                  (void)alpacacore::vendor::qhy::resolve_qhy_cfw3_filterwheel_by_index(0, scan_settings(),
                                                                                       tree.roots());
              },
              &message) == alpacacore::AlpacaError::NotConnected);
    CHECK(message == alpacacore::util::serial_auto_detect_failed_message("QHYCFW3 filter wheel"));
}

TEST_CASE("QHYCFW3 filter wheel auto-detect - an index past the wheels found is InvalidValue",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake wheel;
    add_cfw3_port(tree, "ttyUSB0", wheel);
    std::string message;
    CHECK(alpacacore::test::error_code_of(
              [&]() {
                  (void)alpacacore::vendor::qhy::resolve_qhy_cfw3_filterwheel_by_index(1, scan_settings(),
                                                                                       tree.roots());
              },
              &message) == alpacacore::AlpacaError::InvalidValue);
    CHECK(message == "Filter wheel index 1 out of range (detected 1)");
}

TEST_CASE("QHYCFW3 filter wheel auto-detect - index zero preserves the selected port and timeouts",
          "[qhy][filterwheel][cfw3][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake wheel;
    const auto port = add_cfw3_port(tree, "ttyUSB0", wheel);
    const auto settings = scan_settings();

    const auto selected = alpacacore::vendor::qhy::resolve_qhy_cfw3_filterwheel_by_index(0, settings, tree.roots());

    CHECK(canonical(selected.serial_port) == canonical(port));
    CHECK(selected.boot_timeout_ms == settings.boot_timeout_ms);
    CHECK(selected.reply_timeout_ms == settings.reply_timeout_ms);
    CHECK(selected.move_timeout_ms == settings.move_timeout_ms);
}

TEST_CASE("QHYCFW3 filter wheel auto-detect - the by-index factory connects the wheel at its index",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake first(7);
    Fake second(5);
    add_cfw3_port(tree, "ttyUSB0", first);
    add_cfw3_port(tree, "ttyUSB1", second);
    auto driver = alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel_by_index(0, 1, scan_settings(), tree.roots());

    driver->set_connected(true);

    CHECK(driver->get_connected());
    CHECK(driver->get_names().size() == 5);  // the second wheel's slot count
    CHECK(second.connects() == 2);           // its probe, then the connect
    CHECK(first.connects() == 1);            // its probe only
}

TEST_CASE("QHYCFW3 filter wheel auto-detect - the deferred factory refuses an empty resolver",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::require_alpaca_error(
        [] { (void)alpacacore::vendor::qhy::create_qhy_cfw3_filterwheel_deferred(0, {}); },
        alpacacore::AlpacaError::InvalidValue);
}
