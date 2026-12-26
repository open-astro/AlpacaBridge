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
#include <sys/ioctl.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <filesystem>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

#include "catch2_compat.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_qhy_cfw3.h"
#include "fake_usb_serial_tree.h"
#include "stalled_outq_probe.h"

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

TEST_CASE("QHYCFW3 filter wheel auto-detect - a missing first endpoint preserves NotConnected",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const auto missing_port = (tree.dev() / "ttyUSB0").string();
    int scans = 0;
    auto driver = make_driver()([&] {
        ++scans;
        return endpoint(missing_port);
    });

    alpacacore::test::require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(scans == 1);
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

TEST_CASE("QHY CFW3 protocol - discovery and Connect send three-byte queries", "[qhy][filterwheel][cfw3][unit]") {
    struct CheckQueryLength {
        CheckQueryLength() : previous(alpacacore::util::tty_write_syscall_for_testing().exchange(write)) {}
        ~CheckQueryLength() { alpacacore::util::tty_write_syscall_for_testing().store(previous); }

        static ssize_t write(int fd, const void* bytes, std::size_t size) {
            if (size != 3) {
                errno = EINVAL;
                return -1;
            }
            return ::write(fd, bytes, size);
        }

        alpacacore::util::TtyWriteFn previous;
    } check_query_length;
    Fake wheel(7);

    SECTION("discovery probes") {
        alpacacore::test::FakeUsbSerialTree tree;
        add_cfw3_port(tree, "ttyUSB0", wheel);
        const auto found = alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots());
        REQUIRE(found.size() == 1);
        CHECK(found.front().info.slot_count == 7);
    }
    SECTION("the configured connection") {
        alpacacore::vendor::qhy::Cfw3ProtocolWrapper wrapper;
        const auto info = wrapper.connect(endpoint(wheel.slave_path()));
        CHECK(info.slot_count == 7);
        CHECK(wrapper.get_position() == 0);
    }
}

TEST_CASE("QHYCFW3 auto-detect scan - probes CP210x ports by by-id name and by raw node, in scan order",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake by_id_wheel(7);
    Fake raw_wheel(5);
    Fake high_port;
    Fake unknown_descriptor;
    Fake ftdi;                                                 // another vendor's adapter: never opened
    Fake other_vendor;
    tree.add_linked_port("ttyACM1", other_vendor.slave_path(), "2341", "Silicon_Labs", "Mega 2560");
    add_cfw3_port(tree, "ttyUSB3", by_id_wheel, kCp2102ById);  // also a raw node: probed once
    add_cfw3_port(tree, "ttyUSB9", raw_wheel);                 // a raw node, without a by-id name
    add_cfw3_port(tree, "ttyUSB10", high_port);
    std::filesystem::create_symlink(unknown_descriptor.slave_path(), tree.dev() / "ttyUSB2");
    tree.add_linked_port("ttyUSB0", ftdi.slave_path(), "0403", "FTDI", "FT232R USB UART",
                         "usb-FTDI_FT232R_USB_UART_A10K-if00-port0");
    std::filesystem::create_symlink(tree.dev() / "ttyUSB11", tree.by_id() / "usb-Silicon_Labs_CP2102_gone-if00-port0");

    std::string probe_warning;
    std::atomic<bool> wrong_tag{false};
    std::atomic<int> found{0};
    alpacacore::test::CaseLogSink messages(
        alpacacore::logging::LogLevel::Info, [&](auto, std::string_view tag, std::string_view message) {
            if (message.starts_with("Found ")) {
                if (tag != "QHY") wrong_tag = true;
                ++found;
            }
            if (message.find("CP210x port(s) for a QHYCFW3") != std::string_view::npos) probe_warning = message;
        });
    const auto ports = alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots());

    REQUIRE(ports.size() == 3);
    CHECK_FALSE(wrong_tag.load());
    CHECK(found.load() == 3);
    CHECK(ports[0].port_path == canonical(by_id_wheel.slave_path()));
    CHECK(ports[0].device_id == kCp2102ById);
    CHECK(ports[0].info.slot_count == 7);
    CHECK(ports[0].info.firmware == "20181114");
    CHECK(ports[1].port_path == canonical(raw_wheel.slave_path()));
    CHECK(ports[1].device_id.empty());
    CHECK(ports[1].info.slot_count == 5);
    CHECK(by_id_wheel.connects() == 1);
    CHECK(ftdi.commands().empty());
    CHECK(other_vendor.commands().empty());
    CHECK(ports[2].port_path == canonical(high_port.slave_path()));
    CHECK(high_port.connects() == 1);
    CHECK(unknown_descriptor.commands().empty());
    CHECK(probe_warning.starts_with("Probing 3 CP210x port(s)"));
}

TEST_CASE("QHYCFW3 auto-detect scan - keeps scan order beyond 42 ports", "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    constexpr std::size_t held_count = 42;
    std::vector<alpacacore::util::SerialPortClaim> claims;
    for (std::size_t index = 0; index < held_count; ++index) {
        const auto suffix = std::to_string(100 + index);
        const auto port = tree.add_port("held-" + suffix, "10c4", "Silicon Labs", "CP2102", "usb-CP210-" + suffix);
        claims.push_back(alpacacore::util::SerialPortClaim::acquire(port, alpacacore::util::SerialClaimKind::Link,
                                                                    "QHY CFW3 filter wheel"));
        REQUIRE(claims.back());
    }
    Fake wheel(5);
    add_cfw3_port(tree, "ttyUSB0", wheel, "usb-Silicon_Labs-200");
    std::string warning;
    std::mutex found_mutex;
    std::vector<std::string> found;  // the DEBUG line each probed wheel leaves; a held port leaves none
    alpacacore::test::CaseLogSink messages(
        alpacacore::logging::LogLevel::Debug, [&](auto level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && message.starts_with("Probing ")) warning = message;
            if (level == alpacacore::logging::LogLevel::Debug && message.starts_with("Found QHYCFW3 on ")) {
                const std::lock_guard<std::mutex> lock(found_mutex);
                found.emplace_back(message);
            }
        });

    const auto ports = alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots());
    CHECK(warning.starts_with("Probing 1 CP210x port(s)"));
    {
        // Falsified by: qhy_cfw3_protocol_wrapper.cpp:218 enumerate_cfw3_ports() reading `port.info` as false
        const std::lock_guard<std::mutex> lock(found_mutex);
        REQUIRE(found.size() == 1);
        CHECK(found.front() == "Found QHYCFW3 on " + canonical(wheel.slave_path()) + " (5 slots, firmware 20181114)");
    }
    REQUIRE(ports.size() == held_count + 1);
    CHECK(ports.back().device_id == "usb-Silicon_Labs-200");
    for (std::size_t index = 0; index < held_count; ++index) {
        CHECK(ports[index].device_id == "usb-CP210-" + std::to_string(100 + index));
        CHECK(ports[index].info.slot_count == 0);
    }
    CHECK(ports.back().port_path == canonical(wheel.slave_path()));
    CHECK(ports.back().info.slot_count == 5);
    CHECK(wheel.connects() == 1);
}

// A by-id name on a node that is no tty: the probe's open fails to configure it; the probe says so, asking nothing.
// Falsified by: qhy_cfw3_protocol_wrapper.cpp:164 probe_port() reading `!link` as false (the probe goes on to wait
// for a boot byte on the closed link and logs nothing)
TEST_CASE("QHYCFW3 auto-detect scan - a port that does not open as a tty is not probed and says why",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const auto node =
        tree.add_port("ttyUSB0", "10c4", "Silicon Labs", "CP2102 USB to UART Bridge Controller", kCp2102ById);
    std::mutex mutex;
    std::string not_probed;
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view message) {
        if (message.starts_with("Not probing ")) {
            const std::lock_guard<std::mutex> lock(mutex);
            not_probed = message;
        }
    });

    CHECK(alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots()).empty());
    const std::lock_guard<std::mutex> lock(mutex);
    CHECK(not_probed.starts_with("Not probing " + canonical(node) + " for QHYCFW3: Failed to configure serial port"));
}

TEST_CASE("QHYCFW3 auto-detect scan - reports the queried slot even when firmware is unavailable",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake wheel(7);
    wheel.set_reply("VRS", "2018");  // too short to identify the firmware
    wheel.set_position(4);
    add_cfw3_port(tree, "ttyUSB0", wheel, kCp2102ById);

    const auto ports = alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots());

    REQUIRE(ports.size() == 1);
    CHECK(ports.front().info.firmware.empty());
    CHECK(ports.front().info.slot_count == 7);
    CHECK(ports.front().info.position == 4);
}

TEST_CASE("QHYCFW3 auto-detect scan - excludes wheels that answer MXP or NOW with a non-slot byte",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake invalid_slot_count(7);
    invalid_slot_count.set_reply("MXP", "?");
    add_cfw3_port(tree, "ttyUSB0", invalid_slot_count, kCp2102ById);
    Fake invalid_position(7);
    invalid_position.set_reply("NOW", "?");
    add_cfw3_port(tree, "ttyUSB1", invalid_position);
    Fake valid_wheel(7);
    add_cfw3_port(tree, "ttyUSB2", valid_wheel);

    const auto ports = alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots());

    CHECK(invalid_slot_count.count("NOW") == 1);
    CHECK(invalid_position.count("NOW") == 1);
    REQUIRE(ports.size() == 1);
    CHECK(ports.front().port_path == canonical(valid_wheel.slave_path()));
}

TEST_CASE("QHYCFW3 auto-detect scan - skips a port whose transmit queue never drains", "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake wheel(7);
    add_cfw3_port(tree, "ttyUSB0", wheel, kCp2102ById);
    REQUIRE(alpacacore::vendor::qhy::enumerate_cfw3_ports(0, tree.roots()).size() == 1);

    alpacacore::test::StalledOutqGuard stalled;
    CHECK(alpacacore::vendor::qhy::enumerate_cfw3_ports(0, tree.roots()).empty());
    CHECK(alpacacore::test::stalled_outq_probe_calls().load() > 0);
}

TEST_CASE("QHYCFW3 auto-detect scan - discards excess firmware reply bytes before reading the slot count",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake wheel(7);
    wheel.set_reply("VRS", "20181114X");
    wheel.set_position(4);
    add_cfw3_port(tree, "ttyUSB0", wheel, kCp2102ById);

    const auto ports = alpacacore::vendor::qhy::enumerate_cfw3_ports(0, tree.roots());

    REQUIRE(ports.size() == 1);
    CHECK(ports.front().info.firmware == "20181114");
    CHECK(ports.front().info.slot_count == 7);
    CHECK(ports.front().info.position == 4);
}

TEST_CASE("QHYCFW3 auto-detect scan - ignores a buffered slot and waits for the new boot report",
          "[qhy][filterwheel][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake wheel(7);
    wheel.set_position(4);
    add_cfw3_port(tree, "ttyUSB0", wheel, kCp2102ById);

    const auto has_pending_bytes = [&](int expected) {
        int pending = 0;
        return ::ioctl(wheel.keepalive_fd(), FIONREAD, &pending) == 0 && pending == expected;
    };
    wheel.send_raw("2");
    REQUIRE(alpacacore::test::wait_until([&] { return has_pending_bytes(1); }));

    auto scan = std::async(std::launch::async,
                           [&] { return alpacacore::vendor::qhy::enumerate_cfw3_ports(3000, tree.roots()); });
    const bool consumed_old_slot = alpacacore::test::wait_until([&] { return has_pending_bytes(0); });
    const bool queried_before_boot =
        alpacacore::test::wait_until([&] { return wheel.count("VRS") != 0; }, std::chrono::milliseconds(300));
    wheel.emit_boot_byte();
    const auto ports = scan.get();

    CHECK(consumed_old_slot);
    CHECK_FALSE(queried_before_boot);
    REQUIRE(ports.size() == 1);
    CHECK(ports.front().info.position == 4);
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
    std::atomic<bool> warned{false};
    alpacacore::test::CaseLogSink messages(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with("Probing ")) warned = true;
    });

    const auto ports = alpacacore::vendor::qhy::enumerate_cfw3_ports(150, tree.roots());

    CHECK_FALSE(warned.load());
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
