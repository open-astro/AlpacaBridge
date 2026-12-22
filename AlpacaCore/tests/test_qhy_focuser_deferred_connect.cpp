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

// QHY Q-Focuser: auto-detect resolves at connect time, not at construction
// (issue #659). The persisted device is constructed at server start-up, when
// the hardware is often not there yet; the scan now runs inside the connect,
// its refusal is the connect error the client sees, and the resolved
// endpoint is reused on the next connect. Cases live in
// deferred_connect_cases.h; this file supplies the fake and the seam.

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/qhy/qhy_focuser_driver.h>
#include <alpacacore/vendor/qhy/qhy_qfocuser_protocol_wrapper.h>

#include <atomic>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "../src/catalog/builtin_descriptors.h"
#include "catch2_compat.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_qhy_qfocuser.h"
#include "fake_usb_serial_tree.h"
#include "qhy_mutex_watch.h"

namespace {

using Info = alpacacore::vendor::qhy::QFocuserConnectionConfig;

using Fake = alpacacore::test::FakeQhyQFocuser;

Info endpoint(const std::string& path) {
    Info config;
    config.serial_port = path;
    return config;
}

Info spawn(std::unique_ptr<Fake>& fake) {
    // No ok() check as the socket fakes have: PtyPair throws from the fake's
    // constructor when the pty cannot be set up (fake_pty_write.h, #387).
    auto next = std::make_unique<Fake>();
    fake = std::move(next);
    return endpoint(fake->slave_path());
}

// The Q-Focuser's by-id name and sysfs strings (GigaDevice GD32 CDC-ACM, USB 28e9:018a).
constexpr const char* kGd32ById = "usb-GigaDevice_GD32-CDC_ACM_3C8A12B3-if00";

std::string add_qfocuser_port(alpacacore::test::FakeUsbSerialTree& tree, const std::string& node, const Fake& focuser,
                              const std::string& by_id = "") {
    return tree.add_linked_port(node, focuser.slave_path(), "28e9", "GigaDevice", "GD32 USB CDC ACM", by_id);
}

std::string canonical(const std::string& path) { return std::filesystem::canonical(path).string(); }

alpacacore::test::DeferredFactory<Info> make_driver() {
    return [](alpacacore::util::ConnectionResolver<Info> resolver) -> std::unique_ptr<alpacacore::AlpacaDriver> {
        return alpacacore::vendor::qhy::create_qhy_focuser_deferred(0, std::move(resolver));
    };
}

}  // namespace

// Falsified by: qhy_catalog.cpp choosing the explicit port constructor for an empty port.
TEST_CASE("QHY Q-Focuser catalog - an empty serial port resolves an indexed focuser at connect",
          "[qhy][focuser][catalog]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake focuser;
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_qhy_schema(catalog);
    alpacacore::catalog::register_qhy_factory(catalog, tree.roots());

    alpacacore::catalog::DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    auto driver = catalog.create({"qhy", alpacacore::DeviceType::Focuser}, config, 0);
    REQUIRE(driver);
    CHECK_FALSE(driver->get_connected());
    add_qfocuser_port(tree, "ttyACM0", focuser, kGd32ById);

    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(focuser.slave_path()));
    driver->set_connected(false);
}

TEST_CASE("QHY Q-Focuser auto-detect - a failed scan refuses the connect, not construction", "[qhy][focuser][unit]") {
    alpacacore::test::check_deferred_connect_refused<Info>(make_driver(), "nothing answered the auto-detect probe");
}

TEST_CASE("QHY Q-Focuser auto-detect - a first scan failure does not tear down an unopened connection",
          "[qhy][focuser][unit]") {
    auto driver = make_driver()([]() -> Info {
        throw alpacacore::AlpacaException("nothing answered the auto-detect probe",
                                          alpacacore::AlpacaError::NotConnected);
    });
    pthread_mutex_t* firmware_lock = nullptr;
    {
        alpacacore::test::QhyMutexWatch capture;
        (void)driver->get_device_firmware();
        firmware_lock = capture.state_lock;
    }
    REQUIRE(firmware_lock != nullptr);

    alpacacore::test::QhyMutexWatch watch(firmware_lock);
    alpacacore::test::require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    // Teardown would take this lock to discard firmware from a previous connection.
    CHECK(watch.state_lock_entries == 0);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("QHY Q-Focuser auto-detect - resolves at connect and reuses the endpoint", "[qhy][focuser][unit]") {
    std::unique_ptr<Fake> fake;
    alpacacore::test::check_deferred_connect_reuses_endpoint<Info>(make_driver(), [&fake] { return spawn(fake); });
}

TEST_CASE("QHY Q-Focuser auto-detect - re-scans when the resolved endpoint dies", "[qhy][focuser][unit]") {
    std::unique_ptr<Fake> fake;
    alpacacore::test::check_deferred_connect_re_resolves<Info>(make_driver(), [&fake] { return spawn(fake); });
}

TEST_CASE("QHY Q-Focuser auto-detect - the production factory constructs with no hardware", "[qhy][focuser][unit]") {
    {
        // Construction must not scan: a scan at start-up is the #659 bug. The
        // resolver runs only inside Connected=true, which this case never issues.
        std::unique_ptr<alpacacore::AlpacaDriver> driver;
        REQUIRE_NOTHROW(driver = alpacacore::vendor::qhy::create_qhy_focuser_by_index(0, 0));
        REQUIRE(driver != nullptr);
        CHECK_FALSE(driver->get_connected());
    }
}

TEST_CASE("QHY Q-Focuser auto-detect scan - probes GD32 ports by by-id name and by raw node, in scan order",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake by_id_focuser;
    Fake bad_reply_focuser;
    Fake raw_focuser;
    Fake high_port;
    Fake other;                                                    // another vendor's ACM device: never opened
    Fake without_descriptor;
    add_qfocuser_port(tree, "ttyACM3", by_id_focuser, kGd32ById);  // also a raw node: probed once
    bad_reply_focuser.set_reply(1, R"({"idx":1,"version":20231207})");  // no device ID
    add_qfocuser_port(tree, "ttyACM5", bad_reply_focuser);
    add_qfocuser_port(tree, "ttyACM9", raw_focuser);  // a raw node, without a by-id name
    add_qfocuser_port(tree, "ttyACM10", high_port);
    tree.add_linked_port("ttyACM0", other.slave_path(), "2341", "Arduino", "Mega 2560",
                         "usb-Arduino_Mega_2560_7563-if00");
    std::filesystem::create_symlink(without_descriptor.slave_path(), tree.dev() / "ttyACM2");
    std::filesystem::create_symlink(tree.dev() / "ttyACM11", tree.by_id() / "usb-GigaDevice_GD32-CDC_ACM_gone-if00");

    std::atomic<int> probed_ports{0};
    std::atomic<bool> wrong_tag{false};
    std::atomic<int> found{0};
    std::atomic<int> described{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view tag,
                                                                                std::string_view message) {
        if (message.find("(firmware 20231207, board 208)") != std::string_view::npos && message.starts_with("Found ")) {
            ++described;
        } else if (message.starts_with("Found ")) {
            if (tag != "QHY") wrong_tag = true;
            ++found;
        }
        if (message.starts_with("Probing ") && message.ends_with(" for Q-Focuser...")) ++probed_ports;
    });
    const auto ports = alpacacore::vendor::qhy::enumerate_qfocuser_ports(tree.roots());

    REQUIRE(ports.size() == 3);
    CHECK_FALSE(wrong_tag.load());
    CHECK(found.load() == 3);
    CHECK(described.load() == 3);
    CHECK(ports[0].port_path == canonical(by_id_focuser.slave_path()));
    CHECK(ports[0].device_id == kGd32ById);
    CHECK(ports[0].info.firmware == 20231207);
    CHECK(ports[0].info.board_version == 208);
    CHECK(ports[1].port_path == canonical(raw_focuser.slave_path()));
    CHECK(ports[1].device_id.empty());
    CHECK(probed_ports.load() == 4);
    CHECK(by_id_focuser.connects() == 1);
    CHECK(bad_reply_focuser.connects() == 2);
    CHECK(other.commands().empty());
    CHECK(without_descriptor.commands().empty());
    CHECK(ports[2].port_path == canonical(high_port.slave_path()));
    CHECK(high_port.connects() == 1);
}

TEST_CASE(
    "QHY Q-Focuser auto-detect scan - lists a port a connected Q-Focuser holds unprobed, skips one another "
    "device holds",
    "[qhy][focuser][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake connected_focuser;
    Fake other_device;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper connected;
    (void)connected.connect(endpoint(connected_focuser.slave_path()));
    std::string error;
    auto other = alpacacore::util::SerialLink::open(
        other_device.slave_path(), alpacacore::util::SerialClaimKind::Link, "Other mount",
        [](struct termios& tty) { alpacacore::util::make_raw_8n1(tty, B9600); }, &error);
    REQUIRE(other);
    add_qfocuser_port(tree, "ttyACM0", connected_focuser);
    add_qfocuser_port(tree, "ttyACM1", other_device);

    const auto ports = alpacacore::vendor::qhy::enumerate_qfocuser_ports(tree.roots());

    REQUIRE(ports.size() == 1);  // the held sibling keeps its index; the other device's port is not listed
    CHECK(ports[0].port_path == canonical(connected_focuser.slave_path()));
    CHECK(ports[0].info.firmware == 0);  // listed with no I/O
    CHECK(connected_focuser.connects() == 1);
    CHECK(other_device.commands().empty());
}

TEST_CASE("QHY Q-Focuser auto-detect scan - probes the available port after 42 held siblings", "[qhy][focuser][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    constexpr std::size_t held_count = 42;
    std::vector<alpacacore::util::SerialPortClaim> claims;
    for (std::size_t index = 0; index < held_count; ++index) {
        const auto suffix = std::to_string(100 + index);
        const auto port = tree.add_port("held-" + suffix, "28e9", "GigaDevice", "GD32 USB CDC ACM",
                                        "usb-GigaDevice_GD32-CDC_ACM_" + suffix);
        claims.push_back(
            alpacacore::util::SerialPortClaim::acquire(port, alpacacore::util::SerialClaimKind::Link, "QHY Q-Focuser"));
        REQUIRE(claims.back());
    }
    Fake focuser;
    add_qfocuser_port(tree, "ttyACM0", focuser, "usb-GigaDevice_GD32-CDC_ACM_200");

    const auto ports = alpacacore::vendor::qhy::enumerate_qfocuser_ports(tree.roots());
    REQUIRE(ports.size() == held_count + 1);
    for (std::size_t index = 0; index < held_count; ++index) {
        CHECK(ports[index].device_id == "usb-GigaDevice_GD32-CDC_ACM_" + std::to_string(100 + index));
        CHECK(ports[index].info.firmware == 0);
    }
    CHECK(ports.back().port_path == canonical(focuser.slave_path()));
    CHECK(ports.back().info.firmware == 20231207);
    CHECK(focuser.connects() == 1);
}

TEST_CASE("QHY Q-Focuser auto-detect - an empty scan refuses with the auto-detect message", "[qhy][focuser][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    std::string message;
    CHECK(alpacacore::test::error_code_of(
              [&]() { (void)alpacacore::vendor::qhy::resolve_qhy_focuser_by_index(0, tree.roots()); }, &message) ==
          alpacacore::AlpacaError::NotConnected);
    CHECK(message == alpacacore::util::serial_auto_detect_failed_message("QHY Q-Focuser"));
}

TEST_CASE("QHY Q-Focuser auto-detect - an index past the focusers found is InvalidValue", "[qhy][focuser][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake focuser;
    add_qfocuser_port(tree, "ttyACM0", focuser);
    for (const int index : {-1, 1, 2}) {
        CAPTURE(index);
        std::string message;
        CHECK(alpacacore::test::error_code_of(
                  [&]() { (void)alpacacore::vendor::qhy::resolve_qhy_focuser_by_index(index, tree.roots()); },
                  &message) == alpacacore::AlpacaError::InvalidValue);
        CHECK(message == "Focuser index " + std::to_string(index) + " out of range (detected 1)");
    }
}

TEST_CASE("QHY Q-Focuser auto-detect - the by-index factory connects the focuser at its index",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeUsbSerialTree tree;
    Fake first;
    Fake second;
    second.set_position(4321);
    add_qfocuser_port(tree, "ttyACM0", first);
    add_qfocuser_port(tree, "ttyACM1", second);
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser_by_index(0, 1, {}, tree.roots());

    driver->set_connected(true);

    CHECK(driver->get_connected());
    CHECK(driver->get_position() == 4321);
    CHECK(second.connects() == 2);  // its probe, then the connect
    CHECK(first.connects() == 1);   // its probe only
    driver->set_connected(false);
}

TEST_CASE("QHY Q-Focuser auto-detect - the deferred factory refuses an empty resolver", "[qhy][focuser][unit]") {
    alpacacore::test::require_alpaca_error([] { (void)alpacacore::vendor::qhy::create_qhy_focuser_deferred(0, {}); },
                                           alpacacore::AlpacaError::InvalidValue);
}
