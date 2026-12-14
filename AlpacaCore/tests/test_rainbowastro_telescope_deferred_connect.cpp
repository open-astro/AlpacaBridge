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

// Rainbow Astro telescope: auto-detect resolves at connect time, not at construction (issue #659), through the cases
// of deferred_connect_cases.h over the TCP fake; the serial scan's read-only probe and its SynScan echo guard over the
// pty fake, in a FakeUsbSerialTree passed as the scan's roots; and the endpoint claim that keeps two entries of this
// server off one mount's access point.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"
#include "fake_rainbowastro_mount.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace rainbow = alpacacore::vendor::rainbowastro;
using Info = rainbow::ConnectionInfo;
using alpacacore::test::FakeRainbowAstroMount;
using alpacacore::test::FakeRainbowAstroOptions;
using alpacacore::test::FakeTaskClock;

// One clock for the fakes and the drivers of a case; the fake answers the handshake without any clock step.
struct DeferredRig {
    alpacacore::test::HostClockTrustGuard trust{false};
    FakeTaskClock clock;
    std::unique_ptr<FakeRainbowAstroMount> fake;

    Info spawn() {
        auto next = std::make_unique<FakeRainbowAstroMount>(clock);
        REQUIRE(next->ok());
        fake = std::move(next);  // the new fake exists before the old one goes
        return fake->connection_info();
    }

    alpacacore::test::DeferredFactory<Info> make_driver() {
        return
            [this](alpacacore::util::ConnectionResolver<Info> resolver) -> std::unique_ptr<alpacacore::AlpacaDriver> {
                return rainbow::create_rainbowastro_telescope_deferred(0, std::move(resolver), {}, clock);
            };
    }
};

FakeRainbowAstroOptions serial_mount() {
    FakeRainbowAstroOptions options;
    options.transport = FakeRainbowAstroOptions::Transport::Serial;
    return options;
}

std::string canonical(const std::string& path) { return std::filesystem::canonical(path).string(); }

}  // namespace

// Falsified by: rainbowastro_telescope_driver.cpp create_rainbowastro_telescope_deferred() calling the resolver in the
// factory (calls would be 1 before the connect), or connect_locked() swallowing the resolver's refusal.
TEST_CASE("Rainbow Astro telescope auto-detect - a failed scan refuses the connect, not construction",
          "[rainbowastro][telescope][unit]") {
    DeferredRig rig;
    alpacacore::test::check_deferred_connect_refused<Info>(rig.make_driver(), "nothing answered the auto-detect probe");
}

// Falsified by: rainbowastro_telescope_driver.cpp connect_locked() running the resolver on every connect instead of
// reusing the endpoint it resolved (a second scan per reconnect).
TEST_CASE("Rainbow Astro telescope auto-detect - resolves at connect and reuses the endpoint",
          "[rainbowastro][telescope][unit]") {
    DeferredRig rig;
    alpacacore::test::check_deferred_connect_reuses_endpoint<Info>(rig.make_driver(), [&rig] { return rig.spawn(); });
}

// Falsified by: rainbowastro_telescope_driver.cpp connect_locked() keeping a resolved endpoint that no longer answers
// instead of resolving again.
TEST_CASE("Rainbow Astro telescope auto-detect - re-scans when the resolved endpoint dies",
          "[rainbowastro][telescope][unit]") {
    DeferredRig rig;
    alpacacore::test::check_deferred_connect_re_resolves<Info>(rig.make_driver(), [&rig] { return rig.spawn(); });
}

// Falsified by: rainbowastro_telescope_driver.cpp create_rainbowastro_telescope_auto() scanning at construction.
TEST_CASE("Rainbow Astro telescope auto-detect - the production factory constructs with no hardware",
          "[rainbowastro][telescope][unit]") {
    std::unique_ptr<alpacacore::AlpacaDriver> driver;
    REQUIRE_NOTHROW(driver = rainbow::create_rainbowastro_telescope_auto(0, 0));
    REQUIRE(driver != nullptr);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: rainbowastro_protocol_wrapper.cpp probe_rainbowastro_port() sending anything but :AV# at 115200 (an
// :AU#/:AW#/:AR# switch, :SPH#), or skipping the SynScan echo guard (no "KB" in the fake's junk).
TEST_CASE("Rainbow Astro telescope auto-detect - the probe sends the echo guard, then :AV# alone",
          "[rainbowastro][telescope][unit]") {
    FakeTaskClock clock;
    FakeRainbowAstroMount mount(clock, serial_mount());
    REQUIRE(mount.ok());
    const auto firmware = rainbow::probe_rainbowastro_port(mount.slave_path(), 200);
    REQUIRE(firmware.has_value());
    CHECK(*firmware == 260319);
    CHECK(mount.commands() == std::vector<std::string>{":AV#"});
    CHECK(mount.junk().find("KB") != std::string::npos);
    CHECK(mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_protocol_wrapper.cpp probe_rainbowastro_port() going on to :AV# on a port that answered
// the SynScan echo (115200 traffic can wedge a SynScan handset).
TEST_CASE("Rainbow Astro telescope auto-detect - a port that answers the SynScan echo is skipped",
          "[rainbowastro][telescope][unit]") {
    FakeTaskClock clock;
    FakeRainbowAstroMount mount(clock, serial_mount());
    REQUIRE(mount.ok());
    mount.set_answer_synscan_echo(true);
    CHECK_FALSE(rainbow::probe_rainbowastro_port(mount.slave_path(), 200).has_value());
    CHECK(mount.count(":AV#") == 0);
}

// Falsified by: rainbowastro_telescope_driver.cpp resolve_rainbowastro_auto() returning the access point while a
// serial mount answered, counting the SynScan port as a mount (mount index 1 would resolve to it), or answering an
// index past the mounts found with the "found on any serial port" refusal instead of the out-of-range one.
TEST_CASE("Rainbow Astro telescope auto-detect - Auto resolves the FTDI mount, then the access point",
          "[rainbowastro][telescope][unit]") {
    FakeTaskClock clock;
    FakeRainbowAstroMount mount(clock, serial_mount());
    FakeRainbowAstroMount synscan(clock, serial_mount());
    REQUIRE(mount.ok());
    REQUIRE(synscan.ok());
    synscan.set_answer_synscan_echo(true);
    alpacacore::test::FakeUsbSerialTree tree;  // only the ports a section links in

    SECTION("no port: index 0 is the access point, index 1 is refused") {
        const Info info = rainbow::resolve_rainbowastro_auto(0, tree.roots());
        CHECK(info.type == rainbow::ConnectionType::Network);
        CHECK(info.host == "192.168.5.1");
        CHECK(info.tcp_port == 7100);
        CHECK(info.auto_resolved);
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)rainbow::resolve_rainbowastro_auto(1, tree.roots()); },
                                              &message) == static_cast<int>(alpacacore::AlpacaError::NotConnected));
        CHECK(message == "No Rainbow Astro mount found on any serial port.");
    }
    SECTION("a mount and a SynScan handset on FTDI ports") {
        tree.add_by_id_link("usb-FTDI_FT232R_USB_UART_A10001-if00-port0", mount.slave_path());
        tree.add_by_id_link("usb-FTDI_FT232R_USB_UART_A10002-if00-port0", synscan.slave_path());
        const Info info = rainbow::resolve_rainbowastro_auto(0, tree.roots());
        CHECK(info.type == rainbow::ConnectionType::Serial);
        CHECK(info.port_path == canonical(mount.slave_path()));
        CHECK(info.auto_resolved);
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)rainbow::resolve_rainbowastro_auto(1, tree.roots()); },
                                              &message) == static_cast<int>(alpacacore::AlpacaError::NotConnected));
        CHECK(message == "Rainbow Astro mount index 1 out of range (detected 1)");
        CHECK(synscan.count(":AV#") == 0);
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp open_endpoint() leaving info_resolved_ set when the link claim
// refuses a sibling placeholder (a port another Rainbow Astro entry held during the scan, never probed): the next
// connect would retry that port directly and take the first entry's mount at index 1, where a fresh scan finds one
// mount and refuses the index.
TEST_CASE("Rainbow Astro telescope auto-detect - a refused sibling placeholder is scanned again and never reused",
          "[rainbowastro][telescope][unit]") {
    alpacacore::test::HostClockTrustGuard trust{false};
    FakeTaskClock clock;
    FakeRainbowAstroMount first_mount(clock, serial_mount());
    FakeRainbowAstroMount second_mount(clock, serial_mount());
    REQUIRE(first_mount.ok());
    REQUIRE(second_mount.ok());
    alpacacore::test::FakeUsbSerialTree tree;
    tree.add_linked_port("ttyUSB1", first_mount.slave_path(), "0403", "FTDI", "FT232R USB UART");
    const auto roots = tree.roots();
    const auto entry = [&](int index) {
        auto driver = rainbow::create_rainbowastro_telescope_deferred(
            index, [index, roots] { return rainbow::resolve_rainbowastro_auto(index, roots); }, {}, clock);
        rainbow::set_status_poll_paused_for_testing(*driver, true);
        return driver;
    };

    // Entry A takes the only mount at index 0.
    auto a = entry(0);
    a->set_connected(true);
    REQUIRE(a->get_connected());

    // A second mount appears on the lower node. Entry B (index 1) scans [ttyUSB0 probed, ttyUSB1 counted for A] and
    // picks A's port, which the link claim refuses.
    tree.add_linked_port("ttyUSB0", second_mount.slave_path(), "0403", "FTDI", "FT232R USB UART");
    auto b = entry(1);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { b->set_connected(true); }, &message) != 0);
    CHECK_FALSE(b->get_connected());

    // The second mount goes and A lets go: one mount is left, so index 1 is out of range, and B never reaches it.
    REQUIRE(std::filesystem::remove(tree.dev() / "ttyUSB0"));
    a->set_connected(false);
    const int identities = first_mount.count(":AV#");
    CHECK(alpacacore::test::error_code_of([&] { b->set_connected(true); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(message == "Rainbow Astro mount index 1 out of range (detected 1)");
    CHECK_FALSE(b->get_connected());
    CHECK(first_mount.count(":AV#") == identities + 1);  // the scan's probe only, no connect
}

// Falsified by: rainbowastro_protocol_wrapper.cpp open_network_locked() taking a SharedLink claim, or none: the second
// entry would open the access point's only client slot under the first.
TEST_CASE("Rainbow Astro Telescope Driver - a second entry on the same access point is refused",
          "[rainbowastro][telescope][unit]") {
    alpacacore::test::HostClockTrustGuard trust{false};
    FakeTaskClock clock;
    FakeRainbowAstroMount mount(clock);
    REQUIRE(mount.ok());
    auto first = rainbow::create_rainbowastro_telescope(0, mount.connection_info(), {}, clock);
    auto second = rainbow::create_rainbowastro_telescope(1, mount.connection_info(), {}, clock);
    rainbow::set_status_poll_paused_for_testing(*first, true);
    first->set_connected(true);
    REQUIRE(first->get_connected());
    const int identities = mount.count(":AV#");

    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { second->set_connected(true); }, &message) != 0);
    CHECK(message.find("is already in use by another entry on this server") != std::string::npos);
    CHECK_FALSE(second->get_connected());
    CHECK(mount.count(":AV#") == identities);  // nothing reached the mount

    // Once the first lets go, the second connects.
    first->set_connected(false);
    rainbow::set_status_poll_paused_for_testing(*second, true);
    second->set_connected(true);
    CHECK(second->get_connected());
    second->set_connected(false);
}
