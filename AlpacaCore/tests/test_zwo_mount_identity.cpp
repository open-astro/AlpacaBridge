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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/zwo/zwo_mount_identity.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <future>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "pty_responder.h"

namespace {
using namespace std::chrono_literals;
using namespace alpacacore;
using namespace alpacacore::vendor::zwo;
using alpacacore::test::error_code_of;
using alpacacore::test::require_alpaca_error;

using alpacacore::test::wait_until;

// The response timeout of a case whose replies never terminate: each such reply costs it on the wire, in real time
// (#3274). The reply is refused as it was at 500 ms; the timeout's length is not what these cases check.
constexpr int kUnterminatedTimeoutMs = 200;

struct ProbeGate {
    std::mutex mutex;
    std::condition_variable cv;
    bool entered = false;
    bool released = false;

    void block() {
        std::unique_lock lock(mutex);
        entered = true;
        cv.notify_all();
        cv.wait(lock, [&] { return released; });
    }
    bool wait() {
        std::unique_lock lock(mutex);
        return cv.wait_for(lock, 5s, [&] { return entered; });
    }
    void release() {
        std::lock_guard lock(mutex);
        released = true;
        cv.notify_all();
    }
};

// Declare after a future: assertion unwinding releases the responder before joining its caller.
struct ReleaseProbe {
    ProbeGate& gate;
    ~ReleaseProbe() { gate.release(); }
};

struct IdentityRig {
    test::FakeTaskClock clock;
    ProbeGate probe;
    std::atomic<bool> hold_probe{false}, hold_status{false};
    std::atomic<bool> bad_status{false}, bad_ra{false}, bad_dec{false};
    std::mutex mutex;
    std::string identity = "AM5N#";
    std::string serial_number = "012345ABCDEF#";
    std::string pending;
    std::vector<std::string> commands;
    test::FakeMountServer server{[this](const std::string& chunk) { return respond(chunk); }};
    std::unique_ptr<TelescopeDriver> driver;

    std::string respond(const std::string& chunk) {
        std::vector<std::string> frames;
        {
            std::lock_guard lock(mutex);
            pending += chunk;
            for (auto end = pending.find('#'); end != std::string::npos; end = pending.find('#')) {
                frames.push_back(pending.substr(0, end + 1));
                commands.push_back(frames.back());
                pending.erase(0, end + 1);
            }
        }
        std::string reply;
        for (const auto& command : frames) {
            if (command == ":GVP#") {
                if (hold_probe.load()) probe.block();
                std::lock_guard lock(mutex);
                reply += identity;
            } else if (command == ":GMA#") {
                std::lock_guard lock(mutex);
                reply += serial_number;
            } else if (command == ":GU#") {
                if (hold_status.load()) probe.block();
                reply += bad_status.load() ? "e1#" : "NG#";
            } else if (command == ":GR#")
                reply += bad_ra.load() ? "bad#" : "12:00:00#";
            else if (command == ":GD#")
                reply += bad_dec.load() ? "bad#" : "+45*00:00#";
            else if (command == ":GA#")
                reply += "+45*00:00#";
            else if (command == ":GZ#")
                reply += "180*00:00#";
            else if (command == ":Ggr#")
                reply += "0.5#";
            else if (command == ":GMGE#")
                reply += "+30*00:00&+100*00:00#";
            else if (command == ":GMTI#" || command == ":GL#" || command == ":GC#")
                reply += "bad#";
            else if (command == ":Gps#")
                reply += "e1#";
            else if (command.starts_with(":S"))
                reply += "1#";
            else
                reply += "0#";
        }
        return reply;
    }

    ConnectionInfo info(int response_timeout_ms = 500) const {
        ConnectionInfo info;
        info.type = ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = server.port();
        info.response_timeout_ms = response_timeout_ms;
        return info;
    }
    void make_driver(const ConnectionInfo& info, bool sync_time = false) {
        driver = create_zwo_telescope_with_site(0, info, 30.0, -100.0, 20.0, sync_time, clock);
    }
    void set_identity(std::string reply) {
        std::lock_guard lock(mutex);
        identity = std::move(reply);
    }
    void set_serial(std::string reply) {
        std::lock_guard lock(mutex);
        serial_number = std::move(reply);
    }
    std::vector<std::string> received() {
        std::lock_guard lock(mutex);
        return commands;
    }
    int probes() {
        const auto copy = received();
        return static_cast<int>(std::count(copy.begin(), copy.end(), ":GVP#"));
    }
    void tick() {
        REQUIRE(clock.wait_for_waiters(1, 5s));
        clock.advance(250ms);
        REQUIRE(clock.wait_for_woken_settled(5s));
    }
    ~IdentityRig() {
        probe.release();
        driver.reset();
    }
};
// One discovery input: the pty mount as a ZWO port in a fake USB tree, or the rig's loopback server as the Wi-Fi
// endpoint. The other transport is absent (no serial ports, or a Wi-Fi port nothing listens on).
struct DiscoveryInputs {
    static constexpr const char* kById = "usb-ZWO_Systems_ZWO_Device_123456-if00";
    test::FakeUsbSerialTree tree;
    ZwoWifiTarget wifi{"127.0.0.1", 1};
    DiscoveryInputs(bool serial, const test::PtyResponder& tty, int tcp_port) {
        if (serial)
            tree.add_linked_port("ttyACM0", tty.slave_path(), "03c3", "ZWO Systems", "ZWO Device", kById);
        else
            wifi.port = tcp_port;
    }
    std::vector<ZWODeviceInfo> enumerate(int probe_timeout_ms) const {
        return enumerate_zwo_mounts(probe_timeout_ms, tree.roots(), wifi);
    }
};
}  // namespace

TEST_CASE("ZWO mount identity connects every listed model on TCP and serial", "[zwo][telescope][identity][issue1523]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    const bool serial = GENERATE(false, true);
    test::PtyResponder tty([&](const std::string& command) { return rig.respond(command); });
    auto info = rig.info();
    if (serial) {
        info.type = ConnectionType::Serial;
        info.port_path = tty.slave_path();
    }
    for (const auto& model : {"AM3", "AM3N", "AM5", "AM5N", "AM7"}) {
        for (const bool whitespace : {false, true}) {
            CAPTURE(serial, model, whitespace);
            rig.set_identity(whitespace ? " \t\r\n" + std::string(model) + " \t\r\n#" : std::string(model) + "#");
            ZWOMountProtocolWrapper protocol;
            REQUIRE(protocol.connect(info));
            CHECK(protocol.get_mount_info() == model);
            protocol.disconnect();
            if (serial) CHECK_FALSE(util::is_serial_port_in_use(tty.slave_path()));
            auto driver = create_zwo_telescope_with_site(0, info, 30.0, -100.0, 20.0, false, rig.clock);
            driver->set_connected(true);
            CHECK(driver->get_connected());
            CHECK(driver->get_name() == "ZWO " + std::string(model));
            CHECK(driver->get_right_ascension() == 12.0);
            // Reuse this fake serial stream only after its initial poll has finished replying.
            REQUIRE(rig.clock.wait_for_waiters(1, 5s));
            driver.reset();
            if (serial) CHECK_FALSE(util::is_serial_port_in_use(tty.slave_path()));
        }
    }
}

TEST_CASE("ZWO mount identity rejects empty, error and unterminated replies", "[zwo][telescope][identity][issue1523]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    for (const auto& reply : {"#", " \t\r\n#", "e1#", "AM5", ""}) {
        CAPTURE(reply);
        rig.set_identity(reply);
        ZWOMountProtocolWrapper protocol;
        REQUIRE(protocol.connect(rig.info(kUnterminatedTimeoutMs)));
        require_alpaca_error([&] { (void)protocol.get_mount_info(); }, AlpacaError::DriverException);
        protocol.disconnect();
    }
}

TEST_CASE("ZWO refused identity quotes the reply with control bytes replaced",
          "[zwo][telescope][identity][issue1523]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    rig.set_identity("OnStep\x01\x1b[31mX#");
    rig.set_serial("not-a-serial#");
    rig.make_driver(rig.info());
    try {
        rig.driver->set_connected(true);
        FAIL("Expected AlpacaException");
    } catch (const AlpacaException& error) {
        const std::string what = error.what();
        CHECK(what.find("'OnStep??[31mX'") != std::string::npos);
        CHECK(what.find('\x1b') == std::string::npos);
        CHECK(what.find("check the configured serial port or host") != std::string::npos);
    }
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("ZWO refused identity leaves no writes and permits corrected endpoint retry",
          "[zwo][telescope][identity][issue1523]") {
    const bool serial = GENERATE(false, true);
    const bool asynchronous = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    test::PtyResponder tty([&](const std::string& command) { return rig.respond(command); });
    auto info = rig.info();
    if (serial) {
        info.type = ConnectionType::Serial;
        info.port_path = tty.slave_path();
    }
    auto driver = create_zwo_telescope_with_site(0, info, 30.0, -100.0, 20.0, true, rig.clock);
    rig.set_identity("OnStep#");
    rig.set_serial("not-a-serial#");
    if (asynchronous) {
        driver->connect();
        REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
        CHECK_FALSE(driver->get_last_connect_error().empty());
    } else {
        require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    }
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    const auto commands = rig.received();
    CHECK(commands == std::vector<std::string>{":GVP#", ":GMA#"});
    if (serial) CHECK_FALSE(util::is_serial_port_in_use(tty.slave_path()));

    rig.set_identity("AM5N#");
    rig.set_serial("012345ABCDEF#");
    if (asynchronous) {
        driver->connect();
        REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
        CHECK(driver->get_last_connect_error().empty());
    } else
        driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(rig.probes() == 2);
}

TEST_CASE("ZWO blocked identity keeps operational calls offline and configuration off the wire",
          "[zwo][telescope][identity][issue1523]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    auto info = rig.info();
    info.response_timeout_ms = 5000;
    rig.make_driver(info, true);
    rig.set_identity("e1#");
    rig.hold_probe.store(true);
    rig.driver->connect();
    ReleaseProbe release{rig.probe};
    REQUIRE(rig.probe.wait());
    auto calls = test::async_running([&] {
        std::vector<int> errors;
        errors.push_back(error_code_of([&] { (void)rig.driver->get_right_ascension(); }));
        errors.push_back(error_code_of([&] { (void)rig.driver->get_tracking(); }));
        errors.push_back(error_code_of([&] { rig.driver->command_blind(":Q", false); }));
        errors.push_back(error_code_of([&] { rig.driver->command_bool(":RAWBOOL", false); }));
        errors.push_back(error_code_of([&] { rig.driver->command_string(":RAWSTRING", false); }));
        rig.driver->set_site_latitude(31.0);
        rig.driver->set_site_longitude(-101.0);
        rig.driver->set_site_elevation(42.0);
        rig.driver->set_utc_date(std::chrono::system_clock::now());
        rig.driver->set_target_right_ascension(6.0);
        rig.driver->set_target_declination(20.0);
        return errors;
    });
    ReleaseProbe release_calls{rig.probe};
    // Under each bounded wait of the driver (1 s and more), and the probe is held for up to 5 s.
    const bool while_held = calls.wait_for(800ms) == std::future_status::ready;
    if (!while_held) rig.probe.release();
    REQUIRE(while_held);
    for (const auto code : calls.get()) CHECK(code == AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_state().empty());
    CHECK(rig.received() == std::vector<std::string>{":GVP#"});
    rig.probe.release();
    REQUIRE(wait_until([&] { return !rig.driver->get_connecting(); }));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.received() == std::vector<std::string>{":GVP#"});
}

TEST_CASE("ZWO disconnect racing a delayed identity cannot leave a connected telescope",
          "[zwo][telescope][identity][issue1523]") {
    const bool async_connect = GENERATE(false, true);
    const bool async_disconnect = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    auto info = rig.info();
    info.response_timeout_ms = 5000;
    rig.make_driver(info);
    rig.hold_probe.store(true);
    auto connect = std::async(std::launch::async, [&] {
        return error_code_of([&] {
            if (async_connect)
                rig.driver->connect();
            else
                rig.driver->set_connected(true);
        });
    });
    ReleaseProbe release_connect{rig.probe};
    REQUIRE(rig.probe.wait());
    std::promise<void> disconnect_started;
    auto started = disconnect_started.get_future();
    auto disconnect = std::async(std::launch::async, [&] {
        disconnect_started.set_value();
        if (async_disconnect)
            rig.driver->disconnect();
        else
            rig.driver->set_connected(false);
    });
    ReleaseProbe release_disconnect{rig.probe};
    REQUIRE(started.wait_for(1s) == std::future_status::ready);
    if (async_connect || async_disconnect) {
        REQUIRE(disconnect.wait_for(1s) == std::future_status::ready);
        disconnect.get();
    } else {
        CHECK(disconnect.wait_for(50ms) == std::future_status::timeout);
    }
    rig.probe.release();
    REQUIRE(connect.wait_for(5s) == std::future_status::ready);
    (void)connect.get();  // A cancelled handshake may fail, but it must never resurrect the link.
    if (!async_connect && !async_disconnect) {
        REQUIRE(disconnect.wait_for(5s) == std::future_status::ready);
        disconnect.get();
    }
    REQUIRE(wait_until([&] { return !rig.driver->get_connecting(); }));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_state().empty());
}

TEST_CASE("ZWO lost link reprobes identity but redundant Connected true does not",
          "[zwo][telescope][identity][issue1523]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    rig.make_driver(rig.info());
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    REQUIRE(rig.probes() == 1);
    rig.set_identity("e1#");
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    CHECK(rig.probes() == 1);

    REQUIRE(rig.clock.wait_for_waiters(1, 5s));
    REQUIRE(rig.server.drop_connections());
    rig.tick();
    REQUIRE(wait_until([&] { return !rig.driver->get_connected(); }));
    const auto before = rig.received().size();
    require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.probes() == 2);
    const auto after = rig.received();
    REQUIRE(after.size() == before + 1);
    CHECK(after.back() == ":GVP#");
}

TEST_CASE("ZWO verified identity survives unavailable initial telemetry and recovers",
          "[zwo][telescope][identity][issue1523]") {
    const int failed_read = GENERATE(0, 1, 2);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    rig.make_driver(rig.info());
    rig.bad_status.store(failed_read == 0);
    rig.bad_ra.store(failed_read == 1);
    rig.bad_dec.store(failed_read == 2);
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    CHECK(error_code_of([&] { (void)rig.driver->get_right_ascension(); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)rig.driver->get_declination(); }) == AlpacaError::DriverException);
    rig.bad_status.store(false);
    rig.bad_ra.store(false);
    rig.bad_dec.store(false);
    rig.tick();
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_right_ascension() == 12.0);
    CHECK(rig.driver->get_declination() == 45.0);
    CHECK(rig.probes() == 1);
}

TEST_CASE("ZWO reconnect refuses a different mount serial and retains the original identity",
          "[zwo][telescope][identity][issue1581]") {
    const bool asynchronous = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    rig.make_driver(rig.info(), true);
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    REQUIRE(rig.server.drop_connections());
    rig.tick();
    REQUIRE(wait_until([&] { return !rig.driver->get_connected(); }));

    rig.set_serial("FEDCBA543210#");
    for (int attempt = 0; attempt < 2; ++attempt) {
        const auto before = rig.received().size();
        std::string message;
        if (asynchronous) {
            rig.driver->connect();
            REQUIRE(wait_until([&] { return !rig.driver->get_connecting(); }));
            message = rig.driver->get_last_connect_error();
        } else {
            try {
                rig.driver->set_connected(true);
            } catch (const AlpacaException& error) {
                CHECK(error.error_code() == AlpacaError::DriverException);
                message = error.what();
            }
        }
        CHECK(message.find("different mount") != std::string::npos);
        CHECK(message.find("restart") != std::string::npos);
        CHECK(message.find("012345ABCDEF") == std::string::npos);
        CHECK(message.find("FEDCBA543210") == std::string::npos);
        REQUIRE_FALSE(rig.driver->get_connected());
        CHECK(rig.driver->get_device_state().empty());
        const auto commands = rig.received();
        CHECK(std::vector<std::string>(commands.begin() + before, commands.end()) ==
              std::vector<std::string>{":GVP#", ":GMA#"});
        MountIdentityClaim other;
        CHECK_NOTHROW(other.claim("FEDCBA543210", true, 9));
    }

    rig.set_serial("012345abcdef#");
    rig.driver->connect();
    REQUIRE(wait_until([&] { return !rig.driver->get_connecting(); }));
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_last_connect_error().empty());
}

TEST_CASE("ZWO Disconnect preserves the admitted serial until driver recreation",
          "[zwo][telescope][identity][issue1581]") {
    const bool asynchronous = GENERATE(false, true);
    const bool serial = GENERATE(false, true);
    CAPTURE(asynchronous, serial);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    test::PtyResponder tty([&](const std::string& chunk) { return rig.respond(chunk); });
    auto info = rig.info();
    if (serial) {
        info.type = ConnectionType::Serial;
        info.port_path = tty.slave_path();
    }
    rig.make_driver(info);
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    REQUIRE(rig.clock.wait_for_waiters(1, 5s));
    if (asynchronous) {
        rig.driver->disconnect();
        REQUIRE(wait_until([&] { return !rig.driver->get_connecting(); }));
    } else {
        rig.driver->set_connected(false);
    }
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.set_serial("FEDCBA543210#");
    for (int attempt = 0; attempt < 2; ++attempt) {
        rig.driver->set_connected(false);
        CHECK(error_code_of([&] { rig.driver->set_connected(true); }) == AlpacaError::DriverException);
        REQUIRE_FALSE(rig.driver->get_connected());
        if (serial) CHECK_FALSE(util::is_serial_port_in_use(tty.slave_path()));
    }
    rig.set_serial("012345abcdef#");
    CHECK_NOTHROW(rig.driver->set_connected(true));
    REQUIRE(rig.driver->get_connected());
    // Identity retention is under test, not a late poll reply crossing a recreated serial session.
    REQUIRE(rig.clock.wait_for_waiters(1, 5s));
    rig.driver.reset();
    rig.set_serial("FEDCBA543210#");
    rig.make_driver(info);
    CHECK_NOTHROW(rig.driver->set_connected(true));
    CHECK(rig.driver->get_connected());
    rig.driver.reset();  // The driver must close before its PTY responder dies.
}

TEST_CASE("ZWO serial telemetry loss cannot rebind to a different mount at the same port",
          "[zwo][telescope][identity][serial][issue1581]") {
    IdentityRig rig;
    test::PtyResponder tty([&](const std::string& chunk) { return rig.respond(chunk); });
    auto info = rig.info();
    info.type = ConnectionType::Serial;
    info.port_path = tty.slave_path();
    rig.make_driver(info);
    rig.driver->set_connected(true);
    REQUIRE(rig.driver->get_connected());
    rig.bad_status.store(true);
    rig.tick();
    rig.tick();
    rig.tick();
    CHECK(rig.driver->get_connected());
    REQUIRE_FALSE(rig.driver->get_link_fault().empty());
    REQUIRE(rig.clock.wait_for_waiters(1, 5s));
    rig.clock.advance(31s);
    REQUIRE(rig.clock.wait_for_woken_settled(5s));
    REQUIRE(wait_until([&] { return !rig.driver->get_connected(); }));
    rig.bad_status.store(false);
    rig.set_serial("FEDCBA543210#");
    const auto before = rig.received().size();
    CHECK(error_code_of([&] { rig.driver->set_connected(true); }) == AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_connected());
    const auto commands = rig.received();
    CHECK(std::vector<std::string>(commands.begin() + before, commands.end()) ==
          std::vector<std::string>{":GVP#", ":GMA#"});
    CHECK_FALSE(util::is_serial_port_in_use(tty.slave_path()));
    rig.set_serial("012345ABCDEF#");
    CHECK_NOTHROW(rig.driver->set_connected(true));
    CHECK(rig.driver->get_connected());
    rig.driver.reset();
}

TEST_CASE("ZWO transport loss during identity fails the fresh connection", "[zwo][telescope][identity][issue1523]") {
    const bool after_identity = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    auto info = rig.info();
    info.response_timeout_ms = 5000;
    rig.make_driver(info);
    rig.hold_probe.store(!after_identity);
    rig.hold_status.store(after_identity);
    auto connect =
        std::async(std::launch::async, [&] { return error_code_of([&] { rig.driver->set_connected(true); }); });
    ReleaseProbe release{rig.probe};
    REQUIRE(rig.probe.wait());
    // Zero wait still shuts down the socket; its blocked handler is released below.
    (void)rig.server.drop_connections(0ms);
    rig.probe.release();
    REQUIRE(connect.wait_for(5s) == std::future_status::ready);
    CHECK(connect.get() != 0);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_state().empty());
    MountIdentityClaim retry;
    CHECK_NOTHROW(retry.claim("012345ABCDEF", true, 9));
    CHECK(rig.probes() == 1);
    if (!after_identity) CHECK(rig.received() == std::vector<std::string>{":GVP#"});
}

TEST_CASE("ZWO failed identity admission does not pin a mount serial", "[zwo][telescope][identity][issue1581]") {
    const bool duplicate = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    MountIdentityClaim owner;
    if (duplicate)
        owner.claim("012345ABCDEF", true, 7);
    else
        rig.set_serial("e1#");
    rig.make_driver(rig.info());
    CHECK(error_code_of([&] { rig.driver->set_connected(true); }) == AlpacaError::DriverException);
    REQUIRE_FALSE(rig.driver->get_connected());
    owner.reset();
    rig.set_serial("FEDCBA543210#");
    CHECK_NOTHROW(rig.driver->set_connected(true));
    CHECK(rig.driver->get_connected());
}

TEST_CASE("ZWO initialization failure after identity admission retains the serial but releases ownership",
          "[zwo][telescope][identity][issue1581]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    rig.make_driver(rig.info());
    rig.hold_status.store(true);
    auto connect =
        std::async(std::launch::async, [&] { return error_code_of([&] { rig.driver->set_connected(true); }); });
    ReleaseProbe release{rig.probe};
    REQUIRE(rig.probe.wait());
    (void)rig.server.drop_connections(0ms);
    rig.probe.release();
    REQUIRE(connect.wait_for(5s) == std::future_status::ready);
    CHECK(connect.get() == AlpacaError::DriverException);
    REQUIRE_FALSE(rig.driver->get_connected());
    {
        MountIdentityClaim other;
        CHECK_NOTHROW(other.claim("012345ABCDEF", true, 9));
    }
    rig.hold_status.store(false);
    rig.set_serial("FEDCBA543210#");
    CHECK(error_code_of([&] { rig.driver->set_connected(true); }) == AlpacaError::DriverException);
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.set_serial("012345ABCDEF#");
    CHECK_NOTHROW(rig.driver->set_connected(true));
    CHECK(rig.driver->get_connected());
}

TEST_CASE("ZWO mount serial identity requires a fresh normalized twelve-hex reply",
          "[zwo][telescope][identity][issue1523]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    ZWOMountProtocolWrapper protocol;
    REQUIRE(protocol.connect(rig.info(kUnterminatedTimeoutMs)));
    for (const auto* reply : {"012345ABCDEF#", "012345abcdef#", " \t012345aBcDeF \r\n#"}) {
        rig.set_serial(reply);
        CHECK(protocol.get_mount_serial_number() == "012345ABCDEF");
    }
    for (const auto* reply : {"#", "0#", "e1#", "AM5#", "012345ABCDE#", "012345ABCDEFG#", "012345ABCDEG#",
                              "01234 5ABCDE#", "012345\rABCDEF#", "012345\nABCDEF#", "012345ABCDEF", ""}) {
        CAPTURE(reply);
        rig.set_serial(reply);
        require_alpaca_error([&] { (void)protocol.get_mount_serial_number(); }, AlpacaError::DriverException);
    }
}

TEST_CASE("ZWO discovery probes accept terminated models with a valid serial on serial and TCP",
          "[zwo][telescope][identity][discovery][issue1581]") {
    const bool serial = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    test::PtyResponder tty([&](const std::string& chunk) { return rig.respond(chunk); });
    const DiscoveryInputs inputs(serial, tty, rig.server.port());
    for (const auto* model : {"AM3", "AM3N", "AM5", "AM5N", "AM7", "AM9"}) {
        for (const bool whitespace : {false, true}) {
            CAPTURE(serial, model, whitespace);
            rig.set_identity(whitespace ? " \t\r\n" + std::string(model) + " \t\r\n#" : std::string(model) + "#");
            const auto found = inputs.enumerate(5000);
            REQUIRE(found.size() == 1);
            CHECK(found.front().model_name == model);
            CHECK(found.front().type == (serial ? ConnectionType::Serial : ConnectionType::Network));
            CHECK(found.front().port_path == (serial ? tty.slave_path() : ""));
            CHECK(found.front().host == (serial ? "" : "127.0.0.1"));
            if (!serial) CHECK(found.front().tcp_port == rig.server.port());
            CHECK(found.front().label == (serial ? DiscoveryInputs::kById : "WiFi AP"));
            if (serial) CHECK_FALSE(util::is_serial_port_in_use(tty.slave_path()));
        }
    }
    std::vector<std::string> expected;
    for (int i = 0; i < 12; ++i) {
        expected.push_back(":GVP#");
        expected.push_back(":GMA#");
    }
    CHECK(rig.received() == expected);
}

TEST_CASE("ZWO discovery probes reject malformed and unterminated models and permit retry",
          "[zwo][telescope][identity][discovery][issue1581]") {
    const bool serial = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    test::PtyResponder tty([&](const std::string& chunk) { return rig.respond(chunk); });
    const DiscoveryInputs inputs(serial, tty, rig.server.port());
    for (const auto* reply : {"AM5", "", "#", "e1#"}) {
        CAPTURE(serial, reply);
        rig.set_identity(reply);
        const auto start = std::chrono::steady_clock::now();
        CHECK(inputs.enumerate(300).empty());
        CHECK(std::chrono::steady_clock::now() - start < 3s);
        if (serial) CHECK_FALSE(util::is_serial_port_in_use(tty.slave_path()));
        rig.set_identity("AM5#");
        const auto retry = inputs.enumerate(5000);
        REQUIRE(retry.size() == 1);
        CHECK(retry.front().model_name == "AM5");
    }
}

TEST_CASE("ZWO unavailable serial identity refuses before writes and permits retry",
          "[zwo][telescope][identity][issue1523]") {
    const bool asynchronous = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    rig.make_driver(rig.info(), true);
    rig.set_serial("e1#");
    if (asynchronous) {
        rig.driver->connect();
        REQUIRE(wait_until([&] { return !rig.driver->get_connecting(); }));
        CHECK_FALSE(rig.driver->get_last_connect_error().empty());
    } else {
        require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    }
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_state().empty());
    CHECK(rig.received() == std::vector<std::string>{":GVP#", ":GMA#"});
    rig.set_serial("012345ABCDEF#");
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
}

TEST_CASE("ZWO discovery passes a foreign serial device and lists a serial mount ahead of Wi-Fi",
          "[zwo][telescope][identity][discovery][issue1581]") {
    IdentityRig network, serial;
    REQUIRE(network.server.ok());
    serial.set_identity("AM7#");
    test::PtyResponder tty([&](const std::string& chunk) { return serial.respond(chunk); });
    test::PtyResponder foreign([](const std::string&) { return std::string("OnStep#"); });
    test::FakeUsbSerialTree tree;
    tree.add_linked_port("ttyACM0", foreign.slave_path(), "03c3", "ZWO Systems", "ZWO Device");
    tree.add_linked_port("ttyACM1", tty.slave_path(), "03c3", "ZWO Systems", "ZWO Device");
    const auto found = enumerate_zwo_mounts(5000, tree.roots(), ZwoWifiTarget{"127.0.0.1", network.server.port()});
    REQUIRE(found.size() == 2);
    CHECK(found[0].model_name == "AM7");
    CHECK(found[0].type == ConnectionType::Serial);
    CHECK(found[0].port_path == tty.slave_path());
    CHECK(found[1].model_name == "AM5N");
    CHECK(found[1].label == "WiFi AP");
    CHECK(found[1].tcp_port == network.server.port());
    CHECK_FALSE(util::is_serial_port_in_use(tty.slave_path()));
    CHECK_FALSE(util::is_serial_port_in_use(foreign.slave_path()));
}

TEST_CASE("ZWO duplicate mount identity refuses before configuration and permits retry",
          "[zwo][telescope][identity][issue1523]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    MountIdentityClaim automatic;
    automatic.claim("012345ABCDEF", true, 7);
    rig.make_driver(rig.info(), true);
    rig.set_serial("012345abcdef#");
    require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.received() == std::vector<std::string>{":GVP#", ":GMA#"});
    automatic.reset();
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
}

TEST_CASE("ZWO mount identity claims release on disconnect loss and destruction",
          "[zwo][telescope][identity][issue1523]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    rig.make_driver(rig.info());
    rig.driver->set_connected(true);
    MountIdentityClaim automatic;
    require_alpaca_error([&] { automatic.claim("012345ABCDEF", true, 9); }, AlpacaError::DriverException);
    SECTION("disconnect") { rig.driver->set_connected(false); }
    SECTION("transport loss") {
        REQUIRE(rig.server.drop_connections());
        rig.tick();
        REQUIRE(wait_until([&] { return !rig.driver->get_connected(); }));
    }
    SECTION("destruction") { rig.driver.reset(); }
    CHECK_NOTHROW(automatic.claim("012345ABCDEF", true, 9));
}

TEST_CASE("ZWO identity I/O fence rejects an older admitted call on an unverified replacement link",
          "[zwo][telescope][identity][issue1523]") {
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    ZWOMountProtocolWrapper protocol(true);
    REQUIRE(protocol.connect(rig.info()));
    for (int session = 0; session < 2; ++session) {
        CAPTURE(session);
        const auto before = rig.received();
        require_alpaca_error([&] { (void)protocol.send_command(":Sguard"); }, AlpacaError::NotConnected);
        require_alpaca_error([&] { (void)protocol.send_command(":GVP#:Sguard#"); }, AlpacaError::NotConnected);
        require_alpaca_error([&] { protocol.send_command_blind(":Q"); }, AlpacaError::NotConnected);
        CHECK(rig.received() == before);
        CHECK(protocol.get_mount_info() == "AM5N");
        CHECK(protocol.get_mount_serial_number() == "012345ABCDEF");
        protocol.finish_identity_check();
        CHECK(protocol.send_command(":Sguard") == "1");

        std::promise<void> release;
        auto admitted = release.get_future();
        auto old_call = std::async(std::launch::async, [&] {
            if (admitted.wait_for(5s) != std::future_status::ready) return -1;
            return error_code_of([&] { protocol.send_command_blind(":Sguard"); });
        });
        protocol.disconnect();
        const bool reconnected = protocol.connect(rig.info());
        const auto before_old_call = rig.received();
        release.set_value();
        REQUIRE(reconnected);
        REQUIRE(old_call.wait_for(5s) == std::future_status::ready);
        CHECK(old_call.get() == AlpacaError::NotConnected);
        CHECK(rig.received() == before_old_call);
    }
}

// #2204: Decision 0017 rule 8 still refuses the wrong device, but through :GMA#, not a model list.
// Falsified by: zwo_mount_protocol_wrapper.cpp get_mount_info() refusing a model that is_zwo_mount_model() omits.
TEST_CASE("ZWO unlisted model connects as ZWO Telescope and logs the model it reported (#2204)",
          "[zwo][telescope][identity]") {
    const bool serial = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    test::PtyResponder tty([&](const std::string& chunk) { return rig.respond(chunk); });
    auto info = rig.info();
    if (serial) {
        info.type = ConnectionType::Serial;
        info.port_path = tty.slave_path();
    }
    std::vector<std::string> warnings;
    const auto previous_sink = logging::get_log_sink();
    logging::set_log_sink([&](logging::LogLevel level, std::string_view component, std::string_view message) {
        if (level == logging::LogLevel::Warn && component == "ZWO") warnings.emplace_back(message);
    });
    rig.set_identity("AM9#");
    rig.make_driver(info);
    rig.driver->set_connected(true);
    logging::set_log_sink(previous_sink);
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_name() == "ZWO Telescope");
    CHECK(std::any_of(warnings.begin(), warnings.end(),
                      [](const std::string& line) { return line.find("AM9") != std::string::npos; }));
}

// #2204: with the model list gone, the serial check is what keeps a foreign device from being driven.
// Falsified by: zwo_telescope_driver.cpp connect sequence skipping get_mount_serial_number().
TEST_CASE("ZWO device with a valid identity but no valid serial is refused and sees no write (#2204)",
          "[zwo][telescope][identity]") {
    const bool serial = GENERATE(false, true);
    IdentityRig rig;
    REQUIRE(rig.server.ok());
    test::PtyResponder tty([&](const std::string& chunk) { return rig.respond(chunk); });
    auto info = rig.info();
    if (serial) {
        info.type = ConnectionType::Serial;
        info.port_path = tty.slave_path();
    }
    rig.set_identity("AM9#");
    rig.set_serial("000#");
    rig.make_driver(info, true);
    try {
        rig.driver->set_connected(true);
        FAIL("Expected AlpacaException");
    } catch (const AlpacaException& error) {
        CHECK(std::string(error.what()).find("'AM9'") != std::string::npos);
    }
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.received() == std::vector<std::string>{":GVP#", ":GMA#"});
}

// #2204: Auto must not stop at a device that answers :GVP# but cannot prove it is a ZWO mount.
// Falsified by: zwo_mount_protocol_wrapper.cpp probe_serial_mount() and probe_network_mount() skipping the :GMA# query.
TEST_CASE("ZWO discovery moves past a candidate with no valid serial (#2204)",
          "[zwo][telescope][identity][discovery]") {
    IdentityRig foreign;
    IdentityRig mount;
    REQUIRE(foreign.server.ok());
    REQUIRE(mount.server.ok());
    foreign.set_identity("OnStep#");
    foreign.set_serial("0#");
    mount.set_identity("AM3N#");
    test::PtyResponder foreign_tty([&](const std::string& chunk) { return foreign.respond(chunk); });
    test::FakeUsbSerialTree tree;
    tree.add_linked_port("ttyACM0", foreign_tty.slave_path(), "03c3", "ZWO Systems", "ZWO Device");
    const auto found = enumerate_zwo_mounts(5000, tree.roots(), ZwoWifiTarget{"127.0.0.1", mount.server.port()});
    REQUIRE(found.size() == 1);
    CHECK(found.front().model_name == "AM3N");
    CHECK(found.front().label == "WiFi AP");
}
