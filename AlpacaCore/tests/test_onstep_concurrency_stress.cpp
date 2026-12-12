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

// Connect/disconnect/operate concurrency stress for the OnStep telescope
// driver, mirroring the SynScan/iOptron [stress] coverage (audit 3.0.1
// follow-up). The driver connects over USB serial or over the network
// (ConnectionType::Network, #2220; see .github/instructions/onstep.instructions.md),
// and this suite drives it into the CONNECTED state over the network link,
// against a loopback FakeMountServer, without real hardware. The fake (AcceptingOnStep)
// answers what the driver asks and accepts a GOTO, so a slew really goes out
// (#1762). The driver has no slew or pulse-guide thread: a GOTO and a pulse
// guide are one command each (the mount times the pulse). Its background work
// is two util::AsyncOperation slots, the MoveAxis re-send (#1378) and the
// Park/FindHome tail that waits for a moving mount to stop (#1430), and those
// are what the cases below keep running against connect, disconnect and
// destruction. Operations racing a disconnect are EXPECTED to throw; what must
// never happen is a crash, hang, or TSan report.

#include <alpacacore/focuser_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/vendor/onstep/onstep_focuser_driver.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <alpacacore/vendor/onstep/onstep_rotator_driver.h>
#include <alpacacore/vendor/onstep/onstep_switch_driver.h>
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <initializer_list>
#include <memory>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_pty_write.h"
#include "onstep_controller.h"
#include "rotator_sync_offset_test_dir.h"
#include "telescope_settle_time_stress.h"

using alpacacore::AlpacaDriver;

namespace {

alpacacore::vendor::onstep::ConnectionInfo onstep_endpoint(int port) {
    alpacacore::vendor::onstep::ConnectionInfo info;
    info.type = alpacacore::vendor::onstep::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = 50;  // dumb canned replies leave some reads to time out — keep that cheap
    return info;
}

// An OnStepX that tracks and accepts a GOTO (:Sr#/:Sd# answer 1, :MS# 0), so
// a slew is not refused at the target write as it was under the canned "0#"
// fake (#1762). While a :Mn#-style move runs, :GU# shows the guide move ('g');
// a stop ends it, unless `ignore_stops` (the mount brakes for ever), which
// keeps a Park's background part waiting for the mount to be still. Shared by
// the connections a reconnect opens, so the state is atomic.
struct AcceptingOnStep {
    std::atomic<bool> moving{false};
    std::atomic<bool> ignore_stops{false};
    std::atomic<int> gotos{0};  // :MS# answered "accepted"
    std::atomic<int> moves{0};  // :Mn#/:Ms#/:Me#/:Mw# (MoveAxis and its re-send)
    std::atomic<int> parks{0};  // :hP#

    std::string reply(const std::string& chunk) {
        if (chunk.rfind(":GVP", 0) == 0) return "OnStep#";
        if (chunk.rfind(":GVN", 0) == 0) return "10.23a#";
        if (chunk.rfind(":GXEE", 0) == 0) return "1";
        if (chunk.rfind(":GU", 0) == 0) return moving.load() ? "NpgEW180#" : "NpEW180#";  // tracking, no GOTO
        if (chunk.rfind(":GRa", 0) == 0) return "12:00:00.0000#";
        if (chunk.rfind(":GDe", 0) == 0) return "+45*00:00.000#";
        if (chunk.rfind(":GA", 0) == 0) return "+45*00:00#";
        if (chunk.rfind(":GZ", 0) == 0) return "180*00:00#";
        if (chunk.rfind(":Gt", 0) == 0) return "+40*30#";
        if (chunk.rfind(":Gg", 0) == 0) return "+074*00#";
        if (chunk.rfind(":Gh", 0) == 0) return "-10*#";
        if (chunk.rfind(":Go", 0) == 0) return "90*#";
        if (chunk.rfind(":GL", 0) == 0) return "10:20:30#";
        if (chunk.rfind(":GC", 0) == 0) return "10/28/26#";
        if (chunk.rfind(":GG", 0) == 0) return "+00:00#";
        if (chunk.rfind(":GE", 0) == 0) return "00#";
        if (chunk.rfind(":CM", 0) == 0) return "N/A#";
        if (chunk.rfind(":MS", 0) == 0) {
            ++gotos;
            return "0";  // GOTO accepted (bare digit)
        }
        if (chunk.rfind(":Mg", 0) == 0) return "";  // pulse guide: no reply
        if (chunk.rfind(":M", 0) == 0) {
            ++moves;
            moving = true;
            return "";
        }
        if (chunk.rfind(":Q", 0) == 0) {
            if (!ignore_stops.load()) moving = false;
            return "";
        }
        if (chunk.rfind(":R", 0) == 0 || chunk.rfind(":hC", 0) == 0) return "";
        if (chunk.rfind(":hP", 0) == 0) {
            ++parks;
            return "1";
        }
        if (chunk.rfind(":S", 0) == 0 || chunk.rfind(":h", 0) == 0) return "1";  // :Sr, :Sd, :ST, :SL, :hR ...
        return "0#";
    }
};

void telescope_operate(alpacacore::test::StressCallGuard& guard, AlpacaDriver& d) {
    auto& scope = static_cast<alpacacore::TelescopeDriver&>(d);
    guard([&] { scope.set_target_right_ascension(5.0); });
    guard([&] { scope.set_target_declination(20.0); });
    guard([&] { static_cast<void>(scope.get_target_right_ascension()); });
    guard([&] { static_cast<void>(scope.get_target_declination()); });
    guard([&] { scope.slew_to_target_async(); });
    guard([&] { scope.sync_to_target(); });
    guard([&] { static_cast<void>(scope.get_tracking()); });
    guard([&] { static_cast<void>(scope.get_right_ascension()); });
    guard([&] { static_cast<void>(scope.get_declination()); });
    guard([&] { static_cast<void>(scope.get_slewing()); });
    guard([&] { scope.slew_to_coordinates_async(5.0, 20.0); });
    guard([&] { scope.pulse_guide(0, 50); });
    guard([&] { scope.move_axis(0, 1.0); });  // starts the MoveAxis re-send slot
    guard([&] { scope.park(); });             // stops the move; the Park/FindHome slot waits for it
    guard([&] { scope.unpark(); });
    guard([&] { scope.abort_slew(); });
}

}  // namespace

TEST_CASE("OnStep telescope - concurrent connect/disconnect/slew/pulse stress", "[onstep][telescope][stress]") {
    auto mount = std::make_shared<AcceptingOnStep>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, onstep_endpoint(server.port()));
    // The fake accepts a slew and a MoveAxis, so the storm runs them and not
    // only their refusals (#1762).
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
    CHECK(alpacacore::test::concurrent_slew_settle_time_reads_are_valid(*driver));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.0, 20.0));
    REQUIRE(mount->gotos.load() == 1);
    REQUIRE_NOTHROW(driver->abort_slew());
    REQUIRE_NOTHROW(driver->move_axis(0, 1.0));
    REQUIRE(mount->moves.load() >= 1);

    // open-astro#326: one guard per call, replacing no isolation at all --
    // run_lifecycle_stress wraps the WHOLE callback in one try/catch, so a
    // storm racing a disconnect exercised get_tracking() and skipped the six
    // calls below it, including the async slew and pulse-guide paths this
    // registration exists to storm.
    //
    // The set REPLACES the default {NotConnected}. This registration runs
    // CONNECTED over FakeMountServer, so a live driver's operate callback
    // legitimately throws more than that: InvalidValue and InvalidOperation
    // from a slew or pulse racing a park or another motion, and the shared
    // NotImplemented code where the canned fake cannot answer.
    //
    // DriverException is here for the FAKE, not the driver: FakeMountServer
    // answers with deliberately dumb canned replies (this file's own
    // destruction case notes the connect sequence "rides several read
    // timeouts" because of them), so the driver correctly reports "Invalid
    // status response from mount" and the like. Those were invisible while the
    // callback aborted at the first throw; the guard counts them, so they have
    // to be named. A real driver defect would show up as a code outside this
    // set, and guard.report() names every distinct one it saw.
    alpacacore::test::StressCallGuard guard{
        alpacacore::AlpacaError::NotConnected,      alpacacore::AlpacaError::InvalidValue,
        alpacacore::AlpacaError::InvalidOperation,  alpacacore::AlpacaError::ValueNotSet,
        alpacacore::AlpacaError::NotImplemented,    alpacacore::AlpacaError::DriverException,
        alpacacore::AlpacaError::InvalidWhileParked};  // a slew racing the storm's own Park
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) { telescope_operate(guard, d); });

    // open-astro#326: settle_connected() rather than a bare set_connected():
    // right after a storm the last async task may still be in flight, so a
    // single sync disconnect can legitimately no-op against the pending-
    // disconnect machinery and a bare CHECK would fail on a correct driver.
    CHECK(alpacacore::test::settle_connected(*driver, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("OnStep telescope - destruction races an in-flight connect", "[onstep][telescope][stress]") {
    alpacacore::test::FakeMountServer server;
    REQUIRE(server.ok());
    const int port = server.port();
    alpacacore::test::run_destruction_during_connect_stress(
        [port]() { return alpacacore::vendor::onstep::create_onstep_telescope(0, onstep_endpoint(port)); },
        // 25 iterations, not the default 100: with the dumb canned replies a
        // fake-connected mount's connect sequence rides several read
        // timeouts, and each destruction joins the in-flight connect.
        25);
}

// The driver has no slew or pulse-guide thread (#1728): what is live at
// destruction is a MoveAxis re-send body or a Park body waiting for the mount
// to stop, after a pulse guide and an accepted GOTO (#1762). Each driver must
// connect, and its destructor must let go of the controller's shared link
// (#2223): a link it left held would still be registered after it.
TEST_CASE("OnStep telescope - destruction mid-operation (MoveAxis re-send or Park body live)",
          "[onstep][telescope][stress]") {
    // A Park body that deadlocks holding the state lock blocks Slewing and the destructor: the case fails in 60 s
    // instead of hanging (#3274).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    auto mount = std::make_shared<AcceptingOnStep>();
    alpacacore::test::FakeMountServer server([mount](const std::string& chunk) { return mount->reply(chunk); });
    REQUIRE(server.ok());
    auto info = onstep_endpoint(server.port());
    info.response_timeout_ms = 200;
    mount->ignore_stops = true;  // a Park waits in its body for a mount that never stops

    // One pass per combination of the two choices below (a Park body or only
    // the re-send live, a disconnect in flight or not). Each pass costs about
    // 0.6 s of bare-digit acks and blind-command slices; a destructor that
    // leaves a body unjoined or the link held fails on the pass that reaches it.
    for (int i = 0; i < 4; ++i) {
        mount->moving = false;
        auto driver = alpacacore::vendor::onstep::create_onstep_telescope(0, info);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));
        // The pulse first: since #2504 a PulseGuide during the GOTO is refused.
        REQUIRE_NOTHROW(driver->pulse_guide(0, 300));
        const int gotos = mount->gotos.load();
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.0, 20.0));
        REQUIRE(mount->gotos.load() == gotos + 1);
        const int moves = mount->moves.load();
        REQUIRE_NOTHROW(driver->move_axis(0, 1.0));  // the re-send body now waits for its 7 s tick
        REQUIRE(mount->moves.load() == moves + 1);
        if ((i / 2) % 2 != 0) {
            // Park during the move: it stops the move (ending the re-send) and
            // its body polls :GU# for a still mount, which never comes.
            REQUIRE_NOTHROW(driver->park());
            CHECK(driver->get_slewing());
        }
        if ((i % 2) != 0) {
            // Half the time a disconnect is also in flight at destruction —
            // the destructor must join every worker thread, every time.
            driver->disconnect();
        }
        driver.reset();
        CHECK(alpacacore::vendor::onstep::detail::registered_link_for_testing(info) == nullptr);
    }
    CHECK(mount->parks.load() == 0);  // every Park body was ended before the mount stopped
}

// Decision 0016 (#1449): the getters take the state lock alone and read the
// snapshot frame (the poll tick reads the mount under the operation lock), while Park and FindHome
// and their park_home_ body, AbortSlew, MoveAxis and its re-send, and a
// disconnect and reconnect hold the operation lock and drop the state lock for
// each exchange. A storm of all of them, so both locks, the thread-local lock
// table and every state the getters read while a command is on the wire run
// under TSan. The fake answers a park or home and its :GE#; while a MoveAxis
// runs, :GU# shows the guide move until a stop arrives.
TEST_CASE("OnStep telescope - Park and FindHome race the getters and a reconnect", "[onstep][telescope][stress]") {
    std::atomic<bool> moving{false};
    alpacacore::test::FakeMountServer server([&moving](const std::string& chunk) {
        if (chunk.rfind(":GVP", 0) == 0) return std::string("OnStep#");
        if (chunk.rfind(":GVN", 0) == 0) return std::string("10.23a#");
        if (chunk.rfind(":GXEE", 0) == 0) return std::string("1");
        if (chunk.rfind(":GU", 0) == 0) return std::string(moving.load() ? "NpgEW180#" : "NpEW180#");
        if (chunk.rfind(":GRa", 0) == 0) return std::string("12:00:00.0000#");
        if (chunk.rfind(":GDe", 0) == 0) return std::string("+45*00:00.000#");
        if (chunk.rfind(":GA", 0) == 0) return std::string("+45*00:00#");
        if (chunk.rfind(":GZ", 0) == 0) return std::string("180*00:00#");
        if (chunk.rfind(":GE", 0) == 0) return std::string("00#");
        if (chunk.rfind(":Q", 0) == 0) {
            moving = false;
            return std::string();
        }
        if (chunk.rfind(":M", 0) == 0) {
            moving = true;
            return std::string();
        }
        if (chunk.rfind(":R", 0) == 0 || chunk.rfind(":hC", 0) == 0) return std::string();
        if (chunk.rfind(":S", 0) == 0 || chunk.rfind(":h", 0) == 0) return std::string("1");
        return std::string("0#");
    });
    REQUIRE(server.ok());
    auto info = onstep_endpoint(server.port());
    info.response_timeout_ms = 200;
    auto driver =
        alpacacore::vendor::onstep::create_onstep_telescope_with_site(0, info, 40.5, -74.0, std::nullopt, true);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5)));

    // As in the lifecycle storm above: a call racing a disconnect throws NotConnected,
    // one racing a park or a home is refused (InvalidOperation, or InvalidWhileParked
    // once the fake has parked), and the canned fake answers some reads with what the
    // driver reports as DriverException.
    alpacacore::test::StressCallGuard guard{
        alpacacore::AlpacaError::NotConnected,      alpacacore::AlpacaError::InvalidValue,
        alpacacore::AlpacaError::InvalidOperation,  alpacacore::AlpacaError::ValueNotSet,
        alpacacore::AlpacaError::NotImplemented,    alpacacore::AlpacaError::DriverException,
        alpacacore::AlpacaError::InvalidWhileParked};
    std::atomic<bool> stop{false};
    std::vector<std::thread> readers;
    // Joins every reader on every way out.
    struct JoinAll {
        std::atomic<bool>& stop;
        std::vector<std::thread>& threads;
        ~JoinAll() {
            stop.store(true);
            for (auto& t : threads) {
                if (t.joinable()) t.join();
            }
        }
    } join_all{stop, readers};
    for (int r = 0; r < 3; ++r) {
        readers.emplace_back([&] {
            auto& scope = *driver;
            while (!stop.load()) {
                guard([&] { static_cast<void>(scope.get_slewing()); });
                guard([&] { static_cast<void>(scope.get_at_park()); });
                guard([&] { static_cast<void>(scope.get_at_home()); });
                guard([&] { static_cast<void>(scope.get_tracking()); });
                guard([&] { static_cast<void>(scope.get_right_ascension()); });
                guard([&] { static_cast<void>(scope.get_altitude()); });
                guard([&] { static_cast<void>(scope.get_side_of_pier()); });
                guard([&] { static_cast<void>(scope.get_sidereal_time()); });
                guard([&] { static_cast<void>(scope.get_utc_date()); });
                guard([&] { static_cast<void>(scope.get_is_pulse_guiding()); });
                guard([&] { static_cast<void>(scope.get_device_state()); });
                guard([&] { static_cast<void>(scope.get_connected()); });
            }
        });
    }
    // Each blind command waits one TCP read slice for a stray ack (five stops
    // in AbortSlew, Park and FindHome alike, two per MoveAxis). At the
    // production 200 ms slice a pass cost about 4.4 s of wire time, and 60
    // passes made this the slowest case in the suite at 265 s; this binary's
    // 50 ms test slice (onstep_read_slice.h) brings a pass to about 0.7 s.
    // 20 passes keep every command racing the readers 20 times and four
    // reconnects.
    for (int i = 0; i < 20; ++i) {
        guard([&] { driver->move_axis(i % 2, 1.0); });
        guard([&] { driver->park(); });
        guard([&] { driver->unpark(); });
        guard([&] { driver->move_axis(1, 1.0); });
        guard([&] { driver->find_home(); });
        guard([&] { driver->abort_slew(); });
        guard([&] { driver->move_axis(i % 2, 0.0); });
        if (i % 5 == 4) {
            guard([&] { driver->set_connected(false); });
            guard([&] { driver->set_connected(true); });
        }
    }
    stop.store(true);
    for (auto& t : readers) {
        t.join();
    }
    CHECK(alpacacore::test::settle_connected(*driver, false));

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

// open-astro#1289: link_alive() runs with no wrapper mutex_ held, from
// get_link_fault() and get_connected(), while connect and
// disconnect change the recorded node and an unplug or replug changes what
// the port path points at. A storm of all three over a serial path that is
// swapped between two ptys and removed, so the generation counter,
// link_id_mutex_, loss_mutex_ and the try_lock close all run under TSan. A
// serial connect only opens the port, so the ptys need no replies.
TEST_CASE("OnStep wrapper - link_alive races connect and disconnect during an adapter swap",
          "[onstep][telescope][stress]") {
    using alpacacore::vendor::onstep::ConnectionInfo;
    using alpacacore::vendor::onstep::ConnectionType;
    using alpacacore::vendor::onstep::OnStepProtocolWrapper;
    OnStepProtocolWrapper protocol;  // a link of its own, outside the registry (#2223)

    alpacacore::test::PtyPair first("OnStep stress adapter A");
    alpacacore::test::PtyPair second("OnStep stress adapter B");
    const std::filesystem::path link = std::filesystem::temp_directory_path() /
                                       ("alpacacore-onstep1289-stress-" + std::to_string(::getpid()) + "-" +
                                        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_symlink(first.slave_path(), link);

    ConnectionInfo info;
    info.type = ConnectionType::Serial;
    info.port_path = link.string();
    info.response_timeout_ms = 200;

    // None of these calls should throw: a connect whose path is missing at
    // that instant returns false. The default expected set ({NotConnected})
    // stays, so any other throw, e.g. the "one mount per bridge" refusal if a
    // disconnect ever left the wrapper connected, is counted as a failure.
    alpacacore::test::StressCallGuard guard;
    std::atomic<bool> stop{false};
    alpacacore::test::Latch first_swap;
    std::thread checker;
    std::thread swapper;
    // Joins both workers on every way out, so a throw between the two thread
    // starts cannot leave one joinable at destruction.
    struct JoinBoth {
        std::atomic<bool>& stop;
        std::thread& a;
        std::thread& b;
        alpacacore::test::Latch& first_swap;
        ~JoinBoth() {
            stop.store(true);
            first_swap.release();
            if (a.joinable()) a.join();
            if (b.joinable()) b.join();
        }
    } join_both{stop, checker, swapper, first_swap};

    // Under load all 2000 cycles can miss the swap. Open A before the
    // swapper starts and leave B in place until the checker records the loss.
    bool connected = false;
    guard([&] { connected = protocol.connect(info); });
    checker = std::thread([&]() {
        while (!stop.load()) {
            guard([&] { static_cast<void>(protocol.link_alive()); });
            guard([&] { static_cast<void>(protocol.link_lost_reason()); });
        }
    });
    swapper = std::thread([&]() {
        int step = 0;
        while (!stop.load()) {
            std::error_code ec;
            std::filesystem::remove(link, ec);
            if (step % 3 != 2) {  // every third step leaves the path missing for a while
                std::filesystem::create_symlink((step % 2 == 0 ? second : first).slave_path(), link, ec);
            }
            if (step == 0) first_swap.block();
            ++step;
            // Pace real filesystem changes while connect and disconnect race them.
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });

    bool lost = false;
    std::error_code swap_error;
    const bool swapped =
        first_swap.wait_entered() && std::filesystem::equivalent(link, second.slave_path(), swap_error);
    guard([&] { lost = alpacacore::test::wait_until([&] { return !protocol.link_lost_reason().empty(); }); });
    guard([&] { protocol.disconnect(); });

    // Let the first reconnect open B before the swapper can remove it.
    int connects = 0;
    for (int i = 0; i < 2000; ++i) {
        guard([&] {
            if (protocol.connect(info)) ++connects;
        });
        if (i == 0) first_swap.release();
        guard([&] { static_cast<void>(protocol.link_alive()); });
        guard([&] { static_cast<void>(protocol.link_lost_reason()); });
        guard([&] { protocol.disconnect(); });
    }
    stop.store(true);
    checker.join();
    swapper.join();

    protocol.disconnect();
    std::error_code ec;
    std::filesystem::remove(link, ec);

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    CHECK(connected);
    CHECK(swapped);
    CHECK(lost);
    CHECK(connects > 0);
}

// The OnStepX focuser (#2223) on the controller's shared link, over the scripted controller of onstep_controller.h:
// its own lifecycle storm, the same storm while the telescope serves on the link, and a racing disconnect.

namespace {

void focuser_operate(alpacacore::test::StressCallGuard& guard, alpacacore::FocuserDriver& focuser) {
    guard([&] { static_cast<void>(focuser.get_position()); });
    guard([&] { static_cast<void>(focuser.get_is_moving()); });
    guard([&] { static_cast<void>(focuser.get_temperature()); });
    guard([&] { static_cast<void>(focuser.get_temp_comp()); });
    guard([&] { static_cast<void>(focuser.get_device_state()); });
    guard([&] { focuser.move(2000); });
    guard([&] { focuser.halt(); });
}

void rotator_operate(alpacacore::test::StressCallGuard& guard, alpacacore::RotatorDriver& rotator) {
    guard([&] { static_cast<void>(rotator.get_position()); });
    guard([&] { static_cast<void>(rotator.get_mechanical_position()); });
    guard([&] { static_cast<void>(rotator.get_is_moving()); });
    guard([&] { static_cast<void>(rotator.get_reverse()); });
    guard([&] { static_cast<void>(rotator.get_device_state()); });
    guard([&] { rotator.move_absolute(90.0); });
    guard([&] { rotator.move(-10.0); });
    guard([&] { rotator.halt(); });
    guard([&] { rotator.sync(45.0); });
}

void switch_operate(alpacacore::test::StressCallGuard& guard, alpacacore::SwitchDriver& aux) {
    guard([&] { static_cast<void>(aux.get_max_switch()); });
    guard([&] { static_cast<void>(aux.get_switch_value(2)); });
    guard([&] { static_cast<void>(aux.get_switch(0)); });
    guard([&] { static_cast<void>(aux.get_switch_name(1)); });
    guard([&] { static_cast<void>(aux.get_device_state()); });
    guard([&] { aux.set_switch_value(2, 64.0); });
    guard([&] { aux.set_switch(0, true); });
    guard([&] { aux.set_switch(0, false); });
}

}  // namespace

TEST_CASE("OnStep focuser - concurrent connect/disconnect/operate stress", "[onstep][focuser][stress]") {
    alpacacore::test::onstep_controller::Controller controller;
    auto driver = controller.focuser();
    REQUIRE(alpacacore::test::settle_connected(*driver, true));
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](alpacacore::AlpacaDriver& d) {
        focuser_operate(guard, static_cast<alpacacore::FocuserDriver&>(d));
    });
    CHECK(alpacacore::test::settle_connected(*driver, false));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

// The focuser's lifecycle storm while the telescope polls and serves on the same link: a link closed under a live
// holder, or an acquire that opens a second link, shows as a telescope error here.
TEST_CASE("OnStep focuser - the focuser's lifecycle storm while the telescope uses the same link",
          "[onstep][focuser][stress]") {
    alpacacore::test::onstep_controller::Controller controller;
    auto telescope = controller.telescope();
    auto focuser = controller.focuser();
    REQUIRE(alpacacore::test::settle_connected(*telescope, true));
    REQUIRE(alpacacore::test::settle_connected(*focuser, true));
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected};
    alpacacore::test::StressCallGuard telescope_guard{std::initializer_list<int>{}};
    alpacacore::test::run_lifecycle_stress(*focuser, [&](alpacacore::AlpacaDriver& d) {
        focuser_operate(guard, static_cast<alpacacore::FocuserDriver&>(d));
        telescope_guard([&] { static_cast<void>(telescope->get_right_ascension()); });
        telescope_guard([&] { static_cast<void>(telescope->get_tracking()); });
    });
    CHECK(alpacacore::test::settle_connected(*focuser, false));
    CHECK(telescope->get_connected());
    CHECK(controller.server.accepted_connections() == 1);
    CHECK(alpacacore::test::settle_connected(*telescope, false));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    INFO(telescope_guard.report());
    CHECK(telescope_guard.unexpected_count() == 0);
    CHECK(telescope_guard.total_calls() > 0);
}

TEST_CASE("OnStep focuser - a racing disconnect is never dropped", "[onstep][focuser][stress]") {
    alpacacore::test::onstep_controller::Controller controller;
    auto driver = controller.focuser();
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}

// The OnStepX rotator (#2221) on the same shared link: its own lifecycle storm, the same storm while the telescope
// serves on the link, and a racing disconnect (rotator_operate() is with focuser_operate() above).

TEST_CASE("OnStep rotator - concurrent connect/disconnect/operate stress", "[onstep][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::onstep_controller::Controller controller;
    auto driver = controller.rotator();
    REQUIRE(alpacacore::test::settle_connected(*driver, true));
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](alpacacore::AlpacaDriver& d) {
        rotator_operate(guard, static_cast<alpacacore::RotatorDriver&>(d));
    });
    CHECK(alpacacore::test::settle_connected(*driver, false));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

// The rotator's lifecycle storm while the telescope polls and serves on the same link: a link closed under a live
// holder, or an acquire that opens a second link, shows as a telescope error here.
TEST_CASE("OnStep rotator - the rotator's lifecycle storm while the telescope uses the same link",
          "[onstep][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::onstep_controller::Controller controller;
    auto telescope = controller.telescope();
    auto rotator = controller.rotator();
    REQUIRE(alpacacore::test::settle_connected(*telescope, true));
    REQUIRE(alpacacore::test::settle_connected(*rotator, true));
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected};
    alpacacore::test::StressCallGuard telescope_guard{std::initializer_list<int>{}};
    alpacacore::test::run_lifecycle_stress(*rotator, [&](alpacacore::AlpacaDriver& d) {
        rotator_operate(guard, static_cast<alpacacore::RotatorDriver&>(d));
        telescope_guard([&] { static_cast<void>(telescope->get_right_ascension()); });
        telescope_guard([&] { static_cast<void>(telescope->get_tracking()); });
    });
    CHECK(alpacacore::test::settle_connected(*rotator, false));
    CHECK(telescope->get_connected());
    CHECK(controller.server.accepted_connections() == 1);
    CHECK(alpacacore::test::settle_connected(*telescope, false));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    INFO(telescope_guard.report());
    CHECK(telescope_guard.unexpected_count() == 0);
    CHECK(telescope_guard.total_calls() > 0);
}

TEST_CASE("OnStep rotator - a racing disconnect is never dropped", "[onstep][rotator][stress]") {
    alpacacore::test::TempSyncOffsetDir dir;
    alpacacore::test::onstep_controller::Controller controller;
    auto driver = controller.rotator();
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}

// The OnStepX auxiliary features as a Switch (#2222) on the same shared link: its own lifecycle storm, the same storm
// while the telescope serves on the link, and a racing disconnect (switch_operate() is with focuser_operate() above).

TEST_CASE("OnStep switch - concurrent connect/disconnect/operate stress", "[onstep][switch][stress]") {
    alpacacore::test::onstep_controller::Controller controller;
    auto driver = controller.aux_switch();
    REQUIRE(alpacacore::test::settle_connected(*driver, true));
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected};
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](alpacacore::AlpacaDriver& d) {
        switch_operate(guard, static_cast<alpacacore::SwitchDriver&>(d));
    });
    CHECK(alpacacore::test::settle_connected(*driver, false));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

// The switch's lifecycle storm while the telescope polls and serves on the same link.
TEST_CASE("OnStep switch - the switch's lifecycle storm while the telescope uses the same link",
          "[onstep][switch][stress]") {
    alpacacore::test::onstep_controller::Controller controller;
    auto telescope = controller.telescope();
    auto aux = controller.aux_switch();
    REQUIRE(alpacacore::test::settle_connected(*telescope, true));
    REQUIRE(alpacacore::test::settle_connected(*aux, true));
    alpacacore::test::StressCallGuard guard{alpacacore::AlpacaError::NotConnected};
    alpacacore::test::StressCallGuard telescope_guard{std::initializer_list<int>{}};
    alpacacore::test::run_lifecycle_stress(*aux, [&](alpacacore::AlpacaDriver& d) {
        switch_operate(guard, static_cast<alpacacore::SwitchDriver&>(d));
        telescope_guard([&] { static_cast<void>(telescope->get_right_ascension()); });
        telescope_guard([&] { static_cast<void>(telescope->get_tracking()); });
    });
    CHECK(alpacacore::test::settle_connected(*aux, false));
    CHECK(telescope->get_connected());
    CHECK(controller.server.accepted_connections() == 1);
    CHECK(alpacacore::test::settle_connected(*telescope, false));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
    INFO(telescope_guard.report());
    CHECK(telescope_guard.unexpected_count() == 0);
    CHECK(telescope_guard.total_calls() > 0);
}

TEST_CASE("OnStep switch - a racing disconnect is never dropped", "[onstep][switch][stress]") {
    alpacacore::test::onstep_controller::Controller controller;
    auto driver = controller.aux_switch();
    CHECK_FALSE(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false));
    CHECK_FALSE(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true));
}
