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

// Decision 0009 (link-loss and relink policy), Sky-Watcher as the reference
// driver, on both transports. A latched fault that stands past
// util::kLinkStalenessBound turns into a LOST link: Connected false,
// operations NotConnected, DeviceState empty, link_lost_at stamped on the task
// clock, and no reconnect until the client asks. Every wait is virtual time on
// a FakeTaskClock; the only real time is the fake transport's reply timeout.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_limits.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <string_view>
#include <thread>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_mount.h"
#include "fake_skywatcher_serial_board.h"
#include "fake_task_clock.h"
#include "skywatcher_quiet_wire.h"

namespace sw = alpacacore::vendor::skywatcher;
using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::FakeSkyWatcherSerialBoard;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::skywatcher_wire::quiet_wire_wrapper;
using alpacacore::test::skywatcher_wire::QuietWire;

namespace {

struct Transport {
    sw::ConnectionInfo info;
    std::function<void(bool)> silent;  // true: the board stops answering
    std::function<int()> traffic;      // frames the board has seen
    QuietWire* wire = nullptr;         // the wrapper's seam, told when the board goes silent
};

void run_staleness_scenario(const Transport& t, FakeTaskClock& clock) {
    auto owned = quiet_wire_wrapper(*t.wire);
    auto* protocol = owned.get();
    auto driver = sw::create_skywatcher_telescope(0, t.info, 39.7, -104.9, 1609.0, std::move(owned), {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Stage one: faulted. Connected stays true, the fault text is published.
    t.silent(true);
    t.wire->quiet = true;
    for (int i = 0; i < 3; ++i) CHECK_THROWS(protocol->inquire_position(sw::kAxisRa));
    REQUIRE(protocol->link_faulted());
    const std::string fault = driver->get_link_fault();
    CHECK(fault.find("consecutive failures") != std::string::npos);
    clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    CHECK(driver->get_connected());

    // Stage two: past the bound the link is lost.
    clock.advance(std::chrono::seconds(1));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());
    // link_lost_at is stamped once, on the task clock, for this transport.
    const auto lost_at = protocol->consume_link_lost_at();
    REQUIRE(lost_at.has_value());
    CHECK(*lost_at == clock.now());
    // The transport is closed: no fd to the board is left open. A poll
    // exchange may hold the I/O lock when the loss is seen, so the status poll
    // finishes the close on its next tick; step the fake clock to reach it.
    for (int i = 0; i < 300 && protocol->is_connected(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        clock.advance(std::chrono::milliseconds(100));
    }
    CHECK_FALSE(protocol->is_connected());
    // The last fault text stays, so the listing shows why.
    CHECK(driver->get_link_fault().find("consecutive failures") != std::string::npos);

    // No autonomous reconnect: the board comes back, nothing reopens the link.
    t.wire->quiet = false;
    t.silent(false);
    const int traffic = t.traffic();
    clock.advance(std::chrono::seconds(120));
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(t.traffic() == traffic);

    // Only the client's Connect relinks, and it re-runs the connect probe.
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(t.traffic() > traffic);
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

}  // namespace

TEST_CASE("SkyWatcher link loss - UDP: a fault past the staleness bound loses the link",
          "[skywatcher][linkloss][udp]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    Transport t;
    t.info.type = sw::ConnectionType::Network;
    t.info.host = "127.0.0.1";
    t.info.udp_port = mount.port();
    t.info.response_timeout_ms = 100;
    t.silent = [&](bool on) { mount.set_silent(on); };
    t.traffic = [&] { return mount.transactions_served(); };
    QuietWire wire;
    t.wire = &wire;
    run_staleness_scenario(t, clock);
}

TEST_CASE("SkyWatcher link loss - serial: a fault past the staleness bound loses the link",
          "[skywatcher][linkloss][serial]") {
    FakeTaskClock clock;
    FakeSkyWatcherSerialBoard board;
    Transport t;
    t.info.type = sw::ConnectionType::Serial;
    t.info.port_path = board.slave_path();
    t.info.baud_rate = 9600;
    t.info.response_timeout_ms = 100;
    t.silent = [&](bool on) { board.set_muted(on); };
    t.traffic = [&] { return board.count_frames('j') + board.count_frames('e'); };
    QuietWire wire;
    t.wire = &wire;
    run_staleness_scenario(t, clock);
}

TEST_CASE("SkyWatcher link loss - a fault that clears inside the bound is not a loss", "[skywatcher][linkloss][udp]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 100;
    QuietWire wire;
    auto owned = quiet_wire_wrapper(wire);
    auto* protocol = owned.get();
    auto driver = sw::create_skywatcher_telescope(0, info, 39.7, -104.9, 1609.0, std::move(owned), {}, clock);
    driver->set_connected(true);
    mount.set_silent(true);
    wire.quiet = true;
    for (int i = 0; i < 3; ++i) CHECK_THROWS(protocol->inquire_position(sw::kAxisRa));
    REQUIRE(protocol->link_faulted());
    clock.advance(std::chrono::seconds(29));
    wire.quiet = false;
    mount.set_silent(false);
    CHECK(protocol->inquire_position(sw::kAxisRa) != 0);
    CHECK_FALSE(protocol->link_faulted());
    clock.advance(std::chrono::seconds(60));
    // The status poll republishes a frame on its next tick; until it has, the
    // frame is as old as the jump and reads as a stalled poll.
    // Step the fake clock each round so a poll that was mid-exchange when the
    // jump landed still reaches its next tick.
    for (int i = 0; i < 200 && !driver->get_connected(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        clock.advance(std::chrono::milliseconds(100));
    }
    CHECK(driver->get_connected());
    CHECK_FALSE(protocol->consume_link_lost_at().has_value());
    driver->set_connected(false);
}

namespace {

// The wrapper's connected UDP socket to the fake: found by its peer port.
int find_udp_fd(int peer_port) {
    for (int fd = 3; fd < 1024; ++fd) {
        int type = 0;
        socklen_t len = sizeof(type);
        if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &len) != 0 || type != SOCK_DGRAM) continue;
        sockaddr_in peer{};
        socklen_t plen = sizeof(peer);
        if (getpeername(fd, reinterpret_cast<sockaddr*>(&peer), &plen) == 0 && ntohs(peer.sin_port) == peer_port) {
            return fd;
        }
    }
    return -1;
}

}  // namespace

TEST_CASE("SkyWatcher link loss - UDP: a reachability error stays a fault until the bound",
          "[skywatcher][linkloss][udp]") {
    FakeTaskClock clock;
    auto mount = std::make_unique<FakeSkyWatcherMount>(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount->ok());
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount->port();
    info.response_timeout_ms = 100;
    QuietWire wire;
    auto owned = quiet_wire_wrapper(wire);
    auto* protocol = owned.get();
    auto driver = sw::create_skywatcher_telescope(0, info, 39.7, -104.9, 1609.0, std::move(owned), {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // The fake's socket goes away: loopback answers ICMP port-unreachable and
    // the next recv fails ECONNREFUSED. That is not a loss.
    mount.reset();
    wire.quiet = true;
    for (int i = 0; i < 3; ++i) CHECK_THROWS(protocol->inquire_position(sw::kAxisRa));
    CHECK(driver->get_connected());
    REQUIRE(protocol->link_faulted());
    clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    CHECK(driver->get_connected());

    // The board comes back on the same port inside the bound: the next good
    // reply clears the fault, no loss.
    mount =
        std::make_unique<FakeSkyWatcherMount>(alpacacore::test::FakeMountProfile::wave_100i(), clock, info.udp_port);
    if (mount->ok()) {
        wire.quiet = false;
        CHECK(protocol->inquire_position(sw::kAxisRa) != 0);
        CHECK_FALSE(protocol->link_faulted());
        CHECK(driver->get_connected());
        CHECK_FALSE(protocol->consume_link_lost_at().has_value());
        mount.reset();
        wire.quiet = true;
        for (int i = 0; i < 3; ++i) CHECK_THROWS(protocol->inquire_position(sw::kAxisRa));
    }

    // Past the bound the silence is a loss.
    clock.advance(alpacacore::util::kLinkStalenessBound);
    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    const auto lost_at = protocol->consume_link_lost_at();
    REQUIRE(lost_at.has_value());
    CHECK(*lost_at == clock.now());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher link loss - UDP: an unusable socket loses the link at once", "[skywatcher][linkloss][udp]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(alpacacore::test::FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 100;
    auto owned = std::make_unique<sw::SkyWatcherProtocolWrapper>();
    auto* protocol = owned.get();
    auto driver = sw::create_skywatcher_telescope(0, info, 39.7, -104.9, 1609.0, std::move(owned), {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Turn the wrapper's socket fd into a non-socket: send fails ENOTSOCK.
    const int fd = find_udp_fd(mount.port());
    REQUIRE(fd >= 0);
    const int devnull = ::open("/dev/null", O_RDWR);
    REQUIRE(devnull >= 0);
    REQUIRE(::dup2(devnull, fd) == fd);
    ::close(devnull);

    require_alpaca_error([&] { protocol->inquire_position(sw::kAxisRa); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(protocol->is_connected());
    require_alpaca_error([&] { driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    const auto lost_at = protocol->consume_link_lost_at();
    REQUIRE(lost_at.has_value());
    CHECK(*lost_at == clock.now());
    driver->set_connected(false);
}

namespace {

struct SeveredSerial {
    FakeTaskClock clock;
    FakeSkyWatcherSerialBoard board;
    QuietWire wire;
    sw::SkyWatcherProtocolWrapper* protocol = nullptr;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    SeveredSerial() {
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Serial;
        info.port_path = board.slave_path();
        info.baud_rate = 9600;
        info.response_timeout_ms = 100;
        auto owned = quiet_wire_wrapper(wire);
        protocol = owned.get();
        driver = sw::create_skywatcher_telescope(0, info, 39.7, -104.9, 1609.0, std::move(owned), {}, clock);
        driver->set_connected(true);
        board.set_muted(true);
        wire.quiet = true;
        for (int i = 0; i < 3; ++i) CHECK_THROWS(protocol->inquire_position(sw::kAxisRa));
        REQUIRE(protocol->link_faulted());
        board.sever_link();
    }
};

}  // namespace

TEST_CASE("SkyWatcher link loss - serial: an exchange on a severed link keeps the fault text",
          "[skywatcher][linkloss][serial]") {
    SeveredSerial s;
    require_alpaca_error([&] { s.protocol->inquire_position(sw::kAxisRa); }, alpacacore::AlpacaError::NotConnected);
    CHECK(s.driver->get_link_fault().find("consecutive failures") != std::string::npos);
    s.driver->set_connected(false);
    CHECK(s.driver->get_link_fault().empty());
}

TEST_CASE("SkyWatcher link loss - serial: a polled severed link keeps the fault text",
          "[skywatcher][linkloss][serial]") {
    SeveredSerial s;
    CHECK_FALSE(s.driver->get_connected());
    CHECK(s.driver->get_link_fault().find("consecutive failures") != std::string::npos);
    s.driver->set_connected(false);
    CHECK(s.driver->get_link_fault().empty());
}

// open-astro#1707: a loss verdict reached on the old session must not act on
// the session a relink opened after it.
namespace {

struct StaleUdpLink {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount{alpacacore::test::FakeMountProfile::wave_100i(), clock};
    sw::ConnectionInfo info;
    QuietWire wire;
    sw::SkyWatcherProtocolWrapper protocol{{}, {}, {}, wire.os()};

    StaleUdpLink() {
        REQUIRE(mount.ok());
        info.type = sw::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.udp_port = mount.port();
        info.response_timeout_ms = 100;
        protocol.set_task_clock(clock);
        REQUIRE(protocol.connect(info));
        mount.set_silent(true);
        wire.quiet = true;
        for (int i = 0; i < 3; ++i) CHECK_THROWS(protocol.inquire_position(sw::kAxisRa));
        REQUIRE(protocol.link_faulted());
        clock.advance(alpacacore::util::kLinkStalenessBound);
        wire.quiet = false;
        mount.set_silent(false);
    }

    // Relinks when link_alive() reaches `at`, then checks the new session.
    void relink_at_and_check(sw::SkyWatcherProtocolWrapper::LinkLossPoint at) {
        protocol.set_link_loss_hook_for_test([&](auto point) {
            if (point == at) {
                REQUIRE(protocol.connect(info));
            }
        });
        const bool alive = protocol.link_alive();  // the old session's verdict
        protocol.set_link_loss_hook_for_test({});
        CHECK(alive);
        CHECK(protocol.is_connected());
        CHECK(protocol.link_alive());
        CHECK(protocol.link_fault().empty());
        CHECK_FALSE(protocol.consume_link_lost_at().has_value());
        protocol.disconnect();
    }
};

}  // namespace

TEST_CASE("SkyWatcher link loss - a stale verdict does not latch a session relinked after it",
          "[skywatcher][linkloss][udp]") {
    StaleUdpLink s;
    s.relink_at_and_check(sw::SkyWatcherProtocolWrapper::LinkLossPoint::AfterStaleVerdict);
}

TEST_CASE("SkyWatcher link loss - a latched loss does not close a session relinked before the close",
          "[skywatcher][linkloss][udp]") {
    StaleUdpLink s;
    s.protocol.set_link_loss_hook_for_test([&](auto point) {
        if (point == sw::SkyWatcherProtocolWrapper::LinkLossPoint::AfterStaleLatch) {
            REQUIRE(s.protocol.connect(s.info));
        }
    });
    s.protocol.link_alive();  // latches, then the hook relinks before the close
    s.protocol.set_link_loss_hook_for_test({});
    CHECK(s.protocol.is_connected());
    CHECK(s.protocol.link_alive());
    CHECK(s.protocol.link_fault().empty());
    s.protocol.disconnect();
}

// Falsified by: skywatcher_protocol_wrapper.cpp lose_stale_link() dropping `connected_.load() && link_lost_.load()`,
// (the log reports a lost link for a session the client has closed itself).
TEST_CASE("SkyWatcher link loss - a latched loss closes nothing once the client has disconnected",
          "[skywatcher][linkloss][udp]") {
    StaleUdpLink s;
    std::atomic<int> closes{0};
    const alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.find("; link closed") != std::string_view::npos) ++closes;
    });
    s.protocol.set_link_loss_hook_for_test([&](auto point) {
        if (point == sw::SkyWatcherProtocolWrapper::LinkLossPoint::AfterStaleLatch) s.protocol.disconnect();
    });
    CHECK_FALSE(s.protocol.link_alive());  // latches, then the hook disconnects before the close
    s.protocol.set_link_loss_hook_for_test({});
    CHECK_FALSE(s.protocol.is_connected());
    CHECK(s.protocol.link_fault().empty());
    CHECK(closes == 0);
}

TEST_CASE("SkyWatcher link loss - serial: a node-gone verdict does not stamp or close a session relinked after it",
          "[skywatcher][linkloss][serial]") {
    FakeTaskClock clock;
    FakeSkyWatcherSerialBoard old_board;
    FakeSkyWatcherSerialBoard new_board;
    sw::ConnectionInfo old_info;
    old_info.type = sw::ConnectionType::Serial;
    old_info.port_path = old_board.slave_path();
    old_info.baud_rate = 9600;
    old_info.response_timeout_ms = 100;
    sw::ConnectionInfo new_info = old_info;
    new_info.port_path = new_board.slave_path();

    sw::SkyWatcherProtocolWrapper protocol;
    protocol.set_task_clock(clock);
    REQUIRE(protocol.connect(old_info));
    old_board.sever_link();  // the node is gone: link_alive() will say so
    protocol.set_link_loss_hook_for_test([&](auto point) {
        if (point == sw::SkyWatcherProtocolWrapper::LinkLossPoint::AfterNodeCheck) {
            REQUIRE(protocol.connect(new_info));
        }
    });
    protocol.link_alive();  // the old session's verdict; the hook relinks before the stamp
    protocol.set_link_loss_hook_for_test({});

    CHECK(protocol.is_connected());
    CHECK(protocol.link_alive());
    CHECK_FALSE(protocol.consume_link_lost_at().has_value());
    protocol.disconnect();
}

// open-astro#1708: background workers a client started before the fault must not
// write once the board has restarted under a recovered link. The board answers
// again, so an ungated write is visible on the wire. All waits are virtual.
namespace {

struct RestartedBoardRig {
    FakeTaskClock clock;
    FakeSkyWatcherSerialBoard board{alpacacore::test::FakeMountProfile::wave_100i(), clock};
    QuietWire wire;
    sw::SkyWatcherProtocolWrapper* protocol = nullptr;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    std::thread::id status_poll;

    // @p ra_axis_deg places the RA axis before the connect; @p limits arm the motion-limit guard.
    explicit RestartedBoardRig(double ra_axis_deg = 0.0, alpacacore::util::MotionLimits limits = {}) {
        if (ra_axis_deg != 0.0) {
            board.jump_axis_degrees(1, ra_axis_deg);
        }
        sw::ConnectionInfo info;
        info.type = sw::ConnectionType::Serial;
        info.port_path = board.slave_path();
        info.baud_rate = 9600;
        info.response_timeout_ms = 100;
        auto owned = quiet_wire_wrapper(wire);
        protocol = owned.get();
        driver =
            sw::create_skywatcher_telescope(0, info, -33.856784, 151.215297, 42.0, std::move(owned), limits, clock);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        status_poll = *clock.waiter_threads().begin();  // the one thread a connect leaves on the clock
        driver->set_tracking(true);
    }

    ~RestartedBoardRig() { driver->set_connected(false); }

    // The board stops (true) or starts (false) answering, and the wire seam knows it.
    void mute(bool on) {
        // Quiet only while nothing can answer: on after the mute, off before the board answers again.
        if (!on) wire.quiet = false;
        board.set_muted(on);
        if (on) wire.quiet = true;
    }

    // One poll tick of virtual time, taken only while the status poll waits on the clock; returns once every
    // task it woke waits again or has ended, so the exchanges they ran (real time on the pty) are done. A new
    // wait of any one task does not show that: the duty worker's comes before the status poll's (#4034).
    void step(int ticks = 1) {
        for (int i = 0; i < ticks; ++i) {
            clock.wait_for_waiter_thread(status_poll, std::chrono::seconds(5));
            clock.advance(std::chrono::milliseconds(100));
            clock.wait_for_woken_settled(std::chrono::seconds(5));
        }
    }

    // The board goes quiet until the fault latches, then answers with its
    // initialization cleared; the status poll turns that into the terminal
    // "restarted" fault.
    void restart_board() {
        mute(true);
        for (int i = 0; i < 3; ++i) CHECK_THROWS(protocol->inquire_position(sw::kAxisRa));
        REQUIRE(protocol->link_faulted());
        board.set_init_done(false);
        mute(false);
        for (int i = 0; i < 50 && driver->get_link_fault().find("restarted") == std::string::npos; ++i) step();
        REQUIRE(driver->get_link_fault().find("restarted") != std::string::npos);
    }

    // Frames sent since @p from whose command letter is in @p letters.
    int frames_since(std::size_t from, const std::string& letters) const {
        int n = 0;
        const auto frames = board.frames();
        for (std::size_t i = from; i < frames.size(); ++i) {
            if (letters.find(frames[i][0]) != std::string::npos) ++n;
        }
        return n;
    }
};

}  // namespace

// open-astro#4009: a mains cut of a few seconds ends before the third failed exchange, so no fault latches and no
// recovery is counted. The cleared initialization bit is the only sign of the restart.
TEST_CASE("SkyWatcher link loss - a board restart too short to latch a link fault is found by the status poll",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.driver->set_tracking(false);
    r.board.set_init_done(false);
    for (int i = 0; i < 50 && r.driver->get_link_fault().empty(); ++i) r.step();
    CHECK(r.driver->get_link_fault().find("restarted") != std::string::npos);
    CHECK_FALSE(r.protocol->link_faulted());

    std::size_t from = r.board.frames().size();
    CHECK_THROWS(r.driver->set_tracking(true));
    CHECK(r.frames_since(from, "GIJ") == 0);

    // Once latched, a poll reads each axis once: the check does not run again on every frame.
    r.step(2);
    from = r.board.frames().size();
    r.step(30);
    CHECK(r.frames_since(from, "f") > 0);
    CHECK(r.frames_since(from, "f") <= r.frames_since(from, "j") + 1);

    // A reconnect initializes the board again and clears the fault.
    r.driver->set_connected(false);
    r.driver->set_connected(true);
    CHECK(r.driver->get_link_fault().empty());
    CHECK_NOTHROW(r.driver->set_tracking(true));
}

TEST_CASE("SkyWatcher link loss - one status reply with the initialization cleared is checked, not latched",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.board.answer_next('f', "=110", 1);
    r.step(5);
    CHECK(r.driver->get_link_fault().empty());
    CHECK_NOTHROW(r.driver->get_right_ascension());
}

TEST_CASE("SkyWatcher link loss - a board that never reports its initialization connects without a fault",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.driver->set_connected(false);
    r.board.answer_next('f', "=100", 100000);
    r.driver->set_connected(true);
    r.step(5);
    CHECK(r.driver->get_link_fault().empty());
    CHECK_NOTHROW(r.driver->get_right_ascension());
}

TEST_CASE("SkyWatcher link loss - a refused start that moved the axis is followed by a stop",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.driver->set_tracking(false);
    r.board.reject_but_start(1, 1);
    CHECK_THROWS(r.driver->set_tracking(true));
    CHECK_FALSE(r.board.axis_running(1));
    CHECK_FALSE(r.driver->get_tracking());
}

TEST_CASE("SkyWatcher link loss - a failed stop after a refused start keeps the error of the start",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.driver->set_tracking(false);
    r.board.reject_but_start(1, 1);
    r.board.answer_next('K', "!2", 1, 1);  // the start's own ":K" is acked, the one after the failed ":J" is not
    CHECK_THROWS_WITH(r.driver->set_tracking(true), Catch::Matchers::ContainsSubstring("Not initialized"));
    CHECK(r.board.axis_running(1));

    // The poll reads RA turning, so the client can still stop it.
    r.step(3);
    r.driver->set_tracking(false);
    CHECK_FALSE(r.board.axis_running(1));
}

TEST_CASE("SkyWatcher link loss - Tracking=false stops an RA axis that turns while tracking is off",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.driver->set_tracking(false);
    r.step(3);
    std::size_t from = r.board.frames().size();
    r.driver->set_tracking(false);
    CHECK(r.frames_since(from, "KL") == 0);  // at rest: still a no-op

    r.board.set_axis_running(1, true);
    r.step(3);
    from = r.board.frames().size();
    r.driver->set_tracking(false);
    CHECK(r.frames_since(from, "K") == 1);
    CHECK_FALSE(r.board.axis_running(1));

    // The same once the restart fault is latched: a stop still goes out (open-astro#2068).
    r.restart_board();
    r.board.set_axis_running(1, true);
    r.step(3);
    from = r.board.frames().size();
    CHECK_NOTHROW(r.driver->set_tracking(false));
    CHECK(r.frames_since(from, "K") == 1);
    CHECK_FALSE(r.board.axis_running(1));
}

TEST_CASE("SkyWatcher link loss - Tracking=false with tracking off leaves a MoveAxis running",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.driver->set_tracking(false);
    r.driver->move_axis(0, 1.0);
    r.step(3);  // a poll reads RA turning, for the jog
    REQUIRE(r.board.axis_running(1));
    const std::size_t from = r.board.frames().size();
    r.driver->set_tracking(false);
    CHECK(r.frames_since(from, "KL") == 0);
    CHECK(r.board.axis_running(1));
}

TEST_CASE("SkyWatcher link loss - a rate-applied check in flight does not re-kick a board that restarted",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    // The write's own ':I'+':J' do not take, so the check has a stall to re-kick.
    r.board.stall_live_rate_writes(1, 1);
    r.board.ignore_start_relatches(1, 1);
    std::promise<void> parked;
    std::promise<void> release;
    auto released = release.get_future().share();
    sw::seams_for_testing(*r.driver).rate_verify_before_start.set([&parked, released] {
        parked.set_value();
        released.wait();
    });
    std::thread setter([&] { r.driver->set_right_ascension_rate(0.5); });
    REQUIRE(parked.get_future().wait_for(std::chrono::seconds(5)) == std::future_status::ready);

    r.restart_board();
    const std::size_t from = r.board.frames().size();
    release.set_value();
    setter.join();
    r.step(60);  // past the settle and the longest window
    sw::seams_for_testing(*r.driver).rate_verify_before_start.set(nullptr);

    CHECK(r.frames_since(from, "IJ") == 0);
}

TEST_CASE("SkyWatcher link loss - a park started before the board restarted sends nothing when its body runs",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    std::promise<void> release;
    auto released = release.get_future().share();
    std::promise<void> finished;
    sw::seams_for_testing(*r.driver).slew_spawn.set([released, &finished](std::function<void()> body) {
        return std::thread([released, &finished, body = std::move(body)] {
            released.wait();
            body();
            finished.set_value();
        });
    });
    r.driver->park();

    r.restart_board();
    const std::size_t from = r.board.frames().size();
    release.set_value();
    REQUIRE(finished.get_future().wait_for(std::chrono::seconds(5)) == std::future_status::ready);

    sw::seams_for_testing(*r.driver).slew_spawn.set(nullptr);

    CHECK(r.frames_since(from, "KSGIJ") == 0);
}

TEST_CASE("SkyWatcher link loss - a pulse that ends after the board restarted does not restore the tracking drive",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    const std::size_t sent = r.board.frames().size();
    r.driver->pulse_guide(2, 12000);  // East: a live in-place rate change, restored at the end
    REQUIRE(alpacacore::test::wait_until([&] { return r.frames_since(sent, "I") >= 1; }, std::chrono::seconds(5)));
    r.step(60);  // dispatch and its rate check are done; the hold is in flight
    r.restart_board();
    const std::size_t from = r.board.frames().size();
    r.step(80);  // past the end of the hold

    CHECK(r.frames_since(from, "K") >= 1);  // the pulse ended after the restart; its stop is ungated
    CHECK(r.frames_since(from, "IJG") == 0);
}

TEST_CASE("SkyWatcher link loss - a MoveAxis stop that completes after the board restarted does not restore tracking",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.driver->move_axis(0, 1.0);
    r.board.hold_running(1, true);  // the stop task keeps polling ':f'
    r.driver->move_axis(0, 0.0);
    r.restart_board();
    r.board.hold_running(1, false);
    const std::size_t from = r.board.frames().size();
    r.step(10);  // the stop task sees the axis stopped and reaches its restore

    CHECK(r.frames_since(from, "KGIJ") == 0);
}

TEST_CASE("SkyWatcher link loss - a pulse sent with no live drive rate that ends after a board restart leaves RA alone",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.driver->set_right_ascension_rate(0.99);  // under the slow-mode floor: RA runs in bursts
    REQUIRE(
        r.clock.wait_for_quiescent(std::chrono::seconds(5)));  // the first burst is out: the next ":J" is the pulse's
    const std::size_t sent = r.board.frames().size();
    r.driver->pulse_guide(2, 12000);
    REQUIRE(alpacacore::test::wait_until([&] { return r.frames_since(sent, "J") >= 1; }, std::chrono::seconds(5)));
    r.step(20);
    r.driver->set_right_ascension_rate(0.0);  // the end would normally put RA back on the drive
    r.restart_board();
    const std::size_t from = r.board.frames().size();
    r.step(200);  // past the end of the hold

    CHECK(r.frames_since(from, "K") >= 1);  // the pulse ended after the restart; its stop is ungated
    CHECK(r.frames_since(from, "IJG") == 0);
}

TEST_CASE("SkyWatcher link loss - a MoveAxis stop checks for a board restart itself before it restores tracking",
          "[skywatcher][linkloss][serial]") {
    RestartedBoardRig r;
    r.driver->move_axis(0, 1.0);
    r.board.hold_running(1, true);
    r.driver->move_axis(0, 0.0);
    sw::set_status_poll_paused_for_testing(*r.driver, true);  // only the stop task can notice the restart
    r.mute(true);
    for (int i = 0; i < 3; ++i) CHECK_THROWS(r.protocol->inquire_position(sw::kAxisRa));
    r.board.set_init_done(false);
    r.mute(false);
    for (int i = 0; i < 20 && r.protocol->link_faulted(); ++i) {
        try {
            r.protocol->inquire_status(sw::kAxisRa);  // the link recovers; the paused poll has not probed the board
        } catch (const std::exception&) {             // NOLINT(bugprone-empty-catch): still recovering
        }
        r.step();
    }
    REQUIRE_FALSE(r.protocol->link_faulted());
    r.board.hold_running(1, false);
    const std::size_t from = r.board.frames().size();
    r.step(10);  // the stop task reaches its restore

    CHECK(r.frames_since(from, "KGIJ") == 0);
    sw::set_status_poll_paused_for_testing(*r.driver, false);
}

// #3921: a pulse whose stop or drive restore is the first exchange after a link fault. Its answer clears the latch, so
// the pulse asks itself whether the board restarted before it starts RA again. The paused poll cannot do it.
TEST_CASE("SkyWatcher link loss - an RA pulse checks for a board restart itself before it drives RA again (#3921)",
          "[skywatcher][linkloss][serial][pulse]") {
    const bool dispatch_fails = GENERATE(false, true);
    const bool latched = GENERATE(true, false);
    const bool restarted = GENERATE(true, false);
    CAPTURE(dispatch_fails, latched, restarted);
    RestartedBoardRig r;
    struct HookReset {
        ~HookReset() { sw::detail::set_pulse_dispatch_failure_hook(nullptr); }
    } reset;
    const auto fault = [&] {
        sw::set_status_poll_paused_for_testing(*r.driver, true);
        r.mute(true);
        for (int i = 0; i < 3; ++i) CHECK_THROWS(r.protocol->inquire_position(sw::kAxisRa));
        CHECK(r.protocol->link_faulted());
        if (restarted) r.board.set_init_done(false);
        r.mute(false);
        for (int i = 0; !latched && i < 20 && r.protocol->link_faulted(); ++i) {
            try {
                r.protocol->inquire_status(sw::kAxisRa);
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): still recovering
            }
            r.clock.advance(std::chrono::milliseconds(100));
        }
        CHECK(r.protocol->link_faulted() == latched);
    };
    std::atomic<std::size_t> from{0};
    const std::size_t sent = r.board.frames().size();
    if (dispatch_fails) {
        sw::detail::set_pulse_dispatch_failure_hook([&] {
            fault();
            from = r.board.frames().size();
        });
        r.board.reject_start_motion(1, 1);  // the dispatch ":J" after the live ":I"
        r.driver->pulse_guide(2, 12000);
        REQUIRE(alpacacore::test::wait_until([&] { return from > 0; }, std::chrono::seconds(20)));
    } else {
        r.driver->pulse_guide(2, 12000);
        REQUIRE(alpacacore::test::wait_until([&] { return r.frames_since(sent, "I") >= 1; }, std::chrono::seconds(5)));
        r.step(60);  // dispatch and its rate check are done; the hold is in flight
        fault();
        from = r.board.frames().size();
    }
    // The pulse is through once RA was started, the restart was found and RA stopped, or (a failed dispatch on a
    // latched fault) RA was stopped for good. The exchange after a fault takes real time, so each step waits for it a
    // little.
    const auto through = [&] {
        return r.frames_since(from, "J") >= 1 ||
               (!r.driver->get_link_fault().empty() && r.frames_since(from, "K") >= 1) ||
               (dispatch_fails && latched && !restarted && r.frames_since(from, "K") >= 1);
    };
    const auto settled = [&] { return !(latched && r.protocol->link_faulted()) && through(); };
    for (int i = 0; i < 400 && !alpacacore::test::wait_until(settled, std::chrono::milliseconds(20)); ++i) r.step();
    REQUIRE(settled());
    r.step(10);

    if (restarted) {
        CHECK(r.frames_since(from, "K") >= 1);
        CHECK(r.frames_since(from, "GIJ") == 0);
        CHECK(r.driver->get_link_fault().find("restarted") != std::string::npos);
    } else {
        // The session is intact: RA is back on its drive, but for the dispatch that ended on the latched fault.
        CHECK((r.frames_since(from, "J") >= 1) == !(dispatch_fails && latched));
    }
    sw::set_status_poll_paused_for_testing(*r.driver, false);
}

// open-astro#2068: a client's stop must still reach the board while the link fault is latched (best
// effort); starts stay refused. The fault is latched by muting the fake board for three exchanges and then
// unmuting it (a board that would obey a stop); no step() runs, so the status poll cannot clear the latch.
namespace {

void latch_fault_then_unmute(RestartedBoardRig& r) {
    r.mute(true);
    for (int i = 0; i < 3; ++i) CHECK_THROWS(r.protocol->inquire_position(sw::kAxisRa));
    REQUIRE(r.protocol->link_faulted());
    r.mute(false);
}

}  // namespace

TEST_CASE("SkyWatcher link loss - AbortSlew sends its stop while the link fault is latched",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    r.driver->move_axis(0, 1.0);
    latch_fault_then_unmute(r);
    const std::size_t from = r.board.frames().size();
    CHECK_NOTHROW(r.driver->abort_slew());
    CHECK(r.frames_since(from, "L") >= 1);
}

// #3921: no motion of ours is flagged, so AbortSlew asks the polled frame, and that read raises the fault. A goto that
// failed on the same fault leaves this state, with its axes perhaps still running.
TEST_CASE("SkyWatcher link loss - AbortSlew sends its stop on a latched fault with no motion flagged (#3921)",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    latch_fault_then_unmute(r);
    const std::size_t from = r.board.frames().size();
    CHECK_NOTHROW(r.driver->abort_slew());
    CHECK(r.frames_since(from, "L") >= 1);
}

// Falsified by: invalidate_position_cache_locked(false) in abort_slew (the lazy read-back skips the
// board-restart check, so the restore sends 3 G/I/J frames to the restarted board).
TEST_CASE("SkyWatcher link loss - AbortSlew restores no tracking on a board that restarted while the link was muted",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    r.driver->move_axis(0, 1.0);
    r.mute(true);
    for (int i = 0; i < 3; ++i) CHECK_THROWS(r.protocol->inquire_position(sw::kAxisRa));
    REQUIRE(r.protocol->link_faulted());
    r.board.set_init_done(false);
    r.mute(false);  // no step(): the status poll never sees the restart
    const std::size_t from = r.board.frames().size();
    CHECK_NOTHROW(r.driver->abort_slew());
    CHECK(r.frames_since(from, "L") >= 1);
    CHECK(r.frames_since(from, "GIJ") == 0);
    CHECK(r.driver->get_link_fault().find("restarted") != std::string::npos);
}

TEST_CASE("SkyWatcher link loss - AbortSlew after a board restart sends its stop and does not restore tracking",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    r.driver->move_axis(0, 1.0);
    r.restart_board();
    const std::size_t from = r.board.frames().size();
    CHECK_NOTHROW(r.driver->abort_slew());
    CHECK(r.frames_since(from, "L") >= 1);
    CHECK(r.frames_since(from, "GIJ") == 0);  // the tracking restore is a start: refused while faulted
}

TEST_CASE("SkyWatcher link loss - MoveAxis(axis, 0) sends its stop while the link fault is latched",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    r.driver->move_axis(0, 1.0);
    latch_fault_then_unmute(r);
    const std::size_t from = r.board.frames().size();
    CHECK_NOTHROW(r.driver->move_axis(0, 0.0));
    CHECK(r.frames_since(from, "K") >= 1);
}

TEST_CASE("SkyWatcher link loss - Tracking=false sends its stop while the link fault is latched",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    latch_fault_then_unmute(r);
    const std::size_t from = r.board.frames().size();
    CHECK_NOTHROW(r.driver->set_tracking(false));
    CHECK(r.frames_since(from, "K") >= 1);
}

// A Tracking write during a goto waits for the landing (open-astro#3903), but a stop on a faulted link does not wait.
TEST_CASE("SkyWatcher link loss - Tracking=false during a goto sends its stop while the link fault is latched (#3903)",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    const double ra = std::fmod(r.driver->get_sidereal_time() - 2.0 + 24.0, 24.0);
    r.driver->slew_to_coordinates_async(ra, 40.0);
    r.step(2);
    REQUIRE(r.driver->get_slewing());
    // The poll loop and the goto body both wait on the clock. An exchange of the body under way at the mute would clear
    // the fault before the write, and end the goto with its own stop.
    REQUIRE(r.clock.wait_for_waiters(2, std::chrono::seconds(5)));
    latch_fault_then_unmute(r);
    const std::size_t from = r.board.frames().size();
    CHECK_NOTHROW(r.driver->set_tracking(false));
    CHECK(r.frames_since(from, "K") >= 1);
}

TEST_CASE("SkyWatcher link loss - a stop the silent board never acks throws the fault after it was sent",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    r.driver->move_axis(0, 1.0);
    latch_fault_then_unmute(r);
    r.mute(true);  // still latched, and nothing answers the stop
    const std::size_t from = r.board.frames().size();
    CHECK_THROWS_WITH(r.driver->abort_slew(), Catch::Matchers::ContainsSubstring("communications compromised"));
    CHECK(r.frames_since(from, "L") >= 1);
    // Both axes are tried even though the first stop failed.
    // Falsified by: break out of abort_slew's stop loop after the first failure (no L2 frame goes out).
    const auto frames = r.board.frames();
    int l1 = 0;
    int l2 = 0;
    for (std::size_t i = from; i < frames.size(); ++i) {
        if (frames[i].size() > 1 && frames[i][0] == 'L') {
            if (frames[i][1] == '1') ++l1;
            if (frames[i][1] == '2') ++l2;
        }
    }
    CHECK(l1 >= 1);
    CHECK(l2 >= 1);
}

TEST_CASE("SkyWatcher link loss - MoveAxis(axis, 0) throws the fault when its stop is never acked",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    r.driver->move_axis(0, 1.0);
    latch_fault_then_unmute(r);
    r.mute(true);
    const std::size_t from = r.board.frames().size();
    CHECK_THROWS_WITH(r.driver->move_axis(0, 0.0), Catch::Matchers::ContainsSubstring("communications compromised"));
    CHECK(r.frames_since(from, "K") >= 1);
}

TEST_CASE("SkyWatcher link loss - Tracking=false throws the fault when its stop is never acked",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    latch_fault_then_unmute(r);
    r.mute(true);
    const std::size_t from = r.board.frames().size();
    CHECK_THROWS_WITH(r.driver->set_tracking(false), Catch::Matchers::ContainsSubstring("communications compromised"));
    CHECK(r.frames_since(from, "K") >= 1);
}

TEST_CASE("SkyWatcher link loss - starts stay refused while the link fault is latched",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    r.driver->set_tracking(false);
    latch_fault_then_unmute(r);
    const std::size_t from = r.board.frames().size();
    CHECK_THROWS_WITH(r.driver->move_axis(0, 1.0), Catch::Matchers::ContainsSubstring("communications compromised"));
    CHECK_THROWS_WITH(r.driver->set_tracking(true), Catch::Matchers::ContainsSubstring("communications compromised"));
    CHECK(r.frames_since(from, "KLSGIJ") == 0);
}

// A limit-guard stop whose reply never comes stays owed: a faulted link gives the guard no sample, so
// without the debt the stop would not be sent again. The board is muted once the guard's first stop is on
// the wire; every later K is a resend with no sample behind it (a failed stop is three K frames).
TEST_CASE("SkyWatcher link loss - a limit-guard stop that failed is resent while the link is faulted",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    alpacacore::util::MotionLimits limits;
    limits.meridian_limit_minutes = 10.0;
    RestartedBoardRig r(92.0, limits);  // 8 min past the meridian: inside the limit
    r.step(30);                         // the guard takes its baseline
    const std::size_t from = r.board.frames().size();
    r.board.drop_next_frames('K', 1000);
    r.board.jump_axis_degrees(1, 94.0);  // 16 min past the meridian
    for (int i = 0; i < 100 && r.frames_since(from, "K") == 0; ++i) r.step();
    REQUIRE(r.frames_since(from, "K") >= 1);
    r.mute(true);
    const int at_mute = r.frames_since(from, "K");
    r.step(60);  // several guard ticks with every exchange failing
    CHECK(r.frames_since(from, "K") >= at_mute + 4);
}

// #2889: on a latched fault AbortSlew tries both stops and keeps a failure. When the first stop's good reply
// cleared the fault, the second stop's refusal is what the call ends with, not the fault text.
TEST_CASE("SkyWatcher link loss - AbortSlew whose first stop clears the fault ends with the second stop's refusal",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    r.driver->move_axis(0, 1.0);
    latch_fault_then_unmute(r);
    r.board.reject_instant_stop(2, 1);
    const std::size_t from = r.board.frames().size();
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { r.driver->abort_slew(); }, &message) != 0);
    CHECK(message.find("communications compromised") == std::string::npos);
    CHECK(r.frames_since(from, "L") >= 2);
}

// #2889: on a latched fault a stop's failure ends the call with the fault text, unless the stop's own refusal
// (a reply: the board is talking) cleared the fault; then the refusal is what the call ends with.
TEST_CASE("SkyWatcher link loss - Tracking=false whose refused stop clears the fault throws the refusal",
          "[skywatcher][linkloss][serial][stop-while-faulted]") {
    RestartedBoardRig r;
    latch_fault_then_unmute(r);
    r.board.reject_ramped_stops(1, 5);
    const std::size_t from = r.board.frames().size();
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { r.driver->set_tracking(false); }, &message) != 0);
    CHECK(message.find("communications compromised") == std::string::npos);
    CHECK(r.frames_since(from, "K") >= 1);
    r.board.reject_ramped_stops(1, 0);
}
