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

// Sky-Watcher getters and DeviceState served from the polled snapshot
// (decision 0010, Sky-Watcher adoption; link-loss policy of decision 0009).
// The driver runs on a FakeTaskClock, so its status poll runs only when a case
// advances the clock, and the fake mount answers on the wall clock with an
// injected latency per transaction (set_reply_latency): a getter that asked the
// board would pay it and show in transactions_served().

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>
#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>
#include <sys/socket.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <ctime>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_skywatcher_mount.h"
#include "fake_task_clock.h"

namespace sw = alpacacore::vendor::skywatcher;
using alpacacore::test::FakeMountProfile;
using alpacacore::test::FakeSkyWatcherMount;
using alpacacore::test::FakeTaskClock;

namespace {

using std::chrono::milliseconds;
using std::chrono::seconds;

constexpr auto kLatency = milliseconds(100);
constexpr auto kGetterBudget = milliseconds(20);
constexpr auto kRendezvous = milliseconds(2000);

sw::ConnectionInfo endpoint(const FakeSkyWatcherMount& mount) {
    sw::ConnectionInfo info;
    info.type = sw::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.udp_port = mount.port();
    info.response_timeout_ms = 250;
    return info;
}

std::unique_ptr<alpacacore::TelescopeDriver> connected_driver(const FakeSkyWatcherMount& mount,
                                                              alpacacore::util::TaskClock& clock) {
    auto driver = sw::create_skywatcher_telescope(0, endpoint(mount), 39.7392, -104.9903, 1609.0, {}, {}, clock);
    driver->set_connected(true);
    return driver;
}

// The seam between "the poll is parked on the clock" and the case moving time:
// a step wakes the poll once; waiting for the woken thread lets it finish (or
// give up on a silent board) before the next one.
void step(FakeTaskClock& clock, std::chrono::nanoseconds d) {
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    clock.advance(d);
    clock.wait_for_woken_settled(std::chrono::seconds(10));
}

// The status poll's thread, named while it is the only clock waiter. A MoveAxis starts a cap body that also waits on
// the clock (#2729), and then step()'s wait_for_waiters(1) no longer means the poll is parked (#2746).
std::thread::id status_poll_thread(FakeTaskClock& clock) {
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    const auto threads = clock.waiter_threads();
    REQUIRE(threads.size() == 1);
    return *threads.begin();
}

// step(), but it waits for the status poll itself to park, whatever else waits on the clock.
void step_poll(FakeTaskClock& clock, std::thread::id poll, std::chrono::nanoseconds d) {
    REQUIRE(clock.wait_for_waiter_thread(poll, kRendezvous));
    clock.advance(d);
    clock.wait_for_woken_settled(std::chrono::seconds(10));
}

// A protocol wrapper whose UDP reply waits end at their first empty read
// (#3274), through the wrapper's own seam (SkyWatcherOsCalls, #2889): each
// blocking recv() that times out moves the seam's clock on by a second, past
// any reply, settle or resync window the wrapper is waiting out. A silent
// board then fails an exchange in a few short reads instead of the 1.5 s of
// windows a timed-out exchange spends; the attempts, the resync probes and the
// fault count are the same. These cases pin what a silent link does to the
// driver, not how long the wrapper waits for it.
class QuickWireWaits {
public:
    QuickWireWaits() {
        os_.now = [this] { return std::chrono::steady_clock::now() + std::chrono::seconds(skew_s_.load()); };
        os_.recv = [this](int fd, char* buf, std::size_t len, int flags) -> std::ptrdiff_t {
            const auto n = ::recv(fd, buf, len, flags);
            const int saved = errno;
            if (n < 0 && flags == 0 && (saved == EAGAIN || saved == EWOULDBLOCK)) {
                skew_s_.fetch_add(1);
            }
            errno = saved;
            return n;
        };
    }
    std::unique_ptr<sw::SkyWatcherProtocolWrapper> wrapper() const {
        return std::make_unique<sw::SkyWatcherProtocolWrapper>(sw::SkyWatcherProtocolWrapper::SerialRead{},
                                                               sw::SkyWatcherProtocolWrapper::SerialWrite{},
                                                               sw::SkyWatcherProtocolWrapper::UdpSend{}, os_);
    }

private:
    std::atomic<long> skew_s_{0};
    sw::SkyWatcherOsCalls os_;
};

using alpacacore::test::require_alpaca_error;

using alpacacore::test::parse_timestamp;
using alpacacore::test::returns_within;
using alpacacore::test::time_stamp_of;

}  // namespace

TEST_CASE("SkyWatcher snapshot - getters and DeviceState make no device transaction at 100 ms per transaction",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    REQUIRE(driver->get_connected());
    // The connect's first poll is over once it parks on the clock; the fake
    // counts each reply before sending it, so the count is already final.
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));

    mount.set_reply_latency(kLatency);
    const int before = mount.transactions_served();

    const std::vector<std::pair<const char*, std::function<void()>>> getters = {
        {"RightAscension", [&] { (void)driver->get_right_ascension(); }},
        {"Declination", [&] { (void)driver->get_declination(); }},
        {"Altitude", [&] { (void)driver->get_altitude(); }},
        {"Azimuth", [&] { (void)driver->get_azimuth(); }},
        {"SideOfPier", [&] { (void)driver->get_side_of_pier(); }},
        {"Slewing", [&] { (void)driver->get_slewing(); }},
        {"Tracking", [&] { (void)driver->get_tracking(); }},
        {"AtPark", [&] { (void)driver->get_at_park(); }},
        {"AtHome", [&] { (void)driver->get_at_home(); }},
        {"IsPulseGuiding", [&] { (void)driver->get_is_pulse_guiding(); }},
        {"SiderealTime", [&] { (void)driver->get_sidereal_time(); }},
        {"DeviceState", [&] { (void)driver->get_device_state(); }},
    };
    for (const auto& [name, call] : getters) {
        CAPTURE(name);
        // The time shows a read that waits behind a transaction; the count below shows one that sends its own. The
        // mount is slow in every try, so a try that a busy host stopped for longer than kLatency is repeated too.
        // Not kGetterBudget: the sanitizers alone can make DeviceState slower than that, and one transaction takes
        // kLatency.
        CHECK(returns_within(kLatency * 3 / 4, call));
    }
    CHECK(mount.transactions_served() == before);
    mount.set_reply_latency(milliseconds(0));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - a client write reads back before the next poll for every setter ConformU checks",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    REQUIRE(driver->get_connected());

    struct Case {
        const char* name;
        std::function<void()> write;
        std::function<bool()> read_back;
    };
    const std::vector<Case> cases = {
        {"Tracking", [&] { driver->set_tracking(true); }, [&] { return driver->get_tracking(); }},
        {"RightAscensionRate", [&] { driver->set_right_ascension_rate(0.5); },
         [&] { return driver->get_right_ascension_rate() == 0.5; }},
        {"DeclinationRate", [&] { driver->set_declination_rate(2.0); },
         [&] { return driver->get_declination_rate() == 2.0; }},
        {"GuideRate",
         [&] {
             alpacacore::GuideRate rate;
             rate.ra = 0.004;
             rate.dec = 0.003;
             driver->set_guide_rate(rate);
         },
         [&] { return driver->get_guide_rate().ra == 0.004 && driver->get_guide_rate().dec == 0.003; }},
        {"TargetRightAscension", [&] { driver->set_target_right_ascension(5.5); },
         [&] { return driver->get_target_right_ascension() == 5.5; }},
        {"TargetDeclination", [&] { driver->set_target_declination(-12.25); },
         [&] { return driver->get_target_declination() == -12.25; }},
        {"SiteElevation", [&] { driver->set_site_elevation(250.0); },
         [&] { return driver->get_site_elevation() == 250.0; }},
        {"SlewSettleTime", [&] { driver->set_slew_settle_time(3); },
         [&] { return driver->get_slew_settle_time() == 3; }},
        {"ApertureDiameter", [&] { driver->set_aperture_diameter(0.2); },
         [&] { return driver->get_aperture_diameter() == 0.2; }},
        {"FocalLength", [&] { driver->set_focal_length(1.2); }, [&] { return driver->get_focal_length() == 1.2; }},
    };
    for (const auto& c : cases) {
        CAPTURE(c.name);
        bool read = false;
        // Written again before each try: a read-back that asks the mount once after a write is slow in all of them.
        const bool fast = returns_within(
            kGetterBudget, [&] { read = c.read_back(); },
            [&] {
                mount.set_reply_latency(milliseconds(0));
                c.write();  // on a fast link: the write may reach the board
                mount.set_reply_latency(kLatency);
            });
        mount.set_reply_latency(milliseconds(0));
        CHECK(read);
        CHECK(fast);
    }
    driver->set_declination_rate(0.0);
    driver->set_right_ascension_rate(0.0);
    driver->set_tracking(false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - a poll that sampled before a rate setter anchored cannot undo the anchor (PR #221)",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    mount.jump_axis_degrees(2, 45.0);
    driver->set_right_ascension_rate(0.0);
    const double before = driver->get_right_ascension();
    const auto started = std::chrono::steady_clock::now();

    // The mount and the model disagree by 72 arcsec. A poll samples the mount
    // (slowly: each transaction takes 100 ms) while the rate write anchors the
    // model in place; that poll must be dropped, or its raw angle re-anchors
    // the model on the jump and ConformU reads a rate error.
    mount.jump_axis_degrees(1, 0.02);
    mount.set_reply_latency(kLatency);
    const int frames = mount.frames_seen('j');
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    clock.advance(milliseconds(150));  // wakes the poll
    REQUIRE(mount.wait_for_frames('j', frames + 1, kRendezvous));
    driver->set_right_ascension_rate(0.5);
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(10)));
    mount.set_reply_latency(milliseconds(0));

    // The model runs on the task clock and RA's LST on host time (decision
    // 0001): let task time catch up with the wall time this case took (the 150 ms
    // advanced above included), so the two agree as they do in service.
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    clock.advance(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(elapsed) -
                                                                       milliseconds(150)));
    const double after = driver->get_right_ascension();
    // Model motion only: the new offset (0.5 s of RA per sidereal second) runs
    // for the time the setter took, and is far under the jump (1.3e-3 h).
    CHECK(std::abs(after - before) < 0.5 / 3600.0 * elapsed + 5e-5);
    driver->set_right_ascension_rate(0.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - a poll that sampled before a Sync cannot put the old position back",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    const double lst = driver->get_sidereal_time();
    const double target_ra = std::fmod(lst - 3.0 + 24.0, 24.0);
    const double target_dec = 50.0;
    REQUIRE(std::abs(driver->get_declination() - target_dec) > 10.0);

    // Park a poll between its sample (the mount still at home) and its publish.
    // The connect's first poll is over once the poll is parked on the clock.
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    std::promise<void> in_hook;
    std::promise<void> release;
    auto released = release.get_future().share();
    std::atomic<bool> first{true};
    sw::seams_for_testing(*driver).status_poll_after_sample.set([&] {
        if (first.exchange(false)) {
            in_hook.set_value();
            released.wait();
        }
    });
    clock.advance(milliseconds(150));
    REQUIRE(in_hook.get_future().wait_for(kRendezvous) == std::future_status::ready);

    // The client syncs while that stale frame is parked ...
    std::thread syncer([&] { driver->sync_to_coordinates(target_ra, target_dec); });
    for (int i = 0; i < 400; ++i) {
        if (std::abs(mount.axis_degrees(2)) > 1.0) {
            break;  // the sync's position write has reached the board
        }
        std::this_thread::sleep_for(milliseconds(10));
    }
    for (int i = 0; i < 100 && clock.wait_for_waiters(1, milliseconds(20)); ++i) {
        clock.advance(milliseconds(50));  // whatever the sync waits on
        std::this_thread::sleep_for(milliseconds(10));
    }
    syncer.join();

    // ... and the frame is then published: it is dropped, so the read lands on
    // the synced position, not on the pre-sync one.
    release.set_value();
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(10)));
    sw::seams_for_testing(*driver).status_poll_after_sample.set(nullptr);
    CHECK(std::abs(driver->get_declination() - target_dec) < 1.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - a poll that sampled before a board read cannot put the older position back",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));

    // A slow poll has read both positions (the mount at home) and is still
    // reading the status when the mount moves and SetPark reads it from the
    // board. That direct read is the newer one, though the poll ends after it.
    mount.set_reply_latency(kLatency);
    const int frames = mount.frames_seen('j');
    clock.advance(milliseconds(150));  // wakes the poll
    REQUIRE(mount.wait_for_frames('j', frames + 2, kRendezvous));
    mount.jump_axis_degrees(2, 30.0);
    driver->set_park();
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(10)));
    mount.set_reply_latency(milliseconds(0));

    // 30 deg off the pole, not the home position the poll sampled.
    CHECK(std::abs(driver->get_declination() - 60.0) < 1.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - asynchronous initiators make no position read", "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    // No poll runs after the connect's first one: the clock never moves.
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    // The slew bodies never run, so only each initiator's own traffic counts.
    sw::seams_for_testing(*driver).slew_spawn.set(
        [&clock](std::function<void()>) { return clock.spawn_without_body(); });

    const auto position_reads = [&](const std::function<void()>& initiator) {
        const int before = mount.frames_seen('j');
        initiator();
        return mount.frames_seen('j') - before;
    };
    driver->set_tracking(true);  // equatorial slews need Tracking (open-astro#1274)
    const double lst = driver->get_sidereal_time();
    CHECK(position_reads([&] { driver->move_axis(1, 0.0); }) == 0);  // nothing moving: the no-op
    CHECK(position_reads([&] { driver->move_axis(1, 1.0); }) == 0);
    CHECK(position_reads([&] { driver->move_axis(1, 0.0); }) == 0);  // the stop of that motion
    CHECK(position_reads([&] { driver->slew_to_coordinates_async(std::fmod(lst - 2.0 + 24.0, 24.0), 40.0); }) == 0);
    CHECK(position_reads([&] { driver->find_home(); }) == 0);
    CHECK(position_reads([&] { driver->park(); }) == 0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - MoveAxis anchors the model where it changes the rate with no board read",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    constexpr double kRate = 3.0;  // deg/s on the Dec axis

    // One step lets a poll run and settle: the model is anchored on its frame.
    // The fake board never moves, so no later poll may run; the poll waits
    // 100 ms of task time, and the three 30 ms spans below stay under that
    // in all. The model alone must carry the motion.
    step(clock, milliseconds(400));
    const double at_rest = driver->get_declination();

    // Start: the six transactions of the stop and start take 5 ms of task
    // time each. The new rate applies from the start, not from the anchor
    // or from the first of those transactions.
    mount.set_reply_hook([&clock] { clock.advance(milliseconds(5)); });
    driver->move_axis(1, kRate);
    mount.set_reply_hook({});
    const double started = driver->get_declination();
    CHECK(std::abs(started - at_rest) < 0.02);

    // A new rate on the moving axis: the 0.09 deg covered so far is kept.
    clock.advance(milliseconds(30));
    const double moving = driver->get_declination();
    REQUIRE(std::abs(moving - started) > 0.05);
    driver->move_axis(1, -kRate);
    const double reversed = driver->get_declination();
    CHECK(std::abs(reversed - moving) < 0.02);

    // Stop: the motion up to the stop is kept too.
    clock.advance(milliseconds(30));
    const double moving_back = driver->get_declination();
    REQUIRE(std::abs(moving_back - reversed) > 0.05);
    driver->move_axis(1, 0.0);
    CHECK(std::abs(driver->get_declination() - moving_back) < 0.02);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - the dead-reckoned position follows the task clock, not wall time (open-astro#1405)",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    driver->set_right_ascension_rate(10.0);  // an offset session: the poll holds the model
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    const double before = driver->get_right_ascension();

    // 5 s of task time pass in a few ms of wall time. The offset RA axis runs
    // at the commanded rate, so the model must have moved by about 5 s x rate;
    // on the wall clock it moved by the few ms the case took.
    step(clock, seconds(5));
    const double after = driver->get_right_ascension();
    CHECK(std::abs(after - before) > 1.0 / 3600.0);
    driver->set_right_ascension_rate(0.0);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - a rate write does not hide a GOTO the poll measured", "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);

    // A GOTO-mode run the driver did not start (one that survived a relink,
    // say): no driver flag is set, so Slewing answers from the frame.
    // ":G" is a motion command, refused by the raw command policy unless the device allows it (#2818).
    driver->set_allow_raw_motion_commands(true);
    driver->command_blind(":G200", true);  // Dec axis to GOTO mode
    mount.hold_running(2, true);           // and ":f" reports it running
    step(clock, milliseconds(150));        // a poll measures it
    REQUIRE(driver->get_slewing());

    // The rate setter re-anchors the model in place (PR #221). That drops the
    // poll in flight, but the board did not change: Slewing stays true.
    driver->set_declination_rate(1.0);
    CHECK(driver->get_slewing());
    mount.hold_running(2, false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - DeviceState TimeStamp is when the poll measured, and a stale frame is still served",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);

    // Fresh: the stamp is about now.
    auto stamp = parse_timestamp(time_stamp_of(*driver));
    CHECK(std::abs(std::chrono::duration<double>(std::chrono::system_clock::now() - stamp).count()) < 1.0);

    // The poll stops sampling while the task clock moves on 3 s: the connect-time
    // frame is now older than the 200 ms freshness bound.
    sw::set_status_poll_paused_for_testing(*driver, true);
    step(clock, milliseconds(1500));
    step(clock, milliseconds(1500));
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_connected());

    // Stale is served, not refused, and the stamp says how old it is.
    CHECK_NOTHROW(driver->get_right_ascension());
    CHECK_FALSE(driver->get_device_state().empty());
    stamp = parse_timestamp(time_stamp_of(*driver));
    const double age = std::chrono::duration<double>(std::chrono::system_clock::now() - stamp).count();
    CHECK(age > 2.5);
    CHECK(age < 3.5);
    sw::set_status_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - a frame older than the link-loss bound with no latch is a lost link",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);

    // A poll that stopped answering the clock publishes nothing: no fault is
    // latched, yet the frame is older than util::kLinkStalenessBound.
    sw::set_status_poll_paused_for_testing(*driver, true);
    step(clock, alpacacore::util::kLinkStalenessBound - seconds(1));
    CHECK_NOTHROW(driver->get_right_ascension());  // 29 s old: stale, served
    step(clock, seconds(2));
    CHECK(driver->get_link_fault().empty());
    require_alpaca_error([&] { driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->get_guide_rate(); }, alpacacore::AlpacaError::NotConnected);  // rule 3
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);
    sw::set_status_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - a frame that expires during a position read is refused", "[skywatcher][snapshot]") {
    alpacacore::test::TaskClockWithReadHook clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    sw::set_status_poll_paused_for_testing(*driver, true);
    constexpr auto last_tick = std::chrono::nanoseconds(1);
    step(clock.inner, alpacacore::util::kLinkStalenessBound - last_tick);
    CHECK_NOTHROW(driver->get_right_ascension());

    // Connected and the first guard of a position read ask the same link and frame-age questions.
    // Let those reads finish at the last valid timestamp, then cross the bound before serving the position.
    int connected_reads = 0;
    clock.on_now = [&] { ++connected_reads; };
    REQUIRE(driver->get_connected());
    REQUIRE(connected_reads > 0);
    std::promise<void> checked_connection;
    auto checked = checked_connection.get_future();
    auto ticked = std::async(std::launch::async, [&] {
        if (checked.wait_for(kRendezvous) != std::future_status::ready) return false;
        clock.inner.advance(last_tick);
        return true;
    });
    bool crossed_in_getter = false;
    clock.on_now = [&] {
        if (--connected_reads == 0) {
            checked_connection.set_value();
            crossed_in_getter = ticked.wait_for(kRendezvous) == std::future_status::ready;
        }
    };
    const int error = alpacacore::test::error_code_of([&] { (void)driver->get_right_ascension(); });
    clock.on_now = nullptr;
    REQUIRE(ticked.get());
    REQUIRE(crossed_in_getter);
    CHECK(error == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - Connected=true relinks a stale-frame lost link", "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);

    // The poll stops answering the clock: no latch, the frame ages out.
    sw::set_status_poll_paused_for_testing(*driver, true);
    step(clock, alpacacore::util::kLinkStalenessBound + seconds(1));
    REQUIRE_FALSE(driver->get_connected());

    // Connected=true with the poll still paused must not hit the idempotency
    // return: it relinks, re-seeds the frame and restarts the poll.
    driver->set_connected(true);
    sw::set_status_poll_paused_for_testing(*driver, false);
    CHECK(driver->get_connected());
    CHECK_NOTHROW(driver->get_right_ascension());
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - stale-frame lost link past the window, then relinked: both axes stop",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    driver->set_tracking(true);
    const std::thread::id poll = status_poll_thread(clock);
    driver->move_axis(1, FakeSkyWatcherMount::kSiderealDegPerSec * 8.0);
    REQUIRE(mount.axis_running(1));
    REQUIRE(mount.axis_running(2));

    // The poll stops answering the clock: no latch, the frame ages out.
    sw::set_status_poll_paused_for_testing(*driver, true);
    step_poll(clock, poll, alpacacore::util::kLinkStalenessBound + seconds(1));
    REQUIRE_FALSE(driver->get_connected());

    // The mount kept turning unattended for longer than the preserve window,
    // counted from when the frame crossed the bound (open-astro#521).
    clock.advance(sw::detail::relink_motion_preserve_window() + seconds(5));
    REQUIRE(mount.axis_running(1));

    driver->set_connected(true);
    sw::set_status_poll_paused_for_testing(*driver, false);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    driver->set_connected(false);
}

TEST_CASE("SkyWatcher snapshot - UDP link pulled past the window, then relinked: both axes stop",
          "[skywatcher][snapshot][udp]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    sw::ConnectionInfo info = endpoint(mount);
    info.response_timeout_ms = 100;
    const QuickWireWaits wire;
    auto driver = sw::create_skywatcher_telescope(0, info, 39.7392, -104.9903, 1609.0, wire.wrapper(), {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_tracking(true);  // RA axis turns
    const std::thread::id poll = status_poll_thread(clock);
    driver->move_axis(1, FakeSkyWatcherMount::kSiderealDegPerSec * 8.0);  // and Dec
    REQUIRE(mount.axis_running(1));
    REQUIRE(mount.axis_running(2));

    // The link goes quiet: nothing is asked of the mount by a client, and the
    // status poll alone latches the fault (decision 0009, stage one) ...
    mount.set_silent(true);
    for (int i = 0; i < 6 && driver->get_link_fault().empty(); ++i) {
        step_poll(clock, poll, milliseconds(150));
    }
    REQUIRE_FALSE(driver->get_link_fault().empty());
    CHECK(driver->get_connected());  // faulted, not lost

    // ... and past the staleness bound the link is lost (stage two), with
    // link_lost_at stamped for UDP too.
    step_poll(clock, poll, alpacacore::util::kLinkStalenessBound + seconds(1));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    require_alpaca_error([&] { driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);

    // The mount kept turning unattended for longer than the preserve window.
    clock.advance(sw::detail::relink_motion_preserve_window() + seconds(5));
    mount.set_silent(false);
    CHECK(mount.axis_running(1));
    CHECK(mount.axis_running(2));

    driver->set_connected(true);  // only the client's Connect relinks
    REQUIRE(driver->get_connected());
    CHECK_FALSE(mount.axis_running(1));
    CHECK_FALSE(mount.axis_running(2));
    CHECK_FALSE(driver->get_device_state().empty());
    driver->set_connected(false);
}

// Decision 0009 rule 1 (open-astro#1786): while Connected stays true on a young fault, a guide-rate write is
// refused with DriverException and stores nothing, and the getter refuses the same way; an out-of-range
// value is still InvalidValue first; a good poll restores writes.
TEST_CASE("SkyWatcher snapshot - a faulted link refuses guide-rate writes and a good poll restores them",
          "[skywatcher][snapshot][udp]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    sw::ConnectionInfo info = endpoint(mount);
    info.response_timeout_ms = 100;
    const QuickWireWaits wire;
    auto driver = sw::create_skywatcher_telescope(0, info, 39.7392, -104.9903, 1609.0, wire.wrapper(), {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_guide_rate({0.001, 0.002});

    mount.set_silent(true);
    for (int i = 0; i < 6 && driver->get_link_fault().empty(); ++i) {
        step(clock, milliseconds(150));
    }
    REQUIRE_FALSE(driver->get_link_fault().empty());
    REQUIRE(driver->get_connected());  // faulted, not lost

    const auto fault = alpacacore::AlpacaError::DriverException;
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(0.003); }, fault);
    require_alpaca_error([&] { driver->set_guide_rate_declination(0.003); }, fault);
    require_alpaca_error([&] { driver->set_guide_rate({0.003, 0.003}); }, fault);
    require_alpaca_error([&] { driver->get_guide_rate(); }, fault);  // reads refuse too (decision 0009 rule 1)
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(-1.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_guide_rate_declination(-1.0); }, alpacacore::AlpacaError::InvalidValue);

    mount.set_silent(false);
    for (int i = 0; i < 6 && !driver->get_link_fault().empty(); ++i) {
        step(clock, milliseconds(150));
    }
    REQUIRE(driver->get_link_fault().empty());
    CHECK(driver->get_guide_rate().ra == 0.001);  // the refused writes stored nothing
    CHECK(driver->get_guide_rate().dec == 0.002);
    driver->set_guide_rate_declination(0.003);
    CHECK(driver->get_guide_rate().ra == 0.001);
    CHECK(driver->get_guide_rate().dec == 0.003);
    driver->set_connected(false);
}

// Decision 0009 rules 1 and 3 (open-astro#1786): the target pair is commanded state. A young fault refuses a read of
// a set target and a write with DriverException while Connected stays true; a lost link and an explicit disconnect are
// NotConnected; an out-of-range write is InvalidValue first; a refused write changes neither the value nor its flag.
TEST_CASE("SkyWatcher snapshot - a faulted or lost link refuses the targets and the guide rate like the other reads",
          "[skywatcher][snapshot][udp]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount(FakeMountProfile::wave_100i(), clock);
    REQUIRE(mount.ok());
    sw::ConnectionInfo info = endpoint(mount);
    info.response_timeout_ms = 100;
    const QuickWireWaits wire;
    auto driver = sw::create_skywatcher_telescope(0, info, 39.7392, -104.9903, 1609.0, wire.wrapper(), {}, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_target_right_ascension(5.0);  // declination stays unset

    mount.set_silent(true);
    for (int i = 0; i < 6 && driver->get_link_fault().empty(); ++i) {
        step(clock, milliseconds(150));
    }
    REQUIRE_FALSE(driver->get_link_fault().empty());
    REQUIRE(driver->get_connected());  // faulted, not lost

    const auto fault = alpacacore::AlpacaError::DriverException;
    const auto invalid = alpacacore::AlpacaError::InvalidValue;
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, fault);
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, fault);
    require_alpaca_error([&] { driver->set_target_right_ascension(6.0); }, fault);
    require_alpaca_error([&] { driver->set_target_declination(10.0); }, fault);
    require_alpaca_error([&] { driver->set_target_right_ascension(25.0); }, invalid);
    require_alpaca_error([&] { driver->set_target_declination(95.0); }, invalid);

    mount.set_silent(false);
    for (int i = 0; i < 6 && !driver->get_link_fault().empty(); ++i) {
        step(clock, milliseconds(150));
    }
    REQUIRE(driver->get_link_fault().empty());
    CHECK(driver->get_target_right_ascension() == 5.0);  // the refused writes stored nothing
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_target_declination(10.0);
    CHECK(driver->get_target_declination() == 10.0);
    CHECK(driver->get_target_right_ascension() == 5.0);

    // Lost: the poll stops answering the clock and the frame ages past the bound.
    sw::set_status_poll_paused_for_testing(*driver, true);
    step(clock, alpacacore::util::kLinkStalenessBound + seconds(1));
    REQUIRE_FALSE(driver->get_connected());
    const auto lost = alpacacore::AlpacaError::NotConnected;
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, lost);
    require_alpaca_error([&] { (void)driver->get_target_declination(); }, lost);
    require_alpaca_error([&] { driver->set_target_right_ascension(6.0); }, lost);
    require_alpaca_error([&] { driver->set_target_declination(11.0); }, lost);
    require_alpaca_error([&] { driver->set_target_right_ascension(25.0); }, invalid);
    sw::set_status_poll_paused_for_testing(*driver, false);
    driver->set_connected(false);
}

// A connected driver answers; after an explicit disconnect the guide rate and the targets are NotConnected.
TEST_CASE("SkyWatcher snapshot - an explicit disconnect refuses the guide rate and the targets",
          "[skywatcher][snapshot]") {
    FakeTaskClock clock;
    FakeSkyWatcherMount mount;
    REQUIRE(mount.ok());
    auto driver = connected_driver(mount, clock);
    CHECK(driver->get_guide_rate().ra > 0.0);  // a sane sub-sidereal default
    CHECK(driver->get_guide_rate().dec > 0.0);
    CHECK(driver->get_guide_rate().ra <= 360.0 / 86164.0905);
    driver->set_guide_rate({0.001, 0.002});
    driver->set_target_right_ascension(5.0);
    CHECK(driver->get_guide_rate().ra == 0.001);
    CHECK(driver->get_target_right_ascension() == 5.0);

    driver->set_connected(false);
    const auto lost = alpacacore::AlpacaError::NotConnected;
    require_alpaca_error([&] { (void)driver->get_guide_rate(); }, lost);
    require_alpaca_error([&] { (void)driver->get_target_right_ascension(); }, lost);
    require_alpaca_error([&] { driver->set_target_declination(10.0); }, lost);
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(0.003); }, lost);
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(-1.0); }, alpacacore::AlpacaError::InvalidValue);
}
