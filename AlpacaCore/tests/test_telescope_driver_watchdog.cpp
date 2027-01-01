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

// open-astro#547 review findings: direct, hardware-free coverage of
// TelescopeDriver::stop_motion_if_client_silent()'s exception handling and
// in-flight-request bookkeeping, over a minimal stub rather than a vendor
// fake -- these are base-class behaviors, not driver-specific ones. Written
// RED FIRST against the code the review examined: before this fix,
// finding 2's case aborted (abort_slew()'s throw skipped the per-axis stop
// entirely) and finding 3's case left the watchdog permanently disarmed
// (silence_check_pending_ stayed false after a throwing probe).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/logging.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace {

// Minimal stub exercising only what stop_motion_if_client_silent() touches:
// get_connected(), get_slewing(), abort_slew(), get_can_move_axis(),
// move_axis(). Every other pure virtual returns an inert default. Throw
// behavior is scripted per call via the *_throw_countdown_ fields: N means
// "throw on the next N calls, then stop", 0 means "never throw".
class WatchdogUnitStubDriver final : public alpacacore::TelescopeDriver {
public:
    using TelescopeDriver::stop_motion_if_client_silent_impl;

    int get_device_number() const override { return 1; }
    std::function<void()> on_get_name;
    std::string get_name() const override {
        if (on_get_name) on_get_name();
        return "Watchdog Unit Stub";
    }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::Telescope; }
    std::string fallback_unique_id() const override { return "watchdog-unit-stub"; }
    std::string get_description() const override { return "unit-test stub"; }
    std::string get_driver_info() const override { return "unit-test stub driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 4; }
    std::atomic<bool> connected{true};
    bool get_connected() const override { return connected.load(); }
    void set_connected(bool) override {}
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }
    std::chrono::system_clock::time_point get_utc_date() const override { return {}; }
    void set_utc_date(std::chrono::system_clock::time_point) override {}
    alpacacore::AlignmentMode get_alignment_mode() const override { return alpacacore::AlignmentMode::GermanPolar; }
    double get_altitude() const override { return 0.0; }
    double get_aperture_diameter() const override { return 0.0; }
    void set_aperture_diameter(double) override {}
    double get_aperture_area() const override { return 0.0; }
    bool get_at_home() const override { return false; }
    bool get_at_park() const override { return false; }
    double get_azimuth() const override { return 0.0; }
    bool get_can_find_home() const override { return false; }
    bool get_can_park() const override { return false; }
    bool get_can_pulse_guide() const override { return false; }
    bool get_is_pulse_guiding() const override { return false; }
    bool get_can_set_declination_rate() const override { return false; }
    bool get_can_set_guide_rates() const override { return false; }
    bool get_can_set_park() const override { return false; }
    bool get_can_set_pier_side() const override { return false; }
    bool get_can_set_right_ascension_rate() const override { return false; }
    bool get_can_set_tracking() const override { return false; }
    bool get_can_slew_alt_az() const override { return false; }
    bool get_can_slew_alt_az_async() const override { return false; }
    bool get_can_sync_alt_az() const override { return false; }
    bool get_can_slew() const override { return false; }
    bool get_can_slew_async() const override { return false; }
    bool get_can_sync() const override { return false; }
    bool get_can_unpark() const override { return false; }
    double get_declination() const override { return 0.0; }
    double get_declination_rate() const override { return 0.0; }
    void set_declination_rate(double) override {}
    bool get_tracking() const override { return true; }
    void set_tracking(bool) override {}
    double get_focal_length() const override { return 0.0; }
    void set_focal_length(double) override {}
    // The guide-rate pair, under its own leaf lock, for the base per-axis setters (#2465). `on_get_guide_rate`, set
    // before any thread starts, runs after each read has copied the pair (outside that lock) and receives the read's
    // 1-based number, so a read parked there returns the pair as it was when it read it.
    alpacacore::GuideRate get_guide_rate() const override {
        const int call = ++guide_rate_reads;
        alpacacore::GuideRate copy;
        {
            const std::lock_guard<std::mutex> lock(guide_rate_mutex);
            copy = guide_rate;
        }
        if (on_get_guide_rate) {
            on_get_guide_rate(call);
        }
        return copy;
    }
    void set_guide_rate(const alpacacore::GuideRate& rate) override {
        const std::lock_guard<std::mutex> lock(guide_rate_mutex);
        guide_rate = rate;
    }
    mutable std::mutex guide_rate_mutex;
    alpacacore::GuideRate guide_rate{0.001, 0.001};
    mutable std::atomic<int> guide_rate_reads{0};
    std::function<void(int)> on_get_guide_rate;
    double get_right_ascension() const override { return 0.0; }
    double get_right_ascension_rate() const override { return 0.0; }
    void set_right_ascension_rate(double) override {}
    int get_side_of_pier() const override { return 0; }
    void set_side_of_pier(int) override {}
    int get_destination_side_of_pier(double, double) const override { return 0; }
    alpacacore::EquatorialSystem get_equatorial_system() const override {
        return alpacacore::EquatorialSystem::Topocentric;
    }
    bool get_does_refraction() const override { return false; }
    void set_does_refraction(bool) override {}
    int get_slew_settle_time() const override { return 0; }
    void set_slew_settle_time(int) override {}
    double get_sidereal_time() const override { return 0.0; }
    double get_site_elevation() const override { return 0.0; }
    void set_site_elevation(double) override {}
    double get_site_latitude() const override { return 0.0; }
    void set_site_latitude(double) override {}
    double get_site_longitude() const override { return 0.0; }
    void set_site_longitude(double) override {}

    // --- The fields the watchdog actually probes --------------------------
    std::atomic<bool> slewing{false};
    std::atomic<int> get_slewing_throw_countdown{0};
    std::function<void()> on_get_slewing;
    bool get_slewing() const override {
        if (on_get_slewing) on_get_slewing();
        if (get_slewing_throw_countdown.load() > 0) {
            const_cast<std::atomic<int>&>(get_slewing_throw_countdown).fetch_sub(1);
            throw std::runtime_error("simulated transient link fault");
        }
        return slewing.load();
    }

    std::atomic<int> aborts{0};
    std::atomic<int> abort_throw_countdown{0};
    std::function<void()> on_abort_slew;  // runs inside the watchdog's stop, before its lease clear (#2922)
    void abort_slew() override {
        ++aborts;
        if (on_abort_slew) {
            on_abort_slew();
        }
        if (abort_throw_countdown.load() > 0) {
            abort_throw_countdown.fetch_sub(1);
            throw std::runtime_error("simulated abort_slew failure");
        }
        slewing.store(false);
    }

    std::atomic<int> move_axis_calls{0};
    std::atomic<int> move_axis_throw_countdown{0};
    std::vector<std::pair<int, double>> moves;  // every move_axis() call, in order (#2771)
    std::function<void(int)> on_move_axis;
    void move_axis(int axis, double rate) override {
        moves.emplace_back(axis, rate);
        ++move_axis_calls;
        if (on_move_axis) on_move_axis(axis);
        if (move_axis_throw_countdown.load() > 0) {
            move_axis_throw_countdown.fetch_sub(1);
            throw std::runtime_error("simulated move_axis failure");
        }
    }

    double get_target_declination() const override { return 0.0; }
    void set_target_declination(double) override {}
    double get_target_right_ascension() const override { return 0.0; }
    void set_target_right_ascension(double) override {}
    int get_tracking_rate() const override { return 0; }
    void set_tracking_rate(int) override {}
    std::vector<int> get_tracking_rates() const override { return {}; }
    void find_home() override {}
    void park() override {}
    void pulse_guide(int, int) override {}
    void set_park() override {}
    void slew_to_coordinates(double, double) override {}
    void slew_to_coordinates_async(double, double) override {}
    void slew_to_target() override {}
    void slew_to_target_async() override {}
    void sync_to_coordinates(double, double) override {}
    void sync_to_target() override {}
    void unpark() override {}
    std::function<void(int)> on_get_can_move_axis;
    bool get_can_move_axis(int axis) const override {
        if (on_get_can_move_axis) on_get_can_move_axis(axis);
        return axis != fixed_axis.load();
    }
    std::atomic<int> fixed_axis{-1};  ///< an axis get_can_move_axis() reports as unable to move
    std::pair<double, double> get_axis_rate_range(int) const override { return {0.0, 0.0}; }
    void slew_to_alt_az(double, double) override {}
    void slew_to_alt_az_async(double, double) override {}
    void sync_to_alt_az(double, double) override {}
};

}  // namespace

// Finding 2: a throwing abort_slew() must not skip the per-axis stop --
// abort_slew() is "belt", move_axis(axis, 0) is "braces", and the whole
// point of having both is that one working when the other doesn't.
TEST_CASE("TelescopeDriver watchdog - a throwing abort_slew still runs the per-axis stop",
          "[telescope][watchdog][unit]") {
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.abort_throw_countdown.store(1);  // abort_slew() throws exactly once

    const auto t0 = std::chrono::steady_clock::now();
    driver.note_client_activity(t0);

    REQUIRE(driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(31), std::chrono::seconds(30)));

    CHECK(driver.aborts.load() == 1);
    CHECK(driver.move_axis_calls.load() == 2);  // both axes, despite the throw
}

// Finding 3: a probe (get_slewing()) that throws must re-arm rather than
// permanently disarm the watchdog -- otherwise a transient link fault (the
// exact case open-astro#521 exists for) silences this device until another
// client request happens to land, which during a runaway may never come.
TEST_CASE("TelescopeDriver watchdog - a throwing probe re-arms for the next tick", "[telescope][watchdog][unit]") {
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.get_slewing_throw_countdown.store(1);  // get_slewing() throws exactly once

    const auto t0 = std::chrono::steady_clock::now();
    driver.note_client_activity(t0);

    // First tick: the probe throws. Nothing was found slewing (we never
    // got that far), nothing was stopped, and the watchdog must retry.
    CHECK_FALSE(driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(31), std::chrono::seconds(30)));
    CHECK(driver.aborts.load() == 0);

    // Second tick, no further client activity: the probe now succeeds and
    // finds the mount still slewing. A watchdog that failed to re-arm after
    // the first tick's exception would silently skip this forever.
    CHECK(driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(32), std::chrono::seconds(30)));
    CHECK(driver.aborts.load() == 1);
}

// Review finding (#628): a probe that keeps throwing (a connected-but-faulted
// mount, e.g. iOptron's device_faulted_ state) must keep retrying every tick
// but must not write one ERROR line per tick for the whole silence episode.
TEST_CASE("TelescopeDriver watchdog - a persistently throwing probe retries every tick but logs once",
          "[telescope][watchdog][unit]") {
    struct ErrorCounter {
        std::atomic<int> retry_lines{0};
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ErrorCounter() {
            alpacacore::logging::set_log_sink(
                [this](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                    if (level == alpacacore::logging::LogLevel::Error &&
                        message.find("will retry") != std::string_view::npos) {
                        ++retry_lines;
                    }
                });
        }
        ~ErrorCounter() { alpacacore::logging::set_log_sink(previous); }
    } counter;

    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.get_slewing_throw_countdown.store(1000);

    const auto t0 = std::chrono::steady_clock::now();
    driver.note_client_activity(t0);

    for (int tick = 1; tick <= 5; ++tick) {
        CHECK_FALSE(
            driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(30 + tick), std::chrono::seconds(30)));
    }
    CHECK(driver.get_slewing_throw_countdown.load() == 1000 - 5);  // still probed on every tick
    CHECK(counter.retry_lines.load() == 1);

    // A new client request starts a new silence episode, which may log again.
    const auto t1 = t0 + std::chrono::seconds(100);
    driver.note_client_activity(t1);
    CHECK_FALSE(driver.stop_motion_if_client_silent(t1 + std::chrono::seconds(31), std::chrono::seconds(30)));
    CHECK(counter.retry_lines.load() == 2);
}

// Red-team finding: when every stop call throws (a transient link fault at
// the moment of the stop), nothing was stopped, so the watchdog must re-arm
// and retry on the next tick -- the same reasoning as a throwing probe.
// Otherwise the axis keeps running with the watchdog disarmed until another
// client request lands, which during a runaway may never come.
TEST_CASE("TelescopeDriver watchdog - a stop where every call throws re-arms for the next tick",
          "[telescope][watchdog][unit]") {
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.abort_throw_countdown.store(1);      // abort_slew() throws once
    driver.move_axis_throw_countdown.store(2);  // both per-axis stops throw once

    const auto t0 = std::chrono::steady_clock::now();
    driver.note_client_activity(t0);

    // First tick: every stop call throws, so nothing was stopped.
    CHECK_FALSE(driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(31), std::chrono::seconds(30)));
    CHECK(driver.aborts.load() == 1);
    CHECK(driver.move_axis_calls.load() == 2);

    // Second tick, no further client activity: the stop now succeeds.
    CHECK(driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(32), std::chrono::seconds(30)));
    CHECK(driver.aborts.load() == 2);
}

// #3921: MoveAxis(axis, 0) on an axis with no jog commands nothing and returns, so it proves no stop. A GOTO that a
// failed AbortSlew left running is tried again on the next tick.
TEST_CASE("TelescopeDriver watchdog - a failed abort_slew is retried though the axis stops returned (#3921)",
          "[telescope][watchdog][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    SECTION("standard exception") { driver.abort_throw_countdown.store(1); }
    SECTION("non-standard exception") {
        driver.on_abort_slew = [failures = 1]() mutable {
            if (failures-- > 0) throw 1;
        };
    }

    const auto now = std::chrono::steady_clock::time_point{} + 1s;
    driver.note_client_activity(now);
    driver.stop_motion_if_client_silent(now + 30s, 30s);
    REQUIRE(driver.aborts.load() == 1);
    REQUIRE(driver.slewing.load());
    CHECK(driver.stop_motion_if_client_silent(now + 31s, 30s));
    CHECK(driver.aborts.load() == 2);
    // That one stopped the mount: the next tick has nothing to do.
    CHECK_FALSE(driver.stop_motion_if_client_silent(now + 32s, 30s));
    CHECK(driver.aborts.load() == 2);
}

// #3921: one axis stop returned, perhaps for an axis with no MoveAxis, and the other threw. The jog may run on, so it
// keeps the MoveAxis silence interval for the retry, and the stop is not reported as done.
TEST_CASE("TelescopeDriver watchdog - a stop one axis refused keeps the MoveAxis silence interval (#3921)",
          "[telescope][motion-watchdog][move-axis-lease][watchdog][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.abort_throw_countdown.store(1);
    driver.on_move_axis = [failures = 1](int axis) mutable {
        if (axis == 0 && failures-- > 0) throw std::runtime_error("simulated stop failure");
    };
    auto& book = driver.move_axis_leases();
    const auto now = std::chrono::steady_clock::time_point{} + 1s;
    driver.note_client_activity(now);
    book.note_move_axis("client-1", 0, 1.0, now, book.generation());

    CHECK_FALSE(driver.stop_motion_if_client_silent(now + 10s, 30s));
    REQUIRE(driver.aborts.load() == 1);
    CHECK(book.move_axis_running());
    CHECK(driver.stop_motion_if_client_silent(now + 11s, 30s));
    CHECK(driver.aborts.load() == 2);
    CHECK_FALSE(book.move_axis_running());
}

// #3921: the driver took both axis stops, so no MoveAxis is noted any more, but the jog runs on. The retry goes out
// on the next tick, not at the longer configured interval, until a request arrives.
TEST_CASE("TelescopeDriver watchdog - the retry after a failed abort_slew keeps the interval that tripped (#3921)",
          "[telescope][motion-watchdog][move-axis-lease][watchdog][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.abort_throw_countdown.store(2);
    auto& book = driver.move_axis_leases();
    const auto now = std::chrono::steady_clock::time_point{} + 1s;
    driver.note_client_activity(now);
    book.note_move_axis("client-1", 0, 1.0, now, book.generation());

    CHECK(driver.stop_motion_if_client_silent(now + 10s, 30s));
    REQUIRE(driver.aborts.load() == 1);
    REQUIRE(driver.slewing.load());
    REQUIRE_FALSE(book.move_axis_running());
    CHECK(driver.stop_motion_if_client_silent(now + 11s, 30s));
    CHECK(driver.aborts.load() == 2);

    // A request ends that, also one that arrives as the retry is about to stop: what still moves gets the configured
    // interval again.
    CHECK_FALSE(driver.stop_motion_if_client_silent_impl(now + 12s, 30s,
                                                         [&]() noexcept { driver.note_client_activity(now + 12s); }));
    CHECK_FALSE(driver.stop_motion_if_client_silent(now + 41s, 30s));
    CHECK(driver.aborts.load() == 2);
    CHECK(driver.stop_motion_if_client_silent(now + 42s, 30s));
    CHECK(driver.aborts.load() == 3);
    CHECK_FALSE(driver.slewing.load());
}

TEST_CASE("TelescopeDriver watchdog - an unarmed silence check sends no stop", "[telescope][watchdog][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);

    const auto now = std::chrono::steady_clock::time_point{} + 31s;
    CHECK_FALSE(driver.stop_motion_if_client_silent(now, 30s));
    CHECK(driver.aborts.load() == 0);
    CHECK(driver.moves.empty());
}

TEST_CASE("TelescopeDriver watchdog - a non-standard probe failure retries until it can stop",
          "[telescope][watchdog][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.on_get_slewing = [failures = 2]() mutable {
        if (failures > 0) {
            --failures;
            throw 1;
        }
    };

    const auto now = std::chrono::steady_clock::time_point{} + 1s;
    driver.note_client_activity(now);
    CHECK_FALSE(driver.stop_motion_if_client_silent(now + 30s, 30s));
    CHECK_FALSE(driver.stop_motion_if_client_silent(now + 31s, 30s));
    CHECK(driver.aborts.load() == 0);
    CHECK(driver.stop_motion_if_client_silent(now + 32s, 30s));
    CHECK(driver.aborts.load() == 1);
}

TEST_CASE("TelescopeDriver watchdog - a throwing axis capability check skips that axis and still stops the other",
          "[telescope][watchdog][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.abort_throw_countdown.store(1);

    SECTION("standard exception") {
        driver.on_get_can_move_axis = [](int axis) {
            if (axis == 0) throw std::runtime_error("simulated capability failure");
        };
    }
    SECTION("non-standard exception") {
        driver.on_get_can_move_axis = [](int axis) {
            if (axis == 0) throw 1;
        };
    }

    const auto now = std::chrono::steady_clock::time_point{} + 1s;
    driver.note_client_activity(now);
    CHECK_FALSE(driver.stop_motion_if_client_silent(now + 30s, 30s));  // axis 0 may still move (#3921)
    CHECK(driver.aborts.load() == 1);
    REQUIRE(driver.moves.size() == 1);
    CHECK(driver.moves.front() == std::make_pair(1, 0.0));
}

TEST_CASE("TelescopeDriver watchdog - an axis the mount cannot move gets no stop", "[telescope][watchdog][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.fixed_axis.store(0);

    const auto now = std::chrono::steady_clock::time_point{} + 1s;
    driver.note_client_activity(now);
    CHECK(driver.stop_motion_if_client_silent(now + 30s, 30s));
    CHECK(driver.aborts.load() == 1);
    REQUIRE(driver.moves.size() == 1);
    CHECK(driver.moves.front() == std::make_pair(1, 0.0));
}

TEST_CASE("TelescopeDriver watchdog - a non-standard stop failure still allows the next axis to stop",
          "[telescope][watchdog][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    driver.on_abort_slew = [] { throw 1; };
    driver.on_move_axis = [](int axis) {
        if (axis == 0) throw 1;
    };

    const auto now = std::chrono::steady_clock::time_point{} + 1s;
    driver.note_client_activity(now);
    CHECK_FALSE(driver.stop_motion_if_client_silent(now + 30s, 30s));  // axis 0 may still move (#3921)
    CHECK(driver.aborts.load() == 1);
    REQUIRE(driver.moves.size() == 2);
    CHECK(driver.moves.front() == std::make_pair(0, 0.0));
    CHECK(driver.moves.back() == std::make_pair(1, 0.0));
}

TEST_CASE("TelescopeDriver watchdog - activity during the pending flag clear keeps the check armed",
          "[telescope][watchdog][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    const auto last_activity = std::chrono::steady_clock::time_point{} + 1s;
    const auto check_at = last_activity + 30s;
    driver.note_client_activity(last_activity);

    SECTION("a new client activity stamp arrives") {
        CHECK_FALSE(driver.stop_motion_if_client_silent_impl(
            check_at, 30s, [&]() noexcept { driver.note_client_activity(check_at); }));
    }
    SECTION("a client request starts") {
        CHECK_FALSE(
            driver.stop_motion_if_client_silent_impl(check_at, 30s, [&]() noexcept { driver.begin_client_request(); }));
        driver.end_client_request();
    }

    CHECK(driver.aborts.load() == 0);
    CHECK(driver.moves.empty());
    CHECK(driver.stop_motion_if_client_silent(check_at + 30s, 30s));
    CHECK(driver.aborts.load() == 1);
}

// Finding 1's mechanism, at the base-class level: a request the router
// marked "in flight" (begin_client_request()) must be treated as activity
// for as long as it stays in flight, even with no further
// note_client_activity() call and even past the interval.
TEST_CASE("TelescopeDriver watchdog - an in-flight request is never treated as silence",
          "[telescope][watchdog][unit]") {
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);

    const auto t0 = std::chrono::steady_clock::now();
    driver.note_client_activity(t0);
    driver.begin_client_request();

    // Ticks well past the interval, with the request still in flight and no
    // further note_client_activity() -- must never trip.
    CHECK_FALSE(driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(31), std::chrono::seconds(30)));
    CHECK_FALSE(driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(62), std::chrono::seconds(30)));
    CHECK(driver.aborts.load() == 0);

    // Once the request completes, silence starts counting again from here.
    driver.end_client_request();
    CHECK_FALSE(driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(63), std::chrono::seconds(30)));
    CHECK(driver.stop_motion_if_client_silent(t0 + std::chrono::seconds(93), std::chrono::seconds(30)));
    CHECK(driver.aborts.load() == 1);
}

// Falsified by: TelescopeDriver::set_guide_rate_right_ascension() and set_guide_rate_declination() without the
// guide_rate_axis_mutex_ lock (the Dec write reads the old pair while the RA write is parked in its read, and the RA
// write then puts Dec back) (#2465).
TEST_CASE("TelescopeDriver - concurrent per-axis guide rate writes keep both axes", "[telescope][unit]") {
    WatchdogUnitStubDriver driver;
    alpacacore::test::Latch ra_in_read;   // the RA write's read parks here
    alpacacore::test::Latch dec_in_read;  // marks the Dec write's read; already open, never blocks
    dec_in_read.release();
    driver.on_get_guide_rate = [&](int call) {
        if (call == 1) {
            ra_in_read.block();
        } else if (call == 2) {
            dec_in_read.block();
        }
    };
    std::thread ra([&] { driver.set_guide_rate_right_ascension(0.004); });
    REQUIRE(ra_in_read.wait_entered());
    std::thread dec([&] { driver.set_guide_rate_declination(0.005); });
    {
        // Without the base lock the Dec write reaches its read at once; with it, it waits for the RA write, so this
        // wait only times out. Either way the RA write is released next.
        std::unique_lock<std::mutex> lock(dec_in_read.mutex);
        static_cast<void>(
            dec_in_read.cv.wait_for(lock, std::chrono::milliseconds(300), [&] { return dec_in_read.entered; }));
    }
    ra_in_read.release();
    ra.join();
    dec.join();
    const auto rate = driver.get_guide_rate();
    CHECK(rate.ra == 0.004);
    CHECK(rate.dec == 0.005);
}

// open-astro#2771: the MoveAxis lease's expiry stop and the shorter MoveAxis silence interval, at the base class.

TEST_CASE("TelescopeDriver lease - an expired MoveAxis lease sends exactly one axis stop",
          "[telescope][motion-watchdog][move-axis-lease][unit]") {
    WatchdogUnitStubDriver driver;
    auto& book = driver.move_axis_leases();
    REQUIRE(book.set_lease("client-1", 3));
    const auto t0 = std::chrono::steady_clock::now();
    book.note_move_axis("client-1", 1, 2.0, t0, book.generation());

    CHECK(driver.stop_expired_move_axis_leases(t0 + std::chrono::milliseconds(2999)) == 0);
    CHECK(driver.moves.empty());
    // The 1 s timer tick that first sees the deadline stops the axis, with the driver's own axis stop.
    CHECK(driver.stop_expired_move_axis_leases(t0 + std::chrono::seconds(3)) == 1);
    REQUIRE(driver.moves.size() == 1);
    CHECK(driver.moves.front() == std::make_pair(1, 0.0));
    CHECK(driver.stop_expired_move_axis_leases(t0 + std::chrono::seconds(4)) == 0);
    CHECK(driver.moves.size() == 1);
    CHECK(driver.aborts.load() == 0);
}

TEST_CASE("TelescopeDriver lease - a failing expiry stop is logged and does not escape the timer thread",
          "[telescope][motion-watchdog][move-axis-lease][unit]") {
    struct ErrorCounter {
        std::atomic<int> failed_lines{0};
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        ErrorCounter() {
            alpacacore::logging::set_log_sink(
                [this](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                    if (level == alpacacore::logging::LogLevel::Error &&
                        message.find("MoveAxis lease stop failed") != std::string_view::npos &&
                        message.find("simulated move_axis failure") != std::string_view::npos) {
                        ++failed_lines;
                    }
                });
        }
        ~ErrorCounter() { alpacacore::logging::set_log_sink(previous); }
    } counter;
    WatchdogUnitStubDriver driver;
    driver.move_axis_throw_countdown.store(1);
    auto& book = driver.move_axis_leases();
    REQUIRE(book.set_lease("client-1", 1));
    const auto t0 = std::chrono::steady_clock::now();
    book.note_move_axis("client-1", 0, 1.0, t0, book.generation());
    CHECK(driver.stop_expired_move_axis_leases(t0 + std::chrono::seconds(1)) == 0);
    CHECK(driver.move_axis_calls.load() == 1);
    CHECK(counter.failed_lines.load() == 1);
}

TEST_CASE("TelescopeDriver lease - a non-standard stop failure leaves the other expired axis eligible",
          "[telescope][motion-watchdog][move-axis-lease][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.on_move_axis = [](int axis) {
        if (axis == 0) throw 1;
    };
    auto& book = driver.move_axis_leases();
    REQUIRE(book.set_lease("client-1", 1));
    const auto now = std::chrono::steady_clock::time_point{} + 1s;
    book.note_move_axis("client-1", 0, 1.0, now, book.generation());
    book.note_move_axis("client-1", 1, 1.0, now, book.generation());

    CHECK(driver.stop_expired_move_axis_leases(now + 1s) == 1);
    REQUIRE(driver.moves.size() == 2);
    CHECK(driver.moves.front() == std::make_pair(0, 0.0));
    CHECK(driver.moves.back() == std::make_pair(1, 0.0));
}

TEST_CASE("TelescopeDriver lease - an exception naming the telescope leaves nothing stopped on that tick",
          "[telescope][motion-watchdog][move-axis-lease][unit]") {
    using namespace std::chrono_literals;
    WatchdogUnitStubDriver driver;
    driver.on_get_name = [] { throw std::runtime_error("simulated name failure"); };
    auto& book = driver.move_axis_leases();
    REQUIRE(book.set_lease("client-1", 1));
    const auto now = std::chrono::steady_clock::time_point{} + 1s;
    book.note_move_axis("client-1", 0, 1.0, now, book.generation());

    CHECK(driver.stop_expired_move_axis_leases(now + 1s) == 0);
    CHECK(driver.moves.empty());
}

TEST_CASE("TelescopeDriver lease - a disconnected telescope drops its MoveAxis entries and stops nothing",
          "[telescope][motion-watchdog][move-axis-lease][unit]") {
    WatchdogUnitStubDriver driver;
    auto& book = driver.move_axis_leases();
    REQUIRE(book.set_lease("client-1", 2));
    const auto t0 = std::chrono::steady_clock::now();
    book.note_move_axis("client-1", 0, 1.0, t0, book.generation());
    driver.connected.store(false);
    CHECK(driver.stop_expired_move_axis_leases(t0 + std::chrono::seconds(5)) == 0);
    CHECK(driver.moves.empty());
    CHECK_FALSE(book.move_axis_running());
    // Reconnected: the old entry is gone, so a later tick sends nothing either.
    driver.connected.store(true);
    CHECK(driver.stop_expired_move_axis_leases(t0 + std::chrono::seconds(6)) == 0);
    CHECK(driver.moves.empty());
}

TEST_CASE("TelescopeDriver watchdog - a MoveAxis gets the MoveAxis silence interval and a GoTo the configured one",
          "[telescope][motion-watchdog][move-axis-lease][unit]") {
    using std::chrono::seconds;
    constexpr auto kConfigured = std::chrono::milliseconds(seconds(30));
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    auto& book = driver.move_axis_leases();

    // An unleased MoveAxis: stopped after kMoveAxisSilenceStopInterval of silence, not the configured 30 s.
    const auto t0 = std::chrono::steady_clock::now();
    driver.note_client_activity(t0);
    book.note_move_axis("client-1", 0, 1.0, t0, book.generation());
    CHECK_FALSE(driver.stop_motion_if_client_silent(t0 + alpacacore::util::kMoveAxisSilenceStopInterval - seconds(1),
                                                    kConfigured));
    CHECK(driver.stop_motion_if_client_silent(t0 + alpacacore::util::kMoveAxisSilenceStopInterval, kConfigured));
    CHECK(driver.aborts.load() == 1);

    // A GoTo ended the MoveAxis: the configured interval again.
    driver.slewing.store(true);
    const auto t1 = t0 + seconds(100);
    driver.note_client_activity(t1);
    book.note_motion_ended();
    CHECK_FALSE(driver.stop_motion_if_client_silent(t1 + seconds(29), kConfigured));
    CHECK(driver.stop_motion_if_client_silent(t1 + seconds(30), kConfigured));
    CHECK(driver.aborts.load() == 2);

    // A configured interval shorter than the MoveAxis one is kept for a MoveAxis too.
    driver.slewing.store(true);
    const auto t2 = t1 + seconds(100);
    driver.note_client_activity(t2);
    book.note_move_axis("client-1", 0, 1.0, t2, book.generation());
    CHECK(driver.stop_motion_if_client_silent(t2 + seconds(5), seconds(5)));
}

TEST_CASE("TelescopeDriver watchdog - a MoveAxis noted late after an AbortSlew gets the MoveAxis silence interval",
          "[telescope][motion-watchdog][move-axis-lease][unit]") {
    // open-astro#2855: the AbortSlew lands while the MoveAxis is in the driver, so the note is late. The axis still
    // runs on the mount: no lease, but the 10 s silence stop, not the configured 30 s.
    using std::chrono::seconds;
    constexpr auto kConfigured = std::chrono::milliseconds(seconds(30));
    WatchdogUnitStubDriver driver;
    driver.slewing.store(true);
    auto& book = driver.move_axis_leases();
    REQUIRE(book.set_lease("client-1", 2));
    const auto t0 = std::chrono::steady_clock::now();
    driver.note_client_activity(t0);
    const auto before = book.generation();  // the moveaxis route reads it, then calls move_axis()
    book.note_motion_ended();               // another client's AbortSlew
    book.note_move_axis("client-1", 0, 1.0, t0, before);
    CHECK(book.move_axis_running());
    CHECK(driver.stop_expired_move_axis_leases(t0 + seconds(5)) == 0);  // the late note got no lease
    CHECK(driver.moves.empty());
    CHECK_FALSE(driver.stop_motion_if_client_silent(t0 + alpacacore::util::kMoveAxisSilenceStopInterval - seconds(1),
                                                    kConfigured));
    CHECK(driver.stop_motion_if_client_silent(t0 + alpacacore::util::kMoveAxisSilenceStopInterval, kConfigured));
    CHECK(driver.aborts.load() == 1);
}

// open-astro#2856: the watchdog's own stop ends the MoveAxis it stopped, so a later slew that no telescope route
// started (a driver Action, a relink) gets the configured interval, not the MoveAxis one.
TEST_CASE(
    "TelescopeDriver watchdog - its own MoveAxis stop leaves a later slew no route started the configured interval",
    "[telescope][motion-watchdog][move-axis-lease][unit]") {
    using std::chrono::seconds;
    constexpr auto kConfigured = std::chrono::milliseconds(seconds(30));
    WatchdogUnitStubDriver driver;
    auto& book = driver.move_axis_leases();
    driver.slewing.store(true);
    const auto t0 = std::chrono::steady_clock::now();
    driver.note_client_activity(t0);
    book.note_move_axis("client-1", 0, 1.0, t0, book.generation());
    REQUIRE(driver.stop_motion_if_client_silent(t0 + alpacacore::util::kMoveAxisSilenceStopInterval, kConfigured));
    CHECK_FALSE(book.move_axis_running());

    driver.slewing.store(true);  // a slew no route noted
    const auto t1 = t0 + seconds(100);
    driver.note_client_activity(t1);
    CHECK_FALSE(driver.stop_motion_if_client_silent(t1 + seconds(29), kConfigured));
    CHECK(driver.aborts.load() == 1);
    CHECK(driver.stop_motion_if_client_silent(t1 + seconds(30), kConfigured));
}

// open-astro#2922: a client MoveAxis that the driver finishes and the route notes while the watchdog's stop runs is
// not one the stop ended, so it keeps its running flag and its lease entry.
TEST_CASE("TelescopeDriver watchdog - a MoveAxis noted during its own stop keeps its running flag and lease",
          "[telescope][motion-watchdog][move-axis-lease][unit]") {
    using std::chrono::seconds;
    constexpr auto kConfigured = std::chrono::milliseconds(seconds(30));
    WatchdogUnitStubDriver driver;
    auto& book = driver.move_axis_leases();
    REQUIRE(book.set_lease("client-1", 2));
    driver.slewing.store(true);
    const auto t0 = std::chrono::steady_clock::now();
    driver.note_client_activity(t0);
    book.note_move_axis("client-1", 0, 1.0, t0, book.generation());
    const auto stop_at = t0 + alpacacore::util::kMoveAxisSilenceStopInterval;
    driver.on_abort_slew = [&] {
        // The client resumes after the silence re-check: its MoveAxis reads the generation, runs and is noted.
        book.note_move_axis("client-1", 1, 1.0, stop_at, book.generation());
    };
    REQUIRE(driver.stop_motion_if_client_silent(stop_at, kConfigured));
    CHECK(book.move_axis_running());
    // The lease entry is still there: the axis is stopped when the client does not renew it within 2 s.
    driver.moves.clear();
    CHECK(driver.stop_expired_move_axis_leases(stop_at + seconds(1)) == 0);
    CHECK(driver.stop_expired_move_axis_leases(stop_at + seconds(2)) == 1);
    REQUIRE(driver.moves.size() == 1);
    CHECK(driver.moves[0] == std::pair<int, double>(1, 0.0));
}
