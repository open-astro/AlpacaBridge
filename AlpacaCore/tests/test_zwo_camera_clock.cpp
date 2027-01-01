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

// ZWO camera waits on the TaskClock (issue #1280, decision 0005): every wait
// and deadline in the driver reads the injected clock, so these cases drive
// the driver through FakeZWOSDK with FakeTaskClock::advance() and never sleep.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/zwo/zwo_camera_driver.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_sdk.h"
#include "zwo_exposure_wait.h"

namespace {

using alpacacore::AlpacaException;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeZWOSDK;
using alpacacore::test::wait_until;
using alpacacore::test::worker_code_of;
using alpacacore::vendor::zwo::create_zwo_camera;
namespace AlpacaError = alpacacore::AlpacaError;
using std::chrono::milliseconds;
using Direction = FakeZWOSDK::GuideDirection;

constexpr auto kRendezvous = std::chrono::seconds(5);

}  // namespace

TEST_CASE("ZWO camera clock - first CCDTemperature retry sleeps on the task clock", "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    sdk.zero_temperature_reads_after_open = 1000;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    const int connect_reads = sdk.call_count("get_control_value");

    double reading = -1.0;
    std::thread reader([&] { reading = camera->get_ccd_temperature(); });
    // Six reads: the first, then five retries, each behind a 50 ms clock sleep.
    for (int retry = 1; retry <= 5; ++retry) {
        REQUIRE(clock.wait_for_wait_count(static_cast<std::uint64_t>(retry), kRendezvous));
        CHECK(sdk.call_count("get_control_value") == connect_reads + retry);
        clock.advance(milliseconds(50));
    }
    reader.join();
    CHECK(reading == Catch::Approx(0.0));
    CHECK(sdk.call_count("get_control_value") == connect_reads + 6);
}

TEST_CASE("ZWO camera clock - Disconnect during the first temperature retry leaves the closed camera untouched",
          "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    sdk.zero_temperature_reads_after_open = 10;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    auto reader = std::async(std::launch::async, [&] { return camera->get_ccd_temperature(); });
    const bool waiting = clock.wait_for_wait_count(1, kRendezvous);
    camera->set_connected(false);
    const int reads = sdk.call_count("get_control_value");
    clock.advance(milliseconds(50));
    REQUIRE(waiting);
    REQUIRE(reader.wait_for(kRendezvous) == std::future_status::ready);
    CHECK(error_code_of([&] { (void)reader.get(); }) == AlpacaError::NotConnected);
    CHECK(sdk.call_count("get_control_value") == reads);
}

// Issue #2292: a PulseGuide Duration had no upper bound; above kDefaultMaxPulseGuideMs it is InvalidValue, before any
// pulse starts.
TEST_CASE("ZWO camera - a PulseGuide longer than the bound is InvalidValue and starts no pulse (#2292)",
          "[zwo][camera][unit][issue2292]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    int code = 0;
    try {
        camera->pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs + 1);
    } catch (const alpacacore::AlpacaException& ex) {
        code = ex.error_code();
    }
    CHECK(code == alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(camera->get_is_pulse_guiding());
    camera->set_connected(false);
}

TEST_CASE("ZWO camera clock - IsPulseGuiding ends at the task clock deadline", "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    // A deadline taken from the real clock would be far ahead of this virtual time.
    clock.advance(std::chrono::seconds(10));

    camera->pulse_guide(0, 300);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    CHECK(camera->get_is_pulse_guiding());
    clock.advance(milliseconds(299));
    CHECK(camera->get_is_pulse_guiding());
    clock.advance(milliseconds(1));
    CHECK(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
    REQUIRE(clock.wait_for_woken_settled(kRendezvous));
}

// Falsified by: zwo_camera_driver.cpp get_is_pulse_guiding() answering false once the deadline has passed. The turn-off
// is held on the wire, so the guide output is still on (#3910).
TEST_CASE("ZWO camera clock - IsPulseGuiding stays true until the turn-off has returned",
          "[zwo][camera][unit][clock][issue3910]") {
    alpacacore::test::Latch turn_off;
    FakeZWOSDK sdk;
    sdk.before_call = [&](const std::string& call) {
        if (call == "pulse_guide_off") turn_off.block();
    };
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    camera->pulse_guide(0, 300);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    clock.advance(milliseconds(300));
    REQUIRE(turn_off.wait_entered());
    clock.advance(milliseconds(5000));
    CHECK(camera->get_is_pulse_guiding());
    turn_off.release();
    CHECK(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::North});
    camera->set_connected(false);
}

// Falsified by: zwo_camera_driver.cpp turn_off() ending the pulse on a refused turn-off (it returned true, so the
// output stayed on with IsPulseGuiding false).
TEST_CASE("ZWO camera clock - a refused turn-off is raised by IsPulseGuiding and sent again until it works",
          "[zwo][camera][unit][clock][issue3910]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    sdk.refuse_pulse_offs = 2;
    camera->pulse_guide(3, 300);
    REQUIRE(clock.wait_for_wait_count(1, kRendezvous));
    clock.advance(milliseconds(300));
    REQUIRE(clock.wait_for_wait_count(2, kRendezvous));  // refused once, waiting to send it again

    std::string text;
    CHECK(error_code_of([&] { (void)camera->get_is_pulse_guiding(); }, &text) == AlpacaError::DriverException);
    CHECK(text.find("West") != std::string::npos);
    // Fail closed: no new pulse while an output is stuck on.
    CHECK(error_code_of([&] { camera->pulse_guide(0, 100); }) == AlpacaError::InvalidOperation);
    CHECK(sdk.call_count("pulse_guide_on") == 1);

    clock.advance(milliseconds(250));
    REQUIRE(clock.wait_for_wait_count(3, kRendezvous));  // refused twice
    CHECK(sdk.guide_offs().empty());
    clock.advance(milliseconds(250));
    REQUIRE(sdk.wait_for_call_count("pulse_guide_off", 3, kRendezvous));
    CHECK(wait_until([&] {
        bool guiding = true;
        return error_code_of([&] { guiding = camera->get_is_pulse_guiding(); }) == 0 && !guiding;
    }));
    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::West});
    camera->pulse_guide(0, 100);
    CHECK(camera->get_is_pulse_guiding());
    camera->set_connected(false);
}

// Falsified by: zwo_camera_driver.cpp finish_pulses() returning after the timer's own pass without
// end_pulses_with_retries(), so the camera is closed with the guide output on and nothing said.
TEST_CASE("ZWO camera clock - Disconnect sends a refused turn-off again before the close",
          "[zwo][camera][unit][clock][issue3910]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    sdk.refuse_pulse_offs = 2;
    camera->pulse_guide(0, 1000);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));

    SECTION("Disconnect") {
        CHECK(error_code_of([&] { camera->set_connected(false); }) == 0);
    }
    SECTION("the destructor") { camera.reset(); }

    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::North});
    CHECK(sdk.call_count("close_camera") == 1);
}

// Falsified by: zwo_camera_driver.cpp apply_connected(false) dropping the text finish_pulses() returns.
TEST_CASE("ZWO camera clock - Disconnect reports a guide output it could not turn off",
          "[zwo][camera][unit][clock][issue3910]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    clock.set_sleeps_advance(true);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    sdk.refuse_pulse_offs = 1000;
    camera->pulse_guide(1, 1000);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));

    std::string text;
    CHECK(error_code_of([&] { camera->set_connected(false); }, &text) == AlpacaError::DriverException);
    CHECK(text.find("South") != std::string::npos);
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.call_count("close_camera") == 1);

    // The next connection starts clean: the old output belongs to the closed one.
    sdk.refuse_pulse_offs = 0;
    camera->set_connected(true);
    CHECK_FALSE(camera->get_is_pulse_guiding());
    camera->set_connected(false);
}

// Falsified by: zwo_camera_driver.cpp turn_off() keeping a turn-off the camera answered NotConnected, or not calling
// note_loss() for it.
TEST_CASE("ZWO camera clock - a turn-off on a pulled camera drops the link and is not sent again",
          "[zwo][camera][unit][clock][issue3910]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    camera->pulse_guide(0, 300);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    sdk.pulled = true;
    clock.advance(milliseconds(300));
    CHECK(wait_until([&] { return !camera->get_connected(); }));
    CHECK(error_code_of([&] { (void)camera->get_is_pulse_guiding(); }) == AlpacaError::NotConnected);
    REQUIRE(sdk.wait_for_call_count("pulse_guide_off", 1, kRendezvous));
    CHECK(error_code_of([&] { camera->set_connected(false); }) == 0);
    CHECK(sdk.call_count("pulse_guide_off") == 1);
}

// Falsified by: zwo_camera_driver.cpp apply_connected(false) stopping the exposure before the pulse timer: the stop
// holds this camera's calls back, so its own guide output stays on for the whole stop.
TEST_CASE("ZWO camera clock - Disconnect turns the guide output off before it stops the exposure",
          "[zwo][camera][unit][clock][issue3910]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    std::atomic<int> offs_at_stop{-1};
    sdk.inside_stop = [&](int) {
        int unset = -1;
        offs_at_stop.compare_exchange_strong(unset, static_cast<int>(sdk.guide_offs().size()));
    };
    sdk.exposure_clock = &clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    camera->start_exposure(5.0, true);
    REQUIRE(sdk.wait_for_call_count("start_exposure", 1, kRendezvous));
    camera->pulse_guide(0, 1000);

    SECTION("Disconnect") { camera->set_connected(false); }
    SECTION("the destructor") { camera.reset(); }

    CHECK(offs_at_stop == 1);
}

// Falsified by: shared_open_table.h call_exclusive() running its body with the table's mutex held. Two cameras: one in
// a slow ASIStopExposure, a guide pulse ending on the other.
TEST_CASE("ZWO camera clock - a slow stop on one camera does not delay another camera's turn-off",
          "[zwo][camera][unit][clock][issue3910]") {
    alpacacore::test::Latch stop;
    FakeZWOSDK sdk;
    sdk.set_units({{17, "SERIAL-A"}, {18, "SERIAL-B"}});
    sdk.inside_stop = [&](int id) {
        if (id == 17) stop.block();
    };
    FakeTaskClock clock;
    sdk.exposure_clock = &clock;
    auto imager = create_zwo_camera(0, 17, sdk, clock);
    auto guider = create_zwo_camera(1, 18, sdk, clock);
    imager->set_connected(true);
    guider->set_connected(true);
    guider->pulse_guide(0, 300);
    imager->start_exposure(5.0, true);
    REQUIRE(sdk.wait_for_call_count("get_exposure_status", 1, kRendezvous));
    imager->abort_exposure();
    REQUIRE(stop.wait_entered());

    clock.advance(milliseconds(300));
    CHECK(sdk.wait_for_call_count("pulse_guide_off", 1, kRendezvous));
    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::North});
    CHECK(wait_until([&] { return !guider->get_is_pulse_guiding(); }));
    stop.release();
    guider->set_connected(false);
    imager->set_connected(false);
}

TEST_CASE("ZWO camera clock - pulse guide turns off after the duration on the task clock",
          "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);

    camera->pulse_guide(2, 300);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    CHECK(sdk.call_count("pulse_guide_on") == 1);
    clock.advance(milliseconds(299));
    CHECK(sdk.call_count("pulse_guide_off") == 0);
    clock.advance(milliseconds(1));
    REQUIRE(sdk.wait_for_call_count("pulse_guide_off", 1, kRendezvous));
    REQUIRE(clock.wait_for_woken_settled(kRendezvous));
}

// Falsified by: zwo_camera_driver.cpp set_connected(false) not cancelling and joining pulse_slot_ before the close
// (the guide stays on until the timer runs out and the timer outlives the Disconnect). Decision 0006 rule 1 and
// async_operation.h Rule 8.
TEST_CASE("ZWO camera clock - Disconnect mid-pulse turns the guide off at once", "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    camera->pulse_guide(0, 1000);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));

    camera->set_connected(false);

    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::North});
    CHECK(error_code_of([&] { (void)camera->get_is_pulse_guiding(); }) == AlpacaError::NotConnected);
    CHECK(clock.waiter_count() == 0);  // no timer outlives the Disconnect
}

// Falsified by: zwo_camera_driver.cpp run_pulse_timer() returning on a cancel without sending the pending turn-offs,
// or a detached turn-off thread (it outlives the driver and the guide stays on).
TEST_CASE("ZWO camera clock - destroying the driver mid-pulse turns the guide off and leaves no timer",
          "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    camera->pulse_guide(2, 1000);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));

    camera.reset();

    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::East});
    CHECK(clock.waiter_count() == 0);
}

// Falsified by: zwo_camera_driver.cpp set_connected(true) not joining pulse_slot_ before the open while note_loss()
// does not cancel it (the timer from before the replug survives the reconnect, free to turn off the new handle).
TEST_CASE("ZWO camera clock - a pulse from before a replug never turns off the guide on the new handle",
          "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    camera->pulse_guide(0, 1000);
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    sdk.removed = true;
    CHECK(error_code_of([&] { (void)camera->get_ccd_temperature(); }) == AlpacaError::NotConnected);
    REQUIRE_FALSE(camera->get_connected());

    sdk.replug({{sdk.camera.camera_id, sdk.serial}});
    camera->set_connected(true);

    CHECK(clock.waiter_count() == 0);  // the old timer did not survive the reconnect
    clock.advance(milliseconds(2000));
    CHECK(sdk.guide_offs().empty());
    camera->set_connected(false);
}

// Falsified by: zwo_camera_driver.cpp pulse_guide() dropping the running pulse's pending turn-off when a new pulse
// supersedes the timer body (the North output would stay on for ever), or end_pulses() acting for a superseded body
// (it ends both pulses at once). Decision 0006 rules 3 and 6. IsPulseGuiding stays true until North ends: falsified
// by pulse_guide() taking the newer pulse's deadline as the end time, or end_pulses() clearing the flag while a
// turn-off is still pending.
TEST_CASE("ZWO camera clock - a pulse on another axis does not cut the running pulse short",
          "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    camera->pulse_guide(0, 1000);
    REQUIRE(clock.wait_for_wait_count(1, kRendezvous));
    camera->pulse_guide(2, 200);
    REQUIRE(clock.wait_for_wait_count(2, kRendezvous));
    CHECK(camera->get_is_pulse_guiding());

    SECTION("both turn-offs came due before the timer resumed") {
        clock.advance(milliseconds(1000));
        REQUIRE(sdk.wait_for_call_count("pulse_guide_off", 2, kRendezvous));
        CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::East, Direction::North});
        CHECK(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
        return;
    }
    SECTION("the timer wakes at the shorter pulse deadline") {
        clock.advance(milliseconds(200));
        REQUIRE(sdk.wait_for_call_count("pulse_guide_off", 1, kRendezvous));
        CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::East});
        // A wait's deadline is fixed when it registers: advance only once the body waits again, for the North deadline.
        REQUIRE(clock.wait_for_wait_count(3, kRendezvous));
        CHECK(camera->get_is_pulse_guiding());  // North still runs
        clock.advance(milliseconds(799));
        CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::East});
        CHECK(camera->get_is_pulse_guiding());
        clock.advance(milliseconds(1));
        REQUIRE(sdk.wait_for_call_count("pulse_guide_off", 2, kRendezvous));
        CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::East, Direction::North});
        CHECK(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
    }
}

// Falsified by: zwo_camera_driver.cpp end_pulses() clearing the IsPulseGuiding flag after the short pulse's turn-off
// while the longer pulse's turn-off is still pending.
TEST_CASE("ZWO camera clock - IsPulseGuiding stays true after a short pulse ends while a longer one runs",
          "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    camera->pulse_guide(2, 200);
    REQUIRE(clock.wait_for_wait_count(1, kRendezvous));
    camera->pulse_guide(0, 1000);
    REQUIRE(clock.wait_for_wait_count(2, kRendezvous));
    CHECK(camera->get_is_pulse_guiding());

    clock.advance(milliseconds(200));
    REQUIRE(sdk.wait_for_call_count("pulse_guide_off", 1, kRendezvous));
    REQUIRE(clock.wait_for_wait_count(3, kRendezvous));
    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::East});
    CHECK(camera->get_is_pulse_guiding());  // North still runs
    clock.advance(milliseconds(799));
    CHECK(camera->get_is_pulse_guiding());
    clock.advance(milliseconds(1));
    REQUIRE(sdk.wait_for_call_count("pulse_guide_off", 2, kRendezvous));
    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::East, Direction::North});
    CHECK(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
}

TEST_CASE("ZWO camera clock - exposure retries are paced by the task clock", "[zwo][camera][unit][clock]") {
    const bool reject_first_stop = GENERATE(false, true);
    std::atomic<bool> warned{false};
    std::atomic<int> stops{0};
    using alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(LogLevel::Debug, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Debug &&
            message.find("best-effort stop before retry failed: simulated stop failure") == 0) {
            warned = true;
        }
    });
    FakeZWOSDK sdk;
    sdk.before_call = [&](const std::string& call) {
        if (call == "stop_exposure" && reject_first_stop && stops.fetch_add(1) == 0) {
            throw std::runtime_error("simulated stop failure");
        }
    };
    FakeTaskClock clock;
    sdk.frame_bytes = std::vector<std::uint8_t>(16 * 8 * 2, 1);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    clock.advance(std::chrono::seconds(1));

    // One Failed per poll: a retry's restart resets the fake's own status.
    sdk.script_exposure_status(std::vector<FakeZWOSDK::ExposureStatus>(5, FakeZWOSDK::ExposureStatus::Failed));
    camera->start_exposure(0.001, true);
    // The first poll fails and retry 1 runs at once; the next poll fails inside the 250 ms window, so the exposure
    // body waits on the clock for the rest of it.
    REQUIRE(sdk.wait_for_call_count("start_exposure", 2, kRendezvous));
    REQUIRE(clock.wait_for_waiters(1, kRendezvous));
    clock.advance(milliseconds(249));
    CHECK(sdk.call_count("start_exposure") == 2);
    clock.advance(milliseconds(1));
    REQUIRE(sdk.wait_for_call_count("start_exposure", 3, kRendezvous));  // retry 2
    // The third failure has no retry left: the exposure fails at once.
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(sdk.call_count("start_exposure") == 3);
    CHECK(warned.load() == reject_first_stop);
}

TEST_CASE("ZWO camera clock - AbortExposure between a failed frame and its retry prevents the next trigger",
          "[zwo][camera][unit][clock]") {
    alpacacore::test::Latch retry;
    using alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(LogLevel::Warn, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Warn && message.find("; retrying, ") != std::string_view::npos) retry.block();
    });
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    alpacacore::test::CountedBodies bodies;
    alpacacore::vendor::zwo::seams_for_testing(*camera).exposure_spawn.set(bodies.factory());
    camera->set_connected(true);
    sdk.script_exposure_status({FakeZWOSDK::ExposureStatus::Failed});
    camera->start_exposure(0.001, true);
    const bool pending = retry.wait_entered();
    camera->abort_exposure();
    retry.release();
    REQUIRE(pending);
    // AbortExposure ends the exposure for the client at once: the body itself must have met the retry's gate before
    // the call count is read and the camera destroyed.
    REQUIRE(bodies.ended());
    CHECK(sdk.call_count("start_exposure") == 1);
    CHECK_FALSE(camera->get_image_ready());
}

// #3371: the abort lands on the exposure body's own thread, after the body has begun and before it triggers the camera.
// Falsified by: zwo_camera_driver.cpp trigger_exposure() without its stop_token_ check (the aborted exposure starts).
TEST_CASE("ZWO camera clock - AbortExposure before the first trigger starts no exposure (#3371)",
          "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    alpacacore::test::CountedBodies bodies;
    std::atomic<std::thread::id> body_thread{};
    std::atomic<bool> aborted{false};
    alpacacore::vendor::zwo::seams_for_testing(*camera).exposure_spawn.set(
        [&, spawn = bodies.factory()](std::function<void()> body) {
            return spawn([&, body = std::move(body)] {
                body_thread = std::this_thread::get_id();
                body();
            });
        });
    camera->set_connected(true);
    // The body reads the clock once before the trigger, for the time the first attempt began.
    clock.set_before_now([&] {
        if (std::this_thread::get_id() == body_thread.load() && !aborted.exchange(true)) camera->abort_exposure();
    });
    camera->start_exposure(0.001, true);
    const bool ended = bodies.ended();
    clock.set_before_now(nullptr);
    REQUIRE(ended);
    CHECK(aborted.load());
    CHECK(sdk.call_count("start_exposure") == 0);
    CHECK_FALSE(camera->get_image_ready());
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
}

// Falsified by: zwo_camera_driver.cpp mark_exposure_stopping() storing the 0 of a session with no exposure (the aborted
// retry starts one more exposure inside the Disconnect).
TEST_CASE("ZWO camera clock - a Disconnect after AbortExposure leaves the aborted retry stopped (#4367)",
          "[zwo][camera][unit][clock]") {
    alpacacore::test::Latch retry;
    using alpacacore::logging::LogLevel;
    alpacacore::test::CaseLogSink sink(LogLevel::Warn, [&](LogLevel level, std::string_view message) {
        if (level == LogLevel::Warn && message.find("; retrying, ") != std::string_view::npos) retry.block();
    });
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    sdk.script_exposure_status({FakeZWOSDK::ExposureStatus::Failed});
    camera->start_exposure(0.001, true);
    REQUIRE(retry.wait_entered());
    camera->abort_exposure();
    REQUIRE(sdk.call_count("stop_exposure") == 0);  // AbortExposure leaves the SDK stop to the body
    auto disconnect = std::async(std::launch::async, [&] { camera->set_connected(false); });
    // The Disconnect stops the camera, then waits for the body that is still held before its retry.
    const bool stopping = sdk.wait_for_call_count("stop_exposure", 1, kRendezvous);
    retry.release();
    disconnect.get();
    CHECK(stopping);
    CHECK(sdk.call_count("start_exposure") == 1);
    CHECK_FALSE(camera->get_connected());
}

namespace {

// Exposure 1 on a camera of the given bus, downloaded at virtual time 1.05 s (one status poll step). The fake models
// the ASI120MM (issue #1349): an exposure longer than 3 s started less than 500 ms after a download fails at its
// end. Each exposure takes its length on the task clock (#2414: a frame ready sooner is refused as stale).
struct SettleRig {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::CameraDriver> camera;

    explicit SettleRig(bool usb3) {
        sdk.camera.is_usb3 = usb3;
        sdk.usb2_settle_clock = &clock;
        sdk.exposure_clock = &clock;
        sdk.frame_bytes = std::vector<std::uint8_t>(16 * 8 * 2, 1);
        camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
        camera->set_connected(true);
        clock.advance(std::chrono::seconds(1));
        camera->start_exposure(0.001, true);
        REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
        REQUIRE(camera->get_image_ready());
        static_cast<void>(camera->get_image_array());
    }
};

// Long enough to need the settle wait (over 3 s), and the 3 s edge that does not.
constexpr double kLongExposure = 10.0;
constexpr double kShortExposure = 3.0;

}  // namespace

TEST_CASE("ZWO camera clock - USB 2.0 start waits 600 ms after the previous download", "[zwo][camera][unit][clock]") {
    SettleRig rig(false);
    const auto downloaded_at = rig.clock.now();

    rig.camera->start_exposure(kLongExposure, true);  // the settle runs in the exposure body (issue #1981)
    const bool waiting = rig.clock.wait_for_waiters(1, kRendezvous);
    CHECK(waiting);
    if (waiting) {
        rig.clock.advance(milliseconds(599));
        CHECK(rig.sdk.call_count("start_exposure") == 1);  // still inside the settle window
        rig.clock.advance(milliseconds(1));
    }
    REQUIRE(alpacacore::test::wait_exposure_end(*rig.camera, rig.clock));

    REQUIRE(rig.sdk.call_count("start_exposure") == 2);
    const auto starts = rig.sdk.start_times();
    CHECK(starts[1] - downloaded_at >= milliseconds(600));
    CHECK(rig.camera->get_image_ready());  // no ASI_EXP_FAILED, so no retry
    CHECK(rig.sdk.call_count("start_exposure") == 2);
}

namespace {

// Starts exposure 2 and reports whether its body parked on the clock before the trigger (in the settle; after the
// trigger it parks in the status poll). The clock is then stepped until the exposure ends, so a broken driver fails
// the case instead of hanging it.
bool start_parks_on_clock(SettleRig& rig, double duration = kLongExposure) {
    rig.camera->start_exposure(duration, true);
    REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));
    const bool waited = rig.sdk.call_count("start_exposure") == 1;
    REQUIRE(alpacacore::test::wait_exposure_end(*rig.camera, rig.clock));
    return waited;
}

}  // namespace

TEST_CASE("ZWO camera clock - USB 3.0 start does not wait after a download", "[zwo][camera][unit][clock]") {
    SettleRig rig(true);

    CHECK_FALSE(start_parks_on_clock(rig));

    CHECK(rig.sdk.call_count("start_exposure") == 2);
    CHECK(rig.camera->get_image_ready());
    CHECK(rig.sdk.call_count("start_exposure") == 2);
}

TEST_CASE("ZWO camera clock - USB 2.0 start after the settle time has passed does not wait",
          "[zwo][camera][unit][clock]") {
    SettleRig rig(false);
    rig.clock.advance(milliseconds(600));

    CHECK_FALSE(start_parks_on_clock(rig));

    CHECK(rig.sdk.call_count("start_exposure") == 2);
    CHECK(rig.camera->get_image_ready());
}

TEST_CASE("ZWO camera clock - USB 2.0 first start after a reconnect does not wait", "[zwo][camera][unit][clock]") {
    SettleRig rig(false);  // downloaded one exposure on the first connection
    rig.camera->set_connected(false);
    rig.camera->set_connected(true);

    CHECK_FALSE(start_parks_on_clock(rig));

    CHECK(rig.sdk.call_count("start_exposure") == 2);
    CHECK(rig.camera->get_image_ready());
}

TEST_CASE("ZWO camera clock - USB 2.0 exposure of 3 s or less does not wait after a download",
          "[zwo][camera][unit][clock]") {
    SettleRig rig(false);  // downloaded at once: a long exposure would wait the full 600 ms here

    CHECK_FALSE(start_parks_on_clock(rig, kShortExposure));

    CHECK(rig.sdk.call_count("start_exposure") == 2);
    const auto starts = rig.sdk.start_times();
    REQUIRE(starts.size() == 2);
    CHECK(starts[1] - starts[0] < std::chrono::milliseconds(600));
}

// ---- The exposure body on the task clock (decision 0020, issue #1981) ----

namespace {

// A connected camera whose exposures stay Working until the case says otherwise.
struct WorkingRig {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::CameraDriver> camera;

    WorkingRig() {
        sdk.auto_complete_exposure = false;
        sdk.frame_bytes = std::vector<std::uint8_t>(16 * 8 * 2, 1);
        camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
        camera->set_connected(true);
        clock.advance(std::chrono::seconds(1));
    }
};

// Issue #2721: ASIStopExposure blocks for the rest of a short exposure plus ~0.4 s, up to 3.18 s on an ASI120MM Mini
// (rig, SDK 1.41). The gate holds every SDK stop in the fake until open() (or throws it), on whichever thread calls it.
// Declared before the rig, so the rig's teardown never calls into a destroyed gate.
struct StopGate {
    std::mutex mutex;
    std::condition_variable cv;
    bool open_{false};
    std::atomic<bool> fail{false};
    std::atomic<int> entered{0};

    void attach(FakeZWOSDK& sdk) {
        sdk.before_call = [this](const std::string& call) {
            if (call != "stop_exposure") return;
            std::unique_lock<std::mutex> lock(mutex);
            ++entered;
            cv.notify_all();
            cv.wait_for(lock, kRendezvous, [this] { return open_; });
            if (fail) throw std::runtime_error("ASIStopExposure failed");
        };
    }
    bool wait_entered(int n) {
        std::unique_lock<std::mutex> lock(mutex);
        return cv.wait_for(lock, kRendezvous, [&] { return entered.load() >= n; });
    }
    void open() {
        std::lock_guard<std::mutex> lock(mutex);
        open_ = true;
        cv.notify_all();
    }
};

bool returns_within(std::future<void>& call, std::chrono::milliseconds bound) {
    return call.wait_for(bound) == std::future_status::ready;
}

}  // namespace

// Rule 4.3: the body polls the exposure status once per 50 ms wait on the task clock, and delivers the frame at the
// first poll that reads Success. A 200 ms exposure, so the frame at the fourth step (200 ms) is not early (#2414).
TEST_CASE("ZWO camera clock - the status poll waits on the task clock in 50 ms steps",
          "[zwo][camera][unit][clock][capture-session]") {
    WorkingRig rig;
    rig.camera->start_exposure(0.2, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    const int polls = rig.sdk.call_count("get_exposure_status");
    for (std::uint64_t step = 1; step <= 3; ++step) {
        rig.clock.advance(milliseconds(50));
        REQUIRE(rig.clock.wait_for_wait_count(step + 1, kRendezvous));
        CHECK(rig.sdk.call_count("get_exposure_status") == polls + static_cast<int>(step));
    }
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK_FALSE(rig.camera->get_image_ready());
    rig.sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Success);
    rig.clock.advance(milliseconds(50));
    REQUIRE(alpacacore::test::wait_exposure_end(*rig.camera));
    CHECK(rig.camera->get_image_ready());
    CHECK(rig.sdk.call_count("get_exposure_status") == polls + 4);
}

// Rule 2: the per-start margin is kExposureRetries x duration + 15 s, so the deadline of a 1 s exposure is 18 s; an
// exposure that never leaves Working is failed there.
TEST_CASE("ZWO camera clock - the watchdog covers both retries and ends a stuck exposure",
          "[zwo][camera][unit][clock][capture-session]") {
    WorkingRig rig;
    rig.camera->start_exposure(1.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    rig.clock.advance(milliseconds(17999));
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK_FALSE(rig.camera->get_image_ready());
    rig.clock.advance(milliseconds(1));
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Idle);
    std::string message;
    try {
        static_cast<void>(rig.camera->get_image_ready());
    } catch (const AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::DriverException);
        message = ex.what();
    }
    CHECK(message.find("did not complete before its deadline") != std::string::npos);
    // The body the watchdog cancelled stops the SDK exposure it started.
    CHECK(rig.sdk.wait_for_call_count("stop_exposure", 1, kRendezvous));
}

// Rule 5: AbortExposure stops the SDK exposure, then cancels the body parked in the status poll and joins it, with no
// clock advance; the body sends no second stop.
TEST_CASE("ZWO camera clock - AbortExposure wakes the status poll without a clock advance",
          "[zwo][camera][unit][clock][capture-session]") {
    WorkingRig rig;
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    const int stops = rig.sdk.call_count("stop_exposure");
    CHECK(alpacacore::test::zwo_returns_without_advance(rig.clock, [&] { rig.camera->abort_exposure(); }));
    CHECK(rig.sdk.wait_for_call_count("stop_exposure", stops + 1, kRendezvous));
    CHECK(rig.clock.wait_for_woken_settled(kRendezvous));
    CHECK(rig.clock.waiter_count() == 0);
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(rig.camera->get_image_ready());
    rig.camera->set_connected(false);
}

// Falsified by: zwo_camera_driver.cpp abort_exposure() calling dev_.stop_exposure() on the client's thread, or
// joining the body (session_.abort()) while the body's ASIStopExposure runs: the AbortExposure blocks for the whole SDK
// stop, up to 3.18 s on the rig (issue #2721).
TEST_CASE("ZWO camera clock - AbortExposure returns while the SDK stop is still running",
          "[zwo][camera][unit][clock][capture-session]") {
    StopGate gate;
    WorkingRig rig;
    gate.attach(rig.sdk);
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));

    auto aborted = std::async(std::launch::async, [&] { rig.camera->abort_exposure(); });
    const bool stop_entered = gate.wait_entered(1);
    const bool returned_during_stop = returns_within(aborted, milliseconds(2000));
    const auto state_during_stop = rig.camera->get_camera_state();
    const bool ready_during_stop = rig.camera->get_image_ready();
    gate.open();
    aborted.get();

    CHECK(stop_entered);
    CHECK(returned_during_stop);
    CHECK(state_during_stop == alpacacore::CameraState::Idle);
    CHECK_FALSE(ready_during_stop);
    CHECK(rig.sdk.wait_for_call_count("stop_exposure", 1, kRendezvous));  // one stop, sent by the body
    rig.camera->set_connected(false);
}

// Falsified by: zwo_camera_driver.cpp start_exposure() triggering a new exposure while the aborted body's
// ASIStopExposure still runs (two SDK calls on one exposure at once), or the ZWO session refusing it before its 5 s
// bound (kStopWait), which covers the 3.18 s ASIStopExposure measured on an ASI120MM Mini (#2721, #2831).
TEST_CASE("ZWO camera clock - StartExposure during the aborted body's SDK stop runs once the stop ends within 5 s",
          "[zwo][camera][unit][clock][capture-session]") {
    StopGate gate;
    WorkingRig rig;
    gate.attach(rig.sdk);
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    auto aborted = std::async(std::launch::async, [&] { rig.camera->abort_exposure(); });
    REQUIRE(gate.wait_entered(1));
    REQUIRE(returns_within(aborted, milliseconds(2000)));
    aborted.get();
    const int starts = rig.sdk.call_count("start_exposure");

    auto started =
        std::async(std::launch::async, [&] { return worker_code_of([&] { rig.camera->start_exposure(1.0, true); }); });
    REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));
    rig.clock.advance(milliseconds(3500));  // past the old 2 s bound, inside the stop
    CHECK(rig.sdk.call_count("start_exposure") == starts);
    gate.open();
    CHECK(started.get() == 0);
    CHECK(rig.sdk.wait_for_call_count("start_exposure", starts + 1, kRendezvous));
    rig.camera->set_connected(false);
}

// Falsified by: capture_session.h start() refusing at the 2 s default instead of the session's own bound, or
// zwo_camera_driver.cpp building its session without kStopWait (#2831).
TEST_CASE("ZWO camera clock - StartExposure during an SDK stop longer than 5 s is refused, and runs after it",
          "[zwo][camera][unit][clock][capture-session]") {
    StopGate gate;
    WorkingRig rig;
    gate.attach(rig.sdk);
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    auto aborted = std::async(std::launch::async, [&] { rig.camera->abort_exposure(); });
    REQUIRE(gate.wait_entered(1));
    REQUIRE(returns_within(aborted, milliseconds(2000)));
    aborted.get();
    const int starts = rig.sdk.call_count("start_exposure");

    auto refused =
        std::async(std::launch::async, [&] { return worker_code_of([&] { rig.camera->start_exposure(1.0, true); }); });
    REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));
    rig.clock.advance(milliseconds(4900));
    CHECK(refused.wait_for(milliseconds(200)) == std::future_status::timeout);  // still waiting at 4.9 s
    rig.clock.advance(milliseconds(100));
    CHECK(refused.get() == AlpacaError::InvalidOperation);
    CHECK(rig.sdk.call_count("start_exposure") == starts);

    gate.open();
    // start() waits for the body that sent the stop to return, then runs.
    CHECK(error_code_of([&] { rig.camera->start_exposure(1.0, true); }) == 0);
    CHECK(rig.sdk.wait_for_call_count("start_exposure", starts + 1, kRendezvous));
    rig.camera->set_connected(false);
}

namespace {

// Starts a 10 s exposure, aborts it and returns with the body held in its ASIStopExposure.
void abort_into_held_stop(WorkingRig& rig, StopGate& gate) {
    gate.attach(rig.sdk);
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    auto aborted = std::async(std::launch::async, [&] { rig.camera->abort_exposure(); });
    REQUIRE(gate.wait_entered(1));
    REQUIRE(returns_within(aborted, milliseconds(2000)));
    aborted.get();
    REQUIRE(rig.camera->get_camera_state() == alpacacore::CameraState::Idle);
}

}  // namespace

// Falsified by: zwo_camera_driver.cpp set_bin_locked(), set_roi_size_locked() or set_start_pos_locked() refusing at
// once while the aborted body's SDK stop runs (they worked after an abort before #2829), or waiting under mutex_
// (#2831).
TEST_CASE("ZWO camera clock - BinX, NumX and StartX after AbortExposure wait for the SDK stop",
          "[zwo][camera][unit][clock][capture-session]") {
    struct Setter {
        const char* name;
        std::function<void(alpacacore::CameraDriver&)> before;
        std::function<void(alpacacore::CameraDriver&)> write;
        std::function<bool(alpacacore::CameraDriver&)> applied;
    };
    const std::vector<Setter> setters = {
        {"BinX", [](alpacacore::CameraDriver&) {}, [](alpacacore::CameraDriver& c) { c.set_bin_x(2); },
         [](alpacacore::CameraDriver& c) { return c.get_bin_x() == 2; }},
        {"NumX", [](alpacacore::CameraDriver&) {}, [](alpacacore::CameraDriver& c) { c.set_num_x(8); },
         [](alpacacore::CameraDriver& c) { return c.get_num_x() == 8; }},
        {"StartX", [](alpacacore::CameraDriver& c) { c.set_num_x(8); },
         [](alpacacore::CameraDriver& c) { c.set_start_x(8); },
         [](alpacacore::CameraDriver& c) { return c.get_start_x() == 8; }},
    };
    for (const auto& setter : setters) {
        SECTION(setter.name) {
            StopGate gate;
            WorkingRig rig;
            setter.before(*rig.camera);
            abort_into_held_stop(rig, gate);

            auto written =
                std::async(std::launch::async, [&] { return worker_code_of([&] { setter.write(*rig.camera); }); });
            REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));                     // waiting, not refused
            CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Idle);  // mutex_ is free meanwhile
            rig.clock.advance(milliseconds(3500));
            gate.open();
            CHECK(written.get() == 0);
            CHECK(setter.applied(*rig.camera));
            rig.camera->set_connected(false);
        }
    }
}

// Issue #3840: Gain, Offset and FastReadout right after an AbortExposure wait for the aborted body's SDK stop, as the
// geometry setters do, so a client that aborts and then changes the gain is not refused.
TEST_CASE("ZWO camera clock - Gain, Offset and FastReadout after AbortExposure wait for the SDK stop",
          "[zwo][camera][unit][clock][capture-session][issue3840]") {
    struct Setter {
        const char* name;
        std::function<void(alpacacore::CameraDriver&)> write;
        std::function<bool(alpacacore::CameraDriver&)> applied;
    };
    const std::vector<Setter> setters = {
        {"Gain", [](alpacacore::CameraDriver& c) { c.set_gain(60); },
         [](alpacacore::CameraDriver& c) { return c.get_gain() == 60; }},
        {"Offset", [](alpacacore::CameraDriver& c) { c.set_offset(30); },
         [](alpacacore::CameraDriver& c) { return c.get_offset() == 30; }},
        {"FastReadout", [](alpacacore::CameraDriver& c) { c.set_fast_readout(true); },
         [](alpacacore::CameraDriver& c) { return c.get_fast_readout(); }},
        {"ReadoutMode", [](alpacacore::CameraDriver& c) { c.set_readout_mode(1); },
         [](alpacacore::CameraDriver& c) { return c.get_readout_mode() == 1; }},
    };
    for (const auto& setter : setters) {
        SECTION(setter.name) {
            StopGate gate;
            WorkingRig rig;
            abort_into_held_stop(rig, gate);

            auto written =
                std::async(std::launch::async, [&] { return worker_code_of([&] { setter.write(*rig.camera); }); });
            REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));  // waiting, not refused
            rig.clock.advance(milliseconds(3500));
            gate.open();
            CHECK(written.get() == 0);
            CHECK(setter.applied(*rig.camera));
            rig.camera->set_connected(false);
        }
    }
}

// Falsified by: zwo_camera_driver.cpp letting a geometry write through while the aborted body is still in the SDK
// after the 5 s bound, or changing the geometry before it refuses (#2831).
TEST_CASE("ZWO camera clock - BinX during an SDK stop longer than 5 s is refused and changes nothing",
          "[zwo][camera][unit][clock][capture-session]") {
    StopGate gate;
    WorkingRig rig;
    abort_into_held_stop(rig, gate);

    auto refused = std::async(std::launch::async, [&] { return worker_code_of([&] { rig.camera->set_bin_x(2); }); });
    REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));
    rig.clock.advance(milliseconds(5000));
    CHECK(refused.get() == AlpacaError::InvalidOperation);
    CHECK(rig.camera->get_bin_x() == 1);
    gate.open();
    rig.camera->set_connected(false);
}

// Falsified by: zwo_camera_driver.cpp making a geometry write wait while an exposure runs, instead of refusing it at
// once (decision 0020 rule 8, #2831).
TEST_CASE("ZWO camera clock - BinX during an exposure is refused at once",
          "[zwo][camera][unit][clock][capture-session]") {
    WorkingRig rig;
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    auto refused = std::async(std::launch::async, [&] { return worker_code_of([&] { rig.camera->set_bin_x(2); }); });
    REQUIRE(refused.wait_for(milliseconds(2000)) == std::future_status::ready);
    CHECK(refused.get() == AlpacaError::InvalidOperation);
    CHECK(rig.camera->get_bin_x() == 1);
    rig.camera->abort_exposure();
    rig.camera->set_connected(false);
}

namespace {

// A camera timed as the rig's (the fake's CameraModel), connected on the fake clock (#4188).
struct ModelRig {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    std::unique_ptr<alpacacore::CameraDriver> camera;

    explicit ModelRig(const FakeZWOSDK::CameraModel& model, bool usb3 = true) {
        sdk.frame_bytes = std::vector<std::uint8_t>(16 * 8 * 2, 1);
        sdk.camera.is_usb3 = usb3;
        sdk.apply_model(model, clock);
        camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
        camera->set_connected(true);
        clock.advance(std::chrono::seconds(1));
    }

    // Steps the clock by the status poll's step until `elapsed` of the task clock has passed.
    void run(milliseconds elapsed) {
        for (milliseconds t{0}; t < elapsed; t += milliseconds(50)) {
            REQUIRE(clock.wait_for_waiters(1, kRendezvous));
            clock.advance(milliseconds(50));
            REQUIRE(clock.wait_for_woken_settled(kRendezvous));
        }
    }
};

}  // namespace

// Rig, SDK 1.41, 2026-12-28: after ASIStopExposure both cameras hold the frame, except in the first 150 ms.
TEST_CASE("ZWO camera clock - StopExposure ends the exposure early and publishes the frame (#4188)",
          "[zwo][camera][unit][clock][capture-session]") {
    struct Case {
        bool mini;
        double requested_s;
        milliseconds stop_at;
        double exposed_s;
    };
    // The Mini runs a 3 s exposure to its end whatever the stop; a stop at 100 ms is held to 500 ms.
    const auto c = GENERATE(Case{false, 10.0, milliseconds(2000), 2.0}, Case{false, 10.0, milliseconds(100), 0.5},
                            Case{true, 3.0, milliseconds(1000), 3.0});
    CAPTURE(c.mini, c.requested_s, c.stop_at.count());
    ModelRig rig(c.mini ? FakeZWOSDK::asi120mm_mini() : FakeZWOSDK::asi533mc_pro(), !c.mini);
    REQUIRE(rig.camera->get_can_stop_exposure());
    rig.camera->start_exposure(c.requested_s, true);
    rig.run(c.stop_at);
    REQUIRE(rig.sdk.call_count("stop_exposure") == 0);

    CHECK(alpacacore::test::zwo_returns_without_advance(rig.clock, [&] { rig.camera->stop_exposure(); }));
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Exposing);
    REQUIRE(alpacacore::test::wait_exposure_end(*rig.camera, rig.clock));
    CHECK(rig.camera->get_image_ready());
    CHECK(rig.camera->get_image_array().data.front() == 0x0101);
    CHECK(rig.camera->get_last_exposure_duration() == Catch::Approx(c.exposed_s).margin(0.12));
    CHECK(rig.sdk.call_count("stop_exposure") == 1);
    CHECK(rig.sdk.call_count("get_data_after_exposure") == 1);

    // The stop was for that exposure only: the next one runs its length.
    if (!c.mini) {  // the Mini's model gives an early frame after each format write, so a long start there never ends
        rig.camera->start_exposure(2.0, true);
        REQUIRE(alpacacore::test::wait_exposure_end(*rig.camera, rig.clock));
        CHECK(rig.camera->get_image_ready());
        CHECK(rig.camera->get_last_exposure_duration() == Catch::Approx(2.0));
    }
    rig.camera->set_connected(false);
}

TEST_CASE("ZWO camera clock - an AbortExposure after a StopExposure discards the frame (#4188)",
          "[zwo][camera][unit][clock][capture-session]") {
    const bool during_sdk_stop = GENERATE(false, true);
    CAPTURE(during_sdk_stop);
    StopGate gate;
    ModelRig rig(FakeZWOSDK::asi533mc_pro());
    gate.attach(rig.sdk);
    rig.camera->start_exposure(10.0, true);
    if (during_sdk_stop) {
        rig.run(milliseconds(1000));
        rig.camera->stop_exposure();
        rig.clock.advance(milliseconds(50));
        REQUIRE(gate.wait_entered(1));
    } else {
        rig.run(milliseconds(100));  // held: too early for the SDK to keep the frame
        rig.camera->stop_exposure();
    }
    CHECK(error_code_of([&] { rig.camera->abort_exposure(); }) == 0);
    gate.open();
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(error_code_of([&] { CHECK_FALSE(rig.camera->get_image_ready()); }) == 0);
    // The SDK stop blocks on the model's clock, and the disconnect waits for it: step the clock until both have ended.
    auto disconnected = std::async(std::launch::async, [&] { rig.camera->set_connected(false); });
    CHECK(alpacacore::test::zwo_eventually([&] {
        rig.clock.advance(milliseconds(50));
        return disconnected.wait_for(milliseconds(1)) == std::future_status::ready;
    }));
    disconnected.get();
    CHECK(rig.sdk.call_count("get_data_after_exposure") == 0);
}

// The abort lands after the body read the exposure status and before it sends the stop the client asked for: the body
// still owes the camera the abort's SDK stop.
TEST_CASE("ZWO camera clock - an AbortExposure that overtakes a StopExposure still stops the camera (#4188)",
          "[zwo][camera][unit][clock][capture-session]") {
    ModelRig rig(FakeZWOSDK::asi533mc_pro());
    alpacacore::test::Latch status_read;
    std::atomic<bool> hold{false};
    rig.sdk.before_call = [&](const std::string& call) {
        if (call == "get_exposure_status" && hold.exchange(false)) status_read.block();
    };
    rig.camera->start_exposure(10.0, true);
    rig.run(milliseconds(1000));
    const int stops = rig.sdk.call_count("stop_exposure");
    hold = true;
    rig.clock.advance(milliseconds(50));
    const bool held = status_read.wait_entered();
    const int stop_error = error_code_of([&] { rig.camera->stop_exposure(); });
    const int abort_error = error_code_of([&] { rig.camera->abort_exposure(); });
    status_read.release();
    REQUIRE(held);
    CHECK(stop_error == 0);
    CHECK(abort_error == 0);
    CHECK(alpacacore::test::zwo_eventually([&] {
        rig.clock.advance(milliseconds(50));
        return rig.sdk.call_count("stop_exposure") == stops + 1;
    }));
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Idle);
    auto disconnected = std::async(std::launch::async, [&] { rig.camera->set_connected(false); });
    CHECK(alpacacore::test::zwo_eventually([&] {
        rig.clock.advance(milliseconds(50));
        return disconnected.wait_for(milliseconds(1)) == std::future_status::ready;
    }));
    disconnected.get();
    CHECK(rig.sdk.call_count("get_data_after_exposure") == 0);
}

TEST_CASE("ZWO camera clock - a StopExposure the camera answers with no frame is an error (#4188)",
          "[zwo][camera][unit][clock][capture-session]") {
    WorkingRig rig;  // no model: after the stop the status reads Idle
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    rig.camera->stop_exposure();
    REQUIRE(alpacacore::test::wait_exposure_end(*rig.camera, rig.clock));
    CHECK(error_code_of([&] { static_cast<void>(rig.camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(rig.sdk.call_count("get_data_after_exposure") == 0);
    rig.camera->set_connected(false);
}

// Falsified by: zwo_camera_driver.cpp abort_exposure() raising the SDK stop's failure to the client, or the body
// keeping it as the session's failure after the abort ended the exposure (ImageReady would raise DriverException).
TEST_CASE("ZWO camera clock - a failed SDK stop after AbortExposure is logged, not raised",
          "[zwo][camera][unit][clock][capture-session]") {
    StopGate gate;
    WorkingRig rig;
    gate.attach(rig.sdk);
    gate.fail = true;
    gate.open();
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));

    CHECK(error_code_of([&] { rig.camera->abort_exposure(); }) == 0);
    REQUIRE(gate.wait_entered(1));
    REQUIRE(rig.clock.wait_for_woken_settled(kRendezvous));
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(error_code_of([&] { static_cast<void>(rig.camera->get_image_ready()); }) == 0);
    gate.fail = false;
    rig.camera->set_connected(false);
}

// Falsified by: zwo_camera_driver.cpp set_connected(false) closing the camera while the aborted body's ASIStopExposure
// still runs, or publishing Connected false only after that stop (issue #2721: Disconnect waits for the stop).
TEST_CASE("ZWO camera clock - Disconnect during the aborted body's SDK stop reads false and closes after it",
          "[zwo][camera][unit][clock][capture-session]") {
    StopGate gate;
    WorkingRig rig;
    gate.attach(rig.sdk);
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    auto aborted = std::async(std::launch::async, [&] { rig.camera->abort_exposure(); });
    REQUIRE(gate.wait_entered(1));
    REQUIRE(returns_within(aborted, milliseconds(2000)));

    auto disconnected = std::async(std::launch::async, [&] { rig.camera->set_connected(false); });
    const bool reads_false = alpacacore::test::zwo_eventually([&] { return !rig.camera->get_connected(); });
    const bool returned_during_stop = returns_within(disconnected, milliseconds(200));
    const int opens_during_stop = rig.sdk.open_count();
    gate.open();
    disconnected.get();

    CHECK(reads_false);
    CHECK_FALSE(returned_during_stop);
    CHECK(opens_during_stop == 1);
    CHECK(rig.sdk.open_count() == 0);
}

// Rules 5 and 7.2: a Disconnect stops the SDK exposure and joins the body before the close, with no clock advance.
TEST_CASE("ZWO camera clock - disconnect wakes the status poll without a clock advance",
          "[zwo][camera][unit][clock][capture-session]") {
    WorkingRig rig;
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    const int stops = rig.sdk.call_count("stop_exposure");
    CHECK(alpacacore::test::zwo_returns_without_advance(rig.clock, [&] { rig.camera->set_connected(false); }));
    CHECK_FALSE(rig.camera->get_connected());
    CHECK(rig.sdk.call_count("stop_exposure") == stops + 1);
    CHECK(rig.clock.waiter_count() == 0);
    CHECK(rig.sdk.open_count() == 0);
}

// Rules 5 and 7.5: the destructor stops the SDK exposure and joins the body before the close, with no clock advance.
TEST_CASE("ZWO camera clock - destruction wakes the status poll without a clock advance",
          "[zwo][camera][unit][clock][capture-session]") {
    WorkingRig rig;
    rig.camera->start_exposure(10.0, true);
    REQUIRE(rig.clock.wait_for_wait_count(1, kRendezvous));
    const int stops = rig.sdk.call_count("stop_exposure");
    CHECK(alpacacore::test::zwo_returns_without_advance(rig.clock, [&] { rig.camera.reset(); }));
    CHECK(rig.sdk.call_count("stop_exposure") > stops);
    CHECK(rig.clock.waiter_count() == 0);
    CHECK(rig.sdk.open_count() == 0);
}

// Rule 4.1: the USB 2.0 settle wait runs in the body, so StartExposure returns at once; the trigger waits for the
// settle on the task clock.
TEST_CASE("ZWO camera clock - StartExposure returns before the USB 2.0 settle ends",
          "[zwo][camera][unit][clock][capture-session]") {
    SettleRig rig(false);
    const auto downloaded_at = rig.clock.now();

    CHECK(alpacacore::test::zwo_returns_without_advance(rig.clock,
                                                        [&] { rig.camera->start_exposure(kLongExposure, true); }));
    const bool parked = rig.clock.wait_for_waiters(1, kRendezvous);
    CHECK(parked);
    if (parked) {
        rig.clock.advance(milliseconds(599));
        CHECK(rig.sdk.call_count("start_exposure") == 1);  // still inside the settle window
        rig.clock.advance(milliseconds(1));
    }
    // The fake counts a call before its body runs, and start_times() is filled in the body: wait for the time.
    REQUIRE(alpacacore::test::zwo_eventually([&] { return rig.sdk.start_times().size() == 2; }));
    const auto starts = rig.sdk.start_times();
    REQUIRE(starts.size() == 2);
    CHECK(starts[1] - downloaded_at >= milliseconds(600));
    REQUIRE(alpacacore::test::wait_exposure_end(*rig.camera, rig.clock));
    CHECK(rig.camera->get_image_ready());
}

// Issue #2260 (decision 0020 rule 9): an AbortExposure that arrives while a StartExposure is reserved, waiting in
// session_.start() behind a body the watchdog left in its download, is recorded and ends that start as it publishes:
// no second exposure is triggered and no frame is served. ZWO dropped it: abort_exposure() returned when the state
// was not Exposing, and the new exposure ran to its end.
TEST_CASE("ZWO camera clock - an AbortExposure during a StartExposure still in flight is not dropped",
          "[zwo][camera][unit][clock][capture-session]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    sdk.frame_bytes = std::vector<std::uint8_t>(16 * 8 * 2, 1);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    clock.advance(std::chrono::seconds(1));

    sdk.hold_download();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_download(kRendezvous));  // the first body is in its download, held
    clock.advance(std::chrono::seconds(20));      // past 0.001 s x 3 + the 15 s grace: the watchdog fails it
    REQUIRE(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    const int triggers = sdk.call_count("start_exposure");

    // The second StartExposure reserves its start and waits in session_.start() for the held body.
    std::atomic<int> start_error{-2};
    std::thread starter([&] { start_error = worker_code_of([&] { camera->start_exposure(0.001, true); }); });
    const bool start_waiting = clock.wait_for_waiter_thread(starter.get_id(), kRendezvous);
    int abort_error = -2;
    int image_error = -2;
    int ready_error = -2;
    bool ready = true;
    if (start_waiting) {
        // The start window: nothing is Exposing. ImageArray is asked too early: the new start discards the old frame.
        // ImageReady reads false and no longer raises the failure of the exposure before it.
        ready_error = error_code_of([&] { ready = camera->get_image_ready(); });
        image_error = error_code_of([&] { static_cast<void>(camera->get_image_array()); });
        abort_error = error_code_of([&] { camera->abort_exposure(); });
    }
    sdk.release_download();  // the first body returns; the waiting start goes on
    starter.join();
    REQUIRE(start_waiting);
    CHECK(image_error == AlpacaError::InvalidOperation);
    CHECK(ready_error == 0);
    CHECK_FALSE(ready);
    CHECK(abort_error == 0);
    CHECK(start_error.load() == 0);
    // The recorded abort ended the start as it published: Idle at once, no frame, no second trigger.
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(error_code_of([&] { CHECK_FALSE(camera->get_image_ready()); }) == 0);
    CHECK(sdk.call_count("start_exposure") == triggers);
    camera->set_connected(false);
}

namespace {

// Issue #2850 (ASI120MM Mini, SDK 1.41 debug log, Raspberry Pi 4): the bin 2 format was written while the exposure
// register was 10 ms (clock 41), then a 2 s exposure dropped the clock to 24 before the snap; the frame never came
// (EXP_FAILED) and every later frame failed until a power cycle. The fake models it for USB 2.0 cameras.
constexpr long kFastRegisterUs = 10'000;
constexpr long kSlowRegisterUs = 2'000'000;

FakeZWOSDK::ExposureStatus trigger(FakeZWOSDK& sdk, FakeTaskClock& clock, long register_us) {
    const int id = sdk.camera.camera_id;
    sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, register_us, false);
    sdk.raw_start_exposure(id, false);
    clock.advance(std::chrono::microseconds(register_us));
    return sdk.raw_get_exposure_status(id);
}

}  // namespace

TEST_CASE("FakeZWOSDK - a USB 2.0 binned format written at the other sensor clock fails the snap and wedges the camera",
          "[zwo][camera][unit][clock][fake-sdk]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    sdk.exposure_clock = &clock;
    sdk.camera.is_usb3 = false;
    const int id = sdk.camera.camera_id;
    const auto opened = sdk.open_camera_link(id);
    using Status = FakeZWOSDK::ExposureStatus;

    SECTION("bin 2 format at the fast clock, long snap: fails, then every bin fails until a replug") {
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, kFastRegisterUs, false);
        sdk.raw_set_roi_format(id, 8, 4, 2, FakeZWOSDK::ImageType::Raw16);
        CHECK(trigger(sdk, clock, kSlowRegisterUs) == Status::Failed);
        sdk.raw_set_roi_format(id, 16, 8, 1, FakeZWOSDK::ImageType::Raw16);
        CHECK(trigger(sdk, clock, kFastRegisterUs) == Status::Failed);
        CHECK(trigger(sdk, clock, kSlowRegisterUs) == Status::Failed);
        sdk.close_camera_link(id, opened.link);
        const auto reopened = sdk.open_camera_link(id);  // a close and reopen does not clear it (#2850)
        CHECK(trigger(sdk, clock, kFastRegisterUs) == Status::Failed);
        sdk.close_camera_link(id, reopened.link);
        sdk.replug({{id, sdk.serial}});  // the power cycle
        static_cast<void>(sdk.open_camera_link(id));
        CHECK(trigger(sdk, clock, kFastRegisterUs) == Status::Success);
    }
    SECTION("bin 2 format at the slow clock, short snap: fails") {
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, kSlowRegisterUs, false);
        sdk.raw_set_roi_format(id, 8, 4, 2, FakeZWOSDK::ImageType::Raw16);
        CHECK(trigger(sdk, clock, kFastRegisterUs) == Status::Failed);
    }
    SECTION("bin 2 format at the snap's own clock: succeeds") {
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, kSlowRegisterUs, false);
        sdk.raw_set_roi_format(id, 8, 4, 2, FakeZWOSDK::ImageType::Raw16);
        CHECK(trigger(sdk, clock, kSlowRegisterUs) == Status::Success);
    }
    SECTION("bin 1 format at the fast clock, long snap, no frame before it: succeeds (#2417)") {
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, kFastRegisterUs, false);
        sdk.raw_set_roi_format(id, 16, 8, 1, FakeZWOSDK::ImageType::Raw16);
        CHECK(trigger(sdk, clock, kSlowRegisterUs) == Status::Success);
    }
    SECTION("bin 1 after a frame and a size change, format at the fast clock, long snap: fails (#2850)") {
        std::vector<std::uint8_t> buffer(16 * 8 * 2);
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, kFastRegisterUs, false);
        sdk.raw_set_roi_format(id, 16, 8, 1, FakeZWOSDK::ImageType::Raw16);
        REQUIRE(trigger(sdk, clock, kFastRegisterUs) == Status::Success);
        sdk.raw_get_data_after_exposure(id, buffer.data(), static_cast<long>(buffer.size()));
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, kFastRegisterUs, false);
        sdk.raw_set_roi_format(id, 8, 4, 1, FakeZWOSDK::ImageType::Raw16);
        CHECK(trigger(sdk, clock, kSlowRegisterUs) == Status::Failed);
        CHECK(trigger(sdk, clock, kFastRegisterUs) == Status::Failed);  // wedged
    }
    SECTION("bin 1 after a frame and a size change, format at the snap's own clock: succeeds") {
        std::vector<std::uint8_t> buffer(16 * 8 * 2);
        sdk.raw_set_roi_format(id, 16, 8, 1, FakeZWOSDK::ImageType::Raw16);
        REQUIRE(trigger(sdk, clock, kFastRegisterUs) == Status::Success);
        sdk.raw_get_data_after_exposure(id, buffer.data(), static_cast<long>(buffer.size()));
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, kSlowRegisterUs, false);
        sdk.raw_set_roi_format(id, 8, 4, 1, FakeZWOSDK::ImageType::Raw16);
        CHECK(trigger(sdk, clock, kSlowRegisterUs) == Status::Success);
    }
    SECTION("a USB 3.0 camera keeps the plain behaviour") {
        sdk.camera.is_usb3 = true;
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, kFastRegisterUs, false);
        sdk.raw_set_roi_format(id, 8, 4, 2, FakeZWOSDK::ImageType::Raw16);
        CHECK(trigger(sdk, clock, kSlowRegisterUs) == Status::Success);
    }
}

TEST_CASE("ZWO camera clock - a USB 2.0 bin 2 exposure across the slow-clock threshold delivers its frame",
          "[zwo][camera][unit][clock]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    sdk.exposure_clock = &clock;
    sdk.camera.is_usb3 = false;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    camera->set_bin_x(2);
    // Long, short, long: each exposure crosses the 100 ms register threshold from the one before it.
    for (const double seconds : {2.0, 0.05, 2.0}) {
        CAPTURE(seconds);
        camera->start_exposure(seconds, true);
        REQUIRE(alpacacore::test::step_until_exposure_end(*camera, clock).has_value());
        CHECK(error_code_of([&] { CHECK(camera->get_image_ready()); }) == 0);
    }
    camera->set_connected(false);
}

TEST_CASE("ZWO ASI camera - south and west pulses turn off the requested ST4 directions on Disconnect",
          "[zwo][camera][clock][unit]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    camera->set_connected(true);
    camera->pulse_guide(1, 1300);
    REQUIRE(clock.wait_for_wait_count(1, kRendezvous));
    camera->pulse_guide(3, 200);
    REQUIRE(clock.wait_for_wait_count(2, kRendezvous));
    clock.advance(milliseconds(200));
    REQUIRE(sdk.wait_for_call_count("pulse_guide_off", 1, kRendezvous));
    camera->set_connected(false);
    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::West, Direction::South});
    CHECK(error_code_of([&] { (void)camera->get_is_pulse_guiding(); }) == AlpacaError::NotConnected);
}

TEST_CASE("ZWO ASI camera - a refused ST4 timer start turns off the line already activated by the SDK",
          "[zwo][camera][clock][unit]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    alpacacore::vendor::zwo::seams_for_testing(*camera).pulse_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    camera->set_connected(true);
    alpacacore::test::require_alpaca_error([&] { camera->pulse_guide(3, 1000); }, AlpacaError::DriverException);
    CHECK(sdk.call_count("pulse_guide_on") == 1);
    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::West});
    CHECK_FALSE(camera->get_is_pulse_guiding());
}

// Falsified by: zwo_camera_driver.cpp run_pulse_timer() waiting out the whole pulse from its own start (the guide line
// stays on for another second).
TEST_CASE("ZWO camera clock - a guide pulse whose timer starts after the pulse's end turns the line off at once",
          "[zwo][camera][unit][clock][interleaving]") {
    FakeZWOSDK sdk;
    FakeTaskClock clock;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    alpacacore::vendor::zwo::seams_for_testing(*camera).pulse_spawn.set([&](std::function<void()> body) {
        return std::thread([&clock, body = std::move(body)] {
            clock.advance(milliseconds(1500));  // the host ran the timer's thread late
            body();
        });
    });
    camera->set_connected(true);
    camera->pulse_guide(0, 1000);
    CHECK(sdk.wait_for_call_count("pulse_guide_off", 1, kRendezvous));
    CHECK(sdk.guide_offs() == std::vector<Direction>{Direction::North});
    CHECK(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
}
