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

#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iterator>
#include <random>
#include <string>
#include <string_view>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_mount.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::connect_and_park;
using alpacacore::test::FakeMountMotionModel;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeZwoMount;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::tick;
using alpacacore::test::wait_until;
namespace zwo = alpacacore::vendor::zwo;
namespace error = alpacacore::AlpacaError;
using State = FakeMountMotionModel::State;
constexpr auto kBound = 5s;

bool slewing(const State& s) { return s.slewing || s.axis_moving[0] || s.axis_moving[1]; }

bool moving(const State& s) { return slewing(s) || s.pulse_active; }

// Draw from commands that make sense at each boundary, including refusals. An ignored stop is followed by a
// working abort so the next step can read Slewing normally. Pulses alone are not slews.
enum class Step { GoTo, Jog, Pulse, Park, Unpark, Abort, IgnoreStop, Reconnect };
Step next_step(const State& s, bool failed_stop, std::mt19937& random) {
    if (failed_stop || s.pulse_active) return Step::Abort;
    if (s.parked) {
        constexpr Step parked[] = {Step::Jog, Step::Pulse, Step::Reconnect, Step::Unpark, Step::Unpark};
        return parked[random() % std::size(parked)];
    }
    if (s.slewing) return random() % 2 ? Step::Abort : Step::Pulse;
    if (s.axis_moving[0] || s.axis_moving[1]) {
        constexpr Step jogging[] = {Step::IgnoreStop, Step::Pulse, Step::Abort, Step::Park};
        return jogging[random() % std::size(jogging)];
    }
    constexpr Step idle[] = {Step::GoTo, Step::Jog, Step::Pulse, Step::Park, Step::Reconnect};
    return idle[random() % std::size(idle)];
}

enum class Fault { Lost, Late, Cut, Repeated, Drop };

void inject_fault(Fault fault, FakeZwoMount& mount, FakeTaskClock& clock, alpacacore::TelescopeDriver& driver) {
    if (fault == Fault::Drop) {
        REQUIRE(mount.drop_link());
        clock.advance(250ms);  // The poll exits on loss, so tick() cannot wait for another waiter.
        REQUIRE(clock.wait_for_woken_settled(kBound));
        REQUIRE_FALSE(driver.get_connected());
        REQUIRE_FALSE(driver.get_link_fault().empty());
        require_alpaca_error([&] { (void)driver.get_slewing(); }, error::NotConnected);
        // A reconnect during motion starts both the poll and the stop verifier.
        const int stops = mount.count(":Q");
        REQUIRE(connect_and_park(driver, clock, kBound));
        if (mount.count(":Q") > stops) {
            REQUIRE(clock.wait_for_waiters(2, kBound));
            for (int n = 0; n < 3; ++n) tick(clock, 250ms, kBound);
        }
        REQUIRE_FALSE(moving(mount.motion()->state()));
    } else {
        const int ra = mount.count(":GR");
        const int dec = mount.count(":GD");
        const auto reply = mount.respond_to(":GR");
        if (fault == Fault::Lost) mount.go_silent(":GR", 1);
        if (fault == Fault::Late) mount.delay_next(":GR", 1200ms);
        if (fault == Fault::Cut) mount.override_wire_reply(":GR", reply.substr(0, 3), 1);
        if (fault == Fault::Repeated) mount.override_wire_reply(":GR", reply + reply, 1);
        tick(clock, 250ms, kBound);
        REQUIRE(mount.count(":GR") > ra);
        if (fault == Fault::Late) REQUIRE(mount.wait_for_delayed_reply(kBound));
        if (fault == Fault::Repeated) {
            REQUIRE(mount.count(":GD") > dec);
            // A second RA frame must not become the declination (rounded to wire seconds).
            REQUIRE(std::abs(driver.get_declination() - mount.motion()->state().dec_degrees) < 1.0 / 3600);
        } else {
            REQUIRE(mount.count(":GD") == dec);
        }
        if (slewing(mount.motion()->state())) REQUIRE(driver.get_slewing());
    }
    // The next exchange must get its own answer, even with stale bytes on the wire.
    REQUIRE(driver.command_string(":GVP", false) == "AM5");
    // The poll reaches park status only after accepting a complete position.
    const int polls = mount.count(":Gps");
    tick(clock, 250ms, kBound);
    REQUIRE(mount.count(":Gps") > polls);
    REQUIRE(driver.get_link_fault().empty());
}

void run_sequence(unsigned seed) {
    INFO("ZWO_AM_SEED=" << seed);
    std::mt19937 random(seed);
    // Draw faults separately so scheduling them consumes no command draws.
    auto schedule = random;
    Fault faults[] = {Fault::Lost, Fault::Late, Fault::Cut, Fault::Repeated, Fault::Drop};
    std::shuffle(std::begin(faults), std::end(faults), schedule);
    std::size_t injected = 0;
    auto fault_step = [&] { return 1 + 3 * injected + schedule() % 3; };
    auto next_fault = fault_step();
    FakeTaskClock clock;
    auto config = FakeZwoMount::conformu_motion_config();
    config.clock = [&] {
        return std::chrono::sys_days{std::chrono::year{2026} / 1 / 1} + clock.now().time_since_epoch();
    };
    FakeZwoMount mount(clock, config, "AM5");
    REQUIRE(mount.ok());
    auto& model = *mount.motion();
    model.set_position(model.lst_hours(), -55.0);
    model.set_tracking(true);
    zwo::ConnectionInfo info;
    info.type = zwo::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = mount.port();
    info.response_timeout_ms = 800;  // Above the 600 ms late-reply fence, below the delayed reply.
    auto driver = zwo::create_zwo_telescope_with_site(0, info, config.latitude_degrees, config.longitude_degrees, 42.0,
                                                      false, clock);
    REQUIRE(connect_and_park(*driver, clock, kBound));

    bool failed_stop = false;
    std::string history;
    for (std::size_t i = 0; i < 18; ++i) {
        const auto before = model.state();
        const Step step = next_step(before, failed_stop, random);
        const int axis = before.axis_moving[0] ? 0 : before.axis_moving[1] ? 1 : static_cast<int>(random() % 2);
        const int direction = (axis == 0 ? 2 : 0) + static_cast<int>(random() % 2);
        constexpr const char* names[] = {
            "GoTo",     "MoveAxis", "PulseGuide", "Park", "Unpark", "AbortSlew", "AbortSlew (ignored, lost status)",
            "Reconnect"};
        history += "\n" + std::to_string(i + 1) + " " + names[static_cast<int>(step)];
        if (step == Step::Jog) history += " axis=" + std::to_string(axis);
        if (step == Step::Pulse) history += " direction=" + std::to_string(direction);
        INFO(history);

        switch (step) {
            case Step::GoTo:
                // Always above the horizon at the model site and far enough away to observe motion.
                driver->slew_to_coordinates_async(model.lst_hours(), before.dec_degrees < -60 ? -50 : -75);
                REQUIRE(wait_until([&] { return model.slewing(); }, kBound));
                REQUIRE(driver->get_slewing());
                break;
            case Step::Jog:
                if (before.parked) {
                    require_alpaca_error([&] { driver->move_axis(axis, 1.0); }, error::InvalidWhileParked);
                } else {
                    driver->move_axis(axis, 1.0);
                    REQUIRE(wait_until([&] { return model.state().axis_moving[axis]; }, kBound));
                    REQUIRE(driver->get_slewing());
                }
                break;
            case Step::Pulse:
                if (before.parked || slewing(before)) {
                    require_alpaca_error([&] { driver->pulse_guide(direction, 500); },
                                         before.parked ? error::InvalidWhileParked : error::InvalidOperation);
                } else {
                    driver->pulse_guide(direction, 500);
                    REQUIRE(wait_until([&] { return model.pulse_active(); }, kBound));
                }
                break;
            case Step::Park:
                driver->park();
                // #2097: this AM5 ignores the blind park command while tracking.
                REQUIRE_FALSE(model.tracking());
                REQUIRE(wait_until([&] { return model.slewing() || model.parked(); }, kBound));
                if (model.slewing()) REQUIRE(driver->get_slewing());
                // At 6 degrees/s the trip from the test targets to the pole takes less than seven seconds.
                for (int n = 0; n < 4; ++n) {
                    tick(clock, 2s, kBound);
                    if (model.slewing()) REQUIRE(driver->get_slewing());
                }
                REQUIRE(model.parked());
                break;
            case Step::Unpark:
                driver->unpark();
                REQUIRE_FALSE(model.parked());
                driver->set_tracking(true);
                break;
            case Step::IgnoreStop:
            case Step::Abort: {
                failed_stop = step == Step::IgnoreStop;
                mount.ignore_stops(failed_stop ? alpacacore::util::kStopResendRounds : 0);
                // The poll and verifier both ask for status on the first tick, in either order.
                if (failed_stop) mount.go_silent(":GU", 2);
                const auto other_waiters = clock.waiter_threads();
                driver->abort_slew();
                // The wire stop is blind. Check before time advances so a pulse cannot simply expire.
                if (!failed_stop) REQUIRE(wait_until([&] { return !moving(model.state()); }, kBound));
                REQUIRE(clock.wait_for_waiter_other_than(other_waiters, kBound));
                // A successful stop takes two still samples 500 ms apart. A failure takes three one-second rounds.
                const auto budget = failed_stop ? alpacacore::util::kStopVerifyBudget : 750ms;
                for (auto elapsed = 0ms; elapsed < budget; elapsed += 250ms) tick(clock, 250ms, kBound);
                break;
            }
            case Step::Reconnect:
                driver->set_connected(false);
                REQUIRE_FALSE(driver->get_connected());
                REQUIRE(connect_and_park(*driver, clock, kBound));
                break;
        }

        // Let the model move and the telemetry poll run between commands.
        tick(clock, 250ms, kBound);
        // A pulse pauses polling. Let its abort or a failed stop's retry run before the next fault.
        if (injected < std::size(faults) && i >= next_fault && !failed_stop && !model.pulse_active()) {
            const auto fault = faults[injected++];
            constexpr const char* labels[] = {"lost", "late", "cut", "repeated", "drop"};
            const auto label = labels[static_cast<int>(fault)];
            history += " fault=" + std::string(label);
            INFO("fault=" << label);
            const bool reported = driver->get_slewing();  // A drop must not hide a failed retry.
            if (slewing(model.state())) REQUIRE(reported);
            inject_fault(fault, mount, clock, *driver);
            next_fault = fault_step();
        }
        REQUIRE(clock.now().time_since_epoch() <= 3min);
        const auto after = model.state();
        if (step == Step::Abort) REQUIRE_FALSE(moving(after));
        if (before.parked && step != Step::Unpark) REQUIRE(after.parked);
        REQUIRE(driver->get_at_park() == after.parked);
        if (after.parked) {
            REQUIRE_FALSE(moving(after));
            REQUIRE_FALSE(after.tracking);
        }
        if (failed_stop) {
            REQUIRE(slewing(after));
            const auto message = alpaca_error_message([&] { (void)driver->get_slewing(); }, error::DriverException);
            REQUIRE(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
        } else {
            // Read even at rest. A successful retry must clear the previous stop error.
            const bool reported = driver->get_slewing();
            if (slewing(after)) REQUIRE(reported);
        }
    }
    REQUIRE(injected == std::size(faults));
}
}  // namespace

TEST_CASE("ZWO AM - seeded commands keep the reported motion consistent with the mount",
          "[zwo][telescope][unit][zwo-sequence]") {
    if (const char* input = std::getenv("ZWO_AM_SEED")) {
        unsigned seed = 0;
        const auto* end = input + std::string_view(input).size();
        const auto result = std::from_chars(input, end, seed);
        REQUIRE(result.ec == std::errc{});
        REQUIRE(result.ptr == end);
        run_sequence(seed);
        return;
    }
    for (unsigned seed : {3547u, 2097u, 2459u}) run_sequence(seed);
}
