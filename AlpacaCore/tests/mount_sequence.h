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

#pragma once

// The seeded random mount sequence test every mount driver shares (#3548, after the ZWO AM one). A seed draws commands
// that make sense in the mount's state, refusals included, and puts five link faults among them. After each command
// the driver's reported motion is compared with the mount itself. MountSequence owns the draw, the fault schedule and
// the replay; a mount says how to run each step. WireSequence does that for a mount whose fake answers a
// FakeMountServer from a FakeMountMotionModel: a new driver passes it a WireMount.
//
// MOUNT_SEQUENCE_SEED runs one seed, and MOUNT_SEQUENCE_STEPS replays its steps one per line
// (scripts/nightly_mount_sequences.py).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/motion_guards.h>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_motion_model.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"

namespace alpacacore::test {

class MountSequence {
public:
    using State = FakeMountMotionModel::State;
    enum class Step { GoTo, Jog, Pulse, Park, Unpark, Abort, IgnoreStop, Reconnect };
    enum class Fault { Lost, Late, Cut, Repeated, Drop };
    static constexpr std::chrono::seconds kBound{5};  // real time, for a rendezvous

    MountSequence() = default;
    MountSequence(const MountSequence&) = delete;
    MountSequence& operator=(const MountSequence&) = delete;
    virtual ~MountSequence() = default;

    static bool slewing(const State& s) { return s.slewing || s.axis_moving[0] || s.axis_moving[1]; }
    static bool moving(const State& s) { return slewing(s) || s.pulse_active; }

    void run(unsigned seed) {
        INFO("MOUNT_SEQUENCE_SEED=" << seed);
        std::mt19937 random(seed);
        // Draw faults separately so scheduling them consumes no command draws.
        auto schedule = random;
        Fault faults[] = {Fault::Lost, Fault::Late, Fault::Cut, Fault::Repeated, Fault::Drop};
        std::shuffle(std::begin(faults), std::end(faults), schedule);
        std::size_t injected = 0;
        auto fault_step = [&] { return 1 + 3 * injected + schedule() % 3; };
        auto next_fault = fault_step();
        connect();

        const char* steps = std::getenv("MOUNT_SEQUENCE_STEPS");
        if (steps) REQUIRE(*steps != '\0');
        std::istringstream input(steps ? steps : "");
        std::string history;
        for (std::size_t i = 0; i < 18; ++i) {
            const auto before = state();
            std::string line;
            if (steps && !std::getline(input, line)) return;
            constexpr std::string_view marker = " fault=";
            const auto suffix = line.find(marker);
            const auto action = line.substr(0, suffix);
            if (steps) REQUIRE_FALSE(action.empty());
            const auto command = draw(before, random, action);
            const auto [step, axis, direction] = command;
            history += "\n" + std::to_string(i + 1) + " " + command.text();
            // A live pulse pauses polling. A failed stop needs its retry before another fault.
            const bool pulse = step == Step::Pulse && !before.parked && !slewing(before);
            const bool eligible = step != Step::IgnoreStop && !pulse;
            std::optional<Fault> fault;
            constexpr std::string_view labels[] = {"lost", "late", "cut", "repeated", "drop"};
            if (suffix != std::string::npos) {
                REQUIRE(eligible);
                const auto name = line.substr(suffix + marker.size());
                const auto found = std::find(std::begin(labels), std::end(labels), name);
                REQUIRE(found != std::end(labels));
                fault = static_cast<Fault>(found - std::begin(labels));
            } else if (!steps && eligible && injected < std::size(faults) && i >= next_fault) {
                fault = faults[injected++];
                next_fault = fault_step();
            }
            if (fault) history += " fault=" + std::string(labels[static_cast<int>(*fault)]);
            INFO(history);

            switch (step) {
                case Step::GoTo:
                    go_to(before);
                    break;
                case Step::Jog:
                    if (before.parked) {
                        require_alpaca_error([&] { driver().move_axis(axis, jog_rate()); },
                                             AlpacaError::InvalidWhileParked);
                    } else {
                        jog(axis);
                    }
                    break;
                case Step::Pulse:
                    // Distinct assertions keep a shrink from substituting a different refusal.
                    if (before.parked) {
                        const auto code = error_code_of([&] { driver().pulse_guide(direction, 500); });
                        REQUIRE(code == AlpacaError::InvalidWhileParked);
                    } else if (slewing(before)) {
                        const auto code = error_code_of([&] { driver().pulse_guide(direction, 500); });
                        REQUIRE(code == AlpacaError::InvalidOperation);
                    } else {
                        pulse_guide(direction);
                    }
                    break;
                case Step::Park:
                    park();
                    REQUIRE(state().parked);
                    break;
                case Step::Unpark:
                    unpark();
                    REQUIRE_FALSE(state().parked);
                    break;
                case Step::IgnoreStop:
                case Step::Abort:
                    failed_stop_ = step == Step::IgnoreStop;
                    abort(failed_stop_);
                    break;
                case Step::Reconnect:
                    reconnect();
                    break;
            }

            poll();
            if (fault) {
                const bool reported = driver().get_slewing();  // A drop must not hide a failed retry.
                if (slewing(state())) REQUIRE(reported);
                inject(*fault);
            }
            check_budget();
            const auto after = state();
            if (step == Step::Abort) REQUIRE_FALSE(moving(after));
            if (before.parked && step != Step::Unpark) REQUIRE(after.parked);
            if (!failed_stop_ || !at_park_raises_stop_error()) REQUIRE(driver().get_at_park() == after.parked);
            if (after.parked) {
                REQUIRE_FALSE(moving(after));
                REQUIRE_FALSE(after.tracking);
            }
            if (failed_stop_) {
                const auto message =
                    alpaca_error_message([&] { (void)driver().get_slewing(); }, AlpacaError::DriverException);
                REQUIRE(message.find(util::kStopNotVerifiedText) != std::string::npos);
            } else {
                // Read even at rest. A successful retry must clear the previous stop error.
                const bool reported = driver().get_slewing();
                if (slewing(after)) {
                    REQUIRE(reported);
                } else {
                    REQUIRE(reads_idle());
                }
            }
        }
        if (steps)
            REQUIRE(input.peek() == std::char_traits<char>::eof());
        else
            REQUIRE(injected == std::size(faults));
    }

protected:
    virtual TelescopeDriver& driver() = 0;
    virtual State state() = 0;
    virtual double jog_rate() const { return 1.0; }  // degrees per second, one AxisRates accepts

    /// Whether AbortSlew finds out when the mount in `s` misses its stops.
    virtual bool checks_stop(const State& s) const { return s.axis_moving[0] || s.axis_moving[1]; }
    virtual bool at_park_raises_stop_error() const { return false; }
    virtual bool park_keeps_jog() const { return false; }
    /// Slewing reads false for a mount at rest, at the latest once its landing checks are through.
    virtual bool reads_idle() { return true; }

    // Each step ends with the mount doing what was asked; run() then checks what the driver reports.
    virtual void connect() = 0;
    virtual void go_to(const State& before) = 0;
    virtual void jog(int axis) = 0;
    virtual void pulse_guide(int direction) = 0;
    virtual void park() = 0;
    virtual void unpark() = 0;
    /// With `ignored` the mount misses every stop until the next abort(false), and the driver gives up verifying.
    virtual void abort(bool ignored) = 0;
    virtual void reconnect() = 0;
    /// Lets the mount move and the driver's poll read it.
    virtual void poll() = 0;
    /// Breaks the link once and shows the driver recovers.
    virtual void inject(Fault fault) = 0;
    /// Fails a run whose virtual time has run away.
    virtual void check_budget() = 0;

private:
    struct Command {
        Step step;
        int axis;
        int direction;

        std::string text() const {
            constexpr const char* names[] = {
                "GoTo",     "MoveAxis", "PulseGuide", "Park", "Unpark", "AbortSlew", "AbortSlew (ignored, lost status)",
                "Reconnect"};
            std::string name = names[static_cast<int>(step)];
            if (step == Step::Jog) name += " axis=" + std::to_string(axis);
            if (step == Step::Pulse) name += " direction=" + std::to_string(direction);
            return name;
        }
    };

    // Draw from commands that make sense at each boundary, including refusals. An ignored stop is followed by a
    // working abort so the next step can read Slewing normally. Pulses alone are not slews. A command the driver
    // says it cannot do is left out.
    std::vector<Step> choices(const State& s) {
        std::vector<Step> allowed;
        if (failed_stop_ || s.pulse_active) {
            allowed = {Step::Abort};
        } else if (s.parked) {
            allowed = {Step::Jog, Step::Pulse, Step::Reconnect, Step::Unpark, Step::Unpark};
        } else if (s.slewing) {
            allowed = {Step::IgnoreStop, Step::Pulse, Step::Abort};
        } else if (s.axis_moving[0] || s.axis_moving[1]) {
            allowed = {Step::IgnoreStop, Step::Pulse, Step::Abort, Step::Park};
        } else {
            allowed = {Step::GoTo, Step::Jog, Step::Pulse, Step::Park, Step::Reconnect};
        }
        std::erase_if(allowed, [&](Step step) {
            return (step == Step::IgnoreStop && !checks_stop(s)) ||
                   (step == Step::Park && slewing(s) && park_keeps_jog()) ||
                   (step == Step::GoTo && !driver().get_can_slew_async()) ||
                   (step == Step::Jog && !(driver().get_can_move_axis(0) && driver().get_can_move_axis(1))) ||
                   (step == Step::Pulse && !driver().get_can_pulse_guide()) ||
                   (step == Step::Park && !driver().get_can_park());
        });
        return allowed;
    }

    Command draw(const State& before, std::mt19937& random, const std::string& replay) {
        const auto allowed = choices(before);
        if (replay.empty()) {
            const auto step = allowed.size() == 1 ? allowed.front() : allowed[random() % allowed.size()];
            const int axis = before.axis_moving[0] ? 0 : before.axis_moving[1] ? 1 : static_cast<int>(random() % 2);
            const int direction = (axis == 0 ? 2 : 0) + static_cast<int>(random() % 2);
            return {step, axis, direction};
        }
        // A deletion can make the next command illegal. Only accept steps the generator could draw here.
        for (auto step : allowed) {
            for (int direction = 0; direction < 4; ++direction) {
                const int axis = direction < 2 ? 1 : 0;
                const Command candidate{step, axis, direction};
                if (!before.axis_moving[1 - axis] && candidate.text() == replay) return candidate;
            }
        }
        FAIL("Invalid replay step: " << replay);
        return {};  // Catch2 does not mark FAIL as noreturn.
    }

    bool failed_stop_ = false;
};

/// The body of a mount's sequence case: `seeds`, or the one seed MOUNT_SEQUENCE_SEED names.
inline void run_mount_sequences(std::initializer_list<unsigned> seeds,
                                const std::function<std::unique_ptr<MountSequence>()>& make) {
    if (const char* input = std::getenv("MOUNT_SEQUENCE_SEED")) {
        unsigned seed = 0;
        const auto* end = input + std::string_view(input).size();
        const auto result = std::from_chars(input, end, seed);
        REQUIRE(result.ec == std::errc{});
        REQUIRE(result.ptr == end);
        make()->run(seed);
        return;
    }
    for (unsigned seed : seeds) make()->run(seed);
}

/// A FakeMountServer whose link breaks on request: the fault hits the reply to the next command that holds a text.
class FaultyWire {
public:
    using Fault = MountSequence::Fault;

    explicit FaultyWire(FakeMountServer::Responder respond)
        : respond_(std::move(respond)), server_([this](const std::string& command) { return answer(command); }) {}

    FakeMountServer& server() { return server_; }

    void arm(Fault fault, std::string text, std::chrono::milliseconds late_by) {
        std::lock_guard<std::mutex> lock(mutex_);
        armed_ = {fault, std::move(text), late_by};
        delivered_ = false;
    }
    bool hit() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return !armed_;
    }
    /// The faulted reply, late or not, is on its way to the driver.
    bool delivered() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return delivered_;
    }
    /// The mount never sees a command that holds one of `texts`; the driver still reads `reply`.
    void swallow(std::vector<std::string> texts, std::string reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        swallowed_ = std::move(texts);
        swallow_reply_ = std::move(reply);
    }

private:
    struct Armed {
        Fault fault;
        std::string text;
        std::chrono::milliseconds late_by;
    };

    std::string answer(const std::string& command) {
        std::optional<Armed> armed;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto holds = [&](const std::string& text) { return command.find(text) != std::string::npos; };
            if (std::any_of(swallowed_.begin(), swallowed_.end(), holds)) return swallow_reply_;
            if (armed_ && holds(armed_->text)) armed = std::exchange(armed_, std::nullopt);
        }
        auto reply = respond_(command);
        if (!armed) return reply;
        if (armed->fault == Fault::Lost) reply.clear();
        if (armed->fault == Fault::Late) std::this_thread::sleep_for(armed->late_by);
        if (armed->fault == Fault::Cut) reply.resize(reply.size() / 2);
        if (armed->fault == Fault::Repeated) reply += reply;
        std::lock_guard<std::mutex> lock(mutex_);
        delivered_ = true;
        return reply;
    }

    FakeMountServer::Responder respond_;
    mutable std::mutex mutex_;
    std::optional<Armed> armed_;
    std::vector<std::string> swallowed_;
    std::string swallow_reply_;
    bool delivered_ = false;
    FakeMountServer server_;  // last: its threads use the members above
};

/// What WireSequence needs to know about a mount.
struct WireMount {
    std::shared_ptr<void> fake;  // owns `model` and what `respond` uses
    FakeMountMotionModel* model;
    FakeMountServer::Responder respond;
    std::function<std::unique_ptr<TelescopeDriver>(int port, FakeTaskClock& clock)> make_driver;
    std::string position_read;                // in every poll; the faults hit its reply
    std::vector<std::string> stops;           // one of them in every stop the driver sends
    std::string stop_reply;                   // what the mount answers it
    std::chrono::milliseconds reply_timeout;  // the driver's, real time
    double jog_rate = 1.0;                    // degrees per second, one AxisRates accepts
    bool checks_jog_stop = true;              // AbortSlew verifies the stop of a MoveAxis, not only of a slew
    // Known defects, off once the driver is fixed.
    bool at_park_raises_stop_error = false;         // #3702: AtPark raises a failed AbortSlew, not only a failed Park
    bool park_keeps_jog = false;                    // #3700: a MoveAxis that a Park ended still counts as running
    std::function<MountSequence::State()> state{};  // for a fake that keeps some motion outside its model
};

/// The motion model setup of a sequence on `clock`: the fake's own, started at a fixed date.
inline FakeMountMotionModel::Config sequence_motion(FakeMountMotionModel::Config config, FakeTaskClock& clock) {
    config.clock = [&clock] {
        return std::chrono::sys_days{std::chrono::year{2026} / 1 / 1} + clock.now().time_since_epoch();
    };
    return config;
}

/// The same for a WireSequence: 1 degree/s, so a GOTO outlasts a missed stop, and a park position near the targets.
inline FakeMountMotionModel::Config wire_sequence_motion(FakeMountMotionModel::Config config, FakeTaskClock& clock) {
    config.slew_deg_per_s = 1.0;
    config.park = {1.0, -80.0};
    return sequence_motion(std::move(config), clock);
}

/// MountSequence over TCP for any WireMount. Every wait is virtual time: call() steps the clock under a driver call,
/// until() steps it for a background body.
class WireSequence : public MountSequence {
public:
    explicit WireSequence(const std::function<WireMount(FakeTaskClock&)>& make)
        : mount_(make(clock_)), wire_(mount_.respond) {
        REQUIRE(wire_.server().ok());
        model().set_position(model().lst_hours(), -55.0);
        model().set_tracking(true);
        driver_ = mount_.make_driver(wire_.server().port(), clock_);
    }

protected:
    TelescopeDriver& driver() override { return *driver_; }
    State state() override { return mount_.state ? mount_.state() : model().state(); }
    double jog_rate() const override { return mount_.jog_rate; }
    bool checks_stop(const State& s) const override { return s.slewing || mount_.checks_jog_stop; }
    bool at_park_raises_stop_error() const override { return mount_.at_park_raises_stop_error; }
    bool park_keeps_jog() const override { return mount_.park_keeps_jog; }
    bool reads_idle() override {
        return until([this] { return !driver_->get_slewing(); });
    }

    void connect() override {
        call([this] { driver_->set_connected(true); });
        poll();
    }

    void go_to(const State& before) override {
        // Always above the horizon at the model site and far enough away to observe motion.
        const double ra = model().lst_hours();
        call([&] { driver_->slew_to_coordinates_async(ra, before.dec_degrees < -60 ? -50 : -75); });
        REQUIRE(driver_->get_slewing());
        REQUIRE(until([this] { return model().slewing(); }));
    }

    void jog(int axis) override {
        call([&] { driver_->move_axis(axis, mount_.jog_rate); });
        REQUIRE(driver_->get_slewing());
        REQUIRE(until([&] { return state().axis_moving[axis]; }));
    }

    void pulse_guide(int direction) override {
        call([&] { driver_->pulse_guide(direction, 500); });
        REQUIRE(wait_until([this] { return state().pulse_active; }, kBound));
    }

    void park() override {
        call([this] { driver_->park(); });
        REQUIRE(until([this] { return model().slewing() || model().parked(); }));
        // The driver may never read idle while the mount is still on its way.
        REQUIRE(until(
            [this] {
                const bool reported = driver_->get_slewing();
                if (slewing(state())) REQUIRE(reported);
                return model().parked();
            },
            std::chrono::minutes(3)));
        REQUIRE(until([this] { return driver_->get_at_park(); }));
    }

    void unpark() override {
        call([this] { driver_->unpark(); });
        call([this] { driver_->set_tracking(true); });
    }

    void abort(bool ignored) override {
        wire_.swallow(ignored ? mount_.stops : std::vector<std::string>{}, mount_.stop_reply);
        call([this] { driver_->abort_slew(); });
        if (ignored) {
            REQUIRE(slewing(state()));
            REQUIRE(until([this] { return error_code_of([this] { (void)driver_->get_slewing(); }) != 0; }));
        } else {
            REQUIRE(until([this] { return !moving(state()) && !driver_->get_slewing(); }));
        }
    }

    void reconnect() override {
        call([this] { driver_->set_connected(false); });
        REQUIRE_FALSE(driver_->get_connected());
        connect();
    }

    // Two polls of the slowest driver (OnStep, 1 s): the second one starts after the step has ended.
    void poll() override { step_clock(std::chrono::seconds(2)); }

    void inject(Fault fault) override {
        if (fault == Fault::Drop) {
            REQUIRE(wire_.server().drop_connections());
            REQUIRE(until([this] { return !driver_->get_connected(); }));
            REQUIRE_FALSE(driver_->get_link_fault().empty());
            require_alpaca_error([this] { (void)driver_->get_slewing(); }, AlpacaError::NotConnected);
            connect();
            // A reconnect after a loss stops whatever it finds moving.
            REQUIRE(until([this] { return !moving(state()) && !driver_->get_slewing(); }));
        } else {
            wire_.arm(fault, mount_.position_read, mount_.reply_timeout + std::chrono::milliseconds(200));
            REQUIRE(until([this] { return wire_.hit(); }));
            REQUIRE(wait_until([this] { return wire_.delivered(); }, kBound));
            if (slewing(state())) REQUIRE(driver_->get_slewing());
            poll();
        }
        REQUIRE(driver_->get_connected());
        REQUIRE(driver_->get_link_fault().empty());
        // Every exchange gets its own answer again, even with stale bytes on the wire.
        const auto now = state();
        if (!moving(now)) REQUIRE(std::abs(driver_->get_declination() - now.dec_degrees) < 2.0 / 3600);
    }

    void check_budget() override { REQUIRE(clock_.now().time_since_epoch() <= std::chrono::minutes(30)); }

private:
    FakeMountMotionModel& model() { return *mount_.model; }

    void call(const std::function<void()>& fn) { call_stepping(clock_, fn); }

    void step_clock(std::chrono::milliseconds d) {
        constexpr std::chrono::milliseconds kStep{250};
        for (auto spent = std::chrono::milliseconds(0); spent < d; spent += kStep) {
            clock_.advance(kStep);
            REQUIRE(clock_.wait_for_woken_settled(kBound));
        }
    }

    bool until(const std::function<bool()>& done, std::chrono::seconds limit = std::chrono::seconds(15)) {
        const auto end = clock_.now() + limit;
        while (!done()) {
            if (clock_.now() >= end) return false;
            step_clock(std::chrono::milliseconds(250));
        }
        return true;
    }

    FakeTaskClock clock_;
    WireMount mount_;
    FaultyWire wire_;
    std::unique_ptr<TelescopeDriver> driver_;  // last: destroyed before the wire it talks over
};

}  // namespace alpacacore::test
