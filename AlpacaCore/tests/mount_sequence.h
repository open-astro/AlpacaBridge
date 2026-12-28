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

// The seeded random mount sequence test every mount driver shares (#3548, after
// the ZWO AM one). A seed draws commands that make sense in the mount's state,
// refusals included, and puts five link faults among them. After each command
// the driver's reported motion is compared with the mount itself. MountSequence
// owns the draw, the fault schedule and the replay; a mount says how to run
// each step. SteppedSequence runs them on a FakeTaskClock, and WireSequence
// adds the link of a mount whose fake answers a FakeMountServer from a
// FakeMountMotionModel: a new driver passes it a WireMount.
//
// MOUNT_SEQUENCE_SEED runs one seed, and MOUNT_SEQUENCE_STEPS replays its steps
// one per line (scripts/nightly_mount_sequences.py).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/motion_guards.h>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <future>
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
    // Real time, for a rendezvous. A silent Sky-Watcher board takes 7 s to fail every stop.
    static constexpr std::chrono::seconds kBound{20};

    MountSequence() = default;
    MountSequence(const MountSequence&) = delete;
    MountSequence& operator=(const MountSequence&) = delete;
    virtual ~MountSequence() = default;

    static bool slewing(const State& s) { return s.slewing || s.axis_moving[0] || s.axis_moving[1]; }
    static bool moving(const State& s) { return slewing(s) || s.pulse_active; }

    /// `steps`, one per line, replays those commands in place of the seed's draws.
    void run(unsigned seed, const char* steps = std::getenv("MOUNT_SEQUENCE_STEPS")) {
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

        if (steps) REQUIRE(*steps != '\0');
        std::istringstream input(steps ? steps : "");
        std::string history;
        // Go on past 18 steps while a fault is left: the last steps may all be pulses, which take none. A replay ends
        // with its steps.
        for (std::size_t i = 0; steps || i < 18 || injected < std::size(faults); ++i) {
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
                        if (!driver().get_tracking()) {
                            const auto code = error_code_of([&] { driver().pulse_guide(direction, 500); });
                            REQUIRE(code == AlpacaError::InvalidOperation);
                            call([this] { driver().set_tracking(true); });
                        }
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
            const bool relinked = step == Step::Reconnect || fault == Fault::Drop;
            if (before.parked && step != Step::Unpark && !(relinked && connect_unparks())) REQUIRE(after.parked);
            REQUIRE(driver().get_at_park() == after.parked);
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
    }

protected:
    friend class MountScenarios;  // mount_scenarios.h drives the steps below in a fixed order

    virtual TelescopeDriver& driver() = 0;
    virtual State state() = 0;
    virtual double jog_rate() const { return 1.0; }  // degrees per second, one AxisRates accepts

    /// Whether AbortSlew finds out when the mount in `s` misses its stops.
    virtual bool checks_stop(const State& s) const { return s.axis_moving[0] || s.axis_moving[1]; }
    /// The mount has no parked state to read back, so each Connect starts
    /// unparked.
    virtual bool connect_unparks() const { return false; }
    /// Slewing reads false for a mount at rest, at the latest once its landing checks are through.
    virtual bool reads_idle() { return true; }

    // Each step ends with the mount doing what was asked; run() then checks what the driver reports.
    virtual void connect() = 0;
    virtual void go_to(const State& before) = 0;
    virtual void jog(int axis) = 0;
    virtual void pulse_guide(int direction) = 0;
    virtual void park() = 0;
    /// Sends Park and returns once the mount is on its way, before it lands.
    virtual void start_park() = 0;
    virtual void unpark() = 0;
    /// With `ignored` the mount misses every stop until the next abort(false), and the driver gives up verifying.
    virtual void abort(bool ignored) = 0;
    virtual void reconnect() = 0;
    /// Loses the link for good, or until the next Connect. The driver finds out
    /// by itself.
    virtual void lose_link() = 0;
    /// The mount hears and answers nothing while on; the link itself stays up.
    virtual void go_silent(bool on) = 0;
    /// Hands the driver over, for a test that destroys it. The sequence takes no driver step after it.
    virtual std::unique_ptr<TelescopeDriver> release_driver() = 0;
    /// Loses the link and returns once the driver reads it lost. Nothing connects again.
    virtual void drop_link() = 0;
    /// The mount misses every stop while on; the driver still reads an acknowledgement.
    virtual void miss_stops(bool on) = 0;
    // The steps below serve single scenarios (#3905). A mount without one skips the scenario.
    /// Each stop is lost on the way while on: the mount never sees it and the driver reads no reply.
    virtual void lose_stops(bool /*on*/) { no_such_step("lose_stops"); }
    /// Each GOTO is lost on the way while on, as lose_stops() loses the stops.
    virtual void lose_go_tos(bool /*on*/) { no_such_step("lose_go_tos"); }
    /// The status poll waits for its reply when this returns, and gets it a moment later (real time, inside
    /// the reply timeout).
    virtual void hold_wire() { no_such_step("hold_wire"); }
    /// The mount obeys the next MoveAxis start, and its reply is lost.
    virtual void lose_jog_reply() { no_such_step("lose_jog_reply"); }
    /// While on, the mount obeys its stops and answers no status read.
    virtual void lose_status_reads(bool /*on*/) { no_such_step("lose_status_reads"); }
    /// The motion under way ends short of its target, as a hand controller's stop or a stalled axis ends it.
    virtual void stop_by_itself() { no_such_step("stop_by_itself"); }
    /// Another client starts a GOTO at the mount.
    virtual void other_client_slews() { no_such_step("other_client_slews"); }
    /// The mount answers the next Unpark a moment late. Returns whether it has got the command.
    virtual std::function<bool()> hold_unpark_reply() {
        no_such_step("hold_unpark_reply");
        return {};
    }
    /// The same for the next GOTO, which the mount obeys at once.
    virtual std::function<bool()> hold_go_to_reply() {
        no_such_step("hold_go_to_reply");
        return {};
    }
    /// The commands the mount's end of the link got since the last call. Empty from a mount that keeps no record.
    virtual std::vector<std::string> take_commands() { return {}; }
    /// Runs a driver call that may wait on the mount's clock.
    virtual void call(const std::function<void()>& fn) { fn(); }
    /// Starts a blocking driver call on its own thread and returns once it waits on the mount's clock.
    virtual std::future<int> call_async(std::function<int()> fn) = 0;
    /// Lets the mount run until `done` holds, for at most `limit` of the mount's time.
    virtual bool until(const std::function<bool()>& done, std::chrono::seconds limit = std::chrono::seconds(15)) = 0;
    /// Lets the mount move and the driver's poll read it.
    virtual void poll() = 0;
    /// Breaks the link once and shows the driver recovers.
    virtual void inject(Fault fault) = 0;
    /// Fails a run whose virtual time has run away.
    virtual void check_budget() = 0;

private:
    static void no_such_step(const char* step) { FAIL("This mount has no " << step << "(): skip the scenario"); }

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

protected:
    // The last stop was missed, and Slewing raises it. abort() clears it when the mount landed by itself.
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
    /// The mount never sees a command that holds one of `texts`; the driver still reads `reply`. As pass_only(), it
    /// applies from the next command on: one that is still on its way meets the rule it was sent under.
    void swallow(std::vector<std::string> texts, std::string reply) {
        static_cast<void>(server_.wait_received());
        std::lock_guard<std::mutex> lock(mutex_);
        swallowed_ = std::move(texts);
        swallow_reply_ = std::move(reply);
    }
    /// The mount sees only the commands that hold one of `texts`, and the driver reads no reply to any other. Empty
    /// lets every command through.
    void pass_only(std::vector<std::string> texts) {
        static_cast<void>(server_.wait_received());
        std::lock_guard<std::mutex> lock(mutex_);
        passed_ = std::move(texts);
    }
    /// Every command that came in since the last call.
    std::vector<std::string> take_commands() {
        static_cast<void>(server_.wait_received());  // a command with no reply can still be on its way
        std::lock_guard<std::mutex> lock(mutex_);
        return std::exchange(commands_, {});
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
            commands_.push_back(command);
            const auto holds = [&](const std::string& text) { return command.find(text) != std::string::npos; };
            if (std::any_of(swallowed_.begin(), swallowed_.end(), holds)) return swallow_reply_;
            if (!passed_.empty() && std::none_of(passed_.begin(), passed_.end(), holds)) return {};
            if (armed_ && holds(armed_->text)) armed = std::exchange(armed_, std::nullopt);
        }
        auto reply = respond_(command);
        if (!armed) return reply;
        if (armed->fault == Fault::Lost) reply.clear();
        // Real time, as the reply deadline it has to miss (decision 0005 rule 6).
        if (armed->fault == Fault::Late) {
            FakeMountServer::note_taken();
            std::this_thread::sleep_for(armed->late_by);
        }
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
    std::vector<std::string> passed_;
    std::vector<std::string> commands_;
    bool delivered_ = false;
    FakeMountServer server_;  // last: its threads use the members above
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

/// The state of a mount with no park command of its own: parked is at rest on
/// the celestial pole, where a driver that was never given a park position
/// sends it, with tracking off.
inline MountSequence::State state_parked_at_pole(const FakeMountMotionModel& model) {
    auto state = model.state();
    // A Park aims 0.5 degrees short of the pole (#4173, #4186).
    state.parked = !state.tracking && !MountSequence::moving(state) && std::abs(state.dec_degrees) > 89.4;
    return state;
}

/// What SteppedSequence needs to know about a mount beyond its motion.
struct MountTraits {
    double jog_rate = 1.0;         // degrees per second, one AxisRates accepts
    bool connect_unparks = false;  // no parked state to read back: each Connect starts unparked
};

/// MountSequence against a driver on a FakeTaskClock. Every wait is virtual
/// time: call() steps the clock under a driver call, until() steps it for a
/// background body. A subclass owns the fake, makes the driver and breaks the
/// link.
class SteppedSequence : public MountSequence {
protected:
    // A step waits for a body the driver just started, not only the ones it woke: a mount-time budget must not run
    // out while a stop check is still on its first exchanges (the scenario 5 flake under load).
    SteppedSequence() { clock_.set_track_task_starts(true); }

    virtual double lst_hours() = 0;
    /// Puts `fault` on one reply, most often to the status poll (on Sky-Watcher,
    /// to the next frame of any kind), and returns once the driver has had it.
    virtual void spoil_reply(Fault fault) = 0;

    double jog_rate() const override { return traits_.jog_rate; }
    bool checks_stop(const State& s) const override {
        if (s.slewing) return true;
        // A fake's Dec axis rests at the pole: a jog that gets there looks like one
        // that took the stop.
        return s.axis_moving[0] || std::abs(s.dec_degrees) < 90 - 20 * traits_.jog_rate;
    }
    bool connect_unparks() const override { return traits_.connect_unparks; }
    bool reads_idle() override {
        return until([this] { return !driver().get_slewing(); });
    }

    void connect() override {
        call([this] { driver().set_connected(true); });
        if (traits_.connect_unparks) {
            REQUIRE_FALSE(driver().get_at_park());
            if (!driver().get_tracking()) call([this] { driver().set_tracking(true); });
        }
        poll();
    }

    void go_to(const State& before) override {
        // Always above the horizon at the model site and far enough away to observe motion.
        const double ra = lst_hours();
        call([&] { driver().slew_to_coordinates_async(ra, before.dec_degrees < -60 ? -50 : -75); });
        REQUIRE(driver().get_slewing());
        REQUIRE(until([this] { return state().slewing; }));
    }

    void jog(int axis) override {
        call([&] { driver().move_axis(axis, traits_.jog_rate); });
        REQUIRE(driver().get_slewing());
        REQUIRE(until([&] { return state().axis_moving[axis]; }));
    }

    void pulse_guide(int direction) override {
        call([&] { driver().pulse_guide(direction, 500); });
        // The body can still wait on the clock for the check of the stop before it (#3701).
        REQUIRE(until([this] { return state().pulse_active; }));
    }

    void start_park() override {
        call([this] { driver().park(); });
        REQUIRE(until([this] {
            const auto now = state();
            return now.slewing || now.parked;
        }));
    }

    void park() override {
        start_park();
        // The driver may never read idle while the mount is still on its way: up to 180 degrees at 1 degree/s, then the
        // driver's landing.
        REQUIRE(until(
            [this] {
                const bool reported = driver().get_slewing();
                const auto now = state();
                if (slewing(now)) REQUIRE(reported);
                return now.parked;
            },
            std::chrono::minutes(4)));
        REQUIRE(until([this] { return driver().get_at_park(); }));
    }

    void unpark() override {
        call([this] { driver().unpark(); });
        call([this] { driver().set_tracking(true); });
    }

    void abort(bool ignored) override {
        miss_stops(ignored);
        call([this] { driver().abort_slew(); });
        if (ignored) {
            REQUIRE(slewing(state()));
            const auto raised = [this] { return error_code_of([this] { (void)driver().get_slewing(); }) != 0; };
            REQUIRE(until([&] { return raised() || !slewing(state()); }));
            if (!raised()) {
                // The GOTO landed by itself before the last round. The check finds the mount at rest, or fails on the
                // reads it took before that.
                step_clock(std::chrono::milliseconds(util::kStopVerifyBudget));
                failed_stop_ = raised();
                if (!failed_stop_) miss_stops(false);
            }
        } else {
            REQUIRE(until([this] { return !moving(state()) && !driver().get_slewing(); }));
        }
    }

    void reconnect() override {
        call([this] { driver().set_connected(false); });
        REQUIRE_FALSE(driver().get_connected());
        connect();
    }

    // Two polls of the slowest driver (OnStep, 1 s): the second one starts after the step has ended.
    void poll() override { step_clock(std::chrono::seconds(2)); }

    void inject(Fault fault) override {
        if (fault == Fault::Drop) {
            drop_link();
            connect();
            // A reconnect after a loss stops whatever it finds moving.
            REQUIRE(until([this] { return !moving(state()) && !driver().get_slewing(); }));
        } else {
            spoil_reply(fault);
            if (slewing(state())) REQUIRE(driver().get_slewing());
            poll();
        }
        REQUIRE(driver().get_connected());
        REQUIRE(driver().get_link_fault().empty());
        // Every exchange gets its own answer again, even with stale bytes on the wire.
        const auto now = state();
        if (!moving(now)) REQUIRE(std::abs(driver().get_declination() - now.dec_degrees) < 2.0 / 3600);
    }

    void drop_link() override {
        lose_link();
        REQUIRE(until([this] { return !driver().get_connected(); }));
        REQUIRE_FALSE(driver().get_link_fault().empty());
        require_alpaca_error([this] { (void)driver().get_slewing(); }, AlpacaError::NotConnected);
    }

    void check_budget() override { REQUIRE(clock_.now().time_since_epoch() <= std::chrono::minutes(30)); }

    void call(const std::function<void()>& fn) override { call_stepping(clock_, fn); }
    std::future<int> call_async(std::function<int()> fn) override { return async_on_clock(clock_, std::move(fn)); }

    void step_clock(std::chrono::milliseconds d) {
        constexpr std::chrono::milliseconds kStep{250};
        for (auto spent = std::chrono::milliseconds(0); spent < d; spent += kStep) {
            clock_.advance(kStep);
            REQUIRE(clock_.wait_for_woken_settled(kBound));
        }
    }

    bool until(const std::function<bool()>& done, std::chrono::seconds limit = std::chrono::seconds(15)) override {
        const auto end = clock_.now() + limit;
        while (!done()) {
            if (clock_.now() >= end) return false;
            step_clock(std::chrono::milliseconds(250));
        }
        return true;
    }

    // The model's sky runs on clock_, from a fixed date, and a fake that is given the host's time does not turn its sky
    // to it. A driver that writes its clock then has the mount hours away from where it points: iOptron's MoveAxis
    // stopped at the altitude limit, or not, by the time of day (#4034). Untrusted, each mount keeps its own clock.
    HostClockTrustGuard keep_mount_clock_{false};
    FakeTaskClock clock_;
    MountTraits traits_;  // the subclass's constructor sets it
};

/// What WireSequence needs to know about a mount.
struct WireMount {
    std::shared_ptr<void> fake;  // owns `model` and what `respond` uses
    FakeMountMotionModel* model;
    FakeMountServer::Responder respond;
    std::function<std::unique_ptr<TelescopeDriver>(int port, FakeTaskClock& clock)> make_driver;
    std::vector<std::string> poll_reads;      // all in every poll; each fault hits the
                                              // reply to the next one in turn
    std::vector<std::string> stops;           // one of them in every stop the driver sends
    std::string stop_reply;                   // what the mount answers it
    std::string go_to;                        // in every GOTO the driver sends
    std::string jog_start{};                  // in every MoveAxis start; empty when the mount answers none
    std::string unpark{};                     // in every Unpark; empty when the driver sends none
    std::chrono::milliseconds reply_timeout;  // the driver's, real time
    MountTraits traits{};
    std::function<MountSequence::State()> state{};  // for a fake that keeps some motion outside its model
};

/// SteppedSequence over TCP for any WireMount.
class WireSequence : public SteppedSequence {
public:
    explicit WireSequence(const std::function<WireMount(FakeTaskClock&)>& make)
        : mount_(make(clock_)), wire_(mount_.respond) {
        traits_ = mount_.traits;
        REQUIRE(wire_.server().ok());
        mount_.model->set_position(WireSequence::lst_hours(), -55.0);
        mount_.model->set_tracking(true);
        driver_ = mount_.make_driver(wire_.server().port(), clock_);
    }

protected:
    TelescopeDriver& driver() override { return *driver_; }
    State state() override {
        static_cast<void>(wire_.server().wait_received());  // as take_commands()
        return mount_.state ? mount_.state() : mount_.model->state();
    }
    double lst_hours() override { return mount_.model->lst_hours(); }

    void miss_stops(bool on) override {
        wire_.swallow(on ? mount_.stops : std::vector<std::string>{}, mount_.stop_reply);
    }

    void lose_stops(bool on) override { wire_.swallow(on ? mount_.stops : std::vector<std::string>{}, {}); }
    void lose_go_tos(bool on) override {
        wire_.swallow(on ? std::vector<std::string>{mount_.go_to} : std::vector<std::string>{}, {});
    }
    void hold_wire() override {
        poll();
        wire_.arm(Fault::Late, mount_.poll_reads.front(), std::chrono::milliseconds(300));
        clock_.advance(std::chrono::seconds(2));  // no step_clock(): it returns only once the poll has its reply
        REQUIRE(wait_until([this] { return wire_.hit(); }, kBound));
    }
    void lose_jog_reply() override {
        REQUIRE_FALSE(mount_.jog_start.empty());
        wire_.arm(Fault::Lost, mount_.jog_start, {});
    }
    void stop_by_itself() override { mount_.model->stop(); }
    void other_client_slews() override { mount_.model->goto_radec(lst_hours(), state().dec_degrees < -60 ? -50 : -75); }
    std::function<bool()> hold_unpark_reply() override {
        REQUIRE_FALSE(mount_.unpark.empty());
        return hold_reply_to(mount_.unpark);
    }
    std::function<bool()> hold_go_to_reply() override { return hold_reply_to(mount_.go_to); }
    void lose_status_reads(bool on) override { wire_.pass_only(on ? mount_.stops : std::vector<std::string>{}); }

    std::vector<std::string> take_commands() override { return wire_.take_commands(); }

    void lose_link() override { REQUIRE(wire_.server().drop_connections()); }
    void go_silent(bool on) override {
        wire_.swallow(on ? std::vector<std::string>{""} : std::vector<std::string>{}, "");
    }
    std::unique_ptr<TelescopeDriver> release_driver() override { return std::move(driver_); }

    void spoil_reply(Fault fault) override {
        wire_.arm(fault, mount_.poll_reads[faults_++ % mount_.poll_reads.size()],
                  mount_.reply_timeout + std::chrono::milliseconds(200));
        REQUIRE(until([this] { return wire_.hit(); }));
        REQUIRE(wait_until([this] { return wire_.delivered(); }, kBound));
    }

private:
    std::function<bool()> hold_reply_to(const std::string& command) {
        wire_.arm(Fault::Late, command, std::chrono::milliseconds(200));  // real time, inside the reply timeout
        return [this] { return wire_.hit(); };
    }

    WireMount mount_;
    FaultyWire wire_;
    std::size_t faults_ = 0;
    std::unique_ptr<TelescopeDriver> driver_;  // last: destroyed before the wire it talks over
};

}  // namespace alpacacore::test
