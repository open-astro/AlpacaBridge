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

// The Rainbow Astro driver test rig: one FakeRainbowAstroMount and one driver on one FakeTaskClock, shared by the
// telescope, deferred-connect and clock-trust test files.

#pragma once

#include <alpacacore/telescope_driver.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_rainbowastro_mount.h"
#include "fake_task_clock.h"

namespace alpacacore::test::rainbowastro_rig {

namespace rainbow = alpacacore::vendor::rainbowastro;
using alpacacore::TelescopeDriver;
using namespace std::chrono_literals;

// The vendor's 1x sidereal (15"/s): the unit of every speed preset.
inline constexpr double kSidereal = 15.0 / 3600.0;
// The fake's CU3 default (1500x): the MoveAxis maximum, 6.25 degrees/s.
inline constexpr double kMaxRate = 1500.0 * kSidereal;
// A real-time bound for the fake to log a blind command the driver has already written.
inline constexpr auto kWireBound = 2000ms;

inline FakeRainbowAstroOptions serial_options() {
    FakeRainbowAstroOptions options;
    options.transport = FakeRainbowAstroOptions::Transport::Serial;
    return options;
}

inline FakeRainbowAstroOptions mc_options() {
    FakeRainbowAstroOptions options;
    options.rst_series = false;
    return options;
}

inline rainbow::TelescopeOptions model_options(rainbow::Model model) {
    rainbow::TelescopeOptions options;
    options.model = model;
    return options;
}

// True once `getter` throws an AlpacaException (a kept motion error); the caller checks the code and the text.
template <typename Getter>
bool throws(Getter&& getter) {
    return alpacacore::test::error_code_of([&] { (void)getter(); }) != 0;
}

// The threads of the driver's operation slots while they run (Rig::track_slots()). A body whose deadline is on the
// task clock must wait on the clock before the clock moves: a stepping loop that advances while it is still on the
// wire (its dispatch, a tick's exchanges) runs the deadline out under it, which under CPU load ended a short slew as
// "did not end within N s" in a few milliseconds of real time, and aged a paused poll's frame into a lost link.
class SlotThreads {
public:
    std::function<std::thread(std::function<void()>)> spawn() {
        return [this](std::function<void()> body) {
            {
                const std::lock_guard<std::mutex> lock(mutex_);
                ++running_;  // counted before the thread exists, so a step cannot slip in before it registers
            }
            return std::thread([this, body = std::move(body)] {
                {
                    const std::lock_guard<std::mutex> lock(mutex_);
                    ids_.insert(std::this_thread::get_id());
                }
                body();
                const std::lock_guard<std::mutex> lock(mutex_);
                ids_.erase(std::this_thread::get_id());
                --running_;
            });
        };
    }

    // Waits (real time, at most `bound`) until every slot thread that runs waits on `clock`. A thread held on
    // something else (a case's hook latch) only delays the step by the bound.
    void wait_parked(FakeTaskClock& clock, std::chrono::milliseconds bound = 100ms) const {
        const auto deadline = std::chrono::steady_clock::now() + bound;
        while (std::chrono::steady_clock::now() < deadline) {
            std::set<std::thread::id> ids;
            int running = 0;
            {
                const std::lock_guard<std::mutex> lock(mutex_);
                ids = ids_;
                running = running_;
            }
            if (running == 0) return;
            if (static_cast<std::size_t>(running) == ids.size() &&
                std::all_of(ids.begin(), ids.end(),
                            [&clock](std::thread::id id) { return clock.wait_for_waiter_thread(id, 0ms); })) {
                return;
            }
            std::this_thread::sleep_for(1ms);
        }
    }

private:
    mutable std::mutex mutex_;
    std::set<std::thread::id> ids_;
    int running_ = 0;
};

// One fake mount and one driver on one fake clock. Members die in reverse order: the driver before the mount it talks
// to (and before the slot tracker its threads report to), both before the clock and the trust guard.
struct Rig {
    // An untrusted host clock: a connect seeds UTCDate from the mount and writes nothing to it (open-astro#2480).
    alpacacore::test::HostClockTrustGuard trust{false};
    FakeTaskClock clock;
    FakeRainbowAstroMount mount;
    SlotThreads slots;
    std::unique_ptr<TelescopeDriver> driver;

    explicit Rig(FakeRainbowAstroOptions options = {}, rainbow::TelescopeOptions telescope = {}, int device_number = 0)
        : mount(clock, options),
          driver(rainbow::create_rainbowastro_telescope(device_number, mount.connection_info(), telescope, clock)) {
        REQUIRE(mount.ok());
        // The poll gives its turn at the link to a client command and goes on when that one ends. Without this, no step
        // waits for it then, and the clock can pass util::kLinkStalenessBound before its frame is out.
        clock.set_track_notified_waits(true);
        track_slots();
    }

    // Replaces the driver with one on `info` (a wider ack or read window, say), its slots tracked as the first one's.
    void replace_driver(const rainbow::ConnectionInfo& info) {
        driver = rainbow::create_rainbowastro_telescope(0, info, {}, clock);
        track_slots();
    }

    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;

    TelescopeDriver& d() { return *driver; }

    // Every slot but the status poll, whose frame ages with the clock by design. A case that installs its own spawn
    // on one of these slots replaces this one there.
    void track_slots() {
        auto& seams = rainbow::seams_for_testing(*driver);
        for (const auto* spawn : {&seams.motion_spawn, &seams.pulse_ra_spawn, &seams.pulse_dec_spawn,
                                  &seams.move_axis_cap_spawn, &seams.stop_verify_spawn, &seams.clock_resync_spawn}) {
            spawn->set(slots.spawn());
        }
    }

    // Connects, then waits until the status poll is parked on the clock, so the next advance() wakes it.
    void connect() {
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5000ms));
        REQUIRE(driver->get_connected());
    }

    // Connects with the status poll stopped: a tick then runs only through poll(tick), and nothing else waits on the
    // clock until a case starts a motion.
    void connect_paused() {
        rainbow::set_status_poll_paused_for_testing(*driver, true);
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
    }

    // One status poll tick as tick number `tick` (5: :CY#, :Ct?#, :GH#; 10: also :GY#, :CP#, :Cv#, :CT#).
    void poll(int tick) { REQUIRE(rainbow::poll_status_tick_for_testing(*driver, tick)); }

    // The shared step_until() (driver_rig.h) by `step` (the motion body polls every 250 ms, the status poll every 1 s).
    // A running slot body must be parked before each step too (SlotThreads): with the status poll running, the clock
    // can be quiet while a body just started has not reached it, and stepping then would run the task clock past
    // util::kLinkStalenessBound, so a getter would read the never-refreshed frame as a lost link.
    bool step_until(const std::function<bool()>& done, std::chrono::milliseconds step = 100ms) {
        return alpacacore::test::step_until(
            clock, done,
            {.step = step, .limit = 30min, .rendezvous = 5s, .advance = [this](std::chrono::nanoseconds by) {
                 slots.wait_parked(clock);
                 clock.advance(by);
             }});
    }

    // alpacacore::test::call_stepping() that also waits for a running slot body to park before each step: a synchronous
    // slew's caller sleeps on the clock between its checks, so call_stepping() alone steps while the body is still on
    // the wire. Runs `fn` on its own thread, steps by `step` until it returns, then rethrows what it threw.
    template <typename Fn>
    void call_stepping(Fn&& fn, std::chrono::milliseconds step = 50ms) {
        std::exception_ptr error;
        std::atomic<bool> finished{false};
        const auto snapshot = clock.waiter_snapshot();
        std::thread caller([&] {
            try {
                fn();
            } catch (...) {
                error = std::current_exception();
            }
            finished.store(true);
        });
        const auto caller_id = caller.get_id();
        const auto deadline = std::chrono::steady_clock::now() + 60s;
        while (!finished.load() && std::chrono::steady_clock::now() < deadline) {
            const bool parked = clock.wait_for_waiter_thread(caller_id, 20ms) || clock.has_new_waiter_since(snapshot);
            if (parked && !finished.load()) {
                slots.wait_parked(clock);
                clock.advance(step);
                (void)clock.wait_for_woken_settled(100ms);
            }
        }
        const bool returned = finished.load();
        alpacacore::test::join_or_abort(caller, [&finished] { return finished.load(); }, clock, step);
        REQUIRE(returned);
        if (error) std::rethrow_exception(error);
    }

    // alpacacore::test::abort_slew_stepping() through call_stepping() above.
    void abort_slew_stepping() {
        call_stepping([this] {
            driver->abort_slew();
            const auto deadline = std::chrono::steady_clock::now() + 30s;
            while (driver->get_slewing()) {
                if (std::chrono::steady_clock::now() > deadline) {
                    throw std::runtime_error("abort_slew_stepping: Slewing still true 30 s after AbortSlew");
                }
                std::this_thread::sleep_for(1ms);
            }
        });
    }

    // Advances the clock by `total` in steps of `step`, letting what each step wakes park again (a bounded run, for a
    // case that checks nothing changes).
    void run_for(std::chrono::milliseconds total, std::chrono::milliseconds step = 250ms) {
        for (auto done = 0ms; done < total; done += step) {
            clock.advance(step);
            (void)clock.wait_for_woken_settled(kWireBound);
        }
    }

    // Waits (real time) until the fake has logged `command` `n` times: a blind command is written before the fake
    // reads it.
    bool sent(const std::string& command, int n = 1) const { return mount.wait_for_count(command, n, kWireBound); }

    // Waits as sent() does, then holds only if the fake logged `command` exactly `n` times. A positive count read
    // straight after a driver call races the fake's reader when the call ended on a blind command (one with no
    // reply): under load the bytes are still in flight when the call returns.
    bool sent_exactly(const std::string& command, int n) const { return sent(command, n) && mount.count(command) == n; }

    // The commands the mount received from index `from` on.
    std::vector<std::string> commands_from(std::size_t from) const {
        const auto all = mount.commands();
        return {all.begin() + static_cast<std::ptrdiff_t>(std::min(from, all.size())), all.end()};
    }

    // A GOTO target on the meridian now (63.9 degrees up at Dec -60 at the fake's southern site).
    std::pair<double, double> meridian_target(double dec_degrees = -60.0) {
        return {mount.motion().lst_hours(), dec_degrees};
    }
};

// The index of the first `command` in `commands`, or -1.
inline int index_of(const std::vector<std::string>& commands, const std::string& command) {
    const auto it = std::find(commands.begin(), commands.end(), command);
    return it == commands.end() ? -1 : static_cast<int>(it - commands.begin());
}

}  // namespace alpacacore::test::rainbowastro_rig
