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
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <semaphore>
#include <string_view>
#include <thread>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_mount.h"
#include "mount_scenarios.h"
#include "mount_sequence.h"
#include "send_fault_guard.h"

namespace {

using namespace std::chrono_literals;
using alpacacore::test::call_stepping;
using alpacacore::test::connect_and_park;
using alpacacore::test::FakeMountMotionModel;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeZwoMount;
using alpacacore::test::MountSequence;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::Scenario;
using alpacacore::test::tick;
using alpacacore::test::wait_until;
namespace zwo = alpacacore::vendor::zwo;
namespace error = alpacacore::AlpacaError;

constexpr const char* kInfersParked =
    "the driver takes a mount that moved after :hP# and then stopped for parked, for models whose :Gps# never says so";
constexpr const char* kBlind = "the driver sends axis moves blind, so it misses no reply";

// The AM5 on its own fake's link controls. It steps the clock one poll at a time, so it can also check what each
// poll sent; WireSequence has the looser waits the other mounts share.
class ZwoSequence final : public MountSequence {
public:
    ZwoSequence() {
        REQUIRE(mount_.ok());
        model().set_position(model().lst_hours(), -55.0);
        model().set_tracking(true);
        zwo::ConnectionInfo info;
        info.type = zwo::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = mount_.port();
        info.response_timeout_ms = 1000;  // Well above the 600 ms late-reply fence, below the delayed reply.
        driver_ = zwo::create_zwo_telescope_with_site(0, info, config_.latitude_degrees, config_.longitude_degrees,
                                                      42.0, false, clock_);
        zwo::seams_for_testing(*driver_).goto_spawn.set([this](std::function<void()> body) {
            return std::thread([this, body = std::move(body)] {
                body();
                goto_returned_.release();
            });
        });
    }

    /// The next jog's cap first waits on the clock inside AbortSlew, which cancels it, and is still parked when
    /// AbortSlew returns. The stop check then starts late: 500 ms of virtual time later, unless the clock stands still
    /// for 200 ms of real time.
    void start_stop_check_late() {
        auto& seams = zwo::seams_for_testing(*driver_);
        seams.move_axis_cap_spawn.set([this](std::function<void()> body) {
            std::thread cap([this, body = std::move(body)] {
                cap_start_.block();
                body();
            });
            cap_thread_ = cap.get_id();
            return cap;
        });
        seams.initiator.set([this](std::string_view where) {
            if (where != "AbortSlew") return;
            cap_start_.release();
            cap_parked_in_abort_ = clock_.wait_for_waiter_thread(cap_thread_, kBound);
        });
        clock_.set_after_wake([this](std::unique_lock<std::mutex>& lock, const std::function<bool()>&) {
            if (std::this_thread::get_id() != cap_thread_) return;
            lock.unlock();
            hold_until_virtual(clock_.now() + 250ms);
            lock.lock();
        });
        seams.stop_verify_spawn.set([this](std::function<void()> body) {
            return std::thread([this, late = clock_.now() + 500ms, body = std::move(body)] {
                hold_until_virtual(late);
                body();
            });
        });
    }
    bool cap_parked_in_abort() const { return cap_parked_in_abort_; }

protected:
    alpacacore::TelescopeDriver& driver() override { return *driver_; }
    State state() override { return model().state(); }
    void connect() override { REQUIRE(connect_and_park(*driver_, clock_, kBound)); }

    void go_to(const State& before) override {
        // Always above the horizon at the model site and far enough away to observe motion.
        driver_->slew_to_coordinates_async(model().lst_hours(), before.dec_degrees < -60 ? -50 : -75);
        // The model moves before the :MS reply reaches the driver. Wait for dispatch to resume polling
        // before advancing the clock or injecting a fault into the next poll.
        REQUIRE(goto_returned_.try_acquire_for(kBound));
        REQUIRE(model().slewing());
        REQUIRE(driver_->get_slewing());
    }

    void jog(int axis) override {
        driver_->move_axis(axis, 1.0);
        REQUIRE(wait_until([&] { return state().axis_moving[axis]; }, kBound));
        REQUIRE(driver_->get_slewing());
    }

    void pulse_guide(int direction) override {
        driver_->pulse_guide(direction, 500);
        REQUIRE(wait_until([&] { return model().pulse_active(); }, kBound));
    }

    void start_park() override {
        driver_->park();
        // #2097: this AM5 ignores the blind park command while tracking.
        REQUIRE_FALSE(model().tracking());
        REQUIRE(wait_until([&] { return model().slewing() || model().parked(); }, kBound));
    }

    void park() override {
        start_park();
        if (model().slewing()) REQUIRE(driver_->get_slewing());
        // At 6 degrees/s the trip from the test targets to the pole takes less than seven seconds.
        for (int n = 0; n < 4; ++n) {
            tick(clock_, 2s, kBound);
            if (model().slewing()) REQUIRE(driver_->get_slewing());
        }
    }

    void unpark() override {
        driver_->unpark();
        REQUIRE_FALSE(model().parked());
        driver_->set_tracking(true);
    }

    void abort(bool ignored) override {
        mount_.ignore_stops(ignored ? alpacacore::util::kStopResendRounds : 0);
        // The poll and verifier both ask for status on the first tick, in either order.
        if (ignored) mount_.go_silent(":GU", 2);
        driver_->abort_slew();
        // The wire stop is blind. Check before time advances so a pulse cannot simply expire.
        if (!ignored) REQUIRE(wait_until([&] { return !moving(state()); }, kBound));
        // Wait until the MoveAxis cap that AbortSlew cancelled is gone and each remaining thread is parked. These must
        // be the poll and the stop check: with the poll alone, AbortSlew did not start a check.
        REQUIRE(clock_.wait_for_quiescent(kBound));
        REQUIRE(clock_.waiter_count() == 2);
        // A successful stop takes two still samples 500 ms apart. A failure takes three one-second rounds.
        const auto budget = ignored ? alpacacore::util::kStopVerifyBudget : 750ms;
        for (auto elapsed = 0ms; elapsed < budget; elapsed += 250ms) tick(clock_, 250ms, kBound);
        if (ignored) REQUIRE(slewing(state()));
    }

    void reconnect() override {
        driver_->set_connected(false);
        REQUIRE_FALSE(driver_->get_connected());
        connect();
    }

    // Let the model move and the telemetry poll run between commands.
    void poll() override { tick(clock_, 250ms, kBound); }

    void inject(Fault fault) override {
        if (fault == Fault::Drop) {
            drop_link();
            // A reconnect during motion starts both the poll and the stop verifier.
            const int stops = mount_.count(":Q");
            REQUIRE(connect_and_park(*driver_, clock_, kBound));
            if (mount_.count(":Q") > stops) {
                REQUIRE(clock_.wait_for_waiters(2, kBound));
                for (int n = 0; n < 3; ++n) tick(clock_, 250ms, kBound);
            }
            REQUIRE_FALSE(moving(state()));
        } else {
            const int ra = mount_.count(":GR");
            const int dec = mount_.count(":GD");
            const auto reply = mount_.respond_to(":GR");
            if (fault == Fault::Lost) mount_.go_silent(":GR", 1);
            if (fault == Fault::Late) mount_.delay_next(":GR", 1200ms);
            if (fault == Fault::Cut) mount_.override_wire_reply(":GR", reply.substr(0, 3), 1);
            if (fault == Fault::Repeated) mount_.override_wire_reply(":GR", reply + reply, 1);
            tick(clock_, 250ms, kBound);
            REQUIRE(mount_.count(":GR") > ra);
            if (fault == Fault::Late) REQUIRE(mount_.wait_for_delayed_reply(kBound));
            if (fault == Fault::Repeated) {
                REQUIRE(mount_.count(":GD") > dec);
                // A second RA frame must not become the declination (rounded to wire seconds).
                REQUIRE(std::abs(driver_->get_declination() - state().dec_degrees) < 1.0 / 3600);
            } else {
                REQUIRE(mount_.count(":GD") == dec);
            }
            if (slewing(state())) REQUIRE(driver_->get_slewing());
        }
        // The next exchange must get its own answer, even with stale bytes on the wire.
        REQUIRE(driver_->command_string(":GVP", false) == "AM5");
        // The poll reaches park status only after accepting a complete position.
        const int polls = mount_.count(":Gps");
        tick(clock_, 250ms, kBound);
        REQUIRE(mount_.count(":Gps") > polls);
        REQUIRE(driver_->get_link_fault().empty());
    }

    void lose_link() override { REQUIRE(mount_.drop_link()); }
    void go_silent(bool on) override {
        miss_stops(on);
        mount_.go_silent("", on ? -1 : 0);
    }
    std::unique_ptr<alpacacore::TelescopeDriver> release_driver() override { return std::move(driver_); }

    void drop_link() override {
        lose_link();
        clock_.advance(250ms);  // The poll exits on loss, so tick() cannot wait for another waiter.
        REQUIRE(clock_.wait_for_woken_settled(kBound));
        REQUIRE_FALSE(driver_->get_connected());
        REQUIRE_FALSE(driver_->get_link_fault().empty());
        require_alpaca_error([&] { (void)driver_->get_slewing(); }, error::NotConnected);
    }

    void miss_stops(bool on) override {
        mount_.ignore_stops(on ? std::numeric_limits<int>::max() : 0);
        mount_.set_ignore_axis_stops(on);
    }

    // The stops are blind, so one is lost where the driver sees it: at its send, on a link that stays up.
    void lose_stops(bool on) override { on ? lost_stops_.arm() : lost_stops_.disarm(); }

    void stop_by_itself() override { model().stop(); }
    void other_client_slews() override {
        model().goto_radec(model().lst_hours(), state().dec_degrees < -60 ? -50 : -75);
    }
    std::function<bool()> hold_unpark_reply() override { return hold_reply_to(":Spu"); }
    std::function<bool()> hold_go_to_reply() override { return hold_reply_to(":MS"); }

    void lose_go_tos(bool on) override { mount_.go_silent(":MS", on ? -1 : 0); }

    void hold_wire() override {
        const int reads = mount_.count(":GR");
        mount_.delay_next(":GR", 200ms);  // real time, inside the reply timeout
        clock_.advance(250ms);
        REQUIRE(wait_until([&] { return mount_.count(":GR") > reads; }, kBound));
    }

    // Every status and position read, not the blind stops.
    void lose_status_reads(bool on) override { mount_.go_silent(":G", on ? -1 : 0); }

    void call(const std::function<void()>& fn) override { call_stepping(clock_, fn); }
    std::future<int> call_async(std::function<int()> fn) override {
        return alpacacore::test::async_on_clock(clock_, std::move(fn));
    }

    bool until(const std::function<bool()>& done, std::chrono::seconds limit = 15s) override {
        for (auto spent = 0ms; !done(); spent += 250ms) {
            if (spent >= limit) return false;
            if (!driver_->get_connected()) {  // no poll that tick() could wait for
                clock_.advance(250ms);
                continue;
            }
            tick(clock_, 250ms, kBound);
        }
        return true;
    }

    void check_budget() override { REQUIRE(clock_.now().time_since_epoch() <= 3min); }

private:
    std::function<bool()> hold_reply_to(const std::string& command) {
        const int sent = mount_.count(command);
        mount_.delay_next(command, 200ms);  // real time, inside the reply timeout
        return [this, sent, command] { return mount_.count(command) > sent; };
    }
    FakeMountMotionModel& model() { return *mount_.motion(); }

    // A step loop that waits for the held thread does not move the clock, so the hold also ends after 200 ms of real
    // time. It yields and does not sleep, because a step can take less than a millisecond.
    void hold_until_virtual(FakeTaskClock::clock::time_point time) {
        const auto give_up = std::chrono::steady_clock::now() + 200ms;
        while (clock_.now() < time && std::chrono::steady_clock::now() < give_up) std::this_thread::yield();
    }

    FakeTaskClock clock_;
    const FakeMountMotionModel::Config config_ =
        alpacacore::test::sequence_motion(FakeZwoMount::conformu_motion_config(), clock_);
    FakeZwoMount mount_{clock_, config_, "AM5"};
    alpacacore::test::SendFaultGuard<zwo::ZWOMountProtocolWrapper> lost_stops_{
        EHOSTUNREACH, [](const std::string& command) { return command.starts_with(":Q"); }};
    std::binary_semaphore goto_returned_{0};
    alpacacore::test::Latch cap_start_;
    std::atomic<std::thread::id> cap_thread_{};
    bool cap_parked_in_abort_ = false;
    std::unique_ptr<alpacacore::TelescopeDriver> driver_;
};

}  // namespace

TEST_CASE("ZWO AM - seeded commands keep the reported motion consistent with the mount",
          "[zwo][telescope][unit][zwo-sequence]") {
    alpacacore::test::run_mount_sequences({3547u, 2097u, 2459u}, [] { return std::make_unique<ZwoSequence>(); });
}

// The step loop once took the cancelled cap for the stop check and moved the clock before the check waited on it. The
// check then still read the mount during the next fault, and its ":GD" broke the count there.
TEST_CASE("ZWO AM - a stop check that starts late is over before the next link fault",
          "[zwo][telescope][unit][clock]") {
    ZwoSequence sequence;
    sequence.start_stop_check_late();
    sequence.run(3547u, "MoveAxis axis=0\nAbortSlew fault=lost");
    CHECK(sequence.cap_parked_in_abort());
}

TEST_CASE("ZWO AM - shared motion scenarios", "[zwo][telescope][unit][mount-scenarios]") {
    alpacacore::test::MountScenarios::run([] { return std::make_unique<ZwoSequence>(); },
                                          {.skips = {
                                               {Scenario::LostJogReply, kBlind},
                                               {Scenario::StoppedParkRaises, kInfersParked},
                                           }});
}

// #3904: the jog drops Tracking on this mount, so the Disconnect's stop brings it back, as MoveAxis(axis, 0) does.
TEST_CASE("ZWO AM - a Disconnect during a MoveAxis gives Tracking back", "[zwo][telescope][unit][goto-safety]") {
    FakeTaskClock clock;
    const auto config = alpacacore::test::sequence_motion(FakeZwoMount::conformu_motion_config(), clock);
    FakeZwoMount mount{clock, config, "AM5"};
    REQUIRE(mount.ok());
    mount.motion()->set_tracking(true);
    zwo::ConnectionInfo info;
    info.type = zwo::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = mount.port();
    auto driver = zwo::create_zwo_telescope_with_site(0, info, config.latitude_degrees, config.longitude_degrees, 42.0,
                                                      false, clock);
    REQUIRE(connect_and_park(*driver, clock, 5s));
    REQUIRE(driver->get_tracking());
    const int stops = mount.count(":Q");
    const int enables = mount.count(":Te");
    int axis = 0;
    SECTION("RA") { axis = 0; }
    SECTION("Dec") { axis = 1; }
    driver->move_axis(axis, 1.0);
    driver->set_connected(false);
    REQUIRE(wait_until([&] { return mount.count(":Te") == enables + 1; }, 5s));
    CHECK(mount.count(axis == 0 ? ":Qe" : ":Qn") == 1);
    CHECK(mount.count(axis == 0 ? ":Qn" : ":Qe") == 0);
    CHECK(mount.count(":Q") > stops);
    CHECK(mount.motion()->tracking());
}
