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

// open-astro#575, ZWO: the GOTO setup thread sends ":MS" after the initiator
// returned; a mount that rejects it ("Mount rejected GOTO request") was logged
// as "GOTO failed" and Slewing simply dropped to false once its force window (slew_hold_)
// expired. The next Slewing read must return an Alpaca error instead
// (contract reference in test_skywatcher_async_slew_failure.cpp).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <semaphore>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"  // settle_connected
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_mount.h"
#include "send_fault_guard.h"

namespace {

using Clock = std::chrono::steady_clock;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeZwoMount;
using alpacacore::test::Latch;
using alpacacore::test::timed;

alpacacore::vendor::zwo::ConnectionInfo endpoint(int port, int response_timeout_ms) {
    alpacacore::vendor::zwo::ConnectionInfo conn;
    conn.type = alpacacore::vendor::zwo::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = port;
    conn.response_timeout_ms = response_timeout_ms;
    return conn;
}

using alpacacore::test::wait_until;
using namespace std::chrono_literals;

// The AM5 under test, on the clock the driver reads: GOTO, park and the status flags are the mount's, so a test
// advances the clock instead of sleeping.
struct Rig {
    FakeTaskClock clock;
    FakeZwoMount mount{clock, "AM5"};
    alpacacore::test::CountedBodies caps;   // MoveAxis cap bodies
    alpacacore::test::CountedBodies gotos;  // GOTO setup bodies
    alpacacore::test::Latch fence;          // open from the start: see fence_waits()
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    explicit Rig(int response_timeout_ms = 1000) {
        driver = alpacacore::vendor::zwo::create_zwo_telescope(0, endpoint(mount.port(), response_timeout_ms), clock);
        // Every case runs on cap_spawn(), installed before the connect as the seam requires. A case that swaps in
        // another factory must restore cap_spawn() afterwards, or tick() silently loses its live-cap count.
        alpacacore::vendor::zwo::seams_for_testing(*driver).move_axis_cap_spawn.set(cap_spawn());
        alpacacore::vendor::zwo::seams_for_testing(*driver).goto_spawn.set(gotos.factory());
        fence.release();
        alpacacore::vendor::zwo::seams_for_testing(*driver).initiator.set([this](std::string_view name) {
            if (name == "fence waits") fence.block();
        });
    }
    // Waits until a command that ends a GOTO has fenced it and waits for the GOTO's mount call in flight. Without this
    // a case that releases that call can let the GOTO go on before a caller on its own thread has fenced it. Not for a
    // case that sets its own initiator hook.
    bool fence_waits() { return fence.wait_entered(); }
    // The cap's thread factory, so tick() knows when a cap body has ended (#3274).
    std::function<std::thread(std::function<void()>)> cap_spawn() { return caps.factory(); }
    // Waits until each GOTO setup body has returned: the driver has then acted on the mount's answer to ":MS" (the GOTO
    // is watched or its failure is kept, and the poll may read again). ":MS" in the mount's log, and a later exchange
    // too, come before that. Not for a case that sets its own goto_spawn.
    bool goto_setup_ended() { return gotos.ended(); }
    ~Rig() {
        mount.release();
        driver.reset();
    }
    void connect(std::chrono::milliseconds budget = std::chrono::seconds(10)) {
        REQUIRE(mount.ok());
        REQUIRE(alpacacore::test::settle_connected(*driver, true, budget));
        // The first poll starts with the connect: a case that acts in the middle of it runs in an order of its own.
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    }
    // One poll step: wait for the poll loop to park on the clock, advance, let the woken waiters finish.
    // A running jog adds the clock waiter of its cap body (#2651), so the poll loop is parked once that many waiters
    // are there; a jog the fake still holds with no cap body (its start failed) falls back to the one waiter.
    // A jog whose cap body has returned (its stop failed, and the fake runs on) adds none: waiting for it cost 2 s a
    // step (#3274).
    void tick(std::chrono::nanoseconds duration = std::chrono::milliseconds(250)) {
        const auto parked = static_cast<std::size_t>(1 + std::min(mount.jogging_axes(), caps.live()));
        if (!clock.wait_for_waiters(parked, std::chrono::seconds(2))) {
            REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        }
        clock.advance(duration);
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    // Steps the clock until the driver has noted the lost link. Not tick(): the poll loop ends itself at the loss, so
    // one that ends after a read of Connected leaves no waiter to wait for.
    void await_link_lost(std::chrono::nanoseconds step = std::chrono::milliseconds(250)) {
        REQUIRE(alpacacore::test::step_until_disconnected(clock, *driver, step));
    }
    // A GOTO's setup pauses the poll loop until the mount has answered ":MS" or the GOTO is cancelled; the paused
    // loop re-checks every 50 ms of clock time. Step it until it has read status again. The setup ends first, or the
    // clock would run ahead of the mount's answer by as many steps as a slow host takes to give it.
    void await_poll_resumed() {
        REQUIRE(goto_setup_ended());
        const int base = mount.count(":GU");
        for (int i = 0; i < 2000 && !mount.wait_for_count(":GU", base + 1, std::chrono::milliseconds(1)); ++i) {
            tick(std::chrono::milliseconds(50));
        }
        REQUIRE(mount.count(":GU") > base);
        // That ":GU" can come in the middle of the first poll after the connect, on a slow host. Wait until the loop is
        // parked: a poll that ends while an AbortSlew sends its ":Q" starts the stop check too.
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    }
};

// A command received exactly as written ("" prefix matching would also count ":Qe" for ":Q").
int count_exact(const FakeZwoMount& mount, const std::string& command) {
    const auto all = mount.commands();
    return static_cast<int>(std::count(all.begin(), all.end(), command));
}

// Every command only the GOTO setup thread sends (site read, site/time write, target write): open-astro#720
// requires that none arrives after the call that fences the GOTO has returned.
int setup_count(const FakeZwoMount& mount) {
    int total = 0;
    for (const char* setup : {":GMGE", ":SMGE", ":SMTI", ":Sr", ":Sd"}) total += mount.count(setup);
    return total;
}

// The jog commands ":Me" / ":Mw" / ":Mn" / ":Ms".
int jog_count(const FakeZwoMount& mount) {
    int total = 0;
    for (const char* jog : {":Me", ":Mw", ":Mn", ":Ms"}) total += mount.count(jog);
    return total;
}

// Threw only for the driver-specific DriverException (0x500) the #575 contract
// requires; any other code is ThrewOther, so a changed code fails the tests.
enum class SlewingRead : std::uint8_t { True, False, Threw, ThrewOther };

SlewingRead read_slewing(alpacacore::TelescopeDriver& driver, std::string* message = nullptr) {
    try {
        return driver.get_slewing() ? SlewingRead::True : SlewingRead::False;
    } catch (const alpacacore::AlpacaException& ex) {
        if (message) *message = ex.what();
        return ex.error_code() == alpacacore::AlpacaError::DriverException ? SlewingRead::Threw
                                                                           : SlewingRead::ThrewOther;
    }
}

// ConformU's STANDARD response target for an initiator.
constexpr auto kInitiatorBudget = std::chrono::milliseconds(1000);

// Whether a ":MS" followed the initiator: the setup is a straight run of wire exchanges, so a GOTO that was going to
// go out does within this real-time bound.
bool goto_sent_within_setup_window(const FakeZwoMount& mount) {
    return wait_until([&] { return mount.count(":MS") > 0; }, 500ms);
}

// open-astro#720: the setup commands received once the fencing call returned, after the same bound, so a setup
// thread the call did not join has had time to send whatever it was going to send.
int setup_sent_after_return(const FakeZwoMount& mount, int at_return) {
    static_cast<void>(wait_until([&] { return setup_count(mount) > at_return; }, 500ms));
    return setup_count(mount) - at_return;
}

// #2408: e3 is a refusal now, so the GOTO setup's only retry is e7's site/time re-sync. Blocks that re-sync (the
// second ":SMGE" the GOTO body sends, counted by the send gate) on @p latch, so a test holds a GOTO between a refused
// ":MS" and its retry. A fence waits for the held call, so an initiator under test runs on its own thread.
void hold_e7_resync(alpacacore::TelescopeDriver& driver, alpacacore::test::Latch& latch) {
    auto sites = std::make_shared<std::atomic<int>>(0);
    alpacacore::vendor::zwo::seams_for_testing(driver).goto_send.set([&latch, sites](std::string_view label) {
        if (label == ":SMGE" && ++*sites == 2) latch.block();
    });
}

}  // namespace

TEST_CASE("ZWO rejected Sync preserves an active guide pulse and its position offset",
          "[zwo][telescope][async][sync-fence]") {
    const int targets = GENERATE(0, 1, 2);
    const int direction = GENERATE(0, 2);
    Rig rig;
    rig.connect();
    if (targets == 1) rig.driver->set_target_right_ascension(6.0);
    if (targets == 2) rig.driver->set_target_declination(30.0);

    const double ra = rig.driver->get_right_ascension();
    const double dec = rig.driver->get_declination();
    rig.driver->pulse_guide(direction, 2000);
    REQUIRE(rig.mount.wait_for_count(":Mg", 1, std::chrono::seconds(5)));
    REQUIRE(rig.driver->get_is_pulse_guiding());
    const double guided_ra = rig.driver->get_right_ascension();
    const double guided_dec = rig.driver->get_declination();
    REQUIRE((direction == 0 ? guided_dec - dec : guided_ra - ra) > 0.0);
    const int writes = setup_count(rig.mount);

    try {
        rig.driver->sync_to_target();
        FAIL("Sync with incomplete targets must fail");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
    }

    CHECK(rig.driver->get_is_pulse_guiding());
    CHECK(rig.driver->get_right_ascension() == guided_ra);
    CHECK(rig.driver->get_declination() == guided_dec);
    CHECK(setup_count(rig.mount) == writes);
    CHECK(rig.mount.count(":SMMC") == 0);
    CHECK(rig.mount.count(":CM") == 0);
}

TEST_CASE("ZWO Sync cancels a pending GOTO retry before changing the target", "[zwo][telescope][async][sync-fence]") {
    const bool target_form = GENERATE(false, true);
    const bool fallback = GENERATE(false, true);
    CAPTURE(target_form, fallback);
    alpacacore::test::Latch latch;
    Rig rig;
    rig.mount.set_position(5.5, 20.0);  // a Sync is bounded to 5 degrees (#2408)
    hold_e7_resync(*rig.driver, latch);
    rig.connect();
    rig.mount.reject_goto("e7", 1);
    if (fallback) rig.mount.override_reply(":SMMC", "e2");
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
    REQUIRE(latch.wait_entered());  // the e7 re-sync is held: the retry is pending

    auto sync = std::async(std::launch::async, [&] {
        if (target_form) {
            rig.driver->sync_to_target();
        } else {
            rig.driver->sync_to_coordinates(5.6, 21.0);
        }
    });
    const bool at_fence = rig.fence_waits();
    const bool synced_while_held = rig.mount.wait_for_count(":SMMC", 1, std::chrono::milliseconds(200));
    latch.release();  // before any REQUIRE can unwind, so the future's destructor never waits on the latch
    REQUIRE_NOTHROW(sync.get());
    CHECK(at_fence);
    CHECK_FALSE(synced_while_held);  // the Sync's fence waits for the GOTO call in flight
    REQUIRE(rig.mount.count(":CM") == (fallback ? 1 : 0));
    // The old retry must not start a slew using the target registers Sync just replaced.
    CHECK_FALSE(rig.mount.wait_for_count(":MS", 2, std::chrono::milliseconds(500)));
    CHECK_FALSE(rig.mount.slewing());
}

TEST_CASE("ZWO GOTO retries retain their captured target after target property writes",
          "[zwo][telescope][async][sync-fence]") {
    alpacacore::test::Latch latch;
    Rig rig;
    hold_e7_resync(*rig.driver, latch);
    rig.connect();
    rig.mount.reject_goto("e7", 1);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
    REQUIRE(latch.wait_entered());  // the e7 re-sync is held: the retry is pending
    rig.driver->set_target_right_ascension(6.0);
    rig.driver->set_target_declination(-15.0);
    latch.release();
    REQUIRE(rig.mount.wait_for_count(":MS", 2, std::chrono::seconds(5)));
    REQUIRE(rig.goto_setup_ended());
    rig.await_poll_resumed();
    rig.tick(std::chrono::seconds(6));
    CHECK(rig.mount.ra_hours() == 5.5);
    CHECK(rig.mount.dec_degrees() == 20.0);
}

TEST_CASE("ZWO target property writes wait for a complete Sync or GOTO target transaction",
          "[zwo][telescope][async][sync-fence]") {
    const bool sync_owner = GENERATE(false, true);
    const bool ra_write = GENERATE(false, true);
    CAPTURE(sync_owner, ra_write);
    Rig rig;
    rig.mount.set_position(5.5, 20.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.override_reply(":SMMC", "e2");
    rig.mount.hold_reply(":Sr");
    std::future<void> sync;
    if (sync_owner) {
        sync = std::async(std::launch::async, [&] { rig.driver->sync_to_coordinates(5.5, 20.0); });
    } else {
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
    }
    const bool held = rig.mount.wait_until_held(std::chrono::seconds(5));
    auto setter = std::async(std::launch::async, [&] {
        if (ra_write) {
            rig.driver->set_target_right_ascension(7.0);
        } else {
            rig.driver->set_target_declination(-30.0);
        }
    });
    // Getters stay responsive, but a competing setter cannot publish halfway through the transaction.
    const bool replaced = wait_until(
        [&] {
            return ra_write ? rig.driver->get_target_right_ascension() != 5.5
                            : rig.driver->get_target_declination() != 20.0;
        },
        50ms);
    rig.mount.release();  // release before any fatal assertion or future join
    setter.get();
    if (sync.valid()) {
        sync.get();
    } else {
        REQUIRE(rig.mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
        rig.driver->abort_slew();
    }
    REQUIRE(held);
    CHECK_FALSE(replaced);
    std::string ra, dec;
    for (const auto& command : rig.mount.commands()) {
        if (command.starts_with(":Sr")) ra = command;
        if (command.starts_with(":Sd")) dec = command;
        if (command == (sync_owner ? ":CM" : ":MS")) {
            CHECK(ra == ":Sr05:30:00");
            CHECK(dec == ":Sd+20:00:00");
        }
    }
    CHECK(rig.mount.count(sync_owner ? ":CM" : ":MS") == 1);
}

TEST_CASE("ZWO failed Sync target transactions stop and release the next command",
          "[zwo][telescope][async][sync-fence]") {
    const std::string rejected = GENERATE(std::string(":Sr"), std::string(":Sd"), std::string(":CM"));
    CAPTURE(rejected);
    Rig rig;
    rig.mount.set_position(6.0, -15.0);  // a Sync is bounded to 5 degrees (#2408)
    rig.connect();
    rig.mount.override_reply(":SMMC", "e2");
    rig.mount.override_reply(rejected, "e2", 1);
    try {
        rig.driver->sync_to_coordinates(6.0, -15.0);
        FAIL("Expected the rejected Sync transaction to throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidValue);
    }
    CHECK(rig.mount.count(":Sd") == (rejected == ":Sr" ? 0 : 1));
    CHECK(rig.mount.count(":CM") == (rejected == ":CM" ? 1 : 0));
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(6.1, -14.0));
    CHECK(rig.mount.count(":CM") == (rejected == ":CM" ? 2 : 1));
}

TEST_CASE("ZWO telescope - all four equatorial slews are refused while Tracking is false",
          "[zwo][telescope][async][tracking-guard]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    mount.set_tracking(false);
    rig.connect();
    REQUIRE_FALSE(driver->get_tracking());

    using alpacacore::test::require_alpaca_error;
    // Argument validation comes first: a bad Dec is InvalidValue even with Tracking off.
    require_alpaca_error([&] { driver->slew_to_coordinates(5.5, 95.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(5.5, 95.0); }, alpacacore::AlpacaError::InvalidValue);

    driver->set_target_right_ascension(5.5);  // the target forms need one; the setters write it to the mount
    driver->set_target_declination(20.0);
    const int targets_before = mount.count(":Sr") + mount.count(":Sd");
    require_alpaca_error([&] { driver->slew_to_coordinates(5.5, 20.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);

    // Neither a target write nor a GOTO reached the mount, and the driver is not slewing.
    CHECK_FALSE(wait_until(
        [&] { return mount.count(":MS") != 0 || mount.count(":Sr") + mount.count(":Sd") != targets_before; }, 500ms));
    CHECK(read_slewing(*driver) == SlewingRead::False);

    // With the mount tracking the same call goes through.
    mount.set_tracking(true);
    rig.tick();
    REQUIRE(driver->get_tracking());
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(wait_until([&] { return mount.count(":MS") >= 1; }, 5s));
    driver->set_connected(false);
}

// ":GU" may drop the tracking flag while a GOTO runs: a retarget of the driver's own GOTO is not refused for
// it, past the 5 s force window too. A commanded Tracking=false is still off.
TEST_CASE("ZWO telescope - a retarget of its own GOTO in flight is not refused for Tracking",
          "[zwo][telescope][async][tracking-guard]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();
    REQUIRE(driver->get_tracking());

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":MS") >= 1; }, 5s));
    REQUIRE(rig.goto_setup_ended());
    mount.hold_running(true);                                // a GOTO that reports no tracking and never settles
    mount.set_tracking(false);
    rig.tick(std::chrono::milliseconds(5500));  // past the 5 s Slewing force window
    REQUIRE_FALSE(driver->get_tracking());
    CHECK(read_slewing(*driver) == SlewingRead::True);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, 25.0));
    CHECK(wait_until([&] { return mount.count(":MS") >= 2; }, 5s));

    // Tracking=false during the GOTO is a commanded off: the next slew is refused, nothing more sent.
    driver->set_tracking(false);
    try {
        driver->slew_to_coordinates_async(6.5, 25.0);
        FAIL("Expected an AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
    }
    CHECK_FALSE(wait_until([&] { return mount.count(":MS") > 2; }, 500ms));
    driver->set_connected(false);
}

TEST_CASE("ZWO slew completion waits for the final coordinate pair", "[zwo][telescope][async][arrival]") {
    const bool reject_final = GENERATE(false, true);
    CAPTURE(reject_final);
    for (const bool delay_ra : {true, false}) {
        CAPTURE(delay_ra);
        Rig rig;
        auto& mount = rig.mount;
        auto& driver = rig.driver;
        const std::string delayed = delay_ra ? ":GR" : ":GD";
        mount.set_position(20.0 + 47.0 / 60.0, 64.0 + 59.0 / 60.0);
        mount.set_moving(true);  // under way before the connect, as from the hand controller
        rig.connect(std::chrono::seconds(5));
        REQUIRE(driver->get_slewing());
        REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
        // The mount arrives. The delayed coordinate read stays in flight until released, and may then be refused.
        const int gu_at_arrival = mount.count(":GU");
        mount.hold_reply(delayed);
        if (reject_final) mount.override_reply(delayed, "bad");
        mount.set_position(20.0 + 47.0 / 60.0 + 56.0 / 3600.0, 65.0);
        mount.set_moving(false);
        rig.clock.advance(std::chrono::milliseconds(250));
        REQUIRE(mount.wait_until_held(std::chrono::seconds(5)));
        // GU says stopped, but GR/GD are still in flight: completion must stay hidden.
        CHECK(mount.count(":GU") == gu_at_arrival + 1);
        CHECK(driver->get_slewing());
        mount.release();
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
        if (reject_final) {
            // The next GU proves the previous coordinate read failed and the poll retried.
            rig.tick();
            REQUIRE(mount.count(":GU") >= gu_at_arrival + 2);
            CHECK(driver->get_slewing());
            mount.override_reply(delayed, "", 0);
            rig.tick();
        }
        REQUIRE_FALSE(driver->get_slewing());
        CHECK(std::abs(driver->get_right_ascension() - (20.0 + 47.0 / 60.0 + 56.0 / 3600.0)) < 1e-9);
        CHECK(std::abs(driver->get_declination() - 65.0) < 1e-9);
        CHECK(alpacacore::test::settle_connected(*driver, false));
    }
}

TEST_CASE("ZWO own GOTO remains retargetable until arrival is published unless Tracking is commanded off",
          "[zwo][telescope][async][arrival][goto-ownership]") {
    const bool reject_ra = GENERATE(false, true);
    const bool command_tracking_off = GENERATE(false, true);
    CAPTURE(reject_ra, command_tracking_off);
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    const std::string rejected = reject_ra ? ":GR" : ":GD";
    rig.connect(std::chrono::seconds(5));
    REQUIRE(driver->get_tracking());
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":MS") == 1; }, 5s));
    rig.await_poll_resumed();
    mount.hold_running(true);  // the GOTO keeps reporting motion, and no tracking
    mount.set_tracking(false);
    const int pairs_before = mount.count(":GD");
    rig.tick();
    REQUIRE(wait_until([&] { return mount.count(":GD") > pairs_before; }, 5s));  // a complete pair while moving
    // The force window alone would permit a retarget even if GU cleared ownership too early.
    rig.tick(std::chrono::milliseconds(5500));
    mount.override_reply(rejected, "bad");  // the final pair of the stop is refused
    mount.hold_running(false);              // the GOTO lands at the next status read
    const int gu_before_stop = mount.count(":GU");
    rig.clock.advance(std::chrono::milliseconds(250));
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(mount.count(":GU") > gu_before_stop);
    REQUIRE_FALSE(driver->get_tracking());
    REQUIRE(driver->get_slewing());

    const auto require_refused_without_writes = [&] {
        const int gotos = mount.count(":MS");
        const int targets = mount.count(":Sr") + mount.count(":Sd");
        try {
            driver->slew_to_coordinates_async(6.5, 25.0);
            FAIL("Expected Tracking-off retarget to be refused");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        }
        CHECK_FALSE(wait_until(
            [&] { return mount.count(":MS") != gotos || mount.count(":Sr") + mount.count(":Sd") != targets; }, 500ms));
    };

    if (command_tracking_off) {
        // Explicit Tracking=false revokes the exception even when the mount already reports it off.
        REQUIRE_NOTHROW(driver->set_tracking(false));
        require_refused_without_writes();
        // #3921: a Tracking=true the mount refuses leaves it off.
        mount.override_reply(":Te", "e2#", 1);
        REQUIRE_THROWS_AS(driver->set_tracking(true), alpacacore::AlpacaException);
        require_refused_without_writes();
    } else {
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, 25.0));
        REQUIRE(wait_until([&] { return mount.count(":MS") == 2; }, 5s));
        REQUIRE(rig.goto_setup_ended());
        CHECK(driver->get_slewing());
        mount.override_reply(rejected, "", 0);
        rig.await_poll_resumed();
        rig.tick(std::chrono::milliseconds(5500));
        REQUIRE(wait_until([&] { return !driver->get_slewing(); }, 8s));
        CHECK(std::abs(driver->get_right_ascension() - 6.0) < 1e-9);  // the retarget's landing, as the mount reports
        CHECK(std::abs(driver->get_declination() - 25.0) < 1e-9);
        REQUIRE_FALSE(driver->get_tracking());
        require_refused_without_writes();
    }
    CHECK(alpacacore::test::settle_connected(*driver, false));
}

TEST_CASE("ZWO GOTO stays incomplete when Connected refresh polls during setup",
          "[zwo][telescope][async][goto-setup]") {
    alpacacore::test::Latch latch;
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    hold_e7_resync(*driver, latch);
    rig.connect();

    mount.reject_goto("e7", 1);
    driver->set_target_right_ascension(6.0);
    driver->set_target_declination(25.0);
    driver->slew_to_target_async();
    REQUIRE(mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
    REQUIRE(latch.wait_entered());  // the e7 re-sync is held: the retry is pending
    mount.set_position(13.0, 46.0);
    const int pairs_before = mount.count(":GD");
    driver->set_connected(true);  // deliberately refreshes stopped telemetry while the retry is pending
    const bool refreshed = mount.count(":GD") > pairs_before;
    const bool read_stopped = std::abs(driver->get_right_ascension() - 13.0) < 1e-9;
    const int gotos = mount.count(":MS");
    const auto slewing = read_slewing(*driver);
    latch.release();
    CHECK(refreshed);
    CHECK(read_stopped);
    CHECK(gotos == 1);  // rejected, not accepted
    CHECK(slewing == SlewingRead::True);

    REQUIRE(mount.wait_for_count(":MS", 2, std::chrono::seconds(5)));
    REQUIRE(rig.goto_setup_ended());
    rig.await_poll_resumed();
    rig.tick(std::chrono::milliseconds(5500));
    CHECK_FALSE(driver->get_slewing());
    CHECK(std::abs(driver->get_right_ascension() - 6.0) < 1e-9);
    CHECK(std::abs(driver->get_declination() - 25.0) < 1e-9);
    driver->set_connected(false);
}

TEST_CASE("ZWO moving status remains visible when coordinate reads fail", "[zwo][telescope][async][arrival]") {
    Rig rig;
    rig.connect(std::chrono::seconds(5));
    REQUIRE_FALSE(rig.driver->get_slewing());
    rig.mount.set_moving(true);
    rig.mount.override_reply(":GR", "bad");
    rig.tick();
    CHECK(rig.driver->get_slewing());
    CHECK(alpacacore::test::settle_connected(*rig.driver, false));
}

TEST_CASE("ZWO Unpark during GOTO setup cancels the pending retry", "[zwo][telescope][async][goto-setup]") {
    alpacacore::test::Latch latch;
    Rig rig;
    hold_e7_resync(*rig.driver, latch);
    rig.connect();
    rig.mount.reject_goto("e7", 1);
    rig.driver->slew_to_coordinates_async(6.0, 25.0);
    REQUIRE(rig.mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
    REQUIRE(latch.wait_entered());  // the e7 re-sync is held: the retry is pending
    auto unpark = std::async(std::launch::async, [&] { rig.driver->unpark(); });
    const bool at_fence = rig.fence_waits();
    latch.release();
    REQUIRE_NOTHROW(unpark.get());
    REQUIRE(at_fence);
    rig.tick(std::chrono::milliseconds(5500));
    CHECK(rig.mount.count(":MS") == 1);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(alpacacore::test::settle_connected(*rig.driver, false));
}

TEST_CASE("ZWO slow setup retries complete after an accepted GOTO", "[zwo][telescope][async][goto-setup]") {
    const std::string rejection = "e7";  // e3 and e5 are refusals, never retried (#2408)
    Rig rig;
    rig.connect();
    rig.mount.reject_goto(rejection, 1);
    rig.mount.hold_reply(":Sr");
    rig.driver->slew_to_coordinates_async(6.0, 25.0);
    const bool held = rig.mount.wait_until_held(std::chrono::seconds(5));
    CHECK(held);
    rig.clock.advance(std::chrono::milliseconds(5500));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.count(":MS") == 0);
    rig.mount.release();
    REQUIRE(rig.mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
    REQUIRE(rig.mount.wait_for_count(":MS", 2, std::chrono::seconds(5)));
    REQUIRE(rig.goto_setup_ended());
    rig.await_poll_resumed();
    rig.tick(std::chrono::milliseconds(5500));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(std::abs(rig.driver->get_right_ascension() - 6.0) < 1e-9);
    CHECK(std::abs(rig.driver->get_declination() - 25.0) < 1e-9);
    CHECK(alpacacore::test::settle_connected(*rig.driver, false));
}

// #3693: a setup that outlasts the initiator's 5 s window keeps Slewing true, and the accepted GOTO then lands on the
// mount's own stopped status after its 1 s move, not at the end of the window re-armed at ":MS" acceptance.
TEST_CASE("ZWO slow setup keeps Slewing and lands the GOTO on the mount's status (#3693)",
          "[zwo][telescope][async][goto-setup]") {
    Rig rig;
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    rig.mount.set_slew_duration(std::chrono::seconds(1));
    rig.mount.hold_reply(":Sr");
    rig.driver->slew_to_coordinates_async(6.0, 25.0);
    REQUIRE(rig.mount.wait_until_held(std::chrono::seconds(5)));
    rig.tick(std::chrono::milliseconds(5500));  // the initiator's original force window expires during setup
    CHECK(rig.driver->get_slewing());
    rig.mount.release();
    REQUIRE(rig.mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
    REQUIRE(rig.goto_setup_ended());

    const int pairs_before = rig.mount.count(":GD");
    rig.await_poll_resumed();
    REQUIRE(rig.mount.count(":GD") > pairs_before);
    CHECK(rig.driver->get_slewing());

    rig.tick(std::chrono::milliseconds(1500));
    CHECK_FALSE(rig.mount.slewing());
    CHECK_FALSE(rig.driver->get_slewing());  // well inside the 5 s window re-armed at ":MS" acceptance
    CHECK(std::abs(rig.driver->get_right_ascension() - 6.0) < 1e-9);
    CHECK(std::abs(rig.driver->get_declination() - 25.0) < 1e-9);
    CHECK(alpacacore::test::settle_connected(*rig.driver, false));
}

TEST_CASE("ZWO horizon rejection never retries with mirrored longitude", "[zwo][telescope][async][longitude]") {
    const bool west = GENERATE(false, true);
    CAPTURE(west);
    const double longitude = west ? -100.5 : 100.5;
    const std::string wire_site = west ? "+30*00:00&+100*30:00" : "+30*00:00&-100*30:00";
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    mount.override_reply(":GMGE", wire_site);  // the mount keeps reporting this site, whatever is written to it
    mount.reject_goto("e5");
    rig.connect();
    const auto site_writes = [&](bool wrong_only) {
        int total = 0;
        for (const auto& command : mount.commands()) {
            if (!command.starts_with(":SMGE")) continue;
            if (!wrong_only || command != ":SMGE" + wire_site) ++total;
        }
        return total;
    };
    const int writes_before = site_writes(false);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    std::string error;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &error) == SlewingRead::Threw; }, 10s));
    CHECK(error.find("e5") != std::string::npos);
    CHECK(mount.count(":MS") == 1);  // #2408: an e5 refusal is not sent again
    CHECK(site_writes(false) >= writes_before + 1);
    CHECK(site_writes(true) == 0);
    CHECK(std::abs(driver->get_site_longitude() - longitude) < 1e-9);
    CHECK(alpacacore::test::settle_connected(*driver, false));
}

TEST_CASE("ZWO async - a GOTO the mount rejects surfaces through Slewing (#575)",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.reject_goto("2");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":MS") >= 1; }, 5s));  // ":MS" went out on the GOTO thread

    // Today: "GOTO failed: Mount rejected GOTO request" in the log, then
    // Slewing=false after the 5 s force window. Must read as an error.
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*driver, &message) == SlewingRead::Threw; }, 10s));
    CHECK_FALSE(message.empty());
    CHECK(message.find("Slew") != std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);  // preserved, not one-shot

    // Only Slewing reports the failure: a rejected GOTO must not turn a
    // position read into that error.
    const auto position_read_error = [&](const std::function<void()>& read) {
        try {
            read();
        } catch (const std::exception& ex) {
            return std::string(ex.what());
        }
        return std::string();
    };
    CHECK(position_read_error([&] { (void)driver->get_right_ascension(); }).find("SlewToTargetAsync") ==
          std::string::npos);
    CHECK(position_read_error([&] { (void)driver->get_declination(); }).find("SlewToTargetAsync") == std::string::npos);
    CHECK(read_slewing(*driver) == SlewingRead::Threw);

    // AbortSlew is a valid later command: it clears the stored failure.
    REQUIRE_NOTHROW(driver->abort_slew());
    const SlewingRead after_abort = read_slewing(*driver);
    CHECK((after_abort == SlewingRead::True || after_abort == SlewingRead::False));
    driver->set_connected(false);
}

TEST_CASE("ZWO async - AbortSlew during GOTO setup is not reported as a slew failure (#575)",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    // The mount would reject the GOTO, but the client aborts while the setup
    // thread is still writing the target: the abort cancels the setup, so the
    // rejection that would have followed must never be recorded.
    mount.reject_goto("2");
    mount.delay_next(":Sr", std::chrono::milliseconds(150));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    // open-astro#720: abort while the ":Sr" is in flight. The fence lets that
    // one round trip finish and nothing after it, and nothing at all once
    // AbortSlew has returned.
    REQUIRE(wait_until([&] { return mount.count(":Sr") > 0; }, 5s));
    REQUIRE_NOTHROW(driver->abort_slew());
    const int setup_at_return = setup_count(mount);
    // Outlast the setup (site sync + delayed ":Sr" + ":Sd" + ":MS").
    CHECK_FALSE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 500ms));
    CHECK(mount.count(":MS") == 0);  // the aborted GOTO was never sent
    CHECK(setup_sent_after_return(mount, setup_at_return) == 0);
    CHECK(mount.count(":Sd") == 0);
    driver->set_connected(false);
}

TEST_CASE("ZWO async - a MoveAxis during GOTO setup owns the error slot (#575)",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    // A newer initiator (here MoveAxis) lands while the GOTO setup thread is
    // still writing the target; the superseded GOTO's later rejection is not
    // the jog's failure and must not make Slewing throw during the jog.
    mount.reject_goto("2");
    mount.delay_next(":Sr", std::chrono::milliseconds(150));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    std::chrono::microseconds elapsed{0};
    REQUIRE_NOTHROW(elapsed = timed([&] { driver->move_axis(0, 1.0); }));
    CHECK(elapsed < kInitiatorBudget);
    CHECK_FALSE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 500ms));
    // open-astro#720: the jog fences the pending GOTO, so its ":MS" never
    // lands on top of the jog.
    CHECK(mount.count(":MS") == 0);
    CHECK(jog_count(mount) == 1);
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    driver->set_connected(false);
}

// open-astro#720: every initiator that commands the mount fences a GOTO body
// that is still writing the target (revoke its claim, wait for the call in
// flight) before it sends its own command. The GOTO here would be accepted, so
// a ":MS" on the wire is the stale GOTO overriding the newer command.
TEST_CASE("ZWO async - Park during GOTO setup cancels the pending GOTO (#720)",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.delay_next(":Sr", std::chrono::milliseconds(150));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":Sr") > 0; }, 5s));
    std::chrono::microseconds elapsed{0};
    REQUIRE_NOTHROW(elapsed = timed([&] { driver->park(); }));
    const int setup_at_return = setup_count(mount);
    CHECK(elapsed < kInitiatorBudget);
    CHECK_FALSE(goto_sent_within_setup_window(mount));
    CHECK(mount.count(":MS") == 0);
    CHECK(mount.count(":hP") == 1);
    CHECK(setup_sent_after_return(mount, setup_at_return) == 0);
    CHECK(mount.count(":Sd") == 0);
    driver->set_connected(false);
}

TEST_CASE("ZWO async - FindHome during GOTO setup cancels the pending GOTO (#720)",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.delay_next(":Sr", std::chrono::milliseconds(150));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    std::chrono::microseconds elapsed{0};
    REQUIRE_NOTHROW(elapsed = timed([&] { driver->find_home(); }));
    CHECK(elapsed < kInitiatorBudget);
    CHECK_FALSE(goto_sent_within_setup_window(mount));
    CHECK(mount.count(":MS") == 0);
    CHECK(mount.count(":hC") == 1);
    driver->set_connected(false);
}

TEST_CASE("ZWO async - MoveAxis stop during GOTO setup cancels the pending GOTO (#720)",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.delay_next(":Sr", std::chrono::milliseconds(150));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    std::chrono::microseconds elapsed{0};
    REQUIRE_NOTHROW(elapsed = timed([&] { driver->move_axis(0, 0.0); }));
    CHECK(elapsed < kInitiatorBudget);
    CHECK_FALSE(goto_sent_within_setup_window(mount));
    CHECK(mount.count(":MS") == 0);
    CHECK(count_exact(mount, ":Q") == 1);
    driver->set_connected(false);
}

// open-astro#720: the cancelled GOTO never slewed, so it must not leave its
// 5 s Slewing force window behind or report the abandoned target as position.
TEST_CASE("ZWO async - a GOTO cancelled during setup leaves no slew bookkeeping (#720)",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.delay_next(":Sr", std::chrono::milliseconds(150));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    CHECK_FALSE(goto_sent_within_setup_window(mount));
    // Still inside the GOTO's force window, but nothing is moving.
    rig.await_poll_resumed();
    CHECK(read_slewing(*driver) == SlewingRead::False);
    rig.tick(std::chrono::milliseconds(5500));  // past the force window
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(std::fabs(driver->get_right_ascension() - 12.0) < 1e-6);
    CHECK(std::fabs(driver->get_declination() - 45.0) < 1e-6);
    driver->set_connected(false);
}

// open-astro#720: the ":Sr" the canceller waits for comes back rejected, so the
// cancelled GOTO leaves through its outer catch; that exit abandons it too.
TEST_CASE("ZWO async - a cancelled GOTO whose setup then fails leaves no slew bookkeeping (#720)",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.delay_next(":Sr", std::chrono::milliseconds(150));
    mount.override_reply(":Sr", "0");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    // Cancel while the ":Sr" is in flight, not at an earlier checkpoint.
    REQUIRE(wait_until([&] { return mount.count(":Sr") > 0; }, 5s));
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    CHECK_FALSE(goto_sent_within_setup_window(mount));
    rig.await_poll_resumed();
    CHECK(read_slewing(*driver) == SlewingRead::False);
    rig.tick(std::chrono::milliseconds(5500));  // past the force window
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(std::fabs(driver->get_right_ascension() - 12.0) < 1e-6);
    CHECK(std::fabs(driver->get_declination() - 45.0) < 1e-6);
    driver->set_connected(false);
}

TEST_CASE("ZWO async - Disconnect during GOTO setup cancels the pending GOTO (#720)",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.delay_next(":Sr", std::chrono::milliseconds(150));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":Sr") > 0; }, 5s));
    std::chrono::microseconds elapsed{0};
    REQUIRE_NOTHROW(elapsed = timed([&] { driver->set_connected(false); }));
    const int setup_at_return = setup_count(mount);
    CHECK(elapsed < kInitiatorBudget);
    CHECK_FALSE(goto_sent_within_setup_window(mount));
    CHECK(mount.count(":MS") == 0);
    CHECK(setup_sent_after_return(mount, setup_at_return) == 0);
    CHECK(mount.count(":Sd") == 0);
}

// open-astro#720: the cancel lands while the site/time sync's ":SMTI" is in
// flight, so the GOTO must stop there: no target write follows the sync,
// before or after Connected=false returns.
TEST_CASE("ZWO async - Disconnect during the GOTO's site/time sync sends no target (#720)",
          "[zwo][telescope][async][slewfailure]") {
    alpacacore::test::HostClockTrustGuard trusted(true);  // the connect and the GOTO write the host clock (#2419)
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.delay_next(":SMTI", std::chrono::milliseconds(150));
    const int smti_before = mount.count(":SMTI");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":SMTI") > smti_before; }, 5s));
    std::chrono::microseconds elapsed{0};
    REQUIRE_NOTHROW(elapsed = timed([&] { driver->set_connected(false); }));
    const int setup_at_return = setup_count(mount);
    CHECK(elapsed < kInitiatorBudget);
    CHECK(setup_sent_after_return(mount, setup_at_return) == 0);
    CHECK(mount.count(":Sr") == 0);
    CHECK(mount.count(":Sd") == 0);
    CHECK(mount.count(":MS") == 0);
}

TEST_CASE("ZWO async - position reports mount feedback after GOTO", "[zwo][telescope][async][position]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    // The mount lands 5 arcmin short in Dec, inside the 600 arcsec landing check (#2408): the driver reports where
    // the mount is, not the target it was given.
    mount.set_land_short_by(300.0);
    CHECK(std::abs(driver->get_right_ascension() - 12.0) < 1e-6);
    CHECK(std::abs(driver->get_declination() - 45.0) < 1e-6);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(6.0, 22.0));
    REQUIRE(wait_until([&] { return mount.count(":MS") == 1; }, 5s));
    REQUIRE(rig.goto_setup_ended());
    rig.await_poll_resumed();
    rig.tick(std::chrono::milliseconds(5500));
    REQUIRE_FALSE(driver->get_slewing());

    CHECK(std::abs(driver->get_right_ascension() - 6.0) < 1e-6);
    CHECK(std::abs(driver->get_declination() - (22.0 - 300.0 / 3600.0)) < 1e-6);
    driver->set_connected(false);
}

TEST_CASE("ZWO blocking slew - position reports mount feedback after GOTO", "[zwo][telescope][position]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    auto& clock = rig.clock;
    rig.connect();

    mount.set_land_short_by(300.0);  // inside the 600 arcsec landing check (#2408)
    auto slew = std::async(std::launch::async, [&] { driver->slew_to_coordinates(4.0, -12.0); });
    const bool sent = wait_until([&] { return mount.count(":MS") == 1; }, 5s);
    CHECK(sent);
    CHECK(rig.goto_setup_ended());
    try {
        rig.await_poll_resumed();
    } catch (...) {
        driver->set_connected(false);
        static_cast<void>(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        clock.advance(std::chrono::seconds(1));
        throw;
    }
    bool settled = true;
    for (int step = 0; step < 2 && slew.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready; ++step) {
        // The telemetry worker and synchronous slew each park on the fake clock.
        if (!clock.wait_for_waiters(2, std::chrono::seconds(5))) {
            if (slew.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) break;
            settled = false;
            break;
        }
        clock.advance(step == 0 ? std::chrono::milliseconds(5500) : std::chrono::milliseconds(250));
        if (!clock.wait_for_woken_settled(std::chrono::seconds(5))) {
            settled = false;
            break;
        }
    }
    const bool completed = slew.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    if (!completed) {
        driver->set_connected(false);
        static_cast<void>(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        clock.advance(std::chrono::seconds(1));  // Release the synchronous sleep before joining on failure.
    }
    CHECK(settled);
    CHECK(completed);
    REQUIRE_NOTHROW(slew.get());

    CHECK(std::abs(driver->get_right_ascension() - 4.0) < 1e-6);
    CHECK(std::abs(driver->get_declination() - (-12.0 - 300.0 / 3600.0)) < 1e-6);
    driver->set_connected(false);
}

TEST_CASE("ZWO async - redundant Connected=true preserves a stored slew failure",
          "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.override_reply(":Sr", "0");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 5s));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);

    // Platform 7 may resend Connected=true while already connected. That is
    // only a refresh, not a successful motion recovery.
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(read_slewing(*driver) == SlewingRead::Threw);

    // A full successful reconnect is a valid recovery and clears the old error.
    mount.override_reply(":Sr", "", 0);
    driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    const SlewingRead after_reconnect = read_slewing(*driver);
    CHECK((after_reconnect == SlewingRead::True || after_reconnect == SlewingRead::False));
    driver->set_connected(false);
}

// PIN (#2093): a PulseGuide moves the Sync ownership epoch but is not a motion recovery: a stored GOTO failure stays.
// Falsified by: zwo_telescope_driver.cpp pulse_guide() calling clear_last_slew_error_locked() in its queue section
// instead of the plain ++slew_error_epoch_, which clears the stored failure.
TEST_CASE("ZWO async - a PulseGuide keeps a stored slew failure (#2093)", "[zwo][telescope][async][slewfailure]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.override_reply(":Sr", "0");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return read_slewing(*driver) == SlewingRead::Threw; }, 5s));
    REQUIRE_NOTHROW(driver->pulse_guide(0, 250));
    REQUIRE(mount.wait_for_count(":Mg", 1, std::chrono::seconds(5)));  // the pulse was accepted and sent
    CHECK(read_slewing(*driver) == SlewingRead::Threw);
    driver->set_connected(false);
}

// Operation slot, GOTO family: a new GOTO replaces the previous body without waiting for it. The previous body sits
// in a mount transaction that has not been answered; the HTTP thread must not wait for that answer.
// Falsified by: zwo_telescope_driver.cpp slew_to_target_async() calling goto_slot_.cancel_all_and_join() before
// goto_slot_.start(), so the second call returns only after the held ":Sr" is answered or times out.
TEST_CASE("ZWO async - a second GOTO returns while the first body is blocked in a mount transaction",
          "[zwo][telescope][async][operation-slot]") {
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.hold_reply(":Sr");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(mount.wait_until_held(std::chrono::seconds(5)));

    auto second = std::async(std::launch::async, [&] { driver->slew_to_coordinates_async(6.5, 30.0); });
    // Real-time bound on a thread handoff, not a driver timer: a join before the start waits for the 5 s link timeout.
    const bool returned = second.wait_for(std::chrono::milliseconds(2500)) == std::future_status::ready;
    mount.release();  // before any REQUIRE can unwind, so the future's destructor never waits on the held reply
    second.wait();
    CHECK(returned);

    // The replaced body ends without sending a target or recording a failure; only the second GOTO reaches ":MS".
    REQUIRE(mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
    CHECK(wait_until([&] { return read_slewing(*driver) == SlewingRead::True; }, 5s));
    CHECK(mount.count(":MS") == 1);
    CHECK(read_slewing(*driver) != SlewingRead::Threw);
    driver->set_connected(false);
}

// Decision "disconnect sends no :Q#": Connected=false leaves an accepted GOTO running on the mount. A PIN: it passes
// on the thread-based code and must keep passing on the slot-based teardown.
// Falsified by: the disconnect teardown calling protocol_.abort_motion() (a ":Q" on Connected=false).
TEST_CASE("ZWO async - Disconnect during a slew sends no stop and leaves the mount slewing (PIN)",
          "[zwo][telescope][async][operation-slot]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
    REQUIRE(mount.slewing());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(count_exact(mount, ":Q") == 0);
    CHECK(mount.slewing());
}

// open-astro#720 through the send gate: Park or a jog that lands while the GOTO body waits for the mount's ":Sr" reply
// waits for that one exchange, then sends its own command, and nothing the old body would send follows it. A PIN: the
// join on the thread-based code gives the same order and the gate must keep it.
// Falsified by: zwo_telescope_driver.cpp send_goto_locked(): dropping both ownership terms of the gate (goto_claim_ ==
// claim and ctx.stop_reason() == StopReason::None, leaving connected_), so the fenced body still sends ":Sd" and
// ":MS". Either term alone refuses ":Sd": the fence zeroes the claim and also cancels the slot.
TEST_CASE("ZWO async - Park or a jog during a held GOTO target write waits one exchange and sends after it (PIN)",
          "[zwo][telescope][async][operation-slot]") {
    const bool park = GENERATE(true, false);
    CAPTURE(park);
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    const auto is_fence = [&](const std::string& command) {
        return park ? command == ":hP" : (command.starts_with(":Me") || command.starts_with(":Mw"));
    };
    const auto fence_sent = [&] {
        const auto all = mount.commands();
        return std::any_of(all.begin(), all.end(), is_fence);
    };

    mount.hold_reply(":Sr");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(mount.wait_until_held(std::chrono::seconds(5)));
    auto fence = std::async(std::launch::async, [&] {
        if (park) {
            driver->park();
        } else {
            driver->move_axis(0, 1.0);
        }
    });
    const bool fenced = rig.fence_waits();
    // The fencing command queues behind the exchange in flight and never reaches the mount before it ends.
    const bool sent_while_held = wait_until(fence_sent, 200ms);
    mount.release();  // before any REQUIRE can unwind, so the future's destructor never waits on the held reply
    const bool returned = fence.wait_for(kInitiatorBudget) == std::future_status::ready;
    fence.wait();
    CHECK(fenced);
    CHECK_FALSE(sent_while_held);
    CHECK(returned);
    const int setup_at_return = setup_count(mount);
    CHECK(setup_sent_after_return(mount, setup_at_return) == 0);

    const auto all = mount.commands();
    const auto fence_at = std::find_if(all.begin(), all.end(), is_fence);
    REQUIRE(fence_at != all.end());
    const auto sr_at =
        std::find_if(all.begin(), all.end(), [](const std::string& command) { return command.starts_with(":Sr"); });
    CHECK(sr_at < fence_at);
    CHECK(mount.count(":Sd") == 0);
    CHECK(mount.count(":MS") == 0);
    if (!park) REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    driver->set_connected(false);
}

namespace {

std::thread refuse_thread(std::function<void()>) {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
}

}  // namespace

// open-astro#720, the drain: a GOTO call the send gate has counted (here ":Sr", stopped by the seam after the count
// and before the send) lands before the fencing command, which waits for it instead of overtaking it.
// Falsified by: zwo_telescope_driver.cpp fence_goto(): removing the goto_send_cv_ drain (the wait for
// goto_sends_in_flight_ == 0), so ":hP" reaches the mount while the counted ":Sr" is still unsent.
TEST_CASE("ZWO async - a fence waits for the GOTO call the send gate has counted",
          "[zwo][telescope][async][operation-slot]") {
    Latch latch;
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    alpacacore::vendor::zwo::seams_for_testing(*driver).goto_send.set([&](std::string_view label) {
        if (label == ":Sr") latch.block();
    });
    rig.connect();

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(latch.wait_entered());
    auto park = std::async(std::launch::async, [&] { driver->park(); });
    const bool fenced = rig.fence_waits();
    const bool sent_while_counted = mount.wait_for_count(":hP", 1, std::chrono::milliseconds(200));
    latch.release();  // before any REQUIRE can unwind, so the future's destructor never waits on the latch
    const bool returned = park.wait_for(kInitiatorBudget) == std::future_status::ready;
    park.wait();
    CHECK(fenced);
    CHECK_FALSE(sent_while_counted);
    CHECK(returned);

    const auto all = mount.commands();
    const auto sr_at = std::find_if(all.begin(), all.end(), [](const std::string& c) { return c.starts_with(":Sr"); });
    const auto park_at = std::find(all.begin(), all.end(), std::string(":hP"));
    REQUIRE(sr_at != all.end());
    REQUIRE(park_at != all.end());
    CHECK(sr_at < park_at);
    CHECK(mount.count(":Sd") == 0);
    CHECK(mount.count(":MS") == 0);
    driver->set_connected(false);
}

// open-astro#2073: Park, FindHome, MoveAxis and AbortSlew fence the GOTO, then send their own command. A SlewAsync in
// that gap must wait for the command: it claims either before the fence (and is fenced) or after the command is on
// the wire, so it never returns while the initiator is held. The initiator seam holds the initiator between its fence
// and its command; a SlewAsync that returns within 200 ms real time meanwhile claimed in the gap (a bounded negative
// check, as sent_while_held above). The ":MS" seam waits for the initiator's command, so on the old code that GOTO
// went out after a command whose call it had already returned before.
// Falsified by: zwo_telescope_driver.cpp park() (and find_home(), move_axis(), abort_slew()): removing the
// initiator_mutex_ lock taken before fence_goto(), so the SlewAsync claims and returns while the initiator is held.
TEST_CASE("ZWO async - a SlewAsync during a fencing initiator's fence-to-command gap waits for the command (#2073)",
          "[zwo][telescope][async][operation-slot]") {
    const auto initiator_and_command = GENERATE(
        std::pair<std::string, std::string>{"Park", ":hP"}, std::pair<std::string, std::string>{"FindHome", ":hC"},
        std::pair<std::string, std::string>{"MoveAxis", ":Me"}, std::pair<std::string, std::string>{"AbortSlew", ":Q"});
    const std::string& label = initiator_and_command.first;
    const std::string& command = initiator_and_command.second;
    CAPTURE(label);
    Latch latch;
    Latch checked;  // open from the start: it only tells that the SlewAsync passed its Tracking check, which Park ends
    checked.release();
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    // ":Q" exactly: a prefix would also count ":Qe" / ":Qw".
    const auto sent = [&] { return label == "AbortSlew" ? count_exact(mount, ":Q") : mount.count(command); };
    alpacacore::vendor::zwo::seams_for_testing(*driver).initiator.set([&](std::string_view name) {
        if (name == label) latch.block();
        if (name == "SlewToTargetAsync") checked.block();  // the last step before the initiator lock
    });
    alpacacore::vendor::zwo::seams_for_testing(*driver).goto_send.set([&](std::string_view name) {
        if (name == ":MS") static_cast<void>(wait_until([&] { return sent() > 0; }, 2s));
    });
    rig.connect();

    auto initiator = std::async(std::launch::async, [&] {
        if (label == "Park") driver->park();
        if (label == "FindHome") driver->find_home();
        if (label == "MoveAxis") driver->move_axis(0, 1.0);
        if (label == "AbortSlew") driver->abort_slew();
    });
    REQUIRE(latch.wait_entered());
    auto slew = std::async(std::launch::async, [&] { driver->slew_to_coordinates_async(5.5, 20.0); });
    const bool slew_checked = checked.wait_entered();
    const bool slew_returned_while_held = slew.wait_for(std::chrono::milliseconds(200)) == std::future_status::ready;
    latch.release();  // before any REQUIRE can unwind, so the futures' destructors never wait on the latch
    initiator.wait();
    slew.wait();
    REQUIRE_NOTHROW(initiator.get());
    REQUIRE_NOTHROW(slew.get());
    CHECK(slew_checked);
    CHECK_FALSE(slew_returned_while_held);
    CHECK(sent() == 1);
    driver->set_connected(false);
}

// open-astro#2073: an AbortSlew that arrives while a Park holds the initiator lock waits for Park's status read and
// ":hP", then returns within the budget; its ":Q" follows ":hP", so the mount stops instead of parking after the abort.
// Falsified by: zwo_telescope_driver.cpp abort_slew(): removing the initiator_mutex_ lock taken before fence_goto(),
// so ":Q" goes out while Park is held and the mount parks after the abort returned.
TEST_CASE("ZWO async - AbortSlew during a Park waits for ':hP', stops after it and returns in budget (#2073)",
          "[zwo][telescope][async][operation-slot]") {
    Latch latch;
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    alpacacore::vendor::zwo::seams_for_testing(*driver).initiator.set([&](std::string_view name) {
        if (name == "Park") latch.block();
    });
    rig.connect();

    auto park = std::async(std::launch::async, [&] { driver->park(); });
    REQUIRE(latch.wait_entered());
    auto abort = std::async(std::launch::async, [&] { driver->abort_slew(); });
    const bool abort_returned_while_held = abort.wait_for(std::chrono::milliseconds(200)) == std::future_status::ready;
    latch.release();  // before any REQUIRE can unwind, so the futures' destructors never wait on the latch
    const bool abort_in_budget = abort.wait_for(kInitiatorBudget) == std::future_status::ready;
    park.wait();
    abort.wait();
    REQUIRE_NOTHROW(park.get());
    REQUIRE_NOTHROW(abort.get());
    CHECK_FALSE(abort_returned_while_held);
    CHECK(abort_in_budget);

    const auto all = mount.commands();
    const auto park_at = std::find(all.begin(), all.end(), std::string(":hP"));
    const auto stop_at = std::find(all.begin(), all.end(), std::string(":Q"));
    REQUIRE(park_at != all.end());
    REQUIRE(stop_at != all.end());
    CHECK(park_at < stop_at);
    driver->set_connected(false);
}

// open-astro#2073: Connected=false never takes the initiator lock, so it returns while a Park holds it between its
// fence and ":hP"; the Park then completes or fails, and no GOTO is sent.
// Falsified by: zwo_telescope_driver.cpp set_connected(): taking initiator_mutex_ before the teardown, so the
// disconnect waits for the held Park.
TEST_CASE("ZWO async - Connected=false returns while a Park holds the initiator lock (#2073)",
          "[zwo][telescope][async][operation-slot]") {
    Latch latch;
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    alpacacore::vendor::zwo::seams_for_testing(*driver).initiator.set([&](std::string_view name) {
        if (name == "Park") latch.block();
    });
    rig.connect();

    auto park = std::async(std::launch::async, [&] {
        try {
            driver->park();
        } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): the link closed under it
            // The link closed under it: NotConnected or a failed send, both fine here.
        }
    });
    REQUIRE(latch.wait_entered());
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
    const bool disconnected_while_held = disconnect.wait_for(kInitiatorBudget) == std::future_status::ready;
    latch.release();  // before any REQUIRE can unwind, so the futures' destructors never wait on the latch
    park.wait();
    disconnect.wait();
    CHECK(disconnected_while_held);
    CHECK_FALSE(driver->get_connected());
    CHECK(mount.count(":MS") == 0);
}

// open-astro#2073, already safe (a regression guard): Unpark fences too, but a SlewAsync in its fence-to-command gap
// is refused as parked, because the mount is still parked until Unpark's own post-command block.
// Falsified by: zwo_telescope_driver.cpp ensure_not_parked(): returning before the parked checks, so the SlewAsync
// claims while Unpark is held and its ":MS" is sent.
TEST_CASE("ZWO async - a SlewAsync during Unpark's fence-to-command gap is refused as parked (#2073)",
          "[zwo][telescope][async][operation-slot]") {
    Latch latch;
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    alpacacore::vendor::zwo::seams_for_testing(*driver).initiator.set([&](std::string_view name) {
        if (name == "Unpark") latch.block();
    });
    mount.set_park_state(2);
    rig.connect();
    rig.tick();
    REQUIRE(driver->get_at_park());

    auto unpark = std::async(std::launch::async, [&] { driver->unpark(); });
    REQUIRE(latch.wait_entered());
    auto slew = std::async(std::launch::async, [&] { driver->slew_to_coordinates_async(5.5, 20.0); });
    slew.wait();
    latch.release();  // before any REQUIRE can unwind, so the futures' destructors never wait on the latch
    unpark.wait();
    REQUIRE_NOTHROW(unpark.get());
    try {
        slew.get();
        FAIL("a SlewAsync while parked must be refused");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidWhileParked);
    }
    CHECK_FALSE(goto_sent_within_setup_window(mount));
    driver->set_connected(false);
}

// open-astro#2096: a PulseGuide that decided to start the pulse drain and has not started it yet (A, held on the seam)
// must not start a drain over a newer one. A reset (AbortSlew) and a second PulseGuide (B, 6000 ms) land in that gap:
// B's drain sends its first step, and A's late start would supersede it, so B's second step would never be sent.
// Falsified by: zwo_telescope_driver.cpp pulse_guide(): removing the pulse_start_mutex_ lock held across the drain
// decision and pulse_slot_[axis].start() (B's second step is lost); or end_pulses(): removing its
// pulse_start_mutex_ lock (the reset returns while A is held).
TEST_CASE("ZWO async - a stale pulse drain start never cuts a newer accepted pulse (#2096)",
          "[zwo][telescope][async][operation-slot]") {
    Latch latch;
    std::atomic<bool> armed{true};
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    alpacacore::vendor::zwo::seams_for_testing(*driver).initiator.set([&](std::string_view name) {
        if (name == "PulseGuide" && armed.exchange(false)) latch.block();  // the first PulseGuide only
    });
    rig.connect();

    auto a = std::async(std::launch::async, [&] { driver->pulse_guide(0, 500); });
    REQUIRE(latch.wait_entered());  // A decided to start the drain and has not started it
    auto reset = std::async(std::launch::async, [&] { driver->abort_slew(); });
    // An AbortSlew takes about 240 ms here (its ":Q"); kInitiatorBudget stays under the latch's 20 s self-release.
    const bool reset_while_held = reset.wait_for(kInitiatorBudget) == std::future_status::ready;
    if (!reset_while_held) latch.release();  // the reset waits for A's start: let A start, then the reset runs
    reset.wait();
    auto b = std::async(std::launch::async, [&] { driver->pulse_guide(1, 6000); });  // B: two 3000 ms steps
    const bool b_first_step = mount.wait_for_count(":Mgs", 1, std::chrono::seconds(5));
    b.wait();
    latch.release();  // A's start, if it was still held
    a.wait();
    REQUIRE_NOTHROW(reset.get());
    REQUIRE_NOTHROW(b.get());
    REQUIRE_NOTHROW(a.get());
    // The poll loop, the AbortSlew stop check (#2966) and B's drain in its step wait; a superseded drain no longer
    // waits.
    const bool b_drain_waits = b_first_step && rig.clock.wait_for_waiters(3, std::chrono::seconds(2));
    if (b_drain_waits) rig.tick(std::chrono::milliseconds(3000));  // B's first step ends

    CHECK_FALSE(reset_while_held);
    CHECK(b_first_step);
    CHECK(b_drain_waits);
    CHECK(mount.wait_for_count(":Mgs", 2, std::chrono::seconds(2)));  // B's second step reached the mount
    const auto all = mount.commands();
    const auto stop_at = std::find(all.begin(), all.end(), std::string(":Q"));
    REQUIRE(stop_at != all.end());
    CHECK(std::find_if(stop_at, all.end(), [](const std::string& c) { return c.rfind(":Mgn", 0) == 0; }) == all.end());
    driver->set_connected(false);
}

// open-astro#2096, disconnect sibling: a PulseGuide (A) held between its drain decision and its start must not start a
// drain over one that a reconnect and a newer PulseGuide (B, 6000 ms) started in that gap. The disconnect teardown's
// stop_pulse_drain() waits for A's start, so A's drain is the one the teardown joins.
// Falsified by: zwo_telescope_driver.cpp stop_pulse_drain(): removing its pulse_start_mutex_ lock (the reconnect
// completes while A is held, and A's late start cuts B's second step).
TEST_CASE("ZWO async - a stale pulse drain start never cuts a pulse after a reconnect (#2096)",
          "[zwo][telescope][async][operation-slot]") {
    Latch latch;
    std::atomic<bool> armed{true};
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    alpacacore::vendor::zwo::seams_for_testing(*driver).initiator.set([&](std::string_view name) {
        if (name == "PulseGuide" && armed.exchange(false)) latch.block();  // the first PulseGuide only
    });
    rig.connect();

    auto a = std::async(std::launch::async, [&] { driver->pulse_guide(0, 500); });
    REQUIRE(latch.wait_entered());  // A decided to start the drain and has not started it
    auto cycle = std::async(std::launch::async, [&] {
        return alpacacore::test::settle_connected(*driver, false, std::chrono::seconds(5)) &&
               alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(5));
    });
    // Stays under the latch's 20 s self-release.
    const bool cycled_while_held = cycle.wait_for(std::chrono::milliseconds(1500)) == std::future_status::ready;
    if (!cycled_while_held) latch.release();  // the teardown waits for A's start: let A start, then it runs
    REQUIRE(cycle.get());
    auto b = std::async(std::launch::async, [&] { driver->pulse_guide(1, 6000); });  // B: two 3000 ms steps
    const bool b_first_step = mount.wait_for_count(":Mgs", 1, std::chrono::seconds(5));
    b.wait();
    latch.release();  // A's start, if it was still held
    a.wait();
    REQUIRE_NOTHROW(b.get());
    const bool b_drain_waits = b_first_step && rig.clock.wait_for_waiters(2, std::chrono::seconds(2));
    if (b_drain_waits) rig.tick(std::chrono::milliseconds(3000));  // B's first step ends

    CHECK_FALSE(cycled_while_held);
    CHECK(b_first_step);
    CHECK(b_drain_waits);
    CHECK(mount.wait_for_count(":Mgs", 2, std::chrono::seconds(2)));  // B's second step reached the mount
    driver->set_connected(false);
}

// open-astro#2095: a redundant Connected=true that lands after a new PulseGuide decided to start its drain, and before
// that drain took its task, keeps no pulse window: the queued pulse is dropped and nothing runs, so IsPulseGuiding must
// not cover the rest of an earlier pulse that AbortSlew cancelled.
// Falsified by: zwo_telescope_driver.cpp pulse_guide(): removing "if (start_drain) pulse_task_end_ = now;", so the kept
// window is armed from the cancelled pulse's end and IsPulseGuiding stays true with no pulse running.
TEST_CASE("ZWO async - a redundant connect before a new drain runs keeps no stale pulse window (#2095)",
          "[zwo][telescope][async][operation-slot]") {
    Latch latch;
    std::atomic<bool> armed{false};
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    alpacacore::vendor::zwo::seams_for_testing(*driver).initiator.set([&](std::string_view name) {
        if (name == "PulseGuide" && armed.exchange(false)) latch.block();
    });
    rig.connect();

    driver->pulse_guide(0, 6000);  // A: runs its first 3000 ms step
    REQUIRE(mount.wait_for_count(":Mgn", 1, std::chrono::seconds(2)));
    driver->abort_slew();  // cancels A
    armed = true;
    auto b = std::async(std::launch::async, [&] { driver->pulse_guide(1, 1000); });
    REQUIRE(latch.wait_entered());  // B decided to start a new drain and has not started it
    auto redundant = std::async(std::launch::async, [&] { driver->set_connected(true); });
    for (int i = 0; i < 100 && redundant.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready; ++i) {
        rig.tick(std::chrono::milliseconds(50));
    }
    REQUIRE(redundant.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    REQUIRE_NOTHROW(redundant.get());  // B's queued pulse is dropped
    latch.release();
    REQUIRE_NOTHROW(b.get());
    for (int i = 0; i < 4; ++i) rig.tick(std::chrono::milliseconds(250));  // 1 s
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(mount.count(":Mgs") == 0);  // nothing of B ran
    driver->set_connected(false);
}

// open-astro#2072: a guide pulse step checks its stop reason under mutex_ and then sends ":Mg" with no lock held. An
// AbortSlew, Park or FindHome that cancels the pulse in that gap must not send its own command first: the reset waits
// for the step already past its check, so the initiator's command follows that ":Mg" and stops or supersedes it. The
// seam holds the step between its check and its send; a command that reaches the mount within 200 ms real time
// meanwhile overtook it (a bounded negative check, as sent_while_held above).
// Falsified by: zwo_telescope_driver.cpp end_pulses(): removing the wait for sends_in_flight == 0,
// so the initiator's command goes out while the counted ":Mg" is still unsent.
TEST_CASE("ZWO async - AbortSlew, Park or FindHome during a guide pulse send waits for its :Mg (#2072)",
          "[zwo][telescope][async][operation-slot]") {
    const auto initiator_and_command = GENERATE(std::pair<std::string, std::string>{"AbortSlew", ":Q"},
                                                std::pair<std::string, std::string>{"Park", ":hP"},
                                                std::pair<std::string, std::string>{"FindHome", ":hC"});
    const std::string& label = initiator_and_command.first;
    const std::string& command = initiator_and_command.second;
    CAPTURE(label);
    Latch latch;
    std::atomic<int> pulses_held{0};
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    // ":Q" exactly: a prefix would also count ":Qe" / ":Qw".
    const auto sent = [&] { return label == "AbortSlew" ? count_exact(mount, ":Q") : mount.count(command); };
    alpacacore::vendor::zwo::seams_for_testing(*driver).goto_send.set([&](std::string_view name) {
        if (name == ":Mg" && pulses_held.fetch_add(1) == 0) latch.block();
    });
    rig.connect();

    driver->pulse_guide(0, 3000);
    REQUIRE(latch.wait_entered());
    auto initiator = std::async(std::launch::async, [&] {
        if (label == "AbortSlew") driver->abort_slew();
        if (label == "Park") driver->park();
        if (label == "FindHome") driver->find_home();
    });
    const bool sent_while_counted = wait_until([&] { return sent() > 0; }, 200ms);
    latch.release();  // before any REQUIRE can unwind, so the future's destructor never waits on the latch
    const bool returned = initiator.wait_for(kInitiatorBudget) == std::future_status::ready;
    initiator.wait();
    REQUIRE_NOTHROW(initiator.get());
    CHECK_FALSE(sent_while_counted);
    CHECK(returned);
    // The fake records a command when it reads it off the socket; wait for the released ":Mg" before reading order.
    REQUIRE(mount.wait_for_count(":Mg", 1, std::chrono::seconds(2)));

    const auto all = mount.commands();
    const auto pulse_at =
        std::find_if(all.begin(), all.end(), [](const std::string& c) { return c.starts_with(":Mg"); });
    const auto command_at = std::find_if(all.begin(), all.end(), [&](const std::string& c) {
        return label == "AbortSlew" ? c == ":Q" : c.starts_with(command);
    });
    REQUIRE(pulse_at != all.end());
    REQUIRE(command_at != all.end());
    CHECK(pulse_at < command_at);
    CHECK(mount.count(":Mg") == 1);
    driver->set_connected(false);
}

// decision 0006 "Thread refusal": a second GOTO whose body the slot cannot start supersedes the first (held on ":Sr")
// and publishes the stopped state itself: Slewing false, and the poll it paused reads status again.
// Falsified by: zwo_telescope_driver.cpp slew_to_target_async(): removing the poll_pause_ release in the refused-start
// catch, so the poll stays paused and ":GU" never grows.
TEST_CASE("ZWO async - a refused GOTO start publishes the stopped state", "[zwo][telescope][async][operation-slot]") {
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    int spawns = 0;
    alpacacore::vendor::zwo::seams_for_testing(*driver).goto_spawn.set([&](std::function<void()> body) {
        return ++spawns == 1 ? std::thread(std::move(body)) : refuse_thread(std::move(body));
    });
    rig.connect();

    mount.hold_reply(":Sr");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(mount.wait_until_held(std::chrono::seconds(5)));
    bool refused = false;
    try {
        driver->slew_to_coordinates_async(6.5, 30.0);
    } catch (const alpacacore::AlpacaException& ex) {
        refused = ex.error_code() == alpacacore::AlpacaError::DriverException;
    }
    mount.release();
    CHECK(refused);

    const int status = mount.count(":GU");
    rig.tick();
    CHECK(mount.wait_for_count(":GU", status + 1, std::chrono::seconds(5)));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(mount.count(":MS") == 0);
    driver->set_connected(false);
}

// Round 4 finding 1 (b): a redundant Connected=true that lands while a GOTO's start is being refused leaves the
// GOTO's claim alone, so the refusal still publishes the stopped state.
// Falsified by: zwo_telescope_driver.cpp set_connected(): the connect reset (reset_session_state_for_connect) setting
// goto_claim_ = 0, so the refusal skips its publish and Slewing stays true.
TEST_CASE("ZWO async - a redundant Connected=true during a refused GOTO start keeps the stopped-state publish",
          "[zwo][telescope][async][operation-slot]") {
    Latch latch;
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    alpacacore::vendor::zwo::seams_for_testing(*driver).goto_spawn.set([&](std::function<void()> body) {
        latch.block();
        return refuse_thread(std::move(body));
    });
    rig.connect();

    auto slew = std::async(std::launch::async, [&] { driver->slew_to_coordinates_async(5.5, 20.0); });
    REQUIRE(latch.wait_entered());
    driver->set_connected(true);
    latch.release();
    bool refused = false;
    try {
        slew.get();
    } catch (const alpacacore::AlpacaException& ex) {
        refused = ex.error_code() == alpacacore::AlpacaError::DriverException;
    }
    CHECK(refused);

    const int status = mount.count(":GU");
    rig.tick();
    CHECK(mount.wait_for_count(":GU", status + 1, std::chrono::seconds(5)));
    CHECK(read_slewing(*driver) == SlewingRead::False);
    CHECK(mount.count(":Sr") == 0);
    driver->set_connected(false);
}

TEST_CASE("ZWO async - disconnect during a refused GOTO start reports NotConnected",
          "[zwo][telescope][async][operation-slot]") {
    Latch spawning;
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_spawn.set([&](std::function<void()> body) {
        spawning.block();
        return refuse_thread(std::move(body));
    });
    rig.connect();

    auto slew = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); });
    const bool spawn_held = spawning.wait_entered();
    auto disconnecting = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    const bool disconnected = wait_until([&] { return !rig.driver->get_connected(); }, 5s);
    spawning.release();
    disconnecting.get();
    REQUIRE(spawn_held);
    REQUIRE(disconnected);
    alpacacore::test::require_alpaca_error([&] { slew.get(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(rig.mount.count(":Sr") == 0);
    CHECK(rig.mount.count(":MS") == 0);
}

// A GOTO fenced before ":MS" leaves no paused poll behind: the fence releases the pause the slew set, because the
// fenced body no longer owns the driver state and writes none of it.
// Falsified by: zwo_telescope_driver.cpp fence_goto(): removing poll_pause_.store(false), so the poll never publishes
// the stopped frame and Slewing stays true.
TEST_CASE("ZWO async - AbortSlew during a held GOTO target write resumes the poll",
          "[zwo][telescope][async][operation-slot]") {
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.hold_reply(":Sr");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(mount.wait_until_held(std::chrono::seconds(5)));
    auto abort = std::async(std::launch::async, [&] { driver->abort_slew(); });
    const bool fenced = rig.fence_waits();
    mount.release();
    const bool returned = abort.wait_for(kInitiatorBudget) == std::future_status::ready;
    abort.wait();
    CHECK(fenced);
    CHECK(returned);

    // The AbortSlew stop check sends ":GU" too, and a poll that was not parked at a tick's advance samples only on a
    // later one: step the poll until it has published the stopped frame.
    bool stopped = false;
    for (int i = 0; i < 20 && !stopped; ++i) {
        rig.tick();
        stopped = read_slewing(*driver) == SlewingRead::False;
    }
    CHECK(stopped);
    CHECK(mount.count(":MS") == 0);
    driver->set_connected(false);
}

// A jog that fences a GOTO whose ":MS" is on the wire waits for that exchange; the mount answers e3 (busy), and no
// ":Q" follows the jog. A PIN: the thread-based code checked its cancel flag before the stop. Since #2408 an e3 sends
// no stop at all, fenced or not ("an e3 (busy) refusal is an error: no stop and the GOTO is not sent again").
// Falsified by: zwo_telescope_driver.cpp run_goto(): an e3 path that calls protocol.abort_motion() directly instead
// of through send(":Q", ...), so a ":Q" follows the jog.
TEST_CASE("ZWO async - a GOTO fenced while its :MS is answered e3 sends no stop (PIN)",
          "[zwo][telescope][async][operation-slot]") {
    Rig rig;
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.reject_goto("e3", 1);
    mount.delay_next(":MS", std::chrono::milliseconds(150));
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return mount.count(":MS") > 0; }, 5s));
    std::chrono::microseconds elapsed{0};
    REQUIRE_NOTHROW(elapsed = timed([&] { driver->move_axis(0, 1.0); }));
    CHECK(elapsed < kInitiatorBudget);
    CHECK_FALSE(wait_until([&] { return mount.count(":Q") > 0; }, 500ms));
    CHECK(mount.count(":MS") == 1);
    CHECK(jog_count(mount) == 1);
    REQUIRE_NOTHROW(driver->move_axis(0, 0.0));
    driver->set_connected(false);
}

// Blocker 3: a Connected=false while the previous teardown still runs reaps it before it starts the next one, so two
// teardowns never run at once, and a repeated Connected=false never throws.
// Falsified by: zwo_telescope_driver.cpp set_connected(): starting the teardown without
// teardown_slot_.cancel_all_and_join() first, so a second teardown starts while the first still runs.
TEST_CASE("ZWO async - a repeated Connected=false waits for the running teardown and never throws",
          "[zwo][telescope][async][operation-slot]") {
    Latch latch;
    std::atomic<int> spawns{0};
    Rig rig;
    auto& driver = rig.driver;
    alpacacore::vendor::zwo::seams_for_testing(*driver).teardown_spawn.set([&](std::function<void()> body) {
        const int n = ++spawns;
        return std::thread([&latch, n, body = std::move(body)] {
            if (n == 1) latch.block();
            body();
        });
    });
    rig.connect();

    REQUIRE_NOTHROW(driver->set_connected(false));
    REQUIRE(latch.wait_entered());  // the first teardown is held before its body
    auto second = std::async(std::launch::async, [&] { driver->set_connected(false); });
    const bool returned_while_running = second.wait_for(std::chrono::milliseconds(200)) == std::future_status::ready;
    const int spawns_while_running = spawns.load();
    latch.release();  // before any REQUIRE can unwind, so the future's destructor never waits on the latch
    REQUIRE_NOTHROW(second.get());
    CHECK_FALSE(returned_while_running);
    CHECK(spawns_while_running == 1);
    CHECK(spawns.load() == 2);
    CHECK_FALSE(driver->get_connected());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_connected(false);
}

// Round 2 finding 4, on the slot design: AbortSlew fences the held GOTO and Connected=false fences and reaps it, in
// either order. Neither waits past one exchange, nothing the GOTO would send follows either call, and a reconnect
// finds the slots empty. It can pass by accident and never fails by accident; under ThreadSanitizer
// (sanitizers-tsan, [stress-guard]) it also checks the reapers.
// Falsified by: zwo_telescope_driver.cpp abort_slew(): reaping the GOTO slot itself (goto_slot_.cancel_all_and_join()
// after fence_goto(), a reaper outside transition_mutex_ that races disconnect's reap, failure 0011).
TEST_CASE("ZWO async - AbortSlew and Connected=false together during a held GOTO target write",
          "[zwo][telescope][async][operation-slot][stress-guard]") {
    const bool abort_first = GENERATE(true, false);
    CAPTURE(abort_first);
    Rig rig(5000);
    auto& mount = rig.mount;
    auto& driver = rig.driver;
    rig.connect();

    mount.hold_reply(":Sr");
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(mount.wait_until_held(std::chrono::seconds(5)));
    const std::function<void()> abort = [&] {
        try {
            driver->abort_slew();
        } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): NotConnected is fine
            // NotConnected once the disconnect won the race.
        }
    };
    const std::function<void()> disconnect = [&] { driver->set_connected(false); };
    auto first = std::async(std::launch::async, abort_first ? abort : disconnect);
    auto second = std::async(std::launch::async, abort_first ? disconnect : abort);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // real time: time for both calls to overlap
    // The disconnect ends the GOTO: with the reply released before it, the GOTO would go on.
    const bool disconnected = wait_until([&] { return !driver->get_connected(); }, 5s);
    mount.release();  // before any REQUIRE can unwind, so the futures' destructors never wait on the held reply
    const bool first_returned = first.wait_for(kInitiatorBudget) == std::future_status::ready;
    const bool second_returned = second.wait_for(kInitiatorBudget) == std::future_status::ready;
    first.wait();
    second.wait();
    CHECK(disconnected);
    CHECK(first_returned);
    CHECK(second_returned);
    const int setup_at_return = setup_count(mount);
    CHECK(setup_sent_after_return(mount, setup_at_return) == 0);
    CHECK(mount.count(":Sd") == 0);
    CHECK(mount.count(":MS") == 0);
    CHECK_FALSE(driver->get_connected());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_connected(false);
}

// The destructor with live bodies: a GOTO held on its time write (":SMTI") and the poll. The destructor disconnects
// (cancelling the held read), fences and reaps the GOTO, then reaps the teardown, the pulse drains and the poll,
// without waiting out the link timeout. A PulseGuide meanwhile is refused at once (#2263: no pulse during a slew), and
// never waits for the held GOTO. Under ThreadSanitizer ([stress-guard])
// it also checks that no body outlives the members it touches.
// #2256: the hold is on ":SMTI", not ":Sr". The GOTO body holds target_write_mutex_ from ":Sr" through ":MS", and
// PulseGuide queues under it (open-astro#2093), so a hold on ":Sr" blocked the pulse until ":Sr", ":Sd" and ":MS" had
// each timed out silently (3 x 5 s, an empty reply counts as accepted). The destructor then ran after the GOTO was
// over, and ":Sd"/":MS" reached the count only when the fake read them after release().
// Falsified by: zwo_telescope_driver.cpp set_connected(): Connected=false without protocol_.cancel_pending_io(), so
// the fence waits for the held ":SMTI" until the 5 s link timeout.
TEST_CASE("ZWO async - the destructor reaps a held GOTO and the poll, and a PulseGuide meanwhile is refused at once",
          "[zwo][telescope][async][operation-slot][stress-guard]") {
    alpacacore::test::HostClockTrustGuard trusted(true);  // the GOTO holds on its host time write (#2419)
    Rig rig(5000);
    auto& mount = rig.mount;
    rig.connect();

    mount.hold_reply(":SMTI");
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(mount.wait_until_held(std::chrono::seconds(5)));
    // The pulse must be refused at once; a pulse that waits for the GOTO to finish runs the destructor after the GOTO
    // is over, and the test checks nothing (#2256).
    const auto pulse_took = timed([&] {
        alpacacore::test::require_alpaca_error([&] { rig.driver->pulse_guide(0, 3000); },
                                               alpacacore::AlpacaError::InvalidOperation);
    });
    CHECK(pulse_took < kInitiatorBudget);
    auto destroy = std::async(std::launch::async, [&] { rig.driver.reset(); });
    const bool destroyed = destroy.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
    mount.release();  // before any REQUIRE can unwind, so the future's destructor never waits on the held reply
    destroy.wait();
    CHECK(destroyed);
    CHECK(mount.count(":Sr") == 0);
    CHECK(mount.count(":Sd") == 0);
    CHECK(mount.count(":MS") == 0);
}

// ---- #2408 (#2396): motion fails closed on the ZWO AM mount ----------------------------------------------------

namespace {

// A GOTO the fake accepted and keeps running (hold_running), with the poll loop reading status again.
void start_held_goto(Rig& rig) {
    rig.mount.hold_running(true);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
    REQUIRE(wait_until([&] { return rig.mount.count(":MS") == 1; }, 5s));
    REQUIRE(rig.goto_setup_ended());
    rig.await_poll_resumed();
}

// Steps the poll loop through @p total in steps of at most 4 s, so every step keeps the telemetry fresh (a longer
// silence than util::kLinkStalenessBound loses the link).
void run_polls(Rig& rig, std::chrono::nanoseconds total, std::chrono::nanoseconds step = std::chrono::seconds(4)) {
    // A step also waits for a body the driver just started (a bound's stop check), so its rounds do not run out before
    // its first read (#3783, #3787). Not in Rig: a case that holds a reply steps past a body blocked off the clock.
    rig.clock.set_track_task_starts(true);
    REQUIRE(rig.clock.wait_for_quiescent(5s));  // a body started before this call
    for (auto left = total; left > std::chrono::nanoseconds::zero(); left -= step) rig.tick(std::min(step, left));
}

}  // namespace

TEST_CASE("ZWO goto-safety - an N/A reply to :MS is not acceptance: the mount is stopped and Slewing raises",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.override_reply(":MS", "N/A", 1);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
    REQUIRE(wait_until([&] { return count_exact(rig.mount, ":Q") == 1; }, 5s));
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*rig.driver, &message) == SlewingRead::Threw; }, 5s));
    CHECK(message.find("GOTO not confirmed") != std::string::npos);
    CHECK(rig.mount.count(":MS") == 1);  // never sent again
}

TEST_CASE("ZWO goto-safety - :MS with no reply is not acceptance: the mount is stopped and Slewing raises",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.go_silent(":MS", 1);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
    REQUIRE(wait_until([&] { return count_exact(rig.mount, ":Q") == 1; }, 5s));
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*rig.driver, &message) == SlewingRead::Threw; }, 5s));
    CHECK(message.find("GOTO not confirmed") != std::string::npos);
    CHECK(rig.mount.count(":MS") == 1);
}

TEST_CASE("ZWO goto-safety - a target write with no reply fails the GOTO before :MS",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const std::string silent = GENERATE(std::string(":Sr"), std::string(":Sd"));
    rig.mount.go_silent(silent, 1);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*rig.driver, &message) == SlewingRead::Threw; }, 5s));
    CHECK(message.find("did not confirm target") != std::string::npos);
    CHECK(rig.mount.count(":MS") == 0);
}

TEST_CASE("ZWO goto-safety - an e5 refusal is an error and the GOTO is not sent again",
          "[zwo][telescope][async][goto-safety]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig;
    rig.connect();
    const std::string refusal = "e5";
    rig.mount.reject_goto(refusal, 1);
    const int q_before = count_exact(rig.mount, ":Q");
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*rig.driver, &message) == SlewingRead::Threw; }, 5s));
    CHECK(message.find(refusal) != std::string::npos);
    CHECK(rig.mount.count(":MS") == 1);
    CHECK(count_exact(rig.mount, ":Q") == q_before);  // a refused GOTO started nothing to stop
}

TEST_CASE("ZWO goto-safety - an async GOTO still running at the slew bound is stopped and Slewing raises",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const bool tracking_off = GENERATE(false, true);  // #3921: Tracking=false does not end the GOTO's bound
    CAPTURE(tracking_off);
    start_held_goto(rig);
    if (tracking_off) REQUIRE_NOTHROW(rig.driver->set_tracking(false));
    run_polls(rig, std::chrono::minutes(14) + std::chrono::seconds(56));
    CHECK(count_exact(rig.mount, ":Q") == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    // The poll's own 250 ms step, so the stop is verified (two still reads 500 ms apart) inside its first round.
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return count_exact(rig.mount, ":Q") == 1; }, 5s));
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("did not end within 15 min") != std::string::npos);
}

// #2824: a Park gets the shared slew budget (util::park_time_budget(), 300 s) on the poll's motion bound, and the
// stop is verified (util::StopVerifier).
TEST_CASE("ZWO goto-safety - a Park still running at the 300 s slew budget is stopped and AtPark raises",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.hold_running(true);  // the park never settles
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(rig.mount.count(":hP") == 1);
    run_polls(rig, std::chrono::seconds(296));
    CHECK(count_exact(rig.mount, ":Q") == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return count_exact(rig.mount, ":Q") == 1; }, 5s));
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("Park did not end within 300 s; the driver stopped it") != std::string::npos);
    CHECK_THROWS_AS(rig.driver->get_at_park(), alpacacore::AlpacaException);
    CHECK(count_exact(rig.mount, ":Q") == 1);  // verified: no resend
}

// #2823: a FindHome gets the shared home-search bound (util::kMaxHomeSearchDuration, 300 s) on the poll's motion
// bound, and the stop is verified (util::StopVerifier).
TEST_CASE("ZWO goto-safety - a FindHome still running at the 300 s home-search bound is stopped and Slewing raises",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.hold_running(true);  // the home never settles
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(rig.mount.count(":hC") == 1);
    run_polls(rig, std::chrono::seconds(296));
    CHECK(count_exact(rig.mount, ":Q") == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return count_exact(rig.mount, ":Q") == 1; }, 5s));
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("FindHome did not end within 300 s; the driver stopped it") != std::string::npos);
    CHECK(count_exact(rig.mount, ":Q") == 1);  // verified: no resend
}

TEST_CASE("ZWO goto-safety - a failed home deadline stop is reported and retried on the next poll",
          "[zwo][telescope][async][goto-safety]") {
    std::atomic<int> failures{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view message) {
        if (message.starts_with("Could not stop the mount for a motion bound:")) ++failures;
    });
    Rig rig;
    rig.connect();
    rig.mount.hold_running(true);
    rig.driver->find_home();
    REQUIRE(rig.mount.wait_for_count(":hC", 1, 5s));
    run_polls(rig, 296s);
    {
        alpacacore::test::FailedZwoSend fail(":Q#");
        rig.tick(4s);
        CHECK(failures.load() == 1);
        CHECK(count_exact(rig.mount, ":Q") == 0);
        CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    }
    rig.tick();
    REQUIRE(wait_until([&] { return count_exact(rig.mount, ":Q") == 1; }, 5s));
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("FindHome did not end within 300 s") != std::string::npos);
}

TEST_CASE("ZWO goto-safety - a GOTO that comes to rest far from its target fails",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.set_land_short_by(3600.0);  // 1 degree short in Dec
    const bool tracking_off = GENERATE(false, true);  // #3921: Tracking=false does not end the GOTO's checks
    CAPTURE(tracking_off);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
    REQUIRE(wait_until([&] { return rig.mount.count(":MS") == 1; }, 5s));
    REQUIRE(rig.goto_setup_ended());
    rig.await_poll_resumed();
    if (tracking_off) REQUIRE_NOTHROW(rig.driver->set_tracking(false));
    rig.tick(std::chrono::milliseconds(5500));
    rig.tick();
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("3600 arcsec from the target") != std::string::npos);
    CHECK(count_exact(rig.mount, ":Q") == 0);  // at rest: nothing to stop
}

TEST_CASE("ZWO goto-safety - a MoveAxis that is not renewed is stopped after 60 s",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    run_polls(rig, std::chrono::seconds(40));
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));  // renewed: the 60 s runs from here
    run_polls(rig, std::chrono::seconds(56));
    CHECK(rig.mount.count(":Qe") == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    // The cap's verified stop reads once per 250 ms round (#2651), so its 60 s is crossed in the poll's own steps.
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return rig.mount.count(":Qe") == 1 && rig.mount.count(":Qw") == 1; }, 5s));
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 60 s, the longest allowed; the driver stopped it") != std::string::npos);
}

// #2642: a configured cap stops a MoveAxis at its own time, not at the 60 s default.
TEST_CASE("ZWO goto-safety - a configured 20 s cap stops a MoveAxis at 20 s, not 60 s",
          "[zwo][telescope][async][goto-safety][motion-limits]") {
    Rig rig;
    rig.connect();
    rig.driver->set_move_axis_time_limit(std::chrono::seconds(20));
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    run_polls(rig, std::chrono::seconds(16));
    CHECK(rig.mount.count(":Qe") == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return rig.mount.count(":Qe") == 1 && rig.mount.count(":Qw") == 1; }, 5s));
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 20 s, the longest allowed") != std::string::npos);
}

// #3409: a jog that starts while the other axis holds a saved Tracking state keeps none of its own, so that state must
// outlive the other axis's cap stop, which is the same handover as MoveAxis(axis, 0).
TEST_CASE("ZWO goto-safety - a MoveAxis cap stop on one axis leaves Tracking to be restored by the other axis",
          "[zwo][telescope][async][goto-safety][motion-limits]") {
    Rig rig;
    rig.connect();
    rig.driver->set_move_axis_time_limit(std::chrono::seconds(20));
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    rig.mount.set_tracking(false);  // as the jogs drop it on the mount
    run_polls(rig, std::chrono::seconds(10));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));  // renewed: only RA's 20 s runs out below
    run_polls(rig, std::chrono::seconds(12), std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return rig.mount.count(":Qe") == 1 && rig.mount.count(":Qw") == 1; }, 5s));
    CHECK(rig.mount.count(":Qn") == 0);  // Dec still jogs
    REQUIRE_FALSE(rig.mount.tracking());
    const int enables = rig.mount.count(":Te");
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));
    CHECK(rig.mount.count(":Te") == enables + 1);
    CHECK(rig.mount.tracking());
}

// #3409: the stop of a jog whose time limit cannot start hands the saved Tracking state over the same way.
TEST_CASE("ZWO goto-safety - a refused MoveAxis cap start on one axis leaves Tracking to be restored by the other axis",
          "[zwo][telescope][async][goto-safety][motion-limits]") {
    Rig rig;
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    rig.mount.set_tracking(false);              // as the jogs drop it on the mount
    rig.tick(std::chrono::milliseconds(2500));  // outlasts the 2 s tracking cache: the restore asks the mount
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver)
        .move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again), "no thread");
        });
    CHECK_THROWS(rig.driver->move_axis(0, 1.0));  // the renewal's cap cannot start: RA is stopped, Dec still jogs
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).move_axis_cap_spawn.set(rig.cap_spawn());
    const int enables = rig.mount.count(":Te");
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));
    CHECK(rig.mount.count(":Te") == enables + 1);
    CHECK(rig.mount.tracking());
}

// #2856: the cap's stop ends the MoveAxis in the lease book, so a later slew no route started gets the configured
// silence interval.
TEST_CASE("ZWO goto-safety - a MoveAxis cap stop ends that MoveAxis in the lease book",
          "[zwo][telescope][async][goto-safety][move-axis-lease]") {
    Rig rig;
    rig.connect();
    auto& book = rig.driver->move_axis_leases();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    book.note_move_axis("client-1", 0, 1.0, Clock::now(), book.generation());  // as the moveaxis route notes it
    run_polls(rig, std::chrono::seconds(56));
    CHECK(book.move_axis_running());
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return rig.mount.count(":Qe") == 1 && rig.mount.count(":Qw") == 1; }, 5s));
    REQUIRE(read_slewing(*rig.driver) == SlewingRead::Threw);  // the cap's verified stop was kept
    CHECK_FALSE(book.move_axis_running());
}

TEST_CASE("ZWO goto-safety - a Park or FindHome after a jog is not stopped by the MoveAxis dead-man",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const bool home = GENERATE(false, true);
    const int axis = GENERATE(0, 1);
    CAPTURE(home, axis);
    rig.mount.set_slew_duration(std::chrono::seconds(30));
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 1.0));  // left running: the client never sends MoveAxis(0, 0)
    if (home) {
        REQUIRE_NOTHROW(rig.driver->find_home());
    } else {
        REQUIRE_NOTHROW(rig.driver->park());
    }
    CHECK(rig.mount.count(axis == 0 ? ":Qe" : ":Qn") == 1);
    CHECK(rig.mount.count(axis == 0 ? ":Qw" : ":Qs") == 1);  // the command stopped the jog's axis before it started
    CHECK_FALSE(rig.mount.jogging());
    const int stops_before = count_exact(rig.mount, ":Q");
    run_polls(rig, std::chrono::seconds(64));             // past the jog's 60 s dead-man
    CHECK(count_exact(rig.mount, ":Q") == stops_before);  // nothing stopped the Park or the home search
    CHECK(rig.mount.count(axis == 0 ? ":Qe" : ":Qn") == 1);
    CHECK(rig.mount.count(axis == 0 ? ":Qw" : ":Qs") == 1);
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
    if (home) {
        CHECK(rig.driver->get_at_home());
    } else {
        CHECK(rig.driver->get_at_park());
    }
}

TEST_CASE("ZWO goto-safety - the MoveAxis dead-man sends :Q only when the other axis is idle",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const bool both = GENERATE(false, true);
    CAPTURE(both);
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    if (both) REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    run_polls(rig, std::chrono::seconds(40));
    if (both) REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));  // axis 1 renewed: only axis 0 reaches its bound
    const int q_before = count_exact(rig.mount, ":Q");
    run_polls(rig, std::chrono::seconds(16));
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));  // the cap at 60 s and its verified stop
    REQUIRE(wait_until([&] { return rig.mount.count(":Qe") == 1; }, 5s));
    if (both) {
        CHECK(count_exact(rig.mount, ":Q") == q_before);  // ":Q" would also stop the jog on axis 1
        CHECK(rig.mount.count(":Qn") == 0);
        CHECK(rig.mount.jogging());
    } else {
        CHECK(count_exact(rig.mount, ":Q") == q_before + 1);
    }
    rig.driver->abort_slew();
}

// #2651 (decision 0006 rules 3 and 6): a MoveAxis renewal claims its axis before ":Rv", so the cap of the move it
// renews sends no stop while the renewal is on the wire, even when the first move's 60 s passes then.
TEST_CASE("ZWO goto-safety - a renewal that lands as the cap fires is not stopped by the old cap",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    run_polls(rig, std::chrono::seconds(56));
    REQUIRE(rig.mount.count(":Qe") == 0);
    std::atomic<bool> fired{false};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view label) {
        if (label == ":Rv" && !fired.exchange(true)) rig.clock.advance(std::chrono::seconds(6));  // 62 s, mid-renewal
    });
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set(nullptr);
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    CHECK(rig.mount.count(":Qe") == 0);
    CHECK(count_exact(rig.mount, ":Q") == 0);
    CHECK(rig.mount.jogging());
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    rig.driver->abort_slew();
}

// #2651 (decision 0006 rules 3 and 6): a MoveAxis(axis, 0) takes the axis, so the cap whose 60 s passes right after
// it sends no stop of its own.
TEST_CASE("ZWO goto-safety - a MoveAxis(axis, 0) that lands as the cap fires gets no cap stop after it",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    const char* east_or_north = axis == 0 ? ":Qe" : ":Qn";
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 1.0));
    run_polls(rig, std::chrono::seconds(56));
    std::atomic<bool> fired{false};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name == "MoveAxis" && !fired.exchange(true)) rig.clock.advance(std::chrono::seconds(6));  // 62 s, mid-stop
    });
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 0.0));
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set(nullptr);
    const int directional_after_client = rig.mount.count(east_or_north);
    const int stops_after_client = count_exact(rig.mount, ":Q");
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    CHECK(rig.mount.count(east_or_north) == directional_after_client);  // the client's own, no cap stop behind it
    CHECK(count_exact(rig.mount, ":Q") == stops_after_client);
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

// #2651: the cap stop is verified, and a mount that keeps moving through it is stopped 3 times, then Slewing raises
// the kept error and nothing more goes out for this move.
TEST_CASE("ZWO goto-safety - a MoveAxis cap stop the mount ignores is sent 3 times and Slewing raises it",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    run_polls(rig, std::chrono::seconds(56));
    rig.mount.set_ignore_axis_stops(true);
    rig.mount.ignore_stops(10);  // the directional stops and ":Q" are acknowledged, and the jog runs on
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    CHECK(rig.mount.count(":Qe") == 3);
    CHECK(rig.mount.count(":Qw") == 3);
    CHECK(count_exact(rig.mount, ":Q") == 3);
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 60 s, the longest allowed; the stop failed: ") != std::string::npos);
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    run_polls(rig, std::chrono::seconds(10));
    CHECK(rig.mount.count(":Qe") == 3);  // no retry from the cap
    CHECK(count_exact(rig.mount, ":Q") == 3);
    rig.mount.set_ignore_axis_stops(false);
    rig.mount.ignore_stops(0);
    rig.driver->abort_slew();
}

// #3371: the time limit of a jog passes while a Disconnect has already ended the connection and has not reached the jog
// yet. The Disconnect owns the axis then: the cap sends no stop and keeps no outcome, and the Disconnect's own stop
// ends the jog (#4411).
TEST_CASE("ZWO goto-safety - a MoveAxis cap that fires during a Disconnect leaves the axis to it (#3371)",
          "[zwo][telescope][async][goto-safety]") {
    std::atomic<int> outcomes{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("the longest allowed") != std::string_view::npos)
                                               ++outcomes;
                                       });
    alpacacore::test::Latch disconnecting;
    Rig rig;
    std::future<void> disconnect;  // before the release, which must open the latch first
    const alpacacore::test::ReleaseLatchOnExit release{disconnecting};
    rig.connect();
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where == "disconnecting") disconnecting.block();
    });
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    run_polls(rig, std::chrono::seconds(56));
    REQUIRE(rig.caps.live() == 1);
    disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    REQUIRE(disconnecting.wait_entered());  // Connected reads false, and the jog and its cap run on
    REQUIRE_FALSE(rig.driver->get_connected());
    for (int i = 0; i < 80 && rig.caps.live() != 0; ++i) {
        rig.clock.advance(std::chrono::milliseconds(250));
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    REQUIRE(rig.caps.ended());
    CHECK(rig.mount.count(":Qe") == 0);
    CHECK(outcomes.load() == 0);
    CHECK(rig.mount.jogging());
    disconnecting.release();
    REQUIRE_NOTHROW(disconnect.get());
    CHECK(rig.mount.wait_for_count(":Qe", 1, std::chrono::seconds(5)));
    CHECK(alpacacore::test::wait_until([&] { return !rig.mount.jogging(); }));
}

// #2651: a cap the slot cannot start fails closed: the RA axis just started is stopped east and west (":Qe", ":Qw",
// then ":Q" with Dec idle) and the MoveAxis throws.
TEST_CASE("ZWO goto-safety - a MoveAxis whose cap cannot start stops the axis and throws",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver)
        .move_axis_cap_spawn.set([](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    std::string message;
    try {
        rig.driver->move_axis(0, 1.0);
        FAIL("Expected the MoveAxis to fail");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        message = ex.what();
    }
    CHECK(message.rfind("MoveAxis on axis 0: the cap could not start (", 0) == 0);
    CHECK(message.find("; the axis was stopped") != std::string::npos);
    CHECK(rig.mount.count(":Qe") == 1);
    CHECK(rig.mount.count(":Qw") == 1);
    CHECK_FALSE(rig.mount.jogging());
    run_polls(rig, std::chrono::seconds(1), std::chrono::milliseconds(250));  // a poll reads the stopped mount
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

// #2895: the Dec axis has the same cap refusal as the RA axis: its stops are ":Qn" and ":Qs".
TEST_CASE("ZWO goto-safety - a Dec MoveAxis whose cap cannot start stops north and south and throws",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver)
        .move_axis_cap_spawn.set([](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    std::string message;
    try {
        rig.driver->move_axis(1, -1.0);
        FAIL("Expected the MoveAxis to fail");
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(message.find("the cap could not start") != std::string::npos);
    CHECK(message.find("; the axis was stopped") != std::string::npos);
    CHECK(rig.mount.count(":Ms") == 1);  // a negative Dec rate jogs south
    CHECK(rig.mount.count(":Qn") == 1);
    CHECK(rig.mount.count(":Qs") == 1);
    CHECK_FALSE(rig.mount.jogging());
}

// #2895: a cap refusal whose stop cannot reach the mount says so in the error, and the axis is not marked stopped.
TEST_CASE("ZWO goto-safety - a MoveAxis whose cap cannot start on a dropped link names the failed stop",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver)
        .move_axis_cap_spawn.set([&](std::function<void()>) -> std::thread {
            REQUIRE(rig.mount.drop_link());
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    std::string message;
    try {
        rig.driver->move_axis(0, -1.0);
        FAIL("Expected the MoveAxis to fail");
    } catch (const alpacacore::AlpacaException& ex) {
        message = ex.what();
    }
    CHECK(rig.mount.count(":Mw") == 1);  // a negative RA rate jogs west
    CHECK(message.find("the cap could not start") != std::string::npos);
    CHECK(message.find("; the emergency stop failed: ") != std::string::npos);
}

// #2895: the 60 s dead-man stops a Dec jog with ":Qn" and ":Qs".
TEST_CASE("ZWO goto-safety - a Dec MoveAxis that is not renewed is stopped north and south after 60 s",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    run_polls(rig, std::chrono::seconds(56));
    CHECK(rig.mount.count(":Qn") == 0);
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return rig.mount.count(":Qn") == 1 && rig.mount.count(":Qs") == 1; }, 5s));
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("MoveAxis on axis 1 ran 60 s") != std::string::npos);
}

// #2651: a cap stop on one axis verifies while the other axis keeps jogging: the status is the mount's, so it reads
// stopped, and the position read is the stopped axis's own coordinate, on an equatorial and an alt-az mount.
TEST_CASE("ZWO goto-safety - a cap stop on one axis verifies while the other axis keeps jogging",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    const bool alt_az = GENERATE(false, true);
    CAPTURE(alt_az);
    rig.mount.set_alt_az(alt_az);
    rig.mount.set_second_axis_drift(0.05);  // 180 arcsec per read while axis 1 jogs
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    run_polls(rig, std::chrono::seconds(40));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));  // axis 1 renewed: only axis 0 reaches its cap
    const int q_before = count_exact(rig.mount, ":Q");
    run_polls(rig, std::chrono::seconds(16));
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    CHECK(rig.mount.count(":Qe") == 1);
    CHECK(rig.mount.count(":Qw") == 1);
    CHECK(count_exact(rig.mount, ":Q") == q_before);
    CHECK(rig.mount.jogging());
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("ran 60 s, the longest allowed; the driver stopped it") != std::string::npos);
    CHECK(message.find("still reports motion") == std::string::npos);
    rig.driver->abort_slew();
}

// #2651 (decision 0006 ZWO paragraph, #720): the cap's stop is one gated call (the ":Q" decision and the sends), and
// every claim waits for it once the claim is visible, so a MoveAxis on the other axis goes out after the cap's ":Q"
// when it comes in while the stop goes out or sits between its fence and its claim when the cap decides. A MoveAxis
// that has already claimed (its jog is pending, its flag not yet set) makes the cap send no ":Q" at all.
TEST_CASE("ZWO goto-safety - a MoveAxis on the other axis that lands as the cap stop goes out is not stopped by its :Q",
          "[zwo][telescope][async][goto-safety]") {
    enum class Landing : std::uint8_t { WhileSending, BetweenFenceAndClaim, AfterClaim };
    const Landing landing = GENERATE(Landing::WhileSending, Landing::BetweenFenceAndClaim, Landing::AfterClaim);
    CAPTURE(static_cast<int>(landing));
    Rig rig;
    std::atomic<bool> hold{false};
    std::atomic<bool> held{false};
    std::atomic<bool> cap_counted{false};
    // The MoveAxis is held at the named point until the cap has counted its call.
    const std::string hold_at = landing == Landing::BetweenFenceAndClaim ? "MoveAxis fenced" : "MoveAxis";
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name == hold_at && hold.exchange(false)) {
            held.store(true);
            static_cast<void>(wait_until([&] { return cap_counted.load(); }, 10s));
        }
    });
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view label) {
        if (label != ":Qe" || cap_counted.exchange(true)) return;  // the cap's first gated call only
        // Gated, a MoveAxis that claims later waits in its claim for this call, so no ":Mn" goes out and this wait
        // times out. Ungated, or waiting only in fence_goto(), its ":Mn" is on the wire before this call's ":Q".
        // Waiting for the claim instead would let the cap's stops race ":Rv" and ":Mn" for the exchange lock, and
        // usually win.
        static_cast<void>(wait_until([&] { return rig.mount.count(":Mn") > 0; }, 500ms));
    });
    rig.connect();
    REQUIRE_NOTHROW(
        rig.driver->move_axis(0, 1.0));  // axis 1 idle: the cap's call includes ":Q" unless a jog is pending
    run_polls(rig, std::chrono::seconds(56));
    REQUIRE(rig.mount.count(":Qe") == 0);
    const auto from = static_cast<std::ptrdiff_t>(rig.mount.commands().size());
    const bool held_jog = landing != Landing::WhileSending;
    hold.store(held_jog);
    std::jthread jog([&] {
        if (!held_jog) static_cast<void>(wait_until([&] { return cap_counted.load(); }, 10s));
        rig.driver->move_axis(1, 1.0);
    });
    if (held_jog) REQUIRE(wait_until([&] { return held.load(); }, 5s));
    run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));
    REQUIRE(wait_until([&] { return cap_counted.load() && rig.mount.count(":Mn") > 0; }, 5s));
    jog.join();
    const auto all = rig.mount.commands();
    const auto mn = std::find(all.begin() + from, all.end(), std::string(":Mn"));
    REQUIRE(mn != all.end());
    if (landing == Landing::AfterClaim) {
        CHECK(std::count(all.begin() + from, all.end(), std::string(":Q")) == 0);  // the jog is pending: no ":Q"
    } else {
        const auto q = std::find(all.begin() + from, all.end(), std::string(":Q"));
        REQUIRE(q != all.end());
        CHECK(q < mn);                                                             // the cap's ":Q" before axis 1's jog
        CHECK(std::count(all.begin() + from, all.end(), std::string(":Q")) == 1);  // and none after it
    }
    CHECK(rig.mount.jogging());  // axis 1 still jogs
    rig.driver->abort_slew();
}

TEST_CASE("ZWO goto-safety - site and time writes are accepted again once a GOTO or a FindHome has come to rest",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const bool home = GENERATE(false, true);
    CAPTURE(home);
    if (home) {
        REQUIRE_NOTHROW(rig.driver->find_home());
    } else {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
        REQUIRE(wait_until([&] { return rig.mount.count(":MS") == 1; }, 5s));
        REQUIRE(rig.goto_setup_ended());
        rig.await_poll_resumed();
    }
    run_polls(rig, std::chrono::seconds(8));  // the 5 s move and the forced window end, then a stopped sample
    REQUIRE(read_slewing(*rig.driver) == SlewingRead::False);
    REQUIRE_NOTHROW(rig.driver->set_site_latitude(10.0));
    REQUIRE_NOTHROW(rig.driver->set_utc_date(std::chrono::system_clock::now()));
    CHECK(std::abs(rig.driver->get_site_latitude() - 10.0) < 1e-9);
}

namespace {

// Steps the poll loop and the stop check (#2966) together in 250 ms steps. Each step waits until every body the driver
// started has parked on the clock or ended, a check that an earlier step's poll started included, so no step runs ahead
// of a check that has not read yet.
void run_stop_check(Rig& rig, std::chrono::nanoseconds total) {
    rig.clock.set_track_task_starts(true);
    for (auto left = total; left > std::chrono::nanoseconds::zero(); left -= std::chrono::milliseconds(250)) {
        REQUIRE(rig.clock.wait_for_quiescent(5s));
        rig.clock.advance(std::chrono::milliseconds(250));
        REQUIRE(rig.clock.wait_for_woken_settled(5s));
    }
}

}  // namespace

TEST_CASE("ZWO goto-safety - AbortSlew sends :Q again while the mount still moves, up to three",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    const int ignored = GENERATE(1, 10);
    rig.mount.ignore_stops(ignored);
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    // 250 ms steps: the verified stop needs two still position reads 500 ms apart inside one 1 s round.
    run_stop_check(rig, std::chrono::seconds(4));
    if (ignored == 1) {
        CHECK(count_exact(rig.mount, ":Q") == 2);
        CHECK(read_slewing(*rig.driver) == SlewingRead::False);
    } else {
        CHECK(count_exact(rig.mount, ":Q") == 3);
        std::string message;
        CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
        CHECK(message.find("still reports motion after 3 stops") != std::string::npos);
    }
}

// #2966: ":GU" alone does not verify AbortSlew's stop. A status that reads "no motion" while the position still moves
// is not a stopped mount: the stop is sent again, 3 stops in all, and Slewing then raises the failure.
TEST_CASE("ZWO goto-safety - an AbortSlew whose status reads stopped while the position moves is not verified",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.mount.set_second_axis_drift(0.05);  // 180 arcsec of Dec per ":GD" read while the Dec jog runs
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    rig.mount.ignore_stops(10);             // AbortSlew's ":Q" and its resends stop nothing: the jog runs on
    rig.mount.override_reply(":GU", "NG");  // and the status reads "no motion"
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    run_stop_check(rig, std::chrono::seconds(4));
    CHECK(count_exact(rig.mount, ":Q") == 3);
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    rig.mount.ignore_stops(0);
    rig.mount.override_reply(":GU", "", 0);
    rig.driver->abort_slew();
}

// #4146: a stop check that cannot start verified nothing. Slewing raises why until the next command or a reconnect, no
// poll tries it again, and the next Connect sends the stop first.
TEST_CASE("ZWO goto-safety - a stop check that cannot start is raised by Slewing and not tried again (#4146)",
          "[zwo][telescope][async][goto-safety]") {
    const bool untyped = GENERATE(false, true);
    const bool overdue = GENERATE(false, true);  // the stop of a GOTO past its time limit, else AbortSlew's
    CAPTURE(untyped, overdue);
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    std::atomic<int> tries{0};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where != "before_start") return;
        ++tries;
        if (untyped) throw 7;
        throw std::runtime_error("no thread");
    });
    rig.mount.ignore_stops(1);  // the mount misses the stop
    if (overdue) {
        run_polls(rig, std::chrono::minutes(15) - 8s);
        for (int step = 0; step < 64 && tries.load() == 0; ++step) run_polls(rig, 250ms);
    } else {
        REQUIRE_NOTHROW(rig.driver->abort_slew());
    }
    const std::string expected = std::string("The stop is not verified, the stop check did not start: ") +
                                 (untyped ? "unknown exception" : "no thread");
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.ends_with(expected));
    CHECK(message.starts_with(overdue ? "The slew did not end within" : expected));  // the first cause first
    const std::string first = message;
    run_polls(rig, 6s, 250ms);
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message == first);
    CHECK(tries.load() == 1);
    CHECK(count_exact(rig.mount, ":Q") == 1);
    REQUIRE(rig.mount.slewing());

    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set({});
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    const int before = count_exact(rig.mount, ":Q");
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == before + 1);
    CHECK_FALSE(rig.mount.slewing());
}

// #4146: AbortSlew's ":Q" cannot be sent and the stop check cannot start, so the GOTO runs on. A synchronous slew that
// waits for it ends with the reason that Slewing raises.
// Falsified by: zwo_telescope_driver.cpp add_stop_check_error_locked() without last_slew_error_claim_ (Mull, #4190).
TEST_CASE("ZWO goto-safety - a synchronous slew whose stop is not verified ends with that reason (#4190)",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.hold_running(true);
    std::string waited;
    auto slew = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { rig.driver->slew_to_coordinates(6.0, 22.0); }, &waited);
    });
    CHECK(wait_until([&] { return rig.mount.count(":MS") == 1; }, 5s));
    CHECK(rig.goto_setup_ended());
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([](std::string_view where) {
        if (where == "before_start") throw std::runtime_error("no thread");
    });
    std::atomic<bool> first{true};
    alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
        EHOSTUNREACH,
        [&](const std::string& command) { return command.rfind(":Q#", 0) == 0 && first.exchange(false); });
    fault.arm();
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->abort_slew(); }) ==
          alpacacore::AlpacaError::DriverException);
    for (int step = 0; step < 20 && slew.wait_for(0s) != std::future_status::ready; ++step) {
        static_cast<void>(rig.clock.wait_for_waiters(1, 5s));
        rig.clock.advance(250ms);
        static_cast<void>(rig.clock.wait_for_woken_settled(5s));
    }
    const bool ended = slew.wait_for(0s) == std::future_status::ready;
    CHECK(ended);
    if (!ended) rig.driver->set_connected(false);  // ends the wait, so the case fails and does not hang
    for (int step = 0; step < 40 && slew.wait_for(50ms) != std::future_status::ready; ++step) {
        rig.clock.advance(250ms);
    }
    CHECK(slew.get() == alpacacore::AlpacaError::DriverException);
    CHECK(waited == "The stop is not verified, the stop check did not start: no thread");
}

// #4146: a link that is lost while the stop check starts ends that check, so a start that then fails reports nothing.
// Falsified by: zwo_telescope_driver.cpp fail_stop_verify_start() without the `!connected_.load()` test (Mull, #4190).
TEST_CASE("ZWO goto-safety - a stop check that cannot start after a lost link reports nothing (#4190)",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
        EPIPE, [](const std::string&) { return true; });
    bool lost = false;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where != "before_start") return;
        fault.arm();
        rig.await_link_lost();
        lost = !rig.driver->get_connected();
        throw std::runtime_error("no thread");
    });
    std::atomic<int> reports{0};
    const alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view message) {
        if (message.find("the stop check did not start") != std::string_view::npos) ++reports;
    });
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    REQUIRE(lost);
    CHECK(reports.load() == 0);
}

// #2966 (the #2698 review of OnStep): a second AbortSlew lands while the first stop check waits to read. Its own check
// must run: the first body, cancelled by it, must not cancel the second (AsyncOperation::cancel() reaches the slot's
// current body).
TEST_CASE("ZWO goto-safety - a second AbortSlew during the first stop check's read keeps its own check",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    std::atomic<bool> fired{false};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where != "read_status" || fired.exchange(true)) return;
        // On the first body's thread, with no driver lock held: the second AbortSlew runs to its end on its own thread.
        std::async(std::launch::async, [&] { rig.driver->abort_slew(); }).get();
    });
    rig.connect();
    start_held_goto(rig);
    rig.mount.ignore_stops(10);
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    run_stop_check(rig, std::chrono::seconds(5));
    CHECK(fired.load());
    CHECK(count_exact(rig.mount, ":Q") == 4);  // two AbortSlews, then the second check's two resends
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    rig.mount.ignore_stops(0);
}

// A second AbortSlew lands while the first AbortSlew's stop check waits to start (its epoch read, no lock held). The
// first start must not replace the second check: the first check owns nothing any more, and the second one must run.
TEST_CASE("ZWO goto-safety - a second AbortSlew in the first stop check's start gap keeps its own check",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    std::atomic<bool> fired{false};
    std::atomic<bool> second_done{false};
    std::jthread second;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where != "before_start" || fired.exchange(true)) return;
        second = std::jthread([&] {
            rig.driver->abort_slew();
            second_done.store(true);
        });
        // The second AbortSlew starts its check first when nothing orders the starts; a fixed driver may hold it.
        static_cast<void>(wait_until([&] { return second_done.load(); }, 2s));
    });
    rig.connect();
    start_held_goto(rig);
    rig.mount.ignore_stops(10);
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    REQUIRE(fired.load());
    REQUIRE(wait_until([&] { return second_done.load(); }, 5s));
    run_stop_check(rig, std::chrono::seconds(5));
    CHECK(count_exact(rig.mount, ":Q") == 4);  // two AbortSlews, then the second check's two resends
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    rig.mount.ignore_stops(0);
}

// #2966: a motion claim ends the stop check at once, before the command clears the stored failure. A jog held after
// its claim (before its ":Rv" and jog command) while the check's rounds pass gets no ":Q" from the check.
TEST_CASE("ZWO goto-safety - a MoveAxis claimed during the stop check ends the check before its own command",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    std::atomic<bool> hold{false};
    std::atomic<bool> held{false};
    std::atomic<bool> released{false};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name != "MoveAxis" || !hold.exchange(false)) return;
        held.store(true);
        static_cast<void>(wait_until([&] { return released.load(); }, 10s));
    });
    rig.connect();
    start_held_goto(rig);
    rig.mount.ignore_stops(10);  // the GOTO runs on through every ":Q"
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    hold.store(true);
    std::jthread jog([&] { rig.driver->move_axis(1, 1.0); });
    REQUIRE(wait_until([&] { return held.load(); }, 5s));
    run_stop_check(rig, std::chrono::seconds(2));  // two of the check's 1 s rounds pass while the jog is held
    const int stops = count_exact(rig.mount, ":Q");
    released.store(true);
    jog.join();
    CHECK(stops == 1);  // AbortSlew's own: the claim ended the check
    rig.mount.ignore_stops(0);
    rig.driver->abort_slew();
}

// #2966 (the #2698 review of OnStep): a GOTO that starts after AbortSlew asked for its check, but before the check's
// body starts, is a newer motion command. The check must not judge, and stop, that GOTO.
TEST_CASE("ZWO goto-safety - a GOTO started in the stop check's start gap is not stopped by the check",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    std::atomic<bool> fired{false};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where != "before_start" || fired.exchange(true)) return;
        try {
            rig.driver->slew_to_coordinates_async(6.0, 22.0);
        } catch (...) {  // NOLINT(bugprone-empty-catch): the counts below decide
        }
    });
    rig.connect();
    rig.mount.hold_running(true);  // the new GOTO runs on
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    REQUIRE(fired.load());
    REQUIRE(wait_until([&] { return rig.mount.count(":MS") == 1; }, 5s));
    REQUIRE(rig.goto_setup_ended());
    rig.await_poll_resumed();
    run_stop_check(rig, std::chrono::seconds(4));
    CHECK(count_exact(rig.mount, ":Q") == 1);  // AbortSlew's own: the GOTO is never stopped
    CHECK(rig.mount.slewing());
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    rig.driver->abort_slew();
}

TEST_CASE("ZWO goto-safety - site and time writes are refused while the driver moves the mount",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const std::string motion =
        GENERATE(std::string("GOTO"), std::string("MoveAxis"), std::string("Park"), std::string("FindHome"));
    CAPTURE(motion);
    rig.mount.hold_running(true);
    if (motion == "GOTO") {
        start_held_goto(rig);
    } else if (motion == "MoveAxis") {
        REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    } else if (motion == "Park") {
        REQUIRE_NOTHROW(rig.driver->park());
    } else {
        REQUIRE_NOTHROW(rig.driver->find_home());
    }
    run_polls(rig, std::chrono::seconds(8));  // past every forced Slewing window: the command's own state refuses
    const int site_before = rig.mount.count(":SMGE");
    const int time_before = rig.mount.count(":SMTI");
    using alpacacore::test::require_alpaca_error;
    require_alpaca_error([&] { rig.driver->set_site_latitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->set_site_longitude(10.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->set_site_elevation(100.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { rig.driver->set_utc_date(std::chrono::system_clock::now()); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount.count(":SMGE") == site_before);
    CHECK(rig.mount.count(":SMTI") == time_before);
    rig.driver->abort_slew();
}

TEST_CASE("ZWO goto-safety - a reconnect after a link lost during a GOTO or a MoveAxis stops the mount first",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const std::string motion = GENERATE("jog", "goto", "goto, Tracking off");  // the last one: #3921
    CAPTURE(motion);
    if (motion == "jog") {
        REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    } else {
        start_held_goto(rig);
        if (motion != "goto") REQUIRE_NOTHROW(rig.driver->set_tracking(false));
    }
    REQUIRE(rig.mount.drop_link());
    rig.await_link_lost();
    const auto before = rig.mount.commands().size();
    rig.connect();
    const auto all = rig.mount.commands();
    std::vector<std::string> after(all.begin() + static_cast<std::ptrdiff_t>(before), all.end());
    const auto stop = std::find(after.begin(), after.end(), std::string(":Q"));
    REQUIRE(stop != after.end());
    // Nothing but the identity reads goes out before it.
    for (auto it = after.begin(); it != stop; ++it) {
        INFO(*it);
        CHECK((it->rfind(":GV", 0) == 0 || it->rfind(":GMA", 0) == 0));
    }
}

TEST_CASE("ZWO goto-safety - a reconnect's :Q is checked and sent again while the mount still moves",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    const int ignored = GENERATE(1, 10);
    CAPTURE(ignored);
    REQUIRE(rig.mount.drop_link());
    rig.await_link_lost();
    rig.mount.ignore_stops(ignored);
    const int q_before = count_exact(rig.mount, ":Q");
    rig.connect();
    run_stop_check(rig, std::chrono::seconds(4));
    std::string message;
    const auto slewing = read_slewing(*rig.driver, &message);
    CAPTURE(message, rig.mount.slewing());
    if (ignored == 1) {
        CHECK(count_exact(rig.mount, ":Q") == q_before + 2);
        CHECK(slewing == SlewingRead::False);
    } else {
        CHECK(count_exact(rig.mount, ":Q") == q_before + 3);
        CHECK(slewing == SlewingRead::Threw);
    }
}

TEST_CASE("ZWO goto-safety - a link lost again before the reconnect's :Q is verified leaves the stop owed",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    const auto lose_and_reconnect = [&] {
        REQUIRE(rig.mount.drop_link());
        rig.await_link_lost(std::chrono::milliseconds(50));
        rig.connect();
    };
    rig.mount.ignore_stops(1);
    lose_and_reconnect();
    REQUIRE(rig.mount.slewing());
    const int q_before = count_exact(rig.mount, ":Q");
    lose_and_reconnect();
    CHECK(count_exact(rig.mount, ":Q") == q_before + 1);
    CHECK_FALSE(rig.mount.slewing());
}

TEST_CASE("ZWO goto-safety - the slew bound's :Q is checked and sent again while the mount still moves",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    const int ignored = GENERATE(1, 10);
    CAPTURE(ignored);
    rig.mount.ignore_stops(ignored);
    run_polls(rig, std::chrono::minutes(15) + std::chrono::seconds(4));
    REQUIRE(wait_until([&] { return count_exact(rig.mount, ":Q") >= 1; }, 5s));
    // The poll's own 250 ms step: the shared verifier needs two still reads 500 ms apart within a 1 s round.
    run_polls(rig, std::chrono::seconds(4), std::chrono::milliseconds(250));
    std::string message;
    if (ignored == 1) {
        CHECK(count_exact(rig.mount, ":Q") == 2);
        CHECK_FALSE(rig.mount.slewing());
        CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
        CHECK(message.find("did not end within 15 min") != std::string::npos);
    } else {
        CHECK(count_exact(rig.mount, ":Q") == 3);
        CHECK(rig.mount.slewing());
        CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
        CHECK(message.find("still reports motion after 3 stops") != std::string::npos);
    }
}

TEST_CASE("ZWO goto-safety - a slew bound's :Q that is not verified is sent by the next Connect (#4029)",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    const bool ignored = GENERATE(true, false);
    const bool resent = GENERATE(true, false);  // the check sent it again before the Disconnect
    CAPTURE(ignored, resent);
    rig.mount.ignore_stops(ignored ? 10 : 0);
    run_polls(rig, std::chrono::minutes(15) - 8s);
    for (int step = 0; step < 64 && count_exact(rig.mount, ":Q") == 0; ++step) run_polls(rig, 250ms);
    if (resent || !ignored) run_polls(rig, 4s, 250ms);
    REQUIRE(count_exact(rig.mount, ":Q") >= 1);
    REQUIRE((count_exact(rig.mount, ":Q") > 1) == (ignored && resent));
    REQUIRE(rig.mount.slewing() == ignored);
    if (ignored && resent) {  // Slewing reports both failures, the first cause first (#4146)
        std::string message;
        CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
        CHECK(message.starts_with("The slew did not end within"));
        CHECK(message.ends_with(std::string("; ") + alpacacore::util::kStopNotVerifiedText));
    }
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    rig.mount.ignore_stops(0);
    const int before = count_exact(rig.mount, ":Q");
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == before + (ignored ? 1 : 0));
    CHECK_FALSE(rig.mount.slewing());
}

TEST_CASE("ZWO goto-safety - a reconnect after a link lost during a Park or a FindHome stops the mount first",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const bool home = GENERATE(false, true);
    CAPTURE(home);
    rig.mount.hold_running(true);
    if (home) {
        REQUIRE_NOTHROW(rig.driver->find_home());
    } else {
        REQUIRE_NOTHROW(rig.driver->park());
    }
    REQUIRE(rig.mount.slewing());
    REQUIRE(rig.mount.drop_link());
    rig.await_link_lost();
    const auto before = rig.mount.commands().size();
    rig.connect();
    const auto all = rig.mount.commands();
    std::vector<std::string> after(all.begin() + static_cast<std::ptrdiff_t>(before), all.end());
    const auto stop = std::find(after.begin(), after.end(), std::string(":Q"));
    REQUIRE(stop != after.end());
    for (auto it = after.begin(); it != stop; ++it) {
        INFO(*it);
        CHECK((it->rfind(":GV", 0) == 0 || it->rfind(":GMA", 0) == 0));
    }
    CHECK_FALSE(rig.mount.slewing());
}

TEST_CASE("ZWO goto-safety - an e3 (busy) refusal is an error: no stop and the GOTO is not sent again",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.reject_goto("e3", 1);
    const int q_before = count_exact(rig.mount, ":Q");
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
    std::string message;
    REQUIRE(wait_until([&] { return read_slewing(*rig.driver, &message) == SlewingRead::Threw; }, 5s));
    CHECK(message.find("e3") != std::string::npos);
    CHECK(rig.mount.count(":MS") == 1);
    CHECK(count_exact(rig.mount, ":Q") == q_before);
    CHECK_FALSE(rig.mount.slewing());
}

TEST_CASE("ZWO goto-safety - a Sync more than 5 degrees from the reported position is refused",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();  // the fake mount points at RA 12 h, Dec +45
    const bool target_form = GENERATE(false, true);
    CAPTURE(target_form);
    using alpacacore::test::require_alpaca_error;
    if (target_form) {
        rig.driver->set_target_right_ascension(12.0);
        rig.driver->set_target_declination(50.5);
        require_alpaca_error([&] { rig.driver->sync_to_target(); }, alpacacore::AlpacaError::InvalidValue);
    } else {
        require_alpaca_error([&] { rig.driver->sync_to_coordinates(12.0, 50.5); },
                             alpacacore::AlpacaError::InvalidValue);
    }
    CHECK(rig.mount.count(":SMMC") == 0);
    CHECK(rig.mount.count(":CM") == 0);
    CHECK(std::abs(rig.driver->get_declination() - 45.0) < 1e-6);
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(12.0, 49.5));  // inside the bound
    CHECK(rig.mount.count(":SMMC") == 1);
    CHECK(std::abs(rig.driver->get_declination() - 49.5) < 1e-6);
}

// #2642: a configured sync bound refuses a Sync just past it and takes one just inside it.
TEST_CASE("ZWO goto-safety - a configured 2 degree bound refuses 2.1 degrees and takes 1.9",
          "[zwo][telescope][async][goto-safety][motion-limits]") {
    Rig rig;
    rig.connect();  // the fake mount points at RA 12 h, Dec +45
    rig.driver->set_max_sync_offset_degrees(2.0);
    using alpacacore::test::require_alpaca_error;
    require_alpaca_error([&] { rig.driver->sync_to_coordinates(12.0, 47.1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(rig.mount.count(":SMMC") == 0);
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(12.0, 46.9));
    CHECK(rig.mount.count(":SMMC") == 1);
}

TEST_CASE("ZWO goto-safety - a redundant Connected=true while the driver moves the mount sends no site or time",
          "[zwo][telescope][async][goto-safety]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig;
    rig.connect();
    const std::string motion =
        GENERATE(std::string("GOTO"), std::string("MoveAxis"), std::string("Park"), std::string("FindHome"));
    CAPTURE(motion);
    rig.mount.hold_running(true);
    if (motion == "GOTO") {
        start_held_goto(rig);
    } else if (motion == "MoveAxis") {
        REQUIRE_NOTHROW(rig.driver->move_axis(1, 1.0));
    } else if (motion == "Park") {
        REQUIRE_NOTHROW(rig.driver->park());
    } else {
        REQUIRE_NOTHROW(rig.driver->find_home());
    }
    run_polls(rig, std::chrono::seconds(8));
    const int site_before = rig.mount.count(":SMGE");
    const int time_before = rig.mount.count(":SMTI");
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    CHECK(rig.mount.count(":SMGE") == site_before);
    CHECK(rig.mount.count(":SMTI") == time_before);
    CHECK(rig.mount.slewing());
    rig.driver->abort_slew();
}

TEST_CASE("ZWO goto-safety - a redundant Connected=true keeps a running jog or Park under the cap and the relink stop",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    const std::string path = GENERATE(std::string("jog cap"), std::string("jog relink"), std::string("Park relink"));
    CAPTURE(path);
    if (path == "Park relink") {
        rig.mount.hold_running(true);
        REQUIRE_NOTHROW(rig.driver->park());
    } else {
        REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    }
    run_polls(rig, std::chrono::seconds(10));
    REQUIRE_NOTHROW(rig.driver->set_connected(true));  // redundant: the link never went away
    REQUIRE(rig.mount.slewing());
    if (path == "jog cap") {
        run_polls(rig, std::chrono::seconds(46));  // 56 s after the MoveAxis
        CHECK(rig.mount.count(":Qe") == 0);
        run_polls(rig, std::chrono::seconds(8), std::chrono::milliseconds(250));  // the cap's verified stop (#2651)
        REQUIRE(wait_until([&] { return rig.mount.count(":Qe") == 1 && rig.mount.count(":Qw") == 1; }, 5s));
        CHECK_FALSE(rig.mount.jogging());
        std::string message;
        CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
        CHECK(message.find("ran 60 s, the longest allowed") != std::string::npos);
        return;
    }
    REQUIRE(rig.mount.drop_link());
    rig.await_link_lost();
    const auto before = rig.mount.commands().size();
    rig.connect();
    const auto all = rig.mount.commands();
    std::vector<std::string> after(all.begin() + static_cast<std::ptrdiff_t>(before), all.end());
    const auto stop = std::find(after.begin(), after.end(), std::string(":Q"));
    REQUIRE(stop != after.end());
    for (auto it = after.begin(); it != stop; ++it) {
        INFO(*it);
        CHECK((it->rfind(":GV", 0) == 0 || it->rfind(":GMA", 0) == 0));
    }
    CHECK_FALSE(rig.mount.slewing());
}

TEST_CASE("ZWO goto-safety - a redundant Connected=true keeps the Sync offset",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();  // the fake mount points at RA 12 h, Dec +45
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(12.0, 46.0));
    REQUIRE(std::abs(rig.driver->get_declination() - 46.0) < 1e-6);
    REQUIRE_NOTHROW(rig.driver->set_connected(true));  // redundant: the link never went away
    rig.tick();
    CHECK(std::abs(rig.driver->get_declination() - 46.0) < 1e-6);
    CHECK(std::abs(rig.mount.dec_degrees() - 45.0) < 1e-6);  // the mount itself never moved
}

// #2408 review: a GOTO claimed while a redundant Connected=true has its site write on the wire gets no later site or
// time write from that refresh; each write decides under the I/O lock (decision 0016 rule 6).
TEST_CASE(
    "ZWO goto-safety - a GOTO started during a redundant Connected=true's site write gets no site or time from it",
    "[zwo][telescope][async][goto-safety]") {
    alpacacore::test::HostClockTrustGuard trusted(true);
    Rig rig(5000);
    std::atomic<std::size_t> mark{0};  // the ledger size when the GOTO body sends its first setup command
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_send.set([&](std::string_view) {
        std::size_t unset = 0;
        mark.compare_exchange_strong(unset, rig.mount.commands().size());
    });
    rig.connect();
    const int sites_before = rig.mount.count(":SMGE");
    rig.mount.delay_next(":SMGE", std::chrono::milliseconds(300));
    auto refresh = std::async(std::launch::async, [&] { rig.driver->set_connected(true); });  // redundant
    const bool site_on_wire = rig.mount.wait_for_count(":SMGE", sites_before + 1, std::chrono::seconds(5));
    if (site_on_wire) REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
    REQUIRE_NOTHROW(refresh.get());
    REQUIRE(site_on_wire);
    REQUIRE(wait_until([&] { return mark.load() != 0; }, 5s));
    REQUIRE(rig.mount.wait_for_count(":MS", 1, std::chrono::seconds(5)));
    const auto all = rig.mount.commands();
    int sites = 0;
    int times = 0;
    for (auto i = mark.load(); i < all.size(); ++i) {
        if (all[i].rfind(":SMGE", 0) == 0) ++sites;
        if (all[i].rfind(":SMTI", 0) == 0) ++times;
    }
    CHECK(sites == 1);  // the GOTO's own setup write only
    CHECK(times == 1);
    rig.driver->abort_slew();
}

// The ZWO AM's FindHome is :hC#, a slew to the home position the mount stores.
TEST_CASE("ZWO findhomeissensorsearch is false", "[zwo][telescope][findhome-sensor]") {
    Rig rig;
    alpacacore::test::require_alpaca_error([&] { (void)rig.driver->action("findhomeissensorsearch", ""); },
                                           alpacacore::AlpacaError::NotConnected);
    rig.connect();
    auto& driver = rig.driver;
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "findhomeissensorsearch") != actions.end());
    CHECK(driver->can_action("findhomeissensorsearch"));
    CHECK(driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":false,\"method\":\"goto_stored_home\",\"model\":\"\"}");
}

// ── Issue #2818: Command* carries no motion or limit command unless the device allows it ──────────────────────
//
// The fake records each '#'-terminated command it receives, so a refused string that reached it would show in its
// ledger; the poll only reads, so asserting by the refused command's prefix is exact.
TEST_CASE("ZWO Command* refuses motion and limit commands and sends nothing", "[zwo][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& driver = rig.driver;
    REQUIRE_FALSE(driver->allow_raw_motion_commands());

    for (const std::string command : {":MS#", ":SLL20#"}) {
        for (const bool raw : {true, false}) {
            CAPTURE(command, raw);
            alpacacore::test::require_alpaca_error([&] { driver->command_blind(command, raw); },
                                                   alpacacore::AlpacaError::InvalidOperation);
            alpacacore::test::require_alpaca_error([&] { driver->command_bool(command, raw); },
                                                   alpacacore::AlpacaError::InvalidOperation);
            alpacacore::test::require_alpaca_error([&] { driver->command_string(command, raw); },
                                                   alpacacore::AlpacaError::InvalidOperation);
        }
    }
    CHECK(rig.mount.count(":MS") == 0);
    CHECK(rig.mount.count(":SLL") == 0);
    CHECK(driver->get_connected());
}

// The mount runs each '#'-terminated command: a read in front never carries a GOTO through.
TEST_CASE("ZWO Command* refuses a read with a motion command behind it", "[zwo][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& driver = rig.driver;
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(2)));  // the poll is parked: no :GR of its own
    const int reads_before = count_exact(rig.mount, ":GR");

    alpacacore::test::require_alpaca_error([&] { driver->command_blind(":GR#:MS#", true); },
                                           alpacacore::AlpacaError::InvalidOperation);
    alpacacore::test::require_alpaca_error([&] { driver->command_bool(":GR#:MS#", true); },
                                           alpacacore::AlpacaError::InvalidOperation);
    alpacacore::test::require_alpaca_error([&] { driver->command_string(":GR#:MS#", true); },
                                           alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount.count(":MS") == 0);
    CHECK(count_exact(rig.mount, ":GR") == reads_before);
}

TEST_CASE("ZWO CommandString still answers a read", "[zwo][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    CHECK(rig.driver->command_string(":GVP#", false) == "AM5");
    CHECK(rig.driver->command_string("GVP", true) == "AM5");  // the policy frames a bare read
}

TEST_CASE("ZWO Command* sends a motion command once the device allows it", "[zwo][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.driver->set_allow_raw_motion_commands(true);
    rig.driver->command_blind(":SLL20#", true);
    CHECK(count_exact(rig.mount, ":SLL20") == 1);
    rig.driver->command_blind(":MS#", false);
    CHECK(rig.mount.wait_for_count(":MS", 1, std::chrono::seconds(2)));
    rig.driver->abort_slew();
}

// #2103: a read sent blind leaves its reply for the next exchange when the mount answers after the blind drain (40 ms,
// then up to 200 ms for a first byte over TCP), so CommandBlind of a read waits for the reply and drops it; the next
// CommandString then reads its own answer. The 1 s reply timeout covers the 400 ms delay.
TEST_CASE("ZWO CommandBlind of a read waits for its reply", "[zwo][telescope][goto-safety]") {
    Rig rig(/*response_timeout_ms=*/1000);
    rig.connect();
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(2)));  // the poll is parked: no :GU of its own
    const int status_before = count_exact(rig.mount, ":GU");
    rig.mount.delay_next(":GU", std::chrono::milliseconds(400));

    CHECK(rig.driver->command_blind(":GU#", true).empty());
    CHECK(count_exact(rig.mount, ":GU") == status_before + 1);
    CHECK(rig.driver->command_string(":GVP#", true) == "AM5");
}

// ── Issue #2819: the read-only motionsafety Action ───────────────────────────────────────────────────────────
//
// Ara and the guider run automated polar alignment only on a driver that lists motionsafety. The reply comes from
// state the driver already holds, so the mount sees nothing: its command ledger is the same before and after.
TEST_CASE("ZWO motionsafety reports its v1 payload and sends nothing", "[zwo][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& driver = rig.driver;
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is parked: only the case talks
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "motionsafety") != actions.end());
    CHECK(driver->can_action("MotionSafety"));  // action names are case-insensitive
    const auto sent = rig.mount.commands().size();
    const std::string expected =
        "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":true,\"pier_side_source\":\"ha_model\","
        "\"driver_limits\":false}";
    CHECK(driver->action("motionsafety", "") == expected);
    CHECK(driver->action("MotionSafety", "") == expected);
    CHECK(rig.mount.commands().size() == sent);
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("motionsafety"));
    alpacacore::test::require_alpaca_error([&] { (void)driver->action("motionsafety", ""); },
                                           alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ZWO motionsafety reports no raw motion filter while raw motion commands are allowed",
          "[zwo][telescope][goto-safety]") {
    Rig rig;
    rig.connect();
    auto& driver = rig.driver;
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the poll is parked: only the case talks
    driver->set_allow_raw_motion_commands(true);
    const auto sent = rig.mount.commands().size();
    CHECK(driver->action("motionsafety", "") ==
          "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":false,\"pier_side_source\":\"ha_model\","
          "\"driver_limits\":false}");
    CHECK(rig.mount.commands().size() == sent);
    driver->set_connected(false);
}

// ---- #2895: Park refusals and the no-op Park ---------------------------------------------------------------

TEST_CASE("ZWO telescope - Park on a parked mount sends nothing", "[zwo][telescope][async]") {
    Rig rig;
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->park());
    run_polls(rig, std::chrono::seconds(64));
    REQUIRE(rig.driver->get_at_park());
    const int parks = rig.mount.count(":hP");
    const int tracking_offs = rig.mount.count(":Td");
    REQUIRE_NOTHROW(rig.driver->park());
    CHECK(rig.mount.count(":hP") == parks);
    CHECK(rig.mount.count(":Td") == tracking_offs);
}

TEST_CASE("ZWO telescope - Park is refused on a mount in alt-az mode", "[zwo][telescope][async]") {
    Rig rig;
    rig.mount.set_alt_az(true);
    rig.connect();
    std::string message;
    try {
        rig.driver->park();
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        message = ex.what();
    }
    CHECK(message == "Park is only supported by the mount in equatorial (GEM) mode");
    CHECK(rig.mount.count(":hP") == 0);
}

TEST_CASE("ZWO telescope - Park fails without a park command when the mode read fails", "[zwo][telescope][async]") {
    Rig rig;
    rig.connect();
    rig.mount.override_reply(":GU", "e2#");  // every status read from here fails
    CHECK_THROWS_AS(rig.driver->park(), alpacacore::AlpacaException);
    CHECK(rig.mount.count(":hP") == 0);
    CHECK(rig.mount.count(":Td") == 0);
}

TEST_CASE("ZWO telescope - Park keeps legacy mode-less replies but a failed mode read sends no motion",
          "[zwo][telescope][async]") {
    Rig rig;
    rig.connect();
    SECTION("older firmware reports no mode flag") {
        rig.mount.override_reply(":GU", "N#");
        rig.driver->park();
        CHECK(rig.mount.wait_for_count(":hP", 1, 5s));
    }
    SECTION("a local failure while receiving the mode prevents the park command") {
        const auto caller = std::this_thread::get_id();
        bool failed_read = false;
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view message) {
            if (std::this_thread::get_id() == caller && !failed_read && message.starts_with("CMD :GU# RESP ")) {
                failed_read = true;
                throw std::bad_alloc{};
            }
        });
        CHECK_THROWS_AS(rig.driver->park(), std::bad_alloc);
        CHECK(failed_read);
        CHECK(rig.mount.count(":Td") == 0);
        CHECK(rig.mount.count(":hP") == 0);
    }
}

TEST_CASE("ZWO telescope - SlewToTargetAsync with no target set is InvalidOperation and sends no GOTO",
          "[zwo][telescope][async]") {
    Rig rig;
    rig.connect();
    int code = 0;
    try {
        rig.driver->slew_to_target_async();
    } catch (const alpacacore::AlpacaException& ex) {
        code = ex.error_code();
    }
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount.count(":MS") == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

// #2895: the destructor disconnects a connected driver; a teardown that cannot start is logged there, not thrown.
TEST_CASE("ZWO telescope - a teardown the destructor cannot start is logged, not thrown", "[zwo][telescope][async]") {
    std::string warning;
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with("Error while disconnecting ZWO mount driver: ")) warning = message;
    });
    Rig rig;
    rig.connect();
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver)
        .teardown_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    CHECK_NOTHROW(rig.driver.reset());
    CHECK(warning.find("Error while disconnecting ZWO mount driver: ") == 0);
}

// #2895: a driver with no configured site whose mount answers no readable site has no SiteLatitude or SiteLongitude.
TEST_CASE("ZWO telescope - SiteLatitude and SiteLongitude are InvalidOperation when the mount site cannot be read",
          "[zwo][telescope][async]") {
    Rig rig;
    rig.mount.override_reply(":GMGE", "e2#");
    rig.connect();
    int latitude_code = 0;
    int longitude_code = 0;
    try {
        (void)rig.driver->get_site_latitude();
    } catch (const alpacacore::AlpacaException& ex) {
        latitude_code = ex.error_code();
    }
    try {
        (void)rig.driver->get_site_longitude();
    } catch (const alpacacore::AlpacaException& ex) {
        longitude_code = ex.error_code();
    }
    CHECK(latitude_code == alpacacore::AlpacaError::InvalidOperation);
    CHECK(longitude_code == alpacacore::AlpacaError::InvalidOperation);
}

TEST_CASE("ZWO GOTO - cancelling before an unknown site is read leaves the mount untouched",
          "[zwo][telescope][async][goto-safety]") {
    Latch worker;
    std::promise<void> returned;
    auto done = returned.get_future();
    Rig rig;
    rig.mount.override_reply(":GMGE", "e7");
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            worker.block();
            body();
            returned.set_value();
        });
    });
    rig.connect();
    const int site_reads = rig.mount.count(":GMGE");
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    const bool held = worker.wait_entered();
    rig.driver->abort_slew();
    worker.release();
    REQUIRE(held);
    REQUIRE(done.wait_for(5s) == std::future_status::ready);
    CHECK(rig.mount.count(":GMGE") == site_reads);
    CHECK(rig.mount.count(":Sr") == 0);
    CHECK(rig.mount.count(":MS") == 0);
    // AbortSlew's stop check reads ":GU" too, so a ":GU" does not show that the poll has published a complete sample.
    for (int i = 0; i < 8 && rig.driver->get_slewing(); ++i) rig.tick();
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("ZWO GOTO - a disconnect after the slew claim refuses setup before sending a target",
          "[zwo][telescope][async]") {
    Rig rig;
    rig.connect();
    bool disconnected = false;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name == "SlewToTargetAsync") {
            rig.driver->set_connected(false);
            disconnected = true;
        }
    });
    alpacacore::test::require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                                           alpacacore::AlpacaError::NotConnected);
    CHECK(disconnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.mount.count(":Sr") == 0);
    CHECK(rig.mount.count(":MS") == 0);
}

TEST_CASE("ZWO SideOfPier - a failed direction fallback clears the last side when the site is unknown",
          "[zwo][telescope][clock]") {
    Rig rig;
    rig.mount.override_reply(":GMGE", "e7");
    rig.mount.override_reply(":Gm", "E");
    rig.connect();
    REQUIRE(rig.driver->get_side_of_pier() == 1);
    const int direction_reads = rig.mount.count(":Gm");
    rig.mount.override_reply(":Gm", "e7");
    rig.tick(4s);
    REQUIRE(rig.mount.count(":Gm") > direction_reads);
    alpacacore::test::require_alpaca_error([&] { (void)rig.driver->get_side_of_pier(); },
                                           alpacacore::AlpacaError::DriverException);
    CHECK(rig.driver->get_connected());
    CHECK_NOTHROW(rig.driver->get_right_ascension());
}

TEST_CASE("ZWO goto-safety - telemetry loss after an unconfirmed GOTO transfers its stop to reconnect",
          "[zwo][telescope][async][goto-safety]") {
    alpacacore::test::Latch unconfirmed;
    std::promise<void> finished;
    auto body_done = finished.get_future();
    alpacacore::test::CaseLogSink log(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn && message.ends_with("; stopping the mount"))
                unconfirmed.block();
        });
    Rig rig;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).goto_spawn.set([&](std::function<void()> body) {
        return std::thread([&finished, body = std::move(body)] {
            body();
            finished.set_value();
        });
    });
    rig.connect();
    rig.mount.override_reply(":MS", "N/A", 1);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    REQUIRE(unconfirmed.wait_entered());
    // Dispatch paused the poll. Expire its mandatory frame after the mount replied, before the stop send.
    rig.clock.advance(31s);
    const auto loss = rig.driver->get_link_fault();
    unconfirmed.release();
    REQUIRE(loss.find("telemetry stalled") != std::string::npos);
    REQUIRE_FALSE(rig.driver->get_connected());
    REQUIRE(body_done.wait_for(5s) == std::future_status::ready);
    CHECK(count_exact(rig.mount, ":Q") == 0);
    CHECK(rig.mount.count(":MS") == 1);
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == 1);
    CHECK_FALSE(rig.driver->get_slewing());
}

// #3921: AbortSlew ends the GOTO for the driver before its ":Q" goes out. When that ":Q" cannot be sent, the mount
// still gets a stop: from the stop check on a live link, from the next connect after a lost one.
// The Disconnect comes with the check's last read, before two polls can show the mount at rest.
TEST_CASE("ZWO goto-safety - a stop that its check verified is not sent again by the next Connect (#4029)",
          "[zwo][telescope][async][goto-safety]") {
    std::atomic<bool> verified{false};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view message) {
        if (message.find("The stop is verified") != std::string_view::npos) verified = true;
    });
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    for (int step = 0; step < 40 && !verified; ++step) run_stop_check(rig, 250ms);
    REQUIRE(verified);
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    REQUIRE(count_exact(rig.mount, ":Q") == 1);
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == 1);
}

// #4029: the client starts a MoveAxis and aborts it while the check of the stop before is about to note its verdict.
TEST_CASE("ZWO goto-safety - a verified stop leaves the stop of a newer AbortSlew owed (#4029)",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    std::atomic<bool> aborted{false};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where != "verified" || aborted.load()) return;
        rig.mount.ignore_stops(std::numeric_limits<int>::max());
        aborted = alpacacore::test::error_code_of([&] {
                      rig.driver->move_axis(0, 1.0);
                      rig.driver->abort_slew();
                  }) == 0;
    });
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    for (int step = 0; step < 40 && !aborted; ++step) run_stop_check(rig, 250ms);
    REQUIRE(aborted);
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set({});
    rig.mount.ignore_stops(0);
    const int stops = count_exact(rig.mount, ":Q");
    REQUIRE(stops >= 2);
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == stops + 1);
}

TEST_CASE("ZWO goto-safety - a stop that cannot be sent is still owed to a GOTO",
          "[zwo][telescope][async][goto-safety]") {
    const int err = GENERATE(EHOSTUNREACH, EPIPE);  // the link stays up, the link is lost
    CAPTURE(err);
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    std::atomic<bool> first{true};
    alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
        err, [&](const std::string& command) { return command.rfind(":Q#", 0) == 0 && first.exchange(false); });
    fault.arm();
    alpacacore::test::require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(fault.failed() == 1);
    REQUIRE(count_exact(rig.mount, ":Q") == 0);
    if (err == EPIPE) {
        rig.await_link_lost();
        rig.connect();
    }
    run_stop_check(rig, std::chrono::seconds(6));
    CHECK(count_exact(rig.mount, ":Q") >= 1);
    CHECK_FALSE(rig.mount.slewing());
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

// #4029: a poll that reads the mount as at rest proves nothing while the ":Q" has not gone out: a slow motion reads so.
TEST_CASE("ZWO goto-safety - an AbortSlew of a Park that cannot be sent is sent by the next Connect (#4029)",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->park());
    {
        alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command.rfind(":Q#", 0) == 0; });
        fault.arm();
        alpacacore::test::require_alpaca_error([&] { rig.driver->abort_slew(); },
                                               alpacacore::AlpacaError::DriverException);
    }
    rig.mount.override_reply(":GU", "NG");
    run_polls(rig, std::chrono::seconds(6));
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    rig.mount.override_reply(":GU", "", 0);
    REQUIRE(count_exact(rig.mount, ":Q") == 0);
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == 1);
}

// #4029: the same for the ":Q" that the driver sends itself, at a time limit or after a ":MS" with no answer.
TEST_CASE("ZWO goto-safety - a :Q of the driver's own that cannot be sent is sent by the next Connect (#4029)",
          "[zwo][telescope][async][goto-safety]") {
    enum class Motion : std::uint8_t { Goto, UnansweredGoto, Park, Home };
    const auto motion = GENERATE(Motion::Goto, Motion::UnansweredGoto, Motion::Park, Motion::Home);
    CAPTURE(motion);
    Rig rig;
    rig.connect();
    alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
        EHOSTUNREACH, [](const std::string& command) { return command.rfind(":Q#", 0) == 0; });
    fault.arm();
    rig.mount.hold_running(true);
    if (motion == Motion::UnansweredGoto) {
        rig.mount.override_reply(":MS", "N/A", 1);
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
        REQUIRE(wait_until([&] { return fault.failed() > 0; }, 5s));
        REQUIRE(rig.goto_setup_ended());
    } else {
        if (motion == Motion::Goto) start_held_goto(rig);
        if (motion == Motion::Park) REQUIRE_NOTHROW(rig.driver->park());
        if (motion == Motion::Home) REQUIRE_NOTHROW(rig.driver->find_home());
        for (int step = 0; step < 300 && fault.failed() == 0; ++step) run_polls(rig, 4s);
        REQUIRE(fault.failed() > 0);
    }
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    REQUIRE(count_exact(rig.mount, ":Q") == 0);
    fault.disarm();
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == 1);
}

// #4029: a GOTO that never went out does not replace the motion that the AbortSlew before it was to stop.
TEST_CASE("ZWO goto-safety - a GOTO that never goes out leaves the stop before it to the next Connect (#4029)",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    REQUIRE_NOTHROW(rig.driver->abort_slew());  // no check verifies it: the clock stands
    {
        alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command.rfind(":MS", 0) == 0; });
        fault.arm();
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 23.0));
        REQUIRE(wait_until([&] { return fault.failed() > 0; }, 5s));
        REQUIRE_NOTHROW(rig.driver->set_connected(false));
    }
    REQUIRE(count_exact(rig.mount, ":Q") == 1);
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == 2);
}

// #4029: the client disconnects after ":hP" or ":hC" went out and before the call that sent it returns.
TEST_CASE("ZWO goto-safety - a Park or FindHome that a Disconnect overtakes gets no older stop (#4029)",
          "[zwo][telescope][async][goto-safety]") {
    const bool park = GENERATE(true, false);
    CAPTURE(park);
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    REQUIRE_NOTHROW(rig.driver->abort_slew());  // no check verifies it: the clock stands
    std::future<void> disconnect;
    bool overtaken = false;
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([&](std::string_view name) {
        if (name != (park ? "Park sent" : "FindHome sent")) return;
        disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
        overtaken = wait_until([&] { return !rig.driver->get_connected(); }, 5s);
    });
    (void)alpacacore::test::error_code_of([&] { park ? rig.driver->park() : rig.driver->find_home(); });
    REQUIRE(disconnect.valid());
    disconnect.get();
    REQUIRE(overtaken);
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set({});
    const int stops = count_exact(rig.mount, ":Q");
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == stops);
}

// #3921: the same for the driver's own stop of a GOTO that ran past its time limit.
TEST_CASE("ZWO goto-safety - a GOTO past its time limit is stopped although the first stop cannot be sent",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    std::atomic<bool> first{true};
    alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
        EHOSTUNREACH,
        [&](const std::string& command) { return command.rfind(":Q#", 0) == 0 && first.exchange(false); });
    fault.arm();
    run_polls(rig, std::chrono::minutes(15) + std::chrono::seconds(8));
    REQUIRE(fault.failed() == 1);
    run_stop_check(rig, std::chrono::seconds(6));
    CHECK(count_exact(rig.mount, ":Q") >= 1);
    CHECK_FALSE(rig.mount.slewing());
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("did not end within") != std::string::npos);
}

namespace {

using ZwoSendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper>;

// The commands that leave the mount to a GOTO already running: each is refused, or cannot be sent, or (Unpark) moves
// nothing.
enum class Leaves : std::uint8_t {
    Unpark,
    ParkAltAz,
    ParkUnread,
    ParkUntracked,
    ParkUnsent,
    HomeUnsent,
    JogUnsent,
    JogStopUnsent,
    SyncUnsent,
    SyncStopUnsent,
    RetargetBusy,
    RetargetHorizon,
    RetargetNoThread,
};

// Sends @p command to a rig whose GOTO runs, and checks that it failed as it should.
void send_and_leave_goto(Rig& rig, Leaves command) {
    auto& driver = *rig.driver;
    const auto unsent = [&](const std::string& prefix, const std::function<void()>& fn) {
        ZwoSendFault fault(EHOSTUNREACH, [&](const std::string& sent) { return sent.rfind(prefix, 0) == 0; });
        fault.arm();
        alpacacore::test::require_alpaca_error(fn, alpacacore::AlpacaError::DriverException);
        REQUIRE(fault.failed() == 1);
    };
    const auto refused_retarget = [&](const std::string& reply) {
        const int gotos = rig.mount.count(":MS");
        rig.mount.reject_goto(reply, 1);
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(7.0, 40.0));
        REQUIRE(rig.mount.wait_for_count(":MS", gotos + 1, 5s));
        std::string message;
        REQUIRE(wait_until([&] { return read_slewing(driver, &message) == SlewingRead::Threw; }, 5s));
        CHECK(message.find(reply) != std::string::npos);
        rig.await_poll_resumed();
    };
    switch (command) {
        case Leaves::Unpark:
            REQUIRE_NOTHROW(driver.unpark());
            return;
        case Leaves::ParkAltAz:
            rig.mount.set_alt_az(true);
            alpacacore::test::require_alpaca_error([&] { driver.park(); }, alpacacore::AlpacaError::InvalidOperation);
            rig.mount.set_alt_az(false);
            return;
        case Leaves::ParkUnread:
            unsent(":GU", [&] { driver.park(); });
            return;
        case Leaves::ParkUntracked:
            rig.mount.override_reply(":Td", "e2", 1);
            CHECK_THROWS_AS(driver.park(), alpacacore::AlpacaException);
            REQUIRE(rig.mount.count(":hP") == 0);
            return;
        case Leaves::ParkUnsent:
            unsent(":hP", [&] { driver.park(); });
            return;
        case Leaves::HomeUnsent:
            unsent(":hC", [&] { driver.find_home(); });
            return;
        case Leaves::JogUnsent:
            unsent(":Me", [&] { driver.move_axis(0, 1.0); });
            return;
        case Leaves::JogStopUnsent:
            unsent(":Q#", [&] { driver.move_axis(0, 0.0); });
            return;
        case Leaves::SyncUnsent:
            unsent(":SMMC", [&] { driver.sync_to_coordinates(rig.mount.ra_hours(), rig.mount.dec_degrees()); });
            return;
        case Leaves::SyncStopUnsent:
            rig.mount.override_reply(":SMMC", "e4", 1);
            unsent(":Q#", [&] { driver.sync_to_coordinates(rig.mount.ra_hours(), rig.mount.dec_degrees()); });
            return;
        case Leaves::RetargetBusy:
            refused_retarget("e3");
            return;
        case Leaves::RetargetHorizon:
            refused_retarget("e5");
            return;
        case Leaves::RetargetNoThread:
            alpacacore::vendor::zwo::seams_for_testing(driver).goto_spawn.set(refuse_thread);
            alpacacore::test::require_alpaca_error([&] { driver.slew_to_coordinates_async(7.0, 40.0); },
                                                   alpacacore::AlpacaError::DriverException);
            return;
    }
}

}  // namespace

// #3921: a command that neither stops a running GOTO nor takes the mount over leaves it watched: Slewing, the 15
// minute limit, the landing check, the stop a lost link owes and the refusal of a PulseGuide.
TEST_CASE("ZWO goto-safety - a command that leaves a GOTO running leaves it watched",
          "[zwo][telescope][async][goto-safety]") {
    const auto command =
        GENERATE(Leaves::Unpark, Leaves::ParkAltAz, Leaves::ParkUnread, Leaves::ParkUntracked, Leaves::ParkUnsent,
                 Leaves::HomeUnsent, Leaves::JogUnsent, Leaves::JogStopUnsent, Leaves::SyncUnsent,
                 Leaves::SyncStopUnsent, Leaves::RetargetBusy, Leaves::RetargetHorizon, Leaves::RetargetNoThread);
    // Slewing raises a retarget's refusal until the next command, or until the GOTO it left running fails.
    const bool raises = command == Leaves::RetargetBusy || command == Leaves::RetargetHorizon;
    CAPTURE(static_cast<int>(command));
    Rig rig;
    rig.connect();
    rig.mount.set_land_short_by(3600.0);
    start_held_goto(rig);
    send_and_leave_goto(rig, command);
    rig.tick();
    CHECK(rig.mount.slewing());
    CHECK(count_exact(rig.mount, ":Q") == 0);
    CHECK(read_slewing(*rig.driver) == (raises ? SlewingRead::Threw : SlewingRead::True));
    std::string message;
    SECTION("the refused PulseGuide") {
        alpacacore::test::require_alpaca_error([&] { rig.driver->pulse_guide(0, 500); },
                                               alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("the time limit") {
        run_polls(rig, std::chrono::minutes(15) + std::chrono::seconds(8));
        CHECK(count_exact(rig.mount, ":Q") >= 1);
        CHECK_FALSE(rig.mount.slewing());
        CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
        CHECK(message.find("did not end within 15 min") != std::string::npos);
    }
    SECTION("the landing") {
        rig.mount.hold_running(false);
        rig.tick(5500ms);
        rig.tick();
        CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
        if (command == Leaves::ParkUnsent) rig.driver->set_tracking(true);  // off since the Park's ":Td"
        CHECK(message.find("3600 arcsec from the target") != std::string::npos);
        CHECK(count_exact(rig.mount, ":Q") == 0);
        REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 500));
    }
    SECTION("the lost link") {
        REQUIRE(rig.mount.drop_link());
        rig.await_link_lost();
        rig.connect();
        CHECK(count_exact(rig.mount, ":Q") == 1);
        CHECK_FALSE(rig.mount.slewing());
    }
}

namespace {

// A GOTO whose ":MS" reply the mount holds, and an Unpark that took its claim and waits for that exchange.
struct HeldGotoFence {
    explicit HeldGotoFence(Rig& rig) : mount(rig.mount) {
        alpacacore::vendor::zwo::seams_for_testing(*rig.driver).initiator.set([this](std::string_view where) {
            if (where == "fence waits") waits.release();
        });
        mount.hold_reply(":MS");
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
        REQUIRE(mount.wait_until_held(5s));
        unpark = std::async(std::launch::async, [&rig] { rig.driver->unpark(); });
        const bool waiting = waits.try_acquire_for(5s);
        if (!waiting) mount.release();
        REQUIRE(waiting);
    }
    HeldGotoFence(const HeldGotoFence&) = delete;
    HeldGotoFence& operator=(const HeldGotoFence&) = delete;
    ~HeldGotoFence() {
        mount.release();
        if (unpark.valid()) unpark.wait();
    }

    alpacacore::test::FakeZwoMount& mount;
    std::counting_semaphore<> waits{0};
    std::future<void> unpark;
};

}  // namespace

// #3921: the link dies while an Unpark waits for the ":MS" exchange. The mount may have taken the GOTO, so the next
// connect stops it.
TEST_CASE("ZWO goto-safety - a link lost under a :MS that a fence waits for owes the stop",
          "[zwo][telescope][async][goto-safety]") {
    const bool noted_first = GENERATE(false, true);  // the driver sees the loss before, or after, the exchange fails
    CAPTURE(noted_first);
    Rig rig(5000);
    rig.connect();
    rig.mount.hold_running(true);
    HeldGotoFence held(rig);
    if (noted_first) {
        rig.clock.advance(alpacacore::util::kLinkStalenessBound + 1s);
        static_cast<void>(rig.driver->get_link_fault());  // finds the silence too long
        CHECK_FALSE(rig.driver->get_connected());
        rig.mount.release();
    } else {
        static_cast<void>(rig.mount.drop_link(0ms));  // its held handler closes after release()
        rig.mount.release();
    }
    held.unpark.wait();
    rig.await_link_lost();
    REQUIRE(count_exact(rig.mount, ":Q") == 0);
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == 1);
}

// #3921: the mount moves after a ":MS" it did not confirm, and misses the ":Q" that follows. It is watched until a poll
// sees it at rest.
TEST_CASE("ZWO goto-safety - a GOTO not confirmed whose :Q the mount missed stays watched",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.hold_running(true);
    rig.mount.ignore_stops(1);
    rig.mount.answer_started_goto("N/A");
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 22.0));
    REQUIRE(wait_until([&] { return count_exact(rig.mount, ":Q") == 1; }, 5s));
    REQUIRE(wait_until([&] { return read_slewing(*rig.driver) == SlewingRead::Threw; }, 5s));
    rig.await_poll_resumed();
    rig.tick();
    REQUIRE(rig.mount.slewing());
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->set_site_latitude(12.0); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    if (GENERATE(true, false)) {
        REQUIRE(rig.mount.drop_link());
        rig.await_link_lost();
    } else {
        rig.driver->set_connected(false);  // #4029
    }
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == 2);
    CHECK_FALSE(rig.mount.slewing());
}

// #3921: a FindHome or a MoveAxis the mount took ends the watch over the GOTO it replaced: its target is not missed and
// its time limit does not stop the new motion.
TEST_CASE("ZWO goto-safety - a FindHome or MoveAxis that takes over a GOTO ends its watch",
          "[zwo][telescope][async][goto-safety]") {
    const bool home = GENERATE(false, true);
    CAPTURE(home);
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    run_polls(rig, std::chrono::minutes(15) - 12s);
    REQUIRE(read_slewing(*rig.driver) == SlewingRead::True);
    if (home) {
        rig.driver->find_home();
    } else {
        rig.driver->move_axis(0, 1.0);
    }
    run_polls(rig, 24s);
    CHECK(count_exact(rig.mount, ":Q") == 0);
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    if (home) {
        rig.mount.hold_running(false);
        run_polls(rig, 8s);
        CHECK(read_slewing(*rig.driver) == SlewingRead::False);
    }
}

// #3921: a stop that keeps failing goes out on every poll, and is logged once.
TEST_CASE("ZWO goto-safety - a time limit whose stop keeps failing logs once and sends it on each poll",
          "[zwo][telescope][async][goto-safety]") {
    std::atomic<int> stopped{0};
    std::atomic<int> failed{0};
    alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with("The slew did not end within")) ++stopped;
        if (message.starts_with("Could not stop the mount for a motion bound")) ++failed;
    });
    std::atomic<int> checks{0};
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where == "before_start") ++checks;
    });
    run_polls(rig, std::chrono::minutes(15) - 8s);
    ZwoSendFault fault(EHOSTUNREACH, [](const std::string& command) { return command.rfind(":Q#", 0) == 0; });
    fault.arm();
    run_polls(rig, 12s, 250ms);
    CHECK(fault.failed() >= 8);
    CHECK(stopped.load() == 1);
    CHECK(failed.load() == 1);
    CHECK(checks.load() == 0);  // each poll sends the stop, so there is nothing to check yet
    fault.disarm();
    run_polls(rig, 4s, 250ms);
    CHECK(count_exact(rig.mount, ":Q") == 1);
    CHECK(checks.load() == 1);
    CHECK_FALSE(rig.mount.slewing());
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("did not end within 15 min") != std::string::npos);
}

// #3921: the mount accepts ":MS" while a command waits for that exchange. The command leaves the mount moving, so the
// GOTO is watched although it is no longer the one the driver set up.
TEST_CASE("ZWO goto-safety - a GOTO accepted while Unpark waits for its :MS is watched",
          "[zwo][telescope][async][goto-safety]") {
    const std::string reply = GENERATE("0", "N/A");  // accepted, or no word whether it was
    CAPTURE(reply);
    Rig rig(5000);
    rig.connect();
    rig.mount.hold_running(true);
    rig.mount.set_moving(reply == "N/A");  // the fake moves only for its own "0"
    if (reply == "N/A") rig.mount.override_reply(":MS", reply, 1);
    HeldGotoFence held(rig);
    rig.mount.release();
    REQUIRE_NOTHROW(held.unpark.get());
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    REQUIRE(rig.mount.drop_link());
    rig.await_link_lost();
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == 1);
}

// #3921: Unpark moves nothing, so the FindHome it meets keeps its time limit.
TEST_CASE("ZWO goto-safety - an Unpark during a FindHome keeps its time limit",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    rig.mount.hold_running(true);
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE_NOTHROW(rig.driver->unpark());
    run_polls(rig, std::chrono::seconds(308));
    CHECK(count_exact(rig.mount, ":Q") >= 1);
    std::string message;
    CHECK(read_slewing(*rig.driver, &message) == SlewingRead::Threw);
    CHECK(message.find("FindHome did not end within 300 s") != std::string::npos);
}

// #3921: and so does the check of a stop the mount missed.
TEST_CASE("ZWO goto-safety - an Unpark during a stop check leaves the check running",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    rig.mount.ignore_stops(1);
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    REQUIRE_NOTHROW(rig.driver->unpark());
    run_stop_check(rig, 6s);
    CHECK(count_exact(rig.mount, ":Q") == 2);
    CHECK_FALSE(rig.mount.slewing());
}

// #3921: a jog, a Park and a FindHome keep their own limit when an AbortSlew cannot be sent. The driver sends no stop
// later: it would stop a Park on the way, which then read as parked, and leave Slewing true on a stopped jog.
TEST_CASE("ZWO goto-safety - an AbortSlew that cannot be sent leaves a Park, FindHome or MoveAxis as it was",
          "[zwo][telescope][async][goto-safety]") {
    const std::string motion = GENERATE("park", "home", "jog");
    CAPTURE(motion);
    Rig rig;
    rig.connect();
    rig.mount.set_slew_duration(20s);
    if (motion == "park") rig.driver->park();
    if (motion == "home") rig.driver->find_home();
    if (motion == "jog") rig.driver->move_axis(0, 1.0);
    rig.tick();
    rig.tick();
    {
        std::atomic<bool> first{true};
        ZwoSendFault fault(EHOSTUNREACH, [&](const std::string& command) {
            return command.rfind(":Q#", 0) == 0 && first.exchange(false);
        });
        fault.arm();
        alpacacore::test::require_alpaca_error([&] { rig.driver->abort_slew(); },
                                               alpacacore::AlpacaError::DriverException);
        REQUIRE(fault.failed() == 1);
        run_stop_check(rig, 6s);
    }
    CHECK(count_exact(rig.mount, ":Q") == 0);
    CHECK(rig.mount.slewing());
    CHECK(read_slewing(*rig.driver) == SlewingRead::True);
    CHECK_FALSE(rig.driver->get_at_park());
    if (motion == "jog") {
        REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    } else {
        rig.tick(15s);
    }
    rig.tick();
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
    CHECK(rig.driver->get_at_park() == (motion == "park"));
}

// #3921: the client asked for a stop, so a Disconnect does not leave the GOTO running as it does without one.
TEST_CASE("ZWO goto-safety - a Disconnect after an AbortSlew that could not be sent stops the GOTO",
          "[zwo][telescope][async][goto-safety]") {
    const bool sent_at_last = GENERATE(true, false);  // else the next connect sends it
    CAPTURE(sent_at_last);
    Rig rig;
    rig.connect();
    start_held_goto(rig);
    {
        ZwoSendFault fault(EHOSTUNREACH, [](const std::string& command) { return command.rfind(":Q#", 0) == 0; });
        fault.arm();
        alpacacore::test::require_alpaca_error([&] { rig.driver->abort_slew(); },
                                               alpacacore::AlpacaError::DriverException);
        if (sent_at_last) fault.disarm();
        rig.driver->set_connected(false);
        CHECK(count_exact(rig.mount, ":Q") == (sent_at_last ? 1 : 0));
    }
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == (sent_at_last ? 2 : 1));  // no check verified the Disconnect's (#4029)
    CHECK_FALSE(rig.mount.slewing());
}

// #3905, #3921: reads that show a still mount do not verify an AbortSlew that never went out.
TEST_CASE("ZWO goto-safety - an AbortSlew that could not be sent is sent again although the mount reads still",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    rig.connect();
    {
        ZwoSendFault fault(EHOSTUNREACH, [](const std::string& command) { return command.rfind(":Q#", 0) == 0; });
        fault.arm();
        alpacacore::test::require_alpaca_error([&] { rig.driver->abort_slew(); },
                                               alpacacore::AlpacaError::DriverException);
    }
    REQUIRE(count_exact(rig.mount, ":Q") == 0);
    run_polls(rig, 4s, 250ms);
    CHECK(count_exact(rig.mount, ":Q") == 1);
    CHECK(read_slewing(*rig.driver) == SlewingRead::False);
}

// #3921: the request for a stop check stands until the check runs.
TEST_CASE("ZWO goto-safety - a link lost while the stop check starts still owes the stop",
          "[zwo][telescope][async][goto-safety]") {
    Rig rig;
    std::atomic<bool> fired{false};
    alpacacore::vendor::zwo::seams_for_testing(*rig.driver).stop_verify.set([&](std::string_view where) {
        if (where != "before_start" || fired.exchange(true)) return;
        rig.clock.advance(alpacacore::util::kLinkStalenessBound + 1s);
        static_cast<void>(rig.driver->get_link_fault());
    });
    rig.connect();
    start_held_goto(rig);
    rig.mount.ignore_stops(1);  // the mount misses AbortSlew's own stop
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    REQUIRE(fired.load());
    REQUIRE_FALSE(rig.driver->get_connected());
    REQUIRE(count_exact(rig.mount, ":Q") == 1);
    rig.connect();
    CHECK(count_exact(rig.mount, ":Q") == 2);
    CHECK_FALSE(rig.mount.slewing());
}

// #4396: the mount takes the stops of a MoveAxis time limit and moves on.
namespace {

// It answers a blind command that it ignores with a '#': the driver waits 240 ms of real time for one.
struct IgnoredLimitRig : Rig {
    IgnoredLimitRig() {
        connect();
        driver->set_move_axis_time_limit(5s);
        mount.override_reply(":Rv", "");
    }
    void ignore_stops(bool on) { mount.override_reply(":Q", "", on ? -1 : 0); }
    // One step once the poll and the other body (the time limit's, or the stop check's) wait on the clock.
    void step(std::chrono::nanoseconds duration) {
        REQUIRE(clock.wait_for_waiters(2, 5s));
        clock.advance(duration);
        REQUIRE(clock.wait_for_woken_settled(5s));
    }
    // Steps the stop check to its end; it verifies the stop of a mount that obeys.
    void finish_check() {
        step(250ms);
        for (int i = 0; i < 20 && clock.waiter_count() > 1; ++i) step(250ms);
    }
    void run_into_limit() {
        REQUIRE_NOTHROW(driver->move_axis(1, 1.0));
        ignore_stops(true);
        wait_for_slewing_error("the stop failed: ");
    }
    void wait_for_slewing_error(const std::string& text) {
        std::string message;
        for (int i = 0; i < 4; ++i) step(1s);
        for (int i = 0; i < 40 && message.find(text) == std::string::npos; ++i) {
            step(250ms);
            (void)read_slewing(*driver, &message);
        }
        REQUIRE(message.find(text) != std::string::npos);
    }
    void lose_link(bool silent) {
        if (silent) {
            mount.go_silent("");
        } else {
            REQUIRE(mount.drop_link());
        }
        for (int i = 0; i < 20 && driver->get_connected(); ++i) {
            REQUIRE(clock.wait_for_waiters(1, 5s));
            clock.advance(silent ? 4s : 1s);
            REQUIRE(clock.wait_for_woken_settled(10s));
        }
        REQUIRE_FALSE(driver->get_connected());
        mount.override_reply("", "", 0);
    }
    // The ":Q" that a Connect sends, once the mount obeys again.
    int stops_of_next_connect() {
        ignore_stops(false);
        const int stops = count_exact(mount, ":Q");
        connect();
        return count_exact(mount, ":Q") - stops;
    }
};

void refuse_caps(alpacacore::TelescopeDriver& driver) {
    alpacacore::vendor::zwo::seams_for_testing(driver).move_axis_cap_spawn.set(
        [](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
}

}  // namespace

TEST_CASE("ZWO goto-safety - the next Connect sends the :Q of a time limit that the mount ignored (#4396)",
          "[zwo][telescope][async][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t {
        DuringCheck,
        AtRestSince,
        LostRenewal,
        OtherAxisStopped,
        LostAbort,
        Goto,
        // The rest end the MoveAxis and lose the link. A lost link owes the stop of a running one anyway (#2408), and
        // one after a refused GOTO until a poll sees the mount at rest.
        StopAgain,
        RefusedCap,
        Park,
        Home,
        Sync
    };
    const auto then =
        GENERATE(Then::DuringCheck, Then::AtRestSince, Then::LostRenewal, Then::OtherAxisStopped, Then::LostAbort,
                 Then::Goto, Then::StopAgain, Then::RefusedCap, Then::Park, Then::Home, Then::Sync);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::DuringCheck) {
        REQUIRE_NOTHROW(driver.move_axis(1, 1.0));
        rig.ignore_stops(true);
        for (int i = 0; i < 10 && rig.mount.count(":Qn") == 0; ++i) rig.step(1s);
        REQUIRE(rig.mount.count(":Qn") == 1);
    } else {
        rig.run_into_limit();
    }
    if (then == Then::AtRestSince) {  // Slewing raises the failure all that time, and no poll ends what is owed
        rig.ignore_stops(false);
        (void)rig.mount.respond_to(":Q");
        run_polls(rig, 12s, 1s);
        CHECK(read_slewing(driver) == SlewingRead::Threw);
    }
    if (then == Then::StopAgain) REQUIRE_NOTHROW(driver.move_axis(1, 0.0));
    if (then == Then::LostRenewal || then == Then::RefusedCap) {
        if (then == Then::RefusedCap) refuse_caps(driver);
        alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command.rfind(":Rv", 0) == 0; });
        fault.arm();
        CHECK(alpacacore::test::error_code_of([&] { driver.move_axis(1, 0.5); }) != 0);
        REQUIRE(fault.failed() == 1);
    }
    if (then == Then::OtherAxisStopped) {  // by its own time limit, and that stop is verified
        REQUIRE_NOTHROW(driver.move_axis(0, 1.0));
        rig.wait_for_slewing_error("MoveAxis on axis 0 ran 5 s, the longest allowed; the driver stopped it");
    }
    if (then == Then::LostAbort) {  // no poll ends what a stop that was never sent owes
        alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command.rfind(":Q", 0) == 0 && command[2] == '#'; });
        fault.arm();
        CHECK(alpacacore::test::error_code_of([&] { driver.abort_slew(); }) != 0);
        REQUIRE(fault.failed() == 1);
        fault.disarm();
        rig.ignore_stops(false);
        REQUIRE_NOTHROW(driver.move_axis(1, 0.0));
        run_polls(rig, 12s, 1s);
    }
    if (then == Then::Goto) {
        rig.mount.reject_goto("e3", 1);
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(6.0, 22.0));
        REQUIRE(wait_until([&] { return read_slewing(driver) == SlewingRead::Threw; }, 10s));
        REQUIRE(rig.mount.count(":MS") == 1);
    }
    if (then == Then::Park) {
        rig.mount.set_alt_az(true);
        alpacacore::test::require_alpaca_error([&] { driver.park(); }, alpacacore::AlpacaError::InvalidOperation);
    }
    if (then == Then::Home) {
        alpacacore::test::SendFaultGuard<alpacacore::vendor::zwo::ZWOMountProtocolWrapper> fault(
            EHOSTUNREACH, [](const std::string& command) { return command.rfind(":hC", 0) == 0; });
        fault.arm();
        CHECK(alpacacore::test::error_code_of([&] { driver.find_home(); }) != 0);
        REQUIRE(fault.failed() == 1);
    }
    if (then == Then::Sync) {  // the mount ignores its ":Q" too, but reads as stopped, which ends the jog
        rig.mount.set_position(12.0, 45.0);
        rig.mount.set_second_axis_drift(0.02);  // 72 arcsec with each read, so no poll shows the mount at rest
        rig.mount.override_reply(":GU", "NG");
        rig.mount.override_reply(":SMMC", "e4", 1);
        rig.clock.set_sleeps_advance(true);  // the Sync steps its own wait
        REQUIRE_NOTHROW(driver.sync_to_coordinates(12.0, 45.0));
    }
    if (then >= Then::StopAgain) {
        rig.lose_link(/*silent=*/then == Then::StopAgain);
    } else {
        REQUIRE_NOTHROW(driver.set_connected(false));
    }
    CHECK(rig.stops_of_next_connect() == 1);
    rig.finish_check();
    CHECK(read_slewing(driver) == SlewingRead::False);
    REQUIRE_NOTHROW(driver.set_connected(false));
    CHECK(rig.stops_of_next_connect() == 0);
}

// #4396: a stop owed to a mount at rest, or to a motion that is over, would end what another client started since.
TEST_CASE("ZWO goto-safety - the next Connect owes no :Q once a time limit's stop is done with (#4396)",
          "[zwo][telescope][async][goto-safety][motion-limits]") {
    enum class Then : std::uint8_t { Verified, StopObeyed, Aborted, Renewed, Goto };
    const auto then = GENERATE(Then::Verified, Then::StopObeyed, Then::Aborted, Then::Renewed, Then::Goto);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::Verified) {
        REQUIRE_NOTHROW(driver.move_axis(1, 1.0));
        rig.wait_for_slewing_error("the driver stopped it");
    } else {
        rig.run_into_limit();
        rig.ignore_stops(false);
    }
    if (then == Then::StopObeyed) {
        REQUIRE_NOTHROW(driver.move_axis(1, 0.0));
        run_polls(rig, 12s, 1s);  // the polls see the mount at rest
    }
    if (then == Then::Aborted) {
        REQUIRE_NOTHROW(driver.abort_slew());
        rig.finish_check();
    }
    if (then == Then::Renewed) {
        REQUIRE_NOTHROW(driver.move_axis(1, 0.5));
        REQUIRE_NOTHROW(driver.move_axis(1, 0.0));
    }
    if (then == Then::Goto) {
        start_held_goto(rig);
    }
    REQUIRE_NOTHROW(driver.set_connected(false));
    CHECK(rig.stops_of_next_connect() == 0);
}
