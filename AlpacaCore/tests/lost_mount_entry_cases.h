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

// #3906: a protocol wrapper that is one per process holds one link, and an entry that lost its link releases it, so
// another entry can connect. These cases run two entries of one brand over that wrapper, each on its own fake mount
// and its own task clock: whatever the entry that lost its link still does must not reach the mount of the entry
// connected since. The iOptron, Celestron NexStar and SynScan test files instantiate them.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"

namespace alpacacore::test::lost_entry {

// A fake mount on a loopback TCP port, which stays open over a dropped connection.
struct Mount {
    int port = 0;
    std::function<std::vector<std::string>()> commands;  // everything received so far
    std::function<void()> drop;                          // resets the live connection
    std::function<void(const std::string&)> drop_on{};   // the reset is the answer to this command, once
};

// A Mount from a responder that keeps no log of its own.
inline Mount recording_mount(std::function<std::string(const std::string&)> respond) {
    struct State {
        explicit State(std::function<std::string(const std::string&)> r) : respond(std::move(r)) {}
        std::function<std::string(const std::string&)> respond;
        std::mutex mutex;
        std::vector<std::string> log;
        std::string drop_on;
        FakeMountServer server{[this](const std::string& chunk) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                log.push_back(chunk);
                if (chunk == drop_on) {
                    drop_on.clear();
                    // Not on this thread, which serves the connection that has to end.
                    dropper = std::thread([this] { static_cast<void>(server.drop_connections()); });
                    return std::string();
                }
            }
            return respond(chunk);
        }};
        std::thread dropper;
        ~State() {
            std::thread last;
            {
                std::lock_guard<std::mutex> lock(mutex);
                last.swap(dropper);
            }
            if (last.joinable()) last.join();
        }
    };
    auto state = std::make_shared<State>(std::move(respond));
    REQUIRE(state->server.ok());
    return {state->server.port(),
            [state] {
                static_cast<void>(state->server.wait_received());
                std::lock_guard<std::mutex> lock(state->mutex);
                return state->log;
            },
            [state] { REQUIRE(state->server.drop_connections()); },
            [state](const std::string& command) {
                std::lock_guard<std::mutex> lock(state->mutex);
                state->drop_on = command;
            }};
}

struct Vendor {
    std::function<Mount()> mount;
    std::function<std::unique_ptr<TelescopeDriver>(int device_number, int port, util::TaskClock& clock)> driver;
    std::function<void(TelescopeDriver& driver, bool paused)> pause_poll;
    std::size_t parked_after_connect;  // the bodies a Connect leaves on the task clock
    double jog_rate;                   // of a MoveAxis on the primary axis
    std::string raw_read;              // a raw command that reads the mount, also while it slews
    std::string goto_command;          // how a GOTO starts
    // Whether the commands of a new session start with the stop of a motion left by the session before.
    std::function<bool(const std::vector<std::string>& session)> starts_with_stop;
};

enum class Leave { Stays, Disconnect, Removal };
enum class Motion { Jog, Goto };

struct Entry {
    Entry(const Vendor& vendor_, int device_number)
        : vendor(vendor_), mount(vendor.mount()), driver(vendor.driver(device_number, mount.port, clock)) {}
    ~Entry() {
        if (!driver) return;
        try {
            driver->set_connected(false);
        } catch (...) {  // a destructor must not throw
        }
    }
    Entry(const Entry&) = delete;
    Entry& operator=(const Entry&) = delete;

    // Connects and parks the poll, so only the case's own calls reach the mount.
    void connect() {
        call_stepping(clock, [&] { driver->set_connected(true); });
        REQUIRE(driver->get_connected());
        vendor.pause_poll(*driver, true);
        REQUIRE(clock.wait_for_waiters(vendor.parked_after_connect, std::chrono::seconds(5)));
    }
    // The motion runs when a command meets the reset connection.
    void lose_link_during(Motion motion) {
        if (motion == Motion::Jog) driver->move_axis(0, vendor.jog_rate);
        if (motion == Motion::Goto) {
            driver->slew_to_coordinates_async(5.5, 20.0);  // the body sends the GOTO
            REQUIRE(received_soon(vendor.goto_command));
        }
        mount.drop();
        require_alpaca_error([&] { (void)driver->command_string(vendor.raw_read, true); }, AlpacaError::NotConnected);
        REQUIRE_FALSE(driver->get_connected());
        REQUIRE_FALSE(driver->get_link_fault().empty());
    }
    // Real time only bounds the wait for a body on its own thread.
    bool received_soon(const std::string& start) const {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (std::chrono::steady_clock::now() < deadline) {
            for (const auto& command : mount.commands()) {
                if (command.starts_with(start)) return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return false;
    }
    // The poll that the loss left waiting takes its tick, and the 60 s bound of the MoveAxis passes.
    void run_background_bodies() {
        vendor.pause_poll(*driver, false);
        advance_polling(clock, std::chrono::seconds(70));
    }

    const Vendor& vendor;
    FakeTaskClock clock;
    Mount mount;
    std::unique_ptr<TelescopeDriver> driver;
};

// The entry that lost its link reads Connected false with its own reason, its commands answer NotConnected, and its
// poll, the bodies of its motion, its Disconnect and its removal leave the jog and the link of the other entry alone.
inline void leaves_the_other_mount_alone(const Vendor& vendor, Motion motion, Leave leave) {
    Entry lost(vendor, 0);
    lost.connect();
    lost.lose_link_during(motion);
    const std::string reason = lost.driver->get_link_fault();

    Entry live(vendor, 1);
    live.connect();
    live.driver->move_axis(0, vendor.jog_rate);
    const auto received = live.mount.commands();

    CHECK_FALSE(lost.driver->get_connected());
    CHECK(lost.driver->get_link_fault() == reason);
    CHECK(error_code_of([&] { lost.driver->set_tracking(false); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { lost.driver->move_axis(0, 0.0); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { lost.driver->abort_slew(); }) == AlpacaError::NotConnected);
    lost.run_background_bodies();
    CHECK_FALSE(lost.driver->get_connected());
    if (leave == Leave::Disconnect) lost.driver->set_connected(false);
    if (leave == Leave::Removal) lost.driver.reset();
    CHECK(live.mount.commands() == received);

    CHECK(live.driver->get_connected());
    CHECK(live.driver->get_link_fault().empty());
    CHECK_NOTHROW(live.driver->move_axis(0, 0.0));  // the client still commands its mount
    CHECK(live.mount.commands().size() > received.size());

    if (leave != Leave::Disconnect) return;
    std::string message;  // the entry that disconnected is now a second entry like any other
    CHECK(error_code_of([&] { call_stepping(lost.clock, [&] { lost.driver->set_connected(true); }); }, &message) != 0);
    CHECK(message.find("mount per bridge") != std::string::npos);
}

// The stop that the lost entry owes its own mount is neither sent to the other mount, nor cleared by polls of it: the
// next Connect that reaches the own mount sends it first.
inline void keeps_the_owed_stop(const Vendor& vendor, Motion motion, Leave leave) {
    Entry lost(vendor, 0);
    lost.connect();
    lost.lose_link_during(motion);
    {
        Entry live(vendor, 1);
        live.connect();  // at rest: a poll of this mount would verify any stop
        lost.run_background_bodies();
        if (leave == Leave::Disconnect) lost.driver->set_connected(false);
        live.driver->set_connected(false);
    }
    const auto before = lost.mount.commands().size();
    lost.connect();
    const auto all = lost.mount.commands();
    CHECK(vendor.starts_with_stop({all.begin() + static_cast<std::ptrdiff_t>(before), all.end()}));
}

// Kept from 7.0.0: a Connect of the entry that lost its link takes the link from the entry connected since. That one is
// then the entry without a link, and leaves the first one's mount alone.
inline void a_connect_takes_the_link(const Vendor& vendor) {
    Entry lost(vendor, 0);
    lost.connect();
    lost.lose_link_during(Motion::Jog);
    Entry live(vendor, 1);
    live.connect();

    const auto before = lost.mount.commands().size();
    lost.connect();
    const auto received = lost.mount.commands();
    CHECK(vendor.starts_with_stop({received.begin() + static_cast<std::ptrdiff_t>(before), received.end()}));

    CHECK_FALSE(live.driver->get_connected());
    live.run_background_bodies();
    live.driver->set_connected(false);
    CHECK(lost.mount.commands() == received);
    CHECK(lost.driver->get_connected());
    CHECK_NOTHROW(lost.driver->move_axis(0, 0.0));
}

// Kept from 7.0.0 on the handset drivers: a Connect that is refused because another entry has the link also closes it.
inline void a_refused_connect_closes_the_link(const Vendor& vendor, const std::string& refusal) {
    Entry live(vendor, 0);
    live.connect();
    Entry second(vendor, 1);
    std::string message;
    CHECK(error_code_of([&] { second.driver->set_connected(true); }, &message) != 0);
    CHECK(message.find(refusal) != std::string::npos);
    CHECK_FALSE(second.driver->get_connected());
    CHECK(second.mount.commands().empty());
    const auto received = live.mount.commands();
    CHECK(error_code_of([&] { live.driver->set_tracking(false); }) != 0);
    CHECK(live.mount.commands() == received);
}

// A Connect that opened its own link and lost it in the handshake closes no other link, although another entry has
// connected by the time it fails. `after_loss`: what the driver logs when the first exchange after the lost one fails.
inline void a_connect_that_lost_its_link_closes_no_other(const Vendor& vendor, const std::string& after_loss) {
    Entry live(vendor, 0);
    Entry failing(vendor, 1);
    failing.mount.drop_on("V");
    struct SinkGuard {
        logging::LogSink previous = logging::get_log_sink();
        ~SinkGuard() { logging::set_log_sink(previous); }
    } sink_guard;
    std::atomic<bool> connected{false};
    logging::set_log_sink([&](logging::LogLevel, std::string_view, std::string_view message) {
        if (message.starts_with(after_loss) && !connected.exchange(true)) live.connect();
    });
    CHECK(error_code_of([&] { failing.driver->set_connected(true); }) == AlpacaError::NotConnected);
    REQUIRE(connected);
    CHECK_FALSE(failing.driver->get_connected());
    CHECK(live.driver->get_connected());
    CHECK_NOTHROW(live.driver->move_axis(0, vendor.jog_rate));
}

}  // namespace alpacacore::test::lost_entry
