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

// The Rainbow Astro RST/MC mount driver's failure paths against fake_rainbowastro_mount.h: a connect step that fails,
// the reads a connect may go without, the status poll's failures and back-off, and every client write whose send or
// read back fails. Every driver timer runs on a FakeTaskClock (decision 0005); the wire is real time
// (rainbowastro_rig.h).

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>
#include <sys/socket.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <future>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_rainbowastro_mount.h"
#include "fake_task_clock.h"
#include "rainbowastro_rig.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::TelescopeDriver;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeRainbowAstroMount;
using alpacacore::test::rainbowastro_rig::index_of;
using alpacacore::test::rainbowastro_rig::kSidereal;
using alpacacore::test::rainbowastro_rig::kWireBound;
using alpacacore::test::rainbowastro_rig::Rig;
using alpacacore::test::rainbowastro_rig::throws;
using Axis = FakeRainbowAstroMount::Axis;
namespace rainbow = alpacacore::vendor::rainbowastro;
using namespace std::chrono_literals;

// The send() under util::send_all(): fails the next `g_failing_sends` writes that carry `g_failing_command` with
// `g_failing_errno` (EHOSTUNREACH by default: a write failure with no hangup evidence, NoReply; EPIPE: a lost link),
// and holds every write that carries `g_gated_command` until the gate opens. A write that carries `g_lost_command` is
// reported as sent, but does not reach the mount.
std::atomic<int> g_failing_sends{0};
std::atomic<int> g_failing_errno{EHOSTUNREACH};
std::mutex g_seam_mutex;        // guards the commands: a driver thread may still be in the seam as a case ends
std::string g_failing_command;  // GUARDED_BY(g_seam_mutex)
std::string g_gated_command;    // GUARDED_BY(g_seam_mutex)
std::string g_lost_command;     // GUARDED_BY(g_seam_mutex)
std::atomic<int> g_lost_sends{0};
std::atomic<bool> g_gate_open{true};
std::atomic<int> g_gate_held{0};

void set_seam_command(std::string& which, std::string command) {
    const std::lock_guard<std::mutex> lock(g_seam_mutex);
    which = std::move(command);
}

ssize_t failing_send(int fd, const void* buf, std::size_t len, int flags) {
    const std::string_view bytes(static_cast<const char*>(buf), len);
    std::string failing_command;
    std::string gated_command;
    std::string lost_command;
    {
        const std::lock_guard<std::mutex> lock(g_seam_mutex);
        failing_command = g_failing_command;
        gated_command = g_gated_command;
        lost_command = g_lost_command;
    }
    if (!gated_command.empty() && bytes.find(gated_command) != std::string_view::npos) {
        g_gate_held.fetch_add(1);
        while (!g_gate_open.load()) {
            std::this_thread::sleep_for(1ms);
        }
    }
    if (!failing_command.empty() && bytes.find(failing_command) != std::string_view::npos) {
        int left = g_failing_sends.load();
        while (left > 0) {
            if (g_failing_sends.compare_exchange_weak(left, left - 1)) {
                errno = g_failing_errno.load();
                return -1;
            }
        }
    }
    if (!lost_command.empty() && bytes.find(lost_command) != std::string_view::npos) {
        g_lost_sends.fetch_add(1);
        return static_cast<ssize_t>(len);
    }
    return ::send(fd, buf, len, flags);
}

class FailingSends {
public:
    FailingSends(std::string command, int times, int error = EHOSTUNREACH) {
        set_seam_command(g_failing_command, std::move(command));
        g_failing_errno.store(error);
        g_failing_sends.store(times);
        alpacacore::util::send_syscall_for_testing().store(&failing_send);
    }
    ~FailingSends() {
        alpacacore::util::send_syscall_for_testing().store(nullptr);
        g_failing_sends.store(0);
        set_seam_command(g_failing_command, {});
    }
    FailingSends(const FailingSends&) = delete;
    FailingSends& operator=(const FailingSends&) = delete;
};

// Holds every write of `command` (TCP) until open(): a client command stopped mid-sequence with the I/O lock held.
class GatedSend {
public:
    explicit GatedSend(std::string command) {
        set_seam_command(g_gated_command, std::move(command));
        g_gate_held.store(0);
        g_gate_open.store(false);
        alpacacore::util::send_syscall_for_testing().store(&failing_send);
    }
    ~GatedSend() {
        open();
        alpacacore::util::send_syscall_for_testing().store(nullptr);
        set_seam_command(g_gated_command, {});
    }
    GatedSend(const GatedSend&) = delete;
    GatedSend& operator=(const GatedSend&) = delete;

    bool wait_held() const {
        return alpacacore::test::wait_until([] { return g_gate_held.load() > 0; });
    }
    void open() { g_gate_open.store(true); }
};

// The text of the AlpacaException `fn` throws, with its code in `code`; empty when it returns.
std::string error_text(const std::function<void()>& fn, int* code = nullptr) {
    std::string text;
    const int got = error_code_of(fn, &text);
    if (code != nullptr) {
        *code = got;
    }
    return text;
}

bool contains(const std::string& text, std::string_view part) {
    UNSCOPED_INFO("text: " << text);
    return text.find(part) != std::string::npos;
}

// Rig::step_until() at the motion body's 250 ms poll period: each step first waits for a thread to park on the clock.
bool step_parked(Rig& rig, const std::function<bool()>& done, std::chrono::milliseconds step = 250ms) {
    return rig.step_until(done, step);
}

// Connects with the status poll stopped and returns the connect's error text (empty when it connected).
std::string connect_paused_error(Rig& rig) {
    rainbow::set_status_poll_paused_for_testing(rig.d(), true);
    return error_text([&] { rig.d().set_connected(true); });
}

// A poll fault takes priority over the completion error without clearing it (#4195).
void check_fault_priority(Rig& rig, const auto& getter) {
    const auto error = [&] { return alpaca_error_message(getter, AlpacaError::DriverException); };
    const std::string kept = error();
    rig.mount.go_silent(":GR#", 3);
    for (int tick = 1; tick <= 3; ++tick) (void)rainbow::poll_status_tick_for_testing(rig.d(), tick);
    REQUIRE_FALSE(rig.d().get_link_fault().empty());
    CHECK(contains(error(), "communications compromised"));
    rig.poll(4);
    REQUIRE(rig.d().get_link_fault().empty());
    CHECK(error() == kept);
}

}  // namespace

// ── Connect steps ───────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp read_presets_locked(), read_site_locked(),
// read_dec_axis_offset_locked() or read_mount_clock_locked() going on after a lost link (each must throw through
// throw_reply_failure_locked()), or read_presets_locked() connecting without the CU3 MoveAxis maximum.
TEST_CASE("Rainbow Astro Telescope Driver - a connect step that fails fails the Connect",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    struct Step {
        const char* command;
        bool hang_up;
        const char* text;
    };
    const Step step =
        GENERATE(Step{":CU3#", false, "could not read the mount's speed presets"},
                 Step{":CU1#", true, "Link to the mount lost"}, Step{":Gt#", true, "Link to the mount lost"},
                 Step{":CG3#", true, "Link to the mount lost"}, Step{":GC#", true, "Link to the mount lost"});
    CAPTURE(step.command);
    Rig rig;
    if (step.hang_up) {
        rig.mount.hang_up_on(step.command);
    } else {
        rig.mount.go_silent(step.command);
    }
    CHECK(contains(connect_paused_error(rig), step.text));
    CHECK_FALSE(rig.d().get_connected());
}

// Falsified by: rainbowastro_telescope_driver.cpp read_presets_locked() failing the Connect on an unread CU0, or
// read_site_locked(), read_dec_axis_offset_locked() or read_mount_clock_locked() failing it on a silent read, or the
// getters below serving a value the mount never reported, or get_destination_side_of_pier() answering -1 or SideOfPier
// without a site, or checking the site before its arguments (decision 0019).
TEST_CASE("Rainbow Astro Telescope Driver - a connect without the optional reads serves no guessed value",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    for (const char* command : {":CU0#", ":Gt#", ":CG3#", ":GA#", ":Ct?#"}) {
        rig.mount.go_silent(command);
    }
    rig.mount.set_tracking(false);
    REQUIRE(connect_paused_error(rig).empty());
    TelescopeDriver& d = rig.d();
    int code = 0;
    CHECK(contains(error_text([&] { (void)d.get_guide_rate().ra; }, &code), "GuideRate is not known"));
    CHECK(code == AlpacaError::DriverException);
    CHECK(contains(error_text([&] { (void)d.get_site_latitude(); }, &code), "SiteLatitude is not known"));
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(contains(error_text([&] { (void)d.get_site_longitude(); }, &code), "SiteLongitude is not known"));
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(contains(error_text([&] { (void)d.get_sidereal_time(); }, &code), "needs the site"));
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(contains(error_text([&] { (void)d.get_altitude(); }, &code), "Altitude is not known"));
    CHECK(code == AlpacaError::DriverException);
    CHECK(contains(error_text([&] { (void)d.get_azimuth(); }, &code), "Azimuth is not known"));
    CHECK(code == AlpacaError::DriverException);
    CHECK(contains(error_text([&] { (void)d.get_tracking_rate(); }, &code), "TrackingRate is not known"));
    CHECK(code == AlpacaError::DriverException);
    CHECK(contains(error_text([&] { d.slew_to_alt_az_async(45.0, 180.0); }, &code), "needs the site"));
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { (void)d.get_destination_side_of_pier(24.0, 0.0); }) == AlpacaError::InvalidValue);
    CHECK(contains(error_text([&] { (void)d.get_destination_side_of_pier(1.0, 0.0); }, &code),
                   "DestinationSideOfPier needs the site"));
    CHECK(code == AlpacaError::InvalidOperation);
}

// Falsified by: rainbowastro_telescope_driver.cpp local_sidereal_hours_locked() computing from the host clock when the
// mount did not report its own (the connect left utc_offset_ unset), for get_sidereal_time() or
// get_destination_side_of_pier().
TEST_CASE("Rainbow Astro Telescope Driver - SiderealTime and DestinationSideOfPier refuse without the mount clock",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.go_silent(":GC#");
    REQUIRE(connect_paused_error(rig).empty());
    int code = 0;
    CHECK(contains(error_text([&] { (void)rig.d().get_sidereal_time(); }, &code), "needs the mount clock"));
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(contains(error_text([&] { (void)rig.d().get_destination_side_of_pier(1.0, 0.0); }, &code),
                   "DestinationSideOfPier needs the mount clock"));
    CHECK(code == AlpacaError::InvalidOperation);
}

// Falsified by: rainbowastro_telescope_driver.cpp finish_connect_locked() publishing Connected when
// start_status_poller() returned false (a session that would serve its connect-time frame forever).
TEST_CASE("Rainbow Astro Telescope Driver - a status poll that does not start fails the Connect",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rainbow::seams_for_testing(rig.d()).status_poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(contains(error_text([&] { rig.d().set_connected(true); }), "the status poll did not start"));
    CHECK_FALSE(rig.d().get_connected());
}

// ── Link health ─────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp get_link_fault() reporting a fault while never connected, or an
// empty fault for a lost link, or poll_tick() publishing a frame on a link link_alive() reports lost.
TEST_CASE("Rainbow Astro Telescope Driver - LinkFault names a lost link", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    CHECK(d.get_link_fault().empty());
    rig.connect();
    CHECK(d.get_link_fault().empty());
    REQUIRE(rig.mount.drop_link());
    REQUIRE(step_parked(rig, [&] { return !d.get_connected(); }, 250ms));
    CHECK(contains(d.get_link_fault(), "Link to the mount lost"));
    CHECK(error_code_of([&] { (void)d.get_right_ascension(); }) == AlpacaError::NotConnected);
}

// Falsified by: rainbowastro_telescope_driver.cpp refuse_while_faulted_locked() letting SetPark through while the
// poll's fault latch is set, or move_axis() returning without the fault for a MoveAxis stop, or
// get_destination_side_of_pier() skipping check_destination_side_of_pier_state's fault check.
TEST_CASE("Rainbow Astro Telescope Driver - a poll fault refuses the writers", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    REQUIRE(connect_paused_error(rig).empty());
    TelescopeDriver& d = rig.d();
    rig.mount.go_silent(":GR#");
    for (int tick = 1; tick <= 3; ++tick) {
        (void)rainbow::poll_status_tick_for_testing(d, tick);
    }
    REQUIRE_FALSE(d.get_link_fault().empty());
    int code = 0;
    CHECK(contains(error_text([&] { d.set_park(); }, &code), "communications compromised"));
    CHECK(code == AlpacaError::DriverException);
    CHECK(contains(error_text([&] { d.move_axis(0, 0.0); }, &code), "MoveAxis: Rainbow Astro mount communications"));
    CHECK(code == AlpacaError::DriverException);
    CHECK(contains(error_text([&] { (void)d.get_destination_side_of_pier(1.0, 0.0); }, &code),
                   "communications compromised"));
    CHECK(code == AlpacaError::DriverException);
}

// Falsified by: rainbowastro_telescope_driver.cpp optional_read() asking a backed-off read on every tick, never
// asking it again, or keeping the back-off once it answers; or treating a lost link at an optional read as a miss.
TEST_CASE("Rainbow Astro Telescope Driver - an optional read backs off and comes back",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    REQUIRE(connect_paused_error(rig).empty());
    TelescopeDriver& d = rig.d();
    rig.mount.go_silent(":CY#", 3);
    for (int tick : {5, 10, 15}) {
        rig.poll(tick);
    }
    const int asked = rig.mount.count(":CY#");
    rig.poll(20);  // backed off: not asked
    CHECK(rig.mount.count(":CY#") == asked);
    rig.poll(60);  // every 60th tick asks again, and the read answers
    CHECK(rig.sent_exactly(":CY#", asked + 1));
    rig.poll(25);
    CHECK(rig.sent_exactly(":CY#", asked + 2));

    rig.mount.hang_up_on(":CY#");
    CHECK_FALSE(rainbow::poll_status_tick_for_testing(d, 30));
    CHECK_FALSE(d.get_connected());
}

// Falsified by: rainbowastro_telescope_driver.cpp sample_locked() publishing a frame after the poll was asked to stop
// between two exchanges (the tick must end with nothing published).
TEST_CASE("Rainbow Astro Telescope Driver - a tick asked to stop mid-way publishes nothing",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.replace_driver(rig.mount.connection_info(1000));
    TelescopeDriver& d = rig.d();
    rig.connect();
    const int before = rig.mount.count(":GD#");
    rig.mount.delay_reply(":GD#", 300ms, 1);
    rig.clock.advance(1s);
    REQUIRE(rig.sent(":GD#", before + 1));
    const int cl_before = rig.mount.count(":CL#");
    rainbow::set_status_poll_paused_for_testing(d, true);  // joins the tick: it ends after :GD#
    CHECK(rig.mount.count(":CL#") == cl_before);
    CHECK(d.get_connected());
}

// #3371: the same after each other exchange of a tick that asks everything (tick 10 on an RST). The poll is asked to
// stop while the reply is held, so the tick ends there at every run, not where the scheduler happens to cut it.
// Falsified by: rainbowastro_telescope_driver.cpp sample_locked() without the between() after the named exchange (the
// next command goes out).
TEST_CASE("Rainbow Astro Telescope Driver - a tick asked to stop ends after the exchange it is in (#3371)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const std::string last =
        GENERATE(":GR#", ":GD#", ":CL#", ":AT#", ":GA#", ":GZ#", ":CY#", ":Ct?#", ":GH#", ":GY#", ":CP#", ":Cv#");
    CAPTURE(last);
    Rig rig;
    rig.replace_driver(rig.mount.connection_info(5000));  // longer than the reply is held
    TelescopeDriver& d = rig.d();
    rig.connect();
    for (int tick = 1; tick < 10; ++tick) {
        rig.clock.advance(1s);
        REQUIRE(rig.clock.wait_for_woken_settled(5s));
    }
    REQUIRE(rig.mount.count(":GY#") == 0);  // the next tick is the first one with the diagnostics
    const int before = rig.mount.count(last);
    rig.mount.hold_reply(last);
    rig.clock.advance(1s);
    REQUIRE(rig.sent(last, before + 1));
    rainbow::seams_for_testing(d).status_poll_stopping.set([&] { rig.mount.release_held(); });
    rainbow::set_status_poll_paused_for_testing(d, true);  // joins the tick
    rainbow::seams_for_testing(d).status_poll_stopping.set({});
    CHECK(rig.mount.commands().back() == last);
    CHECK(d.get_connected());
}

// #3371: Altitude and Azimuth are one reading. A tick that got only one of them keeps the last pair.
// Falsified by: rainbowastro_telescope_driver.cpp sample_locked() reading `altitude || azimuth` for `altitude &&
// azimuth` (the missing optional is read), or publishing the half that answered.
TEST_CASE("Rainbow Astro Telescope Driver - a tick with half an Alt/Az reading keeps the last pair (#3371)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const std::string missing = GENERATE(":GA#", ":GZ#");
    CAPTURE(missing);
    Rig rig;
    TelescopeDriver& d = rig.d();
    REQUIRE(connect_paused_error(rig).empty());
    rig.poll(2);
    const double altitude = d.get_altitude();
    const double azimuth = d.get_azimuth();
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 2.0, 24.0), -20.0);
    rig.mount.go_silent(missing, 1);
    rig.poll(4);
    CHECK(d.get_altitude() == altitude);
    CHECK(d.get_azimuth() == azimuth);
    rig.poll(6);
    CHECK(d.get_altitude() != altitude);
    CHECK(d.get_azimuth() != azimuth);
}

// ── Client writes ───────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp set_tracking() or set_tracking_rate() reporting success for a send
// that did not go out, or set_tracking_rate() keeping a rate the read back does not confirm.
TEST_CASE("Rainbow Astro Telescope Driver - a Tracking or TrackingRate write that fails throws",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    TelescopeDriver& d = rig.d();
    int code = 0;
    {
        FailingSends failing(":CtL#", 1);
        CHECK(contains(error_text([&] { d.set_tracking(false); }, &code), "Tracking failed"));
        CHECK(code == AlpacaError::DriverException);
    }
    {
        FailingSends failing(":CtM#", 1);
        CHECK(contains(error_text([&] { d.set_tracking_rate(1); }, &code), "TrackingRate failed"));
        CHECK(code == AlpacaError::DriverException);
    }
    rig.mount.override_reply(":Ct?#", ":CT0#", 1);
    CHECK(contains(error_text([&] { d.set_tracking_rate(1); }, &code), "TrackingRate was not confirmed"));
    CHECK(code == AlpacaError::DriverException);
}

// Falsified by: rainbowastro_telescope_driver.cpp set_guide_rate() writing a pair, or set_shared_guide_rate()
// keeping a guide speed that did not go out or that the read back does not confirm.
TEST_CASE("Rainbow Astro Telescope Driver - a GuideRate write that fails throws", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    REQUIRE(connect_paused_error(rig).empty());
    TelescopeDriver& d = rig.d();
    d.set_guide_rate({0.8 * kSidereal, 0.8 * kSidereal});
    CHECK(std::abs(d.get_guide_rate().ra - 0.8 * kSidereal) < 1e-9);
    int code = 0;
    {
        FailingSends failing(":Cu0=", 1);
        CHECK(contains(error_text([&] { d.set_guide_rate_declination(0.5 * kSidereal); }, &code), "GuideRate failed"));
        CHECK(code == AlpacaError::DriverException);
    }
    rig.mount.override_reply(":CU0#", ":CU0=0.3#", 1);
    CHECK(contains(error_text([&] { d.set_guide_rate_declination(0.5 * kSidereal); }, &code),
                   "GuideRate was not confirmed"));
    CHECK(code == AlpacaError::DriverException);
}

// Falsified by: rainbowastro_telescope_driver.cpp write_site_coordinate() keeping a site the mount did not take or
// report back, or comparing the longitude without the wrap at 180 degrees.
TEST_CASE("Rainbow Astro Telescope Driver - the site writes are read back", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    REQUIRE(connect_paused_error(rig).empty());
    TelescopeDriver& d = rig.d();
    d.set_site_latitude(-33.5);
    CHECK(std::abs(d.get_site_latitude() + 33.5) < 1e-6);
    d.set_site_longitude(-179.9);
    CHECK(std::abs(d.get_site_longitude() + 179.9) < 1e-6);
    int code = 0;
    {
        FailingSends failing(":St", 1);
        CHECK(contains(error_text([&] { d.set_site_latitude(10.0); }, &code), "SiteLatitude failed"));
        CHECK(code == AlpacaError::DriverException);
    }
    rig.mount.override_reply(":Gt#", ":Gt+11*00'00#", 1);
    CHECK(contains(error_text([&] { d.set_site_latitude(10.0); }, &code), "SiteLatitude was not confirmed"));
    CHECK(code == AlpacaError::DriverException);
}

// Falsified by: rainbowastro_telescope_driver.cpp sync_to() keeping a target the mount did not take: a failed :Ck
// send or a read back off the synced position must throw, and a good sync must refresh the served position.
TEST_CASE("Rainbow Astro Telescope Driver - SyncToCoordinates and SyncToTarget", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    TelescopeDriver& d = rig.d();
    int code = 0;
    CHECK(contains(error_text([&] { d.sync_to_target(); }, &code), "SyncToTarget needs TargetRightAscension"));
    CHECK(code == AlpacaError::InvalidOperation);

    const double ra = d.get_right_ascension();
    const double dec = d.get_declination();
    const double target_ra = std::fmod(ra + 0.01, 24.0);
    d.sync_to_coordinates(target_ra, dec + 0.1);
    CHECK(std::abs(d.get_right_ascension() - target_ra) < 0.001);
    CHECK(std::abs(d.get_declination() - (dec + 0.1)) < 0.01);

    d.set_target_right_ascension(target_ra);
    d.set_target_declination(dec);
    d.sync_to_target();
    CHECK(std::abs(d.get_declination() - dec) < 0.01);

    {
        FailingSends failing(":Ck", 1);
        CHECK(contains(error_text([&] { d.sync_to_coordinates(target_ra, dec); }, &code), "SyncToCoordinates failed"));
        CHECK(code == AlpacaError::DriverException);
    }
    rig.mount.override_reply(":GD#", ":GD-10*00'00.0#", 1);
    CHECK(contains(error_text([&] { d.sync_to_coordinates(target_ra, dec + 0.05); }, &code), "was not confirmed"));
    CHECK(code == AlpacaError::DriverException);

    rig.mount.hang_up_on(":CG3#");
    CHECK(error_code_of([&] { d.sync_to_coordinates(target_ra, dec); }) == AlpacaError::NotConnected);
}

// #4147: the read-back after a Sync is compared on the sky. 10 arcsec of it at Dec -89 is 573 arcsec of RA angle.
// Falsified by: rainbowastro_telescope_driver.cpp sync_to() comparing with util::axis_movement_arcsec().
TEST_CASE("Rainbow Astro Telescope Driver - a Sync near the pole is confirmed on the sky (#4147)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const double off_arcsec = GENERATE(10.0, 60.0);
    CAPTURE(off_arcsec);
    Rig rig;
    rig.mount.set_tracking(true);
    constexpr double kDec = -89.0;
    rig.mount.set_position(6.0, kDec);
    REQUIRE(connect_paused_error(rig).empty());
    const double read_ra = 6.0 + off_arcsec / 3600.0 / 15.0 / std::cos(kDec * std::numbers::pi / 180.0);
    const long tenths = std::lround(read_ra * 36000.0);
    char reply[32];
    std::snprintf(reply, sizeof(reply), ":GR%02ld:%02ld:%02ld.%ld#", tenths / 36000, tenths / 600 % 60,
                  tenths / 10 % 60, tenths % 10);
    rig.mount.override_reply(":GR#", reply, 1);
    const std::string failure = error_text([&] { rig.d().sync_to_coordinates(6.0, kDec); });
    CAPTURE(failure);
    CHECK(contains(failure, "was not confirmed") == (off_arcsec > 36.0));
    CHECK(failure.empty() == (off_arcsec <= 36.0));
}

// Falsified by: rainbowastro_telescope_driver.cpp sync_to() going on after a lost link at the :CY# read.
TEST_CASE("Rainbow Astro Telescope Driver - a sync that loses the link at :CY# throws NotConnected",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    TelescopeDriver& d = rig.d();
    const double ra = d.get_right_ascension();
    const double dec = d.get_declination();
    rig.mount.hang_up_on(":CY#");
    CHECK(error_code_of([&] { d.sync_to_coordinates(ra, dec); }) == AlpacaError::NotConnected);
}

// Falsified by: rainbowastro_telescope_driver.cpp get_axis_rate_range() reading another range than the first
// AxisRates entry.
TEST_CASE("Rainbow Astro Telescope Driver - the single axis rate range is the AxisRates entry",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    REQUIRE(connect_paused_error(rig).empty());
    TelescopeDriver& d = rig.d();
    const auto range = d.get_axis_rate_range(0);
    const auto ranges = d.get_axis_rate_ranges(0);
    REQUIRE_FALSE(ranges.empty());
    CHECK(range == ranges.front());
}

// Falsified by: rainbowastro_telescope_driver.cpp Wire::call() letting an exchange through without the I/O lock.
TEST_CASE("Rainbow Astro Telescope Driver - an exchange without the I/O lock is refused",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    REQUIRE(connect_paused_error(rig).empty());
    const int before = rig.mount.count(":GR#");
    CHECK(contains(error_text([&] { (void)rainbow::exchange_without_io_lock_for_testing(rig.d()); }),
                   "without the I/O lock"));
    CHECK(rig.mount.count(":GR#") == before);
}

// ── Slews ───────────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp slew_to_coordinates(), slew_to_target() or slew_to_alt_az()
// returning before the body ends, wait_for_motion() not raising the body's kept GOTO failure, or the Alt/Az gate
// letting a slew through while Tracking is true.
TEST_CASE("Rainbow Astro Telescope Driver - the synchronous slews wait for the landing",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    rig.connect();
    int code = 0;
    CHECK(contains(error_text([&] { d.slew_to_target(); }, &code), "SlewToTarget needs TargetRightAscension"));
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(contains(error_text([&] { d.slew_to_target_async(); }, &code), "needs TargetRightAscension"));

    const auto [ra, dec] = rig.meridian_target(-55.0);
    rig.call_stepping([&] { d.slew_to_coordinates(ra, dec); });
    CHECK_FALSE(d.get_slewing());
    CHECK(std::abs(d.get_declination() + 55.0) < 0.01);

    d.set_target_right_ascension(ra);
    d.set_target_declination(-60.0);
    rig.call_stepping([&] { d.slew_to_target(); });
    CHECK(std::abs(d.get_declination() + 60.0) < 0.01);
    d.set_target_declination(-58.0);
    d.slew_to_target_async();
    REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }));
    CHECK(std::abs(d.get_declination() + 58.0) < 0.01);

    CHECK(contains(error_text([&] { d.slew_to_alt_az(40.0, 180.0); }, &code), "while Tracking is true"));
    CHECK(code == AlpacaError::InvalidOperation);
    d.set_tracking(false);
    rig.call_stepping([&] { d.slew_to_alt_az(40.0, 170.0); });
    CHECK(std::abs(d.get_altitude() - 40.0) < 0.05);
    d.slew_to_alt_az_async(45.0, 175.0);
    REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }));
    CHECK(std::abs(d.get_azimuth() - 175.0) < 0.05);

    // A synchronous slew the mount refuses raises the body's failure.
    rig.mount.set_altitude_limits(50.0, 90.0);
    std::string text;
    rig.call_stepping([&] { text = error_text([&] { d.slew_to_alt_az(42.0, 170.0); }, &code); });
    CHECK(contains(text, "refused the target"));
    CHECK(code == AlpacaError::DriverException);
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp wait_for_motion() not comparing session_ after its sleep.
TEST_CASE("Rainbow Astro Telescope Driver - a synchronous slew does not report success after a reconnect (#3921)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    rig.connect();
    const auto [ra, dec] = rig.meridian_target(-85.0);
    int code = 0;
    std::atomic<bool> finished{false};
    std::thread caller([&] {
        (void)error_text([&] { d.slew_to_coordinates(ra, dec); }, &code);
        finished.store(true);
    });
    const bool waiting = rig.clock.wait_for_waiter_thread(caller.get_id(), 10s);
    // In 1 ms steps, so that the caller sleeps through both.
    rig.call_stepping([&] { d.set_connected(false); }, 1ms);
    rig.call_stepping([&] { d.set_connected(true); }, 1ms);
    const bool slept_through = !finished.load();
    alpacacore::test::join_or_abort(caller, [&finished] { return finished.load(); }, rig.clock, 50ms);
    CHECK(waiting);
    CHECK(slept_through);
    CHECK(code == AlpacaError::NotConnected);
}

namespace {

// A GOTO, Park or FindHome on a paused rig with a fault armed on the wire: the body must meet it.
enum class Motion : std::uint8_t { Goto, GotoAltAz, Home, Park };

struct BodyLoss {
    const char* name;
    Motion motion;
    const char* hang_up;    // the command the link drops on
    bool delay_start;       // the mount starts the GOTO only after the start check has read the position
    bool land_now;          // the GOTO lands at once
    bool tracking_dropped;  // the landing's :AT# reads 0
    bool serial = false;    // over USB: the cut matches a command anywhere in a chunk (a blind command and the
                            // read after it can share one)
};

void start_motion(Rig& rig, Motion motion) {
    TelescopeDriver& d = rig.d();
    switch (motion) {
        case Motion::Goto: {
            const auto [ra, dec] = rig.meridian_target(-55.0);
            d.slew_to_coordinates_async(ra, dec);
            break;
        }
        case Motion::GotoAltAz:
            d.slew_to_alt_az_async(40.0, 170.0);
            break;
        case Motion::Home:
            d.find_home();
            break;
        case Motion::Park:
            d.park();
            break;
    }
}

}  // namespace

// Falsified by: rainbowastro_telescope_driver.cpp read_slewing_locked(), read_equatorial_locked(),
// read_horizontal_locked(), home_tick() or land_motion() going on after a lost link (each must throw through
// throw_reply_failure_locked(), so the body ends and the link reads lost).
TEST_CASE("Rainbow Astro Telescope Driver - a link lost in a motion body ends it", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    const BodyLoss row = GENERATE(BodyLoss{"CL", Motion::Goto, ":CL#", false, false, false},
                                  BodyLoss{"GR at the start check", Motion::Goto, ":GR#", true, false, false},
                                  BodyLoss{"GD at the start check", Motion::Goto, ":GD#", true, false, false},
                                  BodyLoss{"GA at the start check", Motion::GotoAltAz, ":GA#", true, false, false},
                                  BodyLoss{"GZ at the start check", Motion::GotoAltAz, ":GZ#", true, false, false},
                                  BodyLoss{"AH", Motion::Home, ":AH#", false, false, false},
                                  BodyLoss{"GH", Motion::Home, ":GH#", false, false, false},
                                  BodyLoss{"AT at the landing", Motion::Goto, ":AT#", false, true, false},
                                  BodyLoss{"CY at the landing", Motion::Goto, ":CY#", false, true, false, true},
                                  BodyLoss{"CtA at the landing", Motion::Goto, ":CtA#", false, true, true, true},
                                  BodyLoss{"CtL at the park", Motion::Park, ":CtL#", false, true, false},
                                  BodyLoss{"AT at the park", Motion::Park, ":AT#", false, true, false, true});
    CAPTURE(row.name);
    Rig rig(row.serial ? alpacacore::test::rainbowastro_rig::serial_options() : FakeRainbowAstroMount::Options{});
    TelescopeDriver& d = rig.d();
    const bool tracking = row.motion == Motion::Goto;
    rig.mount.set_tracking(tracking);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    if (row.delay_start) {
        rig.mount.set_goto_start_delay(60s);
    }
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, row.motion);
    if (row.tracking_dropped) {
        rig.mount.override_reply(":AT#", ":AT0#", 1);
    }
    const std::string cut = row.hang_up;
    const int before = rig.mount.count(cut);
    if (row.serial) {
        rig.mount.unplug_on([cut](const std::string& chunk) { return chunk.find(cut) != std::string::npos; });
    } else {
        rig.mount.hang_up_on(cut);
    }
    if (row.land_now) {
        if (row.motion == Motion::Park) {
            REQUIRE(step_parked(rig, [&] { return rig.mount.count(":MA#") == 1; }, 250ms));
        }
        rig.mount.land_goto_now();
    }
    REQUIRE(step_parked(rig, [&] { return !d.get_connected(); }, 250ms));
    CHECK(contains(d.get_link_fault(), "Link to the mount lost"));
    CHECK(rig.mount.count(cut) <= before + 1);  // the cut came at that command
}

// Falsified by: rainbowastro_telescope_driver.cpp find_home() dispatching after its :GH# read met a lost link.
TEST_CASE("Rainbow Astro Telescope Driver - FindHome refuses on a link lost at its first :GH#",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    REQUIRE(connect_paused_error(rig).empty());
    rig.mount.hang_up_on(":GH#");
    CHECK(error_code_of([&] { rig.d().find_home(); }) == AlpacaError::NotConnected);
    CHECK(rig.mount.count(":Ch#") == 0);
}

// Falsified by: rainbowastro_telescope_driver.cpp land_motion() keeping Tracking off after a GOTO whose :CtA# went
// out, failing the GOTO when the :CtA# did not, or Park landing when :CtL# did not go out.
TEST_CASE("Rainbow Astro Telescope Driver - the landing puts Tracking back, and Park needs it off",
          "[rainbowastro][telescope][unit][4195]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());

    SECTION("the :CtA# goes out") {
        start_motion(rig, Motion::Goto);
        rig.mount.override_reply(":AT#", ":AT0#", 1);
        rig.mount.land_goto_now();
        REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }, 250ms));
        CHECK(rig.sent_exactly(":CtA#", 1));
        CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    }
    SECTION("the :CtA# does not go out: the GOTO still lands") {
        FailingSends failing(":CtA#", 1);
        start_motion(rig, Motion::Goto);
        rig.mount.override_reply(":AT#", ":AT0#", 1);
        rig.mount.land_goto_now();
        REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }, 250ms));
        CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    }
    SECTION("Park whose :CtL# does not go out") {
        FailingSends failing(":CtL#", 1);
        start_motion(rig, Motion::Park);
        REQUIRE(step_parked(rig, [&] { return rig.mount.count(":MA#") == 1; }, 250ms));
        rig.mount.land_goto_now();
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_at_park(); }); }, 250ms));
        CHECK(alpaca_error_message([&] { (void)d.get_at_park(); }, AlpacaError::DriverException) ==
              "Park failed: tracking did not stop");
        check_fault_priority(rig, [&] { (void)d.get_at_park(); });
    }
}

namespace {

// Runs `span` of virtual time.
void run_parked(Rig& rig, std::chrono::seconds span) {
    const auto end = rig.clock.now() + span;
    REQUIRE(step_parked(rig, [&] { return rig.clock.now() >= end; }));
}

// A GOTO that landed at the mount with the longest SlewSettleTime: the mount is at rest and Slewing reads true. The
// mount drops Tracking on the way.
void land_and_settle(Rig& rig) {
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    rig.connect();
    d.set_slew_settle_time(300);
    start_motion(rig, Motion::Goto);
    // Before the landing every other motion is refused, as with no settle time.
    CHECK(error_code_of([&] { d.move_axis(0, 37.0 * kSidereal); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { d.pulse_guide(2, 100); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { start_motion(rig, Motion::Goto); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { d.find_home(); }) == AlpacaError::InvalidOperation);
    rig.mount.set_tracking(false);
    rig.mount.land_goto_now();
    run_parked(rig, 10s);
    REQUIRE(d.get_slewing());
    REQUIRE_FALSE(rig.mount.motion().slewing());
}

}  // namespace

// Falsified by: rainbowastro_telescope_driver.cpp land_motion() waiting the settle time out before the landing work or
// in the body, clear_kept_errors_locked() or move_axis_stop_locked() not calling settle_.clear(), or
// motion_active_locked() counting the settle time as motion (Sync refused).
TEST_CASE("Rainbow Astro Telescope Driver - a motion command in the settle time is accepted and ends it (#3909)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    land_and_settle(rig);
    // The landing work is done: Tracking is back on, the position is the target's.
    CHECK(rig.sent_exactly(":CtA#", 1));
    CHECK(d.get_tracking());
    CHECK(std::abs(d.get_declination() + 55.0) < 0.01);

    SECTION("MoveAxis") {
        d.move_axis(0, 37.0 * kSidereal);
        CHECK(rig.sent(":Me#"));
        d.move_axis(0, 0.0);
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("MoveAxis at rate 0") {
        const int axis = GENERATE(0, 1);
        CAPTURE(axis);
        d.move_axis(axis, 0.0);
        CHECK(rig.sent(axis == 0 ? ":Qe#" : ":Qn#"));
        CHECK_FALSE(d.get_slewing());
        CHECK(rig.mount.count(":Q#") == 0);  // no GOTO runs
    }
    SECTION("a GOTO, which has a settle time of its own") {
        d.set_slew_settle_time(30);
        d.slew_to_coordinates_async(rig.mount.motion().lst_hours(), -58.0);
        CHECK(rig.sent(":MS#", 2));
        rig.mount.land_goto_now();
        run_parked(rig, 10s);
        CHECK(std::abs(d.get_declination() + 58.0) < 0.01);
        CHECK(d.get_slewing());
        run_parked(rig, 30s);
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("an Alt/Az GOTO") {
        d.set_tracking(false);
        CHECK(d.get_slewing());  // Tracking moves no axis to a target
        d.slew_to_alt_az_async(40.0, 170.0);
        CHECK(rig.sent(":MA#"));
        rig.mount.land_goto_now();
        run_parked(rig, 10s);
        CHECK(std::abs(d.get_altitude() - 40.0) < 0.05);
        CHECK(d.get_slewing());
    }
    SECTION("FindHome") {
        d.find_home();
        CHECK(rig.sent(":Ch#"));
        // Slewing ends last: AtHome turns true in the motion body, which Slewing counts until it returns (#4235).
        REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }));
        CHECK(d.get_at_home());
    }
    SECTION("Park") {
        d.park();
        REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }));  // ends last, as for FindHome
        CHECK(d.get_at_park());
        CHECK(rig.mount.count(":Q#") == 0);  // no GOTO to stop first
    }
    SECTION("Unpark") {
        d.unpark();
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("AbortSlew") {
        d.abort_slew();
        CHECK(rig.sent_exactly(":Q#", 1));
        CHECK_FALSE(d.get_slewing());
        CHECK(d.get_tracking());
    }
    SECTION("SyncToCoordinates moves no axis: it is accepted and the settle time goes on") {
        d.sync_to_coordinates(d.get_right_ascension(), -55.1);
        CHECK(rig.sent(":Ck"));
        CHECK(d.get_slewing());
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp pulse_guide() not reading settle_.active() (the pulse goes out), or
// calling settle_.clear() before it refuses.
TEST_CASE("Rainbow Astro Telescope Driver - a PulseGuide in the settle time is refused and does not end it (#3909)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    const auto start = rig.clock.now();
    land_and_settle(rig);
    const auto landed_before = rig.clock.now();
    for (const int duration : {0, 500}) {
        for (const int direction : {0, 1, 2, 3}) {
            CAPTURE(duration, direction);
            CHECK(alpaca_error_message([&] { d.pulse_guide(direction, duration); }, AlpacaError::InvalidOperation) ==
                  "PulseGuide is not allowed until the settle time has ended");
        }
    }
    CHECK_FALSE(d.get_is_pulse_guiding());
    CHECK(rig.mount.count(":RG#") == 0);  // no pulse goes out without the guide speed
    CHECK(d.get_slewing());
    // The settle time runs in full: it ends 300 s after the landing.
    REQUIRE(rig.step_until([&] { return !d.get_slewing(); }, 1s));
    CHECK(rig.clock.now() - start >= 300s);
    CHECK(rig.clock.now() - landed_before <= 300s);
    d.pulse_guide(2, 500);
    CHECK(rig.sent(":Me#"));
    CHECK_FALSE(d.get_slewing());
    REQUIRE(step_parked(rig, [&] { return !d.get_is_pulse_guiding(); }));
}

// Falsified by: rainbowastro_telescope_driver.cpp cancel_session_work_locked() not calling settle_.clear() (Slewing
// after the Connect), or motion_owed_on_loss_locked() counting the settle time as motion (the :Q#).
TEST_CASE("Rainbow Astro Telescope Driver - a link lost in the settle time ends it and owes no stop (#3909)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    land_and_settle(rig);
    REQUIRE(rig.mount.drop_link());
    REQUIRE(step_parked(rig, [&] { return !d.get_connected(); }));
    rig.call_stepping([&] { d.set_connected(true); });  // a relink stop would wait on the clock
    CHECK_FALSE(d.get_slewing());
    CHECK(rig.mount.count(":Q#") == 0);
}

// Falsified by: rainbowastro_telescope_driver.cpp wait_for_motion() returning at the landing (its settle_.active()
// check removed), pulse_guide() ending the settle time, or move_axis_stop_locked() not ending it.
TEST_CASE("Rainbow Astro Telescope Driver - a synchronous slew returns when its settle time ends (#3909)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    rig.connect();
    d.set_slew_settle_time(60);
    const auto start = rig.clock.now();
    const double ra = rig.mount.motion().lst_hours();
    if (GENERATE(false, true)) {
        auto slew = std::async(std::launch::async, [&] { d.slew_to_coordinates(ra, -55.0); });
        const auto returned = [&] { return slew.wait_for(0s) == std::future_status::ready; };
        REQUIRE(rig.sent(":MS#"));
        rig.mount.land_goto_now();
        run_parked(rig, 20s);
        CHECK_FALSE(returned());
        CHECK(error_code_of([&] { d.pulse_guide(2, 100); }) == AlpacaError::InvalidOperation);
        run_parked(rig, 5s);
        CHECK_FALSE(returned());
        d.move_axis(0, 0.0);
        CHECK(step_parked(rig, returned));
        CHECK(rig.clock.now() - start < 30s);
        CHECK_NOTHROW(slew.get());
    } else {
        rig.call_stepping([&] { d.slew_to_coordinates(ra, -55.0); }, 250ms);
        CHECK(rig.clock.now() - start >= 60s);
        CHECK_FALSE(d.get_slewing());
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp goto_tick() landing or waiting forever on a mount that never
// starts the GOTO (the start check must stop it and keep "did not start"), WatchProgress::moved() measuring from the
// last frame, or stop_and_fail() not keeping the stop's own failure.
TEST_CASE("Rainbow Astro Telescope Driver - a GOTO the mount never starts is stopped and kept",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    rig.mount.set_goto_start_delay(600s);
    REQUIRE(connect_paused_error(rig).empty());

    SECTION("far from the target: a far miss at the start check") {
        start_motion(rig, Motion::Goto);
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
        const std::string text = alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException);
        CHECK(contains(text, "did not start the GOTO; the driver stopped the mount"));
        CHECK(rig.sent(":Q#", 1));
    }
    SECTION("the mount moved since the last frame: that is no start") {
        // As after an AbortSlew: the last frame is from before the stop, and no poll has run since.
        rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -45.0);
        start_motion(rig, Motion::Goto);
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
        CHECK(contains(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException),
                       "did not start the GOTO; the driver stopped the mount"));
    }
    SECTION("no position read: settling past the start check bound") {
        start_motion(rig, Motion::Goto);
        rig.mount.go_silent(":GR#");
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
        CHECK(contains(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException),
                       "did not start the GOTO"));
    }
    SECTION("the link drops at the stop") {
        start_motion(rig, Motion::Goto);
        rig.mount.hang_up_on(":Q#");
        REQUIRE(step_parked(rig, [&] { return !d.get_connected(); }, 250ms));
        CHECK(contains(d.get_link_fault(), "Link to the mount lost"));
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp watch_motion() letting a GOTO run past its deadline, or keeping
// another text than the deadline's after its verified stop.
TEST_CASE("Rainbow Astro Telescope Driver - a GOTO past its deadline is stopped", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_preset(3, 9999);  // the deadline assumes 41.7 deg/s; the fake slews at 6.25 deg/s
    const double lst = rig.mount.motion().lst_hours();
    rig.mount.set_position(std::fmod(lst + 20.0, 24.0), -60.0);
    REQUIRE(connect_paused_error(rig).empty());
    d.slew_to_coordinates_async(std::fmod(lst + 4.0, 24.0), -60.0);
    REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    CHECK(contains(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException),
                   "did not end within"));
    CHECK_FALSE(rig.mount.goto_active());
}

// Falsified by: rainbowastro_telescope_driver.cpp stop_motion_wire_locked() not owing its :Q#, or
// note_driver_stop_verified() leaving a verified one owed.
TEST_CASE(
    "Rainbow Astro Telescope Driver - a failed GOTO's :Q# that is not verified is sent by the next Connect (#4029)",
    "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    const bool verified = GENERATE(false, true);
    CAPTURE(verified);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    rig.mount.set_goto_start_delay(600s);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, Motion::Goto);
    if (!verified) rig.mount.set_cl_override(true);  // the mount reads as moving for good
    REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    CHECK(rig.sent(":Q#", verified ? 1 : 3));
    rig.call_stepping([&] { d.set_connected(false); });
    rig.mount.set_cl_override(std::nullopt);
    const int stops = rig.mount.count(":Q#");
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == stops + (verified ? 0 : 1));
}

// #4146: nothing verified the stop, so Slewing raises it (after a link fault, which comes first) and the next Connect
// sends the stop again.
// Falsified by: rainbowastro_telescope_driver.cpp fail_stop_check_start() only logging, or get_slewing() raising the
// kept failure before the link fault.
TEST_CASE("Rainbow Astro Telescope Driver - a stop check that cannot start is raised after a link fault (#4146)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, Motion::Goto);
    REQUIRE(step_parked(rig, [&] { return rig.mount.count(":MS#") == 1; }));
    rig.mount.set_cl_override(true);  // the mount reads as moving
    const bool untyped = GENERATE(false, true);
    rainbow::seams_for_testing(d).stop_verify_spawn.set([untyped](std::function<void()>) -> std::thread {
        if (untyped) throw 7;
        throw std::runtime_error("no thread");
    });
    REQUIRE_NOTHROW(d.abort_slew());
    const std::string kept = alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException);
    CHECK(contains(kept, std::string("the stop is not verified, the stop check did not start (") +
                             (untyped ? "unknown exception)" : "no thread)")));

    check_fault_priority(rig, [&] { (void)d.get_slewing(); });

    rig.call_stepping([&] { d.set_connected(false); });
    rig.mount.set_cl_override(std::nullopt);
    const int stops = rig.mount.count(":Q#");
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == stops + 1);
}

// Falsified by: rainbowastro_telescope_driver.cpp abort_slew() starting no stop check when only an earlier stop is
// owed.
TEST_CASE("Rainbow Astro Telescope Driver - a second AbortSlew checks the stop that the first could not verify (#4029)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect();
    d.move_axis(0, 3.0 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    rig.mount.set_cl_override(true);  // the mount reads as moving for good
    d.abort_slew();
    REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    // The mount goes on moving with no GOTO, so the polls do not end the record of the stop. It moves before the
    // override ends: a poll that is under way then has not read it at rest.
    double dec = -60.0;
    for (const bool goto_shown : {true, false}) {
        if (!goto_shown) rig.mount.set_cl_override(std::nullopt);
        const int polls = rig.mount.count(":CL#");
        REQUIRE(rig.step_until(
            [&] {
                rig.mount.set_position(rig.mount.motion().ra_hours(), dec += 1.0);
                return rig.mount.count(":CL#") >= polls + 3;
            },
            250ms));
    }
    d.abort_slew();
    CHECK(d.get_slewing());
    REQUIRE(rig.step_until([&] { return !d.get_slewing(); }, 250ms));
    rig.call_stepping([&] { d.set_connected(false); });
    const int stops = rig.mount.count(":Q#");
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == stops);
}

// The poll is paused and the clock stands, so nothing verifies the stop before the Disconnect.
TEST_CASE("Rainbow Astro Telescope Driver - each :Q# that ends a motion is owed until it is verified (#4029)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    SECTION("Unpark during a Park") {
        start_motion(rig, Motion::Park);
        d.unpark();
    }
    SECTION("MoveAxis at rate 0 during a GOTO") {
        start_motion(rig, Motion::Goto);
        d.move_axis(0, 0.0);
    }
    SECTION("a GOTO whose body does not start") {
        rainbow::seams_for_testing(d).motion_spawn.set([](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
        CHECK(throws([&] { start_motion(rig, Motion::Goto); }));
    }
    REQUIRE(rig.mount.count(":Q#") == 1);
    d.set_connected(false);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == 2);
}

// #4122: a guide pulse is short and ends by itself. AbortSlew stops it and checks the stop, but the next Connect sends
// no stop for it: that could end a slew that another client started since. Any motion with the pulse still owes it, and
// so does a pulse whose turn-off did not go out. The status poll is paused, so no poll ends the record of the stop.
TEST_CASE("Rainbow Astro Telescope Driver - the next Connect sends no stop for a guide pulse alone (#4122)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    enum class With : std::uint8_t { Nothing, SecondAbort, Jog, OtherClientsGoto, TurnOffNotSent, MotionPastCheck };
    const auto with = GENERATE(With::Nothing, With::SecondAbort, With::Jog, With::OtherClientsGoto,
                               With::TurnOffNotSent, With::MotionPastCheck);
    CAPTURE(with);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    d.pulse_guide(2, 6000);  // East: :Me#
    REQUIRE(d.get_is_pulse_guiding());
    REQUIRE(rig.sent(":Me#"));
    if (with == With::Jog) d.move_axis(1, 0.8 * kSidereal);  // the guide preset, so it may run beside the pulse
    if (with == With::OtherClientsGoto) {
        rig.mount.set_cl_override(true);  // sent by the hand controller: only the status poll shows it
        rig.poll(1);
        REQUIRE(d.get_slewing());
    }
    if (with == With::TurnOffNotSent) {
        const FailingSends failing(":Qe#", 3);
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_is_pulse_guiding(); }); }));
    }
    if (with == With::MotionPastCheck) rig.mount.set_cl_override(true);
    d.abort_slew();
    CHECK(rig.sent(":Q#"));
    CHECK(d.get_slewing());  // the stop is checked, also when only a pulse ran
    if (with == With::SecondAbort) {
        d.abort_slew();
        CHECK(rig.sent(":Q#", 2));
        CHECK(d.get_slewing());
    }
    if (with == With::MotionPastCheck) {
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }));
    }
    rig.call_stepping([&] { d.set_connected(false); });
    rig.mount.set_cl_override(std::nullopt);
    const int stops = rig.mount.count(":Q#");
    rig.call_stepping([&] { d.set_connected(true); });
    const bool owed = with != With::Nothing && with != With::SecondAbort;
    CHECK(rig.mount.count(":Q#") == stops + (owed ? 1 : 0));
}

// The Park has just verified its stop of the GOTO when the client ends the Park, starts a MoveAxis and aborts that.
// The last AbortSlew cannot be sent.
TEST_CASE("Rainbow Astro Telescope Driver - a verified stop leaves the stop of a newer AbortSlew owed (#4029)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, Motion::Goto);
    std::atomic<bool> aborted{false};
    rainbow::seams_for_testing(d).motion.set([&](const char* where) {
        if (std::string_view(where) != "driver_stop_verified" || aborted.load()) return;
        const bool moved = !throws([&] {
            d.abort_slew();
            d.move_axis(1, 4 * kSidereal);
        });
        const FailingSends failing(":Q#", 1);
        aborted = moved && throws([&] { d.abort_slew(); });
    });
    d.park();
    REQUIRE(step_parked(rig, [&] { return aborted.load(); }, 250ms));
    d.set_connected(false);
    rainbow::seams_for_testing(d).motion.set({});
    REQUIRE(rig.mount.count(":Q#") == 2);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == 3);
}

// The mount goes on with a jog that is slower than the still tolerance, so the polls read it as at rest.
TEST_CASE("Rainbow Astro Telescope Driver - a :Q# that could not be sent is sent by the next Connect (#4029)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect();
    d.move_axis(0, kSidereal);
    REQUIRE(rig.sent(":Me#"));
    {
        FailingSends failing(":Q#", 1);
        CHECK(throws([&] { d.abort_slew(); }));
    }
    REQUIRE(rig.mount.count(":Q#") == 0);
    const int polls = rig.mount.count(":CL#");
    REQUIRE(rig.step_until([&] { return rig.mount.count(":CL#") >= polls + 4; }, 250ms));
    rig.call_stepping([&] { d.set_connected(false); });
    REQUIRE(rig.mount.count(":Q#") == 0);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == 1);
}

// A Park during a Park sends nothing. The client asked for that motion again, so an older stop is not for it.
TEST_CASE("Rainbow Astro Telescope Driver - a Park asked for again ends the stop owed for it (#4029)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const bool landed = GENERATE(false, true);
    CAPTURE(landed);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, Motion::Park);
    REQUIRE(step_parked(rig, [&] { return rig.mount.count(":MA#") == 1; }, 250ms));
    {
        FailingSends failing(":Q#", 1);
        CHECK(throws([&] { d.abort_slew(); }));
    }
    if (landed) {
        rig.mount.land_goto_now();
        REQUIRE(step_parked(rig, [&] { return d.get_at_park(); }, 250ms));
    }
    d.park();
    d.set_connected(false);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == 0);
}

// The clock stands, so the stop of the GOTO is not verified and the park slew has not gone out.
TEST_CASE("Rainbow Astro Telescope Driver - a Park asked for again keeps the unverified stop of the GOTO (#4029)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, Motion::Goto);
    d.park();
    REQUIRE(rig.sent(":Q#", 1));
    d.park();
    d.set_connected(false);
    REQUIRE(rig.mount.count(":MA#") == 0);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == 2);
}

// Falsified by: rainbowastro_telescope_driver.cpp park() not stopping a running GOTO before the park slew
// (run_pre_stop()), or run_pre_stop() going on to the park slew after its stop failed.
TEST_CASE("Rainbow Astro Telescope Driver - Park over a running GOTO stops it first",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    const double lst = rig.mount.motion().lst_hours();
    rig.mount.set_position(std::fmod(lst + 20.0, 24.0), -60.0);
    REQUIRE(connect_paused_error(rig).empty());
    d.slew_to_coordinates_async(std::fmod(lst + 4.0, 24.0), -60.0);
    REQUIRE(step_parked(rig, [&] { return rig.mount.goto_active(); }, 250ms));

    SECTION("the pre-stop verifies, then the park slew lands") {
        d.park();
        REQUIRE(step_parked(rig, [&] { return rig.mount.count(":MA#") == 1; }, 250ms));
        CHECK(rig.sent(":Q#", 1));
        rig.mount.land_goto_now();
        REQUIRE(step_parked(rig, [&] { return d.get_at_park(); }, 250ms));
    }
    SECTION("the pre-stop does not go out") {
        FailingSends failing(":Q#", 1000);
        d.park();
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_at_park(); }); }, 250ms));
        CHECK(contains(alpaca_error_message([&] { (void)d.get_at_park(); }, AlpacaError::DriverException),
                       "Park failed: "));
        CHECK(rig.mount.count(":MA#") == 0);
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp goto_tick() or home_tick() treating an unknown end code as an end,
// home_tick() mapping CH0 to anything but the RA failure, or landing a home search whose flag fell without a CH frame
// on anything but :GH#.
TEST_CASE("Rainbow Astro Telescope Driver - the GOTO and home end codes", "[rainbowastro][telescope][unit][4195]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());

    SECTION("an unknown GOTO end code waits for :CL# and the position") {
        start_motion(rig, Motion::Goto);
        rig.mount.inject(":MMX#");
        const int cl = rig.mount.count(":CL#");
        REQUIRE(step_parked(rig, [&] { return rig.mount.count(":CL#") >= cl + 2; }, 250ms));
        rig.mount.land_goto_now();
        REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }, 250ms));
        CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    }
    SECTION("CH0: the RA search failed") {
        rig.mount.set_home_outcome('0');
        d.find_home();
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_at_home(); }); }, 250ms));
        CHECK(alpaca_error_message([&] { (void)d.get_at_home(); }, AlpacaError::DriverException) ==
              "FindHome failed: the mount reports the RA home search failed");
        check_fault_priority(rig, [&] { (void)d.get_at_home(); });
    }
    SECTION("an unknown home end code: :GH# decides") {
        rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 6.0, 24.0), -10.0);  // a long search
        d.find_home();
        REQUIRE(step_parked(rig, [&] { return rig.mount.count(":AH#") >= 2; }, 250ms));  // :AH# read 1
        rig.mount.end_home_with('X');
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_at_home(); }); }, 250ms));
        CHECK(alpaca_error_message([&] { (void)d.get_at_home(); }, AlpacaError::DriverException) ==
              "FindHome failed: the home search ended without reaching home");
    }
    SECTION("no CH frame: :GH# found home") {
        rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 6.0, 24.0), -10.0);
        rig.mount.set_send_home_end(false);
        d.find_home();
        REQUIRE(step_parked(rig, [&] { return d.get_at_home(); }, 250ms));
    }
    SECTION("a mount that never starts the search") {
        rig.mount.set_rst_series(false);  // :Ch# and :GH# go unanswered and nothing moves
        d.find_home();
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_at_home(); }); }, 250ms));
        CHECK(alpaca_error_message([&] { (void)d.get_at_home(); }, AlpacaError::DriverException) ==
              "FindHome failed: the mount did not start the home search");
    }
    SECTION("the same, and the mount moved since the last frame") {
        rig.mount.set_rst_series(false);
        rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -45.0);
        d.find_home();
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_at_home(); }); }, 250ms));
        CHECK(alpaca_error_message([&] { (void)d.get_at_home(); }, AlpacaError::DriverException) ==
              "FindHome failed: the mount did not start the home search");
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp run_motion_body() letting an exception out of the body (a GOTO that
// would read Slewing true forever) instead of keeping it as the GOTO's failure.
TEST_CASE("Rainbow Astro Telescope Driver - an exception in a motion body is kept as its failure",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    const bool standard = GENERATE(true, false);
    rainbow::seams_for_testing(d).motion.set([standard](const char* where) {
        if (std::string_view(where) == "goto_body_tick") {
            if (standard) {
                throw std::runtime_error("injected");
            }
            throw 42;  // NOLINT(hicpp-exception-baseclass): a body must survive a non-std exception too
        }
    });
    start_motion(rig, Motion::Goto);
    REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    rainbow::seams_for_testing(d).motion.set({});
    CHECK(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException) ==
          (standard ? "SlewToCoordinatesAsync failed: injected" : "SlewToCoordinatesAsync failed"));
}

// Falsified by: rainbowastro_telescope_driver.cpp start_motion_body() leaving the claim, the watch and the hold in
// place when the body's thread does not start (Slewing would read true forever), or not stopping the mount the
// dispatch already moved.
TEST_CASE("Rainbow Astro Telescope Driver - a motion body that does not start stops the mount",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    rainbow::seams_for_testing(d).motion_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    const auto [ra, dec] = rig.meridian_target(-55.0);
    const bool stop_fails = GENERATE(false, true);
    std::optional<FailingSends> failing;
    if (stop_fails) {
        failing.emplace(":Q#", 1);
    }
    int code = 0;
    const std::string text = error_text([&] { d.slew_to_coordinates_async(ra, dec); }, &code);
    CHECK(code == AlpacaError::DriverException);
    CHECK(contains(text, "the motion could not start"));
    CHECK(contains(text, stop_fails ? "the stop failed" : "the mount was stopped"));
    CHECK_FALSE(d.get_slewing());
}

// ── Stops ───────────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp abort_slew(), unpark() or move_axis_stop_locked() reporting success
// for a :Q# that did not go out.
TEST_CASE("Rainbow Astro Telescope Driver - a stop that does not go out throws", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    int code = 0;

    SECTION("AbortSlew during a GOTO") {
        start_motion(rig, Motion::Goto);
        FailingSends failing(":Q#", 1);
        CHECK(contains(error_text([&] { d.abort_slew(); }, &code), "AbortSlew failed"));
        CHECK(code == AlpacaError::DriverException);
    }
    SECTION("MoveAxis(0) during a GOTO: its per-axis stop, then its :Q#") {
        start_motion(rig, Motion::Goto);
        {
            FailingSends failing(":Qe#", 1);
            CHECK(contains(error_text([&] { d.move_axis(0, 0.0); }, &code), "MoveAxis stop failed"));
        }
        {
            FailingSends failing(":Q#", 1);
            CHECK(contains(error_text([&] { d.move_axis(0, 0.0); }, &code), "MoveAxis stop failed"));
        }
        d.move_axis(0, 0.0);  // ends the GOTO with :Q# and a stop check
        REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }, 250ms));
        CHECK_FALSE(rig.mount.goto_active());
    }
    SECTION("Unpark during a park, and of a parked mount") {
        start_motion(rig, Motion::Park);
        {
            FailingSends failing(":Q#", 1);
            CHECK(contains(error_text([&] { d.unpark(); }, &code), "Unpark failed"));
        }
        start_motion(rig, Motion::Park);  // a no-op: the park is still in flight
        rig.mount.land_goto_now();
        REQUIRE(step_parked(rig, [&] { return d.get_at_park(); }, 250ms));
        CHECK(contains(error_text([&] { d.move_axis(1, 0.0); }, &code), "while the mount is parked"));
        CHECK(code == AlpacaError::InvalidWhileParked);
        {
            FailingSends failing(":CtA#", 1);
            CHECK(contains(error_text([&] { d.unpark(); }, &code), "Unpark failed"));
        }
        d.unpark();
        CHECK_FALSE(d.get_at_park());
    }
}

// ── PulseGuide failures ─────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp pulse_guide() leaving the earlier pulse's other-way move running,
// keeping the guide hold or the slot after a failed :RG# or move, or a pulse whose slot did not start leaving the axis
// moving (pulse_guide()'s catch block).
TEST_CASE("Rainbow Astro Telescope Driver - PulseGuide failures before the pulse runs",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    rig.connect();
    SECTION("an earlier pulse the other way is stopped first") {
        // The fake starts on the meridian, pierEast: north is :Mn#, south :Ms#.
        d.pulse_guide(0, 5000);  // North: :Mn#
        REQUIRE(rig.sent(":Mn#"));
        d.pulse_guide(1, 200);  // South: :Ms# after the Dec stop
        // Blind: wait for it (and the stop before it) before reading the log.
        REQUIRE(rig.sent(":Ms#"));
        const auto commands = rig.mount.commands();
        const int stop = index_of(commands, ":Qs#");
        CHECK(stop >= 0);
        CHECK(stop < index_of(commands, ":Ms#"));
    }
    SECTION("an earlier pulse's stop that does not go out") {
        d.pulse_guide(0, 5000);
        REQUIRE(rig.sent(":Mn#"));  // north on pierEast
        FailingSends failing(":Qs#", 1);
        CHECK(contains(error_text([&] { d.pulse_guide(1, 200); }), "the earlier pulse's stop"));
    }
    SECTION(":RG# or the move does not go out") {
        const bool select = GENERATE(true, false);
        CAPTURE(select);
        FailingSends failing(select ? ":RG#" : ":Me#", 1);
        int code = 0;
        const std::string text = error_text([&] { d.pulse_guide(2, 500); }, &code);
        CHECK(code == AlpacaError::DriverException);
        CHECK(contains(text, select ? "PulseGuide (:RG#) failed" : "PulseGuide failed"));
        CHECK_FALSE(d.get_is_pulse_guiding());  // the hold was given back
    }
    SECTION("the pulse slot does not start") {
        const bool stop_fails = GENERATE(false, true);
        const int direction = GENERATE(2, 0);  // East (RA slot), North (Dec slot)
        CAPTURE(stop_fails, direction);
        (direction == 2 ? rainbow::seams_for_testing(d).pulse_ra_spawn : rainbow::seams_for_testing(d).pulse_dec_spawn)
            .set([](std::function<void()>) -> std::thread { throw std::runtime_error("no thread"); });
        std::optional<FailingSends> failing;
        if (stop_fails) {
            failing.emplace(direction == 2 ? ":Qe#" : ":Qs#", 1);
        }
        const std::string text = error_text([&] { d.pulse_guide(direction, 500); });
        CHECK(contains(text, "PulseGuide could not time the pulse (no thread)"));
        CHECK(contains(text, stop_fails ? "; the stop failed" : "; the axis was stopped"));
        CHECK_FALSE(d.get_is_pulse_guiding());
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp run_pulse_body() going on after a turn-off or an :AT# read that
// met a lost link, or not putting back Tracking a turn-off dropped; set_shared_guide_rate() retiming a running pulse.
TEST_CASE("Rainbow Astro Telescope Driver - PulseGuide body failures and the Tracking put back",
          "[rainbowastro][telescope][unit][4195]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect_paused();
    SECTION("GuideRate is refused while the pulse runs") {
        d.pulse_guide(2, 2000);
        CHECK(error_code_of([&] { d.set_guide_rate_right_ascension(0.5 * 15.0411 / 3600.0); }) ==
              AlpacaError::InvalidOperation);
    }
    SECTION("the turn-off drops Tracking: it is turned back on") {
        rig.mount.set_axis_stop_drops_tracking(true);
        const int before = rig.mount.count(":CtA#");
        d.pulse_guide(2, 300);
        REQUIRE(step_parked(rig, [&] { return !d.get_is_pulse_guiding(); }, 100ms));
        CHECK(rig.sent(":CtA#", before + 1));
        CHECK(d.get_tracking());
    }
    SECTION("a failed turn-off is kept across a poll fault") {
        const FailingSends failing(":Qe#", 3);
        d.pulse_guide(2, 300);
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_is_pulse_guiding(); }); }));
        check_fault_priority(rig, [&] { (void)d.get_is_pulse_guiding(); });
    }
    SECTION("the link drops at the turn-off or at the :AT# after it") {
        const bool at_turn_off = GENERATE(true, false);
        CAPTURE(at_turn_off);
        FailingSends failing(at_turn_off ? ":Qe#" : ":AT#", 1, EPIPE);
        d.pulse_guide(2, 300);
        REQUIRE(step_parked(rig, [&] { return !d.get_connected(); }, 100ms));
        CHECK(contains(d.get_link_fault(), "Link to the mount lost"));
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp stop_axes_before_close_locked() dropping a turn-off that did not go
// out at Disconnect (it must stay owed as a relink stop), or the destructor letting the Disconnect's exception out.
TEST_CASE("Rainbow Astro Telescope Driver - a pulse's turn-off at Disconnect and in the destructor",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    SECTION("a turn-off that does not go out is owed to the next Connect") {
        d.pulse_guide(2, 5000);
        REQUIRE(rig.sent(":Me#"));
        {
            FailingSends failing(":Qe#", 1);
            d.set_connected(false);
        }
        const int stops = rig.mount.count(":Q#");
        rig.call_stepping([&] { d.set_connected(true); });  // the relink stop waits
        CHECK(d.get_connected());
        CHECK(rig.sent_exactly(":Q#", stops + 1));
    }
    SECTION("the destructor's Disconnect never throws") {
        d.pulse_guide(2, 5000);
        REQUIRE(rig.sent(":Me#"));
        rainbow::seams_for_testing(d).motion.set([](const char* where) {
            if (std::string_view(where) == "disconnect_before_axis_stop") {
                throw std::runtime_error("hook");
            }
        });
        CHECK_NOTHROW(rig.driver.reset());
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp stop_axes_before_close_locked() sending :Q# in place of the axis's
// own stop, or not reading Tracking back; disconnect_locked() restoring the preset before the stop.
TEST_CASE(
    "Rainbow Astro Telescope Driver - a Disconnect during a MoveAxis stops the axis, then restores Tracking "
    "and the preset (#3904)",
    "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    const bool tracking = GENERATE(true, false);
    CAPTURE(tracking);
    rig.mount.set_tracking(tracking);
    rig.mount.set_axis_stop_drops_tracking(true);
    rig.connect_paused();
    d.move_axis(0, 3.0 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    const std::size_t mark = rig.mount.commands().size();
    d.set_connected(false);
    REQUIRE(rig.sent(":Cu1=0020#"));  // the last command, blind
    std::vector<std::string> expected{":Qe#", ":Qw#", ":AT#"};
    if (tracking) expected.emplace_back(":CtA#");
    expected.emplace_back(":Cu1=0020#");
    CHECK(rig.commands_from(mark) == expected);
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
    CHECK(rig.mount.tracking() == tracking);
    rig.connect_paused();
    CHECK(rig.mount.count(":Q#") == 0);  // nothing owed
}

// Falsified by: rainbowastro_telescope_driver.cpp stop_axes_before_close_locked() recording no owed stop, or
// disconnect_locked() restoring the preset with a stop owed (20x on an axis that still jogs at 3x).
TEST_CASE(
    "Rainbow Astro Telescope Driver - a Disconnect whose MoveAxis stop is not confirmed owes it to the next "
    "Connect (#3904)",
    "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_axis_stop_drops_tracking(true);
    rig.connect_paused();
    d.move_axis(0, 3.0 * kSidereal);
    d.move_axis(1, 3.0 * kSidereal);
    REQUIRE(rig.sent(":M", 2));
    SECTION("the first axis's stop does not go out: the other axis still gets its own") {
        {
            FailingSends failing(":Qe#", 1);
            d.set_connected(false);
        }
        REQUIRE(rig.sent(":Qn#"));
        CHECK(rig.mount.jog_direction(Axis::Ra) == 1);
        CHECK(rig.mount.jog_direction(Axis::Dec) == 0);
    }
    SECTION("the mount does not answer behind the stops") {
        rig.mount.set_dark(true);
        d.set_connected(false);
        REQUIRE(rig.sent(":AT#"));
        rig.mount.set_dark(false);
        CHECK(rig.mount.jog_direction(Axis::Ra) == 1);
    }
    SECTION("Tracking does not go back on") {
        FailingSends failing(":CtA#", 1);
        d.set_connected(false);
    }
    CHECK_FALSE(d.get_connected());
    CHECK(rig.mount.count(":Cu1=0020#") == 0);
    const std::size_t mark = rig.mount.commands().size();
    rig.call_stepping([&] { d.set_connected(true); });
    const auto commands = rig.commands_from(mark);
    const int stop = index_of(commands, ":Q#");
    REQUIRE(stop >= 0);
    CHECK(index_of(commands, ":Cu1=0020#") > stop);
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
}

// Falsified by: rainbowastro_telescope_driver.cpp axis_stops_locked() leaving the poll's fault out: the blind stop
// goes to a mount known not to answer, and nothing would be owed (:AT# then costs one more timeout too).
TEST_CASE("Rainbow Astro Telescope Driver - a Disconnect from a mount whose poll fails owes the axis stop (#3904)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    rig.connect();
    const bool pulse = GENERATE(false, true);
    CAPTURE(pulse);
    if (pulse) {
        d.pulse_guide(2, 60000);
    } else {
        d.move_axis(0, 3.0 * kSidereal);
    }
    REQUIRE(rig.sent(":Me#"));
    rig.mount.set_dark(true);
    REQUIRE(rig.step_until([&] { return !d.get_link_fault().empty(); }));
    const std::size_t mark = rig.mount.commands().size();
    d.set_connected(false);
    REQUIRE(rig.sent(":Qw#"));
    CHECK(index_of(rig.commands_from(mark), ":AT#") == -1);
    rig.mount.set_dark(false);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.sent_exactly(":Q#", 1));
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
}

// Falsified by: rainbowastro_telescope_driver.cpp set_connected() taking the I/O lock uncounted for a Disconnect: the
// poll would send :GZ# and the rest of its tick before the axis stops.
TEST_CASE("Rainbow Astro Telescope Driver - a Disconnect's MoveAxis stop goes out between two poll reads (#3904)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.replace_driver(rig.mount.connection_info(20000));  // the held reply never times out
    TelescopeDriver& d = rig.d();
    rig.connect();
    d.move_axis(0, 3.0 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    rig.mount.hold_reply(":GA#");
    const int held = rig.mount.count(":GA#") + 1;
    REQUIRE(rig.step_until([&] { return rig.mount.count(":GA#") == held; }, 250ms));
    const std::size_t mark = rig.mount.commands().size();
    std::thread client([&] { d.set_connected(false); });
    const bool waiting = alpacacore::test::wait_until([&] { return rainbow::client_io_waiting_for_testing(d) > 0; });
    rig.mount.release_held();
    client.join();
    REQUIRE(waiting);
    CHECK(index_of(rig.commands_from(mark), ":Qe#") == 0);
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
}

// ── MoveAxis failures ───────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp start_jog_locked() going on after a preset write, a rate select or
// a move that did not go out (a lost link must throw NotConnected with no cap; a live one keeps the cap and throws
// the send's error), or leaving a running pulse's move on the axis.
TEST_CASE("Rainbow Astro Telescope Driver - MoveAxis sends that fail", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    SECTION("each send, on a live link and on a lost one") {
        const char* command = GENERATE(":Cu1=", ":RC#", ":Me#");
        const bool lost = GENERATE(false, true);
        CAPTURE(command, lost);
        FailingSends failing(command, 1, lost ? EPIPE : EHOSTUNREACH);
        int code = 0;
        const std::string text = error_text([&] { d.move_axis(0, 37.0 * kSidereal); }, &code);
        CHECK(code == (lost ? AlpacaError::NotConnected : AlpacaError::DriverException));
        CHECK_FALSE(text.empty());
    }
    SECTION("a running pulse on the axis is stopped first, or MoveAxis fails") {
        const bool stop_fails = GENERATE(false, true);
        CAPTURE(stop_fails);
        d.pulse_guide(2, 5000);
        REQUIRE(rig.sent(":Me#"));
        std::optional<FailingSends> failing;
        if (stop_fails) {
            failing.emplace(":Qe#", 1);
        }
        const std::string text = error_text([&] { d.move_axis(0, 37.0 * kSidereal); });
        if (stop_fails) {
            CHECK(contains(text, "the running pulse's stop"));
        } else {
            CHECK(text.empty());
            CHECK(rig.sent(":Qe#", 1));
            d.move_axis(0, 0.0);
        }
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp matching_preset_locked() writing a preset when another slot already
// holds the speed, or start_jog_locked() keeping a preset marked written once a write put its connect-time value back.
TEST_CASE("Rainbow Astro Telescope Driver - MoveAxis reuses a preset that holds the speed",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_preset(2, 50.0);  // the find preset at a centering-band speed
    rig.connect_paused();
    SECTION("another slot") {
        const int writes = static_cast<int>(rig.mount.preset_writes().size());
        d.move_axis(0, 50.0 * kSidereal);
        CHECK(static_cast<int>(rig.mount.preset_writes().size()) == writes);
        CHECK(rig.sent(":RM#"));
        d.move_axis(0, 0.0);
    }
    SECTION("a write that puts the connect-time value back") {
        const auto baseline = rainbow::rate_preset_for_testing(d, rainbow::RateSlot::Center);
        REQUIRE(baseline);
        d.move_axis(0, 37.0 * kSidereal);
        {
            FailingSends failing(":Cu1=", 1);
            d.move_axis(0, 0.0);  // the restore does not go out: the preset stays written
        }
        REQUIRE(rainbow::rate_preset_for_testing(d, rainbow::RateSlot::Center)->written);
        d.move_axis(0, baseline->baseline * kSidereal);
        CHECK_FALSE(rainbow::rate_preset_for_testing(d, rainbow::RateSlot::Center)->written);
        d.move_axis(0, 0.0);
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp restore_tracking_after_jogs_locked() not putting back the pre-jog
// Tracking a stop dropped, throwing on a live link's failed :CtA# (it is logged), or going on after a lost link;
// set_tracking() not making a Tracking write during a jog the state the jog's end puts back.
TEST_CASE("Rainbow Astro Telescope Driver - MoveAxis puts Tracking back after the jogs",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_axis_stop_drops_tracking(true);
    rig.connect_paused();
    d.move_axis(0, 37.0 * kSidereal);
    const int before = rig.mount.count(":CtA#");
    SECTION("put back") {
        d.move_axis(0, 0.0);
        CHECK(rig.sent(":CtA#", before + 1));
        CHECK(d.get_tracking());
    }
    SECTION("a Tracking write during the jog is what the jog's end puts back") {
        d.set_tracking(false);
        REQUIRE(rig.sent(":CtL#"));
        d.move_axis(0, 0.0);
        rig.poll(1);  // a read after the stop: a :CtA# the stop sent is in the log by now
        CHECK(rig.mount.count(":CtA#") == before);
        CHECK_FALSE(rig.mount.tracking());
        CHECK_FALSE(d.get_tracking());
    }
    SECTION("a :CtA# that does not go out is logged") {
        FailingSends failing(":CtA#", 1);
        CHECK_NOTHROW(d.move_axis(0, 0.0));
    }
    SECTION("a lost link at :AT# or :CtA#") {
        const char* command = GENERATE(":AT#", ":CtA#");
        CAPTURE(command);
        FailingSends failing(command, 1, EPIPE);
        CHECK(error_code_of([&] { d.move_axis(0, 0.0); }) == AlpacaError::NotConnected);
    }
}

namespace {

constexpr double kLimitedRate = 37.0 * kSidereal;

// A mount that ignores every stop: the driver's stops (:Qe#, :Qw#, :Q#, ...) go out and change nothing. The next
// client command can be made to fail beside it (fail_move_axis()).
class IgnoredStops {
public:
    IgnoredStops() {
        g_lost_sends.store(0);
        set_seam_command(g_lost_command, ":Q");
        alpacacore::util::send_syscall_for_testing().store(&failing_send);
    }
    ~IgnoredStops() {
        alpacacore::util::send_syscall_for_testing().store(nullptr);
        set_seam_command(g_lost_command, {});
        g_failing_sends.store(0);
        set_seam_command(g_failing_command, {});
    }
    IgnoredStops(const IgnoredStops&) = delete;
    IgnoredStops& operator=(const IgnoredStops&) = delete;

    int sent() const { return g_lost_sends.load(); }

    // `call`, whose `command` does not go out on a live link: the call fails.
    void fail(const char* command, const std::function<void()>& call) const {
        fail_next(command);
        CHECK(error_code_of(call) == AlpacaError::DriverException);
        REQUIRE(g_failing_sends.load() == 0);
    }

    // The next `command` does not go out.
    void fail_next(const char* command) const {
        set_seam_command(g_failing_command, command);
        g_failing_errno.store(EHOSTUNREACH);
        g_failing_sends.store(1);
    }

    // MoveAxis(0, rate), whose `command` does not go out: the jog runs on.
    void fail_move_axis(Rig& rig, double rate, const char* command) const {
        fail(command, [&] { rig.d().move_axis(0, rate); });
        REQUIRE(rig.d().get_connected());
        REQUIRE(rig.mount.jog_direction(Axis::Ra) != 0);
    }
};

// A MoveAxis on RA whose time limit has sent its stop, which the mount ignored: `failed` once the check gave up.
void run_into_ignored_limit(Rig& rig, const IgnoredStops& stops, bool failed) {
    REQUIRE(rig.step_until([&] { return failed ? throws([&] { return rig.d().get_slewing(); }) : stops.sent() > 0; },
                           250ms));
    REQUIRE(stops.sent() > 0);
    REQUIRE(rig.mount.jog_direction(Axis::Ra) != 0);
}

// Enough status polls for two of them to show the mount at rest.
void rest_through_polls(Rig& rig) {
    const int polls = rig.mount.count(":CL#");
    REQUIRE(rig.step_until([&] { return rig.mount.count(":CL#") >= polls + 4; }, 250ms));
}

}  // namespace

// #4029: a MoveAxis that cannot be sent gives the jog a new time limit, but does not verify the stop of the old one.
// Falsified by: rainbowastro_telescope_driver.cpp start_jog_locked() without its write to limit_stop_unverified_ (the
// renewals), or move_axis_stop_locked() ending the time limit before its stop went out (the stops).
TEST_CASE(
    "Rainbow Astro Telescope Driver - an ignored limit stop stays owed after a MoveAxis that cannot be sent (#4029)",
    "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    enum class Lost : std::uint8_t { Renewal, Stop, TwoRenewals, TwoStops, RenewalThenStop };
    const auto lost = GENERATE(Lost::Renewal, Lost::Stop, Lost::TwoRenewals, Lost::TwoStops, Lost::RenewalThenStop);
    const bool failed = GENERATE(false, true);
    CAPTURE(lost, failed);
    Rig rig;
    TelescopeDriver& d = rig.d();
    d.set_move_axis_time_limit(std::chrono::seconds(5));
    rig.connect();
    d.move_axis(0, kLimitedRate);
    REQUIRE(rig.sent(":Me#"));
    {
        const IgnoredStops stops;
        run_into_ignored_limit(rig, stops, failed);
        const auto renewal = [&] { stops.fail_move_axis(rig, kLimitedRate, ":Me#"); };
        const auto stop = [&] { stops.fail_move_axis(rig, 0.0, ":Qe#"); };
        if (lost == Lost::Stop || lost == Lost::TwoStops) stop();
        if (lost != Lost::Stop && lost != Lost::TwoStops) renewal();
        if (lost == Lost::TwoRenewals) renewal();
        if (lost == Lost::TwoStops || lost == Lost::RenewalThenStop) stop();
        rig.call_stepping([&] { d.set_connected(false); });
        REQUIRE(rig.mount.jog_direction(Axis::Ra) != 0);
    }
    REQUIRE(rig.mount.count(":Q#") == 0);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == 1);
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
}

// The next Connect sends no stop that nothing needs: a motion that another client started since would end.
// Falsified by: rainbowastro_telescope_driver.cpp start_jog_locked() without "limit_stop_unverified_[index] = false"
// (the renewal), limit_stop_unverified_locked() without its jog_[index] (the stop and the new limit), or
// start_jog_locked() setting limit_stop_unverified_ for a time limit that has not begun its stop (no limit).
TEST_CASE("Rainbow Astro Telescope Driver - no stop is owed once a MoveAxis was sent after an ignored one (#4029)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    enum class Then : std::uint8_t { Stop, Renewal, NewLimit, NoLimit };
    const auto then = GENERATE(Then::Stop, Then::Renewal, Then::NewLimit, Then::NoLimit);
    CAPTURE(then);
    Rig rig;
    TelescopeDriver& d = rig.d();
    d.set_move_axis_time_limit(std::chrono::seconds(5));
    rig.connect();
    d.move_axis(0, kLimitedRate);
    REQUIRE(rig.sent(":Me#"));
    {
        const IgnoredStops stops;
        if (then != Then::NoLimit) run_into_ignored_limit(rig, stops, true);
        stops.fail_move_axis(rig, kLimitedRate, ":Me#");
    }
    if (then == Then::Stop) {
        d.move_axis(0, 0.0);
        rest_through_polls(rig);  // nothing else checks this stop (#4396)
    }
    if (then == Then::Renewal) d.move_axis(0, kLimitedRate);
    if (then == Then::NewLimit) {
        REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    }
    rig.call_stepping([&] { d.set_connected(false); });
    REQUIRE(rig.mount.jog_direction(Axis::Ra) == 0);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == 0);
}

// #4396: the mount ignores the stop of the time limit, and then the one that the next command sends. The jog has ended
// for the driver, but it runs on at the mount.
// Falsified by: rainbowastro_telescope_driver.cpp without owe_second_limit_stop_locked() in move_axis_stop_locked()
// (Stop), take_over_axes_locked() (Goto, Park, Home) or stop_refused_cap() (CapNotStarted).
TEST_CASE("Rainbow Astro Telescope Driver - a second ignored stop after an ignored limit stop stays owed (#4396)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    enum class Then : std::uint8_t { Stop, Goto, Park, Home, CapNotStarted };
    const auto then = GENERATE(Then::Stop, Then::Goto, Then::Park, Then::Home, Then::CapNotStarted);
    const bool failed = GENERATE(false, true);
    const bool lost_link = GENERATE(false, true);
    CAPTURE(then, failed, lost_link);
    Rig rig;
    TelescopeDriver& d = rig.d();
    d.set_move_axis_time_limit(std::chrono::seconds(5));
    rig.mount.set_tracking(true);
    rig.connect();
    d.move_axis(0, kLimitedRate);
    REQUIRE(rig.sent(":Me#"));
    {
        const IgnoredStops stops;
        run_into_ignored_limit(rig, stops, failed);
        const int before = stops.sent();
        if (then == Then::Stop) d.move_axis(0, 0.0);
        // A slew stops the axis first, and is then refused.
        if (then == Then::Goto) {
            stops.fail(":Sr", [&] { d.slew_to_coordinates_async(rig.mount.motion().lst_hours(), -60.0); });
        }
        if (then == Then::Park) {
            stops.fail_next(":Sa");
            d.park();  // its body sends the slew
            REQUIRE(alpacacore::test::wait_until([] { return g_failing_sends.load() == 0; }));
            REQUIRE(alpacacore::test::wait_until([&] { return throws([&] { return d.get_slewing(); }); }));
        }
        if (then == Then::Home) stops.fail(":Ch#", [&] { d.find_home(); });
        // The jog runs on, and the driver stops it again because its new time limit does not start.
        if (then == Then::CapNotStarted) {
            rainbow::seams_for_testing(d).move_axis_cap_spawn.set(
                [](std::function<void()>) -> std::thread { throw std::runtime_error("x"); });
            stops.fail_move_axis(rig, kLimitedRate, ":Me#");
        }
        REQUIRE(stops.sent() > before);
        if (lost_link) {
            REQUIRE(rig.mount.drop_link());
            REQUIRE(rig.step_until([&] { return !d.get_connected(); }, 250ms));
        }
        rig.call_stepping([&] { d.set_connected(false); });
        REQUIRE(rig.mount.jog_direction(Axis::Ra) != 0);
    }
    REQUIRE(rig.mount.count(":Q#") == 0);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == 1);
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
}

// #4396: what ends the record of that second stop. A MoveAxis that the client ends before its limit makes none.
// Falsified by: rainbowastro_telescope_driver.cpp owe_second_limit_stop_locked() without the time of the stop (Rest) or
// without limit_stop_unverified_locked() (NoLimit), abort_slew() not checking a stop that is owed (Abort), or
// send_motion_locked() keeping the record (Goto). Jog holds the other side: a MoveAxis that went out ends no record, so
// start_jog_locked() calling relink_stop_.stop_sent() fails it.
TEST_CASE("Rainbow Astro Telescope Driver - a mount at rest or a new GOTO ends the owed second stop (#4396)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    enum class Then : std::uint8_t { Rest, Abort, Goto, NoLimit, Jog };
    const auto then = GENERATE(Then::Rest, Then::Abort, Then::Goto, Then::NoLimit, Then::Jog);
    CAPTURE(then);
    Rig rig;
    TelescopeDriver& d = rig.d();
    d.set_move_axis_time_limit(std::chrono::seconds(5));
    rig.mount.set_tracking(true);
    rig.connect();
    d.move_axis(0, kLimitedRate);
    REQUIRE(rig.sent(":Me#"));
    if (then != Then::NoLimit) {
        const IgnoredStops stops;
        run_into_ignored_limit(rig, stops, true);
        d.move_axis(0, 0.0);
        REQUIRE(rig.mount.jog_direction(Axis::Ra) != 0);
    }
    if (then == Then::Rest || then == Then::NoLimit) d.move_axis(0, 0.0);
    if (then == Then::Rest) rest_through_polls(rig);
    if (then == Then::Abort) {
        d.abort_slew();
        CHECK(d.get_slewing());  // the stop is checked, although the driver has no motion of its own
        REQUIRE(rig.step_until([&] { return !d.get_slewing(); }, 250ms));
    }
    if (then == Then::Goto) {
        d.slew_to_coordinates_async(rig.mount.motion().lst_hours(), -60.0);
        REQUIRE(rig.sent(":MS#"));
    }
    if (then == Then::Jog) {
        d.move_axis(0, kLimitedRate);
        d.move_axis(0, 0.0);
    }
    rig.call_stepping([&] { d.set_connected(false); });
    const int stops = rig.mount.count(":Q#");
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == stops + (then == Then::Jog ? 1 : 0));
}

// No poll ends the record of a stop that did not go out (#4029), and the second stop does not change that.
// Falsified by: rainbowastro_telescope_driver.cpp owe_second_limit_stop_locked() without its stop_owed().
TEST_CASE("Rainbow Astro Telescope Driver - a second stop after a limit stop keeps a lost AbortSlew owed (#4396)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    d.set_move_axis_time_limit(std::chrono::seconds(5));
    rig.connect();
    d.move_axis(0, kLimitedRate);
    REQUIRE(rig.sent(":Me#"));
    {
        const IgnoredStops stops;
        run_into_ignored_limit(rig, stops, true);
        stops.fail(":Q#", [&] { d.abort_slew(); });
    }
    d.move_axis(0, 0.0);
    rest_through_polls(rig);
    rig.call_stepping([&] { d.set_connected(false); });
    REQUIRE(rig.mount.count(":Q#") == 0);
    rig.call_stepping([&] { d.set_connected(true); });
    CHECK(rig.mount.count(":Q#") == 1);
}

// Falsified by: rainbowastro_telescope_driver.cpp keep_move_axis_cap_outcome() clearing the jog of a cap whose stop
// failed, read_cap_position() comparing the moving axis's own coordinate for a Dec jog, or stop_refused_cap() leaving
// the axis moving when the cap's slot does not start, or clearing jog_ without the owner's jog once its stop went out
// (a PulseGuide on the stopped axis would be refused).
TEST_CASE("Rainbow Astro Telescope Driver - the MoveAxis cap", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    d.set_move_axis_time_limit(std::chrono::seconds(5));
    rig.connect();
    SECTION("the cap stops a Dec jog") {
        d.move_axis(1, 37.0 * kSidereal);
        REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
        CHECK(contains(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException),
                       "the longest allowed"));
        CHECK(rig.sent(":Qs#", 1));
    }
    SECTION("the cap's stop fails: the error is kept, the jog stays") {
        d.move_axis(0, 37.0 * kSidereal);
        FailingSends failing(":Qe#", 1000);
        REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
        CHECK(contains(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException),
                       "the stop failed"));
    }
    SECTION("the cap's slot does not start") {
        const bool stop_fails = GENERATE(false, true);
        CAPTURE(stop_fails);
        rainbow::seams_for_testing(d).move_axis_cap_spawn.set(
            [](std::function<void()>) -> std::thread { throw std::runtime_error("x"); });
        std::optional<FailingSends> failing;
        if (stop_fails) {
            failing.emplace(":Qe#", 1);
        }
        const std::string text = error_text([&] { d.move_axis(0, 37.0 * kSidereal); });
        CHECK(contains(text, "the cap could not start"));
        CHECK(contains(text, stop_fails ? "the emergency stop failed" : "the axis was stopped"));
        failing.reset();
        if (stop_fails) {
            // The axis may still move: the jog stays, for jog_ and the owner.
            CHECK(error_code_of([&] { d.pulse_guide(2, 100); }) == AlpacaError::InvalidOperation);
        } else {
            CHECK_NOTHROW(d.pulse_guide(2, 100));
            CHECK(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
        }
    }
}

// ── PulseGuide and the motion owner's jogs (#3305) ──────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp start_jog_locked() not confirming its JogStart once the move went out
// (the owner's pending jog ends with the call, so a PulseGuide on the jogging axis goes through).
TEST_CASE("Rainbow Astro Telescope Driver - PulseGuide is refused on the jogging axis and accepted on the other",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    d.move_axis(1, 0.8 * kSidereal);  // the guide preset at its connect-time value, so the RA axis may pulse
    REQUIRE(rig.sent(":Mn#"));        // north on pierEast, where the fake starts
    int code = 0;
    CHECK(contains(error_text([&] { d.pulse_guide(0, 100); }, &code), "an axis MoveAxis is moving"));
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(rig.mount.count(":Mn#") == 1);
    CHECK(rig.mount.count(":Ms#") == 0);
    CHECK_NOTHROW(d.pulse_guide(2, 100));
    CHECK(rig.sent(":Me#"));
}

// Falsified by: rainbowastro_telescope_driver.cpp PulseGateChecks::check_tracking() not refusing at all; its test of
// pulse_turn_off_owed_ removed refuses the second pulse.
TEST_CASE("Rainbow Astro Telescope Driver - PulseGuide needs Tracking on, not during a pulse that runs (#3909)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.connect_paused();
    d.set_tracking(false);
    for (const int direction : {0, 1, 2, 3}) {
        CAPTURE(direction);
        int code = 0;
        CHECK(contains(error_text([&] { d.pulse_guide(direction, 100); }, &code), "while Tracking is false"));
        CHECK(code == AlpacaError::InvalidOperation);
    }
    CHECK(rig.mount.count(":RG#") == 0);
    CHECK_FALSE(d.get_is_pulse_guiding());

    d.set_tracking(true);
    d.pulse_guide(0, 100);
    d.set_tracking(false);  // stands for a mount that reads as not tracking while an axis moves
    CHECK_NOTHROW(d.pulse_guide(2, 100));
    CHECK(rig.sent(":Me#"));
    REQUIRE(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, std::chrono::milliseconds(50)));
}

// Falsified by: rainbowastro_telescope_driver.cpp end_jog_locked() not calling motion_owner_.cancel_jog(axis) (the
// owner keeps the jog the cap stopped, and refuses the PulseGuide with InvalidOperation).
TEST_CASE("Rainbow Astro Telescope Driver - PulseGuide is accepted on an axis the MoveAxis cap stopped",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    d.set_move_axis_time_limit(std::chrono::seconds(5));
    rig.connect();
    d.move_axis(1, 37.0 * kSidereal);
    REQUIRE(rig.sent(":Mn#", 1));  // north on pierEast, where the fake starts
    REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    REQUIRE(rig.sent(":Qs#", 1));
    CHECK_NOTHROW(d.pulse_guide(0, 100));
    CHECK(rig.sent(":Mn#", 2));
    CHECK(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
}

// Falsified by: rainbowastro_telescope_driver.cpp start_jog_locked()'s catch not confirming its JogStart (the owner
// drops the jog while jog_ and the cap still hold the axis, so the PulseGuide before the cap's stop goes through).
TEST_CASE("Rainbow Astro Telescope Driver - PulseGuide waits for the cap to stop a MoveAxis whose start failed",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    d.set_move_axis_time_limit(std::chrono::seconds(5));
    rig.connect();
    {
        FailingSends failing(":Me#", 1);  // a write failure on a live link: the error is the call's, the cap stays
        int code = 0;
        CHECK_FALSE(error_text([&] { d.move_axis(0, 37.0 * kSidereal); }, &code).empty());
        CHECK(code == AlpacaError::DriverException);
    }
    REQUIRE(d.get_slewing());
    CHECK(error_code_of([&] { d.pulse_guide(2, 100); }) == AlpacaError::InvalidOperation);
    REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    REQUIRE(rig.sent(":Qe#", 1));
    CHECK_NOTHROW(d.pulse_guide(2, 100));
    CHECK(rig.sent(":Me#", 1));
    CHECK(rig.step_until([&] { return !d.get_is_pulse_guiding(); }, 50ms));
}

// Falsified by: rainbowastro_telescope_driver.cpp take_over_axes_locked() clearing jog_ without the owner's jog once
// an axis's stop went out (the GOTO throws at the next axis's stop, before claim(Slew) clears the jogs, so the owner
// keeps the RA jog that :Qe# stopped and refuses PulseGuide East).
TEST_CASE("Rainbow Astro Telescope Driver - a GOTO whose second jog stop fails frees the axis it stopped",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    d.move_axis(0, 0.8 * kSidereal);  // both jogs at the guide preset, so either axis may pulse beside the other
    d.move_axis(1, 0.8 * kSidereal);
    REQUIRE(rig.sent(":Me#", 1));
    REQUIRE(rig.sent(":Mn#", 1));  // north on pierEast, where the fake starts
    const auto [ra, dec] = rig.meridian_target(-55.0);
    {
        FailingSends failing(":Qs#", 1);
        CHECK(contains(error_text([&] { d.slew_to_coordinates_async(ra, dec); }), "the stop of the running MoveAxis"));
    }
    CHECK(rig.sent(":Qe#", 1));
    CHECK(rig.mount.count(":MS#") == 0);
    CHECK(error_code_of([&] { d.pulse_guide(0, 100); }) == AlpacaError::InvalidOperation);  // Dec still jogs
    CHECK_NOTHROW(d.pulse_guide(2, 100));
    CHECK(rig.sent(":Me#", 2));
}

// ── Stop checks ─────────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp start_stop_check() letting a refused start out of AbortSlew or
// not keeping it for Slewing, run_stop_check() not resending :Q# while the mount still moves, not keeping a resend that
// failed for Slewing, not putting back the Tracking the stop dropped, or going on after a lost link;
// refuse_while_moving_locked() letting SetPark through during a GOTO.
TEST_CASE("Rainbow Astro Telescope Driver - the stop check after AbortSlew", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();
    start_motion(rig, Motion::Goto);
    REQUIRE(rig.sent(":MS#"));
    CHECK(error_code_of([&] { d.set_park(); }) == AlpacaError::InvalidOperation);
    SECTION("the check's slot does not start") {
        rainbow::seams_for_testing(d).stop_verify_spawn.set(
            [](std::function<void()>) -> std::thread { throw std::runtime_error("x"); });
        CHECK_NOTHROW(d.abort_slew());
        CHECK(contains(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException),
                       "the stop is not verified, the stop check did not start (x)"));
    }
    SECTION("the mount still moves: :Q# again, then verified with Tracking put back") {
        rig.mount.set_global_stop_drops_tracking(true);
        rig.mount.set_cl_override(true);
        const int tracking_on = rig.mount.count(":CtA#");
        d.abort_slew();
        REQUIRE(rig.step_until([&] { return rig.mount.count(":Q#") >= 2; }, 250ms));
        rig.mount.set_cl_override(std::nullopt);
        REQUIRE(rig.step_until([&] { return !d.get_slewing(); }, 250ms));
        CHECK(rig.sent(":CtA#", tracking_on + 1));
        CHECK(d.get_tracking());
    }
    SECTION("a resend that does not go out is kept") {
        rig.mount.set_cl_override(true);
        d.abort_slew();
        FailingSends failing(":Q#", 1000);
        REQUIRE(rig.step_until([&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
        CHECK(
            contains(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException), "AbortSlew"));
    }
    SECTION("a lost link at the check's :AT#, :CtA# or :CY#") {
        const char* command = GENERATE(":AT#", ":CtA#", ":CY#");
        CAPTURE(command);
        rig.mount.set_global_stop_drops_tracking(true);
        rainbow::set_status_poll_paused_for_testing(d, true);
        d.abort_slew();
        FailingSends failing(command, 1, EPIPE);
        REQUIRE(step_parked(rig, [&] { return !d.get_connected(); }, 250ms));
    }
}

namespace {

// Steps the clock until `done`, at most `limit`, also when no thread waits on it (step_until() gives up there): a stop
// check that was lost leaves only the hold's window to pass.
bool run_until(Rig& rig, const std::function<bool()>& done, std::chrono::seconds limit = 10s) {
    const auto end = rig.clock.now() + limit;
    while (!done() && rig.clock.now() < end) {
        rig.slots.wait_parked(rig.clock);
        rig.run_for(250ms);
    }
    return done();
}

}  // namespace

// Unpark and MoveAxis(axis, 0) start their stop check with no driver lock held, so a client's whole AbortSlew, the
// start of its own check included, can run first. The older check must not take the place of the newer one: the mount
// here ignores the stops and drops Tracking, and only the newer check sends :Q# again and turns Tracking back on.
TEST_CASE("Rainbow Astro Telescope Driver - an AbortSlew before an older stop check starts keeps its own check (#4057)",
          "[rainbowastro][telescope][unit][goto-safety][issue4057]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const bool unpark = GENERATE(true, false);  // else MoveAxis(axis, 0) over a GOTO
    CAPTURE(unpark);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_global_stop_drops_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 22.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, unpark ? Motion::Park : Motion::Goto);
    REQUIRE(step_parked(rig, [&] { return rig.mount.count(unpark ? ":MA#" : ":MS#") == 1; }));
    rig.mount.set_cl_override(true);
    const int stops = rig.mount.count(":Q#");
    std::atomic<bool> aborted{false};
    rainbow::seams_for_testing(d).motion.set([&](const char* where) {
        // On the caller's thread, with no driver lock held: the older check is armed, its slot not started.
        if (std::string_view(where) == "abort_before_verify" && !aborted.exchange(true)) d.abort_slew();
    });
    unpark ? d.unpark() : d.move_axis(0, 0.0);
    rainbow::seams_for_testing(d).motion.set({});
    REQUIRE(aborted.load());
    REQUIRE(rig.sent_exactly(":Q#", stops + 2));  // the caller's and the AbortSlew's
    CHECK(d.get_slewing());

    // The AbortSlew's check sends :Q# again, and Slewing stays true while the mount still reports motion.
    CHECK(run_until(rig, [&] { return rig.mount.count(":Q#") > stops + 2; }));
    CHECK(d.get_slewing());
    rig.mount.set_cl_override(std::nullopt);
    REQUIRE(run_until(rig, [&] { return !d.get_slewing(); }));
    CHECK(d.get_tracking());
    CHECK(rig.mount.tracking());
    CHECK(rig.mount.protocol_violations().empty());
}

// A MoveAxis(axis, 0) on an idle axis arms no check of its own, so it leaves the hold of a stop check that has not
// started: Slewing stays true while nothing has read that the mount stands still.
TEST_CASE("Rainbow Astro Telescope Driver - a MoveAxis stop before the stop check starts keeps Slewing true (#4057)",
          "[rainbowastro][telescope][unit][goto-safety][issue4057]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, Motion::Goto);
    REQUIRE(step_parked(rig, [&] { return rig.mount.count(":MS#") == 1; }));
    rig.mount.set_cl_override(true);
    std::atomic<bool> stopped{false};
    rainbow::seams_for_testing(d).motion.set([&](const char* where) {
        // On the AbortSlew caller's thread, with no driver lock held: the check is armed, its slot not started.
        if (std::string_view(where) == "abort_before_verify" && !stopped.exchange(true)) d.move_axis(1, 0.0);
    });
    d.abort_slew();
    rainbow::seams_for_testing(d).motion.set({});
    REQUIRE(stopped.load());
    CHECK(d.get_slewing());
    CHECK(error_code_of([&] { d.set_park(); }) == AlpacaError::InvalidOperation);
    rig.mount.set_cl_override(std::nullopt);
    REQUIRE(run_until(rig, [&] { return !d.get_slewing(); }));
    CHECK(rig.mount.protocol_violations().empty());
}

// ── The relink stop and the preset restore at the next Connect ──────────────────────────────────────────────────

namespace {

// A 3x jog (preset 1 written as 3) whose link drops: the next Connect owes :Q# and the preset restore.
void jog_then_lose_link(Rig& rig) {
    rig.connect();
    rig.d().move_axis(0, 3.0 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    REQUIRE(rig.mount.drop_link());
    REQUIRE(rig.step_until([&] { return !rig.d().get_connected(); }, 250ms));
}

std::string reconnect_error(Rig& rig) {
    std::string text;
    try {
        rig.call_stepping([&] { rig.d().set_connected(true); });
    } catch (const std::exception& e) {
        text = e.what();
    }
    UNSCOPED_INFO("reconnect: " << text);
    return text;
}

}  // namespace

// Falsified by: rainbowastro_telescope_driver.cpp run_relink_stop_locked() connecting after a :Q# that did not go out,
// after a lost link at its :CL#, after a cancelled Connect, or while the mount still moves (no resend, no fail);
// finish_connect_locked() connecting with a preset the driver changed and could not restore.
TEST_CASE("Rainbow Astro Telescope Driver - the relink stop and preset restore at the next Connect",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    jog_then_lose_link(rig);
    SECTION("the :Q# does not go out") {
        FailingSends failing(":Q#", 1);
        CHECK(contains(reconnect_error(rig), "the stop owed since the last session"));
        CHECK_FALSE(d.get_connected());
    }
    SECTION("the link drops at the check's :CL#") {
        FailingSends failing(":CL#", 1, EPIPE);
        CHECK(contains(reconnect_error(rig), "Link to the mount lost"));
    }
    SECTION("the mount still reports motion: :Q# again, then the Connect fails") {
        rig.mount.set_cl_override(true);
        CHECK(contains(reconnect_error(rig), "Failed to connect to Rainbow Astro mount: "));
        CHECK(rig.sent(":Q#", 2));
    }
    SECTION("one :CL# of the check gets no reply: the next one answers (#3371)") {
        rig.mount.go_silent(":CL#", 1);
        CHECK(reconnect_error(rig).empty());
        CHECK(d.get_connected());
    }
    SECTION("the preset restore does not go out") {
        FailingSends failing(":Cu1=", 1);
        CHECK(contains(reconnect_error(rig), "could not restore a speed preset"));
        CHECK(rig.mount.preset(1) == Catch::Approx(3.0));
    }
    SECTION("a Disconnect cancels the Connect during the check") {
        d.connect();
        REQUIRE(rig.sent(":Q#"));
        REQUIRE(rig.clock.wait_for_waiters(1, 5000ms));
        d.disconnect();
        REQUIRE(rig.step_until([&] { return !d.get_connecting(); }, 100ms));
        CHECK_FALSE(d.get_connected());
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp throw_reply_failure_locked() reading a Disconnect that cancels a
// connect exchange as a lost link (it must throw NotConnected with no link fault).
TEST_CASE("Rainbow Astro Telescope Driver - a Disconnect during a connect read cancels it",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.replace_driver(rig.mount.connection_info(3000));
    rainbow::set_status_poll_paused_for_testing(*rig.driver, true);
    rig.mount.go_silent(":CU0#");
    rig.driver->connect();
    REQUIRE(rig.sent(":CU0#"));
    rig.driver->disconnect();
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connecting(); }));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    (void)d;
}

// Falsified by: rainbowastro_telescope_driver.cpp restore_written_presets_locked() writing a preset back whose
// connect-time value is unknown, or rate_preset_for_testing() reporting a slot never read nor written.
TEST_CASE("Rainbow Astro Telescope Driver - a preset never read is left as the jog wrote it",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.override_reply(":CU1#", ":CU1=abcd#");
    REQUIRE(connect_paused_error(rig).empty());
    CHECK_FALSE(rainbow::rate_preset_for_testing(d, rainbow::RateSlot::Center).has_value());
    d.move_axis(0, 3.0 * kSidereal);
    REQUIRE(rig.sent(":Me#"));
    const auto writes = rig.mount.preset_writes().size();
    d.move_axis(0, 0.0);
    CHECK(rig.mount.preset_writes().size() == writes);  // nothing to put back
    CHECK_FALSE(rainbow::rate_preset_for_testing(d, rainbow::RateSlot::Center).has_value());
}

// ── The mount clock ─────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp read_mount_clock_locked() failing the Connect on a host clock write
// that did not go out (it must warn and keep the mount clock), or connecting over a lost link at that write.
TEST_CASE("Rainbow Astro Telescope Driver - a trusted connect's clock write that fails",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    alpacacore::util::ClientUtcWarning::set_host_synchronized_probe([] { return true; });
    SECTION("not sent: warned, connected") {
        FailingSends failing(":SG", 1);
        CHECK(connect_paused_error(rig).empty());
        CHECK(rig.mount.count(":SL") == 0);
    }
    SECTION("the link drops: the Connect fails") {
        FailingSends failing(":SG", 1, EPIPE);
        CHECK(contains(connect_paused_error(rig), "Link to the mount lost"));
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp write_mount_clock_locked() going on after a :SG, :SC or :SL that
// did not go out, accepting a clock that does not read back, or seeding UTCDate from an unconfirmed write.
TEST_CASE("Rainbow Astro Telescope Driver - a UTCDate write that fails", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    REQUIRE(connect_paused_error(rig).empty());
    const auto now = std::chrono::system_clock::now();
    SECTION("a write that does not go out") {
        const char* command = GENERATE(":SG", ":SC", ":SL");
        CAPTURE(command);
        FailingSends failing(command, 1);
        CHECK(contains(error_text([&] { d.set_utc_date(now); }), std::string("(") + command + ") failed"));
    }
    SECTION("the read back fails") {
        FailingSends failing(":GC#", 1);
        CHECK(contains(error_text([&] { d.set_utc_date(now); }), "UTCDate read back failed"));
    }
    SECTION("the mount does not take the time") {
        rig.mount.override_reply(":GC#", ":GC01/01/20#", 2);  // both date reads around :GL#
        CHECK(contains(error_text([&] { d.set_utc_date(now); }), "UTCDate was not confirmed"));
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp yield_to_stop() not letting a waiting AbortSlew through between a
// UTCDate write's exchanges (AbortSlew would wait out the whole clock write).
TEST_CASE("Rainbow Astro Telescope Driver - a UTCDate write yields to a waiting AbortSlew",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    REQUIRE(connect_paused_error(rig).empty());
    std::string write_error;
    std::string abort_error;
    std::thread writer;
    std::thread stopper;
    {
        GatedSend gate(":SG");
        writer =
            std::thread([&] { write_error = error_text([&] { d.set_utc_date(std::chrono::system_clock::now()); }); });
        REQUIRE(gate.wait_held());
        stopper = std::thread([&] { abort_error = error_text([&] { d.abort_slew(); }); });
        // The writer holds the I/O lock in the gated :SG, so the one client that waits for it is AbortSlew.
        CHECK(alpacacore::test::wait_until([&] { return rainbow::client_io_waiting_for_testing(d) == 1; }));
        gate.open();
        stopper.join();
        writer.join();
    }
    CHECK(abort_error.empty());
    CHECK(write_error.empty());
    REQUIRE(rig.sent(":Q#"));  // blind commands: wait for them before reading the log
    REQUIRE(rig.sent(":SC"));
    const auto commands = rig.mount.commands();
    const auto first = [&](std::string_view prefix) {
        const auto it =
            std::find_if(commands.begin(), commands.end(), [&](const std::string& c) { return c.starts_with(prefix); });
        return it - commands.begin();
    };
    CHECK(first(":Q#") > first(":SG"));
    CHECK(first(":Q#") < first(":SC"));
}

// #3986: a Sync that moves the :CG3# zero (by 100 degrees here) publishes the new zero with the :CY# angle read after
// it. A SideOfPier between the two reads keeps the pre-sync pair: the new zero with the old angle reads pierEast.
// Falsified by: rainbowastro_telescope_driver.cpp sync_to() storing dec_axis_offset_ before the :CY# read.
TEST_CASE("Rainbow Astro Telescope Driver - a Sync publishes the Dec-axis zero and angle together",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_sync_cg3_shift(100.0);
    const auto& model = rig.mount.motion();
    rig.mount.set_position(std::fmod(model.lst_hours() + 2.0, 24.0), 30.0);  // pierWest: :CY# 150, :CG3# 0
    REQUIRE(connect_paused_error(rig).empty());
    d.set_tracking(true);
    REQUIRE(d.get_side_of_pier() == 1);
    std::string sync_error;
    std::thread syncer;
    {
        GatedSend gate(":CY#");
        syncer = std::thread([&] {
            sync_error = error_text([&] { d.sync_to_coordinates(d.get_right_ascension(), d.get_declination()); });
        });
        CHECK(gate.wait_held());
        CHECK(d.get_side_of_pier() == 1);
        gate.open();
        syncer.join();
    }
    CHECK(sync_error.empty());
    CHECK(d.get_side_of_pier() == 1);
    CHECK(d.action("motionsafety", "").find("mechanical") != std::string::npos);
}

// #4018: the Sync near the pole reached the mount and moved the :CG3# zero (by 100 degrees here), and then the
// read-back failed. The zero and the axis angles from before it are dropped, so no poll puts the new :CY# angle with
// the old zero: SideOfPier and the Dec wire direction stay right, and the poll reads the zero again.
TEST_CASE("Rainbow Astro Telescope Driver - a Sync whose read-back fails drops the Dec-axis zero (#4018)",
          "[rainbowastro][telescope][unit][goto-safety]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_sync_cg3_shift(100.0);
    const auto& model = rig.mount.motion();
    rig.mount.set_position(std::fmod(model.lst_hours() - 2.0 + 24.0, 24.0), 85.0);  // pierEast: :CY# 85, :CG3# 0
    REQUIRE(connect_paused_error(rig).empty());
    d.set_tracking(true);
    REQUIRE(d.get_side_of_pier() == 0);
    const double ra = d.get_right_ascension();
    const double dec = d.get_declination();
    const int zeros = rig.mount.count(":CG3#");
    const auto sync = [&] { d.sync_to_coordinates(ra, dec); };
    SECTION(":GR# is not answered") {
        rig.mount.go_silent(":GR#", 1);
        CHECK(contains(error_text(sync), "read back (:GR#)"));
    }
    SECTION(":GD# is not answered") {
        rig.mount.go_silent(":GD#", 1);
        CHECK(contains(error_text(sync), "read back (:GD#)"));
    }
    SECTION("the position is not confirmed") {
        rig.mount.override_reply(":GD#", ":GD+80*00'00.0#", 1);
        CHECK(contains(error_text(sync), "was not confirmed"));
    }
    REQUIRE(rig.mount.count(":Ck") == 1);
    REQUIRE(rig.mount.count(":CG3#") == zeros);
    CHECK(d.action("motionsafety", "").find("mechanical") == std::string::npos);
    CHECK(d.get_side_of_pier() == 0);
    rig.poll(5);  // through one slow tick, which reads :CG3# and :CY#
    CHECK(rig.mount.count(":CG3#") == zeros + 1);
    CHECK(d.get_side_of_pier() == 0);  // with the old zero: 185 less 0, pierWest
    CHECK(d.action("motionsafety", "").find("mechanical") != std::string::npos);
    const int north = rig.mount.count(":Mn#");
    d.move_axis(1, 0.5);
    CHECK(rig.mount.wait_for_count(":Mn#", north + 1, std::chrono::seconds(2)));  // north on pierEast
    d.move_axis(1, 0.0);
}

// #3986: a UTCDate write straight after a Dec MoveAxis first reads the position. The time that read takes (1.5 s here)
// is part of the time since the client's UTC, so UTCDate and the mount clock are not late by it.
// Falsified by: rainbowastro_telescope_driver.cpp write_mount_clock_locked() taking `started` after
// end_dec_jog_watch_locked(): UTCDate reads 1.5 s late.
TEST_CASE("Rainbow Astro Telescope Driver - a UTCDate write counts the time of the position read after a Dec MoveAxis",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    REQUIRE(connect_paused_error(rig).empty());
    d.set_tracking(true);
    d.move_axis(1, 0.5);
    rig.clock.advance(1s);
    d.move_axis(1, 0.0);
    const auto written = std::chrono::sys_days{std::chrono::year{2026} / 12 / 24} + 10h;
    std::string write_error;
    std::thread writer;
    {
        GatedSend gate(":GD#");
        writer = std::thread([&] { write_error = error_text([&] { d.set_utc_date(written); }); });
        CHECK(gate.wait_held());
        rig.clock.advance(1500ms);
        gate.open();
        writer.join();
    }
    CHECK(write_error.empty());
    CHECK(d.get_utc_date() - written == 1500ms);
    const auto commands = rig.mount.commands();  // the local time: the mount's offset is in whole hours
    CHECK(std::ranges::any_of(commands,
                              [](const std::string& c) { return c.starts_with(":SL") && c.ends_with(":00:01#"); }));
}

// ── Events, Unpark, SetPark, the GOTO dispatch and landing ──────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp apply_events_locked() keeping an expected-MME token past its window
// (a later GOTO's real MME would be eaten), or taking a CH for a search the driver did not start.
TEST_CASE("Rainbow Astro Telescope Driver - event tokens and events for motion the driver did not start",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();
    SECTION("an MME the stop never sent") {
        rig.mount.set_stop_sends_mme(false);
        start_motion(rig, Motion::Goto);
        REQUIRE(rig.step_until([&] { return rig.mount.goto_active(); }));
        d.abort_slew();
        REQUIRE(rig.step_until([&] { return !d.get_slewing(); }, 250ms));
        rig.run_for(3s);  // past kExpectedMmeWindow: the token is dropped
        rig.mount.inject(":MME#", FakeRainbowAstroMount::When::Now);
        rig.run_for(2s);
        CHECK_FALSE(d.get_slewing());
    }
    SECTION("a homing end with no search") {
        rig.mount.inject(":CH1#", FakeRainbowAstroMount::When::Now);
        rig.run_for(2s);
        CHECK_FALSE(d.get_at_home());
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp unpark() keeping the expected-MME token of a park stop that did not
// go out, or ending the park anyway.
TEST_CASE("Rainbow Astro Telescope Driver - Unpark over a Park whose stop does not go out",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 22.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    d.park();
    REQUIRE(step_parked(rig, [&] { return rig.mount.count(":MA#") == 1; }, 250ms));
    FailingSends failing(":Q#", 1);
    CHECK(contains(error_text([&] { d.unpark(); }), "Unpark failed"));
    CHECK(d.get_slewing());
}

// Falsified by: rainbowastro_telescope_driver.cpp set_park() storing a park position from a frame with no Alt/Az.
TEST_CASE("Rainbow Astro Telescope Driver - SetPark needs the Alt/Az", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.override_reply(":GA#", ":GAxyz#");
    REQUIRE(connect_paused_error(rig).empty());
    CHECK(contains(error_text([&] { rig.d().set_park(); }), "has not reported its altitude"));
}

// Falsified by: rainbowastro_telescope_driver.cpp take_over_axes_locked() starting the GOTO over a pulse whose stop
// did not go out, or dispatch_goto_locked() reading a target send that met a lost link as a refused target.
TEST_CASE("Rainbow Astro Telescope Driver - a GOTO dispatch that fails", "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    const auto [ra, dec] = rig.meridian_target(-55.0);
    SECTION("the running pulse's stop does not go out") {
        d.pulse_guide(2, 5000);
        REQUIRE(rig.sent(":Me#"));
        FailingSends failing(":Qe#", 1);
        CHECK(
            contains(error_text([&] { d.slew_to_coordinates_async(ra, dec); }), "the stop of the running PulseGuide"));
        CHECK(rig.mount.count(":MS#") == 0);
    }
    SECTION("the link drops at the target") {
        FailingSends failing(":Sr", 1, EPIPE);
        CHECK(error_code_of([&] { d.slew_to_coordinates_async(ra, dec); }) == AlpacaError::NotConnected);
        CHECK(rig.mount.count(":MS#") == 0);
    }
}

// Falsified by: rainbowastro_telescope_driver.cpp goto_tick() not taking a moved position as the GOTO's start when
// the mount never reports slewing (it would stop the GOTO as never started).
TEST_CASE("Rainbow Astro Telescope Driver - a GOTO the mount never reports is started by its position",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_cl_override(false);
    rig.mount.set_send_goto_end(false);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, Motion::Goto);
    // With no :CL1# and no MM end the GOTO runs to its deadline; without the position as start evidence the start
    // check would stop it at once as a GOTO the mount never started.
    REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    const std::string text = error_text([&] { (void)d.get_slewing(); });
    CHECK(contains(text, "did not end within"));
    CHECK_FALSE(contains(text, "did not start"));
}

// Falsified by: rainbowastro_telescope_driver.cpp land_motion() going on after a lost link at the landing's :CtA# or
// at Park's :CtL#.
TEST_CASE("Rainbow Astro Telescope Driver - a link lost at the landing's Tracking write",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    rig.mount.set_tracking(!park);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, park ? Motion::Park : Motion::Goto);
    if (!park) {
        rig.mount.override_reply(":AT#", ":AT0#", 1);
    }
    REQUIRE(step_parked(rig, [&] { return rig.mount.count(park ? ":MA#" : ":MS#") == 1; }, 250ms));
    FailingSends failing(park ? ":CtL#" : ":CtA#", 1, EPIPE);
    rig.mount.land_goto_now();
    REQUIRE(step_parked(rig, [&] { return !d.get_connected(); }, 250ms));
    CHECK(contains(d.get_link_fault(), "Link to the mount lost"));
}

// Falsified by: rainbowastro_telescope_driver.cpp start_jog_locked() moving one axis at a jog speed while a PulseGuide
// on the other axis uses the guide speed (the global rate select would retime the pulse).
TEST_CASE("Rainbow Astro Telescope Driver - MoveAxis at another speed is refused during a pulse on the other axis",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    rig.mount.set_tracking(true);  // PulseGuide needs it
    TelescopeDriver& d = rig.d();
    REQUIRE(connect_paused_error(rig).empty());
    d.pulse_guide(0, 5000);  // North: the Dec axis at the guide speed (:Mn# on pierEast, where the fake starts)
    REQUIRE(rig.sent(":Mn#"));
    int code = 0;
    CHECK(contains(error_text([&] { d.move_axis(0, 37.0 * kSidereal); }, &code), "a PulseGuide on the other axis"));
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(rig.mount.count(":Me#") == 0);
}

// Falsified by: rainbowastro_telescope_driver.cpp pulse_guide() letting a pulse start while a MoveAxis drives the other
// axis through another speed preset (the pulse's :RG# would retime that jog).
TEST_CASE(
    "Rainbow Astro Telescope Driver - PulseGuide is refused while a MoveAxis drives the other axis at another speed",
    "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    REQUIRE(connect_paused_error(rig).empty());
    d.move_axis(0, 37.0 * kSidereal);  // RA through a speed preset that is not the guide preset
    REQUIRE(rig.sent(":Me#"));
    const int selects = rig.mount.count(":RG#");
    int code = 0;
    CHECK(contains(error_text([&] { d.pulse_guide(0, 100); }, &code),
                   "PulseGuide is not allowed while a MoveAxis drives the other axis at another speed"));
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK_FALSE(d.get_is_pulse_guiding());
    CHECK(rig.mount.count(":RG#") == selects);
    CHECK(rig.mount.count(":Ms#") == 0);
    CHECK(rig.mount.count(":Mn#") == 0);
    CHECK(rig.mount.jog_direction(Axis::Ra) == 1);
    CHECK(rig.mount.jog_direction(Axis::Dec) == 0);
    CHECK(rig.mount.protocol_violations().empty());
}

// ── Park and Unpark ─────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp unpark() not starting the stop check after the :Q# that ends a park
// in flight (Slewing would not follow the stop, or would never end).
TEST_CASE("Rainbow Astro Telescope Driver - Unpark during a Park stops it with :Q# and a stop check",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 22.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    d.park();
    REQUIRE(step_parked(rig, [&] { return rig.mount.count(":MA#") == 1; }, 250ms));
    const int stops = rig.mount.count(":Q#");
    d.unpark();
    REQUIRE(rig.sent(":Q#", stops + 1));
    CHECK_FALSE(d.get_at_park());
    CHECK(d.get_slewing());  // the stop check runs
    // The mount still reports motion: the stop check sends :Q# again, then verifies once the motion ends.
    rig.mount.set_cl_override(true);
    REQUIRE(step_parked(rig, [&] { return rig.mount.count(":Q#") >= stops + 2; }, 250ms));
    rig.mount.set_cl_override(std::nullopt);
    REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }, 250ms));
    CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    CHECK_FALSE(d.get_at_park());
    CHECK_FALSE(rig.mount.goto_active());
    CHECK(rig.mount.count(":CtL#") == 0);  // the park never reached its Tracking-off step
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: rainbowastro_telescope_driver.cpp abort_slew() not ending the motion it stops
// (end_all_motion_locked()): the Park body would go on to its :Sa, :Sz and :MA#.
TEST_CASE("Rainbow Astro Telescope Driver - a Park that an AbortSlew ends before its body runs sends no park slew",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 22.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    std::atomic<bool> aborted{false};
    rainbow::seams_for_testing(d).motion.set([&](const char* where) {
        // On the Park caller's thread, with no driver lock held: the Park is claimed, its body not started.
        if (std::string_view(where) == "goto_before_start" && !aborted.exchange(true)) {
            d.abort_slew();
        }
    });
    d.park();
    REQUIRE(aborted.load());
    REQUIRE(rig.sent(":Q#"));
    REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }, 250ms));
    rainbow::seams_for_testing(d).motion.set({});
    CHECK_FALSE(throws([&] { return d.get_slewing(); }));
    CHECK_FALSE(d.get_at_park());
    rig.poll(1);  // a read after the body ended: a park slew it sent is in the log by now
    CHECK(rig.mount.count(":Sa") == 0);
    CHECK(rig.mount.count(":MA#") == 0);
    CHECK_FALSE(rig.mount.goto_active());
    CHECK(rig.mount.protocol_violations().empty());
}

// ── A GOTO the mount runs that the driver did not start ─────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp refuse_while_goto_locked() not refusing while the frame reports the
// mount's own GOTO (:CL1# with no driver GOTO): the driver's GOTO would go out over it.
// Also: run_pre_stop() going on past a pre-stop an AbortSlew ended (the driver_stop_verified hook would run).
TEST_CASE(
    "Rainbow Astro Telescope Driver - a GOTO given elsewhere refuses a GOTO and FindHome, and Park stops it first",
    "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    REQUIRE(connect_paused_error(rig).empty());
    rig.mount.set_cl_override(true);  // a GOTO from the hand controller
    rig.poll(1);
    REQUIRE(d.get_slewing());

    SECTION("the driver's GOTO and FindHome are refused") {
        const auto [ra, dec] = rig.meridian_target(-55.0);
        int code = 0;
        CHECK(contains(error_text([&] { d.slew_to_coordinates_async(ra, dec); }, &code),
                       "SlewToCoordinatesAsync is not allowed while the mount runs a GOTO it was given elsewhere (hand "
                       "controller or another program)"));
        CHECK(code == AlpacaError::InvalidOperation);
        CHECK(contains(error_text([&] { d.find_home(); }, &code),
                       "FindHome is not allowed while the mount runs a GOTO it was given elsewhere"));
        CHECK(code == AlpacaError::InvalidOperation);
        CHECK(rig.mount.count(":Sr") == 0);
        CHECK(rig.mount.count(":MS#") == 0);
        CHECK(rig.mount.count(":Ch#") == 0);
    }
    SECTION("an AbortSlew during the Park's pre-stop ends the Park before its slew") {
        std::atomic<bool> after_pre_stop{false};  // run_pre_stop() returned true: the Park went on past its stop
        rainbow::seams_for_testing(d).motion.set([&after_pre_stop](const char* where) {
            if (std::string_view(where) == "driver_stop_verified") after_pre_stop = true;
        });
        d.park();
        REQUIRE(rig.sent(":Q#"));                        // the pre-stop
        REQUIRE(rig.clock.wait_for_waiters(1, 5000ms));  // the body waits for its first stop read
        rig.mount.set_cl_override(std::nullopt);
        d.abort_slew();
        REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }, 250ms));
        CHECK_FALSE(throws([&] { return d.get_slewing(); }));
        CHECK_FALSE(d.get_at_park());
        rig.poll(1);  // a read after the body ended: a park slew it sent is in the log by now
        rainbow::seams_for_testing(d).motion.set({});
        CHECK_FALSE(after_pre_stop.load());  // the unverified pre-stop ends the Park in run_pre_stop()
        CHECK(rig.mount.count(":Sa") == 0);
        CHECK(rig.mount.count(":MA#") == 0);
    }
    CHECK(rig.mount.protocol_violations().empty());
}

// ── The slew deadline ───────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_telescope_driver.cpp start_alt_az_goto() not taking the distance from the frame's Alt/Az
// (the deadline would be the kMaxSlewDuration cap, 300 s).
TEST_CASE("Rainbow Astro Telescope Driver - an Alt/Az slew's deadline comes from its distance",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(false);
    rig.mount.set_send_goto_end(false);  // with :CL# held at 1 below, the GOTO never ends for the driver
    REQUIRE(connect_paused_error(rig).empty());
    // The connect's frame carries the Alt/Az (the seed reads :GA# and :GZ#).
    const double altitude = d.get_altitude();
    const double azimuth = d.get_azimuth();
    constexpr double kTargetAltitude = 40.0;
    constexpr double kTargetAzimuth = 170.0;
    const double distance =
        alpacacore::util::angular_separation_arcsec(azimuth, altitude, kTargetAzimuth, kTargetAltitude) / 3600.0;
    const auto budget = alpacacore::util::slew_time_budget(distance, 1500.0 * kSidereal);  // the fake's CU3
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(budget).count();
    REQUIRE(seconds < 300);

    rig.mount.set_cl_override(true);
    d.slew_to_alt_az_async(kTargetAltitude, kTargetAzimuth);
    REQUIRE(step_parked(rig, [&] { return rig.mount.count(":Q#") >= 1; }, 250ms));  // the deadline's stop
    rig.mount.set_cl_override(std::nullopt);
    REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }, 250ms));
    CHECK(alpaca_error_message([&] { (void)d.get_slewing(); }, AlpacaError::DriverException) ==
          "SlewToAltAzAsync failed: the slew did not end within " + std::to_string(seconds) +
              " s; the driver stopped the mount");
    CHECK(rig.mount.protocol_violations().empty());
}

// #3371: the stop check of a GOTO past its deadline read :CL#, and an AbortSlew, a Disconnect or a lost link ends the
// motion before the check reads the position: the body sends nothing more. A lost link comes twice: LostLink is dead
// but no exchange has noticed, and NotedLoss met a poll's exchange, which ended the session's work.
// Falsified by: rainbowastro_telescope_driver.cpp read_motion_position() without the owns_motion_locked() check (the
// body asks :GR# for a motion that is no longer its own).
TEST_CASE("Rainbow Astro Telescope Driver - a GOTO's stop check ends once the motion is not its own (#3371)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    enum class Ends : std::uint8_t { AbortSlew, Disconnect, LostLink, NotedLoss };
    const auto by = GENERATE(Ends::AbortSlew, Ends::Disconnect, Ends::LostLink, Ends::NotedLoss);
    CAPTURE(by);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() + 23.0, 24.0), -50.0);
    rig.mount.set_goto_start_delay(600s);  // the GOTO never starts, so the driver stops it
    REQUIRE(connect_paused_error(rig).empty());
    std::atomic<bool> taken{false};
    std::atomic<int> asked{-1};
    std::thread closer;
    rainbow::seams_for_testing(d).motion.set([&](const char* where) {
        if (std::string_view(where) != "driver_stop_read_position" || taken.exchange(true)) return;
        if (by == Ends::LostLink) {
            (void)rig.mount.drop_link();
            (void)alpacacore::test::wait_until([&] { return !d.get_connected(); });
        } else if (by == Ends::NotedLoss) {
            rig.mount.hang_up_on(":");  // whatever the tick sends first
            (void)rainbow::poll_status_tick_for_testing(d, 1);
        } else if (by == Ends::Disconnect) {
            closer = std::thread([&] { d.set_connected(false); });
            (void)alpacacore::test::wait_until([&] { return !d.get_connected(); });
        } else {
            d.abort_slew();
        }
        asked = rig.mount.count(":GR#");
    });
    start_motion(rig, Motion::Goto);
    REQUIRE(step_parked(rig, [&] { return asked.load() >= 0; }, 250ms));
    if (closer.joinable()) closer.join();
    rig.slots.wait_parked(rig.clock, 5s);  // the body has returned; a stop check of AbortSlew waits on the clock
    rainbow::seams_for_testing(d).motion.set({});
    CHECK(rig.mount.count(":GR#") == asked.load());
    CHECK(d.get_connected() == (by == Ends::AbortSlew));
    if (by == Ends::AbortSlew) {
        REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }));  // no "never started" failure is kept
    }
}

// #3371: a :CL# with no reply says nothing about the motion. One is passed over; when none answers, the stop is not
// verified.
// Falsified by: rainbowastro_telescope_driver.cpp read_slewing_locked() returning false for a :CL# with no reply (the
// stop reads as verified, and Slewing raises nothing).
TEST_CASE("Rainbow Astro Telescope Driver - a stop check takes no answer from a silent :CL# (#3371)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    const int silent = GENERATE(1, -1);
    CAPTURE(silent);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, Motion::Goto);
    REQUIRE(step_parked(rig, [&] { return rig.mount.goto_active(); }));
    rig.slots.wait_parked(rig.clock, 5s);
    rig.mount.go_silent(":CL#", silent);
    d.abort_slew();
    if (silent == 1) {
        REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }));
    } else {
        REQUIRE(step_parked(rig, [&] { return throws([&] { return d.get_slewing(); }); }));
    }
    CHECK(d.get_connected());
}

// #3371: IsPulseGuiding stays true until the turn-off went out, also when the pulse's hold is over before the body
// gets there.
// Falsified by: rainbowastro_telescope_driver.cpp get_is_pulse_guiding() without pulse_slot_[0].running() (East) or
// pulse_slot_[1].running() (North).
TEST_CASE("Rainbow Astro Telescope Driver - IsPulseGuiding waits for a late turn-off (#3371)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const int direction = GENERATE(0, 2);
    CAPTURE(direction);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    std::atomic<bool> held{false};
    std::atomic<bool> go{false};
    rainbow::seams_for_testing(d).motion.set([&](const char* where) {
        if (std::string_view(where) != "pulse_before_turn_off") return;
        held = true;
        (void)alpacacore::test::wait_until([&] { return go.load(); });
    });
    d.pulse_guide(direction, 500);
    REQUIRE(step_parked(rig, [&] { return held.load(); }, 100ms));
    rig.clock.advance(10s);  // well past the hold
    CHECK(d.get_is_pulse_guiding());
    go = true;
    REQUIRE(step_parked(rig, [&] { return !d.get_is_pulse_guiding(); }, 100ms));
    CHECK(rig.sent(direction == 0 ? ":Qn#" : ":Qe#"));
}

// #3371: the :AT# after a stop does not answer. After a stop of an idle mount Tracking is left as it is; after a jog
// it is written back.
// Falsified by: rainbowastro_telescope_driver.cpp keep_tracking_after_stop_locked() dropping `!at.ok()` (:CtA# goes
// out on an unread mode), or restore_tracking_after_jogs_locked() dropping `at.ok()` (nothing is written back).
TEST_CASE("Rainbow Astro Telescope Driver - Tracking after a stop whose :AT# does not answer (#3371)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const bool jog = GENERATE(false, true);
    CAPTURE(jog);
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    if (jog) d.move_axis(1, 3.0 * kSidereal);
    const int writes = rig.mount.count(":CtA#");
    rig.mount.go_silent(":AT#", 1);
    d.move_axis(1, 0.0);
    CHECK(rig.sent_exactly(":CtA#", writes + (jog ? 1 : 0)));
    CHECK(d.get_tracking());
}

// #3371: a poll that runs while a Park stops the running GOTO reads that GOTO's motion. The Park is not on the wire
// yet, so the reading says nothing about it.
// Falsified by: rainbowastro_telescope_driver.cpp note_frame_published_locked() without `dispatch_seq == 0` (the old
// GOTO's :CL1 counts as the Park's start, and the :CL0 before the Park moves as its end).
TEST_CASE("Rainbow Astro Telescope Driver - a poll during a Park's pre-stop does not count for the Park (#3371)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    REQUIRE(connect_paused_error(rig).empty());
    start_motion(rig, Motion::Goto);
    REQUIRE(step_parked(rig, [&] { return rig.mount.goto_active(); }));
    std::atomic<bool> polled{false};
    rainbow::seams_for_testing(d).motion.set([&](const char* where) {
        if (std::string_view(where) != "driver_stop_read_position" || polled.exchange(true)) return;
        rig.mount.set_cl_override(true);
        (void)rainbow::poll_status_tick_for_testing(d, 1);
        rig.mount.set_cl_override(std::nullopt);
        rig.mount.set_send_goto_end(false);  // the end is then read from :CL# alone
        rig.mount.set_goto_start_delay(1s);
    });
    d.park();
    REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }));
    rainbow::seams_for_testing(d).motion.set({});
    REQUIRE(polled.load());
    CHECK(d.get_at_park());
}

// #3371: a poll read :CL1 before a GOTO went out and publishes after it (B.4). The sample is older than the GOTO.
// Falsified by: rainbowastro_telescope_driver.cpp note_frame_published_locked() without `cl_seq <= dispatch_seq` (the
// old :CL1 counts as the GOTO's start, and the :CL0 before it moves as its end).
TEST_CASE("Rainbow Astro Telescope Driver - a poll sampled before a GOTO does not count for it (#3371)",
          "[rainbowastro][telescope][unit]") {
    const alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(120));
    Rig rig;
    rig.replace_driver(rig.mount.connection_info(5000));  // longer than the reply is held
    TelescopeDriver& d = rig.d();
    rig.mount.set_tracking(true);
    rig.connect();
    rig.mount.set_send_goto_end(false);
    rig.mount.set_goto_start_delay(1s);
    const int before = rig.mount.count(":CL#");
    rig.mount.set_cl_override(true);
    rig.mount.hold_reply(":CL#");
    rig.clock.advance(1s);
    REQUIRE(rig.sent(":CL#", before + 1));
    rig.mount.set_cl_override(std::nullopt);
    std::thread client([&] { start_motion(rig, Motion::Goto); });
    const bool queued = alpacacore::test::wait_until([&] { return rainbow::client_io_waiting_for_testing(d) == 1; });
    rig.mount.release_held();
    client.join();
    REQUIRE(queued);
    REQUIRE(step_parked(rig, [&] { return !d.get_slewing(); }));
    CHECK(std::abs(d.get_declination() + 55.0) < 0.1);
}
