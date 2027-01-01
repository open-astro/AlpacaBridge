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

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/bisque/bisque_protocol_wrapper.h>
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>
#ifdef ALPACACORE_ENABLE_SYNSCAN
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>
#endif
#include <alpacacore/version.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "clock_read_hold.h"
#include "driver_rig.h"
#include "fake_bisque_mount.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"

using alpacacore::DeviceType;

namespace {

using alpacacore::test::async_on_clock;
using alpacacore::test::error_code_of;
using alpacacore::test::require_alpaca_error;

alpacacore::vendor::bisque::ConnectionInfo loopback(int port) {
    alpacacore::vendor::bisque::ConnectionInfo info;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = 300;
    return info;
}

std::string answer_one(const std::string&) { return "1#"; }

// TheSkyX's success framing around a bare 0, for the raw wrapper exchanges.
std::string answer_theskyx_zero(const std::string&) { return "|No error. Error = 0.0#"; }

// The sockets this process holds open, the fake server's included.
std::ptrdiff_t open_sockets() {
    std::error_code ec;
    return std::count_if(std::filesystem::directory_iterator("/proc/self/fd", ec), {}, [](const auto& entry) {
        std::error_code link_ec;
        return std::filesystem::read_symlink(entry.path(), link_ec).string().rfind("socket:", 0) == 0;
    });
}

struct DisconnectBisqueWrapper {
    alpacacore::vendor::bisque::BisqueProtocolWrapper& wrapper;
    ~DisconnectBisqueWrapper() { wrapper.disconnect(); }
};

// A connected driver on a fake TheSkyX, for the members whose answer depends on being connected (NotConnected
// precedes InvalidOperation, #2075). The server is declared first, so it outlives the driver.
struct ConnectedFakeBisque {
    alpacacore::test::FakeMountServer server{[](const std::string& chunk) {
        // A wrapped command (try { ... } Out = 'OK#') wants TheSkyX's success text; the handshake and queries take
        // the plain reply.
        return std::string(chunk.find("try {") != std::string::npos ? "|No error. Error = 0.OK#" : "1#");
    }};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    ConnectedFakeBisque() {
        REQUIRE(server.ok());
        driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()));
        REQUIRE_NOTHROW(driver->set_connected(true));
        alpacacore::vendor::bisque::set_status_poll_paused_for_testing(*driver, true);
        REQUIRE(driver->get_connected());
    }
};

// The driver's status poll sleeps on the task clock (decision 0010). Cases that count TheSkyX commands or step the
// clock pause it, so no tick lands between their steps, and run exactly the ticks they need through poll_now().
void pause_poll(alpacacore::TelescopeDriver& driver) {
    alpacacore::vendor::bisque::set_status_poll_paused_for_testing(driver, true);
}
bool poll_now(alpacacore::TelescopeDriver& driver) {
    return alpacacore::vendor::bisque::poll_status_now_for_testing(driver);
}

// step_until() in one second steps, with the limit as a step count.
bool advance_until(alpacacore::test::FakeTaskClock& clock, const std::function<bool()>& done, int max_steps = 400,
                   std::chrono::milliseconds step = std::chrono::seconds(1)) {
    return alpacacore::test::step_until(
        clock, done, {.step = step, .limit = step * max_steps, .rendezvous = std::chrono::seconds(5)});
}

template <typename T>
bool ready(std::future<T>& f) {
    return f.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

// Waits in real time for `done`, at most `bound`: Park and FindHome return at once and their bodies run on (#2809),
// and FindHome and DirectGuide are TheSkyX exchanges the fake holds for real milliseconds, not driver waits on the
// task clock.
bool wait_real(const std::function<bool()>& done, std::chrono::milliseconds bound = std::chrono::seconds(30)) {
    const auto deadline = std::chrono::steady_clock::now() + bound;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return done();
}

// True once a failed Park or FindHome body kept its error, which AtHome raises (#2809, #3702).
bool motion_failed(alpacacore::TelescopeDriver& driver) {
    try {
        (void)driver.get_at_home();
        return false;
    } catch (const alpacacore::AlpacaException&) {
        return true;
    }
}

// Rewrites the stateful fake's reply to one command, on the server thread before the reply is sent: (command, the
// mount's reply) -> the reply sent. The mount has already applied the command.
using ReplyEdit = std::function<std::string(const std::string&, const std::string&)>;

// Degrees per second: the 128x sidereal preset, one of the AxisRates.
constexpr double kJogRate = 128 * 15.0411 / 3600.0;

// A connected Bisque driver on a FakeTaskClock over the stateful mount fake.
struct ClockedBisque {
    alpacacore::test::FakeBisqueMount mount;
    alpacacore::test::FakeTaskClock clock;
    std::mutex edit_mutex;
    ReplyEdit edit;  // under edit_mutex
    alpacacore::test::FakeMountServer server{[this, answer = mount.responder()](const std::string& command) {
        std::string reply = answer(command);
        std::lock_guard<std::mutex> lock(edit_mutex);
        return edit ? edit(command, reply) : reply;
    }};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    alpacacore::test::FakeTaskClock::clock::time_point start;

    explicit ClockedBisque(bool connect = true) {
        REQUIRE(server.ok());
        // Each settle also waits for the bodies the driver has just started and for those that end without a wait, so
        // a clock step cannot pass a stop check that a cap or another body starts between two steps.
        clock.set_track_task_starts(true);
        driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()), clock);
        if (connect) this->connect();
    }
    void connect() {
        REQUIRE_NOTHROW(driver->set_connected(true));
        pause_poll(*driver);
        start = clock.now();
    }
    void set_edit(ReplyEdit next) {
        std::lock_guard<std::mutex> lock(edit_mutex);
        edit = std::move(next);
    }
    // Virtual time that passed since the connect: it moves only when the
    // driver slept on the clock, so a wait on real time leaves it at zero.
    std::chrono::nanoseconds virtual_elapsed() const { return clock.now() - start; }
    // Waits until the driver bodies started since `starts` (clock.task_start_count() before the command), at least
    // `count` of them, wait on the clock. It names the bodies themselves: the wait count also grows when another thread
    // waits next (a Park poll that still reads its IsParked reply, say), and a clock step taken then is lost to a stop
    // check that starts late.
    void wait_for_bodies(std::size_t starts, std::size_t count = 1) {
        REQUIRE(clock.wait_for_started_tasks(starts, count, std::chrono::seconds(5)));
    }
    // A non-zero MoveAxis, then waits until its cap body waits on the clock (#2651).
    void move(int axis, double rate) {
        const auto starts = clock.task_start_count();
        REQUIRE_NOTHROW(driver->move_axis(axis, rate));
        wait_for_bodies(starts);
    }
    // Moves virtual time by `jump`, then 4 s more in 500 ms steps, each settled: a cap body's verified stop reads once
    // per step (#2651).
    void advance_caps(std::chrono::nanoseconds jump) {
        clock.advance(jump);
        REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
        for (int i = 0; i < 8; ++i) {
            clock.advance(std::chrono::milliseconds(500));
            REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
        }
    }
    // #2699: waits until a slew stop the driver started itself waits on the clock, beside a slew or a Park that waits
    // there too, then drives its verified stop as advance_caps() does. A driver with no such stop leaves no waiter;
    // the case's own checks then fail.
    void settle_slew_stop() {
        static_cast<void>(clock.wait_for_quiescent(std::chrono::seconds(5)));
        advance_caps(std::chrono::seconds(0));
    }
    // AbortSlew of a running slew, then waits until its stop check (#2966) waits on the clock, as move() does.
    void abort() {
        const auto starts = clock.task_start_count();
        REQUIRE_NOTHROW(driver->abort_slew());
        wait_for_bodies(starts);
    }
    // AbortSlew of a mount the driver knows to be at rest: it owes no check.
    void abort_idle() {
        const auto before = clock.wait_count();
        REQUIRE_NOTHROW(driver->abort_slew());
        CHECK_FALSE(clock.wait_for_wait_count(before + 1, std::chrono::milliseconds(200)));
    }
    // The same for a MoveAxis stop of a jogging axis (#3701).
    void stop(int axis) {
        const auto starts = clock.task_start_count();
        REQUIRE_NOTHROW(driver->move_axis(axis, 0.0));
        wait_for_bodies(starts);
    }
    ~ClockedBisque() {
        if (driver) driver->set_connected(false);
    }
};

// A SlewToCoordinates that TheSkyX reports complete at its first poll still waits for the landing gate (#2410): the
// position read after the slew end is checked again kStillSampleSpacing later, a sleep on the task clock, so the
// clock has to move for the call to return.
void slew_to_coordinates_landing(ClockedBisque& rig, double ra, double dec) {
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(ra, dec); });
    REQUIRE(advance_until(rig.clock, [&] { return ready(slewed); }));
    REQUIRE_NOTHROW(slewed.get());
}

}  // namespace

TEST_CASE("Bisque catalog applies configured optics and elevation", "[bisque][catalog]") {
    using namespace alpacacore::catalog;
    alpacacore::test::FakeMountServer server(answer_one);
    REQUIRE(server.ok());
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    DeviceConfig config;
    config.set("host", std::string{"127.0.0.1"});
    config.set("tcpPort", static_cast<std::int64_t>(server.port()));
    config.set("apertureDiameter", 0.25);
    config.set("focalLength", 1.75);
    config.set("siteElevation", 125.0);

    auto device = catalog.create({"bisque", DeviceType::Telescope}, config, 0);
    auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
    REQUIRE(telescope != nullptr);
    telescope->set_connected(true);

    CHECK(telescope->get_aperture_diameter() == 0.25);
    CHECK(telescope->get_focal_length() == 1.75);
    CHECK(telescope->get_site_elevation() == 125.0);
}

TEST_CASE("Bisque catalog refuses an out-of-range configured elevation", "[bisque][catalog]") {
    using namespace alpacacore::catalog;
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    DeviceConfig config;
    config.set("siteElevation", 10001.0);

    require_alpaca_error([&] { (void)catalog.create({"bisque", DeviceType::Telescope}, config, 0); },
                         alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("Bisque UTCDate - the first whole millisecond on the system clock is valid", "[bisque][wrapper][utcdate]") {
    using namespace std::chrono;
    const auto first = duration_cast<milliseconds>(system_clock::duration::min());
    ClockedBisque rig;
    rig.mount.utc_millis = first.count();
    CHECK(alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().get_utc_date().time_since_epoch() == first);
}

TEST_CASE("Bisque UTCDate - disconnected reads and writes are refused", "[bisque][telescope][utcdate]") {
    alpacacore::test::FakeBisqueMount mount;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeMountServer server(mount.responder());
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()), clock);
    const auto utc = std::chrono::system_clock::time_point(std::chrono::seconds(946684800));
    CHECK(alpacacore::test::alpaca_error_message([&] { (void)driver->get_utc_date(); },
                                                 alpacacore::AlpacaError::NotConnected) == "Not connected to TheSkyX");
    require_alpaca_error([&] { driver->set_utc_date(utc); }, alpacacore::AlpacaError::NotConnected);
    CHECK(mount.transactions == 0);
}

TEST_CASE("Bisque UTCDate - writes are explicitly unsupported without a transaction", "[bisque][telescope][utcdate]") {
    ClockedBisque rig;
    SECTION("after a successful seed") {}
    SECTION("after a failed seed") {
        rig.driver->set_connected(false);
        rig.mount.mute = true;
        REQUIRE_NOTHROW(rig.driver->set_connected(true));
        REQUIRE(rig.driver->get_connected());
    }
    const int before = rig.mount.transactions;
    require_alpaca_error([&] { rig.driver->set_utc_date(std::chrono::system_clock::time_point{}); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(rig.mount.transactions == before);
}

TEST_CASE("Bisque ApertureArea follows the diameter and returns to 0 (#2057)", "[bisque][telescope][unit]") {
    // Connected: ApertureArea is an ASCOM member and answers NotConnected while disconnected.
    ClockedBisque rig;
    rig.driver->set_aperture_diameter(0.2);
    CHECK(rig.driver->get_aperture_area() == Catch::Approx(0.0314159265).epsilon(1e-6));
    rig.driver->set_aperture_diameter(0.0);
    CHECK(rig.driver->get_aperture_area() == 0.0);
}

// Issue #1865: the optics and rate members on a connected driver. Aperture and focal length are the configured
// values, read back as written; the driver applies no rate offset, so both rates read 0.0. None asks TheSkyX.
TEST_CASE("Bisque Telescope Driver - connected optics and rate members", "[bisque][telescope][unit]") {
    ClockedBisque rig;
    const int before = rig.mount.transactions.load();

    rig.driver->set_aperture_diameter(0.25);
    rig.driver->set_focal_length(1.6);
    CHECK(rig.driver->get_aperture_diameter() == 0.25);
    CHECK(rig.driver->get_aperture_area() == Catch::Approx(0.0490873852).epsilon(1e-6));
    CHECK(rig.driver->get_focal_length() == 1.6);
    rig.driver->set_focal_length(2.0);
    CHECK(rig.driver->get_focal_length() == 2.0);

    CHECK_FALSE(rig.driver->get_can_set_right_ascension_rate());
    CHECK_FALSE(rig.driver->get_can_set_declination_rate());
    CHECK(rig.driver->get_right_ascension_rate() == 0.0);
    CHECK(rig.driver->get_declination_rate() == 0.0);
    CHECK(rig.mount.transactions.load() == before);
}

TEST_CASE("Bisque Telescope Driver - Defaults", "[bisque][telescope][unit]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;

    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_device_type() == DeviceType::Telescope);
    REQUIRE_FALSE(driver->get_connected());

    CHECK(driver->get_name() == "Bisque Paramount");

    REQUIRE(driver->get_can_slew());
    REQUIRE(driver->get_can_slew_async());
    REQUIRE_FALSE(driver->get_can_slew_alt_az());
    REQUIRE_FALSE(driver->get_can_slew_alt_az_async());
    REQUIRE(driver->get_can_sync());
    REQUIRE_FALSE(driver->get_can_sync_alt_az());
    REQUIRE(driver->get_can_find_home());
    REQUIRE(driver->get_can_park());
    REQUIRE(driver->get_can_unpark());
    REQUIRE(driver->get_can_set_park());
    REQUIRE(driver->get_can_pulse_guide());
    REQUIRE(driver->get_can_set_guide_rates());
    REQUIRE(driver->get_can_set_tracking());
}

TEST_CASE("Bisque Telescope Driver - Device metadata", "[bisque][telescope][unit]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;

    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(3, conn);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Bisque Paramount / TheSkyX Mount Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Bisque TheSkyX Driver v0.1");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "Bisque_3");
}

TEST_CASE("Bisque Telescope Driver - Disconnected Behavior", "[bisque][telescope][unit]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;

    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);

    REQUIRE_FALSE(driver->get_connected());

    // Position queries require connection
    require_alpaca_error([&] { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_altitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_azimuth(); }, alpacacore::AlpacaError::NotConnected);

    // Tracking requires connection
    require_alpaca_error([&] { (void)driver->get_tracking(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);

    // NotConnected precedes the unset-target error (#2075)
    require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::NotConnected);

    // Park requires connection
    require_alpaca_error([&] { driver->park(); }, alpacacore::AlpacaError::NotConnected);

    // Action and command methods
    require_alpaca_error([&] { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_blind("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_bool("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Bisque Telescope Driver - Unsupported actions", "[bisque][telescope][unit]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;

    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&] { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_blind("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_bool("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

// Required case 7 (issue #1863). Disconnected, every state member is NotConnected; connected and idle, the mount is
// not slewing, parked, guiding or at home; Park ends with AtPark true and Slewing false, and Unpark clears AtPark.
TEST_CASE("Bisque Telescope Driver - State machine", "[bisque][telescope][unit]") {
    {
        alpacacore::vendor::bisque::ConnectionInfo conn;
        conn.host = "localhost";
        conn.tcp_port = 3040;
        auto disconnected = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);
        require_alpaca_error([&] { (void)disconnected->get_slewing(); }, alpacacore::AlpacaError::NotConnected);
        require_alpaca_error([&] { (void)disconnected->get_at_park(); }, alpacacore::AlpacaError::NotConnected);
        require_alpaca_error([&] { (void)disconnected->get_at_home(); }, alpacacore::AlpacaError::NotConnected);
        require_alpaca_error([&] { (void)disconnected->get_is_pulse_guiding(); },
                             alpacacore::AlpacaError::NotConnected);
    }

    ClockedBisque rig;
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());

    rig.mount.park_polls_needed = 1;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    REQUIRE(advance_until(rig.clock, [&] { return ready(parked) && rig.driver->get_at_park(); }));
    REQUIRE_NOTHROW(parked.get());
    CHECK(rig.mount.park_commands.load() == 1);
    CHECK(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());

    REQUIRE_NOTHROW(rig.driver->unpark());
    CHECK(rig.mount.unpark_commands.load() == 1);
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque Telescope Driver - Target Range Validation", "[bisque][telescope][unit]") {
    ConnectedFakeBisque mount;  // a valid target write needs a connection (#2102)
    auto& driver = mount.driver;

    // Target not yet set
    REQUIRE_THROWS(driver->get_target_right_ascension());
    REQUIRE_THROWS(driver->get_target_declination());

    // RA range: [0, 24)
    REQUIRE_THROWS(driver->set_target_right_ascension(-0.1));
    REQUIRE_THROWS(driver->set_target_right_ascension(24.0));
    REQUIRE_NOTHROW(driver->set_target_right_ascension(0.0));
    REQUIRE_NOTHROW(driver->set_target_right_ascension(12.0));
    REQUIRE_NOTHROW(driver->set_target_right_ascension(23.999));

    // Dec range: [-90, 90]
    REQUIRE_THROWS(driver->set_target_declination(-90.1));
    REQUIRE_THROWS(driver->set_target_declination(90.1));
    REQUIRE_NOTHROW(driver->set_target_declination(-90.0));
    REQUIRE_NOTHROW(driver->set_target_declination(0.0));
    REQUIRE_NOTHROW(driver->set_target_declination(90.0));
    REQUIRE_NOTHROW(driver->set_target_declination(45.0));
}

TEST_CASE("Bisque Telescope Driver - Axis Rate Ranges", "[bisque][telescope][unit]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;

    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);

    // Primary axis (RA/Azimuth)
    auto primary = driver->get_axis_rate_range(0);
    REQUIRE(primary.first > 0.0);
    REQUIRE(primary.second > primary.first);

    // Secondary axis (Dec/Altitude)
    auto secondary = driver->get_axis_rate_range(1);
    REQUIRE(secondary.first > 0.0);
    REQUIRE(secondary.second > secondary.first);

    // One range of one rate for each open-loop speed (#3909).
    const auto rates = driver->get_axis_rate_ranges(0);
    REQUIRE(rates.size() == 9);
    CHECK(rates.front().first == primary.first);
    CHECK(rates.back().second == primary.second);
    for (const auto& [low, high] : rates) CHECK(low == high);
    CHECK(driver->get_axis_rate_ranges(1) == rates);

    // Tertiary axis not supported
    auto tertiary_ranges = driver->get_axis_rate_ranges(2);
    REQUIRE(tertiary_ranges.empty());

    REQUIRE_THROWS(driver->get_axis_rate_range(2));

    // Out-of-range axis raises InvalidValue from AxisRates (#516).
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_axis_rate_ranges(3); }, alpacacore::AlpacaError::InvalidValue);
}

// Reading a target back needs a connection (NotConnected precedes InvalidOperation, #2075), so the round trip runs on a
// connected driver; the disconnected answer is pinned by the contract sweep and by the independence case below.
TEST_CASE("Bisque Telescope Driver - Target Coordinate Persistence", "[bisque][telescope][unit]") {
    ConnectedFakeBisque mount;
    auto& driver = mount.driver;

    REQUIRE_NOTHROW(driver->set_target_right_ascension(12.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 12.0);

    REQUIRE_NOTHROW(driver->set_target_declination(45.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), 45.0);

    REQUIRE_NOTHROW(driver->set_target_right_ascension(6.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 6.0);
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), 45.0);

    REQUIRE_NOTHROW(driver->set_target_right_ascension(0.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 0.0);
    REQUIRE_NOTHROW(driver->set_target_right_ascension(23.999));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 23.999);

    REQUIRE_NOTHROW(driver->set_target_declination(-90.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), -90.0);
    REQUIRE_NOTHROW(driver->set_target_declination(90.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), 90.0);
}

TEST_CASE("Bisque Telescope Driver - Site Property Validation", "[bisque][telescope][unit]") {
    ConnectedFakeBisque mount;  // the site reads need a connection (#3921)
    auto& driver = mount.driver;

    require_alpaca_error([&]() { driver->set_site_elevation(-300.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_elevation(10000.1); }, alpacacore::AlpacaError::InvalidValue);
    REQUIRE_NOTHROW(driver->set_site_elevation(-300.0));
    REQUIRE_NOTHROW(driver->set_site_elevation(10000.0));
    ALPACA_REQUIRE_APPROX(driver->get_site_elevation(), 10000.0);

    require_alpaca_error([&]() { driver->set_site_latitude(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_latitude(90.1); }, alpacacore::AlpacaError::InvalidValue);
    REQUIRE_NOTHROW(driver->set_site_latitude(35.0));
    ALPACA_REQUIRE_APPROX(driver->get_site_latitude(), 35.0);

    require_alpaca_error([&]() { driver->set_site_longitude(-180.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_site_longitude(180.1); }, alpacacore::AlpacaError::InvalidValue);
    REQUIRE_NOTHROW(driver->set_site_longitude(-106.0));
    ALPACA_REQUIRE_APPROX(driver->get_site_longitude(), -106.0);
}

TEST_CASE("Bisque Telescope Driver - Telescope Properties", "[bisque][telescope][unit]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;

    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);

    CHECK(driver->get_interface_version() >= 3);

    // Pinned, not an OR of every value (#1858): the driver reports Topocentric (equinox of date) and German polar.
    CHECK(driver->get_equatorial_system() == alpacacore::EquatorialSystem::Topocentric);
    CHECK(driver->get_alignment_mode() == alpacacore::AlignmentMode::GermanPolar);

    auto rates = driver->get_tracking_rates();
    CHECK_FALSE(rates.empty());

    // Disconnected: SlewSettleTime is NotConnected, after the write's InvalidValue check.
    require_alpaca_error([&]() { (void)driver->get_slew_settle_time(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_slew_settle_time(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_slew_settle_time(1); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Bisque Telescope Driver - ASCOM Error Codes", "[bisque][telescope][unit]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;

    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);

    require_alpaca_error([&]() { (void)driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_declination(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_altitude(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_azimuth(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_tracking(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&]() { driver->set_target_right_ascension(-0.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_right_ascension(24.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(-90.1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(90.1); }, alpacacore::AlpacaError::InvalidValue);
}

// open-astro#346, the shape #304 fixed on the Sky-Watcher driver: ASCOM treats
// TargetRightAscension and TargetDeclination as independent properties, each
// throwing InvalidOperation until that property itself has been written. One shared
// flag let a write to either unlock both, so a client reading the target it
// did not set got a default 0 rather than an error -- which ConformU reports as
// "Read before write should generate an error and didn't".
TEST_CASE("Bisque Telescope Driver - the two target properties are independent", "[bisque][telescope][unit]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);

    // Disconnected, a read answers NotConnected before it can answer InvalidOperation (#2075), so the getters'
    // independence is checked on a connected driver below.
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, alpacacore::AlpacaError::NotConnected);

    // Disconnected, the write refuses too (#2102).
    require_alpaca_error([&]() { driver->set_target_right_ascension(7.25); }, alpacacore::AlpacaError::NotConnected);

    // Disconnected, SlewToTarget, SlewToTargetAsync and SyncToTarget answer NotConnected before the unset
    // target (#2075); the half-set refusal is pinned on a connected driver below.
    require_alpaca_error([&]() { driver->slew_to_target(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->slew_to_target_async(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->sync_to_target(); }, alpacacore::AlpacaError::NotConnected);

    ConnectedFakeBisque mount;
    auto& connected = *mount.driver;
    // Neither written yet: both refuse.
    require_alpaca_error([&]() { (void)connected.get_target_right_ascension(); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { (void)connected.get_target_declination(); },
                         alpacacore::AlpacaError::InvalidOperation);

    // RA alone unlocks RA alone. This is the assertion that fails on one
    // shared flag: Dec used to read back 0.0 here.
    connected.set_target_right_ascension(7.25);
    CHECK(connected.get_target_right_ascension() == 7.25);
    require_alpaca_error([&]() { (void)connected.get_target_declination(); },
                         alpacacore::AlpacaError::InvalidOperation);

    // SlewToTarget, SlewToTargetAsync and SyncToTarget still need BOTH halves: a half-set pair must refuse
    // rather than slew to a default Dec.
    require_alpaca_error([&]() { connected.slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { connected.slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { connected.sync_to_target(); }, alpacacore::AlpacaError::InvalidOperation);

    // Once Dec is written too, both read back.
    connected.set_target_declination(-30.25);
    CHECK(connected.get_target_right_ascension() == 7.25);
    CHECK(connected.get_target_declination() == -30.25);
}

// #627: `x < min || x > max` is false for NaN, so NaN passed every range check
// below and was stored. Every setter validates before it touches the mount, so
// a disconnected driver is enough to prove each one.
TEST_CASE("Bisque Telescope Driver - non-finite input is rejected", "[bisque][telescope][unit][nonfinite]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    SECTION("TargetDeclination") {
        require_alpaca_error([&]() { driver->set_target_declination(nan); }, alpacacore::AlpacaError::InvalidValue);
        // Nothing was stored: the property still reads as never written (readable only on a connected driver, #2075).
        ConnectedFakeBisque mount;
        require_alpaca_error([&]() { mount.driver->set_target_declination(nan); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)mount.driver->get_target_declination(); },
                             alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("TargetRightAscension") {
        require_alpaca_error([&]() { driver->set_target_right_ascension(nan); }, alpacacore::AlpacaError::InvalidValue);
        ConnectedFakeBisque mount;
        require_alpaca_error([&]() { mount.driver->set_target_right_ascension(nan); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)mount.driver->get_target_right_ascension(); },
                             alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("SiteElevation") {
        ConnectedFakeBisque mount;  // the site reads need a connection (#3921)
        mount.driver->set_site_elevation(120.0);
        require_alpaca_error([&]() { mount.driver->set_site_elevation(nan); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(mount.driver->get_site_elevation() == 120.0);
    }
    SECTION("SiteLatitude") {
        ConnectedFakeBisque mount;  // the site reads need a connection (#3921)
        mount.driver->set_site_latitude(35.0);
        require_alpaca_error([&]() { mount.driver->set_site_latitude(nan); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(mount.driver->get_site_latitude() == 35.0);
    }
    SECTION("SiteLongitude") {
        ConnectedFakeBisque mount;  // the site reads need a connection (#3921)
        mount.driver->set_site_longitude(-106.0);
        require_alpaca_error([&]() { mount.driver->set_site_longitude(nan); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(mount.driver->get_site_longitude() == -106.0);
    }
    // Bisque's guide-rate setter has no range check at all, so infinity gets
    // through as well as NaN.
    SECTION("GuideRateRightAscension") {
        ConnectedFakeBisque mount;  // GuideRate reads need a connection (#2102)
        const auto before = mount.driver->get_guide_rate();
        require_alpaca_error([&]() { mount.driver->set_guide_rate({nan, 0.004}); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { mount.driver->set_guide_rate({inf, 0.004}); },
                             alpacacore::AlpacaError::InvalidValue);
        CHECK(mount.driver->get_guide_rate().ra == before.ra);
    }
    SECTION("GuideRateDeclination") {
        ConnectedFakeBisque mount;
        const auto before = mount.driver->get_guide_rate();
        require_alpaca_error([&]() { mount.driver->set_guide_rate({0.004, nan}); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { mount.driver->set_guide_rate({0.004, -inf}); },
                             alpacacore::AlpacaError::InvalidValue);
        CHECK(mount.driver->get_guide_rate().dec == before.dec);
    }
}

// #627: the checks behind the coordinate slew/sync forms and MoveAxis, called
// directly. The driver-level cases below cover the call sites.
TEST_CASE("Bisque Telescope Driver - non-finite slew coordinates and MoveAxis rate are rejected",
          "[bisque][telescope][unit][nonfinite]") {
    using alpacacore::vendor::bisque::detail::validate_move_axis_rate;
    using alpacacore::vendor::bisque::detail::validate_ra_dec;

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    SECTION("RightAscension") {
        for (const double bad : {nan, inf, -inf}) {
            require_alpaca_error([&]() { validate_ra_dec(bad, 10.0); }, alpacacore::AlpacaError::InvalidValue);
        }
    }
    SECTION("Declination") {
        for (const double bad : {nan, inf, -inf}) {
            require_alpaca_error([&]() { validate_ra_dec(12.0, bad); }, alpacacore::AlpacaError::InvalidValue);
        }
    }
    SECTION("RA is checked before Dec") {
        try {
            validate_ra_dec(nan, nan);
            FAIL("Expected AlpacaException");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(std::string(ex.what()).find("RightAscension must be in range") != std::string::npos);
        }
    }
    SECTION("MoveAxis rate") {
        for (const double bad : {nan, inf, -inf}) {
            require_alpaca_error([&]() { validate_move_axis_rate(bad); }, alpacacore::AlpacaError::InvalidValue);
        }
        // Between two presets: TheSkyX has no such speed (#3909).
        require_alpaca_error([&]() { validate_move_axis_rate(0.05); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("finite values in range still pass") {
        CHECK_NOTHROW(validate_ra_dec(0.0, -90.0));
        CHECK_NOTHROW(validate_ra_dec(23.999, 90.0));
        CHECK_NOTHROW(validate_move_axis_rate(0.0));
        CHECK_NOTHROW(validate_move_axis_rate(-512 * 15.0411 / 3600.0));
        CHECK_NOTHROW(validate_move_axis_rate(512 * 15.0411 / 3600.0));
    }
}

// #627: argument validation precedes the connection check (driver-lifecycle.instructions.md), so a
// non-finite coordinate or rate is InvalidValue on a disconnected driver too.
TEST_CASE("Bisque Telescope Driver - non-finite slew, sync and MoveAxis arguments are InvalidValue while disconnected",
          "[bisque][telescope][unit][nonfinite]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);
    REQUIRE_FALSE(driver->get_connected());

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    namespace AlpacaError = alpacacore::AlpacaError;

    for (const double bad : {nan, inf, -inf}) {
        require_alpaca_error([&]() { driver->slew_to_coordinates(bad, 10.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->slew_to_coordinates(12.0, bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(bad, 10.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->sync_to_coordinates(bad, 10.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->sync_to_coordinates(12.0, bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->move_axis(0, bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->move_axis(1, bad); }, AlpacaError::InvalidValue);
    }
    // An out-of-range axis is InvalidValue before the connection check as well.
    require_alpaca_error([&]() { driver->move_axis(2, 1.0); }, AlpacaError::InvalidValue);
    // Valid arguments still reach the connection check.
    require_alpaca_error([&]() { driver->slew_to_coordinates(12.0, 10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, 10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->sync_to_coordinates(12.0, 10.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move_axis(0, kJogRate); }, AlpacaError::NotConnected);
}

// #627: on a driver connected over FakeMountServer, the same arguments are
// refused before any command reaches TheSkyX.
TEST_CASE("Bisque Telescope Driver - connected slew, sync and MoveAxis refuse non-finite arguments",
          "[bisque][telescope][unit][nonfinite]") {
    std::mutex seen_mutex;
    std::vector<std::string> seen;
    alpacacore::test::FakeMountServer server([&](const std::string& chunk) {
        std::lock_guard<std::mutex> lock(seen_mutex);
        seen.push_back(chunk);
        // A wrapped command (try { ... } Out = 'OK#') wants TheSkyX's success
        // text; the handshake and queries take the plain reply.
        return std::string(chunk.find("try {") != std::string::npos ? "|No error. Error = 0.OK#" : "1#");
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()));
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);
    REQUIRE(driver->get_connected());

    auto motion_commands_sent = [&]() {
        std::lock_guard<std::mutex> lock(seen_mutex);
        return std::count_if(seen.begin(), seen.end(), [](const std::string& c) {
            return c.find("SlewToRaDec") != std::string::npos || c.find("Sync(") != std::string::npos ||
                   c.find("DoCommand(9") != std::string::npos;
        });
    };

    // Count motion commands as a delta from here, so a connect handshake that ever
    // sends one does not break the absolute counts below.
    const auto baseline = motion_commands_sent();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    namespace AlpacaError = alpacacore::AlpacaError;

    for (const double bad : {nan, inf, -inf}) {
        require_alpaca_error([&]() { driver->slew_to_coordinates(bad, 10.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->slew_to_coordinates(12.0, bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(bad, 10.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->slew_to_coordinates_async(12.0, bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->sync_to_coordinates(bad, 10.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->sync_to_coordinates(12.0, bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->move_axis(0, bad); }, AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->move_axis(1, bad); }, AlpacaError::InvalidValue);
    }
    CHECK(motion_commands_sent() - baseline == 0);
    // Nothing was stored as a target either.
    require_alpaca_error([&]() { (void)driver->get_target_right_ascension(); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { (void)driver->get_target_declination(); }, AlpacaError::InvalidOperation);

    // The fake is live: a finite MoveAxis rate does reach it.
    const auto before_move = motion_commands_sent();
    CHECK_NOTHROW(driver->move_axis(0, kJogRate));
    CHECK(motion_commands_sent() - before_move == 1);
    driver->set_connected(false);
}

TEST_CASE("Bisque Telescope Driver - all four equatorial slews are refused while Tracking is false",
          "[bisque][telescope][unit][tracking-guard]") {
    ClockedBisque rig;
    rig.mount.tracking = false;
    poll_now(*rig.driver);
    REQUIRE_FALSE(rig.driver->get_tracking());

    // Argument validation comes first: a bad Dec is InvalidValue even with Tracking off.
    require_alpaca_error([&]() { rig.driver->slew_to_coordinates(5.5, 95.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { rig.driver->slew_to_coordinates_async(5.5, 95.0); },
                         alpacacore::AlpacaError::InvalidValue);

    require_alpaca_error([&]() { rig.driver->slew_to_coordinates(5.5, 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    rig.driver->set_target_right_ascension(5.5);
    rig.driver->set_target_declination(20.0);
    require_alpaca_error([&]() { rig.driver->slew_to_target(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { rig.driver->slew_to_target_async(); }, alpacacore::AlpacaError::InvalidOperation);

    // Nothing reached TheSkyX and the driver is not slewing.
    CHECK(rig.mount.slew_commands.load() == 0);
    CHECK_FALSE(rig.driver->get_slewing());

    // With Tracking on the same call goes through.
    rig.mount.tracking = true;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(rig.mount.slew_commands.load() == 1);
}

// The TheSkyX docs do not say what IsTracking reads during a GOTO: a retarget of the driver's own slew in
// flight is not refused for it. Once TheSkyX reports the slew complete, IsTracking decides again.
TEST_CASE("Bisque Telescope Driver - a retarget of its own slew in flight is not refused for Tracking",
          "[bisque][telescope][unit][tracking-guard]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 1000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(9));  // past the 8 s force window: TheSkyX decides Slewing
    rig.mount.tracking = false;
    poll_now(*rig.driver);
    REQUIRE_FALSE(rig.driver->get_tracking());

    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    CHECK(rig.mount.slew_commands.load() == 2);

    // The slew lands with no Slewing read in between: the next slew is refused.
    rig.clock.advance(std::chrono::seconds(9));
    rig.mount.slewing = false;
    require_alpaca_error([&]() { rig.driver->slew_to_coordinates_async(6.5, 25.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount.slew_commands.load() == 2);
}

TEST_CASE("Bisque async slew - completion poll errors are surfaced and valid replies are preserved",
          "[bisque][telescope][async][slewfailure]") {
    auto completion_state = std::make_shared<std::atomic<int>>(0);
    alpacacore::test::FakeMountServer server([completion_state](const std::string& command) {
        if (command.find("ConnectAndDoNotUnpark") != std::string::npos) return "1#";
        if (command.find("GetRaDec") != std::string::npos) return "|No error. Error = 0.5.5,20.0#";
        if (command.find("GetAzAlt") != std::string::npos) return "|No error. Error = 0.100.0,45.0#";
        if (command.find("IsParked") != std::string::npos) return "|No error. Error = 0.false#";
        if (command.find("IsTracking") != std::string::npos)
            return "|No error. Error = 0.1#";  // slews need Tracking (#1274)
        if (command.find("IsSlewComplete") != std::string::npos) {
            switch (completion_state->load()) {
                case 0:
                    return "|No error. Error = 1.IsSlewComplete unavailable#";
                case 1:
                    return "|No error. Error = 0.0junk#";
                case 2:
                    return "|No error. Error = 0.0#";
                default:
                    return "|No error. Error = 0.2#";  // TheSkyX documents non-zero as complete.
            }
        }
        return "|No error. Error = 0.OK#";
    });
    REQUIRE(server.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()), clock);
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));

    // The driver deliberately holds Slewing=true for 8 task-clock seconds after dispatch.
    clock.advance(std::chrono::seconds(8));

    // Slewing never asks TheSkyX: the poll does, and the getter serves what it found (decision 0010).
    poll_now(*driver);
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Expected TheSkyX completion error");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("TheSkyX error") != std::string::npos);
    }

    completion_state->store(1);
    poll_now(*driver);
    try {
        static_cast<void>(driver->get_slewing());
        FAIL("Expected malformed completion error");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("Failed to parse IsSlewComplete") != std::string::npos);
    }

    completion_state->store(2);
    poll_now(*driver);
    CHECK(driver->get_slewing());
    completion_state->store(3);
    poll_now(*driver);
    clock.advance(std::chrono::seconds(1));
    poll_now(*driver);  // #2410: the landing gate's second read shows the mount still
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// open-astro#727: a TheSkyX that accepts the TCP connect but never answers the handshake
// must not leave the shared wrapper connected, or every later connect is refused.
TEST_CASE("Bisque Telescope Driver - handshake timeout releases the wrapper", "[bisque][telescope][unit][connect]") {
    alpacacore::test::FakeMountServer silent([](const std::string&) { return std::string(); });
    alpacacore::test::FakeMountServer healthy(answer_one);
    REQUIRE(silent.ok());
    REQUIRE(healthy.ok());

    auto stuck = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(silent.port()));
    require_alpaca_error([&] { stuck->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(stuck->get_connected());

    auto retry = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(healthy.port()));
    CHECK_NOTHROW(retry->set_connected(true));
    CHECK(retry->get_connected());
    retry->set_connected(false);
}

TEST_CASE("Bisque Telescope Driver - a handshake TheSkyX answers with not connected releases the wrapper",
          "[bisque][telescope][unit][connect]") {
    alpacacore::test::FakeMountServer server([](const std::string&) { return std::string("0#"); });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()));
    CHECK_THROWS_WITH(driver->set_connected(true), Catch::Matchers::ContainsSubstring("TheSkyX handshake failed"));
    CHECK_FALSE(alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().is_connected());
}

TEST_CASE("Bisque Telescope Driver - async handshake timeout releases the wrapper",
          "[bisque][telescope][unit][connect]") {
    alpacacore::test::FakeMountServer silent([](const std::string&) { return std::string(); });
    alpacacore::test::FakeMountServer healthy(answer_one);
    REQUIRE(silent.ok());
    REQUIRE(healthy.ok());

    auto stuck = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(silent.port()));
    stuck->connect();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (stuck->get_connecting() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE_FALSE(stuck->get_connecting());
    CHECK_FALSE(stuck->get_connected());
    CHECK(stuck->get_last_connect_error().find("TheSkyX") != std::string::npos);

    auto retry = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(healthy.port()));
    CHECK_NOTHROW(retry->set_connected(true));
    CHECK(retry->get_connected());
    retry->set_connected(false);
}

// Issue #772 (CC-19): a reply that lands after its request timed out must not
// be read as the answer to the next request, or every later reply stays one
// behind. Each query carries its number; the fake answers query 1 late.
TEST_CASE("Bisque protocol wrapper - a reply that arrives after its timeout is not given to the next command",
          "[bisque][telescope][unit][resync]") {
    alpacacore::test::FakeMountServer server([](const std::string& command) -> std::string {
        const auto at = command.find("Out = 'R");
        if (at == std::string::npos) {
            return "1#";
        }
        const std::string id(1, command[at + 8]);
        if (id == "1") {
            std::this_thread::sleep_for(std::chrono::milliseconds(600));  // past the 300 ms timeout
        }
        return "|No error. Error = 0.R" + id + "#";
    });
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};

    require_alpaca_error([&] { (void)wrapper.send_command("Out = 'R1#';", 0); },
                         alpacacore::AlpacaError::DriverException);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));  // the late reply is now in the socket
    CHECK(wrapper.send_command("Out = 'R2#';", 0) == "R2");
    CHECK(wrapper.send_command("Out = 'R3#';", 0) == "R3");
}

TEST_CASE("Bisque protocol wrapper rejects malformed status replies and accepts the next sample",
          "[bisque][wrapper][unit]") {
    std::atomic<bool> malformed{true};
    alpacacore::test::FakeMountServer server([&](const std::string& command) -> std::string {
        if (malformed.load()) return "|No error. Error = 0.bad-value#";
        if (command.find("GetRaDec") != std::string::npos) return "|No error. Error = 0.5.5,-20.0#";
        if (command.find("GetAzAlt") != std::string::npos) return "|No error. Error = 0.100.0,45.0#";
        if (command.find("IsParked") != std::string::npos) return "|No error. Error = 0.false#";
        return "|No error. Error = 0.1#";
    });
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};
    REQUIRE(wrapper.is_connected());

    using Catch::Matchers::ContainsSubstring;
    CHECK_THROWS_WITH(wrapper.get_ra_dec(), ContainsSubstring("Failed to parse RA/Dec"));
    CHECK_THROWS_WITH(wrapper.get_alt_az(), ContainsSubstring("Failed to parse Az/Alt"));
    CHECK_THROWS_WITH(wrapper.is_parked(), ContainsSubstring("Failed to parse IsParked"));
    CHECK_THROWS_WITH(wrapper.is_tracking(), ContainsSubstring("Failed to parse IsTracking"));

    malformed.store(false);
    const auto equatorial = wrapper.get_ra_dec();
    CHECK(equatorial.ra_hours == 5.5);
    CHECK(equatorial.dec_degrees == -20.0);
    const auto horizon = wrapper.get_alt_az();
    CHECK(horizon.azimuth_degrees == 100.0);
    CHECK(horizon.altitude_degrees == 45.0);
    CHECK_FALSE(wrapper.is_parked());
    CHECK(wrapper.is_tracking());
}

TEST_CASE("Bisque protocol wrapper parses pier side and rejects a nonnumeric response", "[bisque][wrapper][unit]") {
    std::atomic<bool> malformed{true};
    alpacacore::test::FakeMountServer server([&](const std::string& command) -> std::string {
        if (command.find("DoCommand(11, \"Pier Side\")") == std::string::npos) return "|No error. Error = 0.OK#";
        return malformed.load() ? "|No error. Error = 0.unknown#" : "|No error. Error = 0.2#";
    });
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};

    CHECK_THROWS_WITH(wrapper.get_pier_side(), Catch::Matchers::ContainsSubstring("Failed to parse pier side"));
    malformed.store(false);
    CHECK(wrapper.get_pier_side() == 2);
}

TEST_CASE("Bisque protocol wrapper sends the wrapped command and classifies a refusal", "[bisque][wrapper][unit]") {
    std::atomic<int> matching_commands{0};
    alpacacore::test::FakeMountServer server([&](const std::string& command) -> std::string {
        if (command.find("try {var wrapperTest = 1;Out  = 'OK#'; }") == std::string::npos) {
            return "|No error. Error = 0.OK#";
        }
        if (matching_commands.fetch_add(1) == 0) return "|No error. Error = 0.OK#";
        return "|TheSkyX refused wrapperTest#";
    });
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};

    CHECK_NOTHROW(wrapper.send_ok_command("var wrapperTest = 1;", 0));
    try {
        wrapper.send_ok_command("var wrapperTest = 1;", 0);
        FAIL("Expected TheSkyX refusal");
    } catch (const alpacacore::AlpacaException& error) {
        CHECK(alpacacore::vendor::bisque::is_theskyx_refusal(error));
    }
    CHECK(matching_commands.load() == 2);
}

// Decision 0009 rule 2a: a send that fails because TheSkyX reset the connection (EPIPE, ECONNRESET) is a lost link,
// not a failed exchange: NotConnected, link_alive() false and the socket released.
// Falsified by: bisque_protocol_wrapper.cpp fail_exchange_locked() without setting kLostBit in session_word_
// (link_alive() stays true after the failed send).
TEST_CASE("Bisque protocol wrapper refuses a second connection and reports a failed send", "[bisque][wrapper][unit]") {
    alpacacore::test::FakeMountServer server(answer_theskyx_zero);
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    const auto endpoint = loopback(server.port());
    REQUIRE(wrapper.connect(endpoint));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};

    CHECK_THROWS_WITH(wrapper.connect(endpoint), Catch::Matchers::ContainsSubstring("already connected"));
    REQUIRE(wrapper.send_command("Out = '0#';", 0) == "0");
    REQUIRE(wrapper.link_alive());
    REQUIRE(server.drop_connections());
    CHECK_THROWS_WITH(wrapper.send_command("Out = '0#';", 0),
                      Catch::Matchers::ContainsSubstring("Failed to send command to TheSkyX"));
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.is_connected());
    require_alpaca_error([&] { (void)wrapper.send_command("Out = '0#';", 0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Bisque protocol wrapper refuses an exchange while disconnected", "[bisque][wrapper][unit]") {
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    wrapper.disconnect();
    REQUIRE_FALSE(wrapper.is_connected());

    require_alpaca_error([&] { (void)wrapper.send_command("Out = '0#';", 0); }, alpacacore::AlpacaError::NotConnected);
}

// Decision 0009 rule 2a (#3474): TheSkyX closing (FIN) or resetting (RST) the connection in place of a reply is a
// lost link at once: NotConnected (was a DriverException, which the poll counted as one failed tick of three, and a
// reset was read again), link_alive() false, the socket closed, one ERROR line. The lost session stays held until its
// owner releases it, so a second device cannot connect under the loss and clear it.
// Falsified by: bisque_protocol_wrapper.cpp fail_exchange_locked() without setting kLostBit in session_word_
// (link_alive() stays true after the hangup), or fail_exchange_locked() calling disconnect_locked() (the second connect
// is taken and clears the verdict), or release_if_lost() comparing the loss bit alone (another session's release frees
// it).
TEST_CASE("Bisque protocol wrapper reports an orderly close in place of a reply",
          "[bisque][wrapper][unit][link-lost]") {
    alpacacore::test::FakeMountServer server(answer_theskyx_zero);
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    for (const bool reset : {false, true}) {
        CAPTURE(reset);
        const auto sockets = open_sockets();
        REQUIRE(wrapper.connect(loopback(server.port())));
        const DisconnectBisqueWrapper disconnect_at_exit{wrapper};
        std::atomic<int> lost_lines{0};
        alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view message) {
            if (message.find("TheSkyX link lost") != std::string_view::npos) {
                ++lost_lines;
            }
        });

        REQUIRE(wrapper.send_command("Out = '0#';", 0) == "0");
        REQUIRE(wrapper.link_alive());
        server.hang_up_on("/* Java Script */", reset);
        try {
            (void)wrapper.send_command("Out = '0#';", 0);
            FAIL("a hangup must fail the exchange");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
            CHECK_THAT(std::string(e.what()), Catch::Matchers::ContainsSubstring("TheSkyX connection closed"));
        }
        CHECK_FALSE(wrapper.link_alive());
        CHECK_FALSE(wrapper.is_connected());
        require_alpaca_error([&] { (void)wrapper.send_command("Out = '0#';", 0); },
                             alpacacore::AlpacaError::NotConnected);
        CHECK(lost_lines.load() == 1);  // logged once, not again by the exchange that met the released socket
        CHECK(wait_real([&] { return open_sockets() == sockets; }));  // both ends closed, with no disconnect()
        wrapper.disconnect();
        CHECK(wrapper.link_alive());  // an explicit disconnect forgets the loss
    }
    // A second device's connect is refused under the loss and leaves the verdict standing; release_if_lost() lets
    // the owner go, the next connect is a fresh session, and a live session is left alone.
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};
    server.hang_up_on("/* Java Script */", false);
    CHECK_THROWS((void)wrapper.send_command("Out = '0#';", 0));
    REQUIRE_FALSE(wrapper.link_alive());
    CHECK_THROWS_WITH(wrapper.connect(loopback(server.port())),
                      Catch::Matchers::ContainsSubstring("already connected"));
    CHECK_FALSE(wrapper.link_alive());
    const auto lost = wrapper.session();
    wrapper.release_if_lost(lost + 1);  // not the held session: left alone
    CHECK_FALSE(wrapper.link_alive());
    wrapper.release_if_lost(lost);
    CHECK(wrapper.link_alive());
    REQUIRE(wrapper.connect(loopback(server.port())));
    CHECK(wrapper.session() == lost + 1);
    CHECK_FALSE(wrapper.link_alive(lost));  // the old session never reads as the new one
    CHECK(wrapper.link_alive(lost + 1));
    CHECK(wrapper.send_command("Out = '0#';", 0) == "0");
    wrapper.release_if_lost(lost + 1);  // a live session is left alone
    CHECK(wrapper.send_command("Out = '0#';", 0) == "0");
}

TEST_CASE("Bisque PulseGuide - async status remains readable and negative duration is InvalidValue",
          "[bisque][telescope][pulseguiding]") {
    auto disconnected =
        alpacacore::vendor::bisque::create_bisque_telescope(0, alpacacore::vendor::bisque::ConnectionInfo{});
    require_alpaca_error([&] { disconnected->pulse_guide(2, -1000); }, alpacacore::AlpacaError::InvalidValue);

    struct GuideState {
        std::atomic<bool> entered{false};
        std::atomic<int> calls{0};
        std::chrono::milliseconds delay{900};
    };
    auto state = std::make_shared<GuideState>();
    alpacacore::test::FakeMountServer server([state](const std::string& command) {
        if (command.find("ConnectAndDoNotUnpark") != std::string::npos) return "1#";
        if (command.find("GetRaDec") != std::string::npos) return "|No error. Error = 0.5.5,20.0#";
        if (command.find("GetAzAlt") != std::string::npos) return "|No error. Error = 0.100.0,45.0#";
        if (command.find("IsParked") != std::string::npos) return "|No error. Error = 0.false#";
        if (command.find("IsTracking") != std::string::npos)
            return "|No error. Error = 0.1#";  // slews need Tracking (#1274)
        if (command.find("MoveTelescope") != std::string::npos) {
            state->entered.store(true);
            state->calls.fetch_add(1);
            std::this_thread::sleep_for(state->delay);
        }
        return "|No error. Error = 0.OK#";
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()));
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    const auto start = std::chrono::steady_clock::now();
    REQUIRE_NOTHROW(driver->pulse_guide(2, 1000));
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(600));
    const auto entered_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!state->entered.load() && std::chrono::steady_clock::now() < entered_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(state->entered.load());

    const auto read_start = std::chrono::steady_clock::now();
    CHECK(driver->get_is_pulse_guiding());
    CHECK(std::chrono::steady_clock::now() - read_start < std::chrono::milliseconds(100));
    require_alpaca_error([&] { driver->pulse_guide(0, 1000); }, alpacacore::AlpacaError::InvalidOperation);
    const auto finished_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
    while (driver->get_is_pulse_guiding() && std::chrono::steady_clock::now() < finished_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(state->calls.load() == 1);

    driver->pulse_guide(2, 1000);
    const auto second_guide_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (state->calls.load() < 2 && std::chrono::steady_clock::now() < second_guide_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(state->calls.load() == 2);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
}

namespace {

// Serves the Bisque handshake and position polls; MoveTelescope answers with
// `guide_reply` after `guide_delay`.
alpacacore::test::FakeMountServer::Responder bisque_guide_responder(std::chrono::milliseconds guide_delay,
                                                                    std::string guide_reply) {
    return [guide_delay, guide_reply](const std::string& command) -> std::string {
        if (command.find("ConnectAndDoNotUnpark") != std::string::npos) return "1#";
        if (command.find("GetRaDec") != std::string::npos) return "|No error. Error = 0.5.5,20.0#";
        if (command.find("GetAzAlt") != std::string::npos) return "|No error. Error = 0.100.0,45.0#";
        if (command.find("IsParked") != std::string::npos) return "|No error. Error = 0.false#";
        if (command.find("IsTracking") != std::string::npos)
            return "|No error. Error = 0.1#";  // slews need Tracking (#1274)
        if (command.find("MoveTelescope") != std::string::npos) {
            std::this_thread::sleep_for(guide_delay);
            return guide_reply;
        }
        return "|No error. Error = 0.OK#";
    };
}

// Polls IsPulseGuiding until it reports false or throws; returns the thrown
// AlpacaError code, or 0 when the guide finished cleanly before `deadline`,
// or -1 when it was still guiding at `deadline`.
int wait_for_pulse_guide_end(alpacacore::TelescopeDriver& driver, std::chrono::steady_clock::time_point deadline) {
    while (std::chrono::steady_clock::now() < deadline) {
        try {
            if (!driver.get_is_pulse_guiding()) return 0;
        } catch (const alpacacore::AlpacaException& ex) {
            return ex.error_code();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return -1;
}

}  // namespace

TEST_CASE("Bisque PulseGuide - a hung DirectGuide fails within duration plus margin",
          "[bisque][telescope][pulseguiding]") {
    // 200 ms pulse: the response bound is 200 ms + 1 s margin. TheSkyX stays
    // silent for 2 s, so the guide must be reported failed well before then.
    alpacacore::test::FakeMountServer server(
        bisque_guide_responder(std::chrono::milliseconds(2000), "|No error. Error = 0.OK#"));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()));
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    const auto start = std::chrono::steady_clock::now();
    REQUIRE_NOTHROW(driver->pulse_guide(2, 200));
    const int outcome = wait_for_pulse_guide_end(*driver, start + std::chrono::milliseconds(1800));
    CHECK(outcome == alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

TEST_CASE("Bisque PulseGuide - a failed DirectGuide is reported until the next guide",
          "[bisque][telescope][pulseguiding]") {
    auto fail_next = std::make_shared<std::atomic<bool>>(true);
    alpacacore::test::FakeMountServer server([fail_next](const std::string& command) -> std::string {
        if (command.find("MoveTelescope") != std::string::npos) {
            return fail_next->exchange(false) ? "|No error. Error = 0.TypeError: Telescope not connected#"
                                              : "|No error. Error = 0.OK#";
        }
        return bisque_guide_responder(std::chrono::milliseconds(0), "")(command);
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()));
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    REQUIRE_NOTHROW(driver->pulse_guide(0, 100));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    CHECK(wait_for_pulse_guide_end(*driver, deadline) == alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::DriverException);

    REQUIRE_NOTHROW(driver->pulse_guide(0, 100));
    CHECK(wait_for_pulse_guide_end(*driver, std::chrono::steady_clock::now() + std::chrono::seconds(2)) == 0);
    driver->set_connected(false);
}

TEST_CASE("Bisque PulseGuide - the maximum duration is accepted and one more is InvalidValue",
          "[bisque][telescope][pulseguiding]") {
    alpacacore::test::FakeMountServer server(
        bisque_guide_responder(std::chrono::milliseconds(50), "|No error. Error = 0.OK#"));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()));
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    constexpr int kMaxMs = 25000;
    require_alpaca_error([&] { driver->pulse_guide(2, kMaxMs + 1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(2, std::numeric_limits<int>::max()); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(2, -1); }, alpacacore::AlpacaError::InvalidValue);
    REQUIRE_NOTHROW(driver->pulse_guide(2, kMaxMs));
    CHECK(wait_for_pulse_guide_end(*driver, std::chrono::steady_clock::now() + std::chrono::seconds(2)) == 0);
    driver->set_connected(false);
}

// Falsified by: bisque_telescope_driver.cpp, find_home: return after the send without polling IsSlewComplete.
TEST_CASE("Bisque FindHome - polls IsSlewComplete until TheSkyX has homed", "[bisque][telescope][findhome]") {
    // FindHome is sent asynchronously and answers at once; the home is over when IsSlewComplete says so, however
    // long that takes (the 300 ms response bound here applies to each short exchange, not to the home).
    std::atomic<int> polls{0};
    alpacacore::test::FakeMountServer server([&polls](const std::string& command) -> std::string {
        if (command.find("FindHome") != std::string::npos) return "|No error. Error = 0.OK#";
        if (command.find("IsSlewComplete") != std::string::npos)
            return ++polls > 2 ? "|No error. Error = 0.1#" : "|No error. Error = 0.0#";
        return bisque_guide_responder(std::chrono::milliseconds(0), "")(command);
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()));
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    REQUIRE_NOTHROW(driver->find_home());
    CHECK(wait_real([&] { return driver->get_at_home(); }));
    CHECK(polls.load() == 3);
    driver->set_connected(false);
}

// An AbortSlew that lands as the FindHome reply comes back ends the home: its body asks TheSkyX nothing more.
// Falsified by: bisque_telescope_driver.cpp run_home_poll delete the "if (!owns()) return;" at the top of its loop (the
// retired body polls IsSlewComplete once more, for a home the client ended).
TEST_CASE("Bisque FindHome - an AbortSlew that lands on its reply ends it before the first IsSlewComplete",
          "[bisque][telescope][findhome][taskclock]") {
    alpacacore::test::Latch answered;
    ClockedBisque rig;
    const alpacacore::test::ReleaseLatchOnExit release{answered};
    rig.mount.find_home_ms = 1000000;  // TheSkyX homes until the Abort
    // Not a hold at a clock read: the first ones after the reply are under the locks AbortSlew needs, so it would wait
    // until the hold runs out and then race the body's first poll.
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).home_answered.set([&] { answered.block(); });
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(answered.wait_entered());
    REQUIRE(rig.mount.find_home_commands.load() == 1);
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    REQUIRE(rig.mount.slew_complete_queries.load() == 0);
    answered.release();
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(rig.mount.slew_complete_queries.load() == 0);
    // the AbortSlew's stop check (#3921), which may start late on a busy host
    CHECK(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 400, std::chrono::milliseconds(250)));
    CHECK_FALSE(rig.driver->get_at_home());
}

// #3371: an AbortSlew that lands while TheSkyX's last "complete" is on its way ends the home: the mount is not reported
// at home. The reply is held until the AbortSlew has ended the home; its own Abort() waits for that reply.
// Falsified by: bisque_telescope_driver.cpp run_home_poll delete the "if (!owns()) return;" after its loop (AtHome
// reads true for a home the client ended).
TEST_CASE("Bisque FindHome - an AbortSlew that lands on the last IsSlewComplete reply leaves AtHome false",
          "[bisque][telescope][findhome][taskclock]") {
    std::thread aborter;
    std::atomic<bool> arm{false};
    std::atomic<bool> aborted{false};
    std::atomic<int> code{-1};
    ClockedBisque rig;
    rig.mount.find_home_ms = 1000000;
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (command.find("IsSlewComplete") != std::string::npos && arm.exchange(false)) {
            aborter = std::thread([&] { code = error_code_of([&] { rig.driver->abort_slew(); }); });
            static_cast<void>(wait_real([&] { return aborted.load(); }));
        }
        return reply;
    });
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stopping.set([&] { aborted = true; });
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    rig.mount.find_home_ms = 0;  // the next reply is "complete"
    arm = true;
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(wait_real([&] { return code.load() != -1; }));
    if (aborter.joinable()) aborter.join();
    rig.set_edit({});
    REQUIRE(aborted.load());
    CHECK(code.load() == 0);
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK_FALSE(rig.driver->get_at_home());
    // the AbortSlew's stop check (#3921), which may start late on a busy host
    CHECK(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 400, std::chrono::milliseconds(250)));
}

// #3371: a FindHome that TheSkyX refuses after a disconnect has ended the session is not that home's failure to report.
// The reply is held until the disconnect has cleared the state; its close then waits for that reply.
// Falsified by: bisque_telescope_driver.cpp run_home_poll delete the "if (!owns()) return;" in `fail` (the retired body
// logs and keeps a FindHome failure).
TEST_CASE("Bisque FindHome - a refusal that comes back after a disconnect reports nothing",
          "[bisque][telescope][findhome][taskclock]") {
    alpacacore::test::Latch refusal;
    const alpacacore::test::CaseLog log("Bisque");
    ClockedBisque rig(false);
    // A response timeout far longer than the hold, so the refusal is what ends the exchange.
    auto info = loopback(rig.server.port());
    info.response_timeout_ms = 30000;
    rig.driver = alpacacore::vendor::bisque::create_bisque_telescope(0, info, rig.clock);
    rig.connect();
    const alpacacore::test::ReleaseLatchOnExit release{refusal};
    rig.mount.fail_find_home = 1;
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (command.find("FindHome") != std::string::npos) refusal.block();
        return reply;
    });
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(refusal.wait_entered());
    auto disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    CHECK(wait_real([&] { return !rig.driver->get_connected(); }, std::chrono::seconds(10)));
    refusal.release();
    CHECK_NOTHROW(disconnect.get());  // joins the body
    CHECK(rig.mount.find_home_commands.load() == 1);
    CHECK(log.count("FindHome failed") == 0);
}

// Falsified by: bisque_telescope_driver.cpp, find_home: drop last_error from the 300 s timeout message.
TEST_CASE("Bisque FindHome - the timeout names the last IsSlewComplete error", "[bisque][telescope][findhome]") {
    ClockedBisque rig;
    rig.mount.fail_slew_polls = 100000;        // every poll after the home answers a TheSkyX error
    REQUIRE_NOTHROW(rig.driver->find_home());  // returns at once; its body keeps the timeout (#2809)
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }));
    try {
        (void)rig.driver->get_slewing();
        FAIL("Expected the FindHome deadline");
    } catch (const alpacacore::AlpacaException& ex) {
        const std::string text = ex.what();
        CHECK(text.find("FindHome timed out after 300 seconds") != std::string::npos);
        CHECK(text.find("IsSlewComplete unavailable") != std::string::npos);
    }
    rig.driver->set_connected(false);  // a reconnect clears the kept error
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    CHECK_FALSE(rig.driver->get_at_home());
}

// Falsified by: bisque_telescope_driver.cpp, park: drop last_error from the 300 s timeout message.
TEST_CASE("Bisque Park - the timeout names the last IsParked error", "[bisque][telescope][park]") {
    ClockedBisque rig;
    rig.mount.fail_park_polls = 100000;   // every IsParked while the park runs answers a TheSkyX error
    REQUIRE_NOTHROW(rig.driver->park());  // returns at once; its body keeps the timeout (#2809)
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }));
    try {
        (void)rig.driver->get_slewing();
        FAIL("Expected the Park deadline");
    } catch (const alpacacore::AlpacaException& ex) {
        const std::string text = ex.what();
        CHECK(text.find("Park timed out after 300 seconds") != std::string::npos);
        CHECK(text.find("IsParked unavailable") != std::string::npos);
    }
    rig.mount.fail_park_polls = 0;
    rig.driver->set_connected(false);  // a reconnect clears the kept error
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    CHECK_NOTHROW(rig.driver->get_at_park());
}

// #2461: AtHome is set only by FindHome and every motion start clears it (ITelescopeV4). Each case homes first.
namespace {
void home(ClockedBisque& rig) {
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(wait_real([&] { return rig.driver->get_at_home(); }));
}
}  // namespace

TEST_CASE("Bisque AtHome - a second FindHome clears the previous result before its body starts",
          "[bisque][telescope][findhome]") {
    ClockedBisque rig;
    home(rig);
    bool at_start = true;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set([&] {
        at_start = rig.driver->get_at_home();
    });
    REQUIRE_NOTHROW(rig.driver->find_home());
    CHECK_FALSE(at_start);
}

TEST_CASE("Bisque AtHome - SlewToCoordinatesAsync and SlewToTargetAsync clear it (#2461)",
          "[bisque][telescope][findhome]") {
    ClockedBisque rig;
    home(rig);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK_FALSE(rig.driver->get_at_home());

    home(rig);
    rig.driver->set_target_right_ascension(6.0);
    rig.driver->set_target_declination(25.0);
    REQUIRE_NOTHROW(rig.driver->slew_to_target_async());
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("Bisque AtHome - a synchronous slew clears it (#2461)", "[bisque][telescope][findhome][taskclock]") {
    ClockedBisque rig;
    home(rig);
    rig.mount.slew_polls_needed = 1;
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    REQUIRE_NOTHROW(slewed.get());
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("Bisque AtHome - MoveAxis at a nonzero rate clears it and a stop does not (#2461)",
          "[bisque][telescope][findhome]") {
    ClockedBisque rig;
    home(rig);
    // A zero rate is a stop, not a motion start.
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));
    CHECK(rig.driver->get_at_home());
    REQUIRE_NOTHROW(rig.driver->move_axis(1, kJogRate));
    CHECK_FALSE(rig.driver->get_at_home());
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));
    CHECK_FALSE(rig.driver->get_at_home());

    home(rig);
    REQUIRE_NOTHROW(rig.driver->move_axis(0, -kJogRate));
    CHECK_FALSE(rig.driver->get_at_home());
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
}

// #2582: Bisque's MoveAxis stop is |rate| < 1e-9, strictly under. A rate of 1e-9 is no stop, and AxisRates does not
// list it, so it is refused; 1e-10, -1e-10 and the largest double under 1e-9 stop the axis.
TEST_CASE("Bisque MoveAxis - 1e-9 is refused and a smaller rate is a stop (#2582)",
          "[bisque][telescope][unit][moveaxis]") {
    const double stop_rate = GENERATE(1e-10, -1e-10, std::nextafter(1e-9, 0.0));
    CAPTURE(stop_rate);
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
    require_alpaca_error([&] { rig.driver->move_axis(0, 1e-9); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(rig.mount.move_starts.load() == 1);
    CHECK(rig.mount.move_stops.load() == 0);
    CHECK(rig.driver->get_slewing());
    REQUIRE_NOTHROW(rig.driver->move_axis(0, stop_rate));
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(rig.mount.move_starts.load() == 1);  // the stop started no jog
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2808: ITelescopeV4 MoveAxis raises InvalidValue for a rate outside AxisRates (ConformU "MoveAxis Primary/Secondary
// ... move axis value > maximum rate"). AxisRates ends at 512x sidereal on both axes, so a |rate| above the maximum is
// refused before the connection check and sends no start; exactly the maximum, either sign, still moves.
TEST_CASE("Bisque MoveAxis - a rate beyond the AxisRates maximum is InvalidValue and the maximum moves (#2808)",
          "[bisque][telescope][unit][moveaxis]") {
    const int axis = GENERATE(0, 1);
    const double sign = GENERATE(1.0, -1.0);
    CAPTURE(axis, sign);
    ClockedBisque rig;
    const double max_rate = rig.driver->get_axis_rate_range(axis).second;

    require_alpaca_error([&] { rig.driver->move_axis(axis, sign * (max_rate + 1.0)); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { rig.driver->move_axis(axis, sign * std::nextafter(max_rate, 10.0)); },
                         alpacacore::AlpacaError::InvalidValue);
    CHECK(rig.mount.move_starts.load() == 0);
    CHECK_FALSE(rig.driver->get_slewing());

    REQUIRE_NOTHROW(rig.driver->move_axis(axis, sign * max_rate));
    CHECK(rig.mount.move_starts.load() == 1);
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 0.0));

    // Argument validation precedes the connection check (#627).
    auto disconnected = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(rig.server.port()));
    require_alpaca_error([&] { disconnected->move_axis(axis, sign * (max_rate + 1.0)); },
                         alpacacore::AlpacaError::InvalidValue);
}

// Mull #2959: MoveAxis sends the index of the rate's open-loop preset in DoCommand(9,'direction|index'). Each preset
// rate must send its own index; a positive axis 0 rate is East (2).
TEST_CASE("Bisque Telescope Driver - MoveAxis sends the index of the open-loop rate preset and takes no other rate",
          "[bisque][telescope][unit][moveaxis]") {
    ClockedBisque rig;
    std::mutex starts_mutex;
    std::vector<std::string> starts;  // the 'direction|index' text of each DoCommand(9)
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        const auto at = command.find("DoCommand(9,'");
        if (at != std::string::npos) {
            const auto begin = at + 13;
            std::lock_guard<std::mutex> lock(starts_mutex);
            starts.push_back(command.substr(begin, command.find('\'', begin) - begin));
        }
        return reply;
    });
    const auto& presets = alpacacore::test::FakeBisqueMount::kOpenLoopRatesSidereal;
    for (int index = 0; index < 9; ++index) {
        CAPTURE(index);
        REQUIRE_NOTHROW(rig.driver->move_axis(0, presets[index] * 15.0411 / 3600.0));
        std::lock_guard<std::mutex> lock(starts_mutex);
        REQUIRE(starts.size() == static_cast<std::size_t>(index + 1));
        CHECK(starts.back() == "2|" + std::to_string(index));
    }
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    // A rate TheSkyX cannot turn the axis at is refused, not rounded, connected or not (#3909).
    auto disconnected = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(rig.server.port()));
    for (const double sidereal : {0.5, 1.5, 16.0, 300.0}) {
        CAPTURE(sidereal);
        for (const double rate : {sidereal * 15.0411 / 3600.0, -sidereal * 15.0411 / 3600.0}) {
            require_alpaca_error([&] { rig.driver->move_axis(0, rate); }, alpacacore::AlpacaError::InvalidValue);
            require_alpaca_error([&] { disconnected->move_axis(1, rate); }, alpacacore::AlpacaError::InvalidValue);
        }
    }
    {
        std::lock_guard<std::mutex> lock(starts_mutex);
        CHECK(starts.size() == 9);
    }
    // A client that sends the AxisRates value back through text loses its last digits.
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0041781));
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
}

TEST_CASE("Bisque AtHome - Park clears it (#2461)", "[bisque][telescope][findhome][taskclock]") {
    ClockedBisque rig;
    home(rig);
    rig.mount.park_polls_needed = 1;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    CHECK(advance_until(rig.clock, [&] { return ready(parked) && rig.driver->get_at_park(); }));
    REQUIRE_NOTHROW(parked.get());
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("Bisque AtHome - a PulseGuide clears it (#2461)", "[bisque][telescope][findhome][pulseguiding]") {
    ClockedBisque rig;
    home(rig);
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(5)) == 0);
    CHECK_FALSE(rig.driver->get_at_home());
}

TEST_CASE("Bisque AtHome - Tracking on clears it and Tracking off does not (#2461)", "[bisque][telescope][findhome]") {
    ClockedBisque rig;
    home(rig);
    REQUIRE_NOTHROW(rig.driver->set_tracking(false));
    CHECK(rig.driver->get_at_home());
    REQUIRE_NOTHROW(rig.driver->set_tracking(true));
    CHECK_FALSE(rig.driver->get_at_home());
}

// #2807: ITelescopeV4 Tracking = true raises InvalidWhileParked while AtPark is true (ConformU "Parked:Tracking =
// true"), and no SetTracking reaches TheSkyX. Tracking = false stays allowed on a parked mount and is sent.
TEST_CASE("Bisque Tracking - true is refused while parked and false is still sent (#2807)",
          "[bisque][telescope][unit][park]") {
    ClockedBisque rig;
    rig.driver->set_connected(false);
    rig.mount.parked = true;  // the connect reads IsParked
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    REQUIRE(rig.driver->get_at_park());
    const int sends = rig.mount.set_tracking_commands.load();

    require_alpaca_error([&] { rig.driver->set_tracking(true); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(rig.mount.set_tracking_commands.load() == sends);

    REQUIRE_NOTHROW(rig.driver->set_tracking(false));
    CHECK(rig.mount.set_tracking_commands.load() == sends + 1);
    CHECK_FALSE(rig.driver->get_tracking());
    CHECK(rig.driver->get_at_park());
}

TEST_CASE("Bisque AbortSlew - a getter does not stall behind a pending pulse guide",
          "[bisque][telescope][pulseguiding]") {
    auto entered = std::make_shared<std::atomic<bool>>(false);
    auto base = bisque_guide_responder(std::chrono::milliseconds(1500), "|No error. Error = 0.OK#");
    alpacacore::test::FakeMountServer server([entered, base](const std::string& command) {
        if (command.find("MoveTelescope") != std::string::npos) entered->store(true);
        return base(command);
    });
    REQUIRE(server.ok());
    auto info = loopback(server.port());
    info.response_timeout_ms = 3000;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, info);
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    REQUIRE_NOTHROW(driver->pulse_guide(2, 5000));
    const auto entered_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!entered->load() && std::chrono::steady_clock::now() < entered_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(entered->load());

    // AbortSlew waits for the guide reply (it cannot send on the busy socket);
    // it must do so without holding the driver mutex.
    std::thread aborter([&] { driver->abort_slew(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    const auto read_start = std::chrono::steady_clock::now();
    CHECK_FALSE(driver->get_slewing());
    CHECK(std::chrono::steady_clock::now() - read_start < std::chrono::milliseconds(300));
    aborter.join();
    driver->set_connected(false);
}

TEST_CASE("Bisque PulseGuide - a start after AbortSlew returns at once while the superseded guide is still blocked",
          "[bisque][telescope][pulseguiding]") {
    auto calls = std::make_shared<std::atomic<int>>(0);
    auto base = bisque_guide_responder(std::chrono::milliseconds(0), "|No error. Error = 0.OK#");
    alpacacore::test::FakeMountServer server([calls, base](const std::string& command) {
        if (command.find("MoveTelescope") != std::string::npos && calls->fetch_add(1) == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        }
        return base(command);
    });
    REQUIRE(server.ok());
    auto info = loopback(server.port());
    info.response_timeout_ms = 3000;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, info);
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    REQUIRE_NOTHROW(driver->pulse_guide(2, 5000));
    const auto entered_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (calls->load() == 0 && std::chrono::steady_clock::now() < entered_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(calls->load() == 1);

    std::thread aborter([&] { driver->abort_slew(); });
    // AbortSlew clears IsPulseGuiding before it waits on the wrapper; wait for that state, not for time.
    REQUIRE(wait_for_pulse_guide_end(*driver, std::chrono::steady_clock::now() + std::chrono::seconds(1)) == 0);
    const auto start = std::chrono::steady_clock::now();
    REQUIRE_NOTHROW(driver->pulse_guide(0, 100));
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(300));
    aborter.join();
    // The superseded guide's reply must not clear or fail the new guide's state.
    CHECK(wait_for_pulse_guide_end(*driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    CHECK(calls->load() == 2);
    driver->set_connected(false);
}

TEST_CASE("Bisque PulseGuide - a failed guide's error is dropped by disconnect and reconnect",
          "[bisque][telescope][pulseguiding]") {
    alpacacore::test::FakeMountServer server([](const std::string& command) -> std::string {
        if (command.find("MoveTelescope") != std::string::npos) {
            return "|No error. Error = 0.TypeError: Telescope not connected#";
        }
        return bisque_guide_responder(std::chrono::milliseconds(0), "")(command);
    });
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()));
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    REQUIRE_NOTHROW(driver->pulse_guide(0, 100));
    CHECK(wait_for_pulse_guide_end(*driver, std::chrono::steady_clock::now() + std::chrono::seconds(2)) ==
          alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("Bisque PulseGuide - a short pulse keeps the configured response timeout",
          "[bisque][telescope][pulseguiding]") {
    // MoveTelescope runs at TheSkyX's fixed speed, not the requested duration,
    // so a 100 ms pulse may take longer than 100 ms + margin; the bound must
    // never drop below the configured response timeout (3000 ms here).
    alpacacore::test::FakeMountServer server(
        bisque_guide_responder(std::chrono::milliseconds(1500), "|No error. Error = 0.OK#"));
    REQUIRE(server.ok());
    auto info = loopback(server.port());
    info.response_timeout_ms = 3000;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, info);
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    REQUIRE_NOTHROW(driver->pulse_guide(2, 100));
    CHECK(wait_for_pulse_guide_end(*driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    driver->set_connected(false);
}

// open-astro#1786: the base class's individual guide-rate setters read the pair through the connection-checking
// getter first, so an out-of-range GuideRateRightAscension or GuideRateDeclination write on a disconnected mount
// answered NotConnected instead of InvalidValue.
TEST_CASE("Bisque Telescope Driver - individual guide-rate range errors precede NotConnected",
          "[bisque][telescope][unit][guiderate]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);
    constexpr double kSiderealDegPerSec = 15.0411 / 3600.0;
    for (const double bad : {kSiderealDegPerSec * 1.5, -0.001, 99999.0, std::numeric_limits<double>::quiet_NaN()}) {
        require_alpaca_error([&] { driver->set_guide_rate_right_ascension(bad); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_guide_rate_declination(bad); }, alpacacore::AlpacaError::InvalidValue);
    }
    // An in-range value still reaches the connection check.
    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(0.002); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_guide_rate_declination(0.002); }, alpacacore::AlpacaError::NotConnected);
}

// open-astro#1786: Bisque stores one rate per axis, so writing one axis keeps the other, and a refused write keeps
// both.
TEST_CASE("Bisque Telescope Driver - individual guide-rate writes keep the other axis",
          "[bisque][telescope][unit][guiderate]") {
    ConnectedFakeBisque mount;
    auto& driver = mount.driver;
    driver->set_guide_rate({0.001, 0.002});
    driver->set_guide_rate_right_ascension(0.003);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.002);
    driver->set_guide_rate_declination(0.004);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.004);

    require_alpaca_error([&] { driver->set_guide_rate_right_ascension(-1.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_guide_rate_declination(99999.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_guide_rate().ra == 0.003);
    CHECK(driver->get_guide_rate().dec == 0.004);
}

TEST_CASE("Bisque Telescope Driver - out-of-range guide rates are InvalidValue and leave the rate unchanged (#775)",
          "[bisque][telescope][unit][guiderate]") {
    ConnectedFakeBisque mount;  // GuideRate reads need a connection (#2102)
    auto& driver = mount.driver;

    constexpr double kSiderealDegPerSec = 15.0411 / 3600.0;
    const auto before = driver->get_guide_rate();

    SECTION("negative or above one sidereal rate, either axis") {
        require_alpaca_error([&]() { driver->set_guide_rate({-5.0, 0.002}); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_guide_rate({0.002, 99999.0}); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_guide_rate({0.002, -0.001}); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_guide_rate({kSiderealDegPerSec * 1.01, 0.002}); },
                             alpacacore::AlpacaError::InvalidValue);
        CHECK(driver->get_guide_rate().ra == before.ra);
        CHECK(driver->get_guide_rate().dec == before.dec);
    }
    SECTION("the boundaries 0 and 1x sidereal are accepted") {
        REQUIRE_NOTHROW(driver->set_guide_rate({0.0, kSiderealDegPerSec}));
        CHECK(driver->get_guide_rate().ra == 0.0);
        CHECK(driver->get_guide_rate().dec == kSiderealDegPerSec);
    }
}

// Mull #2959: before any GuideRate write, both axes read the default of half sidereal.
TEST_CASE("Bisque Telescope Driver - the guide rate starts at half sidereal on both axes",
          "[bisque][telescope][unit][guiderate]") {
    ConnectedFakeBisque mount;
    CHECK(mount.driver->get_guide_rate().ra == 0.5 * 15.0411 / 3600.0);
    CHECK(mount.driver->get_guide_rate().dec == 0.5 * 15.0411 / 3600.0);
}

// open-astro#1112: the synchronous slew wait used to swallow every poll error and
// report a persistent TheSkyX fault as a 120 s timeout.
TEST_CASE("Bisque sync slew - a transient poll failure is tolerated and a persistent one is named",
          "[bisque][telescope][slewfailure]") {
    auto fail_polls = std::make_shared<std::atomic<int>>(1);  // failures still to serve
    auto polls = std::make_shared<std::atomic<int>>(0);
    alpacacore::test::FakeMountServer server([fail_polls, polls](const std::string& command) {
        if (command.find("ConnectAndDoNotUnpark") != std::string::npos) return "1#";
        if (command.find("GetRaDec") != std::string::npos) return "|No error. Error = 0.5.5,20.0#";
        if (command.find("GetAzAlt") != std::string::npos) return "|No error. Error = 0.100.0,45.0#";
        if (command.find("IsParked") != std::string::npos) return "|No error. Error = 0.false#";
        if (command.find("IsTracking") != std::string::npos)
            return "|No error. Error = 0.1#";  // slews need Tracking (#1274)
        if (command.find("IsSlewComplete") != std::string::npos) {
            polls->fetch_add(1);
            if (fail_polls->load() != 0) {
                if (fail_polls->load() > 0) fail_polls->fetch_sub(1);
                return "|No error. Error = 1.IsSlewComplete unavailable#";
            }
            return "|No error. Error = 0.1#";
        }
        return "|No error. Error = 0.OK#";
    });
    REQUIRE(server.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()), clock);
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);

    // One failure, then success: one 1 s poll sleep, then the landing gate's 500 ms sleep (#2410), which the
    // helper's 1 s step wakes.
    const auto start = clock.now();
    auto first = async_on_clock(clock, [&] { driver->slew_to_coordinates(5.5, 20.0); });
    CHECK(advance_until(clock, [&] { return ready(first); }));
    CHECK_NOTHROW(first.get());
    CHECK(polls->load() == 3);  // the failure, the completion, and the one asked with the landing's second read
    CHECK(clock.now() - start == std::chrono::seconds(2));

    // Persistent failure: the error names the poll failure, not the timeout, and
    // the slew is not reported complete.
    fail_polls->store(-1);
    polls->store(0);
    const auto second_start = clock.now();
    auto second = async_on_clock(clock, [&] { driver->slew_to_coordinates(5.5, 20.0); });
    CHECK(advance_until(clock, [&] { return ready(second); }));
    try {
        second.get();
        FAIL("Expected poll failure");
    } catch (const alpacacore::AlpacaException& ex) {
        const std::string what = ex.what();
        CHECK(what.find("Slew completion poll failed 3 times in a row") != std::string::npos);
        CHECK(what.find("TheSkyX error") != std::string::npos);
        CHECK(what.find("timed out") == std::string::npos);
    }
    CHECK(polls->load() == 3);
    CHECK(clock.now() - second_start == std::chrono::seconds(2));
    driver->set_connected(false);
}

// open-astro#865: every wait in the driver reads the TaskClock, so these cases
// move virtual time with advance() where they used to sleep for seconds.
TEST_CASE("Bisque park - the poll sleeps on the task clock and completes without real waiting",
          "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 2;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    CHECK(advance_until(rig.clock, [&] { return ready(parked) && rig.driver->get_at_park(); }));
    REQUIRE_NOTHROW(parked.get());
    // Two polls that said "not yet" (one 1 s sleep each), then the third.
    CHECK(rig.mount.park_polls.load() == 3);
    CHECK(rig.virtual_elapsed() == std::chrono::seconds(2));
}

TEST_CASE("Bisque park - a park that never completes times out after 300 virtual seconds",
          "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    CHECK(advance_until(rig.clock, [&] { return ready(parked) && motion_failed(*rig.driver); }));
    REQUIRE_NOTHROW(parked.get());
    // #2809: AtPark raises the kept timeout instead of reading false.
    require_alpaca_error([&] { (void)rig.driver->get_at_park(); }, alpacacore::AlpacaError::DriverException);
    // Polls at t=0..299 s inclusive; the 300th second trips util::park_time_budget() (#2824).
    CHECK(rig.mount.park_polls.load() == 300);
}

namespace {
// A connected Bisque driver whose replies may be held for seconds (`is_parked_ms`, `find_home_ms`) without timing
// out, over the stateful mount fake; `fail_find_home` answers FindHome with a TheSkyX error.
struct HeldReplyBisque {
    alpacacore::test::FakeBisqueMount mount;
    alpacacore::test::FakeTaskClock clock;
    std::atomic<bool> fail_find_home{false};
    alpacacore::test::FakeMountServer server{[this](const std::string& command) {
        if (fail_find_home.load() && command.find("FindHome") != std::string::npos) {
            return std::string("|No error. Error = 0.TypeError: FindHome failed#");
        }
        return mount.responder()(command);
    }};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    HeldReplyBisque() {
        REQUIRE(server.ok());
        auto info = loopback(server.port());
        info.response_timeout_ms = 5000;
        driver = alpacacore::vendor::bisque::create_bisque_telescope(0, info, clock);
        REQUIRE_NOTHROW(driver->set_connected(true));
        pause_poll(*driver);
    }
    ~HeldReplyBisque() { driver->set_connected(false); }
    int is_parked_count() const {
        const auto ledger = mount.ledger();
        return static_cast<int>(std::count(ledger.begin(), ledger.end(), "IsParked"));
    }
};
}  // namespace

// #2809: ITelescopeV4 makes Park and FindHome asynchronous: each returns at once, and AtPark, AtHome and Slewing
// report the outcome. Each call runs on std::async so a call that still waits fails the case instead of hanging it.
TEST_CASE("Bisque Park - returns at once and Slewing reads true until AtPark (#2809)",
          "[bisque][telescope][taskclock][park]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 2;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    // No clock advance: an asynchronous Park returns without its IsParked poll.
    CHECK(parked.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK(advance_until(rig.clock, [&] { return ready(parked) && rig.driver->get_at_park(); }));
    REQUIRE_NOTHROW(parked.get());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque FindHome - returns at once and Slewing reads true until AtHome (#2809)",
          "[bisque][telescope][findhome]") {
    ClockedBisque rig;
    rig.mount.find_home_ms = 1000000;  // TheSkyX homes until the case ends it
    auto homed = std::async(std::launch::async, [&] { rig.driver->find_home(); });
    CHECK(homed.wait_for(std::chrono::milliseconds(500)) == std::future_status::ready);
    REQUIRE(wait_real([&] { return rig.mount.find_home_commands.load() == 1; }));
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
    rig.mount.find_home_ms = 0;  // the home ends; the body's next IsSlewComplete sees it
    CHECK(advance_until(rig.clock, [&] { return rig.driver->get_at_home(); }));
    REQUIRE_NOTHROW(homed.get());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque Park - a failed Park keeps its error in AtPark, AtHome and Slewing until a reconnect (#2809)",
          "[bisque][telescope][taskclock][park]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;  // never parks: the poll times out after 300 s (#2824)
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    CHECK(parked.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    const auto kept = [&] {
        try {
            (void)rig.driver->get_at_park();
            return false;
        } catch (const alpacacore::AlpacaException&) {
            return true;
        }
    };
    CHECK(advance_until(rig.clock, [&] { return ready(parked) && kept(); }));
    for (int read = 0; read < 2; ++read) {  // kept, not raised once
        require_alpaca_error([&] { (void)rig.driver->get_at_park(); }, alpacacore::AlpacaError::DriverException);
        require_alpaca_error([&] { (void)rig.driver->get_at_home(); }, alpacacore::AlpacaError::DriverException);
        require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
    }
    rig.driver->set_connected(false);
    rig.mount.park_polls_needed = 0;
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    CHECK_NOTHROW(rig.driver->get_at_park());
    CHECK_NOTHROW(rig.driver->get_slewing());
}

TEST_CASE("Bisque Park - a superseded Park whose poll then reads parked does not set AtPark (#2809)",
          "[bisque][telescope][park]") {
    std::atomic<bool> stopping{false};
    HeldReplyBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stopping.set([&] { stopping = true; });
    rig.mount.is_parked_ms = 1500;             // holds Park 1's first IsParked reply, which then reads parked
    const int before = rig.is_parked_count();  // the connect asks IsParked too
    REQUIRE_NOTHROW(rig.driver->park());
    const auto polled = [&] { return rig.is_parked_count() > before; };
    REQUIRE(wait_real(polled));  // the reply is held from here
    // AbortSlew clears parking_ at once, then waits for the link behind the held reply.
    auto aborted = std::async(std::launch::async, [&] { rig.driver->abort_slew(); });
    REQUIRE(wait_real([&] { return stopping.load(); }));
    // FindHome supersedes Park 1's body while its IsParked reply is still held.
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE_NOTHROW(aborted.get());
    CHECK(wait_real([&] { return rig.driver->get_at_home(); }));
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE(
    "Bisque Park - a FindHome whose start lags its state write still retires a Park poll that reads parked (#2809)",
    "[bisque][telescope][park]") {
    std::atomic<bool> stopping{false};
    HeldReplyBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stopping.set([&] { stopping = true; });
    rig.mount.is_parked_ms = 1500;  // Park 1's first IsParked reply is held, then reads parked
    const int before = rig.is_parked_count();
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(wait_real([&] { return rig.is_parked_count() > before; }));
    auto aborted = std::async(std::launch::async, [&] { rig.driver->abort_slew(); });
    REQUIRE(wait_real([&] { return stopping.load(); }));
    // FindHome has set homing_ but not yet started its body when Park 1's held reply comes back: the hook holds the
    // start until Park 1's body has had time to write (or 3 s pass).
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set([&] {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!rig.driver->get_at_park() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
    REQUIRE_NOTHROW(rig.driver->find_home());
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set(nullptr);
    REQUIRE_NOTHROW(aborted.get());
    CHECK(wait_real([&] { return rig.driver->get_at_home(); }));
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque FindHome - a failed FindHome keeps its error in AtHome and Slewing until the next command (#2809)",
          "[bisque][telescope][findhome]") {
    HeldReplyBisque rig;
    rig.fail_find_home = true;
    REQUIRE_NOTHROW(rig.driver->find_home());
    const auto kept = [&] {
        try {
            (void)rig.driver->get_at_home();
            return false;
        } catch (const alpacacore::AlpacaException&) {
            return true;
        }
    };
    REQUIRE(wait_real(kept));
    for (int read = 0; read < 2; ++read) {  // kept, not raised once
        require_alpaca_error([&] { (void)rig.driver->get_at_home(); }, alpacacore::AlpacaError::DriverException);
        CHECK_FALSE(rig.driver->get_at_park());  // no Park failed (#3702)
        require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
    }
    REQUIRE_NOTHROW(rig.driver->abort_slew());  // the next motion command clears it
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE(
    "Bisque FindHome - an AbortSlew during the home retires it: Slewing reads false and AtHome stays false (#2809)",
    "[bisque][telescope][findhome]") {
    HeldReplyBisque rig;
    rig.mount.find_home_ms = 1500;  // TheSkyX's home loop holds the reply
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(rig.driver->get_slewing());
    // AbortSlew clears the home at once, then waits for the link behind the held FindHome reply.
    auto aborted = std::async(std::launch::async, [&] { rig.driver->abort_slew(); });
    REQUIRE_NOTHROW(aborted.get());  // its Abort() went out after the FindHome reply
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK(rig.driver->get_slewing());  // until the stop check has verified the stop (#3921)
    // In 500 ms steps: a 1 s step would use up a whole stop round of the check.
    CHECK(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 8, std::chrono::milliseconds(500)));
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque sync slew - the poll sleep and completion run on the task clock", "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 3;
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    CHECK_NOTHROW(slewed.get());
    CHECK(rig.mount.slew_polls.load() == 4);
    // Three 1 s poll sleeps, then the landing gate's 500 ms sleep (#2410), which the helper's 1 s step wakes.
    CHECK(rig.virtual_elapsed() == std::chrono::seconds(4));
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque sync slew - a slew that never completes times out after 120 virtual seconds",
          "[bisque][telescope][taskclock][goto-safety]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    try {
        slewed.get();
        FAIL("Expected the slew deadline");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("Slew timed out after 120 seconds") != std::string::npos);
    }
    CHECK(rig.mount.slew_polls.load() == 121);
    // #2410: the deadline stops the mount, and Slewing raises the failure. #2699: the stop runs on its own slot.
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK_FALSE(rig.mount.slewing.load());
    require_alpaca_error([&] { (void)rig.driver->get_slewing(); }, alpacacore::AlpacaError::DriverException);
}

TEST_CASE("Bisque sync slew - the settle time is a task-clock sleep after completion",
          "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    rig.driver->set_slew_settle_time(5);
    auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    // The first poll reports completion; the landing gate's second read follows 500 ms later (#2410), and the
    // 5 s settle comes after it.
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    rig.clock.advance(std::chrono::milliseconds(500));
    rig.clock.wait_for_woken_settled(std::chrono::seconds(2));
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    rig.clock.advance(std::chrono::seconds(4));
    rig.clock.wait_for_woken_settled(std::chrono::seconds(2));
    CHECK_FALSE(ready(slewed));
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(slewed.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    CHECK_NOTHROW(slewed.get());
    CHECK(rig.mount.slew_polls.load() == 1);
}

// #3371: a tick that sampled a slew's end while the slew was running, and publishes after another one has applied the
// landing, changes nothing: the settle time runs on from that landing.
// Falsified by: bisque_telescope_driver.cpp probe() applies the slew outcome without "&& slewing_cached_" (the late
// tick lands the slew again, and the settle time starts over).
TEST_CASE("Bisque slew - a tick that publishes after the landing does not start the settle time again",
          "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    rig.driver->set_slew_settle_time(5);
    rig.driver->slew_to_coordinates_async(5.5, 20.0);  // where the mount is: complete at the first poll
    REQUIRE(poll_now(*rig.driver));                    // the landing gate's first still sample
    rig.clock.advance(alpacacore::util::kStillSampleSpacing);
    alpacacore::vendor::bisque::probe_before_publish_for_testing(*rig.driver, [&] {
        CHECK(poll_now(*rig.driver));  // lands the slew
        rig.clock.advance(std::chrono::seconds(4));
    });
    CHECK(rig.driver->get_slewing());  // the settle time
    rig.clock.advance(std::chrono::seconds(1));
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque sync slew - Slewing is held for 8 task-clock seconds while the slew waits",
          "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    const int polls_in_wait = rig.mount.slew_polls.load();
    // Inside the window a Slewing read is answered without asking TheSkyX.
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.slew_polls.load() == polls_in_wait);
    rig.clock.advance(std::chrono::seconds(9));
    rig.clock.wait_for_woken_settled(std::chrono::seconds(2));
    // Past the window the wait loop polls TheSkyX; the status poll leaves IsSlewComplete to it, and a Slewing
    // read never asks.
    const int before = rig.mount.slew_polls.load();
    poll_now(*rig.driver);
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.slew_polls.load() == before);
    rig.mount.slew_polls_needed = 0;
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    CHECK_NOTHROW(slewed.get());
}

TEST_CASE("Bisque async slew - Slewing reads true until a status tick sees TheSkyX report the slew complete",
          "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(rig.driver->get_slewing());
    rig.clock.advance(std::chrono::seconds(1));
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.slew_polls.load() == 0);  // a Slewing read never asks TheSkyX
    // The next status tick asks the mount, inside the 8 s hold too (decision 0022 rule 3, #2719).
    poll_now(*rig.driver);
    CHECK(rig.mount.slew_polls.load() == 1);
    // #2410: the slew end starts the landing gate; the next tick's read shows the mount still on its target.
    CHECK(rig.driver->get_slewing());
    rig.clock.advance(std::chrono::seconds(1));
    poll_now(*rig.driver);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.mount.slew_polls.load() == 1);  // the fake counts only the polls of a slew in flight
}

// #4050: while the landing gate is still settling after TheSkyX reports the slew complete, SyncToCoordinates must be
// refused with InvalidOperation instead of shifting coordinates and triggering a false far-miss failure.
TEST_CASE("Bisque async slew - SyncToCoordinates is refused while landing check is settling (#4050)",
          "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    // First status tick sees TheSkyX report complete and starts the landing gate (still Settling).
    poll_now(*rig.driver);
    REQUIRE(rig.driver->get_slewing());
    const double ra_before = rig.mount.ra_hours.load();
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->sync_to_coordinates(6.0, 20.0); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount.ra_hours.load() == ra_before);
    rig.clock.advance(std::chrono::seconds(1));
    poll_now(*rig.driver);
    CHECK_NOTHROW(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_slewing());
}

// Decision 0022: the 8 s Slewing hold is a util::HoldWindow armed by every slew command. Slewing reads true inside
// it, and the status poll asks TheSkyX from the first tick on: landing never waits for the hold (rule 3, #2719).
TEST_CASE("Bisque hold window - the status poll asks TheSkyX at once after a slew command",
          "[bisque][telescope][hold-window]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 1000;  // TheSkyX keeps reporting the slew in flight
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(poll_now(*rig.driver));
    CHECK(rig.mount.slew_complete_queries.load() == 1);
    CHECK(rig.driver->get_slewing());
    CHECK(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
}

// A retarget inside the hold asks TheSkyX about the slew in flight (rule 3, #2719): while it reads in flight, the
// retarget is the driver's own slew and is not refused for Tracking.
TEST_CASE("Bisque hold window - a retarget inside the hold asks TheSkyX about the slew in flight",
          "[bisque][telescope][hold-window]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 1000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(1));
    rig.mount.tracking = false;  // an IsTracking read would refuse the retarget
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    CHECK(rig.mount.slew_commands.load() == 2);
    CHECK(rig.mount.slew_complete_queries.load() == 1);
    rig.mount.tracking = true;
}

// #2719: a retarget's guard reads a "complete" with the mount still at its start, far from the target, as the slew
// not started yet: the retarget is the driver's own slew and is not refused for Tracking.
TEST_CASE("Bisque hold window - a retarget treats a complete read at the start position as its own slew in flight",
          "[bisque][telescope][hold-window]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg and reports every slew complete at once
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    rig.clock.advance(std::chrono::seconds(1));
    rig.mount.tracking = false;  // an IsTracking read would refuse the retarget
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.2, 25.0));
    CHECK(rig.mount.slew_complete_queries.load() == 1);
    CHECK(rig.mount.slew_commands.load() == 2);
    rig.mount.tracking = true;
}

// Rule 2: a retarget whose guard sees the earlier slew landed clears the window, even when the retarget is then
// refused for Tracking.
TEST_CASE("Bisque hold window - a retarget that finds the earlier slew landed clears the window",
          "[bisque][telescope][hold-window]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg and reports every slew complete at once
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));  // on target already: lands at once
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
    rig.mount.tracking = false;
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(6.0, 25.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(alpacacore::vendor::bisque::slew_hold_cleared_for_testing(*rig.driver));
    CHECK_FALSE(rig.driver->get_slewing());
    rig.mount.tracking = true;
}

// Decision 0022 rule 2: the window is armed before SlewToRaDec goes out, so a client that reads Slewing while the
// command is on the wire already reads true, in both slew forms (#1832).
TEST_CASE("Bisque hold window - Slewing reads true while SlewToRaDec is on the wire",
          "[bisque][telescope][hold-window]") {
    const bool async = GENERATE(false, true);
    ClockedBisque rig;
    std::atomic<int> seen{-1};
    rig.mount.on_slew_command = [&] { seen = rig.driver->get_slewing() ? 1 : 0; };
    if (async) {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    } else {
        slew_to_coordinates_landing(rig, 5.5, 20.0);  // TheSkyX reports it complete at the first poll
    }
    CHECK(seen.load() == 1);
}

// A SlewToRaDec that TheSkyX refuses started nothing: the slew it would have been leaves no Slewing and no window
// behind, and the status poll past 8 s asks TheSkyX nothing about it.
TEST_CASE("Bisque hold window - a slew whose SlewToRaDec fails leaves Slewing false and no window",
          "[bisque][telescope][hold-window]") {
    const bool async = GENERATE(false, true);
    ClockedBisque rig;
    rig.mount.fail_slew_commands = 1;
    if (async) {
        CHECK_THROWS_AS(rig.driver->slew_to_coordinates_async(5.5, 20.0), alpacacore::AlpacaException);
    } else {
        CHECK_THROWS_AS(rig.driver->slew_to_coordinates(5.5, 20.0), alpacacore::AlpacaException);
    }
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
    rig.clock.advance(std::chrono::seconds(9));
    CHECK(poll_now(*rig.driver));
    CHECK(rig.mount.slew_complete_queries.load() == 0);
    CHECK_FALSE(rig.driver->get_slewing());
}

// A refused retarget leaves the accepted slew's window as it was: it still closes 8 s after that slew's command,
// not 8 s after the refused one.
TEST_CASE("Bisque hold window - a failed retarget keeps the accepted slew's window",
          "[bisque][telescope][hold-window]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 1000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(3));
    rig.mount.fail_slew_commands = 1;
    CHECK_THROWS_AS(rig.driver->slew_to_coordinates_async(6.0, 25.0), alpacacore::AlpacaException);
    CHECK(rig.driver->get_slewing());
    rig.clock.advance(std::chrono::milliseconds(4999));
    CHECK(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
    CHECK(rig.driver->get_slewing());
    rig.clock.advance(std::chrono::milliseconds(1));
    CHECK_FALSE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
    CHECK(rig.driver->get_slewing());  // TheSkyX still reports the accepted slew in flight
}

// The refused retarget also leaves the accepted SlewToCoordinates that is waiting for its slew the owner of Slewing:
// when that slew completes, the wait lowers Slewing at once, without a status poll.
TEST_CASE("Bisque hold window - a failed retarget leaves a waiting SlewToCoordinates the owner of Slewing",
          "[bisque][telescope][hold-window]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the wait loop sleeps between its polls
    rig.mount.fail_slew_commands = 1;
    CHECK_THROWS_AS(rig.driver->slew_to_coordinates_async(6.0, 25.0), alpacacore::AlpacaException);
    rig.mount.slew_polls_needed = 0;
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    CHECK_NOTHROW(slewed.get());
    CHECK_FALSE(rig.driver->get_slewing());
}

// Rule 2's clear sites past the slew's own flag: a disconnect, an AbortSlew and the landing a SlewToCoordinates
// sees inside the hold each close the window (a Slewing read cannot tell, as each also lowers the flag).
TEST_CASE("Bisque hold window - a disconnect, an AbortSlew or a landing inside the hold closes the window",
          "[bisque][telescope][hold-window]") {
    ClockedBisque rig;
    SECTION("a disconnect") {
        rig.mount.slew_polls_needed = 1000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
        rig.driver->set_connected(false);
        CHECK_FALSE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
    }
    SECTION("a disconnect of a lost link") {
        // The lost-link branch of set_connected(false) clears the window too. The loss is declared only once the
        // fault has stood 30 s, past the 8 s window, so the deadline itself is read: cleared, not merely expired.
        rig.mount.slew_polls_needed = 1000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
        rig.mount.mute = true;
        for (int i = 0; i < 3; ++i) CHECK(poll_now(*rig.driver));
        rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
        CHECK_FALSE(poll_now(*rig.driver));
        REQUIRE_FALSE(rig.driver->get_connected());
        REQUIRE_FALSE(alpacacore::vendor::bisque::slew_hold_cleared_for_testing(*rig.driver));  // expired, not cleared
        REQUIRE_NOTHROW(rig.driver->set_connected(false));
        CHECK(alpacacore::vendor::bisque::slew_hold_cleared_for_testing(*rig.driver));
        rig.mount.mute = false;
    }
    SECTION("an AbortSlew") {
        rig.mount.slew_polls_needed = 1000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
        REQUIRE_NOTHROW(rig.driver->abort_slew());
        CHECK_FALSE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
    }
    SECTION("a SlewToCoordinates landing") {
        slew_to_coordinates_landing(rig, 5.5, 20.0);  // TheSkyX reports it complete at the first poll
        CHECK(rig.virtual_elapsed() < std::chrono::seconds(8));
        CHECK_FALSE(rig.driver->get_slewing());
        CHECK_FALSE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
    }
}

// Decision 0010 replaces the 2 s position cache: a read is served from the snapshot however old it is (stale is
// not lost), and only a status tick asks TheSkyX again.
TEST_CASE("Bisque snapshot - a position read never asks TheSkyX, however old the frame",
          "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    const int after_connect = rig.mount.position_reads.load();
    CHECK(rig.driver->get_right_ascension() == 5.5);
    rig.clock.advance(std::chrono::seconds(10));
    CHECK(rig.driver->get_right_ascension() == 5.5);
    CHECK(rig.driver->get_declination() == 20.0);
    CHECK(rig.mount.position_reads.load() == after_connect);
    rig.mount.ra_hours = 6.25;
    CHECK(poll_now(*rig.driver));
    CHECK(rig.mount.position_reads.load() == after_connect + 1);
    CHECK(rig.driver->get_right_ascension() == 6.25);
}

TEST_CASE("Bisque snapshot - the alt-az read is served from the frame too", "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    const int after_connect = rig.mount.altaz_reads.load();
    static_cast<void>(rig.driver->get_azimuth());
    rig.clock.advance(std::chrono::seconds(10));
    CHECK(rig.driver->get_altitude() == 45.0);
    CHECK(rig.driver->get_azimuth() == 100.0);
    CHECK(rig.mount.altaz_reads.load() == after_connect);
    CHECK(poll_now(*rig.driver));
    CHECK(rig.mount.altaz_reads.load() == after_connect + 1);
}

// #1298: the LST helper cut UTC to whole seconds. #1807: SiderealTime follows the TheSkyX clock, so the fake clock
// drives it and the check needs no sleep.
TEST_CASE("Bisque Telescope Driver - SiderealTime follows the clock to under a second", "[bisque][telescope][unit]") {
    ClockedBisque rig;
    rig.driver->set_site_longitude(151.215297);
    const double first = rig.driver->get_sidereal_time();
    rig.clock.advance(std::chrono::milliseconds(300));
    double moved_s = (rig.driver->get_sidereal_time() - first) * 3600.0;
    if (moved_s < -43200.0) {
        moved_s += 86400.0;  // wrapped past 24 h between the reads
    }
    CHECK(moved_s == Catch::Approx(0.3 * 1.00273790935).margin(0.01));
}

// #1807: SiderealTime and DestinationSideOfPier use the TheSkyX computer's clock, the one UTCDate answers from.
namespace {
constexpr double kSydneyLongitude = 151.215297;
double lst_at_millis(int64_t millis) {
    return alpacacore::util::local_sidereal_hours(
        std::chrono::system_clock::time_point(std::chrono::milliseconds(millis)), kSydneyLongitude);
}
double hours_apart(double a, double b) {
    const double d = std::fmod(std::abs(a - b), 24.0);
    return std::min(d, 24.0 - d);
}
}  // namespace

TEST_CASE("Bisque SiderealTime - answers LST of the remote clock, not the bridge host clock",
          "[bisque][telescope][utcdate][sidereal]") {
    ClockedBisque rig;
    rig.driver->set_site_longitude(kSydneyLongitude);
    // The remote clock is years from the host clock, so a host-clock LST is far off.
    const int64_t remote = 946684800123;
    rig.mount.utc_millis = remote;
    REQUIRE(poll_now(*rig.driver));
    CHECK(hours_apart(rig.driver->get_sidereal_time(), lst_at_millis(remote)) < 1e-6);
    const int before = rig.mount.transactions;
    // Under util::kLinkStalenessBound: a frame no tick refreshed for that long is a lost link (PolledState).
    rig.clock.advance(std::chrono::seconds(20));
    CHECK(hours_apart(rig.driver->get_sidereal_time(), lst_at_millis(remote + 20000)) < 1e-6);
    CHECK(rig.mount.transactions == before);
}

// #3909: TheSkyX is not asked for its site, so a value nobody configured or wrote is unknown, not 0. Each coordinate is
// known on its own.
TEST_CASE("Bisque Telescope Driver - an unset site refuses the members that need it",
          "[bisque][telescope][unit][sidereal]") {
    ClockedBisque rig;
    auto& d = *rig.driver;
    const auto device_state = [&] {
        std::vector<std::string> names;
        for (const auto& item : d.get_device_state()) names.push_back(item.name);
        return names;
    };
    const auto refused = [&](const std::function<void()>& read, const std::string& text) {
        std::string message;
        CHECK(alpacacore::test::error_code_of(read, &message) == alpacacore::AlpacaError::InvalidOperation);
        CHECK(message.find(text) != std::string::npos);
    };
    const auto needs_longitude = [&] {
        refused([&] { (void)d.get_site_longitude(); }, "SiteLongitude");
        refused([&] { (void)d.get_sidereal_time(); }, "SiteLongitude");
        refused([&] { (void)d.get_destination_side_of_pier(5.0, 20.0); }, "SiteLongitude");
        CHECK(std::ranges::count(device_state(), "SiderealTime") == 0);
    };
    REQUIRE(poll_now(d));
    refused([&] { (void)d.get_site_latitude(); }, "SiteLatitude");
    needs_longitude();
    CHECK(std::ranges::count(device_state(), "RightAscension") == 1);

    d.set_site_latitude(-33.856784);
    CHECK(d.get_site_latitude() == -33.856784);
    needs_longitude();

    d.set_site_longitude(0.0);  // a site on the meridian is a known one
    CHECK(d.get_site_longitude() == 0.0);
    CHECK_NOTHROW(d.get_sidereal_time());
    CHECK_NOTHROW(d.get_destination_side_of_pier(5.0, 20.0));
    CHECK(std::ranges::count(device_state(), "SiderealTime") == 1);
}

TEST_CASE("Bisque SiderealTime - disconnected throws NotConnected", "[bisque][telescope][utcdate][sidereal]") {
    ClockedBisque rig;
    rig.driver->set_connected(false);
    require_alpaca_error([&] { (void)rig.driver->get_sidereal_time(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)rig.driver->get_destination_side_of_pier(5.0, 20.0); },
                         alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Bisque SiderealTime - no remote UTC raises what UTCDate raises", "[bisque][telescope][utcdate][sidereal]") {
    ClockedBisque rig;
    rig.driver->set_site_longitude(kSydneyLongitude);
    rig.mount.use_computer_clock = false;
    REQUIRE(poll_now(*rig.driver));
    require_alpaca_error([&] { (void)rig.driver->get_utc_date(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)rig.driver->get_sidereal_time(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)rig.driver->get_destination_side_of_pier(5.0, 20.0); },
                         alpacacore::AlpacaError::InvalidOperation);
}

TEST_CASE("Bisque DestinationSideOfPier - the meridian follows the remote clock",
          "[bisque][telescope][utcdate][sidereal]") {
    ClockedBisque rig;
    rig.driver->set_site_longitude(kSydneyLongitude);
    // Remote clock 12 h ahead of the host: its LST is about 12 h from the host's.
    const auto host_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch())
            .count();
    const int64_t remote = host_ms + 12LL * 3600 * 1000;
    rig.mount.utc_millis = remote;
    REQUIRE(poll_now(*rig.driver));
    const double lst = lst_at_millis(remote);
    const auto wrap = [](double h) { return std::fmod(h + 24.0, 24.0); };
    // Hour angle +0.5 h under the remote clock (west of the meridian, pier east); -11.5 h under the host clock.
    CHECK(rig.driver->get_destination_side_of_pier(wrap(lst - 0.5), 20.0) == 0);
    // Hour angle -0.5 h under the remote clock (east of the meridian, pier west); +11.5 h under the host clock.
    CHECK(rig.driver->get_destination_side_of_pier(wrap(lst + 0.5), 20.0) == 1);
}

// ── #1478 spec-audit items ───────────────────────────────────────────────────

TEST_CASE("Bisque Telescope Driver spec audit - DestinationSideOfPier rejects out-of-range RA and Dec",
          "[bisque][telescope][unit][spec-audit]") {
    alpacacore::vendor::bisque::ConnectionInfo conn;
    conn.host = "localhost";
    conn.tcp_port = 3040;
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, conn);
    // ITelescopeV4.DestinationSideOfPier: InvalidValue for RA outside 0..24 h or Dec outside -90..90, checked
    // before the connection (ascom-contract), so a disconnected driver answers InvalidValue too.
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(25.0, 0.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(-1.0, 0.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(12.0, 91.0); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)driver->get_destination_side_of_pier(12.0, -91.0); },
                         alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("Bisque Telescope Driver spec audit - DoesRefraction is not implemented",
          "[bisque][telescope][unit][spec-audit]") {
    ClockedBisque rig;
    REQUIRE(rig.driver->get_connected());
    // The driver applies no refraction correction: ITelescopeV4 has it raise on read and on write.
    require_alpaca_error([&] { (void)rig.driver->get_does_refraction(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { rig.driver->set_does_refraction(true); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { rig.driver->set_does_refraction(false); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    // Disconnected, the connection check comes first (#1919).
    rig.driver->set_connected(false);
    require_alpaca_error([&] { (void)rig.driver->get_does_refraction(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver->set_does_refraction(true); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Bisque Telescope Driver - unsupported members check the connection before NotImplemented (#1919)",
          "[bisque][telescope][unit][spec-audit]") {
    ClockedBisque rig;
    REQUIRE(rig.driver->get_connected());
    const int before = rig.mount.transactions;
    require_alpaca_error([&] { rig.driver->set_declination_rate(1.0); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { rig.driver->set_right_ascension_rate(1.0); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { rig.driver->set_side_of_pier(0); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { rig.driver->slew_to_alt_az(45.0, 90.0); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { rig.driver->slew_to_alt_az_async(45.0, 90.0); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { rig.driver->sync_to_alt_az(45.0, 90.0); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    CHECK(rig.mount.transactions == before);
    // Disconnected, the connection check comes first.
    rig.driver->set_connected(false);
    require_alpaca_error([&] { rig.driver->set_declination_rate(1.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver->set_right_ascension_rate(1.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver->set_side_of_pier(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver->slew_to_alt_az(45.0, 90.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver->slew_to_alt_az_async(45.0, 90.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.driver->sync_to_alt_az(45.0, 90.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Bisque Telescope Driver spec audit - SiteElevation never set throws InvalidOperation",
          "[bisque][telescope][unit][spec-audit]") {
    ConnectedFakeBisque rig;
    // ASCOM time-and-place FAQ (decision 0019): a site value never set reads as InvalidOperation, not 0 m.
    require_alpaca_error([&] { (void)rig.driver->get_site_elevation(); }, alpacacore::AlpacaError::InvalidOperation);
    rig.driver->set_site_elevation(42.0);
    CHECK(rig.driver->get_site_elevation() == 42.0);
}

// #1838: park() sends Park and polls IsParked for up to 300 s before it sets parked_, so a slew in that window
// passed the parked_ check and went to the wire. A park in progress refuses a slew like a parked mount.
TEST_CASE("Bisque slew - a park in progress refuses both slew forms and sends no slew (#1838)",
          "[bisque][telescope][taskclock][park-race]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    // A failing check must not leave the park poll running: its future would wait for it.
    const struct FinishPark {
        ClockedBisque& rig;
        std::future<void>& parked;
        ~FinishPark() {
            rig.mount.park_polls_needed = 0;
            advance_until(rig.clock, [&] { return !parked.valid() || ready(parked); });
        }
    } finish_park{rig, parked};
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.park_polls.load() >= 1; }, 5));

    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::InvalidWhileParked);
    // A refused slew throws at once, so wait for it in real time: stepping the clock does not give the slew thread
    // time to start under load. If a slew was sent, it waits on the clock, so step it to let the case fail, not hang.
    auto sync_slew = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    if (sync_slew.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {
        advance_until(rig.clock, [&] { return ready(sync_slew); }, 20);
    }
    REQUIRE(ready(sync_slew));
    require_alpaca_error([&] { sync_slew.get(); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(rig.mount.slew_commands.load() == 0);

    rig.mount.park_polls_needed = 0;
    CHECK(advance_until(rig.clock, [&] { return ready(parked); }));
    REQUIRE_NOTHROW(parked.get());
}

// AbortSlew never waits for a park poll, and it ends the park window for slews.
TEST_CASE("Bisque park - AbortSlew during the park poll returns at once and a slew is allowed again (#1838)",
          "[bisque][telescope][taskclock][park-race]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    // A failing check must not leave the park poll running: its future would wait for it.
    const struct FinishPark {
        ClockedBisque& rig;
        std::future<void>& parked;
        ~FinishPark() {
            rig.mount.park_polls_needed = 0;
            advance_until(rig.clock, [&] { return !parked.valid() || ready(parked); });
        }
    } finish_park{rig, parked};
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.park_polls.load() >= 1; }, 5));

    auto aborted = std::async(std::launch::async, [&] { rig.driver->abort_slew(); });
    REQUIRE(aborted.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    REQUIRE_NOTHROW(aborted.get());
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(rig.mount.slew_commands.load() == 1);

    rig.mount.park_polls_needed = 0;
    CHECK(advance_until(rig.clock, [&] { return ready(parked); }));
    REQUIRE_NOTHROW(parked.get());
}

// #2806: ITelescopeV4 AbortSlew raises InvalidWhileParked while AtPark is true (ConformU "Parked:AbortSlew"). The
// refusal sends TheSkyX nothing and leaves the mount parked.
TEST_CASE("Bisque AbortSlew - a parked mount refuses it with InvalidWhileParked and is sent nothing (#2806)",
          "[bisque][telescope][unit][park]") {
    ClockedBisque rig;
    rig.driver->set_connected(false);
    rig.mount.parked = true;  // the connect reads IsParked
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    REQUIRE(rig.driver->get_at_park());
    const int aborts = rig.mount.abort_commands.load();
    const int stops = rig.mount.move_stops.load();

    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(rig.mount.abort_commands.load() == aborts);
    CHECK(rig.mount.move_stops.load() == stops);
    CHECK(rig.driver->get_at_park());
}

// #2806: only AtPark refuses AbortSlew. A Park still in flight (sent, IsParked not yet true) is not AtPark, so an
// AbortSlew then still reaches TheSkyX and cancels the Park (ascom-contract: AbortSlew during a park clears parking_).
TEST_CASE("Bisque AbortSlew - during a Park in flight it still sends Abort and cancels the Park (#2806)",
          "[bisque][telescope][taskclock][park-race]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    // A failing check must not leave the park poll running: its future would wait for it.
    const struct FinishPark {
        ClockedBisque& rig;
        std::future<void>& parked;
        ~FinishPark() {
            rig.mount.park_polls_needed = 0;
            advance_until(rig.clock, [&] { return !parked.valid() || ready(parked); });
        }
    } finish_park{rig, parked};
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.park_polls.load() >= 1; }, 5));
    REQUIRE_FALSE(rig.driver->get_at_park());
    const int aborts = rig.mount.abort_commands.load();

    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK(rig.mount.abort_commands.load() == aborts + 1);

    rig.mount.park_polls_needed = 0;  // the next IsParked reports parked; the cancelled Park must not set AtPark
    CHECK(advance_until(rig.clock, [&] { return ready(parked); }));
    REQUIRE_NOTHROW(parked.get());
    CHECK_FALSE(rig.driver->get_at_park());
}

// #1838: the slew gate drops mutex_ for IsTracking. A disconnect that lands in that gap must refuse the slew
// when the gate re-locks, before anything is sent.
TEST_CASE("Bisque slew - a disconnect inside the IsTracking gap refuses both slew forms (#1838)",
          "[bisque][telescope][unit][park-race]") {
    for (const bool async_form : {true, false}) {
        alpacacore::test::FakeBisqueMount mount;
        std::mutex gate_mutex;
        std::condition_variable gate_cv;
        bool tracking_entered = false;
        bool release = false;
        alpacacore::test::FakeMountServer server{[&](const std::string& command) {
            if (command.find("IsTracking") != std::string::npos) {
                std::unique_lock<std::mutex> lock(gate_mutex);
                tracking_entered = true;
                gate_cv.notify_all();
                gate_cv.wait(lock, [&] { return release; });
            }
            return mount.responder()(command);
        }};
        REQUIRE(server.ok());
        alpacacore::test::FakeTaskClock clock;
        auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()), clock);
        REQUIRE_NOTHROW(driver->set_connected(true));
        pause_poll(*driver);

        auto slew = std::async(std::launch::async, [&] {
            if (async_form) {
                driver->slew_to_coordinates_async(5.5, 20.0);
            } else {
                driver->slew_to_coordinates(5.5, 20.0);
            }
        });
        {
            std::unique_lock<std::mutex> lock(gate_mutex);
            REQUIRE(gate_cv.wait_for(lock, std::chrono::seconds(5), [&] { return tracking_entered; }));
        }
        // The disconnect clears the driver state under mutex_ and then waits for the wire held by IsTracking.
        auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (driver->get_connected() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
        REQUIRE_FALSE(driver->get_connected());
        {
            std::lock_guard<std::mutex> lock(gate_mutex);
            release = true;
        }
        gate_cv.notify_all();
        require_alpaca_error([&] { slew.get(); }, alpacacore::AlpacaError::NotConnected);
        disconnect.get();
        CHECK(mount.slew_commands.load() == 0);
    }
}

// Unpark ends the park window: AtPark reads false, so a slew must not be refused as parked.
TEST_CASE("Bisque park - Unpark during the park poll allows a slew again (#1838)",
          "[bisque][telescope][taskclock][park-race]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    const struct FinishPark {
        ClockedBisque& rig;
        std::future<void>& parked;
        ~FinishPark() {
            rig.mount.park_polls_needed = 0;
            advance_until(rig.clock, [&] { return !parked.valid() || ready(parked); });
        }
    } finish_park{rig, parked};
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.park_polls.load() >= 1; }, 5));

    REQUIRE_NOTHROW(rig.driver->unpark());
    CHECK_FALSE(rig.driver->get_at_park());
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(rig.mount.slew_commands.load() == 1);
}

// A Park that a newer Park retired ends at its next poll boundary; its exit must not clear the newer Park's flag.
// (Before open-astro#2062 the stale Park polled on until its 120 s timeout; the claim check is the same.) Park returns
// at once (#2809), so both bodies run on the one operation slot: Park 2's start supersedes Park 1's.
TEST_CASE("Bisque park - a retired Park's exit leaves a newer Park refusing slews (#1838)",
          "[bisque][telescope][taskclock][park-race]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    const struct FinishParks {
        ClockedBisque& rig;
        ~FinishParks() {
            rig.mount.park_polls_needed = 0;
            advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); });
        }
    } finish_parks{rig};
    REQUIRE_NOTHROW(rig.driver->park());
    // The Park body starts in real time, so wait for it in real time: stepping the clock does not give a thread time
    // to start under load.
    REQUIRE(wait_real([&] { return rig.mount.park_polls.load() >= 1; }));

    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(wait_real([&] { return rig.mount.park_commands.load() == 2; }));
    // Park 2 retired Park 1, which returns quietly at its next poll boundary while Park 2 still polls.
    const auto park2_start = rig.virtual_elapsed();
    REQUIRE(advance_until(rig.clock, [&] { return rig.virtual_elapsed() >= park2_start + std::chrono::seconds(3); }));
    CHECK(rig.driver->get_slewing());  // Park 2 still parking
    // #2410: the retired Park sends no Abort() of its own: Park 2 owns the mount.
    CHECK(rig.mount.abort_commands.load() == 0);

    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::InvalidWhileParked);
    CHECK(rig.mount.slew_commands.load() == 0);
}

// ── Motion safety (#2410, the #2396 pattern). Fake-only: no TheSkyX here. ───────────────────────────────────────

namespace {

std::string slewing_failure(alpacacore::TelescopeDriver& driver) {
    try {
        (void)driver.get_slewing();
        return "";
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        return ex.what();
    }
}

bool contains(const std::string& text, std::string_view part) { return text.find(part) != std::string::npos; }

// #2699: a disconnect and a reconnect land while a stop the driver sends itself is on the wire (decision 0016 rule 6).
// That stop runs on a driver slot, which the disconnect joins, so they come from another thread, as a client's would:
// the stop-sent hook releases it and waits until the session has ended.
struct ReconnectDuringStop {
    ClockedBisque& rig;
    std::promise<void> go;
    std::shared_future<void> stop_sent = go.get_future().share();
    std::promise<void> reconnected;
    std::future<void> done = reconnected.get_future();
    std::atomic<bool> session_ended{false};  // checked on the test thread: Catch2 assertions are not thread-safe
    std::thread reconnector;

    explicit ReconnectDuringStop(ClockedBisque& r) : rig(r) {
        reconnector = std::thread([this] {
            stop_sent.wait();
            try {
                rig.driver->set_connected(false);
                rig.driver->set_connected(true);
                pause_poll(*rig.driver);
                reconnected.set_value();
            } catch (...) {
                reconnected.set_exception(std::current_exception());
            }
        });
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stop_sent.set([this] {
            try {
                go.set_value();
            } catch (const std::future_error&) {
                return;  // released already: a later stop of the new session
            }
            session_ended = wait_real([&] { return !rig.driver->get_connected(); });
        });
    }
    void wait_for_reconnect() {
        // Only stop verification sleeps on the fake clock. After its hook fires, the real thread disconnects,
        // joins that stop and performs the new TCP handshake without needing another clock tick.
        REQUIRE(advance_until(
            rig.clock, [&] { return stop_sent.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
        REQUIRE(done.wait_for(std::chrono::seconds(30)) == std::future_status::ready);
        REQUIRE_NOTHROW(done.get());
        CHECK(session_ended.load());
    }
    ~ReconnectDuringStop() {
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stop_sent.set(nullptr);
        try {
            go.set_value();
        } catch (const std::future_error&) {  // NOLINT(bugprone-empty-catch): the hook released it already
        }
        reconnector.join();
    }
    ReconnectDuringStop(const ReconnectDuringStop&) = delete;
    ReconnectDuringStop& operator=(const ReconnectDuringStop&) = delete;
};

// Counts the Bisque log lines at each level while it lives.
struct BisqueLogCount {
    std::atomic<int> info{0};
    std::atomic<int> warn_or_worse{0};
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    explicit BisqueLogCount(std::string needle) {
        alpacacore::logging::set_log_sink(
            [this, needle](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (component != "Bisque" || message.find(needle) == std::string_view::npos) return;
                if (level == alpacacore::logging::LogLevel::Info) ++info;
                if (level >= alpacacore::logging::LogLevel::Warn) ++warn_or_worse;
            });
    }
    ~BisqueLogCount() { alpacacore::logging::set_log_sink(previous); }
    BisqueLogCount(const BisqueLogCount&) = delete;
    BisqueLogCount& operator=(const BisqueLogCount&) = delete;
};

}  // namespace

TEST_CASE("Bisque async slew - a slew still in flight 300 s after its start is stopped",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(299));
    poll_now(*rig.driver);
    CHECK(rig.mount.abort_commands.load() == 0);
    CHECK(rig.driver->get_slewing());
    rig.clock.advance(std::chrono::seconds(2));
    poll_now(*rig.driver);
    rig.settle_slew_stop();  // #2699: the poll starts the stop on its own slot
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK_FALSE(rig.mount.slewing.load());
    CHECK(contains(slewing_failure(*rig.driver), "The slew did not end within 300 s; the driver stopped the mount"));
}

TEST_CASE("Bisque async slew - a bound stop that is not verified is retried 10 s later, not on every tick",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(301));
    poll_now(*rig.driver);
    rig.settle_slew_stop();  // #2699: the verified stop on its own slot, three Abort() in all
    CHECK(rig.mount.abort_commands.load() == 3);
    CHECK(contains(slewing_failure(*rig.driver), "stopping it failed"));
    poll_now(*rig.driver);
    poll_now(*rig.driver);
    CHECK(rig.mount.abort_commands.load() == 3);
    rig.clock.advance(std::chrono::seconds(10));
    poll_now(*rig.driver);
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == 6);
    CHECK(rig.mount.slew_commands.load() == 1);  // never a new start
}

// #2699: the stops the driver sends itself run util::enforce_motion_deadline()'s verified stop, as AbortSlew's does
// (#2966): an IsSlewComplete that reads complete while the position still moves is not a stopped mount. Abort() goes
// out again, and after the third Slewing raises util::kStopNotVerifiedText. Each case pokes the status poll too, so it
// reaches the bound wherever the driver runs it.
TEST_CASE("Bisque async slew - a 300 s bound stop whose position still moves is not verified",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.drift_ra_step_hours = 0.01;  // Abort() ends the slew, but the mount keeps moving
    rig.clock.advance(std::chrono::seconds(301));
    poll_now(*rig.driver);
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == 3);
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    rig.mount.drift_ra_step_hours = 0.0;
}

TEST_CASE("Bisque sync slew - a 120 s deadline stop whose position still moves is not verified",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.drift_ra_step_hours = 0.01;
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    require_alpaca_error([&] { slewed.get(); }, alpacacore::AlpacaError::DriverException);
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == 3);
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    rig.mount.drift_ra_step_hours = 0.0;
}

TEST_CASE("Bisque slew - an unconfirmed slew's stop whose position still moves is not verified",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.drop_slew_reply = true;
    rig.mount.drift_ra_step_hours = 0.01;
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::DriverException);
    rig.mount.drop_slew_reply = false;
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == 3);
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    rig.mount.drift_ra_step_hours = 0.0;
}

// #2699: an unconfirmed slew whose stop the slot cannot start gets Abort() once (fail closed), and Slewing raises the
// refusal.
TEST_CASE("Bisque slew - an unconfirmed slew whose stop cannot start sends Abort once and Slewing raises it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver)
        .slew_stop_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    bool abort_refused = false;
    SECTION("TheSkyX accepts Abort") {}
    SECTION("TheSkyX refuses Abort") { abort_refused = true; }
    rig.mount.fail_abort = abort_refused;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.drop_slew_reply = true;
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::DriverException);
    rig.mount.drop_slew_reply = false;
    CHECK(rig.mount.abort_commands.load() == 1);
    const auto failure = slewing_failure(*rig.driver);
    CHECK(contains(failure, "The slew stop could not start"));
    CHECK(contains(failure, "Abort refused") == abort_refused);
    // #3921: an Abort() that failed goes out again 10 s later, as every other failed slew stop's does.
    rig.mount.fail_abort = false;
    rig.clock.advance(std::chrono::seconds(11));
    poll_now(*rig.driver);
    CHECK(rig.mount.abort_commands.load() == (abort_refused ? 2 : 1));
}

TEST_CASE("Bisque MoveAxis - a move not renewed within 60 s is stopped, and Slewing raises it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    BisqueLogCount logs("ran 60 s");
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(59));
    poll_now(*rig.driver);
    rig.move(0, kJogRate);  // renews the 60 s
    rig.clock.advance(std::chrono::seconds(59));
    poll_now(*rig.driver);
    CHECK(rig.mount.move_stops.load() == 0);
    CHECK(rig.driver->get_slewing());
    rig.advance_caps(std::chrono::seconds(2));
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(rig.mount.move_starts.load() == 2);
    CHECK(contains(slewing_failure(*rig.driver),
                   "MoveAxis on axis 0 ran 60 s, the longest allowed; the driver stopped both axes"));
    // A client causes it by not stopping its own move: INFO, not WARN (decision 0007 rule 9).
    CHECK(logs.info.load() == 1);
    CHECK(logs.warn_or_worse.load() == 0);
}

// The start's reply is lost and TheSkyX refuses the stop that follows. The client gets the start's error, and the axis
// that may turn keeps Slewing and its cap.
TEST_CASE("Bisque MoveAxis - an unconfirmed start whose stop fails keeps Slewing and the cap (#3905)",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    BisqueLogCount logs("the stop of an unconfirmed start failed");
    rig.set_edit([](const std::string& command, const std::string& reply) {
        return command.find("DoCommand(9,") != std::string::npos ? std::string{} : reply;
    });
    rig.mount.fail_move_stop = true;
    const auto starts = rig.clock.task_start_count();
    std::string message;
    CHECK(error_code_of([&] { rig.driver->move_axis(0, kJogRate); }, &message) != 0);
    CHECK_FALSE(message.empty());
    CHECK_FALSE(contains(message, "stop refused"));
    CHECK(rig.mount.move_starts.load() == 1);
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(logs.warn_or_worse.load() == 1);
    CHECK(rig.driver->get_slewing());
    rig.wait_for_bodies(starts, 2);             // the cap body and the stop check
    rig.advance_caps(std::chrono::seconds(0));  // the check sends the stop twice more (#3921), refused as well
    CHECK(rig.mount.move_stops.load() == 3);
    rig.mount.fail_move_stop = false;
    rig.advance_caps(std::chrono::seconds(57));
    CHECK(rig.mount.move_stops.load() == 4);
    CHECK(contains(slewing_failure(*rig.driver), "MoveAxis on axis 0 ran 60 s, the longest allowed"));
}

// #2642: a configured cap stops a MoveAxis at its own time, not at the 60 s default.
TEST_CASE("Bisque MoveAxis - a configured 20 s cap stops a move at 20 s, not 60 s",
          "[bisque][telescope][goto-safety][taskclock][motion-limits]") {
    ClockedBisque rig;
    rig.driver->set_move_axis_time_limit(std::chrono::seconds(20));
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(19));
    poll_now(*rig.driver);
    CHECK(rig.mount.move_stops.load() == 0);
    CHECK(rig.driver->get_slewing());
    rig.advance_caps(std::chrono::seconds(2));
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(contains(slewing_failure(*rig.driver),
                   "MoveAxis on axis 0 ran 20 s, the longest allowed; the driver stopped both axes"));
}

// #2856: the cap's stop ends the MoveAxis in the lease book, both axes, as DoCommand(10) stops both.
TEST_CASE("Bisque MoveAxis - a cap stop ends both axes' MoveAxis in the lease book",
          "[bisque][telescope][goto-safety][taskclock][move-axis-lease]") {
    ClockedBisque rig;
    auto& book = rig.driver->move_axis_leases();
    rig.move(0, kJogRate);
    book.note_move_axis("client-1", 0, kJogRate, std::chrono::steady_clock::now(), book.generation());
    rig.clock.advance(std::chrono::seconds(30));
    rig.move(1, kJogRate);
    book.note_move_axis("client-1", 1, kJogRate, std::chrono::steady_clock::now(), book.generation());
    rig.advance_caps(std::chrono::seconds(31));  // axis 0 is past its cap
    REQUIRE(rig.mount.move_stops.load() == 1);
    REQUIRE(contains(slewing_failure(*rig.driver), "ran 60 s"));  // the cap's verified stop was kept
    CHECK_FALSE(book.move_axis_running());
}

// #2651 (decision 0006 rules 3 and 6): a MoveAxis renewal claims its axis before its start command, so the cap of the
// move it renews sends no stop while the renewal's DoCommand(9) is on the wire, even when the first move's 60 s passes
// then. The fake moves virtual time past it from inside that exchange.
TEST_CASE("Bisque MoveAxis - a renewal that lands as the cap fires is not stopped by the old cap",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
    rig.clock.advance(std::chrono::seconds(59));
    poll_now(*rig.driver);
    REQUIRE(rig.mount.move_stops.load() == 0);
    rig.mount.on_move_start = [&] { rig.clock.advance(std::chrono::seconds(2)); };  // 61 s, mid-renewal
    REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
    rig.mount.on_move_start = nullptr;
    (void)rig.clock.wait_for_woken_settled(std::chrono::seconds(5));
    rig.clock.advance(std::chrono::seconds(5));
    (void)rig.clock.wait_for_woken_settled(std::chrono::seconds(5));
    poll_now(*rig.driver);
    CHECK(rig.mount.move_stops.load() == 0);
    CHECK(rig.mount.move_starts.load() == 2);
    CHECK(rig.driver->get_slewing());
}

// #2651 review: an AbortSlew whose stop failed puts the jog back, and the jog keeps its 60 s cap: the cap bodies end
// only once the stop went out and verified.
TEST_CASE("Bisque MoveAxis - a jog that a failed AbortSlew restores is still stopped at 60 s",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.mount.fail_abort = true;
    CHECK_THROWS(rig.driver->abort_slew());
    rig.mount.fail_abort = false;
    const int stops_before = rig.mount.move_stops.load();
    rig.advance_caps(std::chrono::seconds(61));
    poll_now(*rig.driver);
    CHECK(rig.mount.move_stops.load() > stops_before);
}

TEST_CASE("Bisque MoveAxis - an expired cap sends no second jog stop while AbortSlew verifies its stop",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(59));
    rig.abort();  // clears the jogging flag and sends the stop, but retains the cap until verification
    REQUIRE(rig.mount.move_stops.load() == 1);

    // At the deadline the cap wakes. The verifier cannot confirm stillness from its first position sample.
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    // The check may send its stop again, Abort() and the jog's stop together (#3701); the cap sends none of its own.
    CHECK(rig.mount.move_stops.load() == rig.mount.abort_commands.load());
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.move_stops.load() == rig.mount.abort_commands.load());
    CHECK_FALSE(rig.driver->get_slewing());
}

// The same for a stop that goes out but does not verify (a jog over a running slew, a mount that ignores Abort()).
TEST_CASE("Bisque MoveAxis - a jog that an unverified AbortSlew restores is still stopped at 60 s",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.move(0, kJogRate);
    rig.abort();  // #2966: the stop check runs on its own slot
    rig.advance_caps(std::chrono::seconds(0));
    REQUIRE(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    rig.mount.ignore_aborts = 0;
    const int stops_before = rig.mount.move_stops.load();
    rig.advance_caps(std::chrono::seconds(61));
    CHECK(rig.mount.move_stops.load() > stops_before);
}

TEST_CASE("Bisque motion safety - a stored motion failure ends at the next motion command and at a reconnect",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.advance_caps(std::chrono::seconds(61));
    REQUIRE_FALSE(slewing_failure(*rig.driver).empty());
    SECTION("reconnect") {
        REQUIRE_NOTHROW(rig.driver->set_connected(false));
        REQUIRE_NOTHROW(rig.driver->set_connected(true));
        pause_poll(*rig.driver);
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("SlewToCoordinatesAsync") {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        CHECK(rig.driver->get_slewing());
    }
    SECTION("FindHome") { REQUIRE_NOTHROW(rig.driver->find_home()); }
    SECTION("Park") { REQUIRE_NOTHROW(rig.driver->park()); }
    CHECK(slewing_failure(*rig.driver).empty());
}

TEST_CASE("Bisque slew - a SlewToRaDec with no reply is stopped and fails, a refused one sends no stop",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.drop_slew_reply = true;
    try {
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        FAIL("Expected an unconfirmed slew");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(contains(ex.what(), "TheSkyX did not confirm the slew"));
    }
    rig.settle_slew_stop();  // #2699: the stop runs on its own slot once the call returned
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK_FALSE(rig.mount.slewing.load());
    CHECK(contains(slewing_failure(*rig.driver), "the driver stopped the mount"));

    rig.mount.drop_slew_reply = false;
    rig.mount.reject_slew = true;
    try {
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        FAIL("Expected the refusal");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(contains(ex.what(), "TheSkyX command failed"));
    }
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque AbortSlew - an Abort the mount ignores is sent again, three times at most",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 1;
    rig.abort();
    CHECK(rig.mount.abort_commands.load() == 1);  // #2966: AbortSlew returns once its stop went out
    rig.advance_caps(std::chrono::seconds(0));    // the stop check runs on its own slot
    CHECK(rig.mount.abort_commands.load() == 2);
    CHECK_FALSE(rig.mount.slewing.load());
    CHECK_FALSE(rig.driver->get_slewing());

    // #2966: a stop that never verifies leaves util::kStopNotVerifiedText for Slewing.
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 10;
    rig.abort();
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.abort_commands.load() == 5);
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    rig.mount.ignore_aborts = 0;
}

// #3907: an Abort() that went out is not a stopped mount. Slewing reads true from before it goes out until the stop
// check has verified it. A MoveAxis(axis, 0) is not held: clients guide right after it.
TEST_CASE("Bisque AbortSlew - Slewing reads true until the stop is verified (#3907)",
          "[bisque][telescope][goto-safety][taskclock]") {
    std::atomic<int> slewing_on_wire{-1};
    ClockedBisque rig;
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (contains(command, "sky6RASCOMTele.Abort()")) slewing_on_wire = rig.driver->get_slewing() ? 1 : 0;
        return reply;
    });
    SECTION("a slew") {
        rig.mount.slew_polls_needed = 100000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        rig.abort();
        CHECK(slewing_on_wire.load() == 1);
        CHECK(rig.driver->get_slewing());
        rig.advance_caps(std::chrono::seconds(0));
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("a slew that starts meanwhile is taken") {
        rig.mount.slew_polls_needed = 100000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        rig.abort();
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.5, 20.0));
        CHECK(rig.driver->get_slewing());
    }
    SECTION("an idle mount has nothing to verify") {
        REQUIRE_NOTHROW(rig.driver->abort_slew());
        CHECK(slewing_on_wire.load() == 0);
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("a MoveAxis stop is not held") {
        rig.move(0, kJogRate);
        rig.stop(0);
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

// #2966: AbortSlew runs util::run_verified_stop(): an IsSlewComplete that reads complete while the position still
// moves is not a verified stop. Abort() goes out again, and after the third Slewing raises util::kStopNotVerifiedText.
TEST_CASE("Bisque AbortSlew - a stop whose IsSlewComplete reads complete while the position moves is not verified",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.drift_ra_step_hours = 0.01;  // Abort() ends the slew, but the mount keeps moving
    rig.abort();
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.abort_commands.load() == 3);
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    rig.mount.drift_ra_step_hours = 0.0;
}

TEST_CASE("Bisque AbortSlew - a new slew wakes the old stop check without a clock tick",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.driver->slew_to_coordinates_async(5.5, 20.0);
    rig.abort();
    REQUIRE(rig.clock.waiter_count() == 1);
    rig.driver->slew_to_coordinates_async(6.0, 21.0);
    CHECK(alpacacore::test::wait_until([&] { return rig.clock.waiter_count() == 0; }, std::chrono::seconds(2)));
}

// #2966 (the #2698 OnStep review): a second AbortSlew lands while the first stop check waits to read. Its own check
// must run: the first body, cancelled by it, must not cancel the second body (AsyncOperation::cancel() reaches the
// slot's current body).
TEST_CASE("Bisque AbortSlew - a second AbortSlew during the first stop check's read keeps its own check",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;  // still slewing after every stop
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    std::atomic<bool> fired{false};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set([&](const char* where) {
        if (std::string(where) == "read_status" && !fired.exchange(true)) {
            try {
                rig.driver->abort_slew();  // on the first body's thread, with no driver lock held
            } catch (...) {                // NOLINT(bugprone-empty-catch): the counts below decide
            }
        }
    });
    rig.abort();
    const auto starts = rig.clock.task_start_count();
    rig.clock.advance(std::chrono::milliseconds(500));  // the first body reads, and the hook sends the second AbortSlew
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    rig.wait_for_bodies(starts);  // the second body waits
    rig.advance_caps(std::chrono::seconds(0));
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set({});
    CHECK(fired.load());
    CHECK(rig.mount.abort_commands.load() == 4);  // two AbortSlews, then the second check's two resends
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    rig.mount.ignore_aborts = 0;
}

// #2966 (the #2698 OnStep review): a slew that starts after AbortSlew asked for its check, but before the check's body
// starts, is a newer motion command. The check must not judge (and stop) that slew.
TEST_CASE("Bisque AbortSlew - a slew started in the stop check's start gap is not stopped by the check",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    std::atomic<bool> fired{false};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set([&](const char* where) {
        if (std::string(where) == "before_start" && !fired.exchange(true)) {
            try {
                rig.driver->slew_to_coordinates_async(6.0, 21.0);
            } catch (...) {  // NOLINT(bugprone-empty-catch): the counts below decide
            }
        }
    });
    const auto waits_before = rig.clock.wait_count();
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK_FALSE(rig.clock.wait_for_wait_count(waits_before + 1, std::chrono::milliseconds(500)));  // no check runs
    rig.advance_caps(std::chrono::seconds(0));
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set({});
    CHECK(fired.load());
    CHECK(rig.mount.abort_commands.load() == 1);  // the new slew is never stopped
    CHECK(rig.mount.slewing.load());
    bool slewing = false;
    CHECK_NOTHROW(slewing = rig.driver->get_slewing());
    CHECK(slewing);
}

// A slew that starts after the stop check's last reads of a round, and before the resend they lead to, owns the mount:
// the resend stays off the wire. The check is held at the clock read between the two.
// Falsified by: bisque_telescope_driver.cpp run_abort_verify delete send_stop's "if (!owns()) return;" (a second Abort
// goes out and ends the new slew while Slewing still reads true).
TEST_CASE("Bisque AbortSlew - a slew that starts just before the stop check's resend is not stopped by it",
          "[bisque][telescope][goto-safety][taskclock]") {
    alpacacore::test::ClockReadHold hold;
    ClockedBisque rig;
    const alpacacore::test::ReleaseLatchOnExit release{hold.latch};
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 1;  // the first stop is missed, so the round ends in a resend
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.abort();
    hold.arm(rig.clock, 3);  // the check's reads: the status, the position, then the round's verdict
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(hold.latch.wait_entered());
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0));
    hold.latch.release();
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK(rig.mount.slewing.load());
    CHECK(rig.driver->get_slewing());
}

// #2966 review: a stop check the slot refuses to start must not leave the check owed. An owed check refuses every
// PulseGuide until the next motion command, so a refused start fails as a check that never verifies does: AbortSlew's
// flags come back, Slewing raises the unverified stop, and the poll lowers Slewing once the mount reads stopped.
TEST_CASE("Bisque AbortSlew - a stop check the slot refuses to start reports the stop unverified and frees PulseGuide",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    bool standard = true;
    SECTION("the operation reports a system error") {}
    SECTION("the operation reports an unknown error") { standard = false; }
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set([standard](const char* where) {
        if (std::string(where) != "before_start") return;
        if (standard) throw std::runtime_error("slot refused (test)");
        throw 7;
    });
    REQUIRE_NOTHROW(rig.driver->abort_slew());  // its Abort() stops the fake; only the check does not start
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set({});
    const std::string failure = slewing_failure(*rig.driver);
    CHECK(contains(failure, "the stop check did not start"));
    CHECK(contains(failure, standard ? "slot refused (test)" : "unknown exception"));
    poll_now(*rig.driver);  // the slew reads complete: the stored failure ends it where the stop left it
    CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
}

// The new slew owns the mount: the old stop's failure must not become its error.
TEST_CASE("Bisque AbortSlew - a stop check that does not start says nothing about a slew started meanwhile",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    auto& seam = alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify;
    std::atomic<bool> slewed{false};
    seam.set([&](const char* where) {
        if (std::string(where) != "before_start" || slewed.exchange(true)) return;
        rig.driver->slew_to_coordinates_async(6.5, 25.0);
        throw std::runtime_error("slot refused (test)");
    });
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    seam.set({});
    REQUIRE(slewed.load());
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
}

namespace {

// Mutes the fake until the driver's poll declares the link lost (decision 0009): three failed ticks latch the
// fault, and one more past util::kLinkStalenessBound loses the link.
void lose_link(ClockedBisque& rig) {
    rig.mount.mute = true;
    for (int i = 0; i < 3; ++i) poll_now(*rig.driver);
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    poll_now(*rig.driver);
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.mount.mute = false;
}

// The ledger entries after the first `from`.
std::vector<std::string> ledger_since(const alpacacore::test::FakeBisqueMount& mount, std::size_t from) {
    const auto all = mount.ledger();
    return {all.begin() + static_cast<std::ptrdiff_t>(std::min(from, all.size())), all.end()};
}

}  // namespace

// Mull #2959: the client's Connected=false on a lost link ends the session: Connected reads false, and no FindHome
// state is left, so the next connect reads not slewing.
TEST_CASE("Bisque Telescope Driver - a disconnect of a lost link reads not connected and leaves no home running",
          "[bisque][telescope][unit][link-lost]") {
    ClockedBisque rig;
    lose_link(rig);
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    CHECK_FALSE(rig.driver->get_connected());
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    CHECK_FALSE(rig.driver->get_slewing());
}

// Mull #2959: a relink (Connected=true on a lost link) reads not connected until the connect completes (#910), and
// leaves no FindHome state behind.
TEST_CASE("Bisque Telescope Driver - a relink reads not connected during its seed read and leaves no home running",
          "[bisque][telescope][unit][link-lost]") {
    ClockedBisque rig;
    lose_link(rig);
    std::atomic<int> reads{0};
    std::atomic<int> connected_reads{0};
    rig.mount.on_position_read = [&] {
        ++reads;
        if (rig.driver->get_connected()) ++connected_reads;
    };
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    rig.mount.on_position_read = nullptr;
    CHECK(reads.load() > 0);
    CHECK(connected_reads.load() == 0);
    CHECK(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_slewing());
}

// Mull #2959: an AbortSlew whose stop spans the end of its session (a disconnect of the lost link and a connect, or
// a relink) is not verified, so the connect sends the stop again and checks it (#4012). The old session's own check
// never runs in the new one: once the connect's check has verified the stop, a PulseGuide is accepted.
TEST_CASE("Bisque Telescope Driver - an AbortSlew whose session a lost link ended leaves its stop to the next connect",
          "[bisque][telescope][unit][link-lost][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    auto lose_link_quietly = [&] {  // lose_link() without its REQUIRE: it runs inside abort_slew()
        rig.mount.mute = true;
        for (int i = 0; i < 3; ++i) poll_now(*rig.driver);
        rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
        poll_now(*rig.driver);
        rig.mount.mute = false;
    };
    for (const bool disconnect_first : {true, false}) {
        CAPTURE(disconnect_first);
        const int aborts = rig.mount.abort_commands.load();
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stop_sent.set([&] {
            lose_link_quietly();
            if (disconnect_first) rig.driver->set_connected(false);
            rig.driver->set_connected(true);
            pause_poll(*rig.driver);
        });
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE_NOTHROW(rig.driver->abort_slew());
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stop_sent.set(nullptr);
        REQUIRE(rig.driver->get_connected());
        CHECK(rig.mount.abort_commands.load() == aborts + 2);
        CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
        CHECK(rig.mount.abort_commands.load() == aborts + 2);
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
        REQUIRE(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(5)) == 0);
    }
}

TEST_CASE("Bisque link loss - a MoveAxis the lost link left running is stopped first by the reconnect",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
    lose_link(rig);
    const auto before = rig.mount.ledger().size();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    const auto since = ledger_since(rig.mount, before);
    REQUIRE(since.size() >= 2);
    CHECK(since[0] == "MoveStop");  // a MoveAxis only: no Abort()
    CHECK(since[1] == "IsParked");
}

TEST_CASE("Bisque link loss - the stop is kept across the client's disconnect of the lost link",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->move_axis(1, kJogRate));
    lose_link(rig);
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    const auto before = rig.mount.ledger().size();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    const auto since = ledger_since(rig.mount, before);
    REQUIRE_FALSE(since.empty());
    CHECK(since[0] == "MoveStop");
    rig.settle_slew_stop();  // the stop is verified (#3701)
    // Sent once: the connect after that one sends no stop.
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    const auto again = rig.mount.ledger().size();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    const auto later = ledger_since(rig.mount, again);
    REQUIRE_FALSE(later.empty());
    CHECK(later[0] == "IsParked");
}

TEST_CASE("Bisque disconnect - a running MoveAxis is stopped before the socket closes",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    SECTION("after the start") {
        REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
        REQUIRE_NOTHROW(rig.driver->set_connected(false));
    }
    SECTION("during the start reply") {
        // Request disconnect before TheSkyX answers. It must see and stop the accepted jog.
        rig.mount.on_move_start = [&] { rig.driver->disconnect(); };
        REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
        REQUIRE(wait_real([&] { return !rig.driver->get_connecting(); }));
        REQUIRE_FALSE(rig.driver->get_connected());
    }
    CHECK(rig.mount.move_stops.load() == 1);
    // A disconnect with nothing moving sends no stop.
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    CHECK(rig.mount.move_stops.load() == 1);
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
}

TEST_CASE("Bisque sync slew - an AbortSlew whose stop failed as the slew completed fails the wait, not lands it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 2;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).slew_complete.set([&] {
        rig.mount.fail_abort = true;
        try {
            rig.driver->abort_slew();
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the refusal is the point
        }
        rig.mount.fail_abort = false;
    });
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).slew_complete.set(nullptr);
    require_alpaca_error([&] { slewed.get(); }, alpacacore::AlpacaError::DriverException);
    CHECK(contains(slewing_failure(*rig.driver), "AbortSlew failed"));
}

TEST_CASE("Bisque link loss - a connect whose stop fails fails, and the next connect sends the stop",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    lose_link(rig);
    CHECK_FALSE(wrapper.is_connected());  // the poll that latched the loss released the wrapper
    rig.mount.fail_move_stop = true;
    require_alpaca_error([&] { rig.driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK_FALSE(wrapper.is_connected());  // and so did the failed connect
    rig.mount.fail_move_stop = false;
    const auto before = rig.mount.ledger().size();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    const auto since = ledger_since(rig.mount, before);
    REQUIRE(since.size() >= 2);
    CHECK(since[0] == "MoveStop");
    CHECK(since[1] == "IsParked");
}

namespace {

// The status poll's position read: the chunk hang_up_on() matches to hang up under the poll.
constexpr const char* kGetRaDecChunk = "/* Java Script */var Out;sky6RASCOMTele.GetRaDec();";

}  // namespace

// Decision 0009 rule 2a, the #3474 shape on Bisque: TheSkyX closing (FIN) or resetting (RST) the connection under the
// status poll counted as one failed tick of three; the poll ran on against the dead socket, latched "Communications
// compromised" at ERROR three ticks later and polled until the 30 s staleness bound. The loss now ends the poll in the
// tick that meets it: Connected false at once, the loss stamped at that tick's clock, no fault, the getters and
// commands NotConnected, DeviceState empty, LinkFault naming the loss, and Connected=true relinks.
// Falsified by: bisque_telescope_driver.cpp fail_probe_if_link_gone() without link_lost_at_.note() and
// polled_.lose_link() (the poll stays parked on the clock, no stamp is taken, and three ticks on the fault latches).
TEST_CASE("Bisque link loss - TheSkyX closing the connection ends the status poll in the tick that meets it",
          "[bisque][telescope][link-lost][taskclock]") {
    ClockedBisque rig;
    for (const bool reset : {false, true}) {
        CAPTURE(reset);
        std::atomic<int> faults{0};
        alpacacore::test::CaseLogSink log(alpacacore::logging::LogLevel::Error, [&](auto, std::string_view message) {
            if (message.find("Communications compromised") != std::string_view::npos) ++faults;
        });
        alpacacore::vendor::bisque::set_status_poll_paused_for_testing(*rig.driver, false);
        REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
        rig.server.hang_up_on(kGetRaDecChunk, reset);

        rig.clock.advance(std::chrono::seconds(1));  // one tick: its position read meets the hangup
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
        const auto lost_at = rig.clock.now();

        CHECK_FALSE(rig.driver->get_connected());
        CHECK(alpacacore::test::wait_until([&] { return rig.clock.waiter_count() == 0; }, std::chrono::seconds(1)));
        for (int i = 0; i < 3; ++i) {  // no poll is left to tick, so no fault latches
            rig.clock.advance(std::chrono::seconds(1));
            REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
        }
        CHECK(faults.load() == 0);
        CHECK(alpacacore::vendor::bisque::consume_link_lost_at_for_testing(*rig.driver) == lost_at);
        CHECK(rig.driver->get_link_fault() == "TheSkyX link lost");
        CHECK(rig.driver->get_device_state().empty());
        require_alpaca_error([&] { (void)rig.driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
        require_alpaca_error([&] { rig.driver->set_tracking(true); }, alpacacore::AlpacaError::NotConnected);

        // No autonomous reconnect: Connected=true relinks and the poll serves again.
        rig.connect();
        CHECK(rig.driver->get_connected());
        CHECK(rig.driver->get_link_fault().empty());
        CHECK_NOTHROW(rig.driver->get_right_ascension());
    }
}

// Decision 0009 rule 2a: a hangup met by a command, not by the poll, reads Connected false at once, before any tick;
// the next poll cycle stamps the loss at its clock. (The poll thread ending is pinned by the case above.)
// Falsified by: bisque_protocol_wrapper.cpp fail_exchange_locked() without setting kLostBit in session_word_ (Connected
// reads true after the hangup, and the cycle counts one failed poll and stamps nothing).
TEST_CASE("Bisque link loss - a hangup on a command reads Connected false at once and the next poll cycle stamps it",
          "[bisque][telescope][link-lost][taskclock]") {
    ClockedBisque rig;
    rig.server.hang_up_on("/* Java Script */", false);
    require_alpaca_error([&] { rig.driver->set_tracking(false); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault() == "TheSkyX link lost");
    CHECK_FALSE(alpacacore::vendor::bisque::consume_link_lost_at_for_testing(*rig.driver).has_value());

    rig.clock.advance(std::chrono::seconds(2));
    CHECK_FALSE(poll_now(*rig.driver));
    CHECK(alpacacore::vendor::bisque::consume_link_lost_at_for_testing(*rig.driver) == rig.clock.now());
    CHECK_FALSE(rig.driver->get_connected());

    rig.connect();
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
}

// Decision 0009 rules 4 and 5: a hangup met by a command, before any poll tick (the paused poll never runs the on-lost
// release), leaves the wrapper held for this driver. The client's Disconnect releases it, so another device may
// connect; a Connect=true with no Disconnect (the relink) releases it before it connects. Either way the Connect
// relinks rather than meeting "already connected".
// Falsified by: bisque_telescope_driver.cpp the lost-link Disconnect without release_if_lost() (the wrapper is still
// held after the Disconnect), or the connect without protocol.release_if_lost() (the relink is refused as a second
// connection).
TEST_CASE("Bisque link loss - a command hangup releases the wrapper on the Disconnect and on the relink",
          "[bisque][telescope][link-lost][connect]") {
    ClockedBisque rig;
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    rig.server.hang_up_on("/* Java Script */", false);
    require_alpaca_error([&] { rig.driver->set_tracking(false); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(rig.driver->get_connected());
    SECTION("the client's Disconnect, then Connect") {
        rig.driver->set_connected(false);
        CHECK_FALSE(rig.driver->get_connected());
        CHECK(wrapper.link_alive());  // released: another device could connect now
        CHECK_FALSE(wrapper.is_connected());
    }
    SECTION("Connect=true on the lost link (the relink)") {
        CHECK_FALSE(wrapper.link_alive());  // still held for this driver
    }
    rig.connect();
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    CHECK_NOTHROW(rig.driver->get_right_ascension());
}

// #3474 review: the lost session of one Bisque device stays held until that device releases it. A second device's
// Connect is refused and does not release it (its release names its own, older session); after the owner's
// Disconnect the second device connects.
// Falsified by: bisque_protocol_wrapper.cpp release_if_lost() comparing the loss bit alone (the second device's
// Connect releases the first device's lost session and connects under it).
TEST_CASE("Bisque link loss - a second Bisque device cannot take the wrapper under another device's lost session",
          "[bisque][telescope][link-lost][connect]") {
    ClockedBisque rig(false);
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    alpacacore::test::FakeTaskClock other_clock;
    auto other = alpacacore::vendor::bisque::create_bisque_telescope(1, loopback(rig.server.port()), other_clock);
    // The other device once held a session, now gone: its release names that stale id, as a real driver's would.
    REQUIRE_NOTHROW(other->set_connected(true));
    REQUIRE_NOTHROW(other->set_connected(false));
    rig.connect();

    rig.server.hang_up_on("/* Java Script */", false);
    require_alpaca_error([&] { rig.driver->set_tracking(false); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(wrapper.link_alive());

    CHECK_THROWS(other->set_connected(true));
    CHECK_FALSE(other->get_connected());
    CHECK_FALSE(wrapper.link_alive());  // still held for the first device
    CHECK_FALSE(rig.driver->get_connected());

    rig.driver->set_connected(false);  // the owner releases its lost session
    REQUIRE_NOTHROW(other->set_connected(true));
    CHECK(other->get_connected());
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());  // disconnected: the other device's session is no fault of this one
    REQUIRE_NOTHROW(other->set_connected(false));
}

// #3474 review: a loss a getter latches (a frame no tick refreshed for util::kLinkStalenessBound, no fault latched, the
// socket open) with no poll cycle after it never runs the on-lost close, so the session still holds the wrapper. The
// client's Disconnect, or its relink, closes the driver's own session; before, every later Connect met "already
// connected" until the bridge restarted. (The rig's poll is paused, so no tick refreshes the frame.)
// Falsified by: bisque_telescope_driver.cpp the lost-link Disconnect and the connect calling release_if_lost() in place
// of disconnect_session() (no hangup set the loss bit, so the held session stays and the Connect is refused).
TEST_CASE("Bisque link loss - a loss a getter latched releases the wrapper on the Disconnect and on the relink",
          "[bisque][telescope][link-lost][connect]") {
    ClockedBisque rig;
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    // The getter latches the loss; no poll cycle runs after it.
    require_alpaca_error([&] { (void)rig.driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(rig.driver->get_connected());
    SECTION("the client's Disconnect, then Connect") {
        rig.driver->set_connected(false);
        CHECK_FALSE(alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().is_connected());
    }
    SECTION("Connect=true on the lost link (the relink)") {}
    rig.connect();
    CHECK(rig.driver->get_connected());
    CHECK_NOTHROW(rig.driver->get_right_ascension());
}

// #3474 review: a hangup in place of the reply to a MoveAxis start may follow the whole jog script, and a jog has no
// end of its own. The lost link owes the stop, and the reconnect sends it first.
// Falsified by: bisque_telescope_driver.cpp move_axis_under_initiator() without relink_move_stop_.note_link_lost(true)
// after a start that met a hangup (the reconnect sends no MoveStop).
TEST_CASE("Bisque link loss - a hangup in place of a MoveAxis start's reply leaves the stop to the reconnect",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.server.hang_up_on("/* Java Script */var Out;try {sky6RASCOMTele.DoCommand(9,", true);
    require_alpaca_error([&] { rig.driver->move_axis(0, kJogRate); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.driver->set_connected(false);  // the client's Disconnect of the lost link keeps the stop
    const auto before = rig.mount.ledger().size();
    rig.connect();
    const auto since = ledger_since(rig.mount, before);
    REQUIRE_FALSE(since.empty());
    CHECK(since[0] == "MoveStop");
}

// #3474 review: a hangup in place of the slew's reply may follow the whole SlewToRaDec script, so TheSkyX may be
// slewing. The slew keeps Slewing (it is not undone as "nothing was sent"), the lost link owes the stop, and the
// reconnect sends Abort() first.
// Falsified by: bisque_telescope_driver.cpp send_slew() treating every NotConnected as unsent
// (undo_failed_slew_locked() clears Slewing, no relink stop is owed and the reconnect sends no Abort()). The hangup
// count, not the loss bit, decides, so a poll whose on-lost clears the bit before the catch cannot hide the hangup.
TEST_CASE("Bisque link loss - a hangup in place of the slew's reply leaves the stop to the reconnect",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.server.hang_up_on("/* Java Script */var Out;try {sky6RASCOMTele.Asynchronous = true;", true);
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.driver->set_connected(false);  // the client's Disconnect of the lost link keeps the stop
    const auto before = rig.mount.ledger().size();
    rig.connect();
    const auto since = ledger_since(rig.mount, before);
    REQUIRE_FALSE(since.empty());
    CHECK(since[0] == "Abort");
}

// #3921: a Park ends the slew it replaces only once TheSkyX took it, so a hangup keeps the stop that slew is owed.
TEST_CASE("Bisque link loss - a hangup in place of the reply to a Park over a slew leaves the slew's stop",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.server.hang_up_on(
        "/* Java Script */var Out;try {sky6RASCOMTele.Asynchronous = true;sky6RASCOMTele.ParkAndDoNotDisconnect", true);
    require_alpaca_error([&] { rig.driver->park(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(rig.driver->get_connected());
    const auto before = rig.mount.ledger().size();
    rig.connect();
    const auto since = ledger_since(rig.mount, before);
    REQUIRE_FALSE(since.empty());
    CHECK(since[0] == "Abort");
}

// Decision 0009 rule 2a: TheSkyX hanging up on the connect's first status read fails the Connect with NotConnected.
// The seed swallowed the failure, published a frame with nothing known and completed the connect on a dead socket.
// Falsified by: bisque_protocol_wrapper.cpp fail_exchange_locked() without setting kLostBit in session_word_ (the seed
// publishes an empty frame and the Connect succeeds with Connected true).
TEST_CASE("Bisque link loss - a hangup on the connect's first status read fails the Connect",
          "[bisque][telescope][link-lost][connect]") {
    ClockedBisque rig(false);
    rig.server.hang_up_on(kGetRaDecChunk, false);
    require_alpaca_error([&] { rig.driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().link_alive());  // the Connect released it

    rig.connect();  // the next Connect opens the link again
    CHECK(rig.driver->get_connected());
    CHECK_NOTHROW(rig.driver->get_right_ascension());
}

TEST_CASE("Bisque disconnect - a MoveAxis stop that fails is sent by the next connect",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->move_axis(1, kJogRate));
    rig.mount.fail_move_stop = true;
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    rig.mount.fail_move_stop = false;
    const auto before = rig.mount.ledger().size();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    const auto since = ledger_since(rig.mount, before);
    REQUIRE(since.size() >= 2);
    CHECK(since[0] == "MoveStop");
    CHECK(since[1] == "IsParked");
}

TEST_CASE("Bisque motion safety - a stop that fails is named in the failure, and Slewing raises it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    try {
        slewed.get();
        FAIL("Expected the slew deadline");
    } catch (const alpacacore::AlpacaException& ex) {
        // #2699: the call fails at its deadline; the stop runs on its own slot and Slewing raises its outcome.
        CHECK(std::string(ex.what()) == "Slew timed out after 120 seconds");
    }
    rig.settle_slew_stop();
    CHECK(rig.mount.slewing.load());
    CHECK(contains(slewing_failure(*rig.driver), "Slew timed out after 120 seconds, and stopping it failed"));

    rig.mount.drop_slew_reply = true;
    try {
        rig.driver->slew_to_coordinates_async(5.5, 20.0);
        FAIL("Expected an unconfirmed slew");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(contains(ex.what(), "TheSkyX did not confirm the slew"));
    }
    rig.settle_slew_stop();
    CHECK(contains(slewing_failure(*rig.driver), "TheSkyX did not confirm the slew"));
    CHECK(contains(slewing_failure(*rig.driver), "stopping it failed"));
    rig.mount.drop_slew_reply = false;
    rig.mount.ignore_aborts = 0;
}

// #3921: the wait looked only at Connected, so it ran on in the next session and reported success there.
TEST_CASE("Bisque sync slew - the wait ends with the session or the claim it started with",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool settling = GENERATE(false, true);  // the settle sleep after the landing, or the wait for it
    CAPTURE(settling);
    rig.driver->set_slew_settle_time(settling ? 30 : 0);
    rig.mount.slew_polls_needed = settling ? 0 : 100000;
    auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    if (settling) {
        REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the landing gate's sleep
        const auto waits = rig.clock.wait_count();
        rig.clock.advance(alpacacore::util::kStillSampleSpacing);
        REQUIRE(rig.clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5)));  // the settle sleep
        rig.mount.slew_polls_needed = 100000;
    } else {
        REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    }
    int expected = alpacacore::AlpacaError::InvalidOperation;
    SECTION("a Disconnect and Connect") {
        expected = alpacacore::AlpacaError::NotConnected;
        rig.driver->set_connected(false);
        rig.connect();
    }
    SECTION("another client's slew") { REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0)); }
    SECTION("an AbortSlew") { REQUIRE_NOTHROW(rig.driver->abort_slew()); }
    SECTION("a Park") { REQUIRE_NOTHROW(rig.driver->park()); }
    SECTION("a FindHome") {
        REQUIRE_NOTHROW(rig.driver->find_home());
        REQUIRE(wait_real([&] { return rig.mount.find_home_commands.load() == 1; }));  // sent from its body
    }
    rig.mount.slewing = false;  // TheSkyX reads complete: the old wait took that for its own landing
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    CHECK(error_code_of([&] { slewed.get(); }) == expected);
}

TEST_CASE("Bisque sync slew - a retarget since the slew started is not stopped by the old slew's deadline",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0));  // another client's retarget
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    require_alpaca_error([&] { slewed.get(); }, alpacacore::AlpacaError::InvalidOperation);  // #3921
    rig.clock.advance(std::chrono::seconds(125));
    CHECK(rig.mount.abort_commands.load() == 0);  // the retarget owns the mount now
}

namespace {

// Starts a Park or a FindHome over whatever runs, and waits until its poll body waits on the clock.
void park_or_home(ClockedBisque& rig, bool park) {
    const auto starts = rig.clock.task_start_count();
    park ? rig.driver->park() : rig.driver->find_home();
    rig.wait_for_bodies(starts);
}

}  // namespace

// #3921: the replaced slew kept its deadline, whose Abort() then stopped the Park or FindHome.
TEST_CASE("Bisque Park and FindHome - the deadline of a slew they replaced sends no Abort",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool park = GENERATE(true, false);
    const bool blocking = GENERATE(true, false);
    CAPTURE(park, blocking);
    rig.mount.slew_polls_needed = 100000;
    rig.mount.park_polls_needed = 100000;
    rig.mount.find_home_ms = 600000;
    std::future<void> slewed;
    if (blocking) {
        slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
        REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    } else {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    }
    rig.clock.advance(std::chrono::seconds(10));
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    park_or_home(rig, park);
    // 305 s after the slew started, past its deadline (120 s blocking, 300 s async); the Park's own is at 310 s.
    rig.clock.advance(std::chrono::seconds(295));
    if (blocking) {
        CHECK(wait_real([&] { return ready(slewed); }));
        CHECK(error_code_of([&] { slewed.get(); }) == alpacacore::AlpacaError::InvalidOperation);
    }
    poll_now(*rig.driver);  // the tick that starts the stop of an async slew
    CHECK_FALSE(wait_real([&] { return rig.mount.abort_commands.load() != 0; }, std::chrono::milliseconds(200)));
    CHECK(rig.driver->get_slewing());
}

// #3921: the poll went on to judge the replaced slew's landing, so Slewing raised a miss after a good Park.
TEST_CASE("Bisque Park and FindHome - a slew they replaced is not judged for its landing",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool park = GENERATE(true, false);
    CAPTURE(park);
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(9.0, 40.0));  // the fake stays at RA 5.5, Dec 20
    rig.mount.slewing = false;                                          // the Park or FindHome takes the mount
    REQUIRE_NOTHROW(park ? rig.driver->park() : rig.driver->find_home());
    REQUIRE(wait_real([&] { return park ? rig.driver->get_at_park() : rig.driver->get_at_home(); }));
    for (int i = 0; i < 12; ++i) {  // past the slew's start grace and its landing gate
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #3921: TheSkyX refused the command, so the slew runs on and keeps its claim and its deadline.
TEST_CASE("Bisque Park and FindHome - a refused one leaves the slew running, and bounded",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool park = GENERATE(true, false);
    CAPTURE(park);
    rig.mount.slew_polls_needed = 100000;
    rig.mount.reject_park = true;
    rig.mount.fail_find_home = 1;
    const auto refuse = [&] {
        if (park) {
            CHECK_THROWS(rig.driver->park());
            CHECK(rig.driver->get_slewing());
        } else {
            REQUIRE_NOTHROW(rig.driver->find_home());
            REQUIRE(wait_real([&] { return motion_failed(*rig.driver); }));
        }
    };
    SECTION("a blocking slew lands") {
        auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
        REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
        refuse();
        rig.mount.slewing = false;
        CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
        CHECK_NOTHROW(slewed.get());
    }
    SECTION("an async slew is stopped at its deadline") {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        refuse();
        rig.clock.advance(std::chrono::seconds(305));
        poll_now(*rig.driver);
        CHECK(wait_real([&] { return rig.mount.abort_commands.load() == 1; }));
        rig.settle_slew_stop();
        CHECK_FALSE(rig.mount.slewing.load());
    }
}

TEST_CASE("Bisque AbortSlew - a stop it cannot verify fails, and Slewing raises it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.fail_slew_polls = 1000;  // #2966: a failed read is unknown, never a verified stop
    rig.abort();
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.abort_commands.load() == 3);
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    rig.mount.fail_slew_polls = 0;
}

// #3921: an AbortSlew that failed cleared the claim and sent nothing more, so the GOTO ran to its target.
TEST_CASE("Bisque AbortSlew - a stop that failed is sent again, and Slewing raises the failure until the next command",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.fail_abort = true;
    const auto starts = rig.clock.task_start_count();
    CHECK_THROWS(rig.driver->abort_slew());
    rig.wait_for_bodies(starts);  // the check waits on the clock
    SECTION("the resent stop works") {
        rig.mount.fail_abort = false;
        rig.advance_caps(std::chrono::seconds(0));
        CHECK(rig.mount.abort_commands.load() == 2);
        CHECK_FALSE(rig.mount.slewing.load());
        const auto failure = slewing_failure(*rig.driver);
        CHECK(contains(failure, "AbortSlew failed"));
        CHECK_FALSE(contains(failure, alpacacore::util::kStopNotVerifiedText));
        rig.abort_idle();  // the next command clears it: the check ended the slew
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("no stop is answered") {
        rig.advance_caps(std::chrono::seconds(0));
        CHECK(rig.mount.abort_commands.load() == 3);
        const auto failure = slewing_failure(*rig.driver);
        CHECK(contains(failure, "AbortSlew failed"));
        CHECK(contains(failure, alpacacore::util::kStopNotVerifiedText));
        rig.mount.fail_abort = false;
    }
    SECTION("a newer slew ends the check") {
        rig.mount.fail_abort = false;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0));
        rig.advance_caps(std::chrono::seconds(0));
        CHECK(rig.mount.abort_commands.load() == 1);
        CHECK(rig.mount.slewing.load());
        CHECK(rig.driver->get_slewing());
    }
    SECTION("a MoveAxis stop does not leave the aborted GOTO running") {
        rig.mount.fail_abort = false;
        REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));  // the check of the Abort() runs on
        CHECK(rig.driver->get_slewing());
        rig.advance_caps(std::chrono::seconds(0));
        CHECK_FALSE(rig.mount.slewing.load());
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("a Disconnect or a lost link leaves the stop to the next Connect") {
        const bool lost = GENERATE(false, true);
        CAPTURE(lost);
        rig.mount.fail_abort = false;
        lost ? lose_link(rig) : rig.driver->set_connected(false);
        const auto before = rig.mount.ledger().size();
        rig.connect();
        const auto since = ledger_since(rig.mount, before);
        REQUIRE_FALSE(since.empty());
        CHECK(since[0] == "Abort");
    }
}

// #3921: a jog reads "slew complete" and may creep below what two position reads show, so the still fake must not
// count as stopped while no stop was answered.
TEST_CASE("Bisque MoveAxis - a jog whose stop failed is stopped again, and counts as stopped only once answered",
          "[bisque][telescope][goto-safety][taskclock][moveaxis]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.mount.fail_abort = true;
    rig.mount.fail_move_stop = true;
    const bool abort = GENERATE(true, false);
    CAPTURE(abort);
    const auto starts = rig.clock.task_start_count();
    CHECK_THROWS(abort ? rig.driver->abort_slew() : rig.driver->move_axis(0, 0.0));
    rig.wait_for_bodies(starts);
    CHECK(rig.mount.move_stops.load() == (abort ? 0 : 1));  // AbortSlew's Abort() failed first
    SECTION("the resent stop works") {
        rig.mount.fail_abort = false;
        rig.mount.fail_move_stop = false;
        rig.advance_caps(std::chrono::seconds(0));
        const int stops = rig.mount.move_stops.load();
        CHECK(stops == (abort ? 1 : 2));
        CHECK(contains(slewing_failure(*rig.driver), "AbortSlew failed") == abort);
        rig.advance_caps(std::chrono::seconds(61));  // the jog is over, and so is its cap
        CHECK(rig.mount.move_stops.load() == stops);
        rig.abort_idle();
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("no stop is answered: the cap is left") {
        rig.advance_caps(std::chrono::seconds(0));
        CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
        rig.mount.fail_abort = false;
        rig.mount.fail_move_stop = false;
        rig.advance_caps(std::chrono::seconds(57));
        CHECK(contains(slewing_failure(*rig.driver), "ran 60 s"));
    }
}

// #3921: the check of the answered stop went on as if no stop had been answered, and sent another.
TEST_CASE("Bisque MoveAxis - a second stop that is answered after a failed one is not sent again",
          "[bisque][telescope][goto-safety][taskclock][moveaxis]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.mount.fail_move_stop = true;
    const auto starts = rig.clock.task_start_count();
    CHECK_THROWS(rig.driver->move_axis(0, 0.0));
    rig.wait_for_bodies(starts);
    rig.mount.fail_move_stop = false;
    rig.stop(0);
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.move_stops.load() == 2);
    CHECK_FALSE(rig.driver->get_slewing());
}

// #3921: AbortSlew had already retired the Park or FindHome body, so nothing bounded or reported the motion.
TEST_CASE("Bisque AbortSlew - a stop that failed during a Park or a FindHome is sent again",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool park = GENERATE(true, false);
    CAPTURE(park);
    rig.mount.park_polls_needed = 100000;
    rig.mount.find_home_ms = 600000;
    rig.mount.abort_ends_park = true;
    const auto starts = rig.clock.task_start_count();
    park ? rig.driver->park() : rig.driver->find_home();
    rig.wait_for_bodies(starts);  // the poll body
    rig.mount.fail_abort = true;
    const auto abort_starts = rig.clock.task_start_count();
    CHECK_THROWS(rig.driver->abort_slew());
    CHECK(contains(slewing_failure(*rig.driver), "AbortSlew failed"));
    rig.wait_for_bodies(abort_starts);
    rig.mount.fail_abort = false;
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.abort_commands.load() == 2);
    CHECK(contains(slewing_failure(*rig.driver), "AbortSlew failed"));
    rig.abort_idle();
    CHECK_FALSE(rig.driver->get_slewing());
}

// #3921: AbortSlew ended the Park or FindHome body and nothing checked its Abort(), so Slewing read false on a mount
// that moved on.
TEST_CASE("Bisque AbortSlew - the stop of a Park or a FindHome is checked, and sent again",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool park = GENERATE(true, false);
    CAPTURE(park);
    rig.mount.park_polls_needed = 100000;
    rig.mount.find_home_ms = 600000;
    rig.mount.abort_ends_park = true;
    const auto starts = rig.clock.task_start_count();
    park ? rig.driver->park() : rig.driver->find_home();
    rig.wait_for_bodies(starts);  // the poll body
    rig.mount.ignore_aborts = 1;
    const auto abort_starts = rig.clock.task_start_count();
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK(rig.driver->get_slewing());
    rig.wait_for_bodies(abort_starts);
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.abort_commands.load() == 2);
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque link loss - a slew the lost link left running gets Abort() first from the reconnect",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    lose_link(rig);
    const auto before = rig.mount.ledger().size();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    const auto since = ledger_since(rig.mount, before);
    REQUIRE(since.size() >= 2);
    CHECK(since[0] == "Abort");  // a slew only: no DoCommand(10)
    CHECK(since[1] == "IsParked");

    rig.settle_slew_stop();
    REQUIRE_FALSE(rig.driver->get_slewing());
    const int stops = rig.mount.abort_commands.load();
    rig.driver->set_connected(false);
    rig.connect();
    CHECK(rig.mount.abort_commands.load() == stops);
}

// #3348: an Abort() TheSkyX acknowledges but the mount ignores. The reconnect's stop gets AbortSlew's stop check, and
// Slewing reads true until it verifies.
TEST_CASE("Bisque link loss - an Abort the mount ignores on the reconnect is sent again, three times at most",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    lose_link(rig);
    const int aborts_before = rig.mount.abort_commands.load();
    const int ignored = GENERATE(1, 10);
    CAPTURE(ignored);
    rig.mount.ignore_aborts = ignored;
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    CHECK(rig.driver->get_slewing());
    pause_poll(*rig.driver);
    SECTION("the check runs to its end") {
        rig.settle_slew_stop();
        if (ignored == 1) {
            CHECK(rig.mount.abort_commands.load() == aborts_before + 2);
            CHECK_FALSE(rig.mount.slewing.load());
            CHECK_FALSE(rig.driver->get_slewing());
        } else {
            CHECK(rig.mount.abort_commands.load() == aborts_before + 3);
            CHECK(rig.mount.slewing.load());
            CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
        }
    }
    SECTION("a link lost during the check leaves the stop owed") {
        lose_link(rig);
        rig.mount.ignore_aborts = 0;
        REQUIRE_NOTHROW(rig.driver->set_connected(true));
        CHECK(rig.mount.abort_commands.load() == aborts_before + 2);
        CHECK_FALSE(rig.mount.slewing.load());
    }
}

// #2966 review: AbortSlew clears Slewing before its stop check verifies the stop. A link lost during the check must
// still leave the stop to the next connect, as a running slew does.
TEST_CASE("Bisque link loss - an AbortSlew whose stop check had not ended gets Abort() first from the reconnect",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;  // the slew goes on: the check cannot verify the stop
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.abort();
    lose_link(rig);
    rig.mount.ignore_aborts = 0;
    const auto before = rig.mount.ledger().size();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    const auto since = ledger_since(rig.mount, before);
    REQUIRE(since.size() >= 2);
    CHECK(since[0] == "Abort");
    CHECK(since[1] == "IsParked");
}

// #2966 review: AbortSlew clears Slewing before its stop check verifies the stop. A DirectGuide during the check would
// hold the socket, block the check's reads and be cut by a re-sent Abort(), so PulseGuide waits for the check to end.
TEST_CASE("Bisque AbortSlew - PulseGuide is refused while the stop check runs, and accepted once it ends",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 1;  // the check sends Abort() again, and that one stops the slew
    rig.abort();
    require_alpaca_error([&] { rig.driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK_THROWS_WITH(rig.driver->pulse_guide(0, 100),
                      "PulseGuide is not allowed until the stop check has verified the stop");
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.abort_commands.load() == 2);
    CHECK_FALSE(rig.driver->get_slewing());  // the check verified the stop
    CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
}

// #2966 review: a client disconnect during the stop check ends the check with no verdict. The stop is not verified, so
// the next connect sends Abort() first, as after a lost link (decision 0009).
TEST_CASE("Bisque AbortSlew - a disconnect during the stop check leaves Abort() first to the next connect",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;  // the slew goes on: the check cannot verify the stop
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.abort();
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    rig.mount.ignore_aborts = 0;
    const auto before = rig.mount.ledger().size();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    const auto since = ledger_since(rig.mount, before);
    REQUIRE(since.size() >= 2);
    CHECK(since[0] == "Abort");
    CHECK(since[1] == "IsParked");
}

// #2966 review: an AbortSlew that stopped a jog over a running slew owes the jog's stop too. A lost link or a client
// disconnect during its check leaves both stops to the next connect: Abort(), then DoCommand(10).
TEST_CASE("Bisque AbortSlew - a stop check that owes a jog's stop leaves Abort() and DoCommand(10) to the reconnect",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    const bool clean_disconnect = GENERATE(false, true);
    CAPTURE(clean_disconnect);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;  // the slew goes on: the check cannot verify the stop
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.move(0, kJogRate);
    rig.abort();
    if (clean_disconnect) {
        REQUIRE_NOTHROW(rig.driver->set_connected(false));
    } else {
        lose_link(rig);
    }
    rig.mount.ignore_aborts = 0;
    const auto before = rig.mount.ledger().size();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    const auto since = ledger_since(rig.mount, before);
    REQUIRE(since.size() >= 3);
    CHECK(since[0] == "Abort");
    CHECK(since[1] == "MoveStop");
    CHECK(since[2] == "IsParked");
}

TEST_CASE("Bisque AbortSlew - a running MoveAxis is stopped too", "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.abort();
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(rig.driver->get_slewing());
    rig.advance_caps(std::chrono::seconds(0));  // the stop is verified (#3701)
    CHECK_FALSE(rig.driver->get_slewing());
    // With nothing moving, AbortSlew sends Abort() alone.
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK(rig.mount.move_stops.load() == 1);
}

TEST_CASE("Bisque MoveAxis - a cap stop on one axis clears both, since DoCommand(10) stops both",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(30));
    rig.move(1, kJogRate);
    rig.advance_caps(std::chrono::seconds(31));  // axis 0 is past its cap
    CHECK(rig.mount.move_stops.load() == 1);
    rig.advance_caps(std::chrono::seconds(30));  // axis 1's cap would have passed: no second stop
    CHECK(rig.mount.move_stops.load() == 1);
}

// #3350: a cap stop clears only the jogs that ran when it went out. A MoveAxis on the other axis that starts while the
// stop is being verified keeps its flag, its lease and its own cap.
TEST_CASE("Bisque MoveAxis - a jog the other axis starts after a cap stop went out keeps running and its cap",
          "[bisque][telescope][goto-safety][taskclock][move-axis-lease]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    ClockedBisque rig;
    const int axis = GENERATE(0, 1);
    const int other = 1 - axis;
    const int other_pulse = other == 1 ? 0 : 2;  // North on Dec; East on RA
    CAPTURE(axis);
    auto& book = rig.driver->move_axis_leases();
    rig.move(axis, kJogRate);
    book.note_move_axis("client-1", axis, kJogRate, std::chrono::steady_clock::now(), book.generation());
    rig.clock.advance(std::chrono::seconds(61));  // the cap's stop goes out; its verify rounds wait on the clock
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(rig.mount.move_stops.load() == 1);

    rig.move(other, kJogRate);  // after the stop: DoCommand(10) did not stop this jog
    book.note_move_axis("client-1", other, kJogRate, std::chrono::steady_clock::now(), book.generation());
    rig.advance_caps(std::chrono::seconds(0));  // the stop verifies
    REQUIRE(contains(slewing_failure(*rig.driver), "MoveAxis on axis " + std::to_string(axis) + " ran 60 s"));

    CHECK(book.move_axis_running());  // the other axis's MoveAxis is still in the book
    std::string message;
    CHECK(error_code_of([&] { rig.driver->pulse_guide(other_pulse, 100); }, &message) == AlpacaError::InvalidOperation);
    CHECK(message == "PulseGuide is not allowed on an axis MoveAxis is moving");
    CHECK(rig.mount.guide_commands.load() == 0);

    rig.advance_caps(std::chrono::seconds(60));  // the other axis's own 60 s
    CHECK(rig.mount.move_stops.load() == 2);
    CHECK(contains(slewing_failure(*rig.driver), "MoveAxis on axis " + std::to_string(other) + " ran 60 s"));
    CHECK_FALSE(book.move_axis_running());
}

// #2651: the cap body is joined by a disconnect, so a cap whose verified stop is still running when the session ends
// writes nothing into the next one.
TEST_CASE("Bisque MoveAxis - a disconnect during the cap's verified stop writes nothing into the new session",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(61));  // the cap's first stop goes out; its verify rounds wait
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(rig.mount.move_stops.load() == 1);
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    rig.advance_caps(std::chrono::seconds(1));
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #4029: TheSkyX answered the cap's stop but nothing has verified it, so the axis may ignore the Disconnect's stop too.
TEST_CASE("Bisque MoveAxis - a disconnect while the cap's stop verifies leaves DoCommand(10) to the next connect",
          "[bisque][telescope][goto-safety][moveaxis][taskclock]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(61));
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(rig.mount.move_stops.load() == 1);
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    const int stops = rig.mount.move_stops.load();
    rig.connect();
    CHECK(rig.mount.move_stops.load() == stops + 1);
}

// #2651: the stop a cap sends is verified, and a mount that keeps moving through it is stopped 3 times, then Slewing
// raises the kept error and nothing more goes out for this move.
TEST_CASE("Bisque MoveAxis - a cap stop the mount ignores is sent 3 times and Slewing raises it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    BisqueLogCount logs("ran 60 s");
    rig.mount.drift_ra_step_hours = 0.01;
    rig.move(0, kJogRate);
    rig.advance_caps(std::chrono::seconds(61));
    CHECK(rig.mount.move_stops.load() == 3);
    const std::string failure = slewing_failure(*rig.driver);
    CHECK(contains(failure, "MoveAxis on axis 0 ran 60 s, the longest allowed"));
    CHECK(contains(failure, alpacacore::util::kStopNotVerifiedText));
    CHECK(logs.warn_or_worse.load() == 1);
    CHECK(logs.info.load() == 0);
    rig.advance_caps(std::chrono::seconds(30));
    CHECK(rig.mount.move_stops.load() == 3);  // no retry from the cap
    rig.mount.drift_ra_step_hours = 0.0;
}

// Decision 0006 rule 6: a renewal that lands after the cap's last reads of a round, and before the resend they lead to,
// keeps its move: DoCommand(10) would stop it. The cap body is held at the clock read between the two.
// Falsified by: bisque_telescope_driver.cpp move_axis_cap_owns_locked drop the stop_reason() check (a second stop goes
// out and ends the renewed move while Slewing still reads true).
TEST_CASE("Bisque MoveAxis - a renewal that lands just before the cap's resend is not stopped by it",
          "[bisque][telescope][goto-safety][taskclock]") {
    alpacacore::test::ClockReadHold hold;
    ClockedBisque rig;
    const alpacacore::test::ReleaseLatchOnExit release{hold.latch};
    rig.mount.drift_ra_step_hours = 0.01;  // the mount misses the stop and moves on
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(61));  // the cap's first stop goes out; its verify rounds wait
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(rig.mount.move_stops.load() == 1);
    hold.arm(rig.clock, 3);  // the cap's reads: the status, the position, then the round's verdict
    rig.clock.advance(std::chrono::seconds(1));
    REQUIRE(hold.latch.wait_entered());
    rig.move(0, kJogRate);
    hold.latch.release();
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(rig.driver->get_slewing());
    rig.mount.drift_ra_step_hours = 0.0;
}

// #3371: a renewal that lands after the cap's stop verified, and before the cap keeps its outcome, owns the axis: the
// outcome is dropped. The cap body is held at the clock read of the round's verdict.
// Falsified by: bisque_telescope_driver.cpp keep_move_axis_cap_outcome delete "!move_axis_cap_owns_locked(axis, ctx)"
// (Slewing raises "ran 60 s" for the renewed move and its flag is cleared).
TEST_CASE("Bisque MoveAxis - a renewal that lands as the cap's stop verifies keeps its own move",
          "[bisque][telescope][goto-safety][taskclock]") {
    alpacacore::test::ClockReadHold hold;
    ClockedBisque rig;
    const alpacacore::test::ReleaseLatchOnExit release{hold.latch};
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(61));  // the cap's stop goes out
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    rig.clock.advance(std::chrono::milliseconds(500));  // the first position of the still pair
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(rig.mount.move_stops.load() == 1);
    hold.arm(rig.clock, 3);  // the cap's reads: the status, the position, then the round's verdict
    rig.clock.advance(std::chrono::milliseconds(500));
    REQUIRE(hold.latch.wait_entered());
    rig.move(0, kJogRate);
    hold.latch.release();
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.move_stops.load() == 1);
}

// #2651: a move whose cap the slot cannot start is stopped and the MoveAxis fails (fail closed).
TEST_CASE("Bisque MoveAxis - a cap the slot cannot start stops the axis and fails the MoveAxis",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver)
        .move_axis_cap_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    try {
        rig.driver->move_axis(0, kJogRate);
        FAIL("Expected the MoveAxis to fail");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(contains(ex.what(), "MoveAxis on axis 0: the cap could not start"));
    }
    CHECK(rig.mount.move_starts.load() == 1);
    CHECK(rig.mount.move_stops.load() == 1);  // the axis is stopped
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2651: the cap stop is DoCommand(10), which stops both axes, so a MoveAxis(axis, 0) that lands as the cap fires gets
// no cap stop after it (decision 0006 rules 3 and 6): the stop takes the initiator lock the MoveAxis holds, then
// finds its slot cancelled.
TEST_CASE("Bisque MoveAxis - a MoveAxis(axis, 0) that lands as the cap fires gets no cap stop after it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(59));
    poll_now(*rig.driver);
    // The client's stop goes out first; the cap's 60 s passes while it is on the wire, so the cap wakes behind it.
    std::atomic<bool> fired{false};
    rig.mount.on_stop = [&] {
        if (!fired.exchange(true)) rig.clock.advance(std::chrono::seconds(2));  // 61 s, mid-stop
    };
    const auto waits = rig.clock.wait_count();
    const auto starts = rig.clock.task_start_count();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    REQUIRE(rig.clock.wait_for_wait_count(waits + 2, std::chrono::seconds(5)));  // the cap body and the stop check
    rig.wait_for_bodies(starts);
    rig.mount.on_stop = nullptr;
    rig.advance_caps(std::chrono::seconds(0));  // no jump: 1 s ends a round of the stop check (#3701) on one read
    CHECK(rig.mount.move_stops.load() == 1);    // the client's own
    CHECK(slewing_failure(*rig.driver).empty());
}

TEST_CASE("Bisque motion safety - a stop whose session ended meanwhile writes nothing into the new session",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.ignore_aborts = 100;  // the stop fails, so the old session would store a failure
    rig.mount.slew_polls_needed = 100000;
    SECTION("an unconfirmed slew") {
        ReconnectDuringStop reconnect(rig);
        rig.mount.drop_slew_reply = true;
        require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                             alpacacore::AlpacaError::DriverException);
        rig.mount.drop_slew_reply = false;
        reconnect.wait_for_reconnect();
    }
    SECTION("the synchronous deadline") {
        ReconnectDuringStop reconnect(rig);
        auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
        CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
        try {
            slewed.get();
            FAIL("Expected the slew deadline");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(std::string(ex.what()) == "Slew timed out after 120 seconds");
        }
        reconnect.wait_for_reconnect();
    }
    CHECK(slewing_failure(*rig.driver).empty());
    rig.mount.ignore_aborts = 0;
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));  // the reconnect's own stop (#4012)
}

TEST_CASE("Bisque motion safety - a slew bound stop or an AbortSlew whose session ended meanwhile writes nothing",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 1000;  // every Abort() fails, so the old session would store a failure

    // The 300 s bound: its stop, on its own slot (#2699), ends quietly.
    {
        ReconnectDuringStop reconnect(rig);
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        rig.clock.advance(std::chrono::seconds(301));
        poll_now(*rig.driver);
        reconnect.wait_for_reconnect();
    }
    CHECK(slewing_failure(*rig.driver).empty());
    rig.mount.ignore_aborts = 0;
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));  // the reconnect's own stop (#4012)

    // AbortSlew runs the hook on the calling thread, so the reconnect lands inline.
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stop_sent.set([&] {
        rig.mount.fail_abort = false;  // the reconnect's Abort() works
        rig.driver->set_connected(false);
        rig.driver->set_connected(true);
        pause_poll(*rig.driver);
    });

    // AbortSlew: its stop went out, and its check (#2966) is the old session's, so the new session keeps its state.
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE_NOTHROW(rig.driver->abort_slew());  // no check: the session ended
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.fail_abort = true;
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));

    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stop_sent.set(nullptr);
}

// #2823: the FindHome bound is the shared home-search bound (util::kMaxHomeSearchDuration, 300 s), and its stop is
// verified.
TEST_CASE("Bisque FindHome - a home still running at 299 s is left alone, and the 300 s home-search bound stops it",
          "[bisque][telescope][findhome][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.find_home_ms = 100000000;  // TheSkyX homes until an Abort() ends it
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(wait_real([&] { return rig.mount.find_home_commands.load() == 1; }));
    REQUIRE(advance_until(rig.clock, [&] { return rig.virtual_elapsed() >= std::chrono::seconds(299); }));
    CHECK(rig.mount.abort_commands.load() == 0);
    CHECK_FALSE(motion_failed(*rig.driver));
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.abort_commands.load() > 0; }));
    // The verified stop polls every 250 ms: steps that size let it see two still reads within its first round.
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }, 40, std::chrono::milliseconds(250)));
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK(contains(slewing_failure(*rig.driver), "FindHome timed out after 300 seconds; the driver stopped the mount"));
    CHECK(motion_failed(*rig.driver));  // AtHome raises the kept failure
}

// ── #2410 still-open items. Fake-only: no TheSkyX here. ─────────────────────────────────────────────────────────

TEST_CASE("Bisque park - a park that times out at 300 s gets a verified Abort(), and Slewing raises it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.mount.abort_ends_park = true;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    CHECK(advance_until(rig.clock, [&] { return ready(parked) && rig.mount.abort_commands.load() > 0; }));
    // The verified stop polls every 250 ms: steps that size let it see two still reads within its first round.
    CHECK(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }, 40, std::chrono::milliseconds(250)));
    REQUIRE_NOTHROW(parked.get());
    CHECK(rig.mount.abort_commands.load() == 1);
    const auto ledger = rig.mount.ledger();
    REQUIRE_FALSE(ledger.empty());
    CHECK(ledger.back() == "Abort");
    CHECK(contains(slewing_failure(*rig.driver), "Park timed out after 300 seconds; the driver stopped the mount"));
}

TEST_CASE("Bisque park - a park still running at 299 s is left alone, and the 300 s slew budget stops it verified",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.mount.abort_ends_park = true;
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(advance_until(rig.clock, [&] { return rig.virtual_elapsed() >= std::chrono::seconds(299); }));
    CHECK(rig.mount.abort_commands.load() == 0);
    CHECK_FALSE(motion_failed(*rig.driver));
    const auto reads_before = rig.mount.position_reads.load();
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.abort_commands.load() > 0; }));
    // The verified stop polls every 250 ms: steps that size let it see two still reads within its first round.
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }, 40, std::chrono::milliseconds(250)));
    CHECK(rig.virtual_elapsed() >= std::chrono::seconds(300));
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK(rig.mount.position_reads.load() >= reads_before + 2);  // the stop is verified by two still position reads
    CHECK(contains(slewing_failure(*rig.driver), "Park timed out after 300 seconds; the driver stopped the mount"));
}

TEST_CASE("Bisque park - a timed-out park whose stop failed is stopped again 10 s later by the poll",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    CHECK(advance_until(rig.clock, [&] { return ready(parked) && motion_failed(*rig.driver); }));
    REQUIRE_NOTHROW(parked.get());
    CHECK(rig.mount.abort_commands.load() == 3);
    CHECK(contains(slewing_failure(*rig.driver), "and stopping it failed"));
    rig.clock.advance(std::chrono::seconds(11));
    poll_now(*rig.driver);
    rig.settle_slew_stop();  // #2699: the poll starts the retry on the slew stop's slot
    CHECK(rig.mount.abort_commands.load() == 6);
    rig.mount.ignore_aborts = 0;
}

TEST_CASE("Bisque sync slew - a timed-out slew whose stop failed is stopped again 10 s later by the poll",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    require_alpaca_error([&] { slewed.get(); }, alpacacore::AlpacaError::DriverException);
    rig.settle_slew_stop();  // #2699: the stop and its retry run on the slew stop's slot
    CHECK(rig.mount.abort_commands.load() == 3);
    rig.clock.advance(std::chrono::seconds(11));
    poll_now(*rig.driver);
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == 6);
    CHECK(contains(slewing_failure(*rig.driver), "Slew timed out after 120 seconds"));
    CHECK(rig.mount.slew_commands.load() == 1);  // never a new start
    rig.mount.ignore_aborts = 0;
}

TEST_CASE("Bisque slew - an unconfirmed slew whose stop failed is stopped again 10 s later by the poll",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.drop_slew_reply = true;
    rig.mount.ignore_aborts = 100;
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::DriverException);
    rig.mount.drop_slew_reply = false;
    rig.settle_slew_stop();  // #2699: the stop and its retry run on the slew stop's slot
    CHECK(rig.mount.abort_commands.load() == 3);
    rig.clock.advance(std::chrono::seconds(11));
    poll_now(*rig.driver);
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == 6);
    CHECK(contains(slewing_failure(*rig.driver), "TheSkyX did not confirm the slew"));
    CHECK(rig.mount.slew_commands.load() == 1);  // never a new start
    rig.mount.ignore_aborts = 0;
}

TEST_CASE("Bisque sync slew - a slew that comes to rest far from its target fails, and Slewing raises it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(6.0, 21.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    try {
        slewed.get();
        FAIL("Expected the far miss");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(contains(ex.what(), "came to rest"));
    }
    CHECK(contains(slewing_failure(*rig.driver), "came to rest"));

    rig.mount.land_on_target = true;
    auto landed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(6.0, 21.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(landed); }));
    CHECK_NOTHROW(landed.get());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque async slew - a slew that comes to rest far from its target fails, and Slewing raises it",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0));
    rig.clock.advance(std::chrono::seconds(8));
    poll_now(*rig.driver);  // IsSlewComplete reads true: the landing gate takes its first read
    rig.clock.advance(std::chrono::seconds(1));
    poll_now(*rig.driver);  // the second read agrees: the mount is still, 1 deg from its target
    CHECK(contains(slewing_failure(*rig.driver), "came to rest"));

    // A new slew to another target lands on it: each slew start arms its own landing gate.
    rig.mount.land_on_target = true;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.2, 21.5));
    rig.clock.advance(std::chrono::seconds(8));
    poll_now(*rig.driver);
    rig.clock.advance(std::chrono::seconds(1));
    poll_now(*rig.driver);
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

// Decision 0022 rule 3 (#2719): landing polls TheSkyX and never waits for the 8 s hold window.
TEST_CASE("Bisque async slew - a short async slew reports landed before the 8 s hold ends",
          "[bisque][telescope][hold-window][taskclock]") {
    ClockedBisque rig;  // the fake starts at RA 5.5 h, Dec 20 deg
    rig.mount.land_on_target = true;
    rig.mount.slew_polls_needed = 1;  // TheSkyX reports the slew complete at its second poll
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    for (int i = 0; i < 3; ++i) {  // in flight, complete on target (the gate's first read), still: landed at 3 s
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(rig.mount.slew_complete_queries.load() >= 2);
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(alpacacore::vendor::bisque::slew_hold_cleared_for_testing(*rig.driver));  // rule 2: cleared on landing
}

// #4147: a landing is judged by its distance on the sky. 60 arcsec of it at Dec 89 is 3438 arcsec of RA angle, which
// failed the slew, and kept a landed async slew in flight for the 8 s start grace.
// Falsified by: util::landing_miss_arcsec() returning axis_movement_arcsec(), or bisque_telescope_driver.cpp
// complete_predates_motion_locked() taking the distance from the target with it (the async sections).
TEST_CASE("Bisque slew - a landing 60 arcsec off on the sky is a landing near the pole too (#4147)",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    const double dec = GENERATE(45.0, 89.0);
    const double miss_arcsec = GENERATE(60.0, 700.0);
    const bool async = GENERATE(false, true);
    CAPTURE(dec, miss_arcsec, async);
    rig.mount.land_on_target = true;
    rig.mount.slew_polls_needed = 1;
    rig.mount.landing_ra_offset_hours = miss_arcsec / 3600.0 / 15.0 / std::cos(dec * std::numbers::pi / 180.0);
    std::string failure;
    if (async) {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, dec));
        // A far miss waits for the 8 s start grace; a landing does not.
        const int seconds = miss_arcsec > alpacacore::util::kLandingFarMissArcsec ? 10 : 3;
        for (int i = 0; i < seconds; ++i) {
            rig.clock.advance(std::chrono::seconds(1));
            poll_now(*rig.driver);
        }
        failure = slewing_failure(*rig.driver);
    } else {
        auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(6.0, dec); });
        CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
        try {
            slewed.get();
        } catch (const alpacacore::AlpacaException& ex) {
            failure = ex.what();
        }
    }
    CAPTURE(failure);
    if (miss_arcsec > alpacacore::util::kLandingFarMissArcsec) {
        CHECK(contains(failure, "came to rest"));
    } else {
        CHECK(failure.empty());
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

// #4147, #2719: at Dec 89.995 a target 6 h away in RA is 25 arcsec away on the sky. A "complete" that TheSkyX sends
// before the RA axis has turned those 90 degrees is not a landing.
// Falsified by: bisque_telescope_driver.cpp complete_predates_motion_locked() taking the distance from the target with
// util::landing_miss_arcsec().
TEST_CASE("Bisque async slew - a complete read before the RA axis turns near the pole is not a landing (#4147)",
          "[bisque][telescope][hold-window][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake reports every slew complete at once
    rig.mount.dec_degrees = 89.995;
    poll_now(*rig.driver);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(11.5, 89.995));  // from RA 5.5 h
    for (int i = 0; i < 3; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(rig.mount.slew_complete_queries.load() >= 1);
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
    rig.mount.ra_hours = 11.5;  // the mount arrives on its target
    for (int i = 0; i < 2; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2719: early in a slew a "complete" far from the target is no landing either when the mount has left its start.
TEST_CASE("Bisque async slew - a complete read halfway to a far target is not a landing (#2719)",
          "[bisque][telescope][hold-window][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake reports every slew complete at once
    poll_now(*rig.driver);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(8.5, 20.0));
    rig.mount.ra_hours = 7.0;
    for (int i = 0; i < 3; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(rig.mount.slew_complete_queries.load() >= 1);
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
    rig.mount.ra_hours = 8.5;  // the mount arrives on its target
    rig.mount.dec_degrees = 20.0;
    for (int i = 0; i < 2; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2719: nobody has recorded what IsSlewComplete reads right after an asynchronous SlewToRaDec. A "complete" while
// the mount has not left its start position, far from its target, may come before the motion: it is not a landing,
// so a good slew is not failed as a far miss at its start position.
TEST_CASE("Bisque async slew - a complete read before the mount leaves its start position is not a landing",
          "[bisque][telescope][hold-window][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg and reports every slew complete at once
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    for (int i = 0; i < 3; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(rig.mount.slew_complete_queries.load() >= 1);
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
    rig.mount.ra_hours = 6.0;  // the mount arrives on its target
    rig.mount.dec_degrees = 25.0;
    for (int i = 0; i < 2; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2719 review: the served frame at a retarget can be a sample taken while the earlier slew moved. A "complete"
// for the retarget, read where the earlier slew came to rest far from the new target, is not a landing either.
TEST_CASE("Bisque async slew - a retarget's complete read where the earlier slew stopped is not a landing",
          "[bisque][telescope][hold-window][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake starts at RA 5.5 h, Dec 20 deg
    rig.mount.slew_polls_needed = 1000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    rig.mount.ra_hours = 5.75;  // the last tick samples the earlier slew mid-flight
    rig.mount.dec_degrees = 22.5;
    rig.clock.advance(std::chrono::seconds(1));
    poll_now(*rig.driver);
    rig.mount.ra_hours = 6.0;  // the earlier slew comes to rest before the next tick
    rig.mount.dec_degrees = 25.0;
    rig.mount.slew_polls_needed = 0;  // every IsSlewComplete reads complete from now on
    rig.clock.advance(std::chrono::milliseconds(500));
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(4.0, 10.0));
    for (int i = 0; i < 3; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
    rig.mount.ra_hours = 4.0;  // the mount arrives on the retarget
    rig.mount.dec_degrees = 10.0;
    for (int i = 0; i < 2; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2719 review: a short slew (a 4 arcmin centering re-slew) whose "complete" reads with the mount still at its
// start is not a landing until the slew is 8 s old.
TEST_CASE("Bisque async slew - a short slew's complete read at its start position is not a landing",
          "[bisque][telescope][hold-window][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg and reports every slew complete at once
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0 + 4.0 / 60.0));
    for (int i = 0; i < 3; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
    rig.mount.dec_degrees = 20.0 + 4.0 / 60.0;  // the mount arrives on its target
    for (int i = 0; i < 2; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

// #2719 review: the retarget guard lands the earlier slew without publishing where it came to rest, so the served
// frame is a mid-flight sample: a short retarget's start is unknown, and its early "complete" is not a landing.
TEST_CASE("Bisque async slew - a short retarget after the guard lands the earlier slew is not landed early",
          "[bisque][telescope][hold-window][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake starts at RA 5.5 h, Dec 20 deg
    rig.mount.slew_polls_needed = 1000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    rig.mount.ra_hours = 5.75;  // the last tick samples the earlier slew mid-flight, past its 8 s grace
    rig.mount.dec_degrees = 22.5;
    rig.clock.advance(std::chrono::seconds(9));
    poll_now(*rig.driver);
    rig.mount.ra_hours = 6.0;  // the earlier slew comes to rest before the next tick
    rig.mount.dec_degrees = 25.0;
    rig.mount.slew_polls_needed = 0;
    rig.clock.advance(std::chrono::milliseconds(500));
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0 + 4.0 / 60.0));
    for (int i = 0; i < 3; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
}

TEST_CASE("Bisque sync slew - a complete read before the mount leaves its start position is not a landing",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg and reports every slew complete at once
    auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(6.0, 25.0); });
    for (int i = 0; i < 3; ++i) {
        REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
        rig.clock.advance(std::chrono::seconds(1));
        rig.clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    CHECK_FALSE(ready(slewed));
    rig.mount.ra_hours = 6.0;  // the mount arrives on its target
    rig.mount.dec_degrees = 25.0;
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    CHECK_NOTHROW(slewed.get());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque SyncToCoordinates - a sync more than 5 degrees from the mount's position is InvalidValue",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg
    require_alpaca_error([&] { rig.driver->sync_to_coordinates(5.5, 26.0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(rig.mount.dec_degrees.load() == 20.0);  // no Sync() reached TheSkyX
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(5.5, 24.9));
    CHECK(rig.mount.dec_degrees.load() == 24.9);
}

// #2642: a configured sync bound refuses a Sync just past it and takes one just inside it.
TEST_CASE("Bisque SyncToCoordinates - a configured 2 degree bound refuses 2.1 degrees and takes 1.9",
          "[bisque][telescope][goto-safety][taskclock][motion-limits]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg
    rig.driver->set_max_sync_offset_degrees(2.0);
    require_alpaca_error([&] { rig.driver->sync_to_coordinates(5.5, 22.1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(rig.mount.dec_degrees.load() == 20.0);
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(5.5, 21.9));
    CHECK(rig.mount.dec_degrees.load() == 21.9);
}

TEST_CASE("Bisque protocol wrapper - a refusal is told by its type, not by its message text",
          "[bisque][telescope][goto-safety][unit]") {
    const alpacacore::AlpacaException look_alike("TheSkyX command failed: Timeout reading response from TheSkyX");
    CHECK_FALSE(alpacacore::vendor::bisque::is_theskyx_refusal(look_alike));
}

TEST_CASE("Bisque sync slew - a MoveAxis cap stop during the slew does not fail the slew",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    rig.move(0, kJogRate);
    advance_until(rig.clock, [&] { return rig.virtual_elapsed() >= std::chrono::seconds(61); }, 70);
    rig.advance_caps(std::chrono::seconds(0));
    // The slew still runs, so IsSlewComplete never reads complete and the cap stop cannot verify (fail closed): the
    // 3 stops of the guard, and a kept failure naming the axis. The slew itself is not failed by it.
    CHECK(rig.mount.move_stops.load() == 3);
    CHECK(contains(slewing_failure(*rig.driver), "MoveAxis on axis 0"));
    rig.mount.slew_polls_needed = 0;
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    CHECK_NOTHROW(slewed.get());
}

TEST_CASE("Bisque park - a Park whose poll outlives an AbortSlew sends no Abort()",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;  // the fake keeps parking after the Abort()
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.park_polls.load() >= 1; }, 5));
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    REQUIRE(rig.mount.abort_commands.load() == 1);
    CHECK(advance_until(rig.clock, [&] { return ready(parked); }));
    CHECK_NOTHROW(
        parked.get());  // the AbortSlew retired this Park: it returns quietly at its next poll boundary (#2062)
    CHECK(rig.mount.abort_commands.load() == 1);  // the AbortSlew owns the mount: no second stop
    CHECK(slewing_failure(*rig.driver).empty());
}

TEST_CASE("Bisque park - a park stop whose session ended meanwhile writes nothing into the new session",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.mount.ignore_aborts = 1000;  // the stop fails, so the old session would store a failure and a retry
    {
        ReconnectDuringStop reconnect(rig);
        const auto starts = rig.clock.task_start_count();
        REQUIRE_NOTHROW(rig.driver->park());
        rig.wait_for_bodies(starts);
        rig.clock.advance(alpacacore::util::park_time_budget());
        reconnect.wait_for_reconnect();
    }
    CHECK(slewing_failure(*rig.driver).empty());
    rig.mount.ignore_aborts = 0;
    rig.mount.abort_ends_park = true;
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));  // the reconnect's own stop (#4012)
}

TEST_CASE("Bisque sync slew - a slew whose stop failed is not landing-checked when it ends",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake stays at RA 5.5 h, Dec 20 deg
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 3;  // the timeout's three Abort() rounds are all ignored
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(6.0, 21.0); });
    CHECK(advance_until(rig.clock, [&] { return ready(slewed); }));
    require_alpaca_error([&] { slewed.get(); }, alpacacore::AlpacaError::DriverException);
    rig.settle_slew_stop();     // #2699: the stop runs on its own slot
    rig.mount.slewing = false;  // the mount ends the slew where the failed stop left it, 1 deg from its target
    rig.clock.advance(std::chrono::seconds(1));
    poll_now(*rig.driver);
    rig.clock.advance(std::chrono::seconds(1));
    poll_now(*rig.driver);
    const auto failure = slewing_failure(*rig.driver);
    CHECK(contains(failure, "Slew timed out after 120 seconds"));
    CHECK_FALSE(contains(failure, "came to rest"));
    CHECK(rig.mount.abort_commands.load() == 3);  // the retry is 10 s away: no stop yet
}

// TheSkyX runs its own Find Home. A Paramount's is a homing-sensor search, but the driver cannot tell which mount
// TheSkyX drives, so it reports false.
TEST_CASE("Bisque Telescope Driver - findhomeissensorsearch is false", "[bisque][telescope][unit][findhome-sensor]") {
    ConnectedFakeBisque rig;
    auto& driver = rig.driver;
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "findhomeissensorsearch") != actions.end());
    CHECK(driver->can_action("findhomeissensorsearch"));
    CHECK(driver->action("findhomeissensorsearch", "") ==
          "{\"sensor_search\":false,\"method\":\"external_find_home\",\"model\":\"\"}");
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("findhomeissensorsearch"));
    require_alpaca_error([&] { (void)driver->action("findhomeissensorsearch", ""); },
                         alpacacore::AlpacaError::NotConnected);
}

// open-astro#2062: AbortSlew, Unpark and a disconnect retire a running Park poll. When the mount reports parked
// after the cancel, the retired poll must not set AtPark: a client that cancelled the park would see a parked mount
// that refuses slews.
namespace {

// Starts a Park held at not-parked and waits for its first IsParked poll. `cancel` retires it; then the fake is let
// report parked and the clock is stepped until the old Park returns.
void park_cancel_then_mount_parks(ClockedBisque& rig, const std::function<void()>& cancel) {
    rig.mount.park_polls_needed = 100000;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    const struct FinishPark {
        ClockedBisque& rig;
        std::future<void>& parked;
        ~FinishPark() {
            rig.mount.park_polls_needed = 0;
            advance_until(rig.clock, [&] { return !parked.valid() || ready(parked); });
        }
    } finish_park{rig, parked};
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.park_polls.load() >= 1; }, 5));

    cancel();
    rig.mount.park_polls_needed = 0;  // the next IsParked the old poll sends reports parked
    REQUIRE(advance_until(rig.clock, [&] { return ready(parked); }));
    REQUIRE_NOTHROW(parked.get());  // a retired Park returns quietly
    for (int second = 0; second < 3; ++second) {  // Park returned at once (#2809): its body polls here, if it still can
        rig.clock.advance(std::chrono::seconds(1));
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
}

}  // namespace

TEST_CASE("Bisque park - a park poll retired by AbortSlew never sets AtPark (#2062)",
          "[bisque][telescope][taskclock][park-race]") {
    ClockedBisque rig;
    park_cancel_then_mount_parks(rig, [&] { REQUIRE_NOTHROW(rig.driver->abort_slew()); });
    CHECK_FALSE(rig.driver->get_at_park());
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(rig.mount.slew_commands.load() == 1);
}

TEST_CASE("Bisque park - a park poll retired by Unpark never sets AtPark (#2062)",
          "[bisque][telescope][taskclock][park-race]") {
    ClockedBisque rig;
    park_cancel_then_mount_parks(rig, [&] { REQUIRE_NOTHROW(rig.driver->unpark()); });
    CHECK_FALSE(rig.driver->get_at_park());
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(rig.mount.slew_commands.load() == 1);
}

TEST_CASE("Bisque park - a park poll from before a reconnect never sets AtPark in the new session (#2062)",
          "[bisque][telescope][taskclock][park-race]") {
    ClockedBisque rig;
    park_cancel_then_mount_parks(rig, [&] {
        REQUIRE_NOTHROW(rig.driver->set_connected(false));
        REQUIRE_NOTHROW(rig.driver->set_connected(true));  // the fake still reports not parked
        pause_poll(*rig.driver);
    });
    REQUIRE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK(poll_now(*rig.driver));  // the new session's poller still runs
}

// open-astro#2062: a lost link's Disconnect and the relink of a lost link retire a running Park too. A retired Park
// leaves parking_ alone, so those paths clear it themselves, or the next session refused every slew as parked.
TEST_CASE("Bisque park - a park poll retired with a lost link leaves the next session free to slew (#2062)",
          "[bisque][telescope][taskclock][park-race]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    const struct FinishPark {
        ClockedBisque& rig;
        std::future<void>& parked;
        ~FinishPark() {
            rig.mount.mute = false;
            rig.mount.park_polls_needed = 0;
            advance_until(rig.clock, [&] { return !parked.valid() || ready(parked); });
        }
    } finish_park{rig, parked};
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.park_polls.load() >= 1; }, 5));

    // Lose the link while the Park sleeps between polls: three failed status ticks latch the fault, and a tick past
    // the staleness bound declares the loss. The step wakes the Park once; it polls (mute) and sleeps again.
    rig.mount.mute = true;
    for (int i = 0; i < 3; ++i) CHECK(poll_now(*rig.driver));
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK_FALSE(poll_now(*rig.driver));
    REQUIRE_FALSE(rig.driver->get_connected());

    SECTION("Disconnect, then Connect") {
        REQUIRE_NOTHROW(rig.driver->set_connected(false));
        rig.mount.mute = false;
        REQUIRE_NOTHROW(rig.driver->set_connected(true));
    }
    SECTION("Connect relinks") {
        rig.mount.mute = false;
        REQUIRE_NOTHROW(rig.driver->set_connected(true));
    }
    pause_poll(*rig.driver);
    REQUIRE(rig.driver->get_connected());
    rig.mount.park_polls_needed = 0;  // the old poll's next IsParked would report parked
    REQUIRE(advance_until(rig.clock, [&] { return ready(parked); }));
    REQUIRE_NOTHROW(parked.get());  // a retired Park returns quietly

    CHECK_FALSE(rig.driver->get_at_park());
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(rig.mount.slew_commands.load() == 1);
}

// The final IsParked answers parked, but an AbortSlew retired the Park while that reply was on the wire: the write
// after the loop is gated on the epoch too, not only the poll boundaries.
TEST_CASE("Bisque park - AbortSlew during the last IsParked exchange leaves AtPark false (#2062)",
          "[bisque][telescope][taskclock][park-race]") {
    // Not ClockedBisque: its 300 ms response timeout would end the held IsParked read before AbortSlew lands.
    struct SlowReplyRig {
        alpacacore::test::FakeBisqueMount mount;
        alpacacore::test::FakeTaskClock clock;
        alpacacore::test::FakeMountServer server{mount.responder()};
        std::unique_ptr<alpacacore::TelescopeDriver> driver;
        SlowReplyRig() {
            REQUIRE(server.ok());
            auto info = loopback(server.port());
            info.response_timeout_ms = 3000;
            driver = alpacacore::vendor::bisque::create_bisque_telescope(0, info, clock);
            REQUIRE_NOTHROW(driver->set_connected(true));
            pause_poll(*driver);
        }
        ~SlowReplyRig() { driver->set_connected(false); }
    } rig;
    rig.mount.park_polls_needed = 0;  // the first IsParked reports parked
    rig.mount.is_parked_ms = 1000;    // and is held on the wire for one real second
    const int before = rig.mount.transactions.load();
    auto parked = std::async(std::launch::async, [&] { rig.driver->park(); });
    // Park is one transaction; the next one is the IsParked the fake holds (real time: no clock wait yet).
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (rig.mount.transactions.load() < before + 2 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    REQUIRE(rig.mount.transactions.load() >= before + 2);
    // AbortSlew retires the Park under mutex_ at once, then waits for the wire behind the held IsParked.
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    REQUIRE(parked.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    REQUIRE_NOTHROW(parked.get());
    CHECK(rig.mount.parked.load());  // the mount did report parked
    CHECK_FALSE(rig.driver->get_at_park());
}

// ── #2263: the motion owner policy, mapped onto TheSkyX ─────────────────────────────────────────────────────────
// Bisque runs no slew, park or home body of its own: TheSkyX does, behind one script socket that serialises every
// exchange. The cases pin what the policy table means here.

TEST_CASE("Bisque motion owner - PulseGuide during a slew, a Park or a FindHome is refused and sends nothing (#2263)",
          "[bisque][telescope][motion-owner]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    ClockedBisque rig;
    const int leg = GENERATE(0, 1, 2, 3);  // async slew, sync slew, Park, FindHome
    CAPTURE(leg);
    std::future<void> motion;
    if (leg == 0) {
        rig.mount.slew_polls_needed = 100000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    } else if (leg == 1) {
        rig.mount.slew_polls_needed = 100000;
        motion = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
        REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the wait loop sleeps between its polls
    } else if (leg == 2) {
        rig.mount.park_polls_needed = 100000;
        motion = async_on_clock(rig.clock, [&] { rig.driver->park(); });
        REQUIRE(advance_until(rig.clock, [&] { return rig.mount.park_polls.load() >= 1; }, 5));
    } else {
        rig.mount.find_home_ms = 1000000;  // homing until the case ends it
        motion = std::async(std::launch::async, [&] { rig.driver->find_home(); });
        REQUIRE(wait_real([&] { return rig.mount.find_home_commands.load() == 1; }));
    }
    // A failing check must not leave the motion running: its future would wait for it.
    const struct EndMotion {
        ClockedBisque& rig;
        std::future<void>& motion;
        ~EndMotion() {
            rig.mount.slew_polls_needed = 0;
            rig.mount.park_polls_needed = 0;
            if (motion.valid()) {
                advance_until(rig.clock, [&] { return ready(motion); });
                motion.wait();
            }
        }
    } end_motion{rig, motion};

    // A Park keeps its earlier refusal and its text; a slew or a home is InvalidOperation.
    require_alpaca_error([&] { rig.driver->pulse_guide(2, 100); },
                         leg == 2 ? AlpacaError::InvalidWhileParked : AlpacaError::InvalidOperation);
    if (leg != 2) {
        CHECK_THROWS_WITH(rig.driver->pulse_guide(0, 100),
                          "PulseGuide is not allowed while a slew, park or home is running");
    }
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    if (leg == 3) {
        rig.mount.find_home_ms = 0;
        REQUIRE_NOTHROW(motion.get());  // FindHome returned at once (#2809); its body polls on the task clock
        REQUIRE(advance_until(rig.clock, [&] { return rig.driver->get_at_home(); }));
    } else {
        rig.mount.abort_ends_park = true;
        rig.abort();
        require_alpaca_error([&] { rig.driver->pulse_guide(2, 100); }, AlpacaError::InvalidOperation);
        CHECK_THROWS_WITH(rig.driver->pulse_guide(0, 100),
                          "PulseGuide is not allowed until the stop check has verified the stop");
        rig.advance_caps(std::chrono::seconds(0));  // #2966: PulseGuide waits for the AbortSlew stop check to end
    }
    CHECK(rig.mount.guide_commands.load() == 0);
    // The refusal ends with the motion: AbortSlew ends the slew or the Park (once its stop check verified it), and
    // FindHome has returned.
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 100));
    CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    CHECK(rig.mount.guide_commands.load() == 1);
}

// The refusal reads the driver's own Slewing and home state, so every way a slew or a home ends lets a PulseGuide
// through again: TheSkyX refusing the SlewToRaDec, a landing seen by the SlewToCoordinates wait or by the status
// poll, and a FindHome that throws.
TEST_CASE("Bisque motion owner - a refused slew, a landing or a failed FindHome lets PulseGuide through (#2263)",
          "[bisque][telescope][motion-owner]") {
    ClockedBisque rig;
    const int leg = GENERATE(0, 1, 2, 3);  // refused SlewToRaDec, sync landing, polled async landing, failed FindHome
    CAPTURE(leg);
    if (leg == 0) {
        rig.mount.fail_slew_commands = 1;
        CHECK_THROWS_AS(rig.driver->slew_to_coordinates_async(5.5, 20.0), alpacacore::AlpacaException);
    } else if (leg == 1) {
        slew_to_coordinates_landing(rig, 5.5, 20.0);  // the first IsSlewComplete reports landed
    } else if (leg == 2) {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        rig.clock.advance(std::chrono::seconds(9));  // past the 8 s hold, so the poll asks TheSkyX
        REQUIRE(poll_now(*rig.driver));              // IsSlewComplete reads true: the landing gate takes its first read
        rig.clock.advance(std::chrono::seconds(1));
        REQUIRE(poll_now(*rig.driver));  // the second read agrees: the mount is still, so the slew has landed
    } else {
        rig.mount.fail_find_home = 1;
        REQUIRE_NOTHROW(rig.driver->find_home());  // returns at once; the body keeps TheSkyX's refusal (#2809)
        REQUIRE(wait_real([&] { return motion_failed(*rig.driver); }));
    }
    if (leg != 3) CHECK_FALSE(rig.driver->get_slewing());  // a failed FindHome's kept error raises there instead
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 100));
    CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    CHECK(rig.mount.guide_commands.load() == 1);
}

// A MoveAxis or a Park claims an axis FindHome owns, and an AbortSlew or a MoveAxis stop cancels it, while TheSkyX
// still homes. The home's poll sees the claim or the stop and returns without reporting the home, so AtHome stays
// false, as a Park retired the same way never sets AtPark (#2062).
TEST_CASE("Bisque motion owner - a MoveAxis, a Park or an AbortSlew during FindHome leaves AtHome false (#2263)",
          "[bisque][telescope][motion-owner]") {
    ClockedBisque rig;
    const int leg = GENERATE(0, 1, 2, 3);  // MoveAxis, Park, AbortSlew, MoveAxis stop
    CAPTURE(leg);
    rig.mount.find_home_ms = 1000000;  // the home ends when the second command claims the axes
    auto homed = std::async(std::launch::async, [&] { rig.driver->find_home(); });
    REQUIRE(wait_real([&] { return rig.mount.find_home_commands.load() == 1; }));
    auto second = std::async(std::launch::async, [&] {
        if (leg == 0) {
            rig.driver->move_axis(0, kJogRate);
        } else if (leg == 1) {
            rig.driver->park();
        } else if (leg == 2) {
            rig.driver->abort_slew();
        } else {
            rig.driver->move_axis(0, 0.0);
        }
    });
    // Each command claims or cancels under the driver lock before its first wire command, and FindHome's poll waits on
    // the task clock, so that command reaching the fake means the claim landed. The clock moves only after it: a
    // loaded host can no longer let FindHome reach its 60 s timeout first (#2607).
    const std::atomic<int>& second_sent = leg == 0   ? rig.mount.move_starts
                                          : leg == 1 ? rig.mount.park_commands
                                          : leg == 2 ? rig.mount.abort_commands
                                                     : rig.mount.move_stops;
    REQUIRE(wait_real([&] { return second_sent.load() >= 1; }, std::chrono::seconds(30)));
    REQUIRE(advance_until(rig.clock, [&] { return ready(homed); }));  // FindHome polls on the task clock
    CHECK_NOTHROW(homed.get());
    CHECK(advance_until(rig.clock, [&] { return ready(second); }));
    CHECK_NOTHROW(second.get());
    CHECK_FALSE(rig.driver->get_at_home());
    // An AbortSlew or a MoveAxis stop retired the home: Slewing no longer reads it (#2809 review).
    // The AbortSlew's stop check (#3921) may start late on a busy host, so the clock steps until it has verified.
    if (leg == 2) {
        CHECK(
            advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 400, std::chrono::milliseconds(250)));
    }
    if (leg >= 2) CHECK_FALSE(rig.driver->get_slewing());
    if (leg == 3) {  // the MoveAxis stop retired the home, so a pulse is accepted again (#2809 review)
        REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 100));
        CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    }
    if (leg == 0) REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
}

// #2809 review: an AbortSlew that lands after FindHome's state write but before its body runs keeps the FindHome off
// the wire; the body checks its claim under the initiator lock before the send.
// Falsified by: bisque_telescope_driver.cpp run_home_poll() sending FindHome() before the claim check.
TEST_CASE("Bisque FindHome - a FindHome an AbortSlew retired before its body ran sends no FindHome (#2809)",
          "[bisque][telescope][findhome][motion-owner]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set([&] { rig.driver->abort_slew(); });
    REQUIRE_NOTHROW(rig.driver->find_home());
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set(nullptr);
    REQUIRE(wait_real([&] { return rig.mount.abort_commands.load() >= 1; }));
    std::this_thread::sleep_for(std::chrono::milliseconds(500));  // the body runs and returns at its claim check
    CHECK(rig.mount.find_home_commands.load() == 0);
    rig.settle_slew_stop();  // the AbortSlew's stop check (#3921)
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
}

// An AbortSlew that lands after Park's command and before its poll body runs ends the body: it asks TheSkyX nothing.
// Falsified by: bisque_telescope_driver.cpp run_park_poll delete the "if (retired()) return;" at the top of its loop
// (the retired body still sends an IsParked).
TEST_CASE("Bisque Park - an AbortSlew before the park poll runs leaves it no IsParked to send",
          "[bisque][telescope][park][motion-owner]") {
    ClockedBisque rig;
    rig.mount.abort_ends_park = true;
    int polls = -1;
    const auto is_parked_queries = [&] {
        const auto ledger = rig.mount.ledger();
        return static_cast<int>(std::count(ledger.begin(), ledger.end(), "IsParked"));
    };
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set([&] {
        rig.driver->abort_slew();
        polls = is_parked_queries();
    });
    REQUIRE_NOTHROW(rig.driver->park());
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set(nullptr);
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(is_parked_queries() == polls);
    rig.settle_slew_stop();  // the AbortSlew's stop check (#3921)
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
}

// A DirectGuide is one synchronous MoveTelescope on the only socket, so nothing can end it early: a MoveAxis on
// either axis waits for its reply and the pulse ends there on its own, IsPulseGuiding true until then and no error
// after. The table's "a MoveAxis on the pulse's axis supersedes it" has nothing to stop on Bisque.
TEST_CASE("Bisque motion owner - a MoveAxis on either axis lets a pulse on either axis end on its own (#2263)",
          "[bisque][telescope][motion-owner]") {
    ClockedBisque rig;
    const int direction = GENERATE(0, 2);  // North (Dec), East (RA)
    const int axis = GENERATE(0, 1);
    CAPTURE(direction, axis);
    rig.mount.guide_ms = 2000;  // margin over the 150 ms real-time sleep below on a loaded runner
    REQUIRE_NOTHROW(rig.driver->pulse_guide(direction, 2500));
    REQUIRE(wait_real([&] { return rig.mount.guide_commands.load() == 1; }));
    auto moved = std::async(std::launch::async, [&] { rig.driver->move_axis(axis, kJogRate); });
    // Real time: the MoveAxis passes its gate and waits on the wrapper's lock behind the DirectGuide reply, and
    // nothing observable marks that wait.
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    CHECK(rig.driver->get_is_pulse_guiding());
    REQUIRE(moved.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    REQUIRE_NOTHROW(moved.get());
    CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    CHECK(rig.driver->get_slewing());
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 0.0));
    CHECK(rig.mount.guide_commands.load() == 1);
}

// #2503: a PulseGuide on the axis a non-zero MoveAxis drives is refused with InvalidOperation, so no DirectGuide goes
// into the jog and the jog keeps running (the #2467 decision, as ZWO since #2506). A pulse's axis is its direction's:
// North and South move Dec (axis 1), East and West move RA (axis 0), as MoveAxis maps its axes to directions. A pulse
// on the other axis is accepted while this jog runs.
TEST_CASE("Bisque motion owner - PulseGuide on the axis a MoveAxis is driving is refused and sends nothing (#2503)",
          "[bisque][telescope][motion-owner][goto-safety]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    ClockedBisque rig;
    const int axis = GENERATE(0, 1);
    const double rate = GENERATE(kJogRate, -kJogRate);
    CAPTURE(axis, rate);
    const int own = axis == 0 ? 2 : 0;    // East (and West, 3) on RA; North (and South, 1) on Dec
    const int other = axis == 0 ? 0 : 2;  // North on Dec; East on RA
    // Its cap body is on the clock before the stop below: one that came later would pass for the stop's check there.
    rig.move(axis, rate);
    REQUIRE(rig.mount.move_starts.load() == 1);
    for (const int direction : {own, own + 1}) {
        CAPTURE(direction);
        std::string message;
        CHECK(error_code_of([&] { rig.driver->pulse_guide(direction, 100); }, &message) ==
              AlpacaError::InvalidOperation);
        CHECK(message == "PulseGuide is not allowed on an axis MoveAxis is moving");
        CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    }
    CHECK(rig.mount.guide_commands.load() == 0);
    CHECK(rig.mount.move_stops.load() == 0);  // the jog still runs
    CHECK(rig.driver->get_slewing());

    // The other axis's pulse goes out and leaves the jog running.
    REQUIRE_NOTHROW(rig.driver->pulse_guide(other, 100));
    CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    CHECK(rig.mount.guide_commands.load() == 1);
    CHECK(rig.mount.move_stops.load() == 0);
    CHECK(rig.driver->get_slewing());

    // A verified stop on the jogging axis ends the refusal (#3701).
    rig.stop(axis);
    rig.advance_caps(std::chrono::seconds(0));
    REQUIRE_NOTHROW(rig.driver->pulse_guide(own, 100));
    CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    CHECK(rig.mount.guide_commands.load() == 2);
}

// The server holds the reply until PulseGuide returns. A refused start also catches premature confirmation.
TEST_CASE("Bisque motion owner - a pending MoveAxis blocks a pulse until TheSkyX refuses the start",
          "[bisque][telescope][motion-owner][3632]") {
    const int axis = GENERATE(0, 1);
    const int direction = axis == 0 ? 2 : 0;
    std::atomic<int> code{-1};
    ClockedBisque rig(false);
    rig.mount.on_move_start = [&] {
        code = alpacacore::test::worker_code_of([&] { rig.driver->pulse_guide(direction, 100); });
    };
    rig.set_edit([](const std::string& command, const std::string& reply) {
        return command.find("DoCommand(9,") != std::string::npos ? "|No error. Error = 1.start refused#" : reply;
    });
    rig.connect();
    REQUIRE_THROWS_AS(rig.driver->move_axis(axis, kJogRate), alpacacore::AlpacaException);
    CHECK(code.load() == alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.guide_commands.load() == 0);
    REQUIRE_NOTHROW(rig.driver->pulse_guide(direction, 100));
    CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(4)) == 0);
    CHECK(rig.mount.guide_commands.load() == 1);
}

// ── Issue #2819: the read-only motionsafety Action ───────────────────────────────────────────────────────────
//
// Ara and the guider run automated polar alignment only on a driver that lists motionsafety. The reply comes from
// state the driver already holds, so the mount sees nothing: its command ledger is the same before and after.
TEST_CASE("Bisque motionsafety reports its v1 payload and sends nothing", "[bisque][telescope][unit][goto-safety]") {
    std::atomic<int> requests{0};
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeMountServer server{[&requests](const std::string& chunk) {
        requests.fetch_add(1);
        return std::string(chunk.find("try {") != std::string::npos ? "|No error. Error = 0.OK#" : "1#");
    }};
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::bisque::create_bisque_telescope(0, loopback(server.port()), clock);
    REQUIRE_NOTHROW(driver->set_connected(true));
    pause_poll(*driver);
    REQUIRE(driver->get_connected());
    // The paused poll sends nothing: only the case talks to TheSkyX.
    const auto actions = driver->get_supported_actions();
    CHECK(std::find(actions.begin(), actions.end(), "motionsafety") != actions.end());
    CHECK(driver->can_action("MotionSafety"));  // action names are case-insensitive
    const auto sent = requests.load();
    const std::string expected =
        "{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":true,\"pier_side_source\":\"ha_model\","
        "\"driver_limits\":false}";
    CHECK(driver->action("motionsafety", "") == expected);
    CHECK(driver->action("MotionSafety", "") == expected);
    CHECK(requests.load() == sent);
    driver->set_connected(false);
    CHECK_FALSE(driver->can_action("motionsafety"));
    alpacacore::test::require_alpaca_error([&] { (void)driver->action("motionsafety", ""); },
                                           alpacacore::AlpacaError::NotConnected);
}

// ── #2880: the remaining driver outcomes, through the stateful fake ─────────────────────────────────────────────

namespace {

bool has_text(const std::string& text, const char* part) { return text.find(part) != std::string::npos; }

// The (RA, Dec) arc seconds of a DirectGuide MoveTelescope command.
std::pair<double, double> guide_arcsec(const std::string& command) {
    double ra = 0.0;
    double dec = 0.0;
    const auto at = command.find("MoveTelescope(");
    REQUIRE(at != std::string::npos);
    REQUIRE(std::sscanf(command.c_str() + at, "MoveTelescope(%lf, %lf", &ra, &dec) == 2);
    return {ra, dec};
}

}  // namespace

TEST_CASE("Bisque CanSetPierSide reads false while connected", "[bisque][telescope][capabilities]") {
    ClockedBisque rig;
    CHECK_FALSE(rig.driver->get_can_set_pier_side());
}

TEST_CASE("Bisque CanMoveAxis answers the two mount axes and refuses an axis outside 0 to 2",
          "[bisque][telescope][capabilities]") {
    ClockedBisque rig;
    CHECK(rig.driver->get_can_move_axis(0));
    CHECK(rig.driver->get_can_move_axis(1));
    CHECK_FALSE(rig.driver->get_can_move_axis(2));
    require_alpaca_error([&] { (void)rig.driver->get_can_move_axis(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)rig.driver->get_can_move_axis(3); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("Bisque Tracking refuses a frame whose IsTracking read failed until a poll answers",
          "[bisque][telescope][tracking]") {
    ClockedBisque rig(false);
    rig.mount.fail_tracking_reads = 1;  // the connect's seed sample
    rig.connect();
    CHECK_THROWS_WITH(rig.driver->get_tracking(),
                      Catch::Matchers::ContainsSubstring("tracking state is not available"));
    require_alpaca_error([&] { (void)rig.driver->get_tracking(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(poll_now(*rig.driver));
    CHECK(rig.driver->get_tracking());
}

TEST_CASE("Bisque SideOfPier refuses a frame whose pier read failed until a poll answers",
          "[bisque][telescope][sideofpier]") {
    ClockedBisque rig(false);
    std::atomic<bool> fail_pier{true};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "Pier Side") && fail_pier.exchange(false)) return std::string("|No error. Error = 1.x#");
        return reply;
    });
    rig.connect();
    CHECK_THROWS_WITH(rig.driver->get_side_of_pier(), Catch::Matchers::ContainsSubstring("pier side is not available"));
    require_alpaca_error([&] { (void)rig.driver->get_side_of_pier(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(poll_now(*rig.driver));
    CHECK(rig.driver->get_side_of_pier() == 0);
}

TEST_CASE("Bisque SlewToTarget slews to the stored target and returns once it landed", "[bisque][telescope][slew]") {
    ClockedBisque rig;
    rig.mount.land_on_target = true;
    rig.driver->set_target_right_ascension(6.0);
    rig.driver->set_target_declination(21.0);
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_target(); });
    REQUIRE(advance_until(rig.clock, [&] { return ready(slewed); }));
    REQUIRE_NOTHROW(slewed.get());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.mount.slew_commands.load() == 1);
    CHECK(std::fabs(rig.mount.ra_hours.load() - 6.0) < 1e-6);
    CHECK(std::fabs(rig.mount.dec_degrees.load() - 21.0) < 1e-6);
}

TEST_CASE("Bisque SyncToTarget syncs TheSkyX to the stored target", "[bisque][telescope][sync]") {
    ClockedBisque rig;
    rig.driver->set_target_right_ascension(5.6);
    rig.driver->set_target_declination(20.2);
    REQUIRE_NOTHROW(rig.driver->sync_to_target());
    CHECK(std::fabs(rig.mount.ra_hours.load() - 5.6) < 1e-6);
    CHECK(std::fabs(rig.mount.dec_degrees.load() - 20.2) < 1e-6);
    CHECK(std::fabs(rig.driver->get_right_ascension() - 5.6) < 1e-6);
}

TEST_CASE("Bisque Unpark fails when TheSkyX still reports parked after it", "[bisque][telescope][park]") {
    ClockedBisque rig;
    rig.mount.parked = true;
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "sky6RASCOMTele.Unpark()")) rig.mount.parked = true;  // TheSkyX stays parked
        return reply;
    });
    CHECK_THROWS_WITH(rig.driver->unpark(), Catch::Matchers::ContainsSubstring("Failed to unpark mount"));
    CHECK(rig.mount.unpark_commands.load() == 1);
}

// #3907, decision 0016 rule 6: an Unpark whose session ended during its exchange writes nothing and raises that.
TEST_CASE("Bisque Unpark - a disconnect during its exchange raises NotConnected (#3907)",
          "[bisque][telescope][park][taskclock]") {
    std::atomic<bool> armed{false};
    std::atomic<bool> session_ended{false};
    std::promise<void> unparked;
    ClockedBisque rig;
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "sky6RASCOMTele.Unpark()")) armed = true;
        if (has_text(command, "IsParked") && armed.exchange(false)) {
            unparked.set_value();
            session_ended = wait_real([&] { return !rig.driver->get_connected(); });
        }
        return reply;
    });
    auto disconnected = std::async(std::launch::async, [&] {
        static_cast<void>(unparked.get_future().wait_for(std::chrono::seconds(10)));
        rig.driver->set_connected(false);
    });
    require_alpaca_error([&] { rig.driver->unpark(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_NOTHROW(disconnected.get());
    CHECK(session_ended.load());
}

TEST_CASE("Bisque PulseGuide of zero duration sends nothing and is not guiding", "[bisque][telescope][pulseguiding]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 0));
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.guide_commands.load() == 0);
}

TEST_CASE("Bisque PulseGuide South and West move Dec and RA the negative way", "[bisque][telescope][pulseguiding]") {
    ClockedBisque rig;
    std::mutex guides_mutex;
    std::vector<std::string> guides;  // under guides_mutex
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "MoveTelescope(")) {
            std::lock_guard<std::mutex> lock(guides_mutex);
            guides.push_back(command);
        }
        return reply;
    });
    REQUIRE_NOTHROW(rig.driver->pulse_guide(1, 100));  // South
    REQUIRE(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(5)) == 0);
    REQUIRE_NOTHROW(rig.driver->pulse_guide(3, 100));  // West
    REQUIRE(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(5)) == 0);
    std::lock_guard<std::mutex> lock(guides_mutex);
    REQUIRE(guides.size() == 2);
    const auto [south_ra, south_dec] = guide_arcsec(guides[0]);
    CHECK(south_ra == 0.0);
    CHECK(south_dec < 0.0);
    const auto [west_ra, west_dec] = guide_arcsec(guides[1]);
    CHECK(west_ra < 0.0);
    CHECK(west_dec == 0.0);
}

// Mull #2959: a DirectGuide moves only the pulse's axis, by guide rate x duration: (RA, Dec) arc seconds of
// 0.004 deg/s x 2 s = 28.8 on RA and 0.002 deg/s x 2 s = 14.4 on Dec, North and East the positive way.
TEST_CASE("Bisque Telescope Driver - a guide pulse moves its own axis by the guide rate times the duration",
          "[bisque][telescope][unit][pulseguiding]") {
    ClockedBisque rig;
    std::mutex guides_mutex;
    std::vector<std::string> guides;  // under guides_mutex
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "MoveTelescope(")) {
            std::lock_guard<std::mutex> lock(guides_mutex);
            guides.push_back(command);
        }
        return reply;
    });
    REQUIRE_NOTHROW(rig.driver->set_guide_rate({0.004, 0.002}));
    for (int direction = 0; direction < 4; ++direction) {
        REQUIRE_NOTHROW(rig.driver->pulse_guide(direction, 2000));
        REQUIRE(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(5)) == 0);
    }
    std::lock_guard<std::mutex> lock(guides_mutex);
    REQUIRE(guides.size() == 4);
    const std::pair<double, double> expected[4] = {{0.0, 14.4}, {0.0, -14.4}, {28.8, 0.0}, {-28.8, 0.0}};
    for (int direction = 0; direction < 4; ++direction) {
        CAPTURE(direction);
        CHECK(guide_arcsec(guides[direction]) == expected[direction]);
    }
}

// Mull #2959: while connected, an action name the driver does not know is still not supported.
TEST_CASE("Bisque Telescope Driver - CanAction is false for an unknown action while connected",
          "[bisque][telescope][unit]") {
    ClockedBisque rig;
    CHECK_FALSE(rig.driver->can_action("no-such-action"));
}

// Mull #2959: 0 s is a valid slew settle time; only a negative one is InvalidValue.
TEST_CASE("Bisque Telescope Driver - a slew settle time of 0 s is accepted", "[bisque][telescope][unit]") {
    ClockedBisque rig;
    rig.driver->set_slew_settle_time(5);
    REQUIRE_NOTHROW(rig.driver->set_slew_settle_time(0));
    CHECK(rig.driver->get_slew_settle_time() == 0);
}

// Mull #2959: ASCOM SlewToCoordinates sets TargetRightAscension and TargetDeclination, with no target written before.
TEST_CASE("Bisque Telescope Driver - SlewToCoordinates sets the target to the slew coordinates",
          "[bisque][telescope][unit][slew][taskclock]") {
    ClockedBisque rig;
    rig.mount.land_on_target = true;
    slew_to_coordinates_landing(rig, 6.0, 25.0);  // TheSkyX reports it complete at the first poll
    CHECK(rig.driver->get_target_right_ascension() == 6.0);
    CHECK(rig.driver->get_target_declination() == 25.0);
}

// Mull #2959: the same for SlewToCoordinatesAsync, read while the slew runs.
TEST_CASE("Bisque Telescope Driver - SlewToCoordinatesAsync sets the target to the slew coordinates",
          "[bisque][telescope][unit][slew]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    CHECK(rig.driver->get_target_right_ascension() == 6.0);
    CHECK(rig.driver->get_target_declination() == 25.0);
}

// Mull #2959: SlewToTargetAsync slews to the target as written: TheSkyX lands there and the target is unchanged.
TEST_CASE("Bisque Telescope Driver - SlewToTargetAsync slews to the written target",
          "[bisque][telescope][unit][slew]") {
    ClockedBisque rig;
    rig.mount.land_on_target = true;
    rig.driver->set_target_right_ascension(6.0);
    rig.driver->set_target_declination(25.0);
    REQUIRE_NOTHROW(rig.driver->slew_to_target_async());
    REQUIRE(poll_now(*rig.driver));  // TheSkyX reports it complete at the first poll
    CHECK(rig.mount.dec_degrees.load() == 25.0);
    CHECK(rig.driver->get_target_declination() == 25.0);
}

// Mull #2959: SyncToCoordinates sets TargetRightAscension and TargetDeclination, with no target written before.
TEST_CASE("Bisque Telescope Driver - SyncToCoordinates sets the target to the sync coordinates",
          "[bisque][telescope][unit][sync]") {
    ClockedBisque rig;  // the fake reports 5.5 h, 20 deg
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(5.6, 21.0));
    CHECK(rig.driver->get_target_right_ascension() == 5.6);
    CHECK(rig.driver->get_target_declination() == 21.0);
}

// Mull #2959: a MoveAxis stop runs no cap, so the cap start seam is not reached.
TEST_CASE("Bisque Telescope Driver - a MoveAxis stop starts no cap", "[bisque][telescope][unit][moveaxis]") {
    ClockedBisque rig;
    std::atomic<int> cap_starts{0};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).move_axis_cap_before_start.set([&] { ++cap_starts; });
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    CHECK(cap_starts.load() == 0);
    REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
    CHECK(cap_starts.load() == 1);
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    CHECK(cap_starts.load() == 1);
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).move_axis_cap_before_start.set({});
}

// Mull #2959: a MoveAxis stop disarms its axis's cap, so an older MoveAxis whose cap starts after the stop starts no
// cap: nothing reads the mount at the older call's 60 s, and only the client's stop goes out.
TEST_CASE("Bisque Telescope Driver - a MoveAxis stop leaves no cap to an older MoveAxis that starts its cap after it",
          "[bisque][telescope][unit][moveaxis][taskclock]") {
    alpacacore::test::Latch older_held;  // declared first: it outlives the driver the hook below is set on
    ClockedBisque rig;
    std::atomic<int> calls{0};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).move_axis_cap_before_start.set([&] {
        if (calls.fetch_add(1) == 0) older_held.block();
    });
    std::thread older([&] { rig.driver->move_axis(0, kJogRate); });
    REQUIRE(older_held.wait_entered());
    rig.stop(0);
    rig.advance_caps(std::chrono::seconds(0));  // the stop is verified (#3701)
    std::atomic<int> reads{0};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "IsSlewComplete") || has_text(command, "GetRaDec")) ++reads;
        return reply;
    });
    older_held.release();
    older.join();
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).move_axis_cap_before_start.set({});
    rig.advance_caps(std::chrono::seconds(70));
    rig.set_edit(nullptr);
    CHECK(reads.load() == 0);
    CHECK(rig.mount.move_stops.load() == 1);
}

TEST_CASE("Bisque Telescope Driver - MoveAxis on the secondary axis sends North when positive and South when negative",
          "[bisque][telescope][unit][moveaxis]") {
    ClockedBisque rig;
    std::mutex starts_mutex;
    std::vector<std::string> starts;  // the 'direction|index' text of each DoCommand(9)
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        const auto at = command.find("DoCommand(9,'");
        if (at != std::string::npos) {
            const auto begin = at + 13;
            std::lock_guard<std::mutex> lock(starts_mutex);
            starts.push_back(command.substr(begin, command.find('\'', begin) - begin));
        }
        return reply;
    });
    const double sidereal = 15.0411 / 3600.0;
    REQUIRE_NOTHROW(rig.driver->move_axis(1, sidereal));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, -sidereal));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));
    std::lock_guard<std::mutex> lock(starts_mutex);
    CHECK(starts == std::vector<std::string>{"0|0", "1|0"});
}

// Mull #2959: a second AbortSlew while the first one's stop check runs takes the check over, and with it the jog the
// check has not verified stopped: it sends DoCommand(10) again.
TEST_CASE("Bisque Telescope Driver - a second AbortSlew during the first stop check stops the jog the check owes",
          "[bisque][telescope][unit][goto-safety][taskclock]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;  // the slew goes on: the check cannot verify the stop
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.move(axis, kJogRate);
    rig.abort();
    REQUIRE(rig.mount.move_stops.load() == 1);
    REQUIRE_NOTHROW(rig.driver->abort_slew());  // no clock advance: the first check has not read yet
    CHECK(rig.mount.move_stops.load() == 2);
    rig.mount.ignore_aborts = 0;
}

TEST_CASE("Bisque Telescope Driver - AbortSlew drops the error of a failed guide pulse",
          "[bisque][telescope][unit][pulseguiding]") {
    ClockedBisque rig;
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        return has_text(command, "MoveTelescope(") ? std::string("|No error. Error = 1.DirectGuide refused#") : reply;
    });
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    REQUIRE(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(5)) ==
            alpacacore::AlpacaError::DriverException);
    rig.set_edit(nullptr);
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK_NOTHROW(rig.driver->get_is_pulse_guiding());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

// Mull #2959: AbortSlew drops the slew's kept poll error. An AbortSlew TheSkyX refuses puts Slewing back, and once a
// MoveAxis stop clears the refusal, Slewing reads true without the poll error from before the abort.
TEST_CASE("Bisque Telescope Driver - a refused AbortSlew leaves Slewing true without the poll error from before it",
          "[bisque][telescope][unit][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    rig.mount.fail_slew_polls = 1;
    poll_now(*rig.driver);  // the slew keeps "IsSlewComplete unavailable"
    rig.mount.fail_abort = true;
    CHECK_THROWS(rig.driver->abort_slew());
    rig.mount.fail_abort = false;
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));  // clears the AbortSlew failure
    CHECK_NOTHROW(rig.driver->get_slewing());
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
}

// Mull #2959: an AbortSlew of a MoveAxis alone ends the jog's cap: nothing reads the mount at the jog's 60 s, and only
// the AbortSlew's stop goes out.
TEST_CASE("Bisque Telescope Driver - an AbortSlew of a MoveAxis alone ends its cap",
          "[bisque][telescope][unit][moveaxis][taskclock]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.abort();
    rig.advance_caps(std::chrono::seconds(0));  // the stop is verified (#3701)
    REQUIRE(rig.mount.move_stops.load() == 1);
    std::atomic<int> reads{0};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "IsSlewComplete") || has_text(command, "GetRaDec")) ++reads;
        return reply;
    });
    rig.advance_caps(std::chrono::seconds(70));
    rig.set_edit(nullptr);
    CHECK(reads.load() == 0);
    CHECK(rig.mount.move_stops.load() == 1);
}

TEST_CASE("Bisque Telescope Driver - a paused status poll stays paused across a reconnect",
          "[bisque][telescope][unit][taskclock]") {
    ClockedBisque rig;  // the poll is paused
    rig.driver->set_connected(false);
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    const int before = rig.mount.transactions.load();
    for (int tick = 0; tick < 5; ++tick) {
        REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the new poll thread waits its ticks
        rig.clock.advance(std::chrono::seconds(1));
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    CHECK(rig.mount.transactions.load() == before);
}

TEST_CASE("Bisque Telescope Driver - a resumed status poll publishes the mount position again",
          "[bisque][telescope][unit][taskclock]") {
    ClockedBisque rig;  // the poll is paused
    rig.mount.ra_hours = 6.0;
    alpacacore::vendor::bisque::set_status_poll_paused_for_testing(*rig.driver, false);
    CHECK(advance_until(rig.clock, [&] { return std::fabs(rig.driver->get_right_ascension() - 6.0) < 1e-6; }, 10));
}

TEST_CASE("Bisque Telescope Driver - a UTCDate before 1970 is served and advances with the task clock",
          "[bisque][telescope][unit][utcdate][taskclock]") {
    ClockedBisque rig;
    rig.mount.utc_millis = -86400000;  // 1969-12-31 00:00:00 UTC
    REQUIRE(poll_now(*rig.driver));
    const auto remote = std::chrono::system_clock::time_point(std::chrono::milliseconds(-86400000));
    CHECK(rig.driver->get_utc_date() == remote);
    rig.clock.advance(std::chrono::milliseconds(1500));
    CHECK(rig.driver->get_utc_date() == remote + std::chrono::milliseconds(1500));
}

TEST_CASE("Bisque Telescope Driver - an unavailable UTCDate tells the user to enable Use Computer Clock",
          "[bisque][telescope][unit][utcdate]") {
    ClockedBisque rig;
    rig.mount.use_computer_clock = false;
    REQUIRE(poll_now(*rig.driver));
    std::string message;
    CHECK(error_code_of([&] { (void)rig.driver->get_utc_date(); }, &message) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(contains(message, "Use Computer Clock"));
}

TEST_CASE("Bisque Telescope Driver - a UTCDate never read says it has not been established",
          "[bisque][telescope][unit][utcdate]") {
    ClockedBisque rig(false);
    rig.set_edit([](const std::string& command, const std::string& reply) {
        return has_text(command, "GetRaDec") ? std::string("|No error. Error = 1.GetRaDec unavailable#") : reply;
    });
    rig.connect();  // the seed's position read fails, so it reads no time either
    rig.set_edit(nullptr);
    std::string message;
    CHECK(error_code_of([&] { (void)rig.driver->get_utc_date(); }, &message) ==
          alpacacore::AlpacaError::InvalidOperation);
    CHECK(contains(message, "TheSkyX UTCDate has not been established"));
}

// Mull #2959 (#2719): a "complete" read with the mount 360 arcsec from the slew's start and 120 arcsec from its target
// is a landing: the mount left its start, so the read does not predate the motion, and the slew lands without waiting
// for the 8 s grace. Each slew knows its own start, the second one too.
TEST_CASE("Bisque Telescope Driver - a slew that left its start and rests near its target lands before the 8 s grace",
          "[bisque][telescope][unit][slew][goto-safety][taskclock]") {
    ClockedBisque rig;  // the fake starts at RA 5.5 h, Dec 20 deg and reports every slew complete at once
    for (int slew = 0; slew < 2; ++slew) {
        CAPTURE(slew);
        const double start = rig.mount.dec_degrees.load();
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, start + 480.0 / 3600.0));
        rig.mount.dec_degrees = start + 360.0 / 3600.0;  // the mount comes to rest 120 arcsec short of the target
        for (int i = 0; i < 2; ++i) {  // complete off target (the gate's first read), still: landed at 2 s
            rig.clock.advance(std::chrono::seconds(1));
            poll_now(*rig.driver);
        }
        CHECK(slewing_failure(*rig.driver).empty());
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

TEST_CASE("Bisque Telescope Driver - a retarget drops the poll error of the slew it replaces",
          "[bisque][telescope][unit][slew][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    rig.mount.fail_slew_polls = 1;
    poll_now(*rig.driver);  // the slew keeps "IsSlewComplete unavailable"
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(4.0, 10.0));
    rig.clock.advance(std::chrono::seconds(9));  // past the retarget's hold, with no poll since
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
}

TEST_CASE("Bisque Telescope Driver - a refused retarget puts back the poll error with its error code",
          "[bisque][telescope][unit][slew][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    rig.mount.fail_slew_polls = 1;
    poll_now(*rig.driver);  // the slew keeps "IsSlewComplete unavailable"
    rig.mount.fail_slew_commands = 1;
    CHECK_THROWS(rig.driver->slew_to_coordinates_async(4.0, 10.0));
    rig.clock.advance(std::chrono::seconds(9));  // past the first slew's hold, with no poll since
    std::string message;
    CHECK(error_code_of([&] { (void)rig.driver->get_slewing(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "IsSlewComplete unavailable"));
}

// Mull #2959 (#2410): a position read that fails after TheSkyX reports the slew complete feeds the landing gate
// nothing; the gate waits 500 ms and reads again. Three failed reads, then two good ones: 2 s in 500 ms steps.
TEST_CASE("Bisque Telescope Driver - a failed position read after the slew end lands the slew only on good reads",
          "[bisque][telescope][unit][slew][taskclock]") {
    ClockedBisque rig;
    rig.mount.land_on_target = true;
    std::atomic<bool> complete{false};
    std::atomic<int> failed_reads{0};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "IsSlewComplete") && has_text(reply, "Error = 0.1#")) complete = true;
        if (has_text(command, "GetRaDec") && complete.load() && failed_reads.load() < 3) {
            ++failed_reads;
            return std::string("|No error. Error = 1.GetRaDec unavailable#");
        }
        return reply;
    });
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(6.0, 25.0); });
    REQUIRE(advance_until(rig.clock, [&] { return ready(slewed); }, 400, std::chrono::milliseconds(500)));
    REQUIRE_NOTHROW(slewed.get());
    rig.set_edit(nullptr);
    CHECK(failed_reads.load() == 3);
    CHECK(rig.virtual_elapsed() == std::chrono::milliseconds(2000));
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque Telescope Driver - a Sync whose Tracking read fails keeps the last known Tracking",
          "[bisque][telescope][unit][sync]") {
    ClockedBisque rig;  // the seed read Tracking true
    rig.mount.fail_tracking_reads = 1;
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(5.6, 20.1));
    REQUIRE(rig.mount.fail_tracking_reads.load() == 0);  // the Sync's position read used it
    CHECK_NOTHROW(rig.driver->get_tracking());
    CHECK(rig.driver->get_tracking());
}

// Mull #2959: a SlewToCoordinates polls its own slew, so the status poll leaves it alone while it waits; once it
// returned, the poll completes the next slew again.
TEST_CASE("Bisque Telescope Driver - the status poll completes an async slew that follows a SlewToCoordinates",
          "[bisque][telescope][unit][slew][taskclock]") {
    ClockedBisque rig;
    rig.mount.land_on_target = true;
    slew_to_coordinates_landing(rig, 6.0, 25.0);
    REQUIRE_FALSE(rig.driver->get_slewing());
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    for (int i = 0; i < 3; ++i) {  // complete and on target, then still: landed within the 8 s hold
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque Telescope Driver - a slew poll error within the 8 s hold still reads Slewing true",
          "[bisque][telescope][unit][slew][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    rig.mount.fail_slew_polls = 1;
    poll_now(*rig.driver);  // "IsSlewComplete unavailable", inside the hold
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
}

// Mull #2959: SlewToCoordinates fails only on three failed polls in a row; a good poll between them starts the count
// again.
TEST_CASE("Bisque Telescope Driver - a good SlewToCoordinates poll restarts the failed-poll count",
          "[bisque][telescope][unit][slew][taskclock]") {
    ClockedBisque rig;
    std::atomic<int> polls{0};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (!has_text(command, "IsSlewComplete")) return reply;
        const int poll = polls++;
        if (poll == 1) return std::string("|No error. Error = 0.0#");  // answered: not complete yet
        if (poll < 4) return std::string("|No error. Error = 1.IsSlewComplete unavailable#");  // polls 0, 2 and 3
        return reply;
    });
    slew_to_coordinates_landing(rig, 5.5, 20.0);
    rig.set_edit(nullptr);
    CHECK(polls.load() >= 5);
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque Telescope Driver - a SlewToCoordinates whose polls keep failing reports DriverException",
          "[bisque][telescope][unit][slew][taskclock]") {
    ClockedBisque rig;
    rig.mount.fail_slew_polls = 3;
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(6.0, 25.0); });
    REQUIRE(advance_until(rig.clock, [&] { return ready(slewed); }));
    std::string message;
    CHECK(error_code_of([&] { slewed.get(); }, &message) == alpacacore::AlpacaError::DriverException);
    CHECK(contains(message, "failed 3 times in a row"));
}

TEST_CASE("Bisque a position read that fails after a Sync leaves the position and Alt/Az unknown until a poll answers",
          "[bisque][telescope][sync]") {
    ClockedBisque rig;
    std::atomic<bool> synced{false};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "Sync(")) synced = true;
        if (has_text(command, "GetRaDec") && synced.exchange(false)) return std::string("|No error. Error = 1.x#");
        return reply;
    });
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(5.6, 20.2));
    CHECK_THROWS_WITH(rig.driver->get_right_ascension(),
                      Catch::Matchers::ContainsSubstring("mount position is not available"));
    CHECK_THROWS_WITH(rig.driver->get_altitude(), Catch::Matchers::ContainsSubstring("alt/az is not available"));
    require_alpaca_error([&] { (void)rig.driver->get_declination(); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(poll_now(*rig.driver));
    CHECK(std::fabs(rig.driver->get_right_ascension() - 5.6) < 1e-6);
    CHECK(rig.driver->get_altitude() == 45.0);
}

TEST_CASE("Bisque an Alt/Az read that fails leaves Alt/Az unknown and the position served",
          "[bisque][telescope][altaz]") {
    ClockedBisque rig(false);
    std::atomic<bool> fail_altaz{true};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "GetAzAlt") && fail_altaz.exchange(false)) return std::string("|No error. Error = 1.x#");
        return reply;
    });
    rig.connect();
    CHECK_THROWS_WITH(rig.driver->get_azimuth(), Catch::Matchers::ContainsSubstring("alt/az is not available"));
    CHECK(std::fabs(rig.driver->get_right_ascension() - 5.5) < 1e-6);
}

TEST_CASE("Bisque a UTC read that fails with a plain std::exception reports it as DriverException",
          "[bisque][telescope][utcdate]") {
    ClockedBisque rig(false);
    // A byte after the GetRaDec reply is stale input for the next exchange, the UTC read: the wrapper logs that it
    // discarded it, on the connecting thread, and the case's sink throws a plain std::runtime_error from that line.
    std::atomic<bool> stale{true};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "GetRaDec") && stale.exchange(false)) return reply + "x";
        return reply;
    });
    std::atomic<bool> thrown{false};
    {
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel, std::string_view message) {
                if (message.find("stale bytes") != std::string_view::npos && !thrown.exchange(true)) {
                    throw std::runtime_error("plain UTC read failure");
                }
            });
        rig.connect();
    }
    REQUIRE(thrown.load());
    try {
        (void)rig.driver->get_utc_date();
        FAIL("Expected the UTC read failure");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(contains(ex.what(), "plain UTC read failure"));
    }
    CHECK(std::fabs(rig.driver->get_right_ascension() - 5.5) < 1e-6);
}

TEST_CASE("Bisque AbortSlew with nothing moving reports TheSkyX's refused Abort", "[bisque][telescope][abort]") {
    ClockedBisque rig;
    rig.mount.fail_abort = true;
    CHECK_THROWS_WITH(rig.driver->abort_slew(), Catch::Matchers::ContainsSubstring("Abort refused"));
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque status poll resumes its ticks after a test pause", "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    const int before = rig.mount.position_reads.load();
    alpacacore::vendor::bisque::set_status_poll_paused_for_testing(*rig.driver, false);
    CHECK(advance_until(rig.clock, [&] { return rig.mount.position_reads.load() > before; }));
    pause_poll(*rig.driver);
}

namespace {

// A thread factory that refuses, as a host out of threads does.
std::thread refuse_thread(std::function<void()>) {
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
}

std::thread start_thread(std::function<void()> body) { return std::thread(std::move(body)); }

// The text of the motion failure AtPark raises; empty while none is kept.
std::string kept_motion_error(alpacacore::TelescopeDriver& driver) {
    try {
        (void)driver.get_slewing();
        return "";
    } catch (const alpacacore::AlpacaException& ex) {
        return ex.what();
    }
}

// A log sink for the case's lifetime that throws `thrower()` from the wrapper's "stale bytes" warning, on the thread
// whose exchange found them, for the first `times` such lines. A stale byte the fake sends ahead of an exchange is
// what makes the wrapper log that line, so the throw lands inside that exchange.
struct StaleByteThrow {
    std::atomic<int> left;
    std::atomic<int> thrown{0};
    std::function<void()> thrower;
    alpacacore::test::CaseLogSink sink;

    StaleByteThrow(int times, std::function<void()> throw_fn)
        : left(times),
          thrower(std::move(throw_fn)),
          sink(alpacacore::logging::LogLevel::Warn, [this](alpacacore::logging::LogLevel, std::string_view message) {
              if (message.find("stale bytes") != std::string_view::npos && left.fetch_sub(1) > 0) {
                  ++thrown;
                  thrower();
              }
          }) {}
};

}  // namespace

TEST_CASE("Bisque Connect fails and releases TheSkyX when the status poll cannot start",
          "[bisque][telescope][connect]") {
    ClockedBisque rig(false);
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).status_poll_spawn.set(refuse_thread);
    CHECK_THROWS_WITH(rig.driver->set_connected(true), Catch::Matchers::ContainsSubstring("status poll did not start"));
    CHECK_FALSE(rig.driver->get_connected());
    // The wrapper was released, so the next connect is not refused as a second mount.
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).status_poll_spawn.set(start_thread);
    rig.connect();
    CHECK(rig.driver->get_connected());
}

TEST_CASE("Bisque FindHome whose body cannot start leaves no home running", "[bisque][telescope][home]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_spawn.set(refuse_thread);
    CHECK_THROWS_WITH(rig.driver->find_home(),
                      Catch::Matchers::ContainsSubstring("could not start a background thread"));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.mount.find_home_commands.load() == 0);
}

TEST_CASE("Bisque Park whose body cannot start leaves no park running", "[bisque][telescope][park]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_spawn.set(refuse_thread);
    CHECK_THROWS_WITH(rig.driver->park(), Catch::Matchers::ContainsSubstring("could not start a background thread"));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK(rig.mount.park_commands.load() == 1);
}

// #3921: TheSkyX parks and nobody watches it. The motion that this Park replaced kept Slewing true until then.
// Falsified by: bisque_telescope_driver.cpp park(): not keeping the "cannot watch" error (Slewing reads false).
TEST_CASE("Bisque Park - one that replaced a motion and cannot be watched raises from Slewing (#3921)",
          "[bisque][telescope][park][goto-safety][taskclock]") {
    ClockedBisque rig;
    const std::string replaced = GENERATE("slew", "Park", "FindHome");
    CAPTURE(replaced);
    rig.mount.slew_polls_needed = 100000;
    rig.mount.park_polls_needed = 100000;
    rig.mount.find_home_ms = 600000;
    if (replaced == "slew") {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    } else {
        park_or_home(rig, replaced == "Park");
    }
    const int parks = rig.mount.park_commands.load();
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_spawn.set(refuse_thread);
    CHECK_THROWS_WITH(rig.driver->park(), Catch::Matchers::ContainsSubstring("could not start a background thread"));
    CHECK(rig.mount.park_commands.load() == parks + 1);
    CHECK(contains(slewing_failure(*rig.driver), "The driver cannot watch the Park that still runs"));
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque Park that TheSkyX refuses leaves no park running", "[bisque][telescope][park]") {
    ClockedBisque rig;
    rig.set_edit([](const std::string& command, const std::string& reply) {
        return has_text(command, "ParkAndDoNotDisconnect") ? std::string("|No error. Error = 1.Park refused#") : reply;
    });
    CHECK_THROWS_WITH(rig.driver->park(), Catch::Matchers::ContainsSubstring("Park refused"));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
}

TEST_CASE("Bisque PulseGuide whose body cannot start is not left guiding", "[bisque][telescope][pulseguiding]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).pulse_guide_spawn.set(refuse_thread);
    CHECK_THROWS_WITH(rig.driver->pulse_guide(0, 100),
                      Catch::Matchers::ContainsSubstring("could not start a background thread"));
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.guide_commands.load() == 0);
}

TEST_CASE("Bisque destroying a connected driver survives a non-standard throw from its disconnect",
          "[bisque][telescope][lifecycle]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.mount.fail_move_stop = true;
    std::atomic<bool> thrown{false};
    {
        // The refused MoveAxis stop's warning, on the destroying thread, throws an int out of set_connected(false).
        alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel, std::string_view message) {
                if (message.find("Disconnect: stopping MoveAxis failed") != std::string_view::npos &&
                    !thrown.exchange(true)) {
                    throw 7;
                }
            });
        rig.driver.reset();
    }
    CHECK(thrown.load());
    CHECK(rig.mount.move_stops.load() == 1);
    alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().disconnect();  // the throw skipped the close
}

TEST_CASE("Bisque PulseGuide reports a non-standard throw from its DirectGuide exchange",
          "[bisque][telescope][pulseguiding]") {
    ClockedBisque rig;
    StaleByteThrow stale(1, [] { throw 7; });
    rig.server.push("x");
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    CHECK(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(5)) ==
          alpacacore::AlpacaError::DriverException);
    CHECK_THROWS_WITH(rig.driver->get_is_pulse_guiding(),
                      Catch::Matchers::ContainsSubstring("PulseGuide failed with an unknown TheSkyX error"));
    CHECK(stale.thrown.load() == 1);
    CHECK(rig.mount.guide_commands.load() == 0);
}

TEST_CASE("Bisque disconnect retires the status sample still reading the old session",
          "[bisque][telescope][snapshot]") {
    alpacacore::test::Latch held;
    ClockedBisque rig(false);
    const auto refuse_pier = [](const std::string& command, const std::string& reply) {
        return has_text(command, "Pier Side") ? std::string("|No error. Error = 1.x#") : reply;
    };
    rig.set_edit(refuse_pier);
    rig.connect();
    require_alpaca_error([&] { (void)rig.driver->get_side_of_pier(); }, alpacacore::AlpacaError::DriverException);
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "Pier Side")) held.block();  // the final exchange in the sample
        return reply;
    });
    auto tick = std::async(std::launch::async, [&] { return poll_now(*rig.driver); });
    const bool reading_pier = held.wait_entered();
    auto disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    const bool state_cleared = wait_real([&] { return !rig.driver->get_connected(); }, std::chrono::seconds(2));
    held.release();
    tick.get();
    disconnect.get();
    REQUIRE(reading_pier);
    REQUIRE(state_cleared);
    require_alpaca_error([&] { (void)rig.driver->get_right_ascension(); }, alpacacore::AlpacaError::NotConnected);
    rig.set_edit(refuse_pier);  // the held sample is the only session ever to receive a valid pier side
    rig.connect();
    require_alpaca_error([&] { (void)rig.driver->get_side_of_pier(); }, alpacacore::AlpacaError::DriverException);
    rig.set_edit(nullptr);
    REQUIRE(poll_now(*rig.driver));
    CHECK(rig.driver->get_side_of_pier() == 0);
}

TEST_CASE("Bisque disconnect cancels a slew deadline stop while it is waiting to verify the first Abort",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;
    rig.driver->slew_to_coordinates_async(6.0, 21.0);
    rig.clock.advance(std::chrono::seconds(301));
    poll_now(*rig.driver);
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    REQUIRE(rig.mount.abort_commands.load() == 1);

    rig.driver->set_connected(false);  // wakes and joins the verifier without advancing its clock
    rig.clock.advance(std::chrono::seconds(10));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.mount.abort_commands.load() == 1);
    rig.mount.ignore_aborts = 0;
    rig.mount.slew_polls_needed = 0;
    rig.connect();
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));  // the reconnect's own stop (#4012)
}

TEST_CASE("Bisque a synchronous slew cannot land on a last position read across disconnect",
          "[bisque][telescope][slew][taskclock]") {
    alpacacore::test::Latch held;
    ClockedBisque rig;
    rig.mount.land_on_target = true;
    int pier_reads = 0;  // the fake's server thread alone updates this
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "Pier Side") && ++pier_reads == 2) held.block();
        return reply;
    });
    auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(6.0, 21.0); });
    const bool first_sample = rig.clock.wait_for_waiters(1, std::chrono::seconds(5));
    rig.clock.advance(alpacacore::util::kStillSampleSpacing);
    const bool final_read = held.wait_entered();
    auto disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    const bool state_cleared = wait_real([&] { return !rig.driver->get_connected(); }, std::chrono::seconds(2));
    held.release();
    disconnect.get();
    const bool slew_returned = advance_until(rig.clock, [&] { return ready(slewed); });
    REQUIRE(first_sample);
    REQUIRE(final_read);
    REQUIRE(state_cleared);
    REQUIRE(slew_returned);
    require_alpaca_error([&] { slewed.get(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Bisque Slewing retains a plain status poll failure until a good completion read",
          "[bisque][telescope][slew][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100;
    rig.set_edit([](const std::string& command, const std::string& reply) {
        return has_text(command, "SlewToRaDec") ? reply + "x" : reply;
    });
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0));
    rig.clock.advance(std::chrono::seconds(9));  // Slewing now reports the polled outcome.
    StaleByteThrow stale(1, [] { throw std::runtime_error("completion read failed"); });
    poll_now(*rig.driver);
    REQUIRE(stale.thrown.load() == 1);
    CHECK_THROWS_WITH(rig.driver->get_slewing(), Catch::Matchers::ContainsSubstring("completion read failed"));
    poll_now(*rig.driver);
    CHECK(rig.driver->get_slewing());
}

TEST_CASE("Bisque SlewToCoordinates counts plain and non-standard poll failures toward its limit",
          "[bisque][telescope][slew]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100;
    rig.set_edit([](const std::string& command, const std::string& reply) {
        return has_text(command, "SlewToRaDec") ? reply + "x" : reply;  // stale input for the first IsSlewComplete
    });
    // The first two IsSlewComplete exchanges throw an int, the third a plain std::runtime_error. A throw ends the
    // exchange before its command is sent, so each of the first two leaves a stale byte for the next poll.
    std::atomic<int> polls{0};
    StaleByteThrow stale(3, [&] {
        if (++polls < 3) {
            rig.server.push("x");
            throw 7;
        }
        throw std::runtime_error("plain IsSlewComplete failure");
    });
    auto slewed = async_on_clock(rig.clock, [&] { rig.driver->slew_to_coordinates(6.0, 21.0); });
    REQUIRE(advance_until(rig.clock, [&] { return ready(slewed); }));
    try {
        slewed.get();
        FAIL("Expected the slew wait to fail");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(contains(ex.what(), "3 times in a row: plain IsSlewComplete failure"));
    }
    CHECK(stale.thrown.load() == 3);
}

TEST_CASE("Bisque SlewToCoordinates is NotConnected when the link closes under its wait", "[bisque][telescope][slew]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100;
    auto slewed = std::async(std::launch::async, [&] { rig.driver->slew_to_coordinates(6.0, 21.0); });
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the wait sleeps between its polls
    alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().disconnect();
    REQUIRE(advance_until(rig.clock, [&] { return ready(slewed); }));
    try {
        slewed.get();
        FAIL("Expected NotConnected");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::NotConnected);
        CHECK_FALSE(contains(ex.what(), "times in a row"));
    }
}

TEST_CASE("Bisque AbortSlew keeps a non-standard throw from its Abort as the motion failure",
          "[bisque][telescope][abort]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0));
    StaleByteThrow stale(1, [] { throw 7; });
    rig.server.push("x");
    CHECK_THROWS_AS(rig.driver->abort_slew(), int);
    CHECK(stale.thrown.load() == 1);
    CHECK_THROWS_WITH(rig.driver->get_slewing(), Catch::Matchers::ContainsSubstring("AbortSlew failed: unknown error"));
}

TEST_CASE("Bisque a Park timeout names a non-standard IsParked failure", "[bisque][telescope][park][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.set_edit([](const std::string& command, const std::string& reply) {
        return has_text(command, "ParkAndDoNotDisconnect") ? reply + "x" : reply;
    });
    StaleByteThrow stale(1, [] { throw 7; });  // the first IsParked
    REQUIRE_NOTHROW(rig.driver->park());
    CHECK(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }));
    CHECK(stale.thrown.load() == 1);
    CHECK(contains(kept_motion_error(*rig.driver), "last IsParked error: unknown error"));
}

TEST_CASE("Bisque a Park poll ends on a lost link and keeps no timeout", "[bisque][telescope][park][link-lost]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    std::mutex logged_mutex;
    std::vector<std::string> logged;  // under logged_mutex
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           std::lock_guard<std::mutex> lock(logged_mutex);
                                           logged.emplace_back(message);
                                       });
    REQUIRE_NOTHROW(rig.driver->park());
    lose_link(rig);
    // Past the park budget: a body still polling would time out and log it.
    for (int i = 0; i < 10; ++i) {
        rig.clock.advance(std::chrono::seconds(100));
        rig.clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    std::lock_guard<std::mutex> lock(logged_mutex);
    for (const auto& line : logged) CHECK_FALSE(contains(line, "Park timed out"));
}

// #3170: the lost-link case above only reaches the Park body's outer catch when the body is already asleep on the clock
// as the link goes (it races the body's start). Here the body is parked on its one-second wait first: the link is lost
// while it sleeps, and the next wake finds the connected check throwing NotConnected with the wait having returned
// true. The body must end there: a body that kept polling would sleep on the clock again. (The catch's return itself
// has no other effect to read: AtPark raises NotConnected on a lost link and a relink re-reads it from the mount.)
// Falsified by: bisque_telescope_driver.cpp run_park_poll() dropping its check_connected_now() call.
TEST_CASE("Bisque a Park poll whose connected check throws after its wait ends at once",
          "[bisque][telescope][park][link-lost][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.park_polls.load() >= 1; }));
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the body sleeps between its polls

    // Lose the link as lose_link() does, but let the body wake, poll (mute) and sleep again before it is declared,
    // so the declaring tick is not racing the body's wake.
    rig.mount.mute = true;
    for (int i = 0; i < 3; ++i) poll_now(*rig.driver);
    rig.clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
    poll_now(*rig.driver);
    REQUIRE_FALSE(rig.driver->get_connected());
    rig.mount.mute = false;

    rig.clock.advance(std::chrono::seconds(1));  // the wait returns true; check_connected_now() throws
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK_FALSE(rig.clock.wait_for_waiters(1, std::chrono::milliseconds(500)));  // the body ended: no sleep again
}

TEST_CASE("Bisque a FindHome timeout names a non-standard IsSlewComplete failure",
          "[bisque][telescope][home][taskclock]") {
    ClockedBisque rig;
    rig.mount.find_home_ms = 600000;  // TheSkyX homes for longer than the bound
    rig.set_edit([](const std::string& command, const std::string& reply) {
        return has_text(command, "FindHome") ? reply + "x" : reply;
    });
    StaleByteThrow stale(1, [] { throw 7; });  // the first IsSlewComplete
    REQUIRE_NOTHROW(rig.driver->find_home());
    CHECK(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }));
    CHECK(stale.thrown.load() == 1);
    CHECK(contains(kept_motion_error(*rig.driver), "last IsSlewComplete error: unknown error"));
    rig.mount.find_home_ms = 0;
}

TEST_CASE("Bisque FindHome keeps a non-standard throw from its FindHome send", "[bisque][telescope][home]") {
    ClockedBisque rig;
    StaleByteThrow stale(1, [] { throw 7; });
    rig.server.push("x");
    REQUIRE_NOTHROW(rig.driver->find_home());
    CHECK(wait_real([&] { return motion_failed(*rig.driver); }, std::chrono::seconds(5)));
    CHECK(stale.thrown.load() == 1);
    CHECK(contains(kept_motion_error(*rig.driver), "FindHome failed with an unknown error"));
    CHECK(rig.mount.find_home_commands.load() == 0);
}

namespace {

// A thread factory whose threads wait for release() before they run their body, so a case can land a command between
// a slot's start() and its body; `returned` counts the bodies that ran to the end.
struct HeldSpawn {
    std::mutex mutex;
    std::condition_variable cv;
    bool released = false;  // under mutex
    std::atomic<int> returned{0};

    std::function<std::thread(std::function<void()>)> factory() {
        return [this](std::function<void()> body) {
            return std::thread([this, run = std::move(body)] {
                {
                    std::unique_lock<std::mutex> lock(mutex);
                    cv.wait(lock, [this] { return released; });
                }
                run();
                ++returned;
            });
        };
    }
    void release() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            released = true;
        }
        cv.notify_all();
    }
};

// Runs AbortSlew on its own thread from inside the fake's reply to an exchange the driver is waiting on, and returns
// once its state write is done (IsPulseGuiding reads false); its Abort() then waits for the wire.
struct AbortFromReply {
    std::mutex mutex;
    std::future<void> abort;  // under mutex

    void start(alpacacore::TelescopeDriver& driver) {
        std::lock_guard<std::mutex> lock(mutex);
        abort = std::async(std::launch::async, [&driver] { driver.abort_slew(); });
    }
    // Waits for the guide body to reach the exchange that starts the abort, then for the abort.
    void finish() {
        REQUIRE(wait_real(
            [this] {
                std::lock_guard<std::mutex> lock(mutex);
                return abort.valid();
            },
            std::chrono::seconds(5)));
        std::lock_guard<std::mutex> lock(mutex);
        REQUIRE_NOTHROW(abort.get());
    }
};

bool pulse_guiding_cleared(alpacacore::TelescopeDriver& driver) {
    return wait_real([&] { return !driver.get_is_pulse_guiding(); }, std::chrono::seconds(5));
}

}  // namespace

TEST_CASE("Bisque PulseGuide - requests that start in reverse order leave no guide running",
          "[bisque][telescope][pulseguiding]") {
    HeldSpawn hold;
    ClockedBisque rig;
    struct Release {
        HeldSpawn& hold;
        ~Release() { hold.release(); }
    } release{hold};
    using namespace alpacacore::vendor::bisque;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).pulse_guide_spawn.set(hold.factory());
    // Retire request one before it starts. Request two then owns the flag, but its body is superseded by one.
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set([&] {
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set({});
        rig.driver->abort_slew();
        rig.settle_slew_stop();
        rig.driver->pulse_guide(1, 100);
    });
    rig.driver->pulse_guide(0, 100);
    REQUIRE(rig.driver->get_is_pulse_guiding());
    hold.release();
    REQUIRE(alpacacore::test::wait_until([&] { return hold.returned.load() == 2; }));
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.guide_commands.load() == 0);
}

TEST_CASE("Bisque PulseGuide - an older poll cannot overwrite the measured guide position",
          "[bisque][telescope][pulseguiding]") {
    ClockedBisque rig;
    rig.mount.ra_hours = 4.0;
    alpacacore::vendor::bisque::probe_before_publish_for_testing(*rig.driver, [&] {
        rig.mount.ra_hours = 6.0;
        rig.driver->pulse_guide(0, 100);
        REQUIRE(pulse_guiding_cleared(*rig.driver));
        REQUIRE(rig.driver->get_right_ascension() == 6.0);
    });
    CHECK(rig.driver->get_right_ascension() == 6.0);
}

TEST_CASE("Bisque PulseGuide - a guide AbortSlew retires before its body runs sends no DirectGuide",
          "[bisque][telescope][pulseguiding]") {
    HeldSpawn hold;
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).pulse_guide_spawn.set(hold.factory());
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    CHECK(rig.driver->get_is_pulse_guiding());
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    hold.release();
    REQUIRE(wait_real([&] { return hold.returned.load() == 1; }, std::chrono::seconds(5)));
    CHECK(rig.mount.guide_commands.load() == 0);
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

TEST_CASE("Bisque PulseGuide - a failed DirectGuide that AbortSlew retired keeps no error",
          "[bisque][telescope][pulseguiding]") {
    ClockedBisque rig;
    AbortFromReply aborter;
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (!has_text(command, "MoveTelescope(")) return reply;
        aborter.start(*rig.driver);
        CHECK(pulse_guiding_cleared(*rig.driver));
        return std::string("|No error. Error = 1.DirectGuide refused#");
    });
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    aborter.finish();
    rig.set_edit(nullptr);
    CHECK_NOTHROW(rig.driver->get_is_pulse_guiding());
    CHECK_FALSE(rig.driver->get_is_pulse_guiding());
}

TEST_CASE("Bisque PulseGuide - a guide AbortSlew retired during its position read leaves the position known",
          "[bisque][telescope][pulseguiding]") {
    ClockedBisque rig;
    AbortFromReply aborter;
    std::atomic<bool> guided{false};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "MoveTelescope(")) guided = true;
        if (!has_text(command, "GetRaDec") || !guided.exchange(false)) return reply;
        aborter.start(*rig.driver);
        CHECK(pulse_guiding_cleared(*rig.driver));
        return std::string("|No error. Error = 1.GetRaDec unavailable#");  // the body's measurement fails
    });
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    aborter.finish();
    rig.set_edit(nullptr);
    // The retired body published nothing, so the failed read did not mark the position unknown.
    CHECK(std::fabs(rig.driver->get_right_ascension() - 5.5) < 1e-6);
}

// Mull #2959: AbortSlew retires a guide whose DirectGuide is still on the wire, and a new PulseGuide starts at once.
// The retired guide's late reply must leave the new guide's IsPulseGuiding true; it is read while the new guide's
// DirectGuide is on the wire, 300 ms after the retired guide's body ran.
TEST_CASE("Bisque Telescope Driver - a retired guide's late DirectGuide reply leaves the new guide pulse guiding",
          "[bisque][telescope][unit][pulseguiding]") {
    ClockedBisque rig;
    std::atomic<int> guides{0};
    std::atomic<int> guiding_on_second{-1};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (!has_text(command, "MoveTelescope(")) return reply;
        if (++guides == 1) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            guiding_on_second = rig.driver->get_is_pulse_guiding() ? 1 : 0;
        }
        return reply;
    });
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 5000));
    REQUIRE(wait_real([&] { return guides.load() == 1; }, std::chrono::seconds(5)));
    auto aborted = std::async(std::launch::async, [&] { rig.driver->abort_slew(); });
    REQUIRE(pulse_guiding_cleared(*rig.driver));
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    REQUIRE_NOTHROW(aborted.get());
    REQUIRE(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(5)) == 0);
    rig.set_edit(nullptr);
    CHECK(guides.load() == 2);
    CHECK(guiding_on_second.load() == 1);
}

// Mull #2959: AbortSlew retires a guide during the last exchange of its position read (Pier Side) and a new PulseGuide
// starts. The retired guide's read then returns; it must leave the new guide's IsPulseGuiding true, read while the
// new guide's DirectGuide is on the wire.
TEST_CASE("Bisque Telescope Driver - a guide retired during its position read leaves the new guide pulse guiding",
          "[bisque][telescope][unit][pulseguiding]") {
    ClockedBisque rig;
    AbortFromReply aborter;
    std::atomic<int> guides{0};
    std::atomic<bool> measuring{false};
    std::atomic<int> guiding_on_second{-1};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "MoveTelescope(")) {
            if (++guides == 1) {
                measuring = true;
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(300));
                guiding_on_second = rig.driver->get_is_pulse_guiding() ? 1 : 0;
            }
            return reply;
        }
        if (!has_text(command, "Pier Side") || !measuring.exchange(false)) return reply;
        aborter.start(*rig.driver);
        CHECK(pulse_guiding_cleared(*rig.driver));
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
        return reply;
    });
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 100));
    aborter.finish();
    REQUIRE(wait_real([&] { return guides.load() == 2; }, std::chrono::seconds(5)));
    REQUIRE(wait_for_pulse_guide_end(*rig.driver, std::chrono::steady_clock::now() + std::chrono::seconds(5)) == 0);
    rig.set_edit(nullptr);
    CHECK(guiding_on_second.load() == 1);
}

TEST_CASE("Bisque an unconfirmed slew that keeps moving through refused Aborts retains the verification failure",
          "[bisque][telescope][goto-safety]") {
    ClockedBisque rig;
    rig.mount.drop_slew_reply = true;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.fail_abort = true;
    CHECK_THROWS_WITH(rig.driver->slew_to_coordinates_async(6.0, 21.0),
                      Catch::Matchers::ContainsSubstring("TheSkyX did not confirm the slew"));
    rig.settle_slew_stop();
    CHECK(contains(slewing_failure(*rig.driver), "stopping it failed"));
    CHECK(rig.mount.abort_commands.load() == 3);
}

TEST_CASE("Bisque an unconfirmed slew whose second Abort reply is refused verifies the stopped position",
          "[bisque][telescope][goto-safety]") {
    ClockedBisque rig;
    rig.mount.drop_slew_reply = true;
    rig.mount.slew_polls_needed = 100;
    rig.mount.ignore_aborts = 1;  // the first Abort() is answered and the slew goes on
    std::atomic<int> aborts{0};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, ".Abort()") && ++aborts == 2) return std::string("|No error. Error = 1.Abort refused#");
        return reply;
    });
    CHECK_THROWS_WITH(rig.driver->slew_to_coordinates_async(6.0, 21.0),
                      Catch::Matchers::ContainsSubstring("TheSkyX did not confirm the slew"));
    rig.settle_slew_stop();
    CHECK(contains(slewing_failure(*rig.driver), "the driver stopped the mount"));
    CHECK_FALSE(rig.mount.slewing.load());
    CHECK(rig.mount.abort_commands.load() == 2);
}

TEST_CASE("Bisque a slew send that fails with a plain std::exception is stopped as unconfirmed",
          "[bisque][telescope][goto-safety]") {
    ClockedBisque rig;
    rig.set_edit([](const std::string& command, const std::string& reply) {
        return has_text(command, "IsTracking") ? reply + "x" : reply;  // stale input for the SlewToRaDec exchange
    });
    StaleByteThrow stale(1, [] { throw std::runtime_error("plain slew send failure"); });
    CHECK_THROWS_WITH(rig.driver->slew_to_coordinates_async(6.0, 21.0),
                      Catch::Matchers::ContainsSubstring("did not confirm the slew (plain slew send failure)"));
    rig.settle_slew_stop();
    CHECK(contains(slewing_failure(*rig.driver), "the driver stopped the mount"));
    CHECK(stale.thrown.load() == 1);
    CHECK(rig.mount.slew_commands.load() == 0);
    CHECK(rig.mount.abort_commands.load() == 1);
}

TEST_CASE("Bisque a retarget whose slew poll fails is refused when Tracking reads false", "[bisque][telescope][slew]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0));
    rig.clock.advance(std::chrono::seconds(9));  // past the 8 s Slewing hold: the gate asks TheSkyX
    rig.mount.tracking = false;
    rig.mount.fail_slew_polls = 1;  // a failed IsSlewComplete is not evidence the driver's own slew is in flight
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(6.1, 21.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.mount.slew_commands.load() == 1);
}

TEST_CASE("Bisque a refused retarget that a disconnect overtook leaves the closed Slewing hold alone",
          "[bisque][telescope][slew]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0));
    REQUIRE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
    std::mutex disconnect_mutex;
    std::future<void> disconnected;  // under disconnect_mutex
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (!has_text(command, "SlewToRaDec")) return reply;
        {
            std::lock_guard<std::mutex> lock(disconnect_mutex);
            disconnected = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
        }
        // The disconnect has cleared the state; its socket close waits for this exchange.
        CHECK(wait_real([&] { return !rig.driver->get_connected(); }, std::chrono::seconds(5)));
        return std::string("|No error. Error = 1.Slew refused#");
    });
    CHECK_THROWS_WITH(rig.driver->slew_to_coordinates_async(6.1, 21.0), Catch::Matchers::ContainsSubstring("refused"));
    {
        std::lock_guard<std::mutex> lock(disconnect_mutex);
        REQUIRE(disconnected.valid());
        REQUIRE_NOTHROW(disconnected.get());
    }
    rig.set_edit(nullptr);
    CHECK_FALSE(alpacacore::vendor::bisque::slew_hold_active_for_testing(*rig.driver));
}

TEST_CASE("Bisque a status tick after the session ended asks TheSkyX nothing", "[bisque][telescope][taskclock]") {
    ClockedBisque rig;
    rig.driver->set_connected(false);
    // The shared wrapper is open again (another connect), so a tick that went on would reach the fake.
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(rig.server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};
    const int before = rig.mount.transactions.load();
    static_cast<void>(poll_now(*rig.driver));
    CHECK(rig.mount.transactions.load() == before);
}

TEST_CASE("Bisque MoveAxis - a cap stop that fails after the link was lost keeps nothing",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(59));
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    std::mutex logged_mutex;
    std::vector<std::string> logged;  // under logged_mutex
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           std::lock_guard<std::mutex> lock(logged_mutex);
                                           logged.emplace_back(message);
                                       });
    lose_link(rig);  // its 31 s step passes the cap's 60 s; the cap's stop runs on the closed link
    for (int i = 0; i < 120; ++i) {
        rig.clock.advance(std::chrono::seconds(1));
        rig.clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    std::lock_guard<std::mutex> lock(logged_mutex);
    for (const auto& line : logged) CHECK_FALSE(contains(line, "the longest allowed; the stop failed"));
}

// #4012: DoCommand(10) does not end a slew, so PulseGuide waits for the check of the Abort() as after AbortSlew alone.
TEST_CASE("Bisque Telescope Driver - a MoveAxis stop during the AbortSlew stop check leaves PulseGuide refused",
          "[bisque][telescope][unit][pulseguiding][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.abort();  // the stop check waits on the clock: it is owed
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    require_alpaca_error([&] { rig.driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
}

// Mull #2959: the stop check starts once per AbortSlew that stopped a slew: not for an AbortSlew of an idle mount, and
// not again for a later AbortSlew that is refused.
TEST_CASE(
    "Bisque Telescope Driver - the AbortSlew stop check starts once and only for an AbortSlew that stopped a slew",
    "[bisque][telescope][unit][goto-safety][taskclock]") {
    ClockedBisque rig;
    std::atomic<int> starts{0};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set([&](const char* where) {
        if (std::string(where) == "before_start") ++starts;
    });
    REQUIRE_NOTHROW(rig.driver->abort_slew());  // nothing moving
    CHECK(starts.load() == 0);
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK(starts.load() == 1);
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(starts.load() == 1);
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set({});
}

// Mull #2959: a stop check the slot refuses to start puts Slewing back, so the status poll asks TheSkyX whether the
// slew ended.
TEST_CASE("Bisque Telescope Driver - a stop check that did not start leaves the slew for the status poll to follow",
          "[bisque][telescope][unit][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set([](const char* where) {
        if (std::string(where) == "before_start") throw std::runtime_error("slot refused (test)");
    });
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set({});
    const int queries_before = rig.mount.slew_complete_queries.load();
    poll_now(*rig.driver);
    CHECK(rig.mount.slew_complete_queries.load() > queries_before);
}

// Mull #2959: a stop check that a second AbortSlew took over during its read reads nothing more from TheSkyX: neither
// IsSlewComplete nor the position.
TEST_CASE("Bisque Telescope Driver - a stop check a second AbortSlew took over reads nothing more",
          "[bisque][telescope][unit][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;  // still slewing after every stop
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    std::atomic<bool> fired{false};
    std::atomic<int> queries_after{-1};
    std::atomic<int> reads_after{-1};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set([&](const char* where) {
        if (std::string(where) == "read_status" && !fired.exchange(true)) {
            try {
                rig.driver->abort_slew();  // on the first body's thread, with no driver lock held
            } catch (...) {                // NOLINT(bugprone-empty-catch): the counts below decide
            }
            queries_after = rig.mount.slew_complete_queries.load();
            reads_after = rig.mount.position_reads.load();
        }
    });
    rig.abort();
    const auto starts = rig.clock.task_start_count();
    rig.clock.advance(std::chrono::milliseconds(500));  // the first body reads, and the hook sends the second AbortSlew
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    rig.wait_for_bodies(starts);  // the second body waits
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify.set({});
    REQUIRE(fired.load());
    CHECK(rig.mount.slew_complete_queries.load() == queries_after.load());
    CHECK(rig.mount.position_reads.load() == reads_after.load());
    rig.advance_caps(std::chrono::seconds(0));
    rig.mount.ignore_aborts = 0;
}

// Mull #2959: a SlewToRaDec the closed link never sent is NotConnected, and leaves no slew behind.
TEST_CASE("Bisque Telescope Driver - a SlewToCoordinatesAsync the closed link did not send is NotConnected",
          "[bisque][telescope][unit][slew]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().disconnect();
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(6.0, 21.0); },
                         alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_slewing());
}

// A start the closed link did not send moved no axis: no jog to stop, and none left for Slewing to report.
TEST_CASE("Bisque Telescope Driver - a MoveAxis the closed link did not send is NotConnected and starts no jog",
          "[bisque][telescope][unit][moveaxis]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().disconnect();
    require_alpaca_error([&] { rig.driver->move_axis(0, kJogRate); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_slewing());
}

// #3909: TheSkyX may read IsTracking false while an axis moves, so that value does not refuse a PulseGuide on the other
// axis. The same value read at rest does.
TEST_CASE("Bisque PulseGuide - a Tracking read as off counts only when the mount was at rest",
          "[bisque][telescope][pulseguide][taskclock]") {
    ClockedBisque rig;
    rig.mount.tracking = false;
    SECTION("read during a MoveAxis") {
        rig.move(0, kJogRate);
        REQUIRE(poll_now(*rig.driver));
        CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
    }
    SECTION("read at rest") {
        REQUIRE(poll_now(*rig.driver));
        require_alpaca_error([&] { rig.driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
    }
}

// The record of a home that has ended must not make a later FindHome that TheSkyX refuses look like one that runs.
TEST_CASE("Bisque FindHome - a refused FindHome after a finished one raises, and AtHome is not true",
          "[bisque][telescope][findhome][goto-safety][taskclock]") {
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(advance_until(rig.clock, [&] { return rig.driver->get_at_home(); }, 10));
    rig.mount.fail_find_home = 1;
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }, 10));
    CHECK(rig.mount.find_home_commands.load() == 2);
    require_alpaca_error([&] { (void)rig.driver->get_at_home(); }, alpacacore::AlpacaError::DriverException);
}

// Mull #2959: a slew stop body that starts after the slew it was queued for lost its claim returns at once, sending
// nothing and waiting for nothing: a lost link, a retarget that re-armed the window, or a Disconnect (#3371).
TEST_CASE("Bisque Telescope Driver - a queued slew stop that no longer owns the slew returns at once",
          "[bisque][telescope][unit][slew][goto-safety][taskclock]") {
    HeldSpawn hold;
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).slew_stop_spawn.set(hold.factory());
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(301));
    poll_now(*rig.driver);  // the window has passed: the stop body is queued, held by the spawn
    SECTION("the link is lost") { lose_link(rig); }
    SECTION("a retarget re-arms the window") { REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 21.0)); }
    std::future<void> disconnect;
    SECTION("a Disconnect ends the session") {
        disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
        // It joins the held body, so it ends only after the release below.
        CHECK(wait_real([&] { return !rig.driver->get_connected(); }));
    }
    const int aborts_before = rig.mount.abort_commands.load();
    hold.release();
    CHECK(wait_real([&] { return hold.returned.load() == 1; }, std::chrono::seconds(2)));
    if (disconnect.valid()) disconnect.get();
    CHECK(rig.mount.abort_commands.load() == aborts_before);
    rig.advance_caps(std::chrono::seconds(0));  // ends a body that did not return
}

// Mull #2959: a lost link starts no slew stop, even once the window has passed.
TEST_CASE("Bisque Telescope Driver - a slew stop due after the link was lost does not start",
          "[bisque][telescope][unit][slew][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    std::atomic<int> spawns{0};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).slew_stop_spawn.set([&](std::function<void()> body) {
        ++spawns;
        return std::thread(std::move(body));
    });
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    lose_link(rig);
    rig.clock.advance(std::chrono::seconds(301));
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(6.0, 21.0); },
                         alpacacore::AlpacaError::NotConnected);
    CHECK(spawns.load() == 0);
}

// Mull #2959: the slew stop starts once per arm: later ticks while its body still runs start no second body.
TEST_CASE("Bisque Telescope Driver - the status poll starts the slew stop once while it runs",
          "[bisque][telescope][unit][slew][goto-safety][taskclock]") {
    ClockedBisque rig;
    std::atomic<int> spawns{0};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).slew_stop_spawn.set([&](std::function<void()> body) {
        ++spawns;
        return std::thread(std::move(body));
    });
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;  // the stop body keeps verifying
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(301));
    poll_now(*rig.driver);
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the body sent its Abort() and waits
    poll_now(*rig.driver);
    poll_now(*rig.driver);
    CHECK(spawns.load() == 1);
    CHECK(rig.mount.abort_commands.load() == 1);
    rig.settle_slew_stop();
    rig.mount.ignore_aborts = 0;
}

// Mull #2959: a slew stop the slot refuses after a retarget re-armed the window leaves the new slew alone: no Abort()
// and no stored failure.
TEST_CASE("Bisque Telescope Driver - a refused slew stop start leaves a slew retargeted meanwhile alone",
          "[bisque][telescope][unit][slew][goto-safety][taskclock]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver)
        .slew_stop_spawn.set([&](std::function<void()>) -> std::thread {
            rig.driver->slew_to_coordinates_async(6.0, 21.0);  // re-arms the window before the start fails
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(301));
    poll_now(*rig.driver);
    CHECK(rig.mount.abort_commands.load() == 0);
    bool slewing = false;
    CHECK_NOTHROW(slewing = rig.driver->get_slewing());
    CHECK(slewing);
}

// Mull #2959: the refusal text names an Abort() failure only when the Abort() failed.
TEST_CASE("Bisque Telescope Driver - a refused slew stop start names the Abort failure only when Abort failed",
          "[bisque][telescope][unit][slew][goto-safety][taskclock]") {
    ClockedBisque rig;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver)
        .slew_stop_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    bool abort_refused = false;
    SECTION("TheSkyX accepts Abort") {}
    SECTION("TheSkyX refuses Abort") { abort_refused = true; }
    rig.mount.fail_abort = abort_refused;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(301));
    poll_now(*rig.driver);
    const auto failure = slewing_failure(*rig.driver);
    CHECK(contains(failure, "The slew stop could not start"));
    CHECK(contains(failure, "which failed: ") == abort_refused);
}

// Mull #2959: the 300 s bound stop ends the slew for good, so the status poll asks TheSkyX nothing more about it.
TEST_CASE("Bisque Telescope Driver - a slew stopped at its 300 s bound is no longer polled",
          "[bisque][telescope][unit][slew][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.clock.advance(std::chrono::seconds(301));
    poll_now(*rig.driver);
    rig.settle_slew_stop();
    REQUIRE(contains(slewing_failure(*rig.driver), "The slew did not end within 300 s"));
    const int queries = rig.mount.slew_complete_queries.load();
    poll_now(*rig.driver);
    CHECK(rig.mount.slew_complete_queries.load() == queries);
}

// Mull #2959: a Park that timed out and was stopped no longer blocks slews as a Park in flight.
TEST_CASE("Bisque Telescope Driver - a slew is accepted after a Park timed out and was stopped",
          "[bisque][telescope][unit][park][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.mount.abort_ends_park = true;
    auto parked = async_on_clock(rig.clock, [&] { rig.driver->park(); });
    CHECK(advance_until(rig.clock, [&] { return ready(parked) && rig.mount.abort_commands.load() > 0; }));
    CHECK(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }, 40, std::chrono::milliseconds(250)));
    REQUIRE_NOTHROW(parked.get());
    // The body clears parking_ as it exits, a moment after it kept the timeout.
    CHECK(wait_real(
        [&] {
            try {
                rig.driver->slew_to_coordinates_async(5.5, 20.0);
                return true;
            } catch (const alpacacore::AlpacaException&) {
                return false;
            }
        },
        std::chrono::seconds(2)));
}

// Mull #2959: once Park has seen the mount parked, AtPark is true and Slewing is false, also while the driver still
// measures the parked position.
TEST_CASE("Bisque Telescope Driver - Slewing is false once AtPark is true during the parked position read",
          "[bisque][telescope][unit][park][taskclock]") {
    alpacacore::test::Latch measuring;  // declared first: it outlives the driver the hook below is set on
    ClockedBisque rig;
    std::atomic<bool> held{false};
    rig.mount.on_position_read = [&] {
        if (rig.mount.park_polls.load() >= 1 && !held.exchange(true)) measuring.block();
    };
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(measuring.wait_entered());
    CHECK(rig.driver->get_at_park());
    CHECK_FALSE(rig.driver->get_slewing());
    measuring.release();
    CHECK(wait_real([&] { return !rig.driver->get_slewing(); }));
    rig.mount.on_position_read = nullptr;
}

// Mull #2959: a FindHome stopped at its 300 s bound is no longer homing, so PulseGuide is accepted again.
TEST_CASE("Bisque Telescope Driver - PulseGuide is accepted after the 300 s FindHome stop",
          "[bisque][telescope][unit][findhome][pulseguiding][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.find_home_ms = 100000000;  // TheSkyX homes until an Abort() ends it
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(wait_real([&] { return rig.mount.find_home_commands.load() == 1; }));
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.abort_commands.load() > 0; }));
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }, 40, std::chrono::milliseconds(250)));
    CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
}

// Mull #2959: a motion command that retires a Park while its timeout stop is sent leaves the Park nothing to report.
TEST_CASE("Bisque Telescope Driver - an AbortSlew during the Park timeout stop leaves no failure",
          "[bisque][telescope][unit][park][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.mount.abort_ends_park = true;
    std::atomic<bool> fired{false};
    std::atomic<bool> aborted{false};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stop_sent.set([&] {
        if (fired.exchange(true)) return;
        try {
            rig.driver->abort_slew();  // on the Park body's thread, with no driver lock held
        } catch (...) {                // NOLINT(bugprone-empty-catch): the checks below decide
        }
        aborted = true;
    });
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(advance_until(rig.clock, [&] { return rig.virtual_elapsed() >= std::chrono::seconds(299); }));
    REQUIRE(advance_until(rig.clock, [&] { return fired.load(); }, 400, std::chrono::milliseconds(250)));
    REQUIRE(wait_real([&] { return aborted.load(); }));
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).stop_sent.set(nullptr);
    // The AbortSlew's own stop check (#3921), which may not have started yet: step the clock until it has verified.
    REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 40, std::chrono::milliseconds(250)));
    CHECK_FALSE(wait_real([&] { return !slewing_failure(*rig.driver).empty(); }, std::chrono::milliseconds(300)));
    CHECK_FALSE(rig.driver->get_slewing());
}

// Mull #2959: a verified MoveAxis cap stop leaves no axis jogging, so a later AbortSlew stops nothing again.
TEST_CASE("Bisque Telescope Driver - a verified cap stop leaves no axis for AbortSlew to stop again",
          "[bisque][telescope][unit][moveaxis][goto-safety][taskclock]") {
    ClockedBisque rig;
    const int axis = GENERATE(0, 1);
    rig.move(axis, kJogRate);
    rig.advance_caps(std::chrono::seconds(61));
    REQUIRE(rig.mount.move_stops.load() == 1);
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK(rig.mount.move_stops.load() == 1);
}

// Mull #2959: the cap stop of axis 1 stops both axes, so the cap of axis 0 has nothing left to stop or to read.
TEST_CASE("Bisque Telescope Driver - the cap stop of axis 1 ends the cap of axis 0",
          "[bisque][telescope][unit][moveaxis][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.move(1, kJogRate);
    rig.clock.advance(std::chrono::seconds(30));
    rig.move(0, kJogRate);
    rig.advance_caps(std::chrono::seconds(31));  // axis 1 is past its cap
    REQUIRE(rig.mount.move_stops.load() == 1);
    std::atomic<int> reads{0};
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "IsSlewComplete") || has_text(command, "GetRaDec")) ++reads;
        return reply;
    });
    rig.advance_caps(std::chrono::seconds(30));  // axis 0's own 60 s
    rig.set_edit(nullptr);
    CHECK(reads.load() == 0);
}

// Mull #2959: an AbortSlew ends the cap body of the jogged axis once its stop is verified (#3701).
TEST_CASE("Bisque Telescope Driver - an AbortSlew ends the cap body of the jogged axis",
          "[bisque][telescope][unit][moveaxis][taskclock]") {
    std::atomic<int> finished{0};  // declared first: it outlives the driver whose cap threads count into it
    ClockedBisque rig;
    const int axis = GENERATE(0, 1);
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([&](std::function<void()> body) {
        return std::thread([&finished, run = std::move(body)] {
            run();
            ++finished;
        });
    });
    rig.move(axis, kJogRate);
    rig.abort();
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(wait_real([&] { return finished.load() == 1; }, std::chrono::seconds(2)));
}

// Mull #2959: a disconnect joins the cap body of the jogged axis: it does not return while the body still runs.
TEST_CASE("Bisque Telescope Driver - a disconnect waits for the cap body of the jogged axis",
          "[bisque][telescope][unit][moveaxis][taskclock]") {
    alpacacore::test::Latch body_held;  // declared first: it outlives the driver whose cap thread blocks on it
    ClockedBisque rig;
    const int axis = GENERATE(0, 1);
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).move_axis_cap_spawn.set([&](std::function<void()> body) {
        return std::thread([&body_held, run = std::move(body)] {
            run();
            body_held.block();  // the body is done but its thread still runs
        });
    });
    rig.move(axis, kJogRate);
    auto disconnected = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    REQUIRE(body_held.wait_entered());
    CHECK(disconnected.wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout);
    body_held.release();
    CHECK(disconnected.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
}

// Mull #2959: last_connect_error() describes the last connect only: a success clears the reason of an earlier failure.
TEST_CASE("Bisque protocol wrapper - a successful connect clears the reason the last one failed",
          "[bisque][wrapper][unit]") {
    int closed_port = 0;
    {
        alpacacore::test::FakeMountServer gone(answer_one);
        REQUIRE(gone.ok());
        closed_port = gone.port();
    }
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE_FALSE(wrapper.connect(loopback(closed_port)));
    CHECK_FALSE(wrapper.last_connect_error().empty());

    alpacacore::test::FakeMountServer server(answer_one);
    REQUIRE(server.ok());
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};
    CHECK(wrapper.last_connect_error().empty());
}

// Mull #2959: send_command with timeout 0 waits response_timeout_ms for the reply, not a few milliseconds.
TEST_CASE("Bisque protocol wrapper - a command without a timeout waits the configured response timeout",
          "[bisque][wrapper][unit]") {
    alpacacore::test::FakeMountServer server([](const std::string&) -> std::string {
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        return "|No error. Error = 0.R2#";
    });
    REQUIRE(server.ok());
    auto info = loopback(server.port());
    info.response_timeout_ms = 3000;
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(info));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};

    CHECK(wrapper.send_command("Out = 'R2#';", 0) == "R2");
}

// Mull #2959: the receive poll is a fraction of a second, so a response timeout fires near its deadline, not a
// whole second late.
TEST_CASE("Bisque protocol wrapper - a response timeout fires near its deadline", "[bisque][wrapper][unit]") {
    alpacacore::test::FakeMountServer server([](const std::string&) { return std::string(); });
    REQUIRE(server.ok());
    auto info = loopback(server.port());
    info.response_timeout_ms = 100;
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(info));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};

    const auto start = std::chrono::steady_clock::now();
    require_alpaca_error([&] { (void)wrapper.send_command("Out = '0#';", 0); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(600));
}

// Mull #2959: disconnect closes the socket, so the peer sees the end of the stream.
TEST_CASE("Bisque protocol wrapper - a disconnect closes the socket so the peer sees the stream end",
          "[bisque][wrapper][unit]") {
    const int listener = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(listener >= 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    REQUIRE(::bind(listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    REQUIRE(::listen(listener, 1) == 0);
    socklen_t length = sizeof(address);
    REQUIRE(::getsockname(listener, reinterpret_cast<sockaddr*>(&address), &length) == 0);
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(ntohs(address.sin_port))));
    const int peer = ::accept(listener, nullptr, nullptr);
    REQUIRE(peer >= 0);
    timeval limit{};
    limit.tv_sec = 1;
    ::setsockopt(peer, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof(limit));

    wrapper.disconnect();
    char byte = 0;
    CHECK(::recv(peer, &byte, 1, 0) == 0);  // 0 = orderly close; -1 = nothing within 1 s, the socket stayed open
    ::close(peer);
    ::close(listener);
}

// Mull #2959: the stale-bytes warning fires once per discard and says how many bytes went; a plain exchange is
// silent. "|No error. Error = 0.R1#" is 24 bytes.
TEST_CASE("Bisque protocol wrapper - a stale reply is discarded with one warning that counts its bytes",
          "[bisque][wrapper][unit]") {
    alpacacore::test::FakeMountServer server([](const std::string& command) -> std::string {
        if (command.find("Out = 'R1#'") != std::string::npos) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));  // past the 100 ms timeout below
            return "|No error. Error = 0.R1#";
        }
        return "|No error. Error = 0.R2#";
    });
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};

    {
        const BisqueLogCount plain("stale bytes");
        CHECK(wrapper.send_command("Out = 'R2#';", 0) == "R2");
        CHECK(wrapper.send_command("Out = 'R2#';", 0) == "R2");
        CHECK(plain.warn_or_worse.load() == 0);
    }
    require_alpaca_error([&] { (void)wrapper.send_command("Out = 'R1#';", 100); },
                         alpacacore::AlpacaError::DriverException);
    std::this_thread::sleep_for(std::chrono::milliseconds(600));  // the late reply is now in the socket
    const BisqueLogCount stale("Discarded 24 stale bytes");
    CHECK(wrapper.send_command("Out = 'R2#';", 0) == "R2");
    CHECK(stale.warn_or_worse.load() == 1);
}

// Mull #2959: a peer that closed makes the next command fail with "connection closed" and does not hang the
// stale-input discard (recv returns 0 for a closed peer, not -1).
TEST_CASE("Bisque protocol wrapper - a command after the peer closed fails instead of hanging",
          "[bisque][wrapper][unit]") {
    const int listener = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(listener >= 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    REQUIRE(::bind(listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    REQUIRE(::listen(listener, 1) == 0);
    socklen_t length = sizeof(address);
    REQUIRE(::getsockname(listener, reinterpret_cast<sockaddr*>(&address), &length) == 0);
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(ntohs(address.sin_port))));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};
    const int peer = ::accept(listener, nullptr, nullptr);
    REQUIRE(peer >= 0);
    ::close(peer);
    ::close(listener);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));  // the FIN is in the socket

    auto sent = std::async(std::launch::async, [&] {
        try {
            (void)wrapper.send_command("Out = '0#';", 0);
            return std::string("no error");
        } catch (const alpacacore::AlpacaException& error) {
            return std::string(error.what());
        }
    });
    if (sent.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
        // A spinning discard holds the wrapper mutex for good: the disconnect and the future would hang too.
        std::fputs("a command after the peer closed hangs\n", stderr);
        std::_Exit(1);
    }
    CHECK_THAT(sent.get(), Catch::Matchers::ContainsSubstring("TheSkyX connection closed"));
}

// Mull #2959: a success reply with nothing after the prefix is an empty payload, not a TheSkyX error.
TEST_CASE("Bisque protocol wrapper - an empty success payload is returned as an empty string",
          "[bisque][wrapper][unit]") {
    alpacacore::test::FakeMountServer server([](const std::string&) { return std::string("|No error. Error = 0.#"); });
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};

    CHECK(wrapper.send_command("Out = '#';", 0).empty());
}

// Mull #2959: is_connected follows the connection: false before connect and after disconnect, true in between.
TEST_CASE("Bisque protocol wrapper - is_connected follows connect and disconnect", "[bisque][wrapper][unit]") {
    alpacacore::test::FakeMountServer server(answer_one);
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE_FALSE(wrapper.is_connected());
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};
    CHECK(wrapper.is_connected());
    wrapper.disconnect();
    CHECK_FALSE(wrapper.is_connected());
}

// Mull #2959: get_pier_side returns what TheSkyX answers to the Pier Side query, east and west alike.
TEST_CASE("Bisque protocol wrapper - get_pier_side returns the pier side TheSkyX reports", "[bisque][wrapper][unit]") {
    std::atomic<bool> west{true};
    alpacacore::test::FakeMountServer server([&](const std::string& command) -> std::string {
        if (command.find("Pier Side") == std::string::npos) return "1#";
        return west.load() ? "|No error. Error = 0.1#" : "|No error. Error = 0.0#";
    });
    REQUIRE(server.ok());
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    REQUIRE(wrapper.connect(loopback(server.port())));
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};

    CHECK(wrapper.get_pier_side() == 1);
    west.store(false);
    CHECK(wrapper.get_pier_side() == 0);
}

// Mull #2959: the catalog passes responseTimeoutMs on to the wrapper, so a TheSkyX slower than a few tens of ms
// still connects.
TEST_CASE("Bisque catalog applies the configured response timeout", "[bisque][catalog]") {
    using namespace alpacacore::catalog;
    alpacacore::test::FakeMountServer server([](const std::string&) {
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        return std::string("1#");
    });
    REQUIRE(server.ok());
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    DeviceConfig config;
    config.set("host", std::string{"127.0.0.1"});
    config.set("tcpPort", static_cast<std::int64_t>(server.port()));
    config.set("responseTimeoutMs", static_cast<std::int64_t>(3000));

    auto device = catalog.create({"bisque", DeviceType::Telescope}, config, 0);
    auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
    REQUIRE(telescope != nullptr);
    telescope->set_connected(true);
    CHECK(telescope->get_connected());
}

// Mull #2959: with no siteElevation configured the catalog sets none (the 0.0 default is not a site).
TEST_CASE("Bisque catalog leaves the site elevation unset when none is configured", "[bisque][catalog]") {
    using namespace alpacacore::catalog;
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    alpacacore::test::FakeMountServer server([](const std::string&) { return std::string("1#"); });
    REQUIRE(server.ok());
    DeviceConfig config;
    config.set("host", std::string{"127.0.0.1"});
    config.set("tcpPort", static_cast<std::int64_t>(server.port()));

    auto device = catalog.create({"bisque", DeviceType::Telescope}, config, 0);
    auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
    REQUIRE(telescope != nullptr);
    telescope->set_connected(true);
    require_alpaca_error([&] { (void)telescope->get_site_elevation(); }, alpacacore::AlpacaError::InvalidOperation);
}

// #3702: AtPark raises a failed Park only, and AtHome a failed Park or FindHome only. A stop that did not verify is
// Slewing's to raise.
TEST_CASE("Bisque AtPark - an AbortSlew that does not verify is raised by Slewing only",
          "[bisque][telescope][goto-safety][taskclock][park]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.ignore_aborts = 100;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.abort();
    rig.advance_caps(std::chrono::seconds(0));
    REQUIRE(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    CHECK_NOTHROW(rig.driver->get_at_park());
    CHECK_NOTHROW(rig.driver->get_at_home());
}

TEST_CASE("Bisque AtPark - a failed FindHome is raised by AtHome and Slewing, not by AtPark",
          "[bisque][telescope][taskclock][park][findhome]") {
    ClockedBisque rig;
    rig.mount.fail_find_home = 1;
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(wait_real([&] { return contains(slewing_failure(*rig.driver), "FindHome failed"); }));
    require_alpaca_error([&] { (void)rig.driver->get_at_home(); }, alpacacore::AlpacaError::DriverException);
    CHECK_NOTHROW(rig.driver->get_at_park());
}

// The stop of a timed-out Park that failed is sent again by the slew stop (kFailedStopRetry): still a Park's failure.
TEST_CASE("Bisque AtPark - a timed-out Park whose stop is sent again stays a failed Park",
          "[bisque][telescope][goto-safety][taskclock][park]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.mount.fail_abort = true;
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(advance_until(rig.clock, [&] { return contains(slewing_failure(*rig.driver), "stopping it failed"); }));
    require_alpaca_error([&] { (void)rig.driver->get_at_park(); }, alpacacore::AlpacaError::DriverException);
    rig.mount.fail_abort = false;
    rig.mount.abort_ends_park = true;
    rig.clock.advance(std::chrono::seconds(11));
    poll_now(*rig.driver);
    rig.settle_slew_stop();
    REQUIRE(contains(slewing_failure(*rig.driver), "the driver stopped the mount"));
    require_alpaca_error([&] { (void)rig.driver->get_at_park(); }, alpacacore::AlpacaError::DriverException);
}

// A slew past its 300 s bound whose stop runs and waits for its first read. Abort() ends the slew for TheSkyX, but each
// position read finds the mount further on, so IsSlewComplete reads true while the mount moves.
struct DriftingSlewStop : ClockedBisque {
    DriftingSlewStop() {
        mount.slew_polls_needed = 100000;
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
        clock.advance(std::chrono::seconds(301));
        mount.drift_ra_step_hours = 0.01;
        const auto starts = clock.task_start_count();
        poll_now(*driver);
        wait_for_bodies(starts);
    }
};

// The status poll goes on while the slew stop verifies, and TheSkyX answers IsSlewComplete true as soon as it takes the
// Abort(). A poll that ended the motion there made the stop's body return with no outcome and no second Abort().
TEST_CASE("Bisque slew stop - a poll that reads complete while the stop verifies leaves the end to the stop",
          "[bisque][telescope][goto-safety][taskclock]") {
    ClockedBisque rig;
    const auto poll_while_the_stop_verifies = [&] {
        const auto starts = rig.clock.task_start_count();
        poll_now(*rig.driver);        // starts the stop
        rig.wait_for_bodies(starts);  // its Abort() went out, it waits to read
        poll_now(*rig.driver);
    };
    SECTION("a Park's stop sent again keeps its outcome") {
        rig.mount.park_polls_needed = 100000;
        rig.mount.fail_abort = true;
        REQUIRE_NOTHROW(rig.driver->park());
        REQUIRE(advance_until(rig.clock, [&] { return contains(slewing_failure(*rig.driver), "stopping it failed"); }));
        rig.mount.fail_abort = false;
        rig.mount.abort_ends_park = true;
        rig.clock.advance(std::chrono::seconds(11));
        poll_while_the_stop_verifies();
        rig.settle_slew_stop();
        CHECK(contains(slewing_failure(*rig.driver), "the driver stopped the mount"));
    }
    SECTION("a slew's stop sent again goes out three times while the position still moves") {
        rig.mount.slew_polls_needed = 100000;
        rig.mount.ignore_aborts = 3;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        rig.clock.advance(std::chrono::seconds(301));
        poll_now(*rig.driver);
        rig.settle_slew_stop();
        REQUIRE(rig.mount.abort_commands.load() == 3);
        rig.mount.drift_ra_step_hours = 0.01;  // Abort() ends the slew, but the mount keeps moving
        rig.clock.advance(std::chrono::seconds(11));
        poll_while_the_stop_verifies();
        rig.settle_slew_stop();
        CHECK(rig.mount.abort_commands.load() == 6);
        rig.mount.drift_ra_step_hours = 0.0;
    }
    SECTION("the first stop of a slew past its bound keeps its outcome") {
        rig.mount.slew_polls_needed = 100000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        rig.clock.advance(std::chrono::seconds(301));
        auto& seams = alpacacore::vendor::bisque::seams_for_testing(*rig.driver);
        // Verified, not kept yet: the poll reads the mount still, a second time.
        seams.stop_sent.set([&] { poll_now(*rig.driver); });
        poll_while_the_stop_verifies();
        rig.settle_slew_stop();
        seams.stop_sent.set(nullptr);
        CHECK(
            contains(slewing_failure(*rig.driver), "The slew did not end within 300 s; the driver stopped the mount"));
    }
}

// Between a stop that did not verify and the next one, the 1 s poll reads "complete" about a mount that still moves.
TEST_CASE("Bisque slew stop - a poll that reads complete after a failed stop leaves the next stop armed",
          "[bisque][telescope][goto-safety][taskclock]") {
    DriftingSlewStop rig;
    rig.settle_slew_stop();
    REQUIRE(rig.mount.abort_commands.load() == 3);
    REQUIRE(contains(slewing_failure(*rig.driver), "stopping it failed"));
    poll_now(*rig.driver);
    SECTION("the stop goes out again until the mount stands still") {
        rig.clock.advance(std::chrono::seconds(11));
        poll_now(*rig.driver);
        rig.settle_slew_stop();
        CHECK(rig.mount.abort_commands.load() == 6);
        rig.mount.drift_ra_step_hours = 0.0;
        poll_now(*rig.driver);
        rig.clock.advance(std::chrono::seconds(11));
        poll_now(*rig.driver);
        rig.settle_slew_stop();
        CHECK(rig.mount.abort_commands.load() == 7);
        CHECK(contains(slewing_failure(*rig.driver), "the driver stopped the mount"));
        rig.clock.advance(std::chrono::seconds(11));
        poll_now(*rig.driver);
        CHECK(rig.mount.abort_commands.load() == 7);
    }
    SECTION("an AbortSlew that fails hands the stop back") {
        rig.mount.fail_abort = true;
        CHECK_THROWS_AS(rig.driver->abort_slew(), alpacacore::AlpacaException);
        rig.mount.fail_abort = false;
        const int sent = rig.mount.abort_commands.load();
        poll_now(*rig.driver);
        rig.settle_slew_stop();  // AbortSlew's stop check sends its stop twice more (#3921), and the mount still moves
        REQUIRE(rig.mount.abort_commands.load() == sent + 2);
        poll_now(*rig.driver);
        rig.clock.advance(std::chrono::seconds(11));
        poll_now(*rig.driver);
        rig.settle_slew_stop();
        CHECK(rig.mount.abort_commands.load() == sent + 5);
    }
    SECTION("an AbortSlew that fails, whose stop then verifies, ends the stop") {
        rig.mount.fail_abort = true;
        CHECK_THROWS_AS(rig.driver->abort_slew(), alpacacore::AlpacaException);
        rig.mount.fail_abort = false;
        rig.mount.drift_ra_step_hours = 0.0;
        const int sent = rig.mount.abort_commands.load();
        rig.settle_slew_stop();
        CHECK(rig.mount.abort_commands.load() == sent + 1);
        rig.clock.advance(std::chrono::seconds(11));
        poll_now(*rig.driver);
        rig.advance_caps(std::chrono::seconds(0));
        CHECK(rig.mount.abort_commands.load() == sent + 1);
        CHECK(contains(slewing_failure(*rig.driver), "AbortSlew failed"));
    }
    SECTION("a Park takes the mount: no stop aborts it") {
        rig.mount.park_polls_needed = 100000;
        REQUIRE_NOTHROW(rig.driver->park());
        rig.clock.advance(std::chrono::seconds(11));
        poll_now(*rig.driver);
        rig.advance_caps(std::chrono::seconds(0));
        CHECK(rig.mount.abort_commands.load() == 3);
        CHECK(rig.driver->get_slewing());
    }
    SECTION("a FindHome takes the mount: no stop aborts it") {
        rig.mount.find_home_ms = 60000;
        const auto starts = rig.clock.task_start_count();
        REQUIRE_NOTHROW(rig.driver->find_home());
        rig.wait_for_bodies(starts);  // FindHome went out
        rig.clock.advance(std::chrono::seconds(11));
        poll_now(*rig.driver);
        rig.advance_caps(std::chrono::seconds(0));
        CHECK(rig.mount.abort_commands.load() == 3);
    }
}

// The stop's body ends while the Abort() of an AbortSlew is out, so it finds the mount taken and keeps nothing.
TEST_CASE("Bisque slew stop - an AbortSlew that fails while the stop verifies hands the stop back",
          "[bisque][telescope][goto-safety][taskclock]") {
    DriftingSlewStop rig;
    auto& seams = alpacacore::vendor::bisque::seams_for_testing(*rig.driver);
    std::atomic<bool> body_done{false};
    const auto client = std::this_thread::get_id();
    seams.stop_sent.set([&] {
        if (std::this_thread::get_id() != client) {
            body_done = true;
            return;
        }
        rig.mount.drift_ra_step_hours = 0.0;  // the body verifies its stop: it sends no other one
        rig.advance_caps(std::chrono::seconds(0));
        REQUIRE(wait_real([&] { return body_done.load(); }, std::chrono::seconds(5)));
    });
    rig.mount.fail_abort = true;
    CHECK_THROWS_AS(rig.driver->abort_slew(), alpacacore::AlpacaException);
    seams.stop_sent.set(nullptr);
    CHECK(contains(slewing_failure(*rig.driver), "AbortSlew failed"));
    rig.mount.fail_abort = false;
    rig.mount.drift_ra_step_hours = 0.01;
    const int sent = rig.mount.abort_commands.load();
    rig.settle_slew_stop();  // AbortSlew's stop check sends its stop twice more (#3921), and the mount still moves
    REQUIRE(rig.mount.abort_commands.load() == sent + 2);
    rig.mount.drift_ra_step_hours = 0.0;
    rig.clock.advance(std::chrono::seconds(11));
    poll_now(*rig.driver);
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == sent + 3);
    CHECK(contains(slewing_failure(*rig.driver), "the driver stopped the mount"));
}

// FindHome's flag is set before its command goes out, so the slew stop is still owed: it must not get the time a home
// may take (#3921), and a poll that reads complete must not end the motion.
TEST_CASE("Bisque slew stop - an AbortSlew that fails before a FindHome goes out hands the stop back",
          "[bisque][telescope][goto-safety][taskclock]") {
    DriftingSlewStop rig;
    rig.settle_slew_stop();
    REQUIRE(rig.mount.abort_commands.load() == 3);
    auto& seams = alpacacore::vendor::bisque::seams_for_testing(*rig.driver);
    rig.mount.fail_abort = true;
    seams.motion_start.set([&] { CHECK_THROWS_AS(rig.driver->abort_slew(), alpacacore::AlpacaException); });
    REQUIRE_NOTHROW(rig.driver->find_home());
    seams.motion_start.set(nullptr);
    rig.mount.fail_abort = false;
    const int sent = rig.mount.abort_commands.load();
    rig.settle_slew_stop();  // AbortSlew's stop check sends its stop twice more, and the mount still moves
    REQUIRE(rig.mount.abort_commands.load() == sent + 2);
    poll_now(*rig.driver);
    rig.clock.advance(std::chrono::seconds(11));
    poll_now(*rig.driver);
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == sent + 5);
}

// A slew the driver or TheSkyX refuses starts nothing, so the stop it met still has to stop the mount.
TEST_CASE("Bisque slew stop - a refused slew does not end the stop that still verifies",
          "[bisque][telescope][goto-safety][taskclock]") {
    const bool sync = GENERATE(false, true);
    CAPTURE(sync);
    DriftingSlewStop rig;
    const auto slew = [&] {
        sync ? rig.driver->slew_to_coordinates(6.5, 10.0) : rig.driver->slew_to_coordinates_async(6.5, 10.0);
    };
    SECTION("refused by the gate: Tracking is false") {
        rig.mount.tracking = false;
        require_alpaca_error(slew, alpacacore::AlpacaError::InvalidOperation);
        rig.settle_slew_stop();
        CHECK(rig.mount.abort_commands.load() == 3);
    }
    SECTION("refused by TheSkyX: the stop starts again") {
        const auto starts = rig.clock.task_start_count();
        const int sent = rig.mount.abort_commands.load();
        rig.mount.fail_slew_commands = 1;
        CHECK_THROWS_AS(slew(), alpacacore::AlpacaException);
        rig.wait_for_bodies(starts);  // the new stop waits to read
        rig.settle_slew_stop();
        CHECK(rig.mount.abort_commands.load() == sent + 3);
    }
    CHECK(contains(slewing_failure(*rig.driver), "The slew did not end within 300 s, and stopping it failed"));
}

// #3701: DoCommand(10) is answered with success but the axis keeps moving.
TEST_CASE("Bisque MoveAxis - a stop the axis ignores is sent 3 times, Slewing raises it and the jog keeps its cap",
          "[bisque][telescope][goto-safety][taskclock][moveaxis]") {
    const bool by_abort = GENERATE(true, false);
    const int axis = GENERATE(0, 1);
    CAPTURE(by_abort, axis);
    ClockedBisque rig;
    rig.move(axis, kJogRate);
    rig.mount.drift_ra_step_hours = 0.01;  // each read finds the mount further on
    by_abort ? rig.abort() : rig.stop(axis);
    const int aborts = rig.mount.abort_commands.load();
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    CHECK(rig.mount.move_stops.load() == 3);
    CHECK(rig.mount.abort_commands.load() == aborts);  // the check sends the jog's own stop again, not Abort()
    require_alpaca_error([&] { rig.driver->pulse_guide(axis == 0 ? 2 : 0, 100); },
                         alpacacore::AlpacaError::InvalidOperation);
    rig.advance_caps(std::chrono::seconds(60));  // the cap is still armed: it stops the axis again
    CHECK(rig.mount.move_stops.load() > 3);
}

TEST_CASE("Bisque MoveAxis - a verified stop ends the jog and its cap", "[bisque][telescope][goto-safety][moveaxis]") {
    const bool by_abort = GENERATE(true, false);
    CAPTURE(by_abort);
    ClockedBisque rig;
    rig.move(0, kJogRate);
    by_abort ? rig.abort() : rig.stop(0);
    CHECK(rig.driver->get_slewing() == by_abort);  // #3907
    rig.advance_caps(std::chrono::seconds(0));
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));
    rig.advance_caps(std::chrono::seconds(61));
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque MoveAxis - a verified stop after one that the axis ignored owes the next Connect nothing (#4029)",
          "[bisque][telescope][goto-safety][moveaxis]") {
    enum class Then : std::uint8_t { Nothing, SecondStop, TimeLimit };
    const auto then = GENERATE(Then::Nothing, Then::SecondStop, Then::TimeLimit);
    CAPTURE(then);
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.mount.drift_ra_step_hours = 0.01;  // each read finds the mount further on
    rig.stop(0);
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    rig.mount.drift_ra_step_hours = 0.0;
    if (then == Then::SecondStop) {
        rig.stop(0);
        rig.advance_caps(std::chrono::seconds(0));
        CHECK_FALSE(rig.driver->get_slewing());
    } else if (then == Then::TimeLimit) {
        const int before = rig.mount.move_stops.load();
        rig.advance_caps(rig.driver->move_axis_time_limit());
        CHECK_FALSE(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
        REQUIRE(rig.mount.move_stops.load() == before + 1);
    }
    REQUIRE_NOTHROW(rig.driver->set_connected(false));
    const int stops = rig.mount.move_stops.load();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    CHECK(rig.mount.move_stops.load() == stops + (then == Then::Nothing ? 1 : 0));
}

// ConformU guides right after a MoveAxis stop. Slewing reads false by then, so the pulse is accepted, and it goes out
// once the stop is verified: its DirectGuide would hold the socket the check reads on.
TEST_CASE("Bisque MoveAxis - a PulseGuide right after a stop goes out once the stop is verified",
          "[bisque][telescope][goto-safety][moveaxis][pulseguide]") {
    const bool by_abort = GENERATE(true, false);
    CAPTURE(by_abort);
    ClockedBisque rig;
    rig.move(0, kJogRate);
    by_abort ? rig.abort() : rig.stop(0);
    const auto starts = rig.clock.task_start_count();
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    rig.wait_for_bodies(starts);  // the pulse waits for the check
    CHECK(rig.driver->get_is_pulse_guiding());
    CHECK(rig.mount.guide_commands.load() == 0);
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(wait_real([&] { return !rig.driver->get_is_pulse_guiding(); }, std::chrono::seconds(5)));
    CHECK(rig.mount.guide_commands.load() == 1);
    CHECK(rig.mount.move_stops.load() == 1);
}

TEST_CASE("Bisque MoveAxis - a PulseGuide waiting for a stop check sends nothing when the stop fails or is aborted",
          "[bisque][telescope][goto-safety][moveaxis][pulseguide]") {
    const bool aborted = GENERATE(true, false);
    CAPTURE(aborted);
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.mount.drift_ra_step_hours = 0.01;
    rig.stop(0);
    const auto starts = rig.clock.task_start_count();
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 100));
    rig.wait_for_bodies(starts);
    if (aborted) {
        rig.mount.drift_ra_step_hours = 0.0;
        rig.abort();
        CHECK_FALSE(rig.driver->get_is_pulse_guiding());
    }
    rig.advance_caps(std::chrono::seconds(0));
    if (!aborted) {
        std::string message;
        CHECK(wait_real([&] { return error_code_of([&] { (void)rig.driver->get_is_pulse_guiding(); }, &message) != 0; },
                        std::chrono::seconds(5)));
        CHECK(contains(message, "MoveAxis is moving"));
    }
    CHECK(rig.mount.guide_commands.load() == 0);
}

// #4115: a GOTO that lands while the pulse waits starts the settle time, in which no pulse may move the mount (#4113).
TEST_CASE("Bisque MoveAxis - a PulseGuide waiting for a stop check fails when a settle time starts (#4115)",
          "[bisque][telescope][goto-safety][moveaxis][pulseguide]") {
    ClockedBisque rig;
    rig.driver->set_slew_settle_time(30);
    rig.move(0, kJogRate);
    rig.stop(0);
    const auto starts = rig.clock.task_start_count();
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));
    rig.wait_for_bodies(starts);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    // The next slew finds the first one complete, which starts its settle time, and is refused for Tracking off.
    rig.mount.tracking = false;
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(6.0, 21.0); },
                         alpacacore::AlpacaError::InvalidOperation);
    rig.mount.tracking = true;
    REQUIRE_NOTHROW(rig.driver->set_tracking(true));
    REQUIRE(rig.driver->get_slewing());
    rig.advance_caps(std::chrono::seconds(0));
    std::string message;
    CHECK(wait_real([&] { return error_code_of([&] { (void)rig.driver->get_is_pulse_guiding(); }, &message) != 0; },
                    std::chrono::seconds(5)));
    CHECK(contains(message, "until the settle time has ended"));
    CHECK(rig.mount.guide_commands.load() == 0);
}

// Clients stop both axes in a row: the second stop takes over the check the first one owes.
TEST_CASE("Bisque MoveAxis - a stop of the other axis keeps the check of the first axis's stop",
          "[bisque][telescope][goto-safety][taskclock][moveaxis]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.mount.drift_ra_step_hours = 0.01;
    rig.stop(0);
    rig.stop(1);
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    require_alpaca_error([&] { rig.driver->pulse_guide(2, 100); }, alpacacore::AlpacaError::InvalidOperation);
}

// A MoveAxis stop the mount refuses leaves what the check before it had not verified: still moving.
TEST_CASE("Bisque MoveAxis - a refused stop puts back the jog whose stop was not verified yet",
          "[bisque][telescope][goto-safety][taskclock][moveaxis]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    REQUIRE_FALSE(rig.driver->get_slewing());
    rig.mount.fail_move_stop = true;
    CHECK_THROWS(rig.driver->move_axis(1, 0.0));
    CHECK(rig.driver->get_slewing());
}

// A jog under a running GOTO: the position moves with the GOTO, so a check of the jog's stop could only fail.
TEST_CASE("Bisque MoveAxis - a stop during a GOTO starts no check", "[bisque][telescope][goto-safety][moveaxis]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.move(0, kJogRate);
    rig.mount.drift_ra_step_hours = 0.01;
    const auto waits = rig.clock.wait_count();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    CHECK_FALSE(rig.clock.wait_for_wait_count(waits + 1, std::chrono::milliseconds(500)));  // no check body waits
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
}

TEST_CASE("Bisque link loss - the MoveAxis stop a reconnect sends is verified",
          "[bisque][telescope][goto-safety][taskclock][link-lost][moveaxis]") {
    const bool ignored = GENERATE(false, true);
    CAPTURE(ignored);
    ClockedBisque rig;
    REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
    lose_link(rig);
    if (ignored) rig.mount.drift_ra_step_hours = 0.01;
    const int aborts = rig.mount.abort_commands.load();
    REQUIRE_NOTHROW(rig.driver->set_connected(true));
    pause_poll(*rig.driver);
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(rig.driver->get_slewing());  // until the stop is verified (#3348)
    rig.settle_slew_stop();
    CHECK(rig.mount.abort_commands.load() == aborts);
    if (ignored) {
        CHECK(rig.mount.move_stops.load() == 3);
        CHECK(contains(slewing_failure(*rig.driver), alpacacore::util::kStopNotVerifiedText));
    } else {
        CHECK(rig.mount.move_stops.load() == 1);
        CHECK_FALSE(rig.driver->get_slewing());
    }
}

// #3700: a Park, GOTO or FindHome stops a running MoveAxis before its own command goes out.
TEST_CASE("Bisque MoveAxis - a Park, a GOTO or a FindHome ends the jog and its cap",
          "[bisque][telescope][goto-safety][taskclock][moveaxis]") {
    ClockedBisque rig;
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    rig.move(axis, kJogRate);
    const auto before = rig.mount.ledger().size();
    SECTION("Park") {
        REQUIRE_NOTHROW(rig.driver->park());
        CHECK(rig.mount.move_stops.load() == 1);
        REQUIRE(wait_real([&] { return rig.driver->get_at_park(); }));
        CHECK_FALSE(rig.driver->get_slewing());
        REQUIRE_NOTHROW(rig.driver->unpark());
    }
    SECTION("SlewToCoordinatesAsync") {
        rig.mount.land_on_target = true;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        const auto since = ledger_since(rig.mount, before);
        REQUIRE(since.size() >= 2);
        CHECK(since[0] == "MoveStop");
        CHECK(since[1] == "SlewToRaDec");
        rig.clock.advance(std::chrono::seconds(9));
        poll_now(*rig.driver);
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
    }
    SECTION("FindHome") {
        REQUIRE_NOTHROW(rig.driver->find_home());
        CHECK(rig.mount.move_stops.load() == 1);
        REQUIRE(wait_real([&] { return rig.driver->get_at_home(); }));
    }
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_NOTHROW(rig.driver->pulse_guide(axis == 0 ? 2 : 0, 100));
    rig.advance_caps(std::chrono::seconds(61));
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(slewing_failure(*rig.driver).empty());
}

TEST_CASE("Bisque MoveAxis - a Park that runs past the jog's 60 s raises nothing",
          "[bisque][telescope][goto-safety][taskclock][moveaxis][park]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.move(0, kJogRate);
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(advance_until(rig.clock, [&] { return rig.virtual_elapsed() >= std::chrono::seconds(70); }));
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK(rig.driver->get_slewing());
    CHECK(rig.mount.move_stops.load() == 1);
    rig.mount.park_polls_needed = 0;
    CHECK(advance_until(rig.clock, [&] { return rig.driver->get_at_park(); }));
}

TEST_CASE("Bisque MoveAxis - a Park, a GOTO or a FindHome is refused when the jog's stop fails",
          "[bisque][telescope][goto-safety][taskclock][moveaxis]") {
    ClockedBisque rig;
    rig.move(0, kJogRate);
    rig.mount.fail_move_stop = true;
    CHECK_THROWS(rig.driver->park());
    CHECK_THROWS(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK_THROWS(rig.driver->slew_to_coordinates(5.5, 20.0));
    CHECK_THROWS(rig.driver->find_home());
    CHECK(rig.mount.park_commands.load() == 0);
    CHECK(rig.mount.slew_commands.load() == 0);
    CHECK(rig.mount.find_home_commands.load() == 0);
    CHECK(rig.driver->get_slewing());  // the jog still runs, under its cap
    const int stops = rig.mount.move_stops.load();
    rig.mount.fail_move_stop = false;
    rig.advance_caps(std::chrono::seconds(61));
    CHECK(rig.mount.move_stops.load() > stops);
    CHECK(contains(slewing_failure(*rig.driver), "ran 60 s"));
}

// #3700: the jog's stop runs with mutex_ free, so a disconnect can end the session under it.
TEST_CASE("Bisque MoveAxis - a Park whose session a disconnect ends during the jog's stop sends nothing more",
          "[bisque][telescope][goto-safety][taskclock][moveaxis][park]") {
    alpacacore::test::Latch held;
    ClockedBisque rig;
    rig.move(0, kJogRate);
    int stops = 0;  // the fake's server thread alone updates this
    rig.set_edit([&](const std::string& command, const std::string& reply) {
        if (has_text(command, "DoCommand(10,") && ++stops == 1) held.block();
        return reply;
    });
    auto parked = std::async(std::launch::async, [&] { rig.driver->park(); });
    const bool stop_out = held.wait_entered();
    auto disconnect = std::async(std::launch::async, [&] { rig.driver->set_connected(false); });
    const bool session_ended = wait_real([&] { return !rig.driver->get_connected(); }, std::chrono::seconds(2));
    held.release();
    disconnect.get();
    REQUIRE(stop_out);
    REQUIRE(session_ended);
    require_alpaca_error([&] { parked.get(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(rig.mount.park_commands.load() == 0);
}

#ifdef ALPACACORE_ENABLE_SYNSCAN
TEST_CASE("Bisque Telescope Driver - the test seams refuse another vendor's driver",
          "[bisque][telescope][unit][test-seams]") {
    alpacacore::vendor::synscan::ConnectionInfo connection;
    connection.type = alpacacore::vendor::synscan::ConnectionType::Serial;
    connection.port_path = "/dev/null";
    auto other = alpacacore::vendor::synscan::create_synscan_telescope(
        0, connection, alpacacore::vendor::synscan::SynScanVersion::Auto);
    CHECK_THROWS_AS(alpacacore::vendor::bisque::seams_for_testing(*other), std::bad_cast);
}
#endif

// ── #4012: a stop the driver still owes outlives its session, and a refused retarget changes nothing ─────────────

namespace {

using BisqueLedger = std::vector<std::string>;

// Steps the clock until Slewing raises a failure that names `part`.
bool fails_with(ClockedBisque& rig, std::string_view part) {
    return advance_until(
        rig.clock, [&] { return contains(slewing_failure(*rig.driver), part); }, 100,
        std::chrono::milliseconds(500));  // two still reads fit in one 1 s round of a stop check
}

// Connects again: `first` went out before any other motion command or query and once only, Slewing reads true until the
// stop is verified, and a later Connect sends no stop.
void check_connect_sends_first(ClockedBisque& rig, BisqueLedger first) {
    const auto before = rig.mount.ledger().size();
    rig.connect();
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
    first.emplace_back("IsParked");
    CHECK(ledger_since(rig.mount, before) == first);
    rig.driver->set_connected(false);
    const auto verified = rig.mount.ledger().size();
    rig.connect();
    CHECK(ledger_since(rig.mount, verified) == BisqueLedger{"IsParked"});
}

// Ends the session while the next `command` waits for its reply, which is `reply` ("" for none).
struct DisconnectDuring {
    ClockedBisque& rig;
    std::mutex mutex;
    std::future<void> disconnected;  // under mutex
    DisconnectDuring(ClockedBisque& r, const char* command, std::string reply) : rig(r) {
        rig.set_edit([this, command, reply = std::move(reply)](const std::string& sent, const std::string& answer) {
            std::lock_guard<std::mutex> lock(mutex);
            if (!has_text(sent, command) || disconnected.valid()) return answer;
            disconnected = alpacacore::test::async_running([this] { rig.driver->set_connected(false); });
            // The state is cleared; the socket close waits for this exchange.
            (void)alpacacore::test::wait_until([&] { return !rig.driver->get_connected(); });
            return reply;
        });
    }
    void finish() {
        std::lock_guard<std::mutex> lock(mutex);
        REQUIRE(disconnected.valid());
        REQUIRE_NOTHROW(disconnected.get());
    }
    ~DisconnectDuring() { rig.set_edit(nullptr); }
    DisconnectDuring(const DisconnectDuring&) = delete;
    DisconnectDuring& operator=(const DisconnectDuring&) = delete;
};

// A slew whose first stop did not verify: the next one is due 10 s later, and the driver still owes it.
struct OwedSlewStop : ClockedBisque {
    OwedSlewStop() {
        mount.slew_polls_needed = 100000;
        mount.ignore_aborts = 3;
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
        clock.advance(std::chrono::seconds(301));
        poll_now(*driver);
        REQUIRE(fails_with(*this, "stopping it failed"));
        REQUIRE(mount.abort_commands.load() == 3);
    }
};

constexpr const char* kTheSkyXOk = "|No error. Error = 0.OK#";
constexpr const char* kTheSkyXRefusal = "|No error. Error = 1.refused#";

}  // namespace

TEST_CASE("Bisque owed stop - a disconnect before the next stop of a slew leaves Abort() to the next connect (#4012)",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    SECTION("a slew past 300 s") {
        OwedSlewStop rig;
        rig.driver->set_connected(false);
        check_connect_sends_first(rig, {"Abort"});
    }
    SECTION("a slew TheSkyX did not confirm") {
        ClockedBisque rig;
        rig.mount.slew_polls_needed = 100000;
        rig.mount.ignore_aborts = 3;
        rig.mount.drop_slew_reply = true;
        CHECK_THROWS(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(fails_with(rig, "stopping it failed"));
        rig.driver->set_connected(false);
        check_connect_sends_first(rig, {"Abort"});
    }
    SECTION("a slew in flight that the driver did not stop goes on") {
        ClockedBisque rig;
        rig.mount.slew_polls_needed = 100000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        rig.driver->set_connected(false);
        rig.connect();
        CHECK(rig.mount.abort_commands.load() == 0);
        CHECK(rig.mount.slewing.load());
    }
}

TEST_CASE("Bisque owed stop - a session that ends while a Park or FindHome deadline stop verifies leaves it (#4012)",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    const bool park = GENERATE(true, false);
    const bool lost = GENERATE(false, true);
    CAPTURE(park, lost);
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.mount.find_home_ms = 600000;
    rig.mount.abort_ends_park = true;
    rig.mount.ignore_aborts = 1;
    REQUIRE_NOTHROW(park ? rig.driver->park() : rig.driver->find_home());
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.abort_commands.load() == 1; }));
    REQUIRE(slewing_failure(*rig.driver).empty());  // the stop has no verdict yet
    if (lost) {
        REQUIRE(rig.server.drop_connections());
        poll_now(*rig.driver);
        REQUIRE_FALSE(rig.driver->get_connected());
    } else {
        rig.driver->set_connected(false);
    }
    check_connect_sends_first(rig, {"Abort"});
}

// The driver's own stop of the Park is the one that is due again, 10 s later, not one after the time a Park may take.
TEST_CASE(
    "Bisque owed stop - an AbortSlew that fails while a Park's deadline stop verifies hands that stop back (#4012)",
    "[bisque][telescope][goto-safety][park][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    rig.mount.abort_ends_park = true;
    rig.mount.ignore_aborts = 1;
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.abort_commands.load() == 1; }));
    rig.mount.fail_abort = true;
    CHECK_THROWS(rig.driver->abort_slew());
    REQUIRE(fails_with(rig, alpacacore::util::kStopNotVerifiedText));  // its check sent the stop twice more
    REQUIRE(rig.mount.abort_commands.load() == 4);
    rig.mount.fail_abort = false;
    rig.clock.advance(std::chrono::seconds(11));
    poll_now(*rig.driver);
    REQUIRE(fails_with(rig, "Park timed out after 300 seconds; the driver stopped the mount"));
    CHECK(rig.mount.abort_commands.load() == 5);
}

TEST_CASE("Bisque owed stop - a disconnect during an AbortSlew that fails leaves its stops to the next connect (#4012)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock][link-lost]") {
    const bool jog = GENERATE(false, true);
    const bool before_the_send = GENERATE(false, true);  // else TheSkyX refuses the Abort()
    CAPTURE(jog, before_the_send);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(jog ? rig.driver->move_axis(0, kJogRate) : rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.fail_abort = !before_the_send;
    auto& seams = alpacacore::vendor::bisque::seams_for_testing(*rig.driver);
    const auto disconnect = [&] { rig.driver->set_connected(false); };  // AbortSlew has cleared the motion flags
    before_the_send ? seams.stopping.set(disconnect) : seams.stop_sent.set(disconnect);
    CHECK_THROWS(rig.driver->abort_slew());
    seams.stopping.set(nullptr);
    seams.stop_sent.set(nullptr);
    rig.mount.fail_abort = false;
    CHECK(rig.mount.move_stops.load() == 0);
    check_connect_sends_first(rig, {jog ? "MoveStop" : "Abort"});
}

TEST_CASE(
    "Bisque owed stop - a disconnect during a slew TheSkyX does not take keeps the stop of the slew before (#4012)",
    "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    const bool refused = GENERATE(true, false);  // else no reply
    CAPTURE(refused);
    OwedSlewStop rig;
    DisconnectDuring disconnect(rig, "SlewToRaDec", refused ? kTheSkyXRefusal : "");
    CHECK_THROWS(rig.driver->slew_to_coordinates_async(6.5, 10.0));
    disconnect.finish();
    check_connect_sends_first(rig, {"Abort"});
}

// The stop was the replaced slew's: at the next connect it would end the Park or FindHome the client started since.
TEST_CASE("Bisque owed stop - a Park or FindHome TheSkyX takes during a disconnect gets no Abort() (#4012)",
          "[bisque][telescope][goto-safety][park][taskclock][link-lost]") {
    const bool park = GENERATE(true, false);
    CAPTURE(park);
    OwedSlewStop rig;
    rig.mount.find_home_ms = 600000;
    DisconnectDuring disconnect(rig, park ? "ParkAndDoNotDisconnect" : "FindHome", kTheSkyXOk);
    REQUIRE_NOTHROW(park ? rig.driver->park() : rig.driver->find_home());
    REQUIRE(alpacacore::test::wait_until([&] {
        std::lock_guard<std::mutex> lock(disconnect.mutex);
        return disconnect.disconnected.valid();
    }));
    disconnect.finish();
    rig.connect();
    CHECK(rig.mount.abort_commands.load() == 3);
    CHECK_FALSE(rig.driver->get_slewing());
}

namespace {

enum class Motion { Slew, Park, FindHome, MoveAxis };

// A motion command that TheSkyX refuses, up to its outcome (FindHome's is on its body).
void send_refused(ClockedBisque& rig, Motion motion) {
    rig.mount.reject_slew = true;
    rig.mount.reject_park = true;
    rig.mount.fail_find_home = 1;
    switch (motion) {
        case Motion::Slew:
            CHECK_THROWS(rig.driver->slew_to_coordinates_async(6.5, 10.0));
            break;
        case Motion::Park:
            CHECK_THROWS(rig.driver->park());
            break;
        case Motion::FindHome:
            REQUIRE_NOTHROW(rig.driver->find_home());
            REQUIRE(alpacacore::test::wait_until(
                [&] { return contains(slewing_failure(*rig.driver), "FindHome failed"); }));
            break;
        case Motion::MoveAxis:
            rig.set_edit([](const std::string& sent, const std::string& answer) {
                return has_text(sent, "DoCommand(9,") ? kTheSkyXRefusal : answer;
            });
            CHECK_THROWS(rig.driver->move_axis(0, kJogRate));
            rig.set_edit(nullptr);
            break;
    }
}

// The stop that is owed goes out again, once, and works.
void check_stop_goes_out(ClockedBisque& rig, int aborts) {
    poll_now(*rig.driver);
    REQUIRE(advance_until(
        rig.clock, [&] { return rig.mount.abort_commands.load() == aborts; }, 60,
        std::chrono::milliseconds(500)));  // two still reads fit in one 1 s round of a stop check
    rig.settle_slew_stop();                // it verifies
    rig.clock.advance(std::chrono::seconds(11));
    poll_now(*rig.driver);
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.abort_commands.load() == aborts);
}

// A Park or FindHome past its 300 s whose first stop the mount ignored; the stop check still runs.
struct OverrunMotion : ClockedBisque {
    explicit OverrunMotion(bool park) {
        mount.park_polls_needed = 100000;
        mount.find_home_ms = 600000;
        mount.abort_ends_park = true;
        mount.ignore_aborts = 1;
        REQUIRE_NOTHROW(park ? driver->park() : driver->find_home());
        REQUIRE(advance_until(clock, [&] { return mount.abort_commands.load() == 1; }));
    }
};

}  // namespace

// The rule: a stop that is owed ends when it verifies or when TheSkyX takes a new motion.
TEST_CASE("Bisque owed stop - a motion command TheSkyX refuses leaves the stop of an AbortSlew owed (#4012)",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    const auto motion = GENERATE(Motion::Slew, Motion::Park, Motion::FindHome, Motion::MoveAxis);
    const bool disconnect = GENERATE(false, true);
    CAPTURE(static_cast<int>(motion), disconnect);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 1;
    rig.abort();
    send_refused(rig, motion);
    REQUIRE(rig.mount.slewing.load());
    if (disconnect) {
        rig.driver->set_connected(false);
        check_connect_sends_first(rig, {"Abort"});
    } else {
        check_stop_goes_out(rig, 2);
    }
    CHECK_FALSE(rig.mount.slewing.load());
}

TEST_CASE("Bisque owed stop - a disconnect during a refused motion command keeps the stop of an AbortSlew (#4012)",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    const bool park = GENERATE(false, true);
    CAPTURE(park);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 1;
    rig.abort();
    DisconnectDuring disconnect(rig, park ? "ParkAndDoNotDisconnect" : "SlewToRaDec", kTheSkyXRefusal);
    send_refused(rig, park ? Motion::Park : Motion::Slew);
    disconnect.finish();
    check_connect_sends_first(rig, {"Abort"});
}

TEST_CASE("Bisque owed stop - a slew TheSkyX takes ends the stop of the AbortSlew before it (#4012)",
          "[bisque][telescope][goto-safety][slew][taskclock][link-lost]") {
    const bool disconnect = GENERATE(false, true);
    CAPTURE(disconnect);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 1;
    rig.abort();
    if (disconnect) {
        DisconnectDuring during(rig, "SlewToRaDec", kTheSkyXOk);
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.5, 10.0));
        during.finish();
        rig.connect();
    } else {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.5, 10.0));
        rig.advance_caps(std::chrono::seconds(10));
        CHECK(rig.driver->get_slewing());
    }
    CHECK(rig.mount.abort_commands.load() == 1);
    CHECK(rig.mount.slewing.load());
}

namespace {

// Steps the clock until PulseGuide is accepted.
bool guides_again(ClockedBisque& rig) {
    return advance_until(
        rig.clock, [&] { return alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(0, 100); }) == 0; }, 60,
        std::chrono::milliseconds(500));
}

}  // namespace

// "Stop all" on a hand control is AbortSlew, then MoveAxis 0 on both axes.
TEST_CASE("Bisque owed stop - a MoveAxis stop leaves the Abort() of an AbortSlew or a reconnect owed (#4012)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock][link-lost]") {
    const bool relink = GENERATE(false, true);
    const bool disconnect = GENERATE(false, true);
    CAPTURE(relink, disconnect);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 1;
    if (relink) {
        REQUIRE(rig.server.drop_connections());
        poll_now(*rig.driver);
        rig.connect();
    } else {
        rig.abort();
    }
    REQUIRE(rig.mount.abort_commands.load() == 1);
    std::atomic<int> read_slewing{0};
    rig.mount.on_stop = [&] { read_slewing += rig.driver->get_slewing() ? 1 : 0; };  // DoCommand(10) is on the wire
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.0));
    rig.mount.on_stop = nullptr;
    CHECK(read_slewing.load() == 2);
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.mount.slewing.load());
    if (disconnect) {
        rig.driver->set_connected(false);
        check_connect_sends_first(rig, {"Abort"});
    } else {
        check_stop_goes_out(rig, 2);
        CHECK(slewing_failure(*rig.driver).empty());
        CHECK_FALSE(rig.driver->get_slewing());
    }
    CHECK_FALSE(rig.mount.slewing.load());
}

TEST_CASE("Bisque owed stop - MoveAxis stops sent every 500 ms do not put off the Abort() still owed (#4012)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 1;
    rig.abort();
    for (int i = 0; i < 20 && rig.mount.slewing.load(); ++i) {
        REQUIRE_NOTHROW(rig.driver->move_axis(i % 2, 0.0));
        REQUIRE(rig.clock.wait_for_quiescent(std::chrono::seconds(5)));  // a new check would wait on the clock too
        rig.clock.advance(std::chrono::milliseconds(500));
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
    CHECK_FALSE(rig.mount.slewing.load());
    CHECK(rig.mount.abort_commands.load() == 2);
}

// A MoveAxis does not end a GOTO. The Abort() that is owed waits for the end of the jog, so it does not cut the jog.
TEST_CASE("Bisque owed stop - the Abort() of an AbortSlew waits for the end of a MoveAxis TheSkyX takes (#4012)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock][link-lost]") {
    const bool failed = GENERATE(false, true);  // TheSkyX refuses the first Abort(), else the mount ignores it
    CAPTURE(failed);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.fail_abort = failed;
    rig.mount.ignore_aborts = 1;
    const auto starts = rig.clock.task_start_count();
    CHECK((alpacacore::test::error_code_of([&] { rig.driver->abort_slew(); }) != 0) == failed);
    rig.wait_for_bodies(starts);
    const int aborts = rig.mount.abort_commands.load();
    rig.mount.fail_abort = false;
    rig.mount.ignore_aborts = 0;
    rig.move(0, kJogRate);
    rig.move(1, kJogRate);
    rig.advance_caps(std::chrono::seconds(11));
    REQUIRE(rig.mount.abort_commands.load() == aborts);
    CHECK(rig.driver->get_slewing());
    REQUIRE(rig.mount.slewing.load());

    SECTION("MoveAxis 0") {
        rig.stop(0);
        check_stop_goes_out(rig, aborts + 1);
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("the 60 s cap") {
        rig.advance_caps(std::chrono::seconds(50));
        check_stop_goes_out(rig, aborts + 1);
        CHECK(contains(slewing_failure(*rig.driver), "MoveAxis on axis"));
        CHECK(guides_again(rig));  // the jogs ended too
    }
    SECTION("a slew, Park or FindHome that TheSkyX refuses") {
        const auto motion = GENERATE(Motion::Slew, Motion::Park, Motion::FindHome);
        CAPTURE(static_cast<int>(motion));
        send_refused(rig, motion);
        check_stop_goes_out(rig, aborts + 1);
    }
    SECTION("a slew that TheSkyX takes ends it") {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.5, 10.0));
        rig.advance_caps(std::chrono::seconds(11));
        CHECK(rig.mount.abort_commands.load() == aborts);
        return;
    }
    SECTION("Disconnect") {
        rig.driver->set_connected(false);
        check_connect_sends_first(rig, {"Abort"});
    }
    CHECK_FALSE(rig.mount.slewing.load());
}

// The usual case: the Abort() worked, and the client starts a MoveAxis before the stop check has seen it.
TEST_CASE("Bisque owed stop - after a MoveAxis cap the check verifies an Abort() that worked (#4012)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.abort();
    rig.mount.slew_polls_needed = 0;
    rig.move(0, kJogRate);
    rig.advance_caps(std::chrono::seconds(61));
    CHECK(contains(slewing_failure(*rig.driver), "the driver stopped both axes"));
    CHECK(guides_again(rig));  // refused while a stop is owed to a slew
    CHECK(rig.mount.abort_commands.load() == 1);
}

// The check that takes the owed Abort() over after a failed cap stop sends DoCommand(10) too, whichever axis still
// jogs.
TEST_CASE("Bisque owed stop - after a cap stop that failed the check stops the jog again with the Abort() (#4012)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 1;
    rig.abort();
    rig.move(axis, kJogRate);
    rig.clock.advance(std::chrono::seconds(58));
    REQUIRE(fails_with(rig, "the stop failed"));
    REQUIRE(advance_until(
        rig.clock, [&] { return rig.mount.abort_commands.load() == 2; }, 60, std::chrono::milliseconds(500)));
    rig.advance_caps(std::chrono::seconds(0));
    CHECK(rig.mount.move_stops.load() == 4);  // the cap's three, then the check's
    CHECK_FALSE(rig.mount.slewing.load());
}

// The cap's body starts the check that waited for its jog with no initiator lock held, so a client's whole AbortSlew,
// with the start of its own check, can run first. The older check must not take the place of the newer one, which alone
// ends the record that refuses PulseGuide.
TEST_CASE("Bisque owed stop - an AbortSlew before a MoveAxis cap starts the owed check keeps its own check (#4057)",
          "[bisque][telescope][unit][goto-safety][moveaxis][pulseguiding][taskclock][issue4057]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.abort();
    rig.mount.slew_polls_needed = 0;
    rig.move(0, kJogRate);  // the check of the Abort() waits for the end of this jog
    std::atomic<bool> stopped{false};
    std::atomic<int> stop_code{-1};
    auto& seam = alpacacore::vendor::bisque::seams_for_testing(*rig.driver).abort_verify;
    seam.set([&](const char* where) {
        if (std::string_view(where) != "before_start" || stopped.exchange(true)) return;  // the client's own check
        stop_code = alpacacore::test::worker_code_of([&] { rig.driver->abort_slew(); });
    });
    rig.advance_caps(std::chrono::seconds(61));  // the cap's stop verifies, and its body starts the owed check
    seam.set({});
    REQUIRE(stop_code.load() == 0);
    CHECK(rig.mount.move_stops.load() == 1);
    CHECK(rig.mount.abort_commands.load() == 2);
    CHECK(guides_again(rig));
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque owed stop - a cap leaves the owed Abort() to a MoveAxis the client started since (#4012)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock]") {
    const bool worked = GENERATE(true, false);  // the first Abort(), so the cap's stop verifies too
    CAPTURE(worked);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = worked ? 0 : 1;
    rig.abort();
    if (worked) rig.mount.slew_polls_needed = 0;
    rig.move(0, kJogRate);
    rig.clock.advance(std::chrono::seconds(58));
    const int last_stop = worked ? 1 : 3;
    REQUIRE(advance_until(
        rig.clock, [&] { return rig.mount.move_stops.load() == last_stop; }, 60, std::chrono::milliseconds(500)));
    rig.move(1, kJogRate);
    const auto starts = rig.clock.task_start_count();
    REQUIRE(fails_with(rig, worked ? "the driver stopped both axes" : "the stop failed"));
    CHECK_FALSE(rig.clock.wait_for_started_tasks(starts, 1, std::chrono::milliseconds(200)));  // no stop check
    rig.mount.drift_ra_step_hours = 0.01;  // the jog moves the mount
    rig.advance_caps(std::chrono::seconds(11));
    CHECK(rig.mount.abort_commands.load() == 1);
    rig.mount.drift_ra_step_hours = 0.0;
    rig.stop(1);
    if (!worked) check_stop_goes_out(rig, 2);
    CHECK_FALSE(rig.mount.slewing.load());
}

// The poll may see the link go down at any time: here between the cap's failed stop and the Abort() that follows it.
TEST_CASE(
    "Bisque owed stop - a link lost as a MoveAxis cap's stop fails leaves the Abort() to the next connect (#4012)",
    "[bisque][telescope][goto-safety][moveaxis][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 1;
    rig.abort();
    rig.move(0, kJogRate);
    std::atomic<bool> lost{false};
    std::atomic<std::size_t> starts{0};
    const auto previous = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel, std::string_view component, std::string_view message) {
            if (component != "Bisque" || message.find("the stop failed") == std::string_view::npos || lost) return;
            rig.server.drop_connections();
            starts = rig.clock.task_start_count();
            try {
                static_cast<void>(alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().is_slew_complete());
            } catch (const std::exception&) {
                lost = true;
            }
        });
    rig.clock.advance(std::chrono::seconds(61));
    const bool dropped = advance_until(rig.clock, [&] { return lost.load(); });
    alpacacore::logging::set_log_sink(previous);
    REQUIRE(dropped);
    REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(rig.clock.task_start_count() == starts.load());  // no stop check on a link that is gone
    REQUIRE_FALSE(rig.driver->get_connected());
    REQUIRE(rig.mount.abort_commands.load() == 1);
    check_connect_sends_first(rig, {"Abort", "MoveStop"});
    CHECK_FALSE(rig.mount.slewing.load());
}

TEST_CASE("Bisque owed stop - no Abort() goes out for an earlier motion while a MoveAxis TheSkyX takes runs (#4012)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock]") {
    const auto jog_goes_on = [](ClockedBisque& rig, int aborts) {
        poll_now(*rig.driver);
        rig.advance_caps(std::chrono::seconds(11));
        CHECK(rig.mount.abort_commands.load() == aborts);
        CHECK(slewing_failure(*rig.driver).empty());
        CHECK(rig.driver->get_slewing());
    };
    SECTION("an AbortSlew that took over the driver's own stop of a slew") {
        OwedSlewStop rig;
        rig.mount.ignore_aborts = 1;
        rig.abort();
        rig.move(0, kJogRate);
        jog_goes_on(rig, 4);
    }
    SECTION("the deadline stop of a FindHome, with a status poll while the command is on the wire") {
        OverrunMotion rig(/*park=*/false);
        poll_now(*rig.driver);  // a fresh frame: the MoveAxis drops the next one
        std::future<void> poll;
        rig.mount.on_move_start = [&] {
            poll = alpacacore::test::async_running([&] { poll_now(*rig.driver); });
            // The poll starts a stop that is due before it waits for the wire.
            static_cast<void>(poll.wait_for(std::chrono::milliseconds(100)));
        };
        REQUIRE_NOTHROW(rig.driver->move_axis(0, kJogRate));
        poll.get();
        jog_goes_on(rig, 1);
    }
}

TEST_CASE("Bisque owed stop - a command that starts no motion leaves the deadline stop of a Park or FindHome (#4012)",
          "[bisque][telescope][goto-safety][park][taskclock][link-lost]") {
    struct Case {
        const char* name;
        bool park;
        std::function<void(ClockedBisque&)> send;
    };
    const auto refused = [](Motion motion) { return [motion](ClockedBisque& rig) { send_refused(rig, motion); }; };
    const std::vector<Case> cases{
        {"Park, a refused Park", true, refused(Motion::Park)},
        {"Park, Unpark", true, [](ClockedBisque& rig) { REQUIRE_NOTHROW(rig.driver->unpark()); }},
        {"FindHome, a refused slew", false, refused(Motion::Slew)},
        {"FindHome, a refused Park", false, refused(Motion::Park)},
        {"FindHome, a refused FindHome", false, refused(Motion::FindHome)},
        {"FindHome, a refused MoveAxis", false, refused(Motion::MoveAxis)},
        {"FindHome, a MoveAxis stop", false,
         [](ClockedBisque& rig) { REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0)); }},
    };
    const auto index = GENERATE(range(0, 7));
    const Case& test = cases.at(static_cast<std::size_t>(index));
    CAPTURE(test.name);
    OverrunMotion rig(test.park);
    test.send(rig);
    SECTION("the stop goes out again, and the Park or FindHome raises its own failure") {
        check_stop_goes_out(rig, 2);
        CHECK(fails_with(rig, test.park ? "Park timed out after 300 seconds" : "FindHome timed out after 300 s"));
        std::string failure;
        CHECK(alpacacore::test::error_code_of(
                  [&] { (void)(test.park ? rig.driver->get_at_park() : rig.driver->get_at_home()); }, &failure) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(contains(failure, test.park ? "Park timed out after 300 seconds" : "FindHome timed out after 300 s"));
    }
    SECTION("a disconnect leaves it to the next connect") {
        rig.driver->set_connected(false);
        check_connect_sends_first(rig, {"Abort"});
    }
}

TEST_CASE("Bisque owed stop - after an Unpark the mount still counts as moving, and AbortSlew stops it (#4012)",
          "[bisque][telescope][goto-safety][park][taskclock]") {
    OverrunMotion rig(/*park=*/true);
    REQUIRE_NOTHROW(rig.driver->unpark());
    CHECK(rig.driver->get_slewing());
    alpacacore::test::require_alpaca_error([&] { rig.driver->pulse_guide(0, 100); },
                                           alpacacore::AlpacaError::InvalidOperation);
    rig.abort();
    poll_now(*rig.driver);  // the check has the stop: the poll does not start the driver's own beside it
    CHECK(alpacacore::test::slewing_ends_verified(*rig.driver, rig.clock));
    CHECK(rig.mount.abort_commands.load() == 2);
}

// The connect waits for the answer that the command has not applied yet: only that command knows what is still owed.
TEST_CASE("Bisque owed stop - a connect waits for the outcome of the command its disconnect overtook (#4012)",
          "[bisque][telescope][goto-safety][park][taskclock][link-lost]") {
    const bool park = GENERATE(false, true);  // a Park that TheSkyX takes, else a slew that it refuses
    CAPTURE(park);
    OwedSlewStop rig;
    rig.mount.reject_slew = true;
    alpacacore::test::Latch answered;
    auto& seams = alpacacore::vendor::bisque::seams_for_testing(*rig.driver);
    seams.motion_answered.set([&] { answered.block(); });
    auto command = alpacacore::test::async_running([&] {
        return alpacacore::test::worker_code_of(
            [&] { park ? rig.driver->park() : rig.driver->slew_to_coordinates_async(6.5, 10.0); });
    });
    const bool held = answered.wait_entered();
    rig.driver->set_connected(false);
    const auto before = rig.mount.ledger().size();
    auto connect = alpacacore::test::async_running(
        [&] { return alpacacore::test::worker_code_of([&] { rig.driver->set_connected(true); }); });
    const bool early = connect.wait_for(std::chrono::milliseconds(200)) == std::future_status::ready;
    answered.release();
    CHECK(connect.get() == 0);
    CHECK((command.get() == 0) == park);
    seams.motion_answered.set(nullptr);
    CHECK(held);
    CHECK_FALSE(early);
    CHECK(ledger_since(rig.mount, before) == (park ? BisqueLedger{"IsParked"} : BisqueLedger{"Abort", "IsParked"}));
}

TEST_CASE("Bisque owed stop - a start with no reply keeps the stop the driver owed before it (#4012)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    SECTION("a slew after a MoveAxis stop: DoCommand(10) goes out again beside Abort()") {
        rig.move(0, kJogRate);
        rig.stop(0);
        REQUIRE(rig.mount.move_stops.load() == 1);
        rig.mount.drop_slew_reply = true;
        CHECK_THROWS(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(fails_with(rig, "the driver stopped the mount"));
        // The jog's stop has a check of its own, which may be a step behind the slew's.
        CHECK(advance_until(rig.clock, [&] { return rig.mount.move_stops.load() == 2; }));
        rig.advance_caps(std::chrono::seconds(0));
        CHECK(rig.mount.move_stops.load() == 2);
        CHECK(rig.mount.abort_commands.load() == 1);
    }
    SECTION("a MoveAxis after an AbortSlew: Abort() goes out again") {
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        rig.mount.ignore_aborts = 1;
        rig.abort();
        rig.set_edit([](const std::string& sent, const std::string& answer) {
            return has_text(sent, "DoCommand(9,") ? std::string() : answer;
        });
        CHECK_THROWS(rig.driver->move_axis(0, kJogRate));
        CHECK(advance_until(rig.clock, [&] { return !rig.mount.slewing.load(); }));
        CHECK(rig.mount.abort_commands.load() == 2);
    }
}

TEST_CASE("Bisque owed stop - an AbortSlew that three stops did not verify is not given up (#4012)",
          "[bisque][telescope][goto-safety][taskclock][link-lost]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    rig.mount.ignore_aborts = 3;
    rig.abort();
    REQUIRE(fails_with(rig, alpacacore::util::kStopNotVerifiedText));
    REQUIRE(rig.mount.abort_commands.load() == 3);
    SECTION("the next stop goes out 10 s later") {
        rig.clock.advance(std::chrono::seconds(11));
        poll_now(*rig.driver);
        CHECK(fails_with(rig, "The stop of the motion did not verify; the driver stopped the mount"));
        CHECK(rig.mount.abort_commands.load() == 4);
    }
    SECTION("a disconnect leaves it to the next connect") {
        rig.driver->set_connected(false);
        check_connect_sends_first(rig, {"Abort"});
    }
}

TEST_CASE("Bisque refused retarget - the slew in flight lands on its own target, with no error (#4012)",
          "[bisque][telescope][goto-safety][slew][taskclock]") {
    const bool sync = GENERATE(false, true);
    CAPTURE(sync);
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    rig.clock.advance(std::chrono::seconds(20));
    rig.mount.reject_slew = true;
    CHECK_THROWS(sync ? rig.driver->slew_to_coordinates(14.0, -30.0)
                      : rig.driver->slew_to_coordinates_async(14.0, -30.0));
    CHECK(rig.driver->get_slewing());
    rig.mount.ra_hours = 6.0;
    rig.mount.dec_degrees = 25.0;
    rig.mount.slew_polls_needed = 0;
    for (int i = 0; i < 2; ++i) {
        poll_now(*rig.driver);
        rig.clock.advance(std::chrono::seconds(1));
    }
    CHECK(slewing_failure(*rig.driver).empty());
    CHECK_FALSE(rig.driver->get_slewing());
}

TEST_CASE("Bisque refused retarget - the slew in flight keeps its first 300 s limit, and its one stop (#4012)",
          "[bisque][telescope][goto-safety][slew][taskclock]") {
    ClockedBisque rig;
    rig.mount.slew_polls_needed = 100000;
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
    const auto refuse_retarget = [&] {
        rig.mount.reject_slew = true;
        CHECK_THROWS(rig.driver->slew_to_coordinates_async(14.0, -30.0));
        rig.mount.reject_slew = false;
    };
    rig.clock.advance(std::chrono::seconds(200));
    refuse_retarget();
    rig.clock.advance(std::chrono::seconds(99));
    poll_now(*rig.driver);
    CHECK(rig.mount.abort_commands.load() == 0);
    rig.clock.advance(std::chrono::seconds(2));
    SECTION("the stop goes out at 300 s and names the limit") {
        poll_now(*rig.driver);
        CHECK(fails_with(rig, "The slew did not end within 300 s; the driver stopped the mount"));
        CHECK(rig.mount.abort_commands.load() == 1);
    }
    SECTION("a stop that could not start, and sent its one Abort(), is not sent again") {
        auto& seams = alpacacore::vendor::bisque::seams_for_testing(*rig.driver);
        seams.slew_stop_spawn.set([](std::function<void()>) -> std::thread { throw std::runtime_error("no thread"); });
        rig.mount.ignore_aborts = 1;
        poll_now(*rig.driver);
        seams.slew_stop_spawn.set({});
        REQUIRE(rig.mount.abort_commands.load() == 1);
        refuse_retarget();
        poll_now(*rig.driver);
        rig.advance_caps(std::chrono::seconds(0));
        CHECK(rig.mount.abort_commands.load() == 1);
    }
}

// #2719: a "complete" read early in a slew is judged by where and when that slew started, not the refused one.
TEST_CASE("Bisque refused retarget - the slew in flight keeps its start for the early landing check (#4012)",
          "[bisque][telescope][hold-window][goto-safety][slew][taskclock]") {
    ClockedBisque rig;  // the fake starts at RA 5.5 h, Dec 20 deg and reports every slew complete at once
    const auto refuse_retarget = [&] {
        rig.mount.reject_slew = true;
        CHECK_THROWS(rig.driver->slew_to_coordinates_async(14.0, -30.0));
        rig.mount.reject_slew = false;
    };
    const auto two_polls = [&] {
        for (int i = 0; i < 2; ++i) {
            rig.clock.advance(std::chrono::seconds(1));
            poll_now(*rig.driver);
        }
    };
    SECTION("the start position: a short slew that left it lands before 8 s") {
        rig.mount.slew_polls_needed = 1000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0 + 480.0 / 3600.0));
        refuse_retarget();
        rig.mount.slew_polls_needed = 0;
        rig.mount.dec_degrees = 20.0 + 360.0 / 3600.0;
        two_polls();
        CHECK(slewing_failure(*rig.driver).empty());
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("the start time: a far miss is raised once the slew is 8 s old") {
        rig.mount.slew_polls_needed = 1000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
        rig.clock.advance(std::chrono::seconds(7));
        refuse_retarget();
        rig.mount.slew_polls_needed = 0;
        two_polls();
        rig.clock.advance(std::chrono::seconds(1));
        poll_now(*rig.driver);
        CHECK(contains(slewing_failure(*rig.driver), "arcsec from its target"));
    }
    SECTION("no frame shows where an earlier slew came to rest: the start of the next slew stays unknown") {
        rig.mount.slew_polls_needed = 1000;
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0));
        rig.mount.ra_hours = 5.75;  // the last frame shows the slew on its way
        rig.mount.dec_degrees = 22.5;
        rig.clock.advance(std::chrono::seconds(9));
        poll_now(*rig.driver);
        rig.mount.ra_hours = 6.0;
        rig.mount.dec_degrees = 25.0;
        rig.mount.slew_polls_needed = 0;
        refuse_retarget();  // its guard sees the earlier slew landed
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(6.0, 25.0 + 4.0 / 60.0));
        two_polls();
        CHECK(slewing_failure(*rig.driver).empty());
        CHECK(rig.driver->get_slewing());
    }
}

// ── #4049: a Park or FindHome that goes on keeps its record ─────────────────────────────────────────────────────
// Fake-only: what TheSkyX does with a FindHome when it gets one of these commands was not checked on hardware.
namespace {

const char* const kHomeStoppedShort = "FindHome: the mount stopped within 5 s of another command";

// A FindHome (or a Park) TheSkyX took and that runs until the case ends it. Returns once its body waits on the clock
// after its first poll.
void start_long_home(ClockedBisque& rig) {
    rig.mount.find_home_ms = 100000000;
    const auto before = rig.clock.wait_count();
    REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(rig.clock.wait_for_wait_count(before + 1, std::chrono::seconds(5)));
}

void start_long_park(ClockedBisque& rig) {
    rig.mount.park_polls_needed = 100000;
    const auto before = rig.clock.wait_count();
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(rig.clock.wait_for_wait_count(before + 1, std::chrono::seconds(5)));
}

// Steps the clock until `seconds` have passed since the connect.
void run_to(ClockedBisque& rig, int seconds) {
    REQUIRE(advance_until(rig.clock, [&] { return rig.virtual_elapsed() >= std::chrono::seconds(seconds); }));
}

// Lets `seconds` pass in the 250 ms steps a verified stop reads in, whether or not a driver body waits on the clock.
void let_pass(ClockedBisque& rig, int seconds) {
    for (int i = 0; i < 4 * seconds; ++i) {
        rig.clock.advance(std::chrono::milliseconds(250));
        REQUIRE(rig.clock.wait_for_woken_settled(std::chrono::seconds(5)));
    }
}

// Slewing says that the mount moves: it reads true, or it raises the AbortSlew that failed (#3921).
bool reports_motion(ClockedBisque& rig) {
    const std::string failure = slewing_failure(*rig.driver);
    return failure.empty() ? rig.driver->get_slewing()
                           : (contains(failure, "AbortSlew") || contains(failure, "Abort refused"));
}

// The motion started at the connect has its own 300 s limit still: no stop at 299 s, and one just after 300 s.
void check_first_time_limit(ClockedBisque& rig, const char* text) {
    const int before = rig.mount.abort_commands.load();
    run_to(rig, 298);
    CHECK(rig.mount.abort_commands.load() == before);
    CHECK(reports_motion(rig));
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.abort_commands.load() > before; }, 10));
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }, 40, std::chrono::milliseconds(250)));
    CHECK(contains(slewing_failure(*rig.driver), text));
}

}  // namespace

TEST_CASE("Bisque FindHome - Tracking or Unpark during the home leaves Slewing true and AtHome true at its end (#4049)",
          "[bisque][telescope][findhome][taskclock]") {
    ClockedBisque rig;
    const int command = GENERATE(0, 1, 2);  // Tracking on, Tracking off, Unpark
    CAPTURE(command);
    start_long_home(rig);
    if (command == 2) {
        REQUIRE_NOTHROW(rig.driver->unpark());
    } else {
        REQUIRE_NOTHROW(rig.driver->set_tracking(command == 0));
    }
    CHECK(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_home());
    require_alpaca_error([&] { rig.driver->pulse_guide(2, 100); }, alpacacore::AlpacaError::InvalidOperation);

    SECTION("the home goes on and ends") {
        run_to(rig, 10);
        CHECK(rig.driver->get_slewing());
        rig.mount.find_home_ms = 0;
        REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 10));
        CHECK(rig.driver->get_at_home());
    }
    SECTION("the home keeps its 300 s limit") {
        check_first_time_limit(rig, "FindHome timed out after 300 seconds; the driver stopped the mount");
    }
}

TEST_CASE("Bisque FindHome - a home that another command may have stopped short raises, and AtHome is not true (#4049)",
          "[bisque][telescope][findhome][taskclock]") {
    ClockedBisque rig;
    const int command = GENERATE(0, 1, 2, 3, 4, 5);  // Tracking on, off, Unpark, and three with no reply
    CAPTURE(command);
    start_long_home(rig);
    // The home runs on until find_home_ms below ends it. An Abort() that ended it here would let the body that takes
    // the home over again raise the failure before Slewing is read.
    rig.mount.ignore_aborts = 1;
    rig.set_edit([](const std::string& sent, const std::string& reply) {
        const bool silent = contains(sent, ".Abort()") || contains(sent, "DoCommand(");
        return silent && !contains(sent, "Pier Side") ? std::string() : reply;
    });
    if (command <= 1) {
        REQUIRE_NOTHROW(rig.driver->set_tracking(command == 0));
    } else if (command == 2) {
        REQUIRE_NOTHROW(rig.driver->unpark());
    } else if (command == 3) {
        CHECK_THROWS_AS(rig.driver->abort_slew(), alpacacore::AlpacaException);
    } else {
        CHECK_THROWS_AS(rig.driver->move_axis(0, command == 4 ? 0.0 : kJogRate), alpacacore::AlpacaException);
    }
    CHECK(reports_motion(rig));
    if (command == 5) {  // the axis may jog, so that MoveAxis owns the mount and the driver stops it (#3905)
        CHECK_FALSE(rig.driver->get_at_home());
        return;
    }
    rig.mount.find_home_ms = 0;  // the mount stopped with the command
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver); }, 10));
    require_alpaca_error([&] { (void)rig.driver->get_at_home(); }, alpacacore::AlpacaError::DriverException);
    CHECK(contains(slewing_failure(*rig.driver), kHomeStoppedShort));
}

TEST_CASE("Bisque FindHome - a command TheSkyX refuses leaves the running home its record (#4049)",
          "[bisque][telescope][findhome][goto-safety][taskclock]") {
    ClockedBisque rig;
    const int command = GENERATE(0, 1, 2, 3, 4, 5, 6);
    CAPTURE(command);
    start_long_home(rig);
    run_to(rig, 100);
    rig.mount.reject_park = true;
    rig.mount.reject_slew = true;
    rig.mount.fail_abort = true;
    rig.mount.fail_move_stop = true;
    rig.mount.fail_find_home = 1;
    rig.set_edit([](const std::string& sent, const std::string& reply) {
        return contains(sent, "DoCommand(9,") ? std::string("|No error. Error = 1.move refused#") : reply;
    });
    const auto refused = [&](const std::function<void()>& call) {
        require_alpaca_error(call, alpacacore::AlpacaError::DriverException);
    };
    if (command == 0) refused([&] { rig.driver->park(); });
    if (command == 1) refused([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); });
    if (command == 2) refused([&] { rig.driver->slew_to_coordinates(5.5, 20.0); });
    if (command == 3) refused([&] { rig.driver->move_axis(1, kJogRate); });
    if (command == 4) refused([&] { rig.driver->move_axis(1, 0.0); });
    if (command == 5) refused([&] { rig.driver->abort_slew(); });
    if (command == 6) {  // FindHome returns at once: its body meets the refusal
        const auto before = rig.clock.wait_count();
        REQUIRE_NOTHROW(rig.driver->find_home());
        REQUIRE(rig.clock.wait_for_wait_count(before + 1, std::chrono::seconds(5)));
        CHECK(rig.mount.find_home_commands.load() == 2);
    }
    CHECK(reports_motion(rig));
    CHECK_FALSE(rig.driver->get_at_home());

    SECTION("AtHome reads true at its end") {
        rig.mount.find_home_ms = 0;
        REQUIRE(advance_until(rig.clock, [&] { return rig.driver->get_at_home(); }, 10));
        CHECK(contains(slewing_failure(*rig.driver), "AbortSlew failed") == (command == 5));
        CHECK((command == 5 || !rig.driver->get_slewing()));
        if (command == 3)
            CHECK_NOTHROW(rig.driver->pulse_guide(0, 100));  // the refused MoveAxis does not hold its axis
    }
    SECTION("the home keeps its 300 s limit") {
        if (command == 5) return;  // the driver goes on with that Abort() (#4012)
        rig.mount.fail_abort = false;
        check_first_time_limit(rig, "FindHome timed out after 300 seconds; the driver stopped the mount");
    }
}

TEST_CASE("Bisque FindHome - a refused command keeps the proof that the home ran on after Tracking (#4049)",
          "[bisque][telescope][findhome][goto-safety][taskclock]") {
    ClockedBisque rig;
    const int command = GENERATE(0, 1, 2, 3);
    CAPTURE(command);
    start_long_home(rig);
    REQUIRE_NOTHROW(rig.driver->set_tracking(false));
    run_to(rig, 100);            // "not complete" reads long after the Tracking write
    rig.mount.find_home_ms = 0;  // at home, and no poll has read it yet
    rig.mount.reject_park = true;
    rig.mount.reject_slew = true;
    rig.mount.fail_abort = true;
    rig.mount.fail_find_home = 1;
    const auto refused = [&](const std::function<void()>& call) {
        require_alpaca_error(call, alpacacore::AlpacaError::DriverException);
    };
    if (command == 0) refused([&] { rig.driver->park(); });
    if (command == 1) refused([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); });
    if (command == 2) refused([&] { rig.driver->abort_slew(); });
    if (command == 3) REQUIRE_NOTHROW(rig.driver->find_home());
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver) || rig.driver->get_at_home(); }, 10));
    CHECK(slewing_failure(*rig.driver).empty() == (command != 2));
    CHECK(rig.driver->get_at_home());
}

TEST_CASE("Bisque Park - a Park or AbortSlew that fails leaves the running Park its record (#4049)",
          "[bisque][telescope][park][goto-safety][taskclock]") {
    ClockedBisque rig;
    const int command = GENERATE(0, 1, 2);  // a refused Park, a refused AbortSlew, a Park with no reply
    CAPTURE(command);
    rig.mount.abort_ends_park = true;
    start_long_park(rig);
    run_to(rig, 100);
    rig.mount.reject_park = command == 0;
    rig.mount.fail_abort = true;
    if (command == 2) {
        rig.set_edit([](const std::string& sent, const std::string& reply) {
            return contains(sent, "ParkAndDoNotDisconnect") ? std::string() : reply;
        });
    }
    require_alpaca_error([&] { command == 1 ? rig.driver->abort_slew() : rig.driver->park(); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(reports_motion(rig));
    CHECK_FALSE(rig.driver->get_at_park());
    require_alpaca_error([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); },
                         alpacacore::AlpacaError::InvalidWhileParked);

    SECTION("AtPark reads true at its end") {
        rig.mount.park_polls_needed = 0;
        REQUIRE(advance_until(rig.clock, [&] { return rig.driver->get_at_park(); }, 10));
        // The Park ended the stop check of the failed AbortSlew: no Abort() goes to a parked mount.
        const int aborts = rig.mount.abort_commands.load();
        let_pass(rig, 20);
        CHECK(rig.mount.abort_commands.load() == aborts);
        CHECK(rig.driver->get_at_park());
        if (command != 1) CHECK_FALSE(rig.driver->get_slewing());  // the failure of the AbortSlew stays
    }
    SECTION("the Park keeps its 300 s limit") {
        if (command == 1) return;  // the driver goes on with that Abort() (#4012)
        rig.mount.fail_abort = false;
        check_first_time_limit(rig, "Park timed out after 300 seconds; the driver stopped the mount");
    }
}

// #3921 beside #4049: the stop check of a refused AbortSlew sends Abort() again. Once TheSkyX takes it, the Park or
// FindHome that went on is over: a mount it stopped short is not at park and not at home.
TEST_CASE("Bisque Park - a resent Abort() that TheSkyX takes ends the Park or FindHome that went on (#4049)",
          "[bisque][telescope][park][findhome][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool home = GENERATE(false, true);
    CAPTURE(home);
    rig.mount.abort_ends_park = true;
    home ? start_long_home(rig) : start_long_park(rig);
    run_to(rig, 100);
    rig.mount.fail_abort = true;
    require_alpaca_error([&] { rig.driver->abort_slew(); }, alpacacore::AlpacaError::DriverException);
    CHECK(reports_motion(rig));
    // After three refusals the stop check ends, and the slew stop goes on (#4012).
    const bool from_slew_stop = GENERATE(false, true);
    CAPTURE(from_slew_stop);
    if (from_slew_stop) {
        let_pass(rig, 20);
        REQUIRE(rig.mount.abort_commands.load() == 3);
        CHECK(reports_motion(rig));
    }
    rig.mount.fail_abort = false;
    const int aborts = rig.mount.abort_commands.load();
    if (from_slew_stop) poll_now(*rig.driver);  // the status poll starts it, 10 s after the last failure
    REQUIRE(advance_until(
        rig.clock, [&] { return rig.mount.abort_commands.load() > aborts; }, 80, std::chrono::milliseconds(250)));
    rig.mount.find_home_ms = 0;
    let_pass(rig, 20);
    CHECK_FALSE(rig.driver->get_at_home());
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK(rig.mount.abort_commands.load() == aborts + 1);
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));  // clears the failure: nothing moves any more
    CHECK_FALSE(rig.driver->get_slewing());
}

// The body of a FindHome starts after FindHome's state write. A command that lands in between and is refused leaves
// the home to one body only, which sends the one FindHome().
TEST_CASE("Bisque FindHome - a slew refused before the home went out leaves the home to go out once (#4049)",
          "[bisque][telescope][findhome][taskclock]") {
    ClockedBisque rig;
    rig.mount.find_home_ms = 100000000;
    rig.mount.reject_slew = true;
    int code = 0;
    std::size_t waits = 0;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set([&] {
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set(nullptr);
        code = error_code_of([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); });
        // The slew's refusal has started the home's body: it waits on the clock once FindHome() was answered.
        static_cast<void>(rig.clock.wait_for_waiters(1, std::chrono::seconds(5)));
        waits = rig.clock.wait_count();
    });
    REQUIRE_NOTHROW(rig.driver->find_home());
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(waits > 0);
    CHECK(rig.driver->get_slewing());
    run_to(rig, 10);
    CHECK(rig.driver->get_slewing());
    rig.mount.find_home_ms = 0;
    REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 10));
    CHECK(rig.driver->get_at_home());
    CHECK(rig.mount.find_home_commands.load() == 1);
}

TEST_CASE("Bisque FindHome - an AbortSlew refused before the home went out keeps the home off the wire (#4049)",
          "[bisque][telescope][findhome][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.fail_abort = true;
    int code = 0;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set([&] {
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_start.set(nullptr);
        code = error_code_of([&] { rig.driver->abort_slew(); });
    });
    REQUIRE_NOTHROW(rig.driver->find_home());
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(contains(slewing_failure(*rig.driver), "AbortSlew failed"));
    REQUIRE_NOTHROW(rig.driver->set_connected(false));  // joins every body
    CHECK(rig.mount.find_home_commands.load() == 0);
}

TEST_CASE("Bisque Park - a running Park the driver cannot watch again after a refusal raises from Slewing (#4049)",
          "[bisque][telescope][park][goto-safety][taskclock]") {
    ClockedBisque rig;
    start_long_park(rig);
    rig.mount.reject_park = true;
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver)
        .motion_spawn.set([](const std::function<void()>&) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    require_alpaca_error([&] { rig.driver->park(); }, alpacacore::AlpacaError::DriverException);
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).motion_spawn.set([](std::function<void()> body) {
        return std::thread(std::move(body));
    });
    CHECK(contains(slewing_failure(*rig.driver),
                   "The driver cannot watch the Park or FindHome that still runs: Bisque park/home: could not start"));
    // The next command clears the error, and the Park nobody watches does not come back as Slewing.
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
    CHECK_FALSE(rig.driver->get_slewing());
}

// The refusal ends the new Park and puts the first motion back in one step, so no read between the two says "stopped".
TEST_CASE("Bisque Park - Slewing never reads false while a refused Park gives the motion its record back (#4049)",
          "[bisque][telescope][park][findhome][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool home = GENERATE(false, true);
    CAPTURE(home);
    home ? start_long_home(rig) : start_long_park(rig);
    rig.mount.reject_park = true;
    std::atomic<bool> done{false};
    std::atomic<int> read_false{0};
    std::vector<std::thread> readers;
    readers.reserve(2);
    for (int i = 0; i < 2; ++i) {
        readers.emplace_back([&] {
            while (!done) {
                if (!rig.driver->get_slewing()) ++read_false;
            }
        });
    }
    int refused = 0;
    for (int i = 0; i < 500; ++i) {
        const int code = alpacacore::test::worker_code_of([&] { rig.driver->park(); });
        if (code == alpacacore::AlpacaError::DriverException) ++refused;
    }
    done = true;
    for (auto& reader : readers) reader.join();
    CHECK(refused == 500);
    CHECK(read_false.load() == 0);
    CHECK(rig.driver->get_slewing());
}

// #4049: a command goes out only in the session in which it passed its checks. The wrapper's hook stands where a
// command waits for the link; what ends the session there is what a client's Disconnect and Connect do meanwhile.
namespace {

// Runs `hook` once, where the next command that answers OK waits for the link.
struct WhileCommandWaits {
    explicit WhileCommandWaits(std::function<void()> hook) {
        auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
        wrapper.set_before_command_hook_for_testing([hook = std::move(hook), &wrapper] {
            wrapper.set_before_command_hook_for_testing(nullptr);
            hook();
        });
    }
    ~WhileCommandWaits() {
        alpacacore::vendor::bisque::BisqueProtocolWrapper::instance().set_before_command_hook_for_testing(nullptr);
    }
    WhileCommandWaits(const WhileCommandWaits&) = delete;
    WhileCommandWaits& operator=(const WhileCommandWaits&) = delete;
};

}  // namespace

TEST_CASE("Bisque Telescope Driver - a command that waited through a reconnect does not go out (#4049)",
          "[bisque][telescope][goto-safety]") {
    struct Command {
        const char* script;
        std::function<void(alpacacore::TelescopeDriver&)> send;
    };
    // Not MoveAxis: a Disconnect waits until it has its answer (transition_mutex_).
    const std::vector<Command> commands{
        {"SlewToRaDec", [](auto& d) { d.slew_to_coordinates_async(5.5, 20.0); }},
        {"SlewToRaDec", [](auto& d) { d.slew_to_coordinates(5.5, 20.0); }},
        {"ParkAndDoNotDisconnect", [](auto& d) { d.park(); }},
        {"SetTracking", [](auto& d) { d.set_tracking(true); }},
        {"Sync(", [](auto& d) { d.sync_to_coordinates(5.5, 20.0); }},
        {"sky6RASCOMTele.Unpark()", [](auto& d) { d.unpark(); }},
        {"SetParkPosition", [](auto& d) { d.set_park(); }},
    };
    const auto& command = commands[GENERATE(range(0, 7))];
    CAPTURE(command.script);
    ClockedBisque rig;
    std::atomic<int> sent{0};
    rig.set_edit([&](const std::string& script, const std::string& reply) {
        if (contains(script, command.script)) ++sent;
        return reply;
    });
    std::atomic<bool> reconnected{false};
    // On its own thread: a slew that goes out may wait on the clock for its landing. No step before the reconnect is
    // over: until pause_poll() joins it, the new session's poll waits on the clock and reads nothing, so steps past
    // kLinkStalenessBound there would lose the new link.
    const auto send = [&] {
        auto call = std::async(std::launch::async,
                               [&] { return alpacacore::test::worker_code_of([&] { command.send(*rig.driver); }); });
        REQUIRE(wait_real([&] { return reconnected.load(); }));
        REQUIRE(advance_until(rig.clock, [&] { return ready(call); }));
        return call.get();
    };
    {
        // On its own thread, as a client's: the Connect waits for the answer of a slew or Park on the wire. The command
        // goes on once the new session is open.
        std::future<void> client;
        const WhileCommandWaits reconnect([&] {
            auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
            const auto old_session = wrapper.session();
            client = alpacacore::test::async_running([&] {
                rig.driver->set_connected(false);
                rig.driver->set_connected(true);
                pause_poll(*rig.driver);
                reconnected = true;
            });
            CHECK(wait_real([&] { return wrapper.is_connected() && wrapper.session() != old_session; }));
        });
        CHECK(send() == alpacacore::AlpacaError::NotConnected);
        REQUIRE(wait_real([&] { return reconnected.load(); }));
        client.get();
    }
    CHECK(sent.load() == 0);
    CHECK(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_slewing());
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK(send() == 0);  // the new session takes it
    CHECK(sent.load() == 1);
}

// A disconnect joins the bodies of PulseGuide and FindHome before a connect of the same device can start, but another
// Bisque device can take the wrapper before that join ends.
TEST_CASE("Bisque Telescope Driver - a PulseGuide or FindHome body does not send in another device's session (#4049)",
          "[bisque][telescope][goto-safety]") {
    const bool guide = GENERATE(true, false);
    CAPTURE(guide);
    auto& wrapper = alpacacore::vendor::bisque::BisqueProtocolWrapper::instance();
    alpacacore::test::FakeBisqueMount other;
    alpacacore::test::FakeMountServer other_server{other.responder()};
    REQUIRE(other_server.ok());
    ClockedBisque rig;
    const DisconnectBisqueWrapper disconnect_at_exit{wrapper};
    {
        std::promise<void> taken;
        const WhileCommandWaits other_device([&] {
            wrapper.disconnect();
            wrapper.connect(loopback(other_server.port()));
            taken.set_value();
        });
        if (guide) {
            REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 100));
        } else {
            REQUIRE_NOTHROW(rig.driver->find_home());
        }
        REQUIRE(taken.get_future().wait_for(std::chrono::seconds(30)) == std::future_status::ready);
        rig.driver->set_connected(false);  // joins the body
    }
    REQUIRE(wrapper.is_connected());
    CHECK(other.transactions.load() == 0);
}

// The commands below wait for the link in the wrapper's hook, so the case decides what the home does meanwhile.
TEST_CASE("Bisque FindHome - a command that overlaps the FindHome exchange or another command keeps its doubt (#4049)",
          "[bisque][telescope][findhome][taskclock]") {
    ClockedBisque rig;
    const bool unpark = GENERATE(false, true);
    CAPTURE(unpark);
    const auto command = [&] { REQUIRE_NOTHROW(unpark ? rig.driver->unpark() : rig.driver->set_tracking(true)); };
    // The mount stops with the command.
    rig.set_edit([&](const std::string& sent, const std::string& reply) {
        if (contains(sent, unpark ? "sky6RASCOMTele.Unpark()" : "SetTracking")) rig.mount.find_home_ms = 0;
        return reply;
    });

    SECTION("sent while the FindHome reply is on the wire") {
        alpacacore::test::Latch home_reply;
        rig.mount.find_home_ms = 100000000;
        rig.set_edit([&](const std::string& sent, const std::string& reply) {
            if (contains(sent, "FindHome()")) home_reply.block();
            if (contains(sent, unpark ? "sky6RASCOMTele.Unpark()" : "SetTracking")) rig.mount.find_home_ms = 0;
            return reply;
        });
        REQUIRE_NOTHROW(rig.driver->find_home());
        REQUIRE(home_reply.wait_entered());
        // The FindHome body holds the link, and the initiator lock, where an Unpark waits.
        const WhileCommandWaits release([&] { home_reply.release(); });
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).before_initiator_lock.set([&] {
            home_reply.release();
        });
        command();
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).before_initiator_lock.set(nullptr);
    }
    SECTION("called before the FindHome, and sent after it") {
        if (unpark) return;  // a FindHome called while an Unpark waits goes out after it
        const WhileCommandWaits home([&] { start_long_home(rig); });
        command();
    }
    SECTION("sent more than 5 s after a command that came later") {
        start_long_home(rig);
        const WhileCommandWaits other([&] {
            REQUIRE_NOTHROW(rig.driver->set_tracking(false));
            rig.mount.find_home_ms = 100000000;
            run_to(rig, 10);
        });
        command();
    }
    SECTION("followed by a FindHome that TheSkyX refuses") {
        start_long_home(rig);
        command();
        rig.mount.fail_find_home = 1;
        REQUIRE_NOTHROW(rig.driver->find_home());
    }
    REQUIRE(advance_until(rig.clock, [&] { return motion_failed(*rig.driver) || !rig.driver->get_slewing(); }, 10));
    require_alpaca_error([&] { (void)rig.driver->get_at_home(); }, alpacacore::AlpacaError::DriverException);
    CHECK(contains(slewing_failure(*rig.driver), kHomeStoppedShort));
}

TEST_CASE("Bisque FindHome - a home that ends while a MoveAxis waits leaves no error to the MoveAxis (#4049)",
          "[bisque][telescope][findhome][moveaxis][taskclock]") {
    ClockedBisque rig;
    const double rate = GENERATE(kJogRate, 0.0);
    CAPTURE(rate);
    start_long_home(rig);

    SECTION("the home reads complete, and TheSkyX takes the MoveAxis") {
        const WhileCommandWaits home_ends([&] {
            const int before = rig.mount.slew_complete_queries.load();
            rig.mount.find_home_ms = 0;
            static_cast<void>(advance_until(rig.clock, [] { return false; }, 3));
            CHECK(rig.mount.slew_complete_queries.load() > before);
        });
        REQUIRE_NOTHROW(rig.driver->move_axis(1, rate));
        CHECK(rig.driver->get_slewing() == (rate != 0.0));
        CHECK_FALSE(rig.driver->get_at_home());
    }
    SECTION("the home reads complete, and TheSkyX refuses the MoveAxis") {
        rig.mount.fail_move_stop = true;
        rig.set_edit([](const std::string& sent, const std::string& reply) {
            return contains(sent, "DoCommand(9,") ? std::string("|No error. Error = 1.move refused#") : reply;
        });
        const WhileCommandWaits home_ends([&] {
            rig.mount.find_home_ms = 0;
            static_cast<void>(advance_until(rig.clock, [] { return false; }, 3));
        });
        require_alpaca_error([&] { rig.driver->move_axis(1, rate); }, alpacacore::AlpacaError::DriverException);
        REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 10));
        CHECK(rig.driver->get_at_home());
    }
    SECTION("the home reaches its 300 s limit") {
        REQUIRE(advance_until(rig.clock, [&] { return rig.mount.abort_commands.load() > 0; }));
        const WhileCommandWaits home_ends([&] {
            CHECK(advance_until(
                rig.clock, [&] { return motion_failed(*rig.driver); }, 40, std::chrono::milliseconds(250)));
            if (rate == 0.0) return;
            // The home is over, but the MoveAxis on the wire still owns its axis.
            require_alpaca_error([&] { rig.driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
        });
        REQUIRE_NOTHROW(rig.driver->move_axis(1, rate));
        CHECK(rig.driver->get_slewing() == (rate != 0.0));
        CHECK_FALSE(rig.driver->get_at_home());
    }
}

// Runs `call` on its own thread while another command holds the initiator lock and waits for the link, and returns
// once the call has reached that lock. A call that does not wait there gets the time to go past it.
std::future<int> call_that_waits_its_turn(ClockedBisque& rig, std::function<void()> call) {
    auto at_lock = std::make_shared<std::promise<void>>();
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).before_initiator_lock.set([&rig, at_lock] {
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).before_initiator_lock.set(nullptr);
        at_lock->set_value();
    });
    auto result =
        std::async(std::launch::async, [call = std::move(call)] { return alpacacore::test::worker_code_of(call); });
    CHECK(at_lock->get_future().wait_for(std::chrono::seconds(30)) == std::future_status::ready);
    static_cast<void>(result.wait_for(std::chrono::milliseconds(200)));
    return result;
}

TEST_CASE(
    "Bisque FindHome - a FindHome or Unpark sent while a command that TheSkyX refuses waits keeps the home (#4049)",
    "[bisque][telescope][findhome][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool abort = GENERATE(false, true);
    const bool unpark = GENERATE(false, true);
    CAPTURE(abort, unpark);
    start_long_home(rig);
    run_to(rig, 100);
    rig.mount.reject_slew = true;
    rig.mount.fail_abort = true;
    rig.mount.fail_find_home = 1;
    std::future<int> second;
    {
        const WhileCommandWaits overlap([&] {
            second = call_that_waits_its_turn(rig, [&] { unpark ? rig.driver->unpark() : rig.driver->find_home(); });
        });
        require_alpaca_error(
            [&] { abort ? rig.driver->abort_slew() : rig.driver->slew_to_coordinates_async(5.5, 20.0); },
            alpacacore::AlpacaError::DriverException);
    }
    CHECK(second.get() == 0);
    REQUIRE(advance_until(rig.clock, [&] { return rig.mount.find_home_commands.load() == (unpark ? 1 : 2); }));
    run_to(rig, 110);
    CHECK_FALSE(rig.driver->get_at_home());

    SECTION("AtHome reads true at its end") {
        rig.mount.find_home_ms = 0;
        REQUIRE(advance_until(rig.clock, [&] { return rig.driver->get_at_home(); }, 10));
    }
    SECTION("the home keeps its 300 s limit") {
        if (abort) return;  // the driver goes on with that Abort() (#4012)
        rig.mount.fail_abort = false;
        check_first_time_limit(rig, "FindHome timed out after 300 seconds; the driver stopped the mount");
    }
}

TEST_CASE("Bisque Park - an Unpark that waited its turn through a reconnect leaves the new session's Park (#4049)",
          "[bisque][telescope][park][goto-safety][taskclock]") {
    ClockedBisque rig;
    const bool ended = GENERATE(false, true);
    CAPTURE(ended);
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).before_initiator_lock.set([&] {
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).before_initiator_lock.set(nullptr);
        rig.driver->set_connected(false);
        rig.driver->set_connected(true);
        pause_poll(*rig.driver);
        start_long_park(rig);
        if (!ended) return;
        rig.mount.park_polls_needed = 0;
        REQUIRE(advance_until(rig.clock, [&] { return rig.driver->get_at_park(); }, 10));
    });
    require_alpaca_error([&] { rig.driver->unpark(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(rig.driver->get_slewing() == !ended);
    rig.mount.park_polls_needed = 0;
    REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 10));
    CHECK(rig.driver->get_at_park());
}

TEST_CASE("Bisque Park - a Park called while an Unpark waits goes out after it and keeps its record (#4049)",
          "[bisque][telescope][park][goto-safety][taskclock]") {
    ClockedBisque rig;
    rig.mount.park_polls_needed = 100000;
    std::future<int> park;
    {
        const WhileCommandWaits overlap([&] { park = call_that_waits_its_turn(rig, [&] { rig.driver->park(); }); });
        REQUIRE_NOTHROW(rig.driver->unpark());
    }
    CHECK(park.get() == 0);
    CHECK(rig.driver->get_slewing());
    rig.mount.park_polls_needed = 0;
    REQUIRE(advance_until(rig.clock, [&] { return !rig.driver->get_slewing(); }, 10));
    CHECK(rig.driver->get_at_park());
}

TEST_CASE("Bisque FindHome - a FindHome called while a MoveAxis waits goes out after it (#4049)",
          "[bisque][telescope][findhome][moveaxis][taskclock]") {
    ClockedBisque rig;
    const double rate = GENERATE(0.0, kJogRate);
    CAPTURE(rate);
    rig.mount.find_home_ms = 100000000;
    const auto before = rig.clock.wait_count();
    std::future<int> home;
    {
        const WhileCommandWaits overlap(
            [&] { home = call_that_waits_its_turn(rig, [&] { rig.driver->find_home(); }); });
        REQUIRE_NOTHROW(rig.driver->move_axis(0, rate));
    }
    CHECK(home.get() == 0);
    // The FindHome stops the jog and its 60 s cap first (#3700). Its body waits on the clock after its first poll.
    REQUIRE(wait_real([&] { return rig.mount.find_home_commands.load() == 1; }));
    REQUIRE(rig.clock.wait_for_wait_count(before + 1, std::chrono::seconds(5)));
    REQUIRE(rig.clock.wait_for_quiescent(std::chrono::seconds(5)));
    CHECK(rig.driver->get_slewing());
    rig.mount.find_home_ms = 0;
    REQUIRE(advance_until(rig.clock, [&] { return rig.driver->get_at_home(); }, 10));
}

TEST_CASE("Bisque Telescope Driver - a command that waited its turn through a reconnect does not go out (#4049)",
          "[bisque][telescope][goto-safety]") {
    struct Command {
        const char* script;
        std::function<void(alpacacore::TelescopeDriver&)> send;
    };
    const std::vector<Command> commands{
        {"SlewToRaDec", [](auto& d) { d.slew_to_coordinates_async(5.5, 20.0); }},
        {"SlewToRaDec", [](auto& d) { d.slew_to_coordinates(5.5, 20.0); }},
        {"ParkAndDoNotDisconnect", [](auto& d) { d.park(); }},
        {"DoCommand(9,", [](auto& d) { d.move_axis(0, kJogRate); }},
        {"FindHome()", [](auto& d) { d.find_home(); }},
    };
    const auto& command = commands[GENERATE(range(0, 5))];
    CAPTURE(command.script);
    ClockedBisque rig;
    std::atomic<int> sent{0};
    rig.set_edit([&](const std::string& script, const std::string& reply) {
        if (contains(script, command.script)) ++sent;
        return reply;
    });
    // The new session keeps the error of its own FindHome: the command of the old one must not clear it.
    std::atomic<bool> home_failed{false};
    std::atomic<bool> hook_done{false};
    alpacacore::vendor::bisque::seams_for_testing(*rig.driver).before_initiator_lock.set([&] {
        alpacacore::vendor::bisque::seams_for_testing(*rig.driver).before_initiator_lock.set(nullptr);
        rig.driver->set_connected(false);
        rig.driver->set_connected(true);
        pause_poll(*rig.driver);
        rig.mount.fail_find_home = 1;
        rig.driver->find_home();
        home_failed = advance_until(rig.clock, [&] { return motion_failed(*rig.driver); });
        sent = 0;
        hook_done = true;
    });
    auto call = std::async(std::launch::async,
                           [&] { return alpacacore::test::worker_code_of([&] { command.send(*rig.driver); }); });
    // No step from this thread during the reconnect: the new session's poll would lose the link (see the case above).
    REQUIRE(wait_real([&] { return hook_done.load() || ready(call); }));
    REQUIRE(advance_until(rig.clock, [&] { return ready(call); }));
    CHECK(call.get() == alpacacore::AlpacaError::NotConnected);
    CHECK(home_failed.load());
    CHECK(contains(slewing_failure(*rig.driver), "FindHome failed: TheSkyX command failed"));
    REQUIRE_NOTHROW(rig.driver->set_connected(false));  // joins every body
    CHECK(sent.load() == 0);
}

// #3905: the stop of a MoveAxis goes out while a fault is latched, as AbortSlew does; a new move is still refused.
TEST_CASE("Bisque MoveAxis - rate 0 stops the axis while a communication fault is latched (#3905)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock][link-fault]") {
    ClockedBisque rig;
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    rig.move(axis, kJogRate);
    rig.mount.mute = true;
    for (int i = 0; i < 3; ++i) poll_now(*rig.driver);
    REQUIRE_FALSE(rig.driver->get_link_fault().empty());
    REQUIRE(rig.driver->get_connected());
    rig.mount.mute = false;
    CHECK_THROWS_AS(rig.driver->move_axis(axis, kJogRate), alpacacore::AlpacaException);
    CHECK(rig.mount.move_starts.load() == 1);
    CHECK_NOTHROW(rig.driver->move_axis(axis, 0.0));
    CHECK(rig.mount.move_stops.load() == 1);
    REQUIRE(poll_now(*rig.driver));  // TheSkyX answers again
    CHECK_FALSE(rig.driver->get_slewing());
}

// #4408: TheSkyX takes the stops of a MoveAxis time limit and the mount turns on.
namespace {

struct IgnoredLimitRig : ClockedBisque {
    IgnoredLimitRig() { driver->set_move_axis_time_limit(std::chrono::seconds(5)); }
    void run_into_limit() {
        move(0, kJogRate);
        mount.drift_ra_step_hours = 0.01;
        REQUIRE(fails_with(*this, "the stop failed: "));
    }
    // The DoCommand(10) that a Connect sends before its first query, once the mount obeys again. It sends no Abort(),
    // which would end a GOTO of another client too.
    int stops_of_next_connect() {
        mount.drift_ra_step_hours = 0.0;
        const auto before = mount.ledger().size();
        connect();
        const auto sent = ledger_since(mount, before);
        CHECK(std::count(sent.begin(), sent.end(), "Abort") == 0);
        return static_cast<int>(std::find(sent.begin(), sent.end(), "IsParked") - sent.begin());
    }
};

}  // namespace

TEST_CASE("Bisque MoveAxis - the next Connect sends the stop of a time limit that the mount ignored (#4408)",
          "[bisque][telescope][goto-safety][moveaxis][taskclock][motion-limits][link-lost]") {
    enum class Then : std::uint8_t {
        DuringCheck,
        Nothing,
        OtherAxisStopped,
        RefusedRenewal,
        RefusedGoto,
        RefusedPark,
        RefusedHome,
        // The rest end the MoveAxis. Until then a lost link owes its stop anyway (#2410).
        StopAgain,
        StopObeyed,
        Abort,
        AbortGoto,
        LostRenewal,
        RefusedCap
    };
    const auto then = GENERATE(Then::DuringCheck, Then::Nothing, Then::OtherAxisStopped, Then::RefusedRenewal,
                               Then::RefusedGoto, Then::RefusedPark, Then::RefusedHome, Then::StopAgain,
                               Then::StopObeyed, Then::Abort, Then::AbortGoto, Then::LostRenewal, Then::RefusedCap);
    const bool link_lost = then == Then::StopAgain && GENERATE(false, true);
    // The MoveAxis of the other axis ends the check of each of these stops (#3701).
    const bool other_axis = !link_lost &&
                            (then == Then::StopAgain || then == Then::Abort || then == Then::LostRenewal) &&
                            GENERATE(false, true);
    CAPTURE(then, link_lost, other_axis);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    if (then == Then::AbortGoto) {
        rig.mount.slew_polls_needed = 100000;
        REQUIRE_NOTHROW(driver.slew_to_coordinates_async(5.5, 20.0));
    }
    if (then == Then::DuringCheck) {
        rig.move(0, kJogRate);
        rig.mount.drift_ra_step_hours = 0.01;
        REQUIRE(advance_until(rig.clock, [&] { return rig.mount.move_stops.load() == 1; }));
    } else {
        rig.run_into_limit();
    }
    if (then == Then::OtherAxisStopped) {
        rig.move(1, kJogRate);
        REQUIRE_NOTHROW(driver.move_axis(1, 0.0));
    }
    if (then == Then::RefusedRenewal) {
        rig.set_edit([](const std::string& sent, const std::string& reply) {
            return contains(sent, "DoCommand(9,") ? std::string("|No error. Error = 1.move refused#") : reply;
        });
        CHECK_THROWS(driver.move_axis(0, kJogRate));
    }
    if (then == Then::RefusedGoto) {
        rig.mount.reject_slew = true;
        CHECK_THROWS(driver.slew_to_coordinates_async(5.5, 20.0));
    }
    if (then == Then::RefusedPark) {
        rig.mount.reject_park = true;
        CHECK_THROWS(driver.park());
    }
    if (then == Then::RefusedHome) {
        rig.mount.fail_find_home = 1;
        REQUIRE_NOTHROW(driver.find_home());
        REQUIRE(wait_real([&] { return contains(slewing_failure(driver), "FindHome failed"); }));
    }
    if (then == Then::StopAgain) REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
    if (then == Then::StopObeyed) {  // no poll ends the record, only the check, which still waits on the clock
        rig.mount.drift_ra_step_hours = 0.0;
        rig.stop(0);
        for (int n = 0; n < 4; ++n) CHECK(poll_now(driver));
    }
    if (then == Then::Abort) REQUIRE_NOTHROW(driver.abort_slew());
    if (then == Then::AbortGoto) {  // the MoveAxis has ended: only an Abort() goes out, which does not stop its motion
        REQUIRE_NOTHROW(driver.move_axis(0, 0.0));
        rig.mount.drift_ra_step_hours = 0.0;
        const int stops = rig.mount.move_stops.load();
        rig.abort();
        rig.advance_caps(std::chrono::seconds(0));
        REQUIRE(rig.mount.move_stops.load() == stops);
        REQUIRE_FALSE(driver.get_slewing());  // the check of that Abort() has verified
    }
    if (then == Then::LostRenewal || then == Then::RefusedCap) {
        if (then == Then::RefusedCap) {  // the stop of the lost start fails, the one of the refused limit does not
            rig.mount.on_stop = [&, stops = rig.mount.move_stops.load()] {
                rig.mount.fail_move_stop = rig.mount.move_stops.load() == stops + 1;
            };
            alpacacore::vendor::bisque::seams_for_testing(driver).move_axis_cap_spawn.set(refuse_thread);
        }
        const int stops = rig.mount.move_stops.load();
        rig.set_edit([](const std::string& sent, const std::string& reply) {
            return contains(sent, "DoCommand(9,") ? std::string() : reply;
        });
        require_alpaca_error([&] { driver.move_axis(0, kJogRate); }, alpacacore::AlpacaError::DriverException);
        rig.set_edit(nullptr);
        REQUIRE(rig.mount.move_stops.load() == stops + (then == Then::RefusedCap ? 2 : 1));
    }
    if (other_axis) rig.move(1, kJogRate);
    if (link_lost) {
        CHECK_FALSE(driver.get_slewing());  // the MoveAxis has ended
        lose_link(rig);
    } else {
        driver.set_connected(false);
    }
    CHECK(rig.stops_of_next_connect() == 1);
    CHECK(driver.get_slewing());  // until the check of that stop has verified it (#3348)
    rig.advance_caps(std::chrono::seconds(0));
    CHECK_FALSE(driver.get_slewing());
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
}

TEST_CASE("Bisque MoveAxis - the next Connect owes no stop once a time limit's stop is done with (#4408)",
          "[bisque][telescope][goto-safety][moveaxis][park][findhome][taskclock][motion-limits]") {
    enum class Then : std::uint8_t {
        Verified,
        OtherAxisVerified,
        StopVerified,
        Renewed,
        Goto,
        Park,
        Home,
        AbortVerified,
        NoLimit
    };
    const auto then = GENERATE(Then::Verified, Then::OtherAxisVerified, Then::StopVerified, Then::Renewed, Then::Goto,
                               Then::Park, Then::Home, Then::AbortVerified, Then::NoLimit);
    CAPTURE(then);
    IgnoredLimitRig rig;
    auto& driver = *rig.driver;
    rig.mount.slew_polls_needed = 100000;
    rig.mount.park_polls_needed = 100000;
    if (then == Then::Verified) {
        rig.move(0, kJogRate);
        REQUIRE(fails_with(rig, "the driver stopped both axes"));
    } else if (then == Then::NoLimit) {  // the stop in front of a GOTO has no check: its answer is the stop
        rig.move(0, kJogRate);
        rig.mount.drift_ra_step_hours = 0.01;
        rig.mount.reject_slew = true;
        CHECK_THROWS(driver.slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(rig.mount.move_stops.load() == 1);
    } else {
        if (then == Then::AbortVerified) REQUIRE_NOTHROW(driver.slew_to_coordinates_async(5.5, 20.0));
        rig.run_into_limit();
        rig.mount.drift_ra_step_hours = 0.0;
    }
    if (then == Then::OtherAxisVerified) {  // the check reads both axes, and DoCommand(10) stops both
        rig.move(1, kJogRate);
        REQUIRE(fails_with(rig, "MoveAxis on axis 1 ran 5 s, the longest allowed; the driver stopped both axes"));
    }
    if (then == Then::Renewed) rig.move(0, kJogRate);
    if (then == Then::Renewed || then == Then::StopVerified) {
        rig.stop(0);
        rig.advance_caps(std::chrono::seconds(0));  // this stop is checked (#3701)
    }
    if (then == Then::Goto) REQUIRE_NOTHROW(driver.slew_to_coordinates_async(5.5, 20.0));
    if (then == Then::Park) REQUIRE_NOTHROW(driver.park());
    if (then == Then::Home) {
        rig.mount.find_home_ms = 600000;
        const auto waits = rig.clock.wait_count();
        REQUIRE_NOTHROW(driver.find_home());
        REQUIRE(rig.clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5)));  // the body has noted the send
        REQUIRE(rig.mount.find_home_commands.load() == 1);
    }
    if (then == Then::AbortVerified) {
        rig.abort();
        rig.advance_caps(std::chrono::seconds(0));
    }
    driver.set_connected(false);
    CHECK(rig.stops_of_next_connect() == 0);
}
