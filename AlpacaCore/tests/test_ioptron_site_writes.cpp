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

// Issue #2765, iOptron: a site latitude or longitude write changes the limit maths of a motion under way, so it is
// refused while the mount moves. A hemisphere flip needs the mount parked or at Home. An accepted write logs the old
// and the new value.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"  // settle_connected
#include "driver_rig.h"
#include "fake_ioptron_mount.h"
#include "fake_task_clock.h"

namespace {

using namespace std::chrono_literals;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::advance_polling;
using alpacacore::test::error_code_of;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_until;

// No configured site: the driver reads the site the fake stores (set_gps) and writes none at connect.
std::unique_ptr<alpacacore::TelescopeDriver> site_driver(alpacacore::test::FakeIoptronMount& mount,
                                                         alpacacore::test::FakeTaskClock& clock) {
    alpacacore::vendor::ioptron::ConnectionInfo conn;
    conn.type = alpacacore::vendor::ioptron::ConnectionType::Network;
    conn.host = "127.0.0.1";
    conn.tcp_port = mount.port();
    conn.response_timeout_ms = 2000;  // see endpoint() in test_ioptron_async_slew_failure.cpp
    return alpacacore::vendor::ioptron::create_ioptron_telescope_with_site(0, conn, std::nullopt, std::nullopt,
                                                                           std::nullopt, false, clock);
}

int site_commands(const alpacacore::test::FakeIoptronMount& mount) {
    return mount.count(":SLA") + mount.count(":SLO") + mount.count(":SHE");
}

class InfoLogCapture {
public:
    InfoLogCapture() {
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel, std::string_view component, std::string_view message) {
                if (component != "iOptron") return;
                std::lock_guard<std::mutex> lock(mutex_);
                lines_.emplace_back(message);
            });
    }
    ~InfoLogCapture() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    InfoLogCapture(const InfoLogCapture&) = delete;
    InfoLogCapture& operator=(const InfoLogCapture&) = delete;
    bool has(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::any_of(lines_.begin(), lines_.end(),
                           [&](const std::string& line) { return line.find(text) != std::string::npos; });
    }

private:
    alpacacore::logging::LogSink previous_sink_ = alpacacore::logging::get_log_sink();
    alpacacore::logging::LogLevel previous_level_ = alpacacore::logging::get_log_level();
    std::mutex mutex_;
    std::vector<std::string> lines_;
};

}  // namespace

TEST_CASE("iOptron goto-safety - a site write while the mount moves is refused and sends nothing to the mount",
          "[ioptron][telescope][goto-safety]") {
    enum class Motion { Goto, HandsetSlew, MeridianFlip, MoveAxis, PulseGuide };
    for (const Motion motion :
         {Motion::Goto, Motion::HandsetSlew, Motion::MeridianFlip, Motion::MoveAxis, Motion::PulseGuide}) {
        CAPTURE(static_cast<int>(motion));
        alpacacore::test::FakeIoptronMount mount("0036", 0.0);
        REQUIRE(mount.ok());
        mount.set_gps(0, 40.0, -75.0);
        mount.set_position(1.0, 10.0);
        mount.set_goto_tracks_off(true);  // an accepted GOTO reads status 2 until it is stopped
        mount.set_alt_az(30.0, 120.0);    // what an accepted SetPark stores
        alpacacore::test::FakeTaskClock clock;
        auto driver = site_driver(mount, clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        alpacacore::test::wait_for_ioptron_connect_parked(clock);
        REQUIRE(driver->get_site_latitude() == Catch::Approx(40.0));

        switch (motion) {
            case Motion::Goto:
                REQUIRE_NOTHROW(driver->slew_to_coordinates_async(5.5, 20.0));
                // The fake logs :MS1# before it lands the GOTO, so wait for the landing too (#3625 main CI). The fake
                // stores RA before Dec, so the Dec reaching the target means RA has landed as well.
                REQUIRE(wait_until([&] { return mount.count(":MS1#") >= 1 && mount.dec_degrees() == 20.0; }, 10s));
                break;
            case Motion::HandsetSlew:
                mount.set_system_status(2);  // a slew the driver did not start
                advance_polling(clock, 1s);
                break;
            case Motion::MeridianFlip:
                mount.set_system_status(4);  // a meridian flip the firmware runs
                advance_polling(clock, 1s);
                break;
            case Motion::MoveAxis:
                REQUIRE_NOTHROW(driver->move_axis(0, 15.0 / 3600.0));
                break;
            case Motion::PulseGuide:
                REQUIRE_NOTHROW(driver->pulse_guide(2, 500));
                break;
        }
        const int sent = site_commands(mount);
        const double ra = mount.ra_hours();
        const double dec = mount.dec_degrees();

        require_alpaca_error([&] { driver->set_site_latitude(40.5); }, AlpacaError::InvalidOperation);
        require_alpaca_error([&] { driver->set_site_longitude(-75.5); }, AlpacaError::InvalidOperation);

        CHECK(site_commands(mount) == sent);  // nothing went to the mount
        CHECK(mount.ra_hours() == ra);
        CHECK(mount.dec_degrees() == dec);
        CHECK(driver->get_site_latitude() == Catch::Approx(40.0));
        CHECK(driver->get_site_longitude() == Catch::Approx(-75.0));
        // #3921: so is SetPark, but not for a pulse, during which Slewing reads false.
        CHECK(error_code_of([&] { driver->set_park(); }) ==
              (motion == Motion::PulseGuide ? 0 : AlpacaError::InvalidOperation));
        mount.set_system_status(1);
        driver->abort_slew();
        driver->set_connected(false);
    }
}

TEST_CASE("iOptron goto-safety - a site latitude hemisphere flip needs Park or Home",
          "[ioptron][telescope][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_gps(0, 40.0, -75.0);
    mount.set_position(1.0, 10.0);
    alpacacore::test::FakeTaskClock clock;
    auto driver = site_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::test::wait_for_ioptron_connect_parked(clock);
    REQUIRE(driver->get_site_latitude() == Catch::Approx(40.0));
    const int sla = mount.count(":SLA");

    // Tracking (status 1): a flip is refused, a change in the same hemisphere is accepted and logged.
    require_alpaca_error([&] { driver->set_site_latitude(-40.0); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->set_site_latitude(-0.5); }, AlpacaError::InvalidOperation);
    CHECK(mount.count(":SLA") == sla);
    CHECK(mount.count(":SHE") == 0);
    CHECK(driver->get_site_latitude() == Catch::Approx(40.0));
    {
        InfoLogCapture logs;
        REQUIRE_NOTHROW(driver->set_site_latitude(40.5));
        CHECK(logs.has("SiteLatitude changed from 40.000000 to 40.500000"));
        REQUIRE_NOTHROW(driver->set_site_longitude(-75.5));
        CHECK(logs.has("SiteLongitude changed from -75.000000 to -75.500000"));
    }
    CHECK(mount.count(":SLA") == sla + 1);

    // Parked (status 6): the same flip is accepted.
    mount.set_system_status(6);
    advance_polling(clock, 1s);
    REQUIRE_NOTHROW(driver->set_site_latitude(-40.0));
    CHECK(mount.count(":SLA") == sla + 2);
    CHECK(mount.count(":SHE0#") == 1);

    // At Home (status 7): a flip back is accepted.
    mount.set_system_status(7);
    advance_polling(clock, 1s);
    REQUIRE_NOTHROW(driver->set_site_latitude(40.0));
    CHECK(mount.count(":SLA") == sla + 3);

    CHECK(mount.ra_hours() == Catch::Approx(1.0));
    CHECK(mount.dec_degrees() == Catch::Approx(10.0));
    driver->set_connected(false);
}

// The ConformU run of the fake (#2614): ConformU turns Tracking on, which takes the model off Home, then writes the
// current latitude and a test value 10 degrees away in the same hemisphere. A tracking mount takes both.
TEST_CASE("iOptron goto-safety - a 10 degree latitude change in one hemisphere is accepted while tracking",
          "[ioptron][telescope][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0012", alpacacore::test::FakeIoptronMount::conformu_motion_config());
    REQUIRE(mount.ok());
    alpacacore::test::FakeTaskClock clock;
    auto driver = site_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::test::wait_for_ioptron_connect_parked(clock);
    driver->set_tracking(true);
    advance_polling(clock, 1s);
    REQUIRE_FALSE(driver->get_at_home());
    REQUIRE_FALSE(driver->get_at_park());
    const double latitude = driver->get_site_latitude();
    REQUIRE(latitude < -11.0);
    const int sla = mount.count(":SLA");

    REQUIRE_NOTHROW(driver->set_site_latitude(latitude + 10.0));
    REQUIRE_NOTHROW(driver->set_site_latitude(latitude));
    CHECK(mount.count(":SLA") == sla + 2);
    CHECK(driver->get_site_latitude() == Catch::Approx(latitude).margin(1e-4));
    CHECK(mount.motion()->tracking());
    driver->set_connected(false);
}

// The Unpark read-back window (kUnparkGrace): the firmware may still read 6, but the mount is on its way out of Park,
// so AtPark reads false and a hemisphere flip is refused.
TEST_CASE("iOptron goto-safety - a hemisphere flip inside the Unpark window is refused",
          "[ioptron][telescope][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_gps(0, 40.0, -75.0);
    mount.set_position(1.0, 10.0);
    mount.set_system_status(6);  // parked; the scripted fake keeps reading 6 after :MP0#
    alpacacore::test::FakeTaskClock clock;
    auto driver = site_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::test::wait_for_ioptron_connect_parked(clock);
    REQUIRE(driver->get_at_park());
    REQUIRE_NOTHROW(driver->unpark());
    advance_polling(clock, 3s);  // past the Unpark's 2 s hold: the poll publishes the 6 the firmware still reads
    REQUIRE_FALSE(driver->get_at_park());
    const int sent = site_commands(mount);

    require_alpaca_error([&] { driver->set_site_latitude(-40.0); }, AlpacaError::InvalidOperation);

    CHECK(site_commands(mount) == sent);
    CHECK(driver->get_site_latitude() == Catch::Approx(40.0));
    CHECK(mount.ra_hours() == Catch::Approx(1.0));
    CHECK(mount.dec_degrees() == Catch::Approx(10.0));
    driver->set_connected(false);
}

// Issue #2420: a HAE29C zero search stopped before it moved leaves the false zero it started from, which still reads
// 7. AtHome reads false there, and a hemisphere flip is refused.
TEST_CASE("iOptron goto-safety - a hemisphere flip at the false zero of an unmoved zero search is refused",
          "[ioptron][telescope][goto-safety]") {
    alpacacore::test::FakeIoptronMount mount("0036", 0.0);
    REQUIRE(mount.ok());
    mount.set_gps(0, 40.0, -75.0);
    mount.set_position(1.0, 10.0);
    mount.set_system_status(7);  // a false zero, and the mount ignores :MSH#
    alpacacore::test::FakeTaskClock clock;
    auto driver = site_driver(mount, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::test::wait_for_ioptron_connect_parked(clock);
    alpacacore::test::age_past_connect_grace(clock);
    driver->find_home();
    driver->abort_slew();  // the client gives up before any status 2
    REQUIRE(alpacacore::test::slewing_ends_verified(*driver, clock));
    REQUIRE_FALSE(driver->get_at_home());
    const int sent = site_commands(mount);

    require_alpaca_error([&] { driver->set_site_latitude(-40.0); }, AlpacaError::InvalidOperation);

    CHECK(site_commands(mount) == sent);
    CHECK(driver->get_site_latitude() == Catch::Approx(40.0));
    CHECK(mount.ra_hours() == Catch::Approx(1.0));
    CHECK(mount.dec_degrees() == Catch::Approx(10.0));
    driver->set_connected(false);
}
