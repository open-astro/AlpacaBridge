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

// Which remotealpaca command still reaches the upstream once a Disconnect has begun (issue #3918): a stop does, no
// other command does. One table over every command of every proxied device type (a SafetyMonitor has none), and over
// the two queries that run as commands (ImageArray, DestinationSideOfPier), on the
// scripted FakeHttpClient and the fake task clock. Fake evidence only: no socket, no network.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/camera_driver.h>
#include <alpacacore/covercalibrator_driver.h>
#include <alpacacore/dome_driver.h>
#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/rotator_driver.h>
#include <alpacacore/switch_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_camera_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_covercalibrator_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_dome_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_filterwheel_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_focuser_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_observingconditions_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_rotator_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_switch_driver.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_telescope_driver.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "alpaca_upstream_script.h"
#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_task_clock.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace remote = alpacacore::vendor::remotealpaca;
using alpacacore::test::AlpacaUpstreamScript;
using alpacacore::test::Latch;
using alpacacore::test::worker_code_of;
using Kind = AlpacaUpstreamScript::Kind;

constexpr std::chrono::milliseconds kRendezvous{5000};

template <class Driver>
struct Command {
    const char* member = "";  // the upstream member its call names
    std::function<void(Driver&)> run;
    bool stop = false;  // a stop still goes out
};

template <class Driver>
using Factory = std::unique_ptr<Driver> (*)(int, const remote::RemoteDeviceConfig&,
                                            std::shared_ptr<alpacacore::util::HttpClient>, remote::ServerAddressSource,
                                            alpacacore::util::TaskClock&);

remote::RemoteDeviceConfig config() {
    remote::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    config.upstream_device_number = 0;
    config.poll_period = std::chrono::seconds(1);
    return config;
}

template <class Driver>
struct Rig {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeHttpClient http;
    AlpacaUpstreamScript upstream;
    std::unique_ptr<Driver> driver;

    Rig(Kind kind, Factory<Driver> make) : upstream(kind) {
        upstream.install(http);
        driver = make(0, config(), http.client(), {}, clock);
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
    ~Rig() { driver.reset(); }

    // How often the command went out. A member's GETs are the poll's and the Connect's, except these two queries'.
    long sent(const std::string& member) const {
        const auto requests = http.requests();
        return std::count_if(requests.begin(), requests.end(), [&member](const auto& request) {
            if (request.method != "PUT" && member != "destinationsideofpier" && member != "imagearray") return false;
            const std::string path = request.url.substr(0, request.url.find('?'));
            return path.substr(path.rfind('/') + 1) == member;
        });
    }

    void connect() { REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kRendezvous)); }
};

// `command` waits behind `first`, whose body is held in the command hook, when the Disconnect begins. With
// `reconnect`, the waiting caller goes on only after that Disconnect and the next Connect have ended.
template <class Driver>
void check_command(Kind kind, Factory<Driver> make, const std::function<void(Driver&)>& first,
                   const Command<Driver>& command, bool reconnect) {
    INFO(command.member << (reconnect ? ", released after the next Connect" : ", released during the Disconnect"));
    Latch first_body;
    Latch waiting;
    Latch disconnect_began;
    std::atomic<bool> held{false};
    std::atomic<int> code{-2};
    Rig<Driver> rig(kind, make);
    rig.connect();
    auto& driver = *rig.driver;
    remote::set_command_hook_for_testing(driver, [&] {
        if (!held.exchange(true)) first_body.block();
    });
    std::thread first_caller([&] { static_cast<void>(worker_code_of([&] { first(driver); })); });
    CHECK(first_body.wait_entered());  // CHECK, not REQUIRE: the threads are joined below either way
    remote::set_command_waiting_hook_for_testing(driver, [&] { waiting.block(); });
    long before = rig.sent(command.member);
    std::thread caller([&] { code = worker_code_of([&] { command.run(driver); }); });
    CHECK(waiting.wait_entered());
    if (reconnect) {
        first_body.release();
        first_caller.join();
        driver.set_connected(false);
        rig.connect();
        before = rig.sent(command.member);
        waiting.release();
        caller.join();
    } else {
        remote::set_disconnect_hook_for_testing(driver, [&] { disconnect_began.block(); });
        std::thread disconnecter([&] { driver.set_connected(false); });
        CHECK(disconnect_began.wait_entered());
        waiting.release();
        disconnect_began.release();
        first_body.release();
        first_caller.join();
        caller.join();
        disconnecter.join();
    }
    CHECK(driver.get_connected() == reconnect);
    CHECK(code.load() == (command.stop ? 0 : AlpacaError::NotConnected));
    CHECK(rig.sent(command.member) - before == (command.stop ? 1 : 0));
}

template <class Driver>
void check_commands(Kind kind, Factory<Driver> make, const std::function<void(Driver&)>& first,
                    const std::vector<Command<Driver>>& commands) {
    for (const auto& command : commands) {
        check_command(kind, make, first, command, false);
        check_command(kind, make, first, command, true);
    }
}

}  // namespace

TEST_CASE("Remote Alpaca commands - only a stop queued before a Disconnect reaches the upstream after it",
          "[remotealpaca][unit][link]") {
    SECTION("Dome") {
        using D = alpacacore::DomeDriver;
        check_commands<D>(Kind::Dome, &remote::create_remotealpaca_dome, [](D& d) { d.set_park(); },
                          {{"slaved", [](D& d) { d.set_slaved(true); }},
                           {"openshutter", [](D& d) { d.open_shutter(); }},
                           {"closeshutter", [](D& d) { d.close_shutter(); }},
                           {"findhome", [](D& d) { d.find_home(); }},
                           {"park", [](D& d) { d.park(); }},
                           {"slewtoazimuth", [](D& d) { d.slew_to_azimuth(10.0); }},
                           {"slewtoaltitude", [](D& d) { d.slew_to_altitude(10.0); }},
                           {"setpark", [](D& d) { d.set_park(); }},
                           {"synctoazimuth", [](D& d) { d.sync_to_azimuth(10.0); }},
                           {"abortslew", [](D& d) { d.abort_slew(); }, true}});
    }
    SECTION("Focuser") {
        using D = alpacacore::FocuserDriver;
        check_commands<D>(Kind::Focuser, &remote::create_remotealpaca_focuser, [](D& d) { d.set_temp_comp(false); },
                          {{"tempcomp", [](D& d) { d.set_temp_comp(true); }},
                           {"move", [](D& d) { d.move(100); }},
                           {"halt", [](D& d) { d.halt(); }, true}});
    }
    SECTION("Rotator") {
        using D = alpacacore::RotatorDriver;
        check_commands<D>(Kind::Rotator, &remote::create_remotealpaca_rotator, [](D& d) { d.set_reverse(false); },
                          {{"reverse", [](D& d) { d.set_reverse(true); }},
                           {"sync", [](D& d) { d.sync(10.0); }},
                           {"move", [](D& d) { d.move(10.0); }},
                           {"moveabsolute", [](D& d) { d.move_absolute(10.0); }},
                           {"movemechanical", [](D& d) { d.move_mechanical(10.0); }},
                           {"halt", [](D& d) { d.halt(); }, true}});
    }
    SECTION("FilterWheel") {
        using D = alpacacore::FilterWheelDriver;
        check_commands<D>(Kind::FilterWheel, &remote::create_remotealpaca_filterwheel, [](D& d) { d.set_position(1); },
                          {{"position", [](D& d) { d.set_position(2); }}});
    }
    SECTION("CoverCalibrator") {
        using D = alpacacore::CoverCalibratorDriver;
        check_commands<D>(Kind::CoverCalibrator, &remote::create_remotealpaca_covercalibrator,
                          [](D& d) { d.calibrator_off(); },
                          {{"opencover", [](D& d) { d.open_cover(); }},
                           {"closecover", [](D& d) { d.close_cover(); }},
                           {"calibratoron", [](D& d) { d.calibrator_on(1); }},
                           {"calibratoroff", [](D& d) { d.calibrator_off(); }},
                           {"haltcover", [](D& d) { d.halt_cover(); }, true}});
    }
    SECTION("Camera") {
        using D = alpacacore::CameraDriver;
        check_commands<D>(Kind::Camera, &remote::create_remotealpaca_camera, [](D& d) { d.set_cooler_on(false); },
                          {{"startexposure", [](D& d) { d.start_exposure(1.0, true); }},
                           {"pulseguide", [](D& d) { d.pulse_guide(0, 100); }},
                           {"binx", [](D& d) { d.set_bin_x(1); }},
                           {"biny", [](D& d) { d.set_bin_y(1); }},
                           {"numx", [](D& d) { d.set_num_x(10); }},
                           {"numy", [](D& d) { d.set_num_y(10); }},
                           {"startx", [](D& d) { d.set_start_x(0); }},
                           {"starty", [](D& d) { d.set_start_y(0); }},
                           {"gain", [](D& d) { d.set_gain(1); }},
                           {"offset", [](D& d) { d.set_offset(1); }},
                           {"readoutmode", [](D& d) { d.set_readout_mode(0); }},
                           {"fastreadout", [](D& d) { d.set_fast_readout(true); }},
                           {"cooleron", [](D& d) { d.set_cooler_on(true); }},
                           {"setccdtemperature", [](D& d) { d.set_set_ccd_temperature(-5.0); }},
                           {"subexposureduration", [](D& d) { d.set_sub_exposure_duration(1.0); }},
                           {"imagearray", [](D& d) { static_cast<void>(d.get_image_array()); }},
                           {"abortexposure", [](D& d) { d.abort_exposure(); }, true},
                           {"stopexposure", [](D& d) { d.stop_exposure(); }, true}});
    }
    SECTION("Telescope") {
        using D = alpacacore::TelescopeDriver;
        check_commands<D>(
            Kind::Telescope, &remote::create_remotealpaca_telescope, [](D& d) { d.set_park(); },
            {{"slewsettletime", [](D& d) { d.set_slew_settle_time(1); }},
             {"guideraterightascension", [](D& d) { d.set_guide_rate({0.004, 0.004}); }},
             {"guideratedeclination", [](D& d) { d.set_guide_rate_declination(0.004); }},
             {"declinationrate", [](D& d) { d.set_declination_rate(0.0); }},
             {"rightascensionrate", [](D& d) { d.set_right_ascension_rate(0.0); }},
             {"doesrefraction", [](D& d) { d.set_does_refraction(true); }},
             {"siteelevation", [](D& d) { d.set_site_elevation(10.0); }},
             {"sitelatitude", [](D& d) { d.set_site_latitude(10.0); }},
             {"sitelongitude", [](D& d) { d.set_site_longitude(10.0); }},
             {"targetdeclination", [](D& d) { d.set_target_declination(10.0); }},
             {"targetrightascension", [](D& d) { d.set_target_right_ascension(10.0); }},
             {"trackingrate", [](D& d) { d.set_tracking_rate(0); }},
             {"utcdate", [](D& d) { d.set_utc_date(std::chrono::system_clock::now()); }},
             {"tracking", [](D& d) { d.set_tracking(true); }},
             {"sideofpier", [](D& d) { d.set_side_of_pier(1); }},
             {"destinationsideofpier", [](D& d) { static_cast<void>(d.get_destination_side_of_pier(1.0, 2.0)); }},
             {"moveaxis", [](D& d) { d.move_axis(0, 1.0); }},
             {"pulseguide", [](D& d) { d.pulse_guide(0, 100); }},
             {"slewtocoordinatesasync", [](D& d) { d.slew_to_coordinates_async(1.0, 2.0); }},
             {"slewtotargetasync", [](D& d) { d.slew_to_target_async(); }},
             {"slewtoaltazasync", [](D& d) { d.slew_to_alt_az_async(50.0, 10.0); }},
             {"park", [](D& d) { d.park(); }},
             {"findhome", [](D& d) { d.find_home(); }},
             {"unpark", [](D& d) { d.unpark(); }},
             {"setpark", [](D& d) { d.set_park(); }},
             {"synctocoordinates", [](D& d) { d.sync_to_coordinates(1.0, 2.0); }},
             {"synctotarget", [](D& d) { d.sync_to_target(); }},
             {"synctoaltaz", [](D& d) { d.sync_to_alt_az(50.0, 10.0); }},
             {"moveaxis", [](D& d) { d.move_axis(0, 0.0); }, true},
             {"abortslew", [](D& d) { d.abort_slew(); }, true}});
    }
    SECTION("ObservingConditions") {
        using D = alpacacore::ObservingConditionsDriver;
        check_commands<D>(
            Kind::ObservingConditions, &remote::create_remotealpaca_observingconditions, [](D& d) { d.refresh(); },
            {{"averageperiod", [](D& d) { d.set_average_period(1.0); }}, {"refresh", [](D& d) { d.refresh(); }}});
    }
    SECTION("Switch") {
        using D = alpacacore::SwitchDriver;
        check_commands<D>(Kind::Switch, &remote::create_remotealpaca_switch, [](D& d) { d.set_switch(0, false); },
                          {{"setswitch", [](D& d) { d.set_switch(0, true); }},
                           {"setswitchvalue", [](D& d) { d.set_switch_value(1, 50.0); }},
                           {"setasync", [](D& d) { d.set_async(1, true); }},
                           {"setasyncvalue", [](D& d) { d.set_async_value(1, 50.0); }},
                           {"setswitchname", [](D& d) { d.set_switch_name(1, "Heater"); }}});
    }
}

TEST_CASE("Remote Alpaca commands - an AbortSlew sent while a Disconnect joins the command slot goes out",
          "[remotealpaca][unit][link]") {
    Latch returned;
    std::atomic<bool> armed{false};
    std::atomic<int> answered{0};
    std::atomic<bool> queued{false};
    std::atomic<int> codes[2] = {-2, -2};
    Rig<alpacacore::TelescopeDriver> rig(Kind::Telescope, &remote::create_remotealpaca_telescope);
    auto& telescope = *rig.driver;
    // Holds the thread of the first body started once armed, after that body has answered: the slot's join waits for
    // it.
    remote::set_command_spawn_for_testing(telescope, [&](std::function<void()> body) {
        return std::thread([&returned, hold = armed.exchange(false), body = std::move(body)] {
            body();
            if (hold) returned.block();
        });
    });
    rig.connect();
    armed = true;
    std::thread disconnecter([&] { telescope.set_connected(false); });  // its jog stops are that first body
    CHECK(returned.wait_entered());
    // The pause lets the Disconnect begin the join, which the held thread keeps open: Connected stays true meanwhile.
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK(telescope.get_connected());
    // Two AbortSlews: the second finds the first past its Connected check, and waits for it. That shows both are in
    // before the Disconnect goes on, however late their threads start.
    remote::set_command_waiting_hook_for_testing(telescope, [&] { queued = true; });
    const auto abort = [&](int i) {
        codes[i] = worker_code_of([&] { telescope.abort_slew(); });
        ++answered;
    };
    std::thread first([&] { abort(0); });
    std::thread second([&] { abort(1); });
    // `answered`: a Disconnect that has not begun its join yet lets both through at once.
    CHECK(alpacacore::test::wait_until([&] { return queued.load() || answered.load() == 2; }));
    returned.release();
    first.join();
    second.join();
    disconnecter.join();
    CHECK(codes[0].load() == 0);
    CHECK(codes[1].load() == 0);
    CHECK(rig.sent("abortslew") == 2);
    CHECK_FALSE(telescope.get_connected());
}

// A GoTo stops this server's jogs before its own PUT. One from before a reconnect must be refused before that, or it
// stops the MoveAxis the client started in the new session.
TEST_CASE("Remote Alpaca commands - a GoTo from before a reconnect does not stop a MoveAxis of the new session",
          "[remotealpaca][unit][link]") {
    Latch first_body;
    Latch waiting;
    std::atomic<bool> held{false};
    std::atomic<int> code{-2};
    Rig<alpacacore::TelescopeDriver> rig(Kind::Telescope, &remote::create_remotealpaca_telescope);
    auto& telescope = *rig.driver;
    rig.connect();
    remote::set_command_hook_for_testing(telescope, [&] {
        if (!held.exchange(true)) first_body.block();
    });
    remote::set_command_waiting_hook_for_testing(telescope, [&] { waiting.block(); });
    std::thread first([&] { static_cast<void>(worker_code_of([&] { telescope.set_park(); })); });
    CHECK(first_body.wait_entered());
    std::thread slewer([&] { code = worker_code_of([&] { telescope.slew_to_coordinates_async(1.0, 2.0); }); });
    CHECK(waiting.wait_entered());  // checked while connected, waits for the order
    first_body.release();
    first.join();
    telescope.set_connected(false);
    rig.connect();
    telescope.move_axis(0, 1.0);
    CHECK(rig.sent("moveaxis") == 1);
    waiting.release();
    slewer.join();
    CHECK(code.load() == AlpacaError::NotConnected);
    CHECK(rig.sent("slewtocoordinatesasync") == 0);
    CHECK(rig.sent("moveaxis") == 1);  // no stop of the new session's jog
}
