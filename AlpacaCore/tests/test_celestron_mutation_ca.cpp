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
//
// #3274: cases for the Mull survivors of celestron_telescope_driver.cpp (group CA). Each case pins a value the driver
// puts on the wire or serves to a client, over the stateful FakeCelestronHandset behind a recording responder: the
// responder logs every command, can answer a command the handset does not model, and can make the position drift.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"  // settle_connected
#include "driver_rig.h"
#include "fake_celestron_handset.h"
#include "fake_mount_server.h"
#include "fake_task_clock.h"

namespace {

using alpacacore::test::CelestronTracking;
using alpacacore::test::FakeCelestronHandset;
using alpacacore::test::wait_until;
using namespace std::chrono_literals;
namespace cel = alpacacore::vendor::celestron;

constexpr double kSiderealDegPerSec = 15.0411 / 3600.0;  // the driver's sidereal rate

// The handset's 24-bit position field as the driver decodes it.
double field_degrees(std::uint32_t raw24) { return (static_cast<double>(raw24) / 16777216.0) * 360.0; }
double decode_hours_for_test(std::uint32_t raw24) { return (static_cast<double>(raw24) / 16777216.0) * 24.0; }

// The handset behind a responder that records every command and lets a case answer a command first (`answer`).
struct Rig {
    using Answer = std::function<std::optional<std::string>(const std::string&)>;

    explicit Rig(CelestronTracking tracking = CelestronTracking::EqNorth, std::string position = "12AB0500,20000500#")
        : handset(std::make_shared<FakeCelestronHandset>(clock, tracking, std::move(position))) {}

    ~Rig() {
        if (driver) CHECK_NOTHROW(driver->set_connected(false));
        driver.reset();
        server.reset();
    }

    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;

    // Starts the server and builds the driver (not connected).
    void build(std::optional<double> latitude = std::nullopt, std::optional<double> longitude = std::nullopt,
               std::optional<bool> sync_time = std::nullopt, int timeout_ms = 1000) {
        server = std::make_unique<alpacacore::test::FakeMountServer>([this](const std::string& chunk) {
            Answer first;
            {
                std::lock_guard<std::mutex> lock(mutex);
                commands.push_back(chunk);
                first = answer;
            }
            if (first) {
                if (auto reply = first(chunk)) return *reply;
            }
            return handset->responder()(chunk);
        });
        REQUIRE(server->ok());
        cel::ConnectionInfo info;
        info.type = cel::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = server->port();
        info.response_timeout_ms = timeout_ms;
        driver = cel::create_celestron_telescope_with_site(0, info, latitude, longitude, elevation, sync_time,
                                                           cel::CelestronAlignmentSetting::Auto, clock);
        cel::nexstar_seams_for_testing(*driver).slew_spawn.set(motion.spawn());
        cel::nexstar_seams_for_testing(*driver).stop_verify_spawn.set(motion.spawn());
        cel::nexstar_seams_for_testing(*driver).move_axis_cap_spawn.set(motion.spawn());
    }

    void connect() {
        REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
        REQUIRE(clock.wait_for_waiters(1, 5s));  // the poll must park before motion can advance time
    }

    void set_answer(Answer fn) {
        std::lock_guard<std::mutex> lock(mutex);
        answer = std::move(fn);
    }

    std::vector<std::string> sent(const std::function<bool(const std::string&)>& pred) {
        std::lock_guard<std::mutex> lock(mutex);
        std::vector<std::string> out;
        for (const auto& command : commands) {
            if (pred(command)) out.push_back(command);
        }
        return out;
    }
    int count(char first) {
        return static_cast<int>(sent([first](const std::string& c) { return !c.empty() && c[0] == first; }).size());
    }
    // AUX pass-throughs to `dev` with opcode `op`.
    std::vector<std::string> aux(unsigned char dev, unsigned char op) {
        return sent([dev, op](const std::string& c) {
            return c.size() >= 8 && c[0] == 'P' && static_cast<unsigned char>(c[2]) == dev &&
                   static_cast<unsigned char>(c[3]) == op;
        });
    }

    // Steps the clock `n` poll periods, each once the poll has parked on it again.
    void tick(int n = 1) {
        alpacacore::test::wait_for_a_parked_waiter(clock);
        for (int i = 0; i < n; ++i) alpacacore::test::tick(clock, std::chrono::seconds(1), std::chrono::seconds(5));
    }

    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::MotionWorker motion;
    std::shared_ptr<FakeCelestronHandset> handset;
    std::optional<double> elevation;  // the configured site elevation, set before build()
    std::mutex mutex;
    std::vector<std::string> commands;
    Answer answer;
    std::unique_ptr<alpacacore::test::FakeMountServer> server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
};

// Keep advancing a blocking slew's clock even on assertion unwind.
struct BlockingSlew {
    Rig& rig;
    std::atomic<bool> done{false};
    int code = -1;
    std::string message;
    std::thread worker;

    explicit BlockingSlew(Rig& mount, bool target = false)
        : rig(mount), worker([this, target] {
              try {
                  code = alpacacore::test::error_code_of(
                      [&] {
                          if (target)
                              rig.driver->slew_to_target();
                          else
                              rig.driver->slew_to_coordinates(5.5, 20.0);
                      },
                      &message);
              } catch (...) {
                  code = -1;
              }
              done.store(true);
          }) {
        rig.motion.state->id = worker.get_id();
    }
    // The clock does not know this thread before its first wait, so step_until() would run its whole limit out while
    // the slew is still on its first exchanges (#3712).
    void await_parked() {
        REQUIRE(alpacacore::test::wait_for_caller(rig.clock, worker.get_id(), [&] { return done.load(); }));
    }
    void join() {
        alpacacore::test::join_or_abort(worker, [&] { return done.load(); }, rig.clock, 250ms);
    }
    ~BlockingSlew() {
        if (worker.joinable()) join();
    }
};

// Answers the AUX opcodes the handset does not model with a bare acknowledgement.
Rig::Answer ack_aux(std::vector<unsigned char> ops) {
    return [ops = std::move(ops)](const std::string& c) -> std::optional<std::string> {
        if (c.size() >= 4 && c[0] == 'P') {
            for (const unsigned char op : ops) {
                if (static_cast<unsigned char>(c[3]) == op) return std::string("#");
            }
        }
        return std::nullopt;
    };
}

std::chrono::system_clock::time_point utc_at(int year, unsigned month, unsigned day, int hour, int minute, int second) {
    using namespace std::chrono;
    return sys_days{std::chrono::year{year} / std::chrono::month{month} / std::chrono::day{day}} + hours{hour} +
           minutes{minute} + seconds{second};
}

// The MC_AUX_GUIDE writes in wire order: {device, signed velocity, centiseconds}.
struct Guide {
    int device;
    int velocity;
    int cs;
};
std::vector<Guide> guides(Rig& rig) {
    std::vector<Guide> out;
    for (const auto& c : rig.sent([](const std::string& c) {
             return c.size() >= 8 && c[0] == 'P' && static_cast<unsigned char>(c[3]) == 0x26;
         })) {
        out.push_back(
            {static_cast<unsigned char>(c[2]), static_cast<signed char>(c[4]), static_cast<unsigned char>(c[5])});
    }
    return out;
}

}  // namespace

TEST_CASE("Celestron telescope - a Dec field of half a turn reads +90, not -90", "[celestron][telescope][mutation]") {
    Rig rig(CelestronTracking::EqNorth, "12AB0500,80000000#");
    rig.build();
    rig.connect();
    CHECK(rig.driver->get_declination() == 90.0);
}

TEST_CASE("Celestron telescope - UTCDate writes the zone's local time, zone hours and no DST",
          "[celestron][telescope][mutation][clock]") {
    alpacacore::test::TimeZoneGuard zone("<+03>-3");
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->set_utc_date(utc_at(2026, 1, 15, 10, 20, 30)));
    const auto writes = rig.sent([](const std::string& c) { return !c.empty() && c[0] == 'H'; });
    REQUIRE(writes.size() == 1);
    REQUIRE(writes[0].size() == 9);
    const auto byte = [&](int i) { return static_cast<int>(static_cast<unsigned char>(writes[0][i])); };
    CHECK(byte(1) == 13);  // local hour
    CHECK(byte(2) == 20);
    CHECK(byte(3) == 30);
    CHECK(byte(4) == 1);   // month
    CHECK(byte(5) == 15);  // day
    CHECK(byte(6) == 26);  // year % 100
    CHECK(byte(7) == 3);   // zone hours east
    CHECK(byte(8) == 0);   // no DST
}

TEST_CASE("Celestron telescope - a mount clock with DST on reads UTCDate an hour behind its local time",
          "[celestron][telescope][mutation][clock]") {
    Rig rig;
    rig.build();
    rig.set_answer([](const std::string& c) -> std::optional<std::string> {
        if (c == "h") return std::string{12, 0, 0, 1, 15, 26, 0, 1, '#'};  // 12:00 local, zone 0, DST on
        return std::nullopt;
    });
    rig.connect();
    const auto served = rig.driver->get_utc_date();
    const auto expected = utc_at(2026, 1, 15, 11, 0, 0);
    CHECK(std::abs(std::chrono::duration<double>(served - expected).count()) < 60.0);
}

TEST_CASE("Celestron telescope - the default guide rates are 7.5 arcsec/s on both axes",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.build();
    rig.connect();
    const auto rate = rig.driver->get_guide_rate();
    CHECK(rate.ra == Catch::Approx(7.5 / 3600.0));
    CHECK(rate.dec == Catch::Approx(7.5 / 3600.0));
}

TEST_CASE("Celestron telescope - a focal length of zero is accepted", "[celestron][telescope][mutation]") {
    Rig rig;
    rig.build();
    REQUIRE_NOTHROW(rig.driver->set_focal_length(0.0));
    rig.connect();
    CHECK(rig.driver->get_focal_length() == 0.0);
}

TEST_CASE("Celestron telescope - GuideRate writes each axis's percentage of sidereal and accepts zero",
          "[celestron][telescope][mutation][guide]") {
    Rig rig;
    rig.build();
    rig.set_answer(ack_aux({0x46}));
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->set_guide_rate({0.5 * kSiderealDegPerSec, 0.25 * kSiderealDegPerSec}));
    const auto ra = rig.aux(0x10, 0x46);
    const auto dec = rig.aux(0x11, 0x46);
    REQUIRE(ra.size() == 1);
    REQUIRE(dec.size() == 1);
    CHECK(static_cast<unsigned char>(ra[0][4]) == 128);  // 50 % of 256
    CHECK(static_cast<unsigned char>(dec[0][4]) == 64);  // 25 %
    REQUIRE_NOTHROW(rig.driver->set_guide_rate({0.0, 0.0}));
    CHECK(rig.driver->get_guide_rate().ra == 0.0);
}

TEST_CASE("Celestron telescope - PulseGuide sends each direction to its motor at the axis's guide rate",
          "[celestron][telescope][mutation][guide]") {
    Rig rig;
    rig.build();
    rig.set_answer(ack_aux({0x46}));
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->set_guide_rate({0.5 * kSiderealDegPerSec, 0.25 * kSiderealDegPerSec}));
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));  // North
    REQUIRE_NOTHROW(rig.driver->pulse_guide(1, 100));  // South
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 100));  // East
    REQUIRE_NOTHROW(rig.driver->pulse_guide(3, 100));  // West
    const auto sent = guides(rig);
    REQUIRE(sent.size() == 4);
    // Dec (0x11) at 25 %, its sign flipped on the West pier ('W'); RA (0x10) at 50 %, East negative.
    CHECK(sent[0].device == 0x11);
    CHECK(sent[0].velocity == -25);
    CHECK(sent[1].device == 0x11);
    CHECK(sent[1].velocity == 25);
    CHECK(sent[2].device == 0x10);
    CHECK(sent[2].velocity == -50);
    CHECK(sent[3].device == 0x10);
    CHECK(sent[3].velocity == 50);
    CHECK(sent[0].cs == 10);
}

TEST_CASE("Celestron telescope - after a pulse RA and Dec serve the baseline plus the pulse's expected motion",
          "[celestron][telescope][mutation][guide]") {
    Rig rig(CelestronTracking::EqNorth, "00000000,20000500#");
    rig.build();
    rig.set_answer(ack_aux({0x46}));
    rig.connect();
    const double ra_rate = 0.5 * kSiderealDegPerSec;
    const double dec_rate = 0.25 * kSiderealDegPerSec;
    REQUIRE_NOTHROW(rig.driver->set_guide_rate({ra_rate, dec_rate}));
    const double dec0 = field_degrees(0x200005);

    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 2000));  // North: Dec rises
    CHECK(rig.driver->get_declination() == Catch::Approx(dec0 + 2.0 * dec_rate).epsilon(1e-12));
    REQUIRE_NOTHROW(rig.driver->pulse_guide(1, 2000));  // South: Dec falls
    CHECK(rig.driver->get_declination() == Catch::Approx(dec0 - 2.0 * dec_rate).epsilon(1e-12));

    // West from RA 0 h: RA wraps to just under 24 h.
    REQUIRE_NOTHROW(rig.driver->pulse_guide(3, 2000));
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(24.0 - 2.0 * ra_rate / 15.0).epsilon(1e-12));
    // A zero-length pulse from RA 0 h serves 0 h, not 24 h.
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 0));
    CHECK(rig.driver->get_right_ascension() == 0.0);
}

TEST_CASE("Celestron telescope - a 6 s pulse goes out as three chained guide commands",
          "[celestron][telescope][mutation][guide]") {
    Rig rig;
    rig.build();
    rig.connect();
    cel::nexstar_seams_for_testing(*rig.driver).pulse_spawn.set(rig.motion.spawn());
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 6000));
    for (int i = 0; i < 40 && guides(rig).size() < 3; ++i) {
        if (!rig.motion.parked(rig.clock)) break;
        rig.clock.advance(std::chrono::milliseconds(250));
        rig.clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    const auto sent = guides(rig);
    REQUIRE(sent.size() == 3);
    CHECK(sent[0].cs == 255);
    CHECK(sent[1].cs == 255);
    CHECK(sent[2].cs == 90);
}

TEST_CASE("Celestron telescope - a precise Sync sends the 24-bit position and sets the target",
          "[celestron][telescope][mutation][sync]") {
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(1.8, 45.5));
    const auto syncs = rig.sent([](const std::string& c) { return !c.empty() && (c[0] == 's' || c[0] == 'S'); });
    REQUIRE(syncs.size() == 1);
    char expected[32];
    std::snprintf(expected, sizeof(expected), "s%06X00,%06X00",
                  static_cast<unsigned>(std::round(1.8 * 15.0 / 360.0 * 16777216.0)),
                  static_cast<unsigned>(std::round(45.5 / 360.0 * 16777216.0)));
    CHECK(syncs[0] == expected);
    CHECK(rig.driver->get_target_right_ascension() == 1.8);
    CHECK(rig.driver->get_target_declination() == 45.5);
}

TEST_CASE("Celestron telescope - a Sync with no hand controller sets both motor positions",
          "[celestron][telescope][mutation][sync]") {
    Rig rig;
    rig.handset->firmware_major.store(0);
    rig.handset->firmware_minor.store(0);
    rig.build();
    rig.set_answer(ack_aux({0x04}));
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(1.8, 45.5));
    const auto value = [](const std::string& c) {
        return (static_cast<unsigned>(static_cast<unsigned char>(c[4])) << 16) |
               (static_cast<unsigned>(static_cast<unsigned char>(c[5])) << 8) |
               static_cast<unsigned>(static_cast<unsigned char>(c[6]));
    };
    const auto ra = rig.aux(0x10, 0x04);
    const auto dec = rig.aux(0x11, 0x04);
    REQUIRE(ra.size() == 1);
    REQUIRE(dec.size() == 1);
    CHECK(value(ra[0]) == static_cast<unsigned>(std::round(1.8 * 15.0 / 360.0 * 16777216.0)));
    CHECK(value(dec[0]) == static_cast<unsigned>(std::round(45.5 / 360.0 * 16777216.0)));
}

TEST_CASE("Celestron telescope - a MoveAxis leaves AtHome false", "[celestron][telescope][mutation]") {
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 1.0));
    CHECK_FALSE(rig.driver->get_at_home());
    REQUIRE_NOTHROW(rig.driver->move_axis(0, 0.0));
}

TEST_CASE("Celestron telescope - Tracking can be turned on while a Park's GOTO is still running",
          "[celestron][telescope][mutation][park]") {
    Rig rig;
    rig.handset->goto_never_ends.store(true);
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() > 0; }, 5s));
    const int writes = rig.handset->t_count.load();
    REQUIRE_NOTHROW(rig.driver->set_tracking(true));
    CHECK(rig.handset->t_count.load() == writes + 1);
}

TEST_CASE("Celestron telescope - with no hand controller the poll reads the motors, never the HC",
          "[celestron][telescope][mutation][snapshot]") {
    Rig rig;
    rig.handset->firmware_major.store(0);
    rig.handset->firmware_minor.store(0);
    rig.build();
    rig.connect();
    rig.tick(3);
    CHECK(rig.count('e') == 0);
    CHECK(rig.count('E') == 0);
    CHECK(rig.count('L') == 0);
    CHECK_FALSE(rig.aux(0x10, 0x13).empty());  // MC_SLEW_DONE
    CHECK_FALSE(rig.aux(0x10, 0x01).empty());  // MC_GET_POSITION
}

TEST_CASE("Celestron telescope - the poll reads alt/az on every fourth tick only",
          "[celestron][telescope][mutation][snapshot]") {
    Rig rig;
    rig.build();
    rig.connect();
    rig.tick(1);
    const int before = rig.count('z');
    rig.tick(8);
    CHECK(rig.count('z') - before == 2);
}

TEST_CASE("Celestron telescope - a site the connect could not read is read by a later poll and cached",
          "[celestron][telescope][mutation][snapshot][site]") {
    Rig rig;
    rig.handset->w_unanswered.store(true);
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    rig.tick(1);  // the first full tick tries the site and fails it
    rig.handset->w_unanswered.store(false);
    alpacacore::test::advance_polling(rig.clock, std::chrono::seconds(36));
    REQUIRE(wait_until(
        [&] {
            try {
                (void)rig.driver->get_site_latitude();
                return true;
            } catch (const std::exception&) {
                return false;
            }
        },
        2s));
    CHECK(rig.driver->get_site_latitude() == 0.0);
    CHECK(rig.driver->get_site_longitude() == 0.0);
    const int reads = rig.count('w');
    alpacacore::test::advance_polling(rig.clock, std::chrono::seconds(36));
    CHECK(rig.count('w') == reads);  // cached: no more site reads
}

TEST_CASE("Celestron telescope - SiteLatitude and SiteLongitude writes keep the other coordinate",
          "[celestron][telescope][mutation][site]") {
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->set_site_latitude(10.5));
    CHECK(rig.driver->get_site_longitude() == 0.0);
    REQUIRE_NOTHROW(rig.driver->set_site_longitude(20.25));
    const auto writes = rig.sent([](const std::string& c) { return !c.empty() && c[0] == 'W'; });
    REQUIRE(writes.size() == 2);
    CHECK(static_cast<int>(writes[0][1]) == 10);  // latitude degrees
    CHECK(static_cast<int>(writes[0][2]) == 30);  // minutes
    CHECK(static_cast<int>(writes[0][5]) == 0);   // the mount's longitude kept
    CHECK(static_cast<int>(writes[1][1]) == 10);  // the written latitude kept
    CHECK(static_cast<int>(writes[1][5]) == 20);
    CHECK(static_cast<int>(writes[1][6]) == 15);
    CHECK(rig.driver->get_site_latitude() == 10.5);
    CHECK(rig.driver->get_site_longitude() == 20.25);
}

namespace {

// One hour west of the local sidereal time at longitude 0 (the fake's site), the driver's own GMST formula: a GOTO
// there never needs the forced meridian flip on the fake's 'W' pier (as in test_celestron_async_slew_failure.cpp).
double lst_hours_at_0() {
    const double days =
        std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() / 86400.0;
    const double d = 2440587.5 + days - 2451545.0;
    return std::fmod(std::fmod(280.46061837 + 360.98564736629 * d, 360.0) + 360.0, 360.0) / 15.0;
}
double no_flip_ra_hours() { return std::fmod(lst_hours_at_0() - 1.0 + 24.0, 24.0); }

// step_until() with the limit as a count of 250 ms steps.
bool step_until(Rig& rig, const std::function<bool()>& pred, int steps = 200) {
    return alpacacore::test::step_until(rig.clock, pred, {.limit = 250ms * steps, .rendezvous = 20s});
}

// Slewing as a value, or the message of what it raised.
std::string slewing_text(alpacacore::TelescopeDriver& driver) {
    try {
        return driver.get_slewing() ? "true" : "false";
    } catch (const std::exception& ex) {
        return ex.what();
    }
}

// The RA of the last HC GOTO, in hours.
double goto_ra_hours(FakeCelestronHandset& handset) {
    const std::string text = handset.goto_text();
    REQUIRE(text.size() >= 7);
    return static_cast<double>(std::stoul(text.substr(1, 6), nullptr, 16)) / 16777216.0 * 24.0;
}

// The RA bias of the last GOTO to `target`, in arcseconds.
double goto_bias_arcsec(FakeCelestronHandset& handset, double target) {
    double delta = goto_ra_hours(handset) - target;
    if (delta > 12.0) delta -= 24.0;
    if (delta < -12.0) delta += 24.0;
    return delta * 54000.0;
}

// An async slew that lands, stepped on the clock.
void slew_and_land(Rig& rig, double ra, double dec) {
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(ra, dec));
    REQUIRE(step_until(rig, [&] { return slewing_text(*rig.driver) == "false"; }, 200));
}

// An RA/Dec position reply whose fields move on every read: `ra` and `dec` say which field moves.
Rig::Answer drifting_position(bool ra, bool dec) {
    auto reads = std::make_shared<std::atomic<unsigned>>(0);
    return [=](const std::string& c) -> std::optional<std::string> {
        if (c.empty() || (c[0] != 'e' && c[0] != 'E')) return std::nullopt;  // alt/az stays still
        const unsigned step = 0x400 * reads->fetch_add(1);
        char text[32];
        std::snprintf(text, sizeof(text), "%06X00,%06X00#", (0x12AB05 + (ra ? step : 0)) & 0xFFFFFFu,
                      (0x200005 + (dec ? step : 0)) & 0xFFFFFFu);
        return std::string(text);
    };
}

// MC_GET_POSITION replies of `device` that move on every read.
Rig::Answer drifting_motor(unsigned char device) {
    auto reads = std::make_shared<std::atomic<unsigned>>(0);
    return [=](const std::string& c) -> std::optional<std::string> {
        if (c.size() < 4 || c[0] != 'P' || static_cast<unsigned char>(c[2]) != device ||
            static_cast<unsigned char>(c[3]) != 0x01) {
            return std::nullopt;
        }
        const unsigned value = (0x200005 + 0x400 * reads->fetch_add(1)) & 0xFFFFFFu;
        return std::string{static_cast<char>((value >> 16) & 0xFF), static_cast<char>((value >> 8) & 0xFF),
                           static_cast<char>(value & 0xFF), '#'};
    };
}

// MC_SLEW_DONE of `device` answers "still slewing".
Rig::Answer motor_never_done(unsigned char device) {
    return [=](const std::string& c) -> std::optional<std::string> {
        if (c.size() >= 4 && c[0] == 'P' && static_cast<unsigned char>(c[2]) == device &&
            static_cast<unsigned char>(c[3]) == 0x13) {
            return std::string("\x00#", 2);
        }
        return std::nullopt;
    };
}

// Jogs `axis` until the 60 s cap stops it and its stop check ends; returns what Slewing raises.
std::string cap_outcome(Rig& rig, int axis) {
    REQUIRE_NOTHROW(rig.driver->move_axis(axis, 1.0));
    const auto settled = [&] {
        const std::string text = slewing_text(*rig.driver);
        return text != "true" && text != "false";
    };
    REQUIRE(step_until(rig, settled, 400));
    return slewing_text(*rig.driver);
}

constexpr const char* kCapStopped = "ran 60 s, the longest allowed; the driver stopped it";

}  // namespace

TEST_CASE("Celestron telescope - the first slew after a Sync keeps the RA offset, the next one learns it",
          "[celestron][telescope][mutation][ra-offset]") {
    Rig rig;  // model 24 (CGX-L): the offset starts at 27 arcsec
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(decode_hours_for_test(0x12AB05), field_degrees(0x200005)));
    const double ra = no_flip_ra_hours();
    slew_and_land(rig, ra, 20.0);  // skipped: the first slew after the Sync
    CHECK(goto_bias_arcsec(*rig.handset, ra) == Catch::Approx(27.0).margin(0.5));
    slew_and_land(rig, ra, 21.0);  // learns from its landing 27 arcsec east of the target
    CHECK(goto_bias_arcsec(*rig.handset, ra) == Catch::Approx(27.0).margin(0.5));
    slew_and_land(rig, ra, 22.0);
    CHECK(goto_bias_arcsec(*rig.handset, ra) == Catch::Approx(13.5).margin(0.5));
}

TEST_CASE("Celestron telescope - a landing more than 30 arcsec off is not learned into the RA offset",
          "[celestron][telescope][mutation][ra-offset]") {
    Rig rig;
    rig.build();
    rig.connect();
    const double ra = no_flip_ra_hours();
    char pinned[32];
    std::snprintf(pinned, sizeof(pinned), "%06X00,%06X00#",
                  static_cast<unsigned>(std::round((ra + 45.0 / 54000.0) / 24.0 * 16777216.0)) & 0xFFFFFFu,
                  static_cast<unsigned>(std::round(20.0 / 360.0 * 16777216.0)));
    rig.handset->set_position(pinned);
    slew_and_land(rig, ra, 20.0);
    rig.handset->set_position("");  // the landing model answers again
    slew_and_land(rig, ra, 21.0);
    CHECK(goto_bias_arcsec(*rig.handset, ra) == Catch::Approx(27.0).margin(0.5));
}

TEST_CASE("Celestron telescope - a MoveAxis cap stop is verified on the jogged axis's own coordinate",
          "[celestron][telescope][mutation][cap]") {
    SECTION("RA moves under an RA jog: not verified") {
        Rig rig;
        rig.build();
        rig.set_answer(drifting_position(true, false));
        rig.connect();
        CHECK(cap_outcome(rig, 0).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
    SECTION("Dec moves under a Dec jog: not verified") {
        Rig rig;
        rig.build();
        rig.set_answer(drifting_position(false, true));
        rig.connect();
        CHECK(cap_outcome(rig, 1).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
    SECTION("the hand controller's GOTO flag stays up: not verified") {
        Rig rig;
        rig.build();
        rig.set_answer([](const std::string& c) -> std::optional<std::string> {
            if (c == "L") return std::string("1#");
            return std::nullopt;
        });
        rig.connect();
        CHECK(cap_outcome(rig, 0).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
}

TEST_CASE("Celestron telescope - with no hand controller a cap stop is verified on the motor's own position",
          "[celestron][telescope][mutation][cap]") {
    const auto no_hc = [](Rig& rig) {
        rig.handset->firmware_major.store(0);
        rig.handset->firmware_minor.store(0);
    };
    SECTION("RA motor moves: not verified") {
        Rig rig;
        no_hc(rig);
        rig.build();
        rig.set_answer(drifting_motor(0x10));
        rig.connect();
        CHECK(cap_outcome(rig, 0).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
    SECTION("Dec motor moves: not verified") {
        Rig rig;
        no_hc(rig);
        rig.build();
        rig.set_answer(drifting_motor(0x11));
        rig.connect();
        CHECK(cap_outcome(rig, 1).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
    SECTION("the motor reports its slew not done: not verified") {
        Rig rig;
        no_hc(rig);
        rig.build();
        rig.set_answer(motor_never_done(0x10));
        rig.connect();
        CHECK(cap_outcome(rig, 0).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
    SECTION("a still motor: verified") {
        Rig rig;
        no_hc(rig);
        rig.build();
        rig.connect();
        CHECK(cap_outcome(rig, 0).find(kCapStopped) != std::string::npos);
    }
}

TEST_CASE("Celestron telescope - AbortSlew during an RA pulse verifies its stop",
          "[celestron][telescope][mutation][guide]") {
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 100));
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK(rig.driver->get_slewing());  // the stop check runs
}

TEST_CASE("Celestron telescope - AbortSlew of a GOTO the hand controller reports verifies its stop",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.build();
    rig.connect();
    rig.set_answer([](const std::string& c) -> std::optional<std::string> {
        if (c == "L") return std::string("1#");
        return std::nullopt;
    });
    rig.tick(1);
    REQUIRE(rig.driver->get_slewing());
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    CHECK(rig.driver->get_slewing());
}

TEST_CASE("Celestron telescope - AbortSlew of a mount at rest starts no stop check, answered or not",
          "[celestron][telescope][mutation][abort]") {
    Rig rig;
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    rig.tick(2);
    REQUIRE_FALSE(rig.driver->get_slewing());
    const auto bodies = rig.clock.task_start_count();
    SECTION("the mount answers the stops") {
        REQUIRE_NOTHROW(rig.driver->abort_slew());
        CHECK_FALSE(rig.driver->get_slewing());
    }
    SECTION("the mount leaves the stops unanswered") {
        rig.handset->reject_stop.store(true);
        alpacacore::test::require_alpaca_error([&] { rig.driver->abort_slew(); },
                                               alpacacore::AlpacaError::DriverException);
        rig.handset->reject_stop.store(false);
        const int stops = rig.count('M');
        rig.tick(5);
        CHECK(rig.count('M') == stops);  // no stop is sent again
    }
    CHECK(rig.clock.task_start_count() == bodies);
}

TEST_CASE("Celestron telescope - an Unpark whose stop failed keeps its own failure through the stop check",
          "[celestron][telescope][mutation][park]") {
    Rig rig;
    rig.handset->goto_never_ends.store(true);
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    alpacacore::test::MotionWorker verification;
    cel::nexstar_seams_for_testing(*rig.driver).stop_verify_spawn.set(verification.spawn());
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() > 0; }, 5s));
    rig.handset->reject_stop.store(true);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->unpark(); }) == alpacacore::AlpacaError::DriverException);
    (void)step_until(rig, [] { return false; }, 40);
    CHECK(verification.state->id.load() != std::thread::id{});  // #3921
    CHECK(slewing_text(*rig.driver).find("Unpark could not stop the park slew") != std::string::npos);
}

TEST_CASE("Celestron telescope - EQ tracking at latitude 0 is EQ North", "[celestron][telescope][mutation]") {
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->set_tracking(true));
    const auto writes = rig.sent([](const std::string& c) { return c.size() == 2 && c[0] == 'T'; });
    REQUIRE_FALSE(writes.empty());
    CHECK(static_cast<int>(writes.back()[1]) == 2);
}

TEST_CASE("Celestron telescope - an Alt-Az mount at latitude 0 parks 12 h from the meridian",
          "[celestron][telescope][mutation][park]") {
    Rig rig;
    rig.handset->model_id.store(FakeCelestronHandset::kCpcModel);  // Alt-Az
    rig.handset->pier_side.store('0');
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() > 0; }, 5s));
    double delta = std::fabs(goto_ra_hours(*rig.handset) - std::fmod(lst_hours_at_0() + 12.0, 24.0));
    if (delta > 12.0) delta = 24.0 - delta;
    CHECK(delta < 0.2);
}

TEST_CASE("Celestron telescope - a CGE with no hand controller firmware refuses EQ tracking",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store(5);  // CGE
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.set_answer([](const std::string& c) -> std::optional<std::string> {
        if (c == "V") return std::string();  // no reply
        return std::nullopt;
    });
    rig.connect();
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->set_tracking(true); }) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(rig.count('e') == 0);  // no firmware answer: no hand controller, the motors are read
}

TEST_CASE("Celestron telescope - with no hand controller Slewing reads both motors",
          "[celestron][telescope][mutation][snapshot]") {
    Rig rig;
    rig.handset->firmware_major.store(0);
    rig.handset->firmware_minor.store(0);
    rig.build();
    rig.connect();
    rig.tick(1);
    CHECK_FALSE(rig.driver->get_slewing());
    rig.set_answer(motor_never_done(0x11));
    rig.tick(1);
    CHECK(rig.driver->get_slewing());
}

TEST_CASE("Celestron telescope - with no hand controller a Park waits for both motors",
          "[celestron][telescope][mutation][park]") {
    for (const unsigned char device : {0x10, 0x11}) {
        CAPTURE(static_cast<int>(device));
        Rig rig;
        rig.handset->firmware_major.store(0);
        rig.handset->firmware_minor.store(0);
        rig.build();
        rig.connect();
        REQUIRE_NOTHROW(rig.driver->park());
        REQUIRE(wait_until([&] { return rig.handset->goto_count.load() >= 2; }, 5s));
        rig.set_answer(motor_never_done(device));
        (void)step_until(rig, [] { return false; }, 40);
        CHECK_FALSE(rig.driver->get_at_park());
    }
}

TEST_CASE("Celestron telescope - with no hand controller an async slew lands", "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->firmware_major.store(0);
    rig.handset->firmware_minor.store(0);
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    CHECK(step_until(rig, [&] { return slewing_text(*rig.driver) == "false"; }, 200));
}

TEST_CASE("Celestron telescope - a failed pier read skips the tracking read of the tick",
          "[celestron][telescope][mutation][snapshot]") {
    Rig rig;
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    rig.set_answer([](const std::string& c) -> std::optional<std::string> {
        if (c == "p") return std::string();  // no reply
        return std::nullopt;
    });
    const int pier_reads = rig.count('p');
    const int tracking_reads = rig.count('t');
    rig.tick(4);
    REQUIRE(rig.count('p') > pier_reads);  // a full tick ran
    CHECK(rig.count('t') == tracking_reads);
}

TEST_CASE("Celestron telescope - a landed GOTO releases a jogged axis for PulseGuide",
          "[celestron][telescope][mutation][motion-owner]") {
    for (const int axis : {0, 1}) {
        CAPTURE(axis);
        Rig rig;
        rig.handset->model_id.store('0');
        rig.handset->pier_side.store('0');
        rig.build();
        rig.connect();
        rig.driver->move_axis(axis, 0.5);
        slew_and_land(rig, 5.5, 20.0);
        CHECK_NOTHROW(rig.driver->pulse_guide(axis == 0 ? 2 : 0, 100));
    }
}

TEST_CASE("Celestron telescope - after a Dec jog took a GOTO's Dec axis, an RA pulse is refused (#3306)",
          "[celestron][telescope][mutation][motion-owner]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.handset->goto_never_ends.store(true);
    rig.build();
    rig.connect();
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*rig.driver, true);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.5));
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(2, 500); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    // The RA motor still slews and the Dec motor reports done: the refusal holds (the RA motor is the one asked).
    rig.handset->goto_never_ends.store(false);
    rig.set_answer(motor_never_done(0x10));
    (void)step_until(rig, [] { return false; }, 12);
    (void)alpacacore::vendor::celestron::poll_status_now_for_testing(*rig.driver);
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->pulse_guide(2, 500); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    rig.driver->abort_slew();
}

TEST_CASE("Celestron telescope - with raw motion commands allowed, CommandBlind sends a non-read without a reply",
          "[celestron][telescope][mutation][raw]") {
    Rig rig;
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    rig.driver->set_allow_raw_motion_commands(true);
    CHECK_NOTHROW(rig.driver->command_blind("x", true));  // the fake never answers x: a read would time out
    CHECK(rig.count('x') == 1);
    CHECK(rig.driver->command_string("M", true).empty());  // a motion command, allowed by the setting
}

TEST_CASE("Celestron telescope - CommandBool reads a reply of 1 as true", "[celestron][telescope][mutation][raw]") {
    Rig rig;
    rig.build();
    rig.connect();
    rig.set_answer([](const std::string& c) -> std::optional<std::string> {
        if (c == "L") return std::string("1#");
        return std::nullopt;
    });
    CHECK(rig.driver->command_bool("L", true));
}

TEST_CASE("Celestron telescope - AbortSlew during a blocking slew's settle time verifies its stop",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->set_slew_settle_time(5));
    std::atomic<bool> at_landing{false};
    cel::nexstar_seams_for_testing(*rig.driver).slewing_read.set([&](cel::SlewingReadStep step) {
        if (step == cel::SlewingReadStep::BlockingLanding) at_landing.store(true);
    });
    BlockingSlew slew(rig);
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    slew.await_parked();
    const bool landed = step_until(rig, [&] { return at_landing.load(); }, 40);
    if (landed) slew.await_parked();  // in the settle time
    bool verifying = false;
    if (landed) {
        rig.driver->abort_slew();
        verifying = rig.driver->get_slewing();
    }
    (void)step_until(rig, [&] { return slew.done.load(); }, 200);
    if (!slew.done.load()) rig.driver->set_connected(false);
    slew.join();
    REQUIRE(landed);
    CHECK(verifying);
}

TEST_CASE("Celestron telescope - SetPark during a blocking slew's settle time is refused (#3921)",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->set_slew_settle_time(5));
    std::atomic<bool> at_landing{false};
    cel::nexstar_seams_for_testing(*rig.driver).slewing_read.set([&](cel::SlewingReadStep step) {
        if (step == cel::SlewingReadStep::BlockingLanding) at_landing.store(true);
    });
    BlockingSlew slew(rig);
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    slew.await_parked();
    const bool landed = step_until(rig, [&] { return at_landing.load(); }, 40);
    bool slewing = false;
    int code = 0;
    if (landed) {
        slew.await_parked();  // in the settle time
        slewing = rig.driver->get_slewing();
        code = alpacacore::test::error_code_of([&] { rig.driver->set_park(); });
    }
    (void)step_until(rig, [&] { return slew.done.load(); }, 200);
    if (!slew.done.load()) rig.driver->set_connected(false);
    slew.join();
    REQUIRE(landed);
    CHECK(slewing);
    CHECK(code == alpacacore::AlpacaError::InvalidOperation);
}

TEST_CASE("Celestron telescope - an abandoned Park body leaves a newer Park running",
          "[celestron][telescope][mutation][park]") {
    std::atomic<int> reads{0};
    alpacacore::test::Latch latch;
    Rig rig;
    alpacacore::test::ReleaseLatchOnExit release{latch};
    rig.handset->goto_never_ends.store(true);
    rig.build();
    rig.connect();
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*rig.driver)
        .slewing_read.set([&](cel::SlewingReadStep step) {
            if (step != cel::SlewingReadStep::Status) return;
            if (reads.fetch_add(1) == 0) latch.block();  // the first Park's first status read waits here
        });
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(rig.motion.parked(rig.clock));
    rig.clock.advance(250ms);
    REQUIRE(latch.wait_entered());
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    rig.handset->goto_never_ends.store(false);
    REQUIRE_NOTHROW(rig.driver->park());  // the second Park
    latch.release();                      // the first Park's body finds itself superseded and abandons
    CHECK(step_until(rig, [&] { return rig.driver->get_at_park(); }, 200));
}

TEST_CASE("Celestron telescope - a Park waits out the slew settle time before AtPark",
          "[celestron][telescope][mutation][park]") {
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->set_slew_settle_time(10));
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() > 0; }, 5s));
    (void)step_until(rig, [] { return false; }, 24);  // 6 s: the GOTO has ended, the settle time has not
    CHECK_FALSE(rig.driver->get_at_park());
    CHECK(step_until(rig, [&] { return rig.driver->get_at_park(); }, 200));
}

TEST_CASE("Celestron telescope - two failed slew status reads after a connect do not fail a Park",
          "[celestron][telescope][mutation][park]") {
    Rig rig;
    rig.build();
    rig.connect();
    auto bad = std::make_shared<std::atomic<int>>(2);
    rig.set_answer([bad](const std::string& c) -> std::optional<std::string> {
        if (c == "L" && bad->fetch_sub(1) > 0) return std::string("01#");  // malformed
        return std::nullopt;
    });
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*rig.driver, true);
    REQUIRE_NOTHROW(rig.driver->park());
    CHECK(step_until(rig, [&] { return rig.driver->get_at_park(); }, 200));
    CHECK(slewing_text(*rig.driver) == "false");
}

TEST_CASE("Celestron telescope - two failed home status reads after a good one do not fail a FindHome",
          "[celestron][telescope][mutation][home]") {
    Rig rig;
    rig.handset->hold_home.store(true);
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->find_home());
    rig.tick(1);  // a good home read: in progress
    rig.handset->invalid_home_status.store(true);
    rig.tick(2);
    rig.handset->invalid_home_status.store(false);
    rig.handset->hold_home.store(false);
    rig.tick(1);
    CHECK(rig.driver->get_at_home());
    CHECK(slewing_text(*rig.driver) == "false");
}

TEST_CASE("Celestron telescope - an AbortSlew stop check reads the GOTO flag, or both motors with no hand controller",
          "[celestron][telescope][mutation][abort]") {
    const auto outcome = [](bool hc, const Rig::Answer& answer, int ignore_cancels) {
        Rig rig;
        rig.handset->model_id.store('0');
        rig.handset->pier_side.store('0');
        rig.handset->goto_never_ends.store(true);
        rig.handset->ignore_cancels.store(ignore_cancels);
        if (!hc) {
            rig.handset->firmware_major.store(0);
            rig.handset->firmware_minor.store(0);
        }
        rig.build();
        rig.connect();
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(wait_until([&] { return rig.handset->goto_count.load() >= 1; }, 5s));
        if (answer) rig.set_answer(answer);
        REQUIRE_NOTHROW(rig.driver->abort_slew());
        (void)step_until(rig, [&] { return slewing_text(*rig.driver) != "true"; }, 200);
        return slewing_text(*rig.driver);
    };
    CHECK(outcome(true, nullptr, 0) == "false");  // the cancel ends the GOTO: verified
    CHECK(outcome(true, nullptr, 100).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    CHECK(outcome(false, nullptr, 0) == "false");
    CHECK(outcome(false, motor_never_done(0x10), 0).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    CHECK(outcome(false, motor_never_done(0x11), 0).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
}

TEST_CASE("Celestron telescope - after AbortSlew ends a GOTO a jog took one axis from, the other axis pulses (#3306)",
          "[celestron][telescope][mutation][motion-owner]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.handset->goto_never_ends.store(true);
    rig.build();
    rig.connect();
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*rig.driver, true);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    REQUIRE_NOTHROW(rig.driver->move_axis(1, 0.5));
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    // The mount can answer the stop and move on, so the refusal ends with the check of the stop (#4014).
    CHECK(step_until(rig, [&] { return slewing_text(*rig.driver) == "false"; }, 200));
    CHECK_NOTHROW(rig.driver->pulse_guide(2, 100));
}

TEST_CASE("Celestron telescope - a FindHome whose dispatch and stops fail reports both failures",
          "[celestron][telescope][mutation][home]") {
    Rig rig;
    rig.handset->reject_level_start.store(true);
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    const int cancels = rig.count('M');
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->find_home(); }) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(rig.count('M') == cancels + 1);  // the failure stopped the mount
    rig.handset->reject_stop.store(true);
    std::string message;
    (void)alpacacore::test::error_code_of([&] { rig.driver->find_home(); }, &message);
    CHECK(message.find("stopping after failure failed") != std::string::npos);
    CHECK(slewing_text(*rig.driver).find("stopping after failure failed") != std::string::npos);
}

TEST_CASE("Celestron telescope - AbortSlew during a blocking slew's landing wait ends the slew at once",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.build();
    rig.connect();
    BlockingSlew slew(rig);
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    slew.await_parked();
    const auto goto_sent = rig.clock.now();
    rig.handset->unsettled.store(true);               // the landing never settles
    (void)step_until(rig, [] { return false; }, 16);  // past the GOTO's 1.5 s: in the landing wait
    REQUIRE(rig.clock.now() - goto_sent > 1500ms);    // a short walk would abort the GOTO instead
    REQUIRE_FALSE(slew.done.load());
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    const bool ended = step_until(rig, [&] { return slew.done.load(); }, 8);
    (void)step_until(rig, [&] { return slew.done.load(); }, 600);
    if (!slew.done.load()) rig.driver->set_connected(false);
    slew.join();
    CHECK(ended);
    CHECK(slew.code == alpacacore::AlpacaError::InvalidOperation);
}

TEST_CASE("Celestron telescope - a blocking slew whose status reads fail reports the failed stop too",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.handset->goto_never_ends.store(true);
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*rig.driver, true);
    BlockingSlew slew(rig);
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    slew.await_parked();
    rig.handset->malformed_slew_status.store(1);
    rig.handset->reject_stop.store(true);
    (void)step_until(rig, [&] { return slew.done.load(); }, 200);
    const bool ended = slew.done.load();  // by itself, not through the disconnect below
    if (!ended) rig.driver->set_connected(false);
    slew.join();
    REQUIRE(ended);
    CHECK(slew.message.find("stopping after failure failed") != std::string::npos);
}

TEST_CASE("Celestron telescope - a FindHome past its bound whose stop failed sends its stop again",
          "[celestron][telescope][mutation][home]") {
    Rig rig;
    rig.handset->hold_home.store(true);
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    alpacacore::test::MotionWorker verification;
    cel::nexstar_seams_for_testing(*rig.driver).stop_verify_spawn.set(verification.spawn());
    REQUIRE_NOTHROW(rig.driver->find_home());
    rig.handset->reject_stop.store(true);
    rig.set_answer([](const std::string& c) -> std::optional<std::string> {
        if (c == "L") return std::string("1#");  // the mount reads as moving: the stop check resends its stops
        return std::nullopt;
    });
    const int cancels = rig.count('M');
    alpacacore::test::advance_polling(rig.clock, std::chrono::seconds(305));
    (void)step_until(rig, [] { return false; }, 40);
    const std::string text = slewing_text(*rig.driver);
    CHECK(verification.state->id.load() != std::thread::id{});  // #3921
    CHECK(text.find("stopping after failure failed") != std::string::npos);
    CHECK(rig.count('M') - cancels == 3);  // the failure stop and two more
}

TEST_CASE("Celestron telescope - the cap of a jog that took one axis from a GOTO reports its stop's outcome",
          "[celestron][telescope][mutation][cap]") {
    for (const bool stops_fail : {false, true}) {
        CAPTURE(stops_fail);
        Rig rig;
        rig.handset->model_id.store('0');
        rig.handset->pier_side.store('0');
        rig.handset->goto_never_ends.store(true);
        rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
        rig.connect();
        REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
        rig.handset->reject_stop.store(stops_fail);
        const std::string text = cap_outcome(rig, 0);
        if (stops_fail) {
            CHECK(text.find("the stop failed") != std::string::npos);
        } else {
            CHECK(text.find(kCapStopped) != std::string::npos);
        }
    }
}

namespace {

// An async slew whose GOTO goes unanswered: its failure is stored and Slewing raises it.
void store_failed_slew(Rig& rig) {
    rig.handset->reject_goto.store(true);
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until(
        [&] {
            const std::string text = slewing_text(*rig.driver);
            return text != "true" && text != "false";
        },
        5s));
    rig.handset->reject_goto.store(false);
}

}  // namespace

TEST_CASE("Celestron telescope - FindHome sends the level start to both axes",
          "[celestron][telescope][mutation][home]") {
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->find_home());
    CHECK(rig.handset->level_start_count.load() == 2);
}

TEST_CASE("Celestron telescope - FindHome, Park and a blocking slew each clear a stored slew failure",
          "[celestron][telescope][mutation]") {
    SECTION("FindHome") {
        Rig rig;
        rig.handset->model_id.store('0');
        rig.handset->pier_side.store('0');
        rig.handset->hold_home.store(true);
        rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
        rig.connect();
        store_failed_slew(rig);
        REQUIRE_NOTHROW(rig.driver->find_home());
        CHECK(slewing_text(*rig.driver) == "true");
    }
    SECTION("Park, before its body runs") {
        alpacacore::test::Latch latch;
        Rig rig;
        alpacacore::test::ReleaseLatchOnExit release{latch};
        rig.handset->model_id.store('0');
        rig.handset->pier_side.store('0');
        rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
        rig.connect();
        store_failed_slew(rig);
        alpacacore::vendor::celestron::nexstar_seams_for_testing(*rig.driver)
            .slew_spawn.set(alpacacore::test::spawn_held_by(latch));
        REQUIRE_NOTHROW(rig.driver->park());
        CHECK(slewing_text(*rig.driver) == "true");
        latch.release();
    }
    SECTION("a blocking slew") {
        Rig rig;
        rig.handset->model_id.store('0');
        rig.handset->pier_side.store('0');
        rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
        rig.connect();
        store_failed_slew(rig);
        BlockingSlew slew(rig);
        slew.await_parked();
        (void)step_until(rig, [&] { return slew.done.load(); }, 200);
        if (!slew.done.load()) rig.driver->set_connected(false);
        slew.join();
        CHECK(slewing_text(*rig.driver) == "false");
    }
}

TEST_CASE("Celestron telescope - a failed Park or slew dispatch leaves no Slewing hold behind",
          "[celestron][telescope][mutation]") {
    for (const bool park : {true, false}) {
        CAPTURE(park);
        Rig rig;
        rig.handset->model_id.store('0');
        rig.handset->pier_side.store('0');
        rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
        rig.connect();
        if (park) {
            rig.handset->reject_goto.store(true);
            REQUIRE_NOTHROW(rig.driver->park());
            REQUIRE(wait_until(
                [&] {
                    const std::string text = slewing_text(*rig.driver);
                    return text != "true" && text != "false";
                },
                5s));
        } else {
            store_failed_slew(rig);
        }
        // Slewing raises before the stops go out. Unpark must not take over and clear the hold itself.
        REQUIRE(wait_until([&] { return rig.motion.state->exited.load(); }, 5s));
        REQUIRE_NOTHROW(rig.driver->unpark());        // clears the stored failure
        CHECK(slewing_text(*rig.driver) == "false");  // no 8 s hold, without advancing the clock
    }
}

TEST_CASE("Celestron telescope - a refused slew start on an idle mount leaves Slewing false",
          "[celestron][telescope][mutation][slot]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.build();
    rig.connect();
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*rig.driver)
        .slew_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    CHECK(alpacacore::test::error_code_of([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); }) != 0);
    CHECK(slewing_text(*rig.driver) == "false");
}

TEST_CASE("Celestron telescope - a failed MoveAxis or AbortSlew stop replaces a stored FindHome failure",
          "[celestron][telescope][mutation][home]") {
    for (const bool abort : {false, true}) {
        CAPTURE(abort);
        Rig rig;
        rig.handset->hold_home.store(true);
        rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
        rig.connect();
        REQUIRE_NOTHROW(rig.driver->find_home());
        rig.handset->invalid_home_status.store(true);
        rig.handset->reject_stop.store(true);
        REQUIRE(step_until(
            rig, [&] { return alpacacore::test::error_code_of([&] { (void)rig.driver->get_at_home(); }) != 0; }, 40));
        rig.handset->invalid_home_status.store(false);
        // The failed stop's check waits on the clock too (#3921), so a clock step could wake it and not the poll. With
        // both parked, a direct good poll clears the latched link fault; the home failure stays stored.
        REQUIRE(rig.clock.wait_for_waiters(2, 5s));
        REQUIRE(cel::poll_status_now_for_testing(*rig.driver));
        REQUIRE(rig.driver->get_link_fault().empty());
        REQUIRE(alpacacore::test::error_code_of([&] { (void)rig.driver->get_at_home(); }) != 0);
        CHECK(alpacacore::test::error_code_of([&] {
                  if (abort) {
                      rig.driver->abort_slew();
                  } else {
                      rig.driver->move_axis(0, 0.0);
                  }
              }) == alpacacore::AlpacaError::DriverException);
        CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_at_home(); }) == 0);
    }
}

TEST_CASE("Celestron telescope - a Disconnect during a blocking slew's wait ends it with NotConnected",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.handset->goto_never_ends.store(true);
    rig.build();
    rig.connect();
    BlockingSlew slew(rig);
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    REQUIRE(rig.clock.wait_for_waiter_thread(slew.worker.get_id(), std::chrono::seconds(5)));
    rig.driver->set_connected(false);
    slew.join();
    CHECK(slew.code == alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Celestron telescope - a pulse on an axis ends the position hold an earlier pulse put on it",
          "[celestron][telescope][mutation][guide]") {
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->pulse_guide(2, 2000));  // RA: holds Dec at 45 degrees
    rig.handset->set_position("12AB0500,22000500#");    // Dec moves on
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*rig.driver, false);
    REQUIRE(alpacacore::vendor::celestron::poll_status_now_for_testing(*rig.driver));
    REQUIRE_NOTHROW(rig.driver->pulse_guide(0, 100));  // Dec: its own pulse ends the hold on Dec
    (void)rig.driver->get_declination();               // the one-shot correction
    CHECK(rig.driver->get_declination() == Catch::Approx(field_degrees(0x220005)).margin(1e-6));
}

TEST_CASE("Celestron telescope - a Disconnect drops the handset firmware it reported",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.build();
    rig.connect();
    REQUIRE(rig.driver->get_device_firmware().has_value());
    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_device_firmware().has_value());
}

TEST_CASE("Celestron telescope - a failed Park dispatch whose stops were answered ends the park",
          "[celestron][telescope][mutation][park]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.handset->reject_goto.store(true);
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->park());
    REQUIRE(wait_until([&] { return rig.handset->cancel_goto_count.load() > 0; }, 5s));
    REQUIRE(wait_until([&] { return rig.motion.state->exited.load(); }, 5s));
    const auto failure = slewing_text(*rig.driver);
    CHECK(failure != "true");
    CHECK(failure != "false");
    CHECK(failure.find("stopping after failure failed") == std::string::npos);
    rig.handset->reject_goto.store(false);
    // Once the failed body has sent its stops it is not parking any more: a new Park starts and clears the failure.
    CHECK(wait_until(
        [&] {
            rig.driver->park();
            return slewing_text(*rig.driver) == "true";
        },
        3s));
}

TEST_CASE("Celestron telescope - a Park or slew past its deadline whose stop failed starts a stop check",
          "[celestron][telescope][mutation]") {
    for (const bool park : {true, false}) {
        CAPTURE(park);
        Rig rig;
        rig.handset->model_id.store('0');
        rig.handset->pier_side.store('0');
        rig.handset->goto_never_ends.store(true);
        rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
        rig.connect();
        alpacacore::test::MotionWorker verification;
        cel::nexstar_seams_for_testing(*rig.driver).stop_verify_spawn.set(verification.spawn());
        if (park) {
            REQUIRE_NOTHROW(rig.driver->park());
        } else {
            REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
        }
        REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
        rig.handset->reject_stop.store(true);
        REQUIRE(rig.motion.parked(rig.clock));
        alpacacore::test::advance_polling(rig.clock, std::chrono::seconds(park ? 305 : 125));
        REQUIRE(step_until(rig, [&] { return rig.motion.state->exited.load(); }, 40));
        const std::string text = slewing_text(*rig.driver);
        CHECK(verification.state->id.load() != std::thread::id{});  // #3921
        CHECK(text.find("stopping after failure failed") != std::string::npos);
        CHECK(text.find(alpacacore::util::kStopNotVerifiedText) == std::string::npos);
    }
}

TEST_CASE("Celestron telescope - two failed completion reads after a good one do not fail an async slew",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    auto reads = std::make_shared<std::atomic<int>>(0);
    rig.set_answer([reads](const std::string& c) -> std::optional<std::string> {
        if (c != "L") return std::nullopt;
        const int n = reads->fetch_add(1);
        if (n == 1 || n == 2) return std::string("01#");  // malformed, after one good read
        return std::nullopt;
    });
    CHECK(step_until(rig, [&] { return slewing_text(*rig.driver) == "false"; }, 200));
}

TEST_CASE("Celestron telescope - SlewToTarget goes to the target's declination", "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(1.8, 45.5));  // sets the target
    BlockingSlew slew(rig, true);
    REQUIRE(wait_until([&] { return rig.handset->goto_requests.load() == 1; }, 5s));
    slew.await_parked();
    (void)step_until(rig, [&] { return slew.done.load(); }, 200);
    if (!slew.done.load()) rig.driver->set_connected(false);
    slew.join();
    const std::string text = rig.handset->goto_text();
    REQUIRE(text.size() >= 16);
    CHECK(std::stoul(text.substr(10, 6), nullptr, 16) ==
          static_cast<unsigned long>(std::round(45.5 / 360.0 * 16777216.0)));
}

TEST_CASE("Celestron telescope - a stop check that cannot start is reported with the failure before it",
          "[celestron][telescope][mutation][abort]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.handset->goto_never_ends.store(true);
    rig.build();
    rig.connect();
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*rig.driver)
        .stop_verify_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    const std::string text = slewing_text(*rig.driver);
    CHECK(text.rfind("AbortSlew: the stop check did not start", 0) == 0);  // nothing stored before it: no "; "
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_at_home(); }) == 0);
}

// #4146: a stored failure must not hide that the link is down (decision 0009 rule 1), and it outlives the fault.
TEST_CASE("Celestron telescope - Slewing raises the link fault first, then the kept failure (#4146)",
          "[celestron][telescope][mutation][link]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.handset->goto_never_ends.store(true);
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*rig.driver)
        .stop_verify_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    REQUIRE_NOTHROW(rig.driver->abort_slew());
    const std::string kept = slewing_text(*rig.driver);
    REQUIRE(kept.find("the stop check did not start") != std::string::npos);

    cel::set_status_poll_paused_for_testing(*rig.driver, true);
    rig.handset->silent.store(true);
    for (int i = 0; i < 3; ++i) cel::poll_status_now_for_testing(*rig.driver);
    REQUIRE_FALSE(rig.driver->get_link_fault().empty());
    CHECK(slewing_text(*rig.driver).find("communications compromised") != std::string::npos);
    rig.handset->silent.store(false);
    cel::poll_status_now_for_testing(*rig.driver);
    REQUIRE(rig.driver->get_link_fault().empty());
    CHECK(slewing_text(*rig.driver) == kept);
}

TEST_CASE("Celestron telescope - a reconnect forgets the session's Sync and its skipped RA offset learning",
          "[celestron][telescope][mutation][ra-offset]") {
    SECTION("the slew gate") {
        Rig rig;
        rig.handset->model_id.store('0');
        rig.handset->pier_side.store('0');
        rig.handset->aligned.store(false);
        rig.build();
        rig.connect();
        REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(1.8, 45.5));  // opens the gate for this session
        rig.driver->set_connected(false);
        rig.connect();
        CHECK(alpacacore::test::error_code_of([&] { rig.driver->slew_to_coordinates_async(5.5, 20.0); }) ==
              alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("the learning") {
        Rig rig;  // model 24: the offset starts at 27 arcsec
        rig.build();
        rig.connect();
        REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(decode_hours_for_test(0x12AB05), field_degrees(0x200005)));
        rig.driver->set_connected(false);
        rig.connect();
        const double ra = no_flip_ra_hours();
        slew_and_land(rig, ra, 20.0);  // learns: the Sync's skip did not outlive its session
        slew_and_land(rig, ra, 21.0);
        CHECK(goto_bias_arcsec(*rig.handset, ra) == Catch::Approx(13.5).margin(0.5));
    }
}

TEST_CASE("Celestron telescope - a configured site is written at connect and kept when the mount's site read fails",
          "[celestron][telescope][mutation][site]") {
    for (const int which : {0, 1, 2}) {  // both coordinates, latitude only, longitude only
        CAPTURE(which);
        Rig rig;
        rig.handset->w_unanswered.store(which == 0);
        rig.build(which == 2 ? std::nullopt : std::optional<double>(10.5),
                  which == 1 ? std::nullopt : std::optional<double>(20.25), std::nullopt, 200);
        rig.connect();
        const auto writes = rig.sent([](const std::string& c) { return !c.empty() && c[0] == 'W'; });
        if (which != 0) {
            CHECK(writes.empty());  // one coordinate alone is not written
            continue;
        }
        REQUIRE(writes.size() == 1);
        CHECK(static_cast<int>(writes[0][5]) == 20);  // longitude degrees
        CHECK(static_cast<int>(writes[0][6]) == 15);
        CHECK(rig.driver->get_site_latitude() == 10.5);
        CHECK(rig.driver->get_site_longitude() == 20.25);
    }
}

TEST_CASE("Celestron telescope - a reconnect restores the configured site elevation",
          "[celestron][telescope][mutation][site]") {
    Rig rig;
    rig.elevation = 123.0;
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->set_site_elevation(50.0));
    rig.driver->set_connected(false);
    rig.connect();
    CHECK(rig.driver->get_site_elevation() == 123.0);
}

TEST_CASE("Celestron telescope - a failed final position read after a slew leaves the position unknown",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.build(std::nullopt, std::nullopt, std::nullopt, 200);
    rig.connect();
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*rig.driver, true);
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(1.8, 45.5));  // the next slew skips the RA learning read
    const cel::SlewBodyHook reject = [&](const auto&) { rig.handset->reject_positions.store(true); };
    cel::nexstar_seams_for_testing(*rig.driver).slew_body.set([reject](cel::SlewBodyStep step) {
        return step == cel::SlewBodyStep::TrackingRestored ? reject : cel::SlewBodyHook{};
    });
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(step_until(rig, [&] { return slewing_text(*rig.driver) == "false"; }, 200));
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_right_ascension(); }) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_altitude(); }) ==
          alpacacore::AlpacaError::DriverException);
}

TEST_CASE("Celestron telescope - a far-miss landing names how far it ended from the target",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.handset->miss_landing.store(true);
    rig.build();
    rig.connect();
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(step_until(rig, [&] { return slewing_text(*rig.driver) != "true"; }, 200));
    const std::string text = slewing_text(*rig.driver);
    const auto at = text.find("Slew ended ");
    REQUIRE(at != std::string::npos);
    CHECK(std::stol(text.substr(at + 11)) > 600);
}

TEST_CASE("Celestron telescope - on an Alt-Az mount a cap stop is verified on the jogged axis's azimuth or altitude",
          "[celestron][telescope][mutation][cap]") {
    for (const int axis : {0, 1}) {
        CAPTURE(axis);
        Rig rig;
        rig.handset->model_id.store(FakeCelestronHandset::kCpcModel);  // Alt-Az
        rig.handset->pier_side.store('0');
        rig.build();
        auto reads = std::make_shared<std::atomic<unsigned>>(0);
        rig.set_answer([reads, axis](const std::string& c) -> std::optional<std::string> {
            if (c != "z" && c != "Z") return std::nullopt;
            const unsigned step = 0x400 * reads->fetch_add(1);
            char text[32];
            std::snprintf(text, sizeof(text), "%06X00,%06X00#", (0x12AB05 + (axis == 0 ? step : 0)) & 0xFFFFFFu,
                          (0x100005 + (axis == 1 ? step : 0)) & 0xFFFFFFu);
            return std::string(text);
        });
        rig.connect();
        CHECK(cap_outcome(rig, axis).find(alpacacore::util::kStopNotVerifiedText) != std::string::npos);
    }
}

TEST_CASE("Celestron telescope - a cross-pier GOTO whose final read fails is not a verified landing",
          "[celestron][telescope][mutation]") {
    Rig rig;                                // model 24 (CGX-L) on the 'W' pier
    rig.handset->w_unanswered.store(true);  // the configured northern site stays
    rig.build(40.0, 0.0, std::nullopt, 200);
    rig.connect();
    alpacacore::vendor::celestron::set_status_poll_paused_for_testing(*rig.driver, true);
    REQUIRE_NOTHROW(rig.driver->sync_to_coordinates(decode_hours_for_test(0x12AB05), field_degrees(0x200005)));
    const cel::SlewBodyHook reject = [&](const auto&) { rig.handset->reject_positions.store(true); };
    cel::nexstar_seams_for_testing(*rig.driver).slew_body.set([reject](cel::SlewBodyStep step) {
        return step == cel::SlewBodyStep::TrackingRestored ? reject : cel::SlewBodyHook{};
    });
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(std::fmod(lst_hours_at_0() + 3.0, 24.0), 40.0));
    REQUIRE(step_until(rig, [&] { return slewing_text(*rig.driver) != "true"; }, 200));
    CHECK(slewing_text(*rig.driver).find("without a verified landing pier side") != std::string::npos);
}

TEST_CASE("Celestron telescope - after a cap stop the stopped axis reads still and takes a pulse",
          "[celestron][telescope][mutation][cap]") {
    Rig rig;
    rig.handset->firmware_major.store(0);
    rig.handset->firmware_minor.store(0);
    rig.build();
    rig.connect();
    REQUIRE(cap_outcome(rig, 0).find(kCapStopped) != std::string::npos);
    REQUIRE_NOTHROW(rig.driver->unpark());  // clears the cap's stored text: the stopped jog no longer reads as moving
    CHECK(slewing_text(*rig.driver) == "false");
    CHECK_NOTHROW(rig.driver->pulse_guide(2, 100));
}

TEST_CASE("Celestron telescope - a slew deadline stop check that cannot start is appended to the deadline failure",
          "[celestron][telescope][mutation]") {
    Rig rig;
    rig.handset->model_id.store('0');
    rig.handset->pier_side.store('0');
    rig.handset->goto_never_ends.store(true);
    rig.build();
    rig.connect();
    alpacacore::vendor::celestron::nexstar_seams_for_testing(*rig.driver)
        .stop_verify_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(5.5, 20.0));
    REQUIRE(wait_until([&] { return rig.handset->goto_count.load() == 1; }, 5s));
    // The handset counts the GOTO before the slew body reads the start of its deadline: wait until the body is parked.
    REQUIRE(rig.clock.wait_for_quiescent(5s));
    alpacacore::test::advance_polling(rig.clock, std::chrono::seconds(125));
    (void)step_until(rig, [] { return false; }, 8);
    CHECK(slewing_text(*rig.driver).find("Slew timed out after 120s; ") != std::string::npos);
}
