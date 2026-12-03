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

// The ConformU mode of the two CGX fakes (#2692): FakeCelestronCgxMount (direct USB, a PTY) and
// FakeCelestronAuxTcpAdapter (SkyPortal WiFi, loopback TCP) move on the shared FakeMountMotionModel through
// cgx_motion_bridge.h. Each case talks AUX frames through CelestronCgxProtocol, the driver's own transport, on a model
// clock the case advances by hand.

#include <alpacacore/vendor/celestron/celestron_cgx_geometry.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol_wrapper.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <type_traits>
#include <vector>

#include "catch2_compat.h"
#include "fake_celestron_aux_tcp_adapter.h"
#include "fake_celestron_cgx_mount.h"
#include "fake_mount_motion_model.h"

namespace {

namespace cel = alpacacore::vendor::celestron;
using alpacacore::test::FakeMountMotionModel;
using Catch::Approx;
using std::chrono::seconds;

constexpr std::uint8_t kRa = 0x10;
constexpr std::uint8_t kDec = 0x11;
// Counts the RA axis turns in one second of sidereal time.
constexpr double kCountsPerSecond = 16777216.0 / 86164.0905;

// A CGX fake in ConformU mode on a model clock that starts at 2026-01-01 00:00:00 UTC, behind the driver's transport.
template <typename Fake>
struct Rig {
    std::shared_ptr<FakeMountMotionModel::TimePoint> now =
        std::make_shared<FakeMountMotionModel::TimePoint>(std::chrono::seconds(1767225600));
    Fake fake;
    cel::CelestronCgxProtocol protocol;

    Rig() {
        FakeMountMotionModel::Config config;  // the made-up Sydney Opera House site: southern
        config.slew_deg_per_s = 4.0;
        config.clock = [t = now] { return *t; };
        fake.use_motion_model(config);
        REQUIRE(fake.ok());
        if constexpr (std::is_same_v<Fake, alpacacore::test::FakeCelestronCgxMount>) {
            protocol.connect_serial(fake.slave_path());
        } else {
            protocol.connect_tcp("127.0.0.1", fake.port());
        }
    }
    ~Rig() { protocol.disconnect(); }

    void advance(seconds by) { *now += by; }
    std::vector<std::uint8_t> ask(std::uint8_t axis, std::uint8_t command, std::vector<std::uint8_t> payload = {}) {
        return protocol
            .exchange(cel::AuxFrame{.source = 0x00, .destination = axis, .command = command, .payload = payload},
                      std::chrono::milliseconds(500))
            .payload;
    }
    std::uint32_t label(std::uint8_t axis) {
        return protocol.get_axis_position(axis == kRa ? cel::CgxAxis::RightAscension : cel::CgxAxis::Declination);
    }
    void write_label(std::uint8_t axis, std::uint32_t value) { (void)ask(axis, 0x04, u24(value)); }
    bool slew_done(std::uint8_t axis) { return ask(axis, 0x13) == std::vector<std::uint8_t>{0xff}; }
    double lst_hours() { return cel::cgx_local_sidereal_time_hours(*now, 151.215297); }
    // The sky position the labels decode to, as the driver decodes them after a FindHome.
    cel::CgxSkyPosition sky() {
        return cel::cgx_encoder_position_to_sky(label(kRa), label(kDec), lst_hours(), cel::CgxHemisphere::South);
    }
    // FindHome's labels at the home pose, where both fakes start.
    void label_home() {
        write_label(kRa, cel::kCgxRaHomeEncoder);
        write_label(kDec, cel::kCgxDecHomeEncoder);
    }

    static std::vector<std::uint8_t> u24(std::uint32_t value) {
        return {static_cast<std::uint8_t>(value >> 16), static_cast<std::uint8_t>(value >> 8),
                static_cast<std::uint8_t>(value)};
    }
};

std::int32_t count_gap(std::uint32_t a, std::uint32_t b) { return cel::signed_cgx_encoder_delta(a, b); }

template <typename Fake>
void goto_reaches_target_after_travel() {
    Rig<Fake> rig;
    rig.label_home();
    const double ra = std::fmod(rig.lst_hours() + 22.0, 24.0);  // two hours west of the meridian
    const auto target = cel::cgx_sky_position_to_encoders(ra, -30.0, rig.lst_hours(), cel::CgxHemisphere::South,
                                                          cel::CgxPointingSide::Normal);
    (void)rig.ask(kRa, 0x02, Rig<Fake>::u24(target.first));
    (void)rig.ask(kDec, 0x02, Rig<Fake>::u24(target.second));
    CHECK_FALSE(rig.slew_done(kRa));
    CHECK_FALSE(rig.slew_done(kDec));

    rig.advance(seconds(5));  // 60 degrees of Dec at 4 deg/s: 15 s
    CHECK_FALSE(rig.slew_done(kDec));
    CHECK(std::abs(count_gap(rig.label(kDec), target.second)) > 100000);  // on its way, not there

    rig.advance(seconds(15));
    CHECK(rig.slew_done(kRa));
    CHECK(rig.slew_done(kDec));
    CHECK(std::abs(count_gap(rig.label(kRa), target.first)) <= 2);  // on the target counts: tracking is off
    CHECK(std::abs(count_gap(rig.label(kDec), target.second)) <= 2);
    rig.advance(seconds(60));
    CHECK(std::abs(count_gap(rig.label(kRa), target.first)) <= 2);  // the axes stand while the sky turns
}

template <typename Fake>
void set_position_moves_reported_position() {
    Rig<Fake> rig;
    rig.label_home();
    const auto before = rig.sky();
    CHECK(before.declination_degrees == Approx(-90.0).margin(1e-3));
    // A Sync re-labels: the Dec axis one degree off home now reads Dec -89.
    rig.write_label(kDec, cel::kCgxDecHomeEncoder + cel::encode_cgx_encoder_degrees(1.0));
    CHECK(rig.label(kDec) == cel::kCgxDecHomeEncoder + cel::encode_cgx_encoder_degrees(1.0));
    CHECK(rig.sky().declination_degrees == Approx(-89.0).margin(1e-3));
    CHECK(rig.slew_done(kDec));  // a re-label moves nothing
}

template <typename Fake>
void tracking_advances_ra_count() {
    Rig<Fake> rig;
    rig.label_home();
    const double ra = std::fmod(rig.lst_hours() + 22.0, 24.0);
    const auto target = cel::cgx_sky_position_to_encoders(ra, -30.0, rig.lst_hours(), cel::CgxHemisphere::South,
                                                          cel::CgxPointingSide::Normal);
    (void)rig.ask(kRa, 0x02, Rig<Fake>::u24(target.first));
    (void)rig.ask(kDec, 0x02, Rig<Fake>::u24(target.second));
    rig.advance(seconds(30));
    REQUIRE(rig.slew_done(kRa));

    (void)rig.ask(kRa, 0x07, {0xff, 0xfe, 0x00});  // tracking on (a southern sidereal rate)
    const std::uint32_t start = rig.label(kRa);
    const double sky_start = rig.sky().right_ascension_hours;
    rig.advance(seconds(600));
    // Tracking: the RA axis turns with the sky (the count falls in the south) and the sky position holds.
    CHECK(count_gap(rig.label(kRa), start) == Approx(-600.0 * kCountsPerSecond).margin(3.0));
    CHECK(rig.sky().right_ascension_hours == Approx(sky_start).margin(1e-5));

    (void)rig.ask(kRa, 0x07, {0x00, 0x00, 0x00});  // tracking off: the axis stands, RA drifts east
    const std::uint32_t stopped = rig.label(kRa);
    rig.advance(seconds(600));
    CHECK(std::abs(count_gap(rig.label(kRa), stopped)) <= 2);
    CHECK(std::remainder(rig.sky().right_ascension_hours - sky_start, 24.0) ==
          Approx(600.0 * 1.0027379 / 3600.0).margin(1e-4));
}

template <typename Fake>
void guide_pulse_moves_axis() {
    Rig<Fake> rig;
    rig.label_home();
    const double ra = std::fmod(rig.lst_hours() + 22.0, 24.0);
    const auto target = cel::cgx_sky_position_to_encoders(ra, -30.0, rig.lst_hours(), cel::CgxHemisphere::South,
                                                          cel::CgxPointingSide::Normal);
    (void)rig.ask(kRa, 0x02, Rig<Fake>::u24(target.first));
    (void)rig.ask(kDec, 0x02, Rig<Fake>::u24(target.second));
    rig.advance(seconds(30));
    const std::uint32_t start = rig.label(kDec);
    (void)rig.ask(kDec, 0x26, {50, 200});  // +50 % of sidereal for 2 s: the count rises
    CHECK(rig.ask(kDec, 0x27) == std::vector<std::uint8_t>{0x01});
    rig.advance(seconds(5));
    CHECK(rig.ask(kDec, 0x27) == std::vector<std::uint8_t>{0x00});
    CHECK(count_gap(rig.label(kDec), start) == Approx(0.5 * 2.0 * kCountsPerSecond).margin(3.0));
}

template <typename Fake>
void home_start_reaches_home_pose() {
    Rig<Fake> rig;
    rig.label_home();
    // At home already: the start still reads searching once, as a real search does from its start (#2640).
    (void)rig.ask(kRa, 0x0b);
    CHECK(rig.ask(kRa, 0x12) == std::vector<std::uint8_t>{0x00});
    CHECK(rig.ask(kRa, 0x12) == std::vector<std::uint8_t>{0xff});

    const double ra = std::fmod(rig.lst_hours() + 22.0, 24.0);
    const auto target = cel::cgx_sky_position_to_encoders(ra, -30.0, rig.lst_hours(), cel::CgxHemisphere::South,
                                                          cel::CgxPointingSide::Normal);
    (void)rig.ask(kRa, 0x02, Rig<Fake>::u24(target.first));
    (void)rig.ask(kDec, 0x02, Rig<Fake>::u24(target.second));
    rig.advance(seconds(30));
    REQUIRE(rig.slew_done(kDec));

    (void)rig.ask(kRa, 0x0b);
    (void)rig.ask(kDec, 0x0b);
    CHECK(rig.ask(kRa, 0x12) == std::vector<std::uint8_t>{0x00});
    CHECK(rig.ask(kDec, 0x12) == std::vector<std::uint8_t>{0x00});
    rig.advance(seconds(5));  // 60 degrees back at 4 deg/s: 15 s
    CHECK(rig.ask(kDec, 0x12) == std::vector<std::uint8_t>{0x00});
    rig.advance(seconds(15));
    CHECK(rig.ask(kRa, 0x12) == std::vector<std::uint8_t>{0xff});
    CHECK(rig.ask(kDec, 0x12) == std::vector<std::uint8_t>{0xff});
    CHECK(std::abs(count_gap(rig.label(kRa), cel::kCgxRaHomeEncoder)) <= 2);
    CHECK(std::abs(count_gap(rig.label(kDec), cel::kCgxDecHomeEncoder)) <= 2);
}

template <typename Fake>
void fixed_rate_move_runs_axis() {
    Rig<Fake> rig;
    rig.label_home();
    const double ra = std::fmod(rig.lst_hours() + 22.0, 24.0);
    const auto target = cel::cgx_sky_position_to_encoders(ra, -30.0, rig.lst_hours(), cel::CgxHemisphere::South,
                                                          cel::CgxPointingSide::Normal);
    (void)rig.ask(kRa, 0x02, Rig<Fake>::u24(target.first));
    (void)rig.ask(kDec, 0x02, Rig<Fake>::u24(target.second));
    rig.advance(seconds(30));
    REQUIRE(rig.slew_done(kDec));

    // Rate 3 is 8x sidereal (the hand control's rates): 0x24 raises the count, 0x25 lowers it, rate 0 stops it.
    const std::uint32_t start = rig.label(kDec);
    (void)rig.ask(kDec, 0x24, {3});
    rig.advance(seconds(10));
    CHECK(count_gap(rig.label(kDec), start) == Approx(8.0 * 10.0 * kCountsPerSecond).margin(3.0));
    (void)rig.ask(kDec, 0x24, {0});
    const std::uint32_t stopped = rig.label(kDec);
    rig.advance(seconds(10));
    CHECK(std::abs(count_gap(rig.label(kDec), stopped)) <= 2);
    (void)rig.ask(kDec, 0x25, {3});
    rig.advance(seconds(10));
    (void)rig.ask(kDec, 0x25, {0});
    CHECK(std::abs(count_gap(rig.label(kDec), start)) <= 3);  // back where it started

    const std::uint32_t ra_start = rig.label(kRa);
    (void)rig.ask(kRa, 0x24, {2});  // 2x sidereal on RA
    rig.advance(seconds(10));
    (void)rig.ask(kRa, 0x24, {0});
    CHECK(count_gap(rig.label(kRa), ra_start) == Approx(2.0 * 10.0 * kCountsPerSecond).margin(3.0));

    // A rate-0 stop in the middle of a GOTO stops the slew short of its target.
    (void)rig.ask(kRa, 0x02, Rig<Fake>::u24(cel::kCgxRaHomeEncoder));
    (void)rig.ask(kDec, 0x02, Rig<Fake>::u24(cel::kCgxDecHomeEncoder));
    rig.advance(seconds(5));
    REQUIRE_FALSE(rig.slew_done(kDec));
    (void)rig.ask(kDec, 0x24, {0});
    CHECK(rig.slew_done(kDec));
    const std::uint32_t short_of = rig.label(kDec);
    CHECK(std::abs(count_gap(short_of, cel::kCgxDecHomeEncoder)) > 100000);
    rig.advance(seconds(30));
    CHECK(std::abs(count_gap(rig.label(kDec), short_of)) <= 2);
}

}  // namespace

using alpacacore::test::FakeCelestronAuxTcpAdapter;
using alpacacore::test::FakeCelestronCgxMount;

TEST_CASE("FakeCelestronCgxMount ConformU mode: a GOTO reaches its target counts only after its travel time",
          "[celestron][cgx][fake][mount-model][unit]") {
    goto_reaches_target_after_travel<FakeCelestronCgxMount>();
}

TEST_CASE("FakeCelestronCgxMount ConformU mode: a set position re-labels the reported position",
          "[celestron][cgx][fake][mount-model][unit]") {
    set_position_moves_reported_position<FakeCelestronCgxMount>();
}

TEST_CASE("FakeCelestronCgxMount ConformU mode: tracking turns the RA axis with the sky, off lets RA drift",
          "[celestron][cgx][fake][mount-model][unit]") {
    tracking_advances_ra_count<FakeCelestronCgxMount>();
}

TEST_CASE("FakeCelestronCgxMount ConformU mode: a guide pulse moves its axis for its duration",
          "[celestron][cgx][fake][mount-model][unit]") {
    guide_pulse_moves_axis<FakeCelestronCgxMount>();
}

TEST_CASE("FakeCelestronAuxTcpAdapter ConformU mode: a GOTO reaches its target counts only after its travel time",
          "[celestron][cgx][fake][mount-model][unit]") {
    goto_reaches_target_after_travel<FakeCelestronAuxTcpAdapter>();
}

TEST_CASE("FakeCelestronAuxTcpAdapter ConformU mode: a set position re-labels the reported position",
          "[celestron][cgx][fake][mount-model][unit]") {
    set_position_moves_reported_position<FakeCelestronAuxTcpAdapter>();
}

TEST_CASE("FakeCelestronAuxTcpAdapter ConformU mode: tracking turns the RA axis with the sky, off lets RA drift",
          "[celestron][cgx][fake][mount-model][unit]") {
    tracking_advances_ra_count<FakeCelestronAuxTcpAdapter>();
}

TEST_CASE("FakeCelestronAuxTcpAdapter ConformU mode: a guide pulse moves its axis for its duration",
          "[celestron][cgx][fake][mount-model][unit]") {
    guide_pulse_moves_axis<FakeCelestronAuxTcpAdapter>();
}

TEST_CASE("FakeCelestronCgxMount ConformU mode: a home start reads searching, then done at the home pose",
          "[celestron][cgx][fake][mount-model][unit]") {
    home_start_reaches_home_pose<FakeCelestronCgxMount>();
}

TEST_CASE("FakeCelestronCgxMount ConformU mode: a fixed-rate move runs its axis, rate 0 stops it or a GOTO",
          "[celestron][cgx][fake][mount-model][unit]") {
    fixed_rate_move_runs_axis<FakeCelestronCgxMount>();
}

TEST_CASE("FakeCelestronAuxTcpAdapter ConformU mode: a home start reads searching, then done at the home pose",
          "[celestron][cgx][fake][mount-model][unit]") {
    home_start_reaches_home_pose<FakeCelestronAuxTcpAdapter>();
}

TEST_CASE("FakeCelestronAuxTcpAdapter ConformU mode: a fixed-rate move runs its axis, rate 0 stops it or a GOTO",
          "[celestron][cgx][fake][mount-model][unit]") {
    fixed_rate_move_runs_axis<FakeCelestronAuxTcpAdapter>();
}

TEST_CASE("FakeCelestron CGX travel - both encoder distances decrease from home on the beyond-pole side",
          "[celestron][cgx][fake][mount-model][unit]") {
    auto check = []<typename Fake>() {
        Rig<Fake> rig;
        for (auto axis : {kRa, kDec}) {
            (void)rig.ask(axis, 0x0b);
            CHECK(rig.ask(axis, 0x12) == std::vector<std::uint8_t>{0x00});
            REQUIRE(rig.ask(axis, 0x12) == std::vector<std::uint8_t>{0xff});
        }
        rig.label_home();
        // #3124: the full suite's southern RA leg began approximately 2,097,152 counts from home.
        const auto ra = cel::kCgxRaHomeEncoder + 0x200000;
        const auto dec = cel::kCgxDecHomeEncoder - 0x300000;
        (void)rig.ask(kRa, 0x02, Rig<Fake>::u24(ra));
        (void)rig.ask(kDec, 0x02, Rig<Fake>::u24(dec));
        auto ra_remaining = std::abs(count_gap(rig.label(kRa), ra));
        auto dec_remaining = std::abs(count_gap(rig.label(kDec), dec));
        for (int second = 0; second < 17; ++second) {
            rig.advance(seconds(1));
            const auto next_ra = std::abs(count_gap(rig.label(kRa), ra));
            const auto next_dec = std::abs(count_gap(rig.label(kDec), dec));
            REQUIRE(next_ra < ra_remaining);
            REQUIRE(next_dec < dec_remaining);
            if (second == 0) {
                // AbortSlew stops both motors. A subsequent GOTO resumes from those encoder readings.
                (void)rig.ask(kRa, 0x24, {0});
                (void)rig.ask(kDec, 0x24, {0});
                rig.advance(seconds(2));
                REQUIRE(std::abs(count_gap(rig.label(kRa), ra)) == next_ra);
                REQUIRE(std::abs(count_gap(rig.label(kDec), dec)) == next_dec);
                (void)rig.ask(kRa, 0x02, Rig<Fake>::u24(ra));
                (void)rig.ask(kDec, 0x02, Rig<Fake>::u24(dec));
            }
            ra_remaining = next_ra;
            dec_remaining = next_dec;
        }
        CHECK(rig.slew_done(kRa));
        CHECK(rig.slew_done(kDec));
        CHECK(ra_remaining <= 2);
        CHECK(dec_remaining <= 2);
    };
    SECTION("direct USB") { check.template operator()<FakeCelestronCgxMount>(); }
    SECTION("SkyPortal TCP") { check.template operator()<FakeCelestronAuxTcpAdapter>(); }
}

TEST_CASE("FakeCelestron CGX travel - the secondary encoder takes the short arc across the signed half turn",
          "[celestron][cgx][fake][mount-model][unit]") {
    Rig<FakeCelestronCgxMount> rig;
    const auto start = cel::encode_cgx_encoder_degrees(170.0);
    const auto target = cel::encode_cgx_encoder_degrees(-170.0);
    (void)rig.ask(kDec, 0x02, rig.u24(start));
    rig.advance(seconds(43));
    REQUIRE(rig.slew_done(kDec));
    REQUIRE(std::abs(count_gap(rig.label(kDec), start)) <= 2);
    (void)rig.ask(kDec, 0x02, rig.u24(target));
    rig.advance(seconds(2));
    CHECK(count_gap(rig.label(kDec), start) == Approx(cel::encode_cgx_encoder_degrees(8.0)).margin(2.0));
    rig.advance(seconds(4));
    REQUIRE(rig.slew_done(kDec));
    REQUIRE(std::abs(count_gap(rig.label(kDec), target)) <= 2);
    (void)rig.ask(kDec, 0x24, {3});
    rig.advance(seconds(10));
    CHECK(count_gap(rig.label(kDec), target) == Approx(8.0 * 10.0 * kCountsPerSecond).margin(3.0));
}
