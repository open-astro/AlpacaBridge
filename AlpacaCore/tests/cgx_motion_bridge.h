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

// The Celestron CGX AUX motor commands on the shared FakeMountMotionModel (#2692). Both CGX fakes, the direct-USB
// FakeCelestronCgxMount and the SkyPortal WiFi FakeCelestronAuxTcpAdapter, forward a motor command (destination 0x10
// RA or 0x11 Dec) here in their ConformU mode, so neither grows a motor model of its own. It stays out of the frame
// format: each fake keeps its transport, faults and the commands that do not move anything.
//
// Mapping: the model's sky position is turned into the two 24-bit motor counts with the driver's own CGX geometry
// (celestron_cgx_geometry.h) and its sidereal time, so a count the driver decodes is the model's position. "Physical"
// counts are 0 on the home pose (counterweight down, on the pole), the switch position both fakes home to; the label
// an axis reports is the physical count plus that axis's label offset, which a set position (0x04) writes, as after a
// FindHome or a Sync. The pointing side is the one the hour angle gives (Normal west of the meridian).
//
// What a command does here:
//   - 0x01 position: the label. 0x04 set position: re-labels the axis where it stands.
//   - 0x02 / 0x17 GOTO (fast or slow, one rate): the axes move to the target labels over the model's travel time and
//     land on them (a mechanical GOTO, FakeMountMotionModel::goto_axes()). A GOTO on one axis aims the other at the
//     target of the GOTO in flight, else where it stands. 0x13 slew done: busy until the model lands.
//   - 0x0b home start: both axes go to the home pose; 0x12 home done reads searching at least once after each start
//     (a real search reads searching from its start, #2640), then until the model lands.
//   - 0x06 / 0x07 rate on RA: a non-zero rate is tracking on (the sky position holds, the RA count advances), zero is
//     off; on Dec it is acknowledged and moves nothing. 0x24 / 0x25 move at fixed rate 1-9 (the hand control's rates,
//     positive raising the count) runs the axis until its stop; rate 0 stops it, a GOTO or home in flight included,
//     and either ends RA tracking.
//   - 0x26 guide: the axis moves at the signed percentage of the sidereal rate (positive raising the count) for the
//     payload's centiseconds; 0x27 reads it active until then.
//
// KNOWN PARITY GAPS: no acceleration, no settle and no seam (a GOTO takes the shorter way); both axes start and land
// together, each per-axis status reads the model's one slew; a tracking rate is on or off at the sidereal rate,
// whatever rate the command asked for, and Dec rates move nothing; a GOTO leaves tracking as it was; the pointing
// side flips at the meridian mid-slew; a home search is a GOTO to the home pose with no switch; southern encoder
// directions are the geometry's polar mirror, as the driver assumes. None of these is measured on a controller.

#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/celestron/celestron_cgx_geometry.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "fake_mount_motion_model.h"
#include "nexstar_hc_wire.h"

namespace alpacacore::test {

class CgxMotionBridge {
public:
    /// What the bridge made of a request: `handled` false leaves it to the fake; `reply` false sends no reply (a
    /// malformed payload, as the fakes answer one).
    struct Answer {
        bool handled = false;
        bool reply = true;
        std::vector<std::uint8_t> payload;
    };

    /// @param config the model's site, slew rate and clock; its home is set to the CGX home pose.
    explicit CgxMotionBridge(FakeMountMotionModel::Config config) : model_(with_home_pose(std::move(config))) {}

    CgxMotionBridge(const CgxMotionBridge&) = delete;
    CgxMotionBridge& operator=(const CgxMotionBridge&) = delete;

    FakeMountMotionModel& model() { return model_; }

    /// The label @p axis (0x10 or 0x11) reports now.
    std::uint32_t label(std::uint8_t axis) const {
        const std::size_t i = index(axis);
        return wrap(physical()[i] + offset_[i]);
    }

    Answer execute(std::uint8_t axis, std::uint8_t command, const std::vector<std::uint8_t>& payload) {
        using Axis = FakeMountMotionModel::Axis;
        if (axis != kRa && axis != kDec) return {};
        const std::size_t i = index(axis);
        switch (command) {
            case 0x01:
                return reply(u24(label(axis)));
            case 0x04:
                if (payload.size() != 3) return no_reply();
                offset_[i] = wrap(from_u24(payload) - physical()[i]);
                return reply({});
            case 0x02:
            case 0x17: {
                if (payload.size() != 3) return no_reply();
                const auto now = physical();
                std::array<std::uint32_t, 2> target = model_.slewing() && goto_target_ ? *goto_target_ : now;
                target[i] = wrap(from_u24(payload) - offset_[i]);
                goto_target_ = target;
                model_.goto_axes(axes_of(target));
                return reply({});
            }
            case 0x13:
                return reply({static_cast<std::uint8_t>(model_.slewing() ? 0x00 : 0xff)});
            case 0x0b:
                goto_target_.reset();
                model_.go_home();
                home_searching_reads_[i] = 1;
                return reply({});
            case 0x12:
                if (home_searching_reads_[i] > 0) {
                    --home_searching_reads_[i];
                    return reply({0x00});
                }
                return reply({static_cast<std::uint8_t>(model_.slewing() ? 0x00 : 0xff)});
            case 0x06:
            case 0x07: {
                if (payload.size() != 2 && payload.size() != 3) return no_reply();
                bool moving = false;
                for (const std::uint8_t byte : payload) moving = moving || byte != 0;
                if (axis == kRa) model_.set_tracking(moving);
                return reply({});
            }
            case 0x24:
            case 0x25: {
                if (payload.size() != 1) return no_reply();
                if (axis == kRa) model_.set_tracking(false);
                if (payload[0] == 0) {
                    if (model_.slewing()) {
                        goto_target_.reset();
                        model_.stop();
                    } else {
                        model_.move_axis(axis == kRa ? Axis::Ra : Axis::Dec, 0.0);
                    }
                    return reply({});
                }
                const double counts_rate = hc_wire::kFixedRateSidereal[std::min<int>(payload[0], 9)] *
                                           FakeMountMotionModel::kSiderealDegPerSec * (command == 0x24 ? 1.0 : -1.0);
                model_.move_axis(axis == kRa ? Axis::Ra : Axis::Dec, sky_rate(axis, counts_rate));
                return reply({});
            }
            case 0x26: {
                if (payload.size() != 2 || payload[1] == 0) return no_reply();
                const double counts_rate =
                    static_cast<std::int8_t>(payload[0]) / 100.0 * FakeMountMotionModel::kSiderealDegPerSec;
                model_.pulse(axis == kRa ? Axis::Ra : Axis::Dec, sky_rate(axis, counts_rate),
                             std::chrono::milliseconds(10 * payload[1]));
                return reply({});
            }
            case 0x27:
                return reply(
                    {static_cast<std::uint8_t>(model_.pulse_active(axis == kRa ? Axis::Ra : Axis::Dec) ? 0x01 : 0x00)});
            default:
                return {};
        }
    }

    static constexpr std::uint8_t kRa = 0x10;
    static constexpr std::uint8_t kDec = 0x11;

private:
    using Geometry = std::pair<std::uint32_t, std::uint32_t>;

    static FakeMountMotionModel::Config with_home_pose(FakeMountMotionModel::Config config) {
        // The home pose decodes (cgx_encoder_position_to_sky()) to hour angle 6 h on the pole.
        const double pole = config.latitude_degrees < 0.0 ? -90.0 : 90.0;
        config.home = {6.0, pole};
        config.park = config.home;
        return config;
    }

    static std::size_t index(std::uint8_t axis) { return axis == kRa ? 0 : 1; }
    static std::uint32_t wrap(std::uint32_t count) { return count & 0x00ffffffU; }
    static std::uint32_t from_u24(const std::vector<std::uint8_t>& bytes) {
        return (static_cast<std::uint32_t>(bytes[0]) << 16) | (static_cast<std::uint32_t>(bytes[1]) << 8) | bytes[2];
    }
    static std::vector<std::uint8_t> u24(std::uint32_t value) {
        return {static_cast<std::uint8_t>(value >> 16), static_cast<std::uint8_t>(value >> 8),
                static_cast<std::uint8_t>(value)};
    }
    static Answer reply(std::vector<std::uint8_t> payload) { return {true, true, std::move(payload)}; }
    static Answer no_reply() { return {true, false, {}}; }

    vendor::celestron::CgxHemisphere hemisphere() const {
        return model_.site_latitude_degrees() < 0.0 ? vendor::celestron::CgxHemisphere::South
                                                    : vendor::celestron::CgxHemisphere::North;
    }
    double cgx_lst_hours() const {
        return vendor::celestron::cgx_local_sidereal_time_hours(model_.now(), model_.site_longitude_degrees());
    }

    // The physical counts of the model's position now: the driver's geometry, less the home labels.
    std::array<std::uint32_t, 2> physical() const {
        using vendor::celestron::CgxPointingSide;
        const auto state = model_.state();
        const double lst = cgx_lst_hours();
        const double ha = util::wrap_hour_angle(lst - state.ra_hours);
        const auto side = ha >= 0.0 ? CgxPointingSide::Normal : CgxPointingSide::BeyondPole;
        const Geometry counts = vendor::celestron::cgx_sky_position_to_encoders(
            util::wrap_hours(state.ra_hours), std::clamp(state.dec_degrees, -90.0, 90.0), lst, hemisphere(), side);
        return {wrap(counts.first - vendor::celestron::kCgxRaHomeEncoder),
                wrap(counts.second - vendor::celestron::kCgxDecHomeEncoder)};
    }

    // The model's mechanical position (hour angle on the model's own sidereal time, Dec) of physical counts.
    FakeMountMotionModel::AxisPosition axes_of(const std::array<std::uint32_t, 2>& counts) const {
        const auto sky = vendor::celestron::cgx_encoder_position_to_sky(
            wrap(counts[0] + vendor::celestron::kCgxRaHomeEncoder),
            wrap(counts[1] + vendor::celestron::kCgxDecHomeEncoder), cgx_lst_hours(), hemisphere());
        return {util::wrap_hour_angle(model_.lst_hours() - sky.right_ascension_hours), sky.declination_degrees};
    }

    // A count rate (degrees per second, positive raising the count) as the model's sky rate on that axis: the RA count
    // rises with the hour angle in the north, and the Dec count lowers Dec on the Normal side (the geometry's signs).
    double sky_rate(std::uint8_t axis, double counts_deg_per_s) const {
        const double h = hemisphere() == vendor::celestron::CgxHemisphere::South ? -1.0 : 1.0;
        if (axis == kRa) return -h * counts_deg_per_s;
        const auto state = model_.state();
        const bool normal = util::wrap_hour_angle(cgx_lst_hours() - state.ra_hours) >= 0.0;
        return (normal ? -h : h) * counts_deg_per_s;
    }

    FakeMountMotionModel model_;
    std::array<std::uint32_t, 2> offset_{};                    // label less physical count, per axis
    std::optional<std::array<std::uint32_t, 2>> goto_target_;  // the physical target of the GOTO in flight
    std::array<int, 2> home_searching_reads_{};
};

}  // namespace alpacacore::test
