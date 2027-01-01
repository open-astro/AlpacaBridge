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
// The model integrates the two mechanical motor angles directly. Both encoders read zero at the home switches
// before a FindHome or Sync relabels them. The driver derives the sky position and pier side from those labels.
//
// What a command does here:
//   - 0x01 position: the label. 0x04 set position: re-labels the axis where it stands.
//   - 0x02 / 0x17 GOTO (fast or slow, one rate): the axes move to the target labels over the model's travel time and
//     land on them (a mechanical GOTO, FakeMountMotionModel::goto_axes()). A GOTO on one axis aims the other at the
//     target of the GOTO in flight, else where it stands. 0x13 slew done: busy until the model lands.
//   - 0x0b home start: both axes go to the home pose; 0x12 home done reads searching at least once after each start
//     (a real search reads searching from its start, #2640), then until the model lands.
//   - 0x06 / 0x07 variable rate: two bytes of quarter arcsec/s, or a named RA tracking rate. A zero rate stops
//     its axis. 0x24 / 0x25 move at fixed rate 1-9 (the hand control's rates,
//     positive raising the count) runs the axis until its stop and ends RA tracking; rate 0 stops it, a GOTO or home in
//     flight included, and leaves RA tracking on (#3908, rig 2026-12-28).
//   - 0x26 guide: the axis moves at the signed percentage of the sidereal rate (positive raising the count) for the
//     payload's centiseconds; 0x27 reads it active until then.
//
// KNOWN PARITY GAPS: no acceleration, no settle and no seam (a GOTO takes the shorter way); both axes start and land
// together, each per-axis status reads the model's one slew; a tracking rate is on or off at the sidereal rate,
// whatever named rate the command asked for; a GOTO leaves tracking as it was; a home
// search is a GOTO to the home pose with no switch; southern encoder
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
                // The named RA rates (sidereal, solar, lunar) lie above the fastest 4 deg/s jog.
                const bool tracking = axis == kRa && payload[0] == 0xff && payload[1] >= 0xfd;
                if (axis == kRa) model_.set_tracking(tracking);
                const int units = tracking ? 0 : (payload[0] << 8) | payload[1];
                const double counts_rate = (command == 0x06 ? units : -units) / (4.0 * 3600.0);
                model_.move_axis(axis == kRa ? Axis::Ra : Axis::Dec, sky_rate(axis, counts_rate));
                return reply({});
            }
            case 0x24:
            case 0x25: {
                if (payload.size() != 1) return no_reply();
                if (axis == kRa && payload[0] != 0) model_.set_tracking(false);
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
    static FakeMountMotionModel::Config with_home_pose(FakeMountMotionModel::Config config) {
        config.cyclic_dec_axis = true;
        config.home = {0.0, 0.0};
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

    double ra_direction() const { return model_.site_latitude_degrees() < 0.0 ? -1.0 : 1.0; }

    std::array<std::uint32_t, 2> physical() const {
        const auto state = model_.state();
        return {vendor::celestron::encode_cgx_encoder_degrees(ra_direction() * state.hour_angle_hours * 15.0),
                vendor::celestron::encode_cgx_encoder_degrees(state.dec_degrees)};
    }

    FakeMountMotionModel::AxisPosition axes_of(const std::array<std::uint32_t, 2>& counts) const {
        constexpr double degrees_per_count = 360.0 / vendor::celestron::kCgxEncoderStepsPerRevolution;
        return {ra_direction() * vendor::celestron::signed_cgx_encoder_delta(counts[0], 0) * degrees_per_count / 15.0,
                vendor::celestron::signed_cgx_encoder_delta(counts[1], 0) * degrees_per_count};
    }

    // Positive model RA motion decreases hour angle. The secondary motor follows increasing encoder counts.
    double sky_rate(std::uint8_t axis, double counts_deg_per_s) const {
        return axis == kRa ? -ra_direction() * counts_deg_per_s : counts_deg_per_s;
    }

    FakeMountMotionModel model_;
    std::array<std::uint32_t, 2> offset_{};                    // label less physical count, per axis
    std::optional<std::array<std::uint32_t, 2>> goto_target_;  // the physical target of the GOTO in flight
    std::array<int, 2> home_searching_reads_{};
};

}  // namespace alpacacore::test
