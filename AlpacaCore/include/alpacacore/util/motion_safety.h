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

#include <alpacacore/util/action_name.h>

#include <cstdint>
#include <string>
#include <string_view>

namespace alpacacore::util {

/// The read-only telescope Action that tells a client (Ara, the guider) which motion guarantees the driver keeps
/// (#2819). A telescope driver whose pier side and limits are its own lists it in SupportedActions while connected;
/// the Action answers NotConnected while disconnected. It reads only state the driver already holds and sends nothing.
inline constexpr std::string_view kMotionSafetyAction = "motionsafety";

/// Where SideOfPier comes from: the hour-angle model, or the mount's own axis encoders as the driver reads them.
enum class PierSideSource : std::uint8_t { HaModel, Mechanical };

/// Action names are case-insensitive (ASCOM), so "MotionSafety" selects the action too.
inline bool is_motion_safety_action(std::string_view action_name) {
    return same_action_name(action_name, kMotionSafetyAction);
}

/**
 * The Action("motionsafety") reply, version 1 (frozen; a new field bumps the version):
 * {"version":1,"refusal_reaim":false,"raw_motion_filter":<bool>,"pier_side_source":"ha_model|mechanical",
 * "driver_limits":<bool>}
 *
 * refusal_reaim is false in every v1 driver: a refused slew is reported, never re-sent at another target.
 * raw_motion_filter is true while the raw Command* pass-through refuses motion, limit, site and time commands (#2818).
 * driver_limits is true only when an altitude and a meridian limit hold on every slew: the mount firmware's or the
 * driver's own.
 */
inline std::string format_motion_safety(bool raw_motion_filter, PierSideSource pier_side_source, bool driver_limits) {
    return std::string("{\"version\":1,\"refusal_reaim\":false,\"raw_motion_filter\":") +
           (raw_motion_filter ? "true" : "false") + ",\"pier_side_source\":\"" +
           (pier_side_source == PierSideSource::Mechanical ? "mechanical" : "ha_model") +
           "\",\"driver_limits\":" + (driver_limits ? "true" : "false") + "}";
}

}  // namespace alpacacore::util
