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

#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/playerone/playerone_pw_sdk.h>

#include <functional>
#include <memory>
#include <optional>

namespace alpacacore::vendor::playerone {

/**
 * @brief Create a Player One Phoenix filter wheel driver by wheel index
 *        (enumeration order).
 *
 * @param device_number Alpaca device number
 * @param wheel_index Player One PW SDK wheel index (0-based)
 * @return Unique pointer to filter wheel driver
 */
std::unique_ptr<FilterWheelDriver> create_playerone_filterwheel(int device_number, int wheel_index);

/**
 * @brief As above, over an injected PW SDK (issue #1256) and task clock (decision 0005). The two-argument
 *        factory passes the real PlayerOnePWSDKWrapper singleton; tests pass a
 *        fake. The SDK and the clock are not owned and must outlive the driver.
 */
std::unique_ptr<FilterWheelDriver> create_playerone_filterwheel(int device_number, int wheel_index, PlayerOnePWSDK& sdk,
                                                                util::TaskClock& clock = util::default_task_clock());

/// Test seam (#3253): reads and clears the wheel's loss stamp (decision 0009 rule 3); a driver that is not a Player
/// One PW is a bad_cast.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FilterWheelDriver& driver);

/// Test seam (#3253): @p hook runs in get_position() and set_position() between the connected check and the handle
/// check, so a test can land a Disconnect in that window every run. A driver that is not a Player One PW is a
/// bad_cast; set it while no call is in flight.
void set_after_connected_check_for_testing(FilterWheelDriver& driver, std::function<void()> hook);

}  // namespace alpacacore::vendor::playerone
