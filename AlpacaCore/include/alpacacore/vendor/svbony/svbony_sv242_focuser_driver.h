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

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>

#include <memory>
#include <string>

namespace alpacacore::vendor::svbony {

/// SVBONY SV242 focuser on @p port_path. @p clock paces the state poll (tests pass a FakeTaskClock).
std::unique_ptr<FocuserDriver> create_svbony_sv242_focuser(int device_number, const std::string& port_path,
                                                           util::TaskClock& clock = util::default_task_clock());

/// The port comes from @p resolver at Connect (#659); create_svbony_sv242_focuser_by_index() wraps it.
std::unique_ptr<FocuserDriver> create_svbony_sv242_focuser_deferred(
    int device_number, util::ConnectionResolver<std::string> resolver,
    util::TaskClock& clock = util::default_task_clock());

/// The @p index-th SV242 the serial scan finds; throws when there is none.
std::string resolve_svbony_sv242_port(int index, const catalog::AttachedDeviceRoots& roots = {});

/// Auto-detect: the scan runs at Connect, not here.
std::unique_ptr<FocuserDriver> create_svbony_sv242_focuser_by_index(int device_number, int index = 0,
                                                                    const catalog::AttachedDeviceRoots& roots = {});

}  // namespace alpacacore::vendor::svbony
