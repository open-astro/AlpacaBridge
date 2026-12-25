// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#pragma once

// What the rig does that an install of the suite must not disturb, for /management/v1/suite/* (docs/suite-install.md):
// the seam between the devices and util::SuiteInstallManager. It asks the drivers' const getters and changes nothing.

#include <alpacacore/alpacadriver.h>
#include <alpacahttp/suite_install.h>

#include <memory>
#include <optional>
#include <vector>

namespace alpacahttp {

// "busy" while a connected camera takes an exposure or a connected mount slews or pulse-guides, or while one of them
// cannot say what it does; "tracking" while a mount only tracks; nullopt otherwise.
std::optional<util::SuiteBlock> suite_rig_check(const std::vector<std::shared_ptr<alpacacore::AlpacaDriver>>& devices);

}  // namespace alpacahttp
