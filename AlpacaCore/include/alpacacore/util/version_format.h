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

#include <algorithm>
#include <string>

namespace alpacacore::util {

/**
 * @brief Normalize a comma/space-separated version to dotted form.
 *
 * Some vendor SDKs report a version like ZWO's `ASIGetSDKVersion()` →
 * `"1, 7, 7, 0"`. This renders it as the conventional `"1.7.7.0"`: spaces are
 * dropped and commas become dots; every other character passes through. Kept in
 * one place so a future SDK format change is a single edit (was previously
 * copy-pasted across the ZWO camera/EFW/EAF drivers).
 */
// By value and edited in place: a local returned by NRVO leaves its exception cleanup alone on the closing brace,
// which gcov counts as a line no test runs (#2896).
inline std::string normalize_dotted_version(std::string version) {
    version.erase(std::remove(version.begin(), version.end(), ' '), version.end());
    std::replace(version.begin(), version.end(), ',', '.');
    return version;
}

}  // namespace alpacacore::util
