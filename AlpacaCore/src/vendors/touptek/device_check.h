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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>

#include <string>

namespace alpacacore::vendor::touptek {

// Issue #3635: whether a status refill may rely on ToupTekSDK::check_device_answers() to find a pulled device. Asked
// once at connect, on the handle just opened: a device that answers then can be checked on every refill, and a model
// that refuses the read is never checked, so its refusal is never taken for a pulled cable. The caller holds its
// I/O lock. Without the check a pulled AAF reads 0 with success and is never found lost.
inline bool device_check_usable(ToupTekSDK& sdk, HToupcam handle, const char* device, const char* log_tag) {
    try {
        sdk.check_device_answers(handle);
        return true;
    } catch (const AlpacaException& e) {
        ALPACA_LOG_INFO(log_tag, std::string(device) + " refused the firmware read at connect (" + e.what() +
                                     "); a pulled cable is found only by a failed read");
        return false;
    }
}

}  // namespace alpacacore::vendor::touptek
