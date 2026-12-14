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

#include <alpacacore/vendor/playerone/playerone_pw_sdk.h>

#include <memory>
#include <string>
#include <vector>

namespace alpacacore::vendor::playerone {

/**
 * Thin wrapper around the Player One Phoenix Filter Wheel SDK (libPlayerOnePW)
 * v1.2.3. Separate from PlayerOneSDKWrapper because the wheel ships in its own
 * SDK library with an unrelated C API.
 *
 * - Singleton: enumeration state (POAGetPWCount) is process-wide.
 * - A std::mutex serializes calls into the SDK.
 * - open_wheel/close_wheel are reference counted per handle so multiple
 *   logical opens map onto one SDK open.
 *
 * PWErrors != PW_OK is translated to AlpacaException.
 */
class PlayerOnePWSDKWrapper final : public PlayerOnePWSDK {
public:
    static PlayerOnePWSDKWrapper& instance();

    std::vector<PlayerOnePWInfo> enumerate_wheels() override;
    bool get_wheel_info_by_index(int wheel_index, PlayerOnePWInfo& info) override;
    bool get_wheel_info_by_handle(int handle, PlayerOnePWInfo& info) override;

    void open_wheel(int handle) override;
    void close_wheel(int handle) override;

    // Returns -1 while the wheel is moving (matches the ASCOM Position
    // contract; the SDK reports PW_ERROR_IS_MOVING in that window).
    int get_position(int handle) override;
    void goto_position(int handle, int position) override;
    bool is_moving(int handle) override;

    bool get_one_way(int handle) override;
    void set_one_way(int handle, bool one_way) override;

    // Filter alias / focus offset are stored on the wheel itself.
    std::string get_filter_alias(int handle, int position) override;
    int get_focus_offset(int handle, int position) override;

    // Recovery for PW_ERROR_FIRMWARE_ERROR (filter/hole misalignment).
    void reset_wheel(int handle) override;

    std::string get_sdk_version() override;
    int get_api_version();  // not part of the PlayerOnePWSDK seam

    // The sysfs root the USB presence check reads (default "/sys"); tests point it at a directory tree they build.
    // Set it before any wheel is opened.
    void set_sysfs_root_for_testing(std::string root);

private:
    class Impl;
    std::unique_ptr<Impl> pimpl_;

    PlayerOnePWSDKWrapper();
    ~PlayerOnePWSDKWrapper();
};

}  // namespace alpacacore::vendor::playerone
