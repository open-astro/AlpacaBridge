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

#include <PlayerOnePW.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/sdk_text.h>
#include <alpacacore/vendor/playerone/playerone_pw_wrapper.h>

#include <filesystem>
#include <fstream>
#include <mutex>
#include <set>
#include <string_view>
#include <system_error>
#include <unordered_map>

namespace alpacacore::vendor::playerone {

namespace {

int map_error_code(PWErrors code) {
    switch (code) {
        case PW_ERROR_INVALID_INDEX:
        case PW_ERROR_INVALID_HANDLE:
        case PW_ERROR_INVALID_ARGU:
            return AlpacaError::InvalidValue;
        case PW_ERROR_NOT_OPENED:
        case PW_ERROR_NOT_FOUND:
            return AlpacaError::NotConnected;
        case PW_ERROR_IS_MOVING:
            return AlpacaError::InvalidOperation;
        default:
            return AlpacaError::DriverException;
    }
}

void throw_on_error(PWErrors code, const std::string& context) {
    if (code == PW_OK) {
        return;
    }
    const char* error_string = POAGetPWErrorString(code);
    throw AlpacaException(context + ": " + (error_string ? error_string : "unknown error"), map_error_code(code));
}

PlayerOnePWInfo convert_wheel_info(const PWProperties& props) {
    return {.handle = props.Handle,
            .name = util::sdk_text(props.Name),
            .position_count = props.PositionCount,
            .serial_number = util::sdk_text(props.SN)};
}

// The Phoenix Wheel is a USB HID device of Player One's vendor ID; its hidraw uevent carries
// HID_ID=0003:0000A0A0:<product>.
constexpr std::string_view kPlayerOneHidId = "HID_ID=0003:0000A0A0:";

// The Player One HID devices on the bus, each named by its sysfs device path. The kernel numbers every HID device it
// binds (0003:A0A0:F001.0005), so a pulled wheel's path disappears and a replugged one comes back under a new
// number. Reads only sysfs, never the SDK. Adds nothing when nothing matches or sysfs cannot be read.
void add_player_one_hid_devices(const std::filesystem::path& sysfs_root, std::set<std::string>& found) {
    std::error_code ec;
    for (std::filesystem::directory_iterator it(sysfs_root / "class" / "hidraw", ec), end; !ec && it != end;
         it.increment(ec)) {
        const auto device = it->path() / "device";
        std::ifstream uevent(device / "uevent");
        std::string line;
        bool matches = false;
        while (!matches && std::getline(uevent, line)) {
            matches = line.starts_with(kPlayerOneHidId);
        }
        if (!matches) {
            continue;
        }
        std::error_code canonical_ec;
        const auto path = std::filesystem::canonical(device, canonical_ec);
        found.insert(canonical_ec ? device.string() : path.string());
    }
}

}  // namespace

class PlayerOnePWSDKWrapper::Impl {
public:
    std::mutex mutex_;
    struct WheelUsage {
        int open_count = 0;
        // The Player One HID devices on the bus when the wheel was opened (issue #3644). Taken at the first open
        // only: a reopen while another reference holds the wheel keeps this set from the earlier plug.
        std::set<std::string> devices;
    };
    std::unordered_map<int, WheelUsage> usage_;
    std::filesystem::path sysfs_root_{"/sys"};

    // Issue #3644: SDK 1.2.3 crashes the process when a command fails on a pulled wheel. Its retry closes the
    // device, reopens it by path without checking the result, and writes to the NULL handle. So before each SDK
    // call that sends a command, check that every Player One HID device present at the open still has its sysfs
    // device directory, and refuse without calling the SDK if one has gone: NotConnected when the directory does
    // not exist (positive evidence of a removal), DriverException when sysfs cannot be read (an ordinary failed
    // read, left to the link-health count). A pull of another Player One HID device therefore also reads as this
    // wheel's removal, a loss a Connect undoes; with no device found at the open (no sysfs), there is nothing to
    // check. A pull during the SDK call itself is not caught. Caller holds mutex_.
    void require_present_locked(int handle, const std::string& context) const {
        const auto it = usage_.find(handle);
        if (it == usage_.end()) {
            return;
        }
        for (const auto& device : it->second.devices) {
            std::error_code ec;
            const bool present = std::filesystem::exists(device, ec);
            if (ec) {
                throw AlpacaException(
                    context + ": could not check that the Phoenix Wheel is on USB (" + ec.message() + ")",
                    AlpacaError::DriverException);
            }
            if (!present) {
                throw AlpacaException(context + ": the Phoenix Wheel is no longer on USB", AlpacaError::NotConnected);
            }
        }
    }
};

PlayerOnePWSDKWrapper::PlayerOnePWSDKWrapper() : pimpl_(std::make_unique<Impl>()) {}

PlayerOnePWSDKWrapper::~PlayerOnePWSDKWrapper() = default;

PlayerOnePWSDKWrapper& PlayerOnePWSDKWrapper::instance() {
    static PlayerOnePWSDKWrapper wrapper;
    return wrapper;
}

std::vector<PlayerOnePWInfo> PlayerOnePWSDKWrapper::enumerate_wheels() {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    int count = POAGetPWCount();
    std::vector<PlayerOnePWInfo> result;
    if (count <= 0) {
        return result;
    }
    result.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        PWProperties props{};
        throw_on_error(POAGetPWProperties(i, &props), "POAGetPWProperties");
        result.push_back(convert_wheel_info(props));
    }
    return result;
}

bool PlayerOnePWSDKWrapper::get_wheel_info_by_index(int wheel_index, PlayerOnePWInfo& info) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    PWProperties props{};
    if (POAGetPWProperties(wheel_index, &props) != PW_OK) {
        return false;
    }
    info = convert_wheel_info(props);
    return true;
}

bool PlayerOnePWSDKWrapper::get_wheel_info_by_handle(int handle, PlayerOnePWInfo& info) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    try {
        pimpl_->require_present_locked(handle, "POAGetPWPropertiesByHandle");
    } catch (const AlpacaException&) {
        return false;  // the wheel is gone: no SDK call (issue #3644)
    }
    PWProperties props{};
    if (POAGetPWPropertiesByHandle(handle, &props) != PW_OK) {
        return false;
    }
    info = convert_wheel_info(props);
    return true;
}

void PlayerOnePWSDKWrapper::open_wheel(int handle) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    auto& usage = pimpl_->usage_[handle];
    if (usage.open_count == 0) {
        try {
            usage.devices.clear();
            add_player_one_hid_devices(pimpl_->sysfs_root_, usage.devices);
            throw_on_error(POAOpenPW(handle), "POAOpenPW");
        } catch (...) {
            // Nothing was opened — drop the zero-count entry inserted by
            // operator[] above rather than leaving a stale map node.
            pimpl_->usage_.erase(handle);
            throw;
        }
    }
    ++usage.open_count;
}

void PlayerOnePWSDKWrapper::close_wheel(int handle) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    auto it = pimpl_->usage_.find(handle);
    if (it == pimpl_->usage_.end() || it->second.open_count <= 0) {
        return;
    }
    --it->second.open_count;
    if (it->second.open_count == 0) {
        // Erase the bookkeeping first: a failing SDK close (e.g. device
        // unplugged) must not leave a zero-count entry that turns every
        // later close into a no-op and leaks the handle. This assumes an
        // SDK close error means the handle is unusable on the SDK side —
        // a later open performs a fresh SDK open instead of reusing
        // half-closed state.
        pimpl_->usage_.erase(it);
        throw_on_error(POAClosePW(handle), "POAClosePW");
    }
}

int PlayerOnePWSDKWrapper::get_position(int handle) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    pimpl_->require_present_locked(handle, "POAGetPWState");
    PWState state = PW_STATE_CLOSED;
    throw_on_error(POAGetPWState(handle, &state), "POAGetPWState");
    if (state == PW_STATE_MOVING) {
        return -1;
    }
    int position = 0;
    PWErrors code = POAGetCurrentPosition(handle, &position);
    if (code == PW_ERROR_IS_MOVING) {
        // The wheel started moving between the state read and the position
        // read — still maps to the ASCOM "moving" value.
        return -1;
    }
    throw_on_error(code, "POAGetCurrentPosition");
    return position;
}

void PlayerOnePWSDKWrapper::goto_position(int handle, int position) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    pimpl_->require_present_locked(handle, "POAGotoPosition");
    throw_on_error(POAGotoPosition(handle, position), "POAGotoPosition");
}

bool PlayerOnePWSDKWrapper::is_moving(int handle) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    pimpl_->require_present_locked(handle, "POAGetPWState");
    PWState state = PW_STATE_CLOSED;
    throw_on_error(POAGetPWState(handle, &state), "POAGetPWState");
    return state == PW_STATE_MOVING;
}

bool PlayerOnePWSDKWrapper::get_one_way(int handle) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    pimpl_->require_present_locked(handle, "POAGetOneWay");
    int one_way = 0;
    throw_on_error(POAGetOneWay(handle, &one_way), "POAGetOneWay");
    return one_way != 0;
}

void PlayerOnePWSDKWrapper::set_one_way(int handle, bool one_way) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    pimpl_->require_present_locked(handle, "POASetOneWay");
    throw_on_error(POASetOneWay(handle, one_way ? 1 : 0), "POASetOneWay");
}

std::string PlayerOnePWSDKWrapper::get_filter_alias(int handle, int position) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    pimpl_->require_present_locked(handle, "POAGetPWFilterAlias");
    char alias[MAX_NAME_LEN + 1] = {};
    throw_on_error(POAGetPWFilterAlias(handle, position, alias, MAX_NAME_LEN), "POAGetPWFilterAlias");
    return alias;
}

int PlayerOnePWSDKWrapper::get_focus_offset(int handle, int position) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    pimpl_->require_present_locked(handle, "POAGetPWFocusOffset");
    int focus_offset = 0;
    throw_on_error(POAGetPWFocusOffset(handle, position, &focus_offset), "POAGetPWFocusOffset");
    return focus_offset;
}

void PlayerOnePWSDKWrapper::reset_wheel(int handle) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    pimpl_->require_present_locked(handle, "POAResetPW");
    throw_on_error(POAResetPW(handle), "POAResetPW");
}

std::string PlayerOnePWSDKWrapper::get_sdk_version() {
    const char* version = POAGetPWSDKVer();
    if (!version) {
        return "unknown";
    }
    return version;
}

int PlayerOnePWSDKWrapper::get_api_version() { return POAGetPWAPIVer(); }

void PlayerOnePWSDKWrapper::set_sysfs_root_for_testing(std::string root) {
    std::lock_guard<std::mutex> lock(pimpl_->mutex_);
    pimpl_->sysfs_root_ = std::move(root);
}

}  // namespace alpacacore::vendor::playerone
