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

// Replug evidence for a USB camera opened through a vendor SDK (issue #3688, decision 0009 rule 2).
//
// A camera pulled and plugged back in before any call failed is listed again by its SDK, so the open handle's
// generic errors are not evidence by themselves. The kernel gives a device a new device number on every plug, at
// the same sysfs path (rig, 2026-12-20: a QHY5III585M on 8-1 went from devnum 2 to 3, a Ceres 462M from 4 to 5).
// So the wrapper records, at the open, the device number of every USB device of the vendor's ID, and after a
// failed call asks whether one of them has gone or been renumbered. Reads only sysfs files, never the SDK or the
// bus. The devices are not matched to one camera (the SDKs expose no USB path), so a replug of another device of
// the same vendor also reads as changed(), which is asked only after a call failed. A check with no failed call
// behind it asks all_changed(), which another device's replug cannot answer (issue #3526). A wrapper that knows
// the exact USB address can instead record only its own device and ask changed() while idle (#4247).

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace alpacacore::util {

namespace detail {

// The first line of a sysfs attribute; @p ok is false when it cannot be read.
inline std::string read_usb_attribute(const std::filesystem::path& file, bool& ok) {
    std::ifstream in(file);
    std::string line;
    ok = static_cast<bool>(in) && static_cast<bool>(std::getline(in, line));
    return line;
}

}  // namespace detail

class UsbDevnumSnapshot {
public:
    UsbDevnumSnapshot() = default;

    /// The USB devices under @p sysfs_root (normally "/sys") whose idVendor is @p vendor_id (lower-case hex, as
    /// sysfs spells it, e.g. "1618"), each with its device number. Empty when none match or sysfs cannot be read.
    static UsbDevnumSnapshot take(const std::filesystem::path& sysfs_root, std::string_view vendor_id) {
        return collect(sysfs_root, "idVendor", vendor_id);
    }

    /// A port with a known USB address identifies just one device, even among identical cameras.
    static UsbDevnumSnapshot take_address(const std::filesystem::path& sysfs_root, unsigned bus, unsigned device) {
        return collect(sysfs_root, "busnum", std::to_string(bus), std::to_string(device));
    }

    bool empty() const { return devnums_.empty(); }

    /// True when a recorded device's sysfs directory no longer exists, or answers another device number: the
    /// device left the bus since the snapshot, whether or not it came back. A file that exists but cannot be read
    /// is no evidence. Always false for an empty snapshot.
    bool changed() const { return std::any_of(devnums_.begin(), devnums_.end(), left_the_bus); }

    /// True when every recorded device has left the bus since the snapshot, so the opened camera has too, whichever
    /// of them it is. Always false for an empty snapshot.
    bool all_changed() const { return !empty() && std::all_of(devnums_.begin(), devnums_.end(), left_the_bus); }

private:
    static UsbDevnumSnapshot collect(const std::filesystem::path& sysfs_root, std::string_view attribute,
                                     std::string_view value, std::string_view wanted_devnum = {}) {
        // Collected into a local map and handed to the constructor, not built in a named snapshot: a returned named
        // local's only destructor call is the exception path, a line no test reaches (the coverage gate, #3688).
        std::map<std::filesystem::path, std::string> devnums;
        std::error_code ec;
        for (std::filesystem::directory_iterator it(sysfs_root / "bus" / "usb" / "devices", ec), end; !ec && it != end;
             it.increment(ec)) {
            bool ok = false;
            if (detail::read_usb_attribute(it->path() / attribute, ok) != value || !ok) {
                continue;
            }
            const std::string devnum = detail::read_usb_attribute(it->path() / "devnum", ok);
            if (ok && (wanted_devnum.empty() || devnum == wanted_devnum)) {
                devnums.emplace(it->path(), devnum);
            }
        }
        return UsbDevnumSnapshot(std::move(devnums));
    }

    static bool left_the_bus(const std::pair<const std::filesystem::path, std::string>& device) {
        const auto& [dir, devnum] = device;
        std::error_code ec;
        const bool present = std::filesystem::exists(dir, ec);
        if (ec) {
            return false;
        }
        if (!present) {
            // A missing sysfs tree is no evidence that this device was removed.
            return std::filesystem::is_directory(dir.parent_path(), ec);
        }
        bool ok = false;
        const std::string now = detail::read_usb_attribute(dir / "devnum", ok);
        return ok && now != devnum;
    }

    explicit UsbDevnumSnapshot(std::map<std::filesystem::path, std::string> devnums) : devnums_(std::move(devnums)) {}

    std::map<std::filesystem::path, std::string> devnums_;
};

}  // namespace alpacacore::util
