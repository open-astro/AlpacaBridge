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

#include <alpacacore/util/usb_replug.h>
#include <unistd.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>

#include "catch2_compat.h"

namespace {

namespace fs = std::filesystem;

// A sysfs tree under a fresh temporary root: bus/usb/devices/<name>/{idVendor,devnum}.
struct FakeSysfs {
    fs::path root = fs::temp_directory_path() / ("ab-usb-replug-" + std::to_string(::getpid()) + "-" +
                                                 std::to_string(reinterpret_cast<std::uintptr_t>(this)));
    FakeSysfs() { fs::create_directories(root / "bus" / "usb" / "devices"); }
    ~FakeSysfs() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    FakeSysfs(const FakeSysfs&) = delete;
    FakeSysfs& operator=(const FakeSysfs&) = delete;

    fs::path dir(const std::string& name) const { return root / "bus" / "usb" / "devices" / name; }
    void plug(const std::string& name, const std::string& vendor, const std::string& devnum) const {
        fs::create_directories(dir(name));
        std::ofstream(dir(name) / "idVendor") << vendor << '\n';
        std::ofstream(dir(name) / "devnum") << devnum << '\n';
    }
    void unplug(const std::string& name) const { fs::remove_all(dir(name)); }
};

}  // namespace

using alpacacore::util::UsbDevnumSnapshot;

// Issue #3688 (rig, 2026-12-20): a replug brings the device back at the same sysfs path under a new device number.
// Falsified by: UsbDevnumSnapshot::changed() comparing only that the directory exists (the replug reads unchanged).
TEST_CASE("UsbDevnumSnapshot: a pull, and a pull and replug, read as changed (#3688)", "[usb_replug][issue3688]") {
    FakeSysfs sysfs;
    sysfs.plug("8-1", "1618", "2");
    sysfs.plug("1-1", "1d6b", "1");  // another vendor: not recorded
    const auto snapshot = UsbDevnumSnapshot::take(sysfs.root, "1618");
    REQUIRE_FALSE(snapshot.empty());
    CHECK_FALSE(snapshot.changed());

    sysfs.plug("1-1", "1d6b", "9");  // another vendor's replug is not this vendor's
    CHECK_FALSE(snapshot.changed());

    sysfs.unplug("8-1");
    CHECK(snapshot.changed());  // pulled and still out

    sysfs.plug("8-1", "1618", "3");
    CHECK(snapshot.changed());  // back at the same path, renumbered

    const auto after = UsbDevnumSnapshot::take(sysfs.root, "1618");
    CHECK_FALSE(after.changed());  // a fresh open's snapshot starts clean
}

// Falsified by: UsbDevnumSnapshot::all_changed() answering changed(), so one device's replug speaks for the others.
TEST_CASE("UsbDevnumSnapshot: all_changed needs every recorded device to have left (#3526)",
          "[usb_replug][issue3526]") {
    FakeSysfs sysfs;
    CHECK_FALSE(UsbDevnumSnapshot::take(sysfs.root, "1618").all_changed());  // empty: no evidence
    sysfs.plug("8-1", "1618", "2");
    sysfs.plug("1-2", "1618", "5");
    const auto snapshot = UsbDevnumSnapshot::take(sysfs.root, "1618");
    CHECK_FALSE(snapshot.all_changed());

    sysfs.plug("1-2", "1618", "6");  // one replugged
    CHECK(snapshot.changed());
    CHECK_FALSE(snapshot.all_changed());
    sysfs.unplug("8-1");  // and the other pulled
    CHECK(snapshot.all_changed());
}

TEST_CASE("UsbDevnumSnapshot: no matching device or no sysfs is never a change (#3688)", "[usb_replug][issue3688]") {
    FakeSysfs sysfs;
    sysfs.plug("1-1", "1d6b", "1");
    const auto none = UsbDevnumSnapshot::take(sysfs.root, "a0a0");
    CHECK(none.empty());
    CHECK_FALSE(none.changed());

    const auto missing = UsbDevnumSnapshot::take(sysfs.root / "absent", "1618");
    CHECK(missing.empty());
    CHECK_FALSE(missing.changed());
}

// A devnum that cannot be looked up (here a symlink loop, ELOOP even for root) is no evidence either way: the device
// is not read as pulled.
// Falsified by: UsbDevnumSnapshot::changed() reading a failed exists() check as a device that is gone.
TEST_CASE("UsbDevnumSnapshot: a devnum that cannot be looked up is no evidence (#3688)", "[usb_replug][issue3688]") {
    FakeSysfs sysfs;
    sysfs.plug("8-1", "1618", "2");
    const auto snapshot = UsbDevnumSnapshot::take(sysfs.root, "1618");
    REQUIRE_FALSE(snapshot.empty());

    SECTION("the device directory cannot be resolved") {
        sysfs.unplug("8-1");
        fs::create_directory_symlink("8-1", sysfs.dir("8-1"));
    }
    SECTION("the directory exists but the attribute cannot be read") {
        fs::remove(sysfs.dir("8-1") / "devnum");
        fs::create_symlink("devnum", sysfs.dir("8-1") / "devnum");
    }
    CHECK_FALSE(snapshot.changed());
}
