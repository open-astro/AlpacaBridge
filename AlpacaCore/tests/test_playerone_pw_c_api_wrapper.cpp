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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/playerone/playerone_pw_wrapper.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>

#include "catch2_compat.h"
#include "fake_playerone_pw_c_api.h"

namespace {

namespace fake = alpacacore::test::fake_playerone_pw_c;
using alpacacore::AlpacaException;
using alpacacore::vendor::playerone::PlayerOnePWInfo;
using alpacacore::vendor::playerone::PlayerOnePWSDKWrapper;
namespace AlpacaError = alpacacore::AlpacaError;

constexpr int kWheelHandle = 17;

fake::Wheel& add_wheel() {
    fake::Wheel wheel;
    wheel.properties.Handle = kWheelHandle;
    std::strcpy(wheel.properties.Name, "Phoenix Wheel");
    std::strcpy(wheel.properties.SN, "PW001");
    wheel.slots = {{"Clear", 0}, {"Red", 21}, {"Green", -17}, {"Blue", 5}, {"Luminance", 3}};
    wheel.properties.PositionCount = static_cast<int>(wheel.slots.size());
    return fake::state().wheels.emplace_back(std::move(wheel));
}

// The wrapper is process-wide. Each successful logical open is paired even if
// a test assertion fails before its final check.
class OpenWheel {
public:
    explicit OpenWheel(PlayerOnePWSDKWrapper& wrapper) : wrapper_(wrapper) { wrapper_.open_wheel(kWheelHandle); }
    OpenWheel(const OpenWheel&) = delete;
    OpenWheel& operator=(const OpenWheel&) = delete;
    ~OpenWheel() {
        try {
            close();
        } catch (const AlpacaException&) {
            // The wrapper drops its logical open before trying the SDK close.
        }
    }

    void close() {
        if (std::exchange(open_, false)) wrapper_.close_wheel(kWheelHandle);
    }

private:
    PlayerOnePWSDKWrapper& wrapper_;
    bool open_ = true;
};

}  // namespace

TEST_CASE("FakePlayerOnePhoenixCApi enforces open state and consumes a scripted refusal once",
          "[playerone][pw-c-api]") {
    fake::reset();
    auto& wheel = add_wheel();
    int position = -1;
    CHECK(POAGetCurrentPosition(kWheelHandle, &position) == PW_ERROR_NOT_OPENED);
    CHECK(POAOpenPW(-1) == PW_ERROR_INVALID_HANDLE);

    fake::state().fail_next("POAOpenPW", PW_ERROR_OPERATION_FAILED);
    CHECK(POAOpenPW(kWheelHandle) == PW_ERROR_OPERATION_FAILED);
    CHECK_FALSE(wheel.open);
    REQUIRE(POAOpenPW(kWheelHandle) == PW_OK);
    CHECK(POAOpenPW(kWheelHandle) == PW_ERROR_OPERATION_FAILED);
    CHECK(POAGotoPosition(kWheelHandle, 5) == PW_ERROR_INVALID_ARGU);
    CHECK(POAGotoPosition(kWheelHandle, 3) == PW_OK);
    CHECK(POAGetCurrentPosition(kWheelHandle, &position) == PW_ERROR_IS_MOVING);
    wheel.finish_move();
    CHECK(POAGetCurrentPosition(kWheelHandle, &position) == PW_OK);
    CHECK(position == 3);
    CHECK(POAClosePW(kWheelHandle) == PW_OK);
}

TEST_CASE("Phoenix SDK wrapper enumerates wheels and translates identity and version", "[playerone][pw-c-api]") {
    fake::reset();
    auto& wrapper = PlayerOnePWSDKWrapper::instance();
    CHECK(wrapper.enumerate_wheels().empty());
    auto& wheel = add_wheel();

    const auto listed = wrapper.enumerate_wheels();
    REQUIRE(listed.size() == 1);
    CHECK(listed[0].handle == kWheelHandle);
    CHECK(listed[0].name == "Phoenix Wheel");
    CHECK(listed[0].serial_number == "PW001");
    CHECK(listed[0].position_count == 5);
    PlayerOnePWInfo info{};
    CHECK(wrapper.get_wheel_info_by_index(0, info));
    CHECK(info.handle == kWheelHandle);
    CHECK(wrapper.get_wheel_info_by_handle(kWheelHandle, info));
    CHECK(info.serial_number == "PW001");
    CHECK_FALSE(wrapper.get_wheel_info_by_index(1, info));
    CHECK_FALSE(wrapper.get_wheel_info_by_handle(-1, info));
    wheel.listed = false;
    CHECK(wrapper.enumerate_wheels().empty());

    CHECK(wrapper.get_sdk_version() == "1.2.3");
    CHECK(wrapper.get_api_version() == 20200202);
    fake::state().sdk_version = nullptr;
    CHECK(wrapper.get_sdk_version() == "unknown");
}

TEST_CASE("Phoenix SDK wrapper retains the wheel until the last logical close", "[playerone][pw-c-api]") {
    fake::reset();
    auto& wheel = add_wheel();
    auto& wrapper = PlayerOnePWSDKWrapper::instance();
    wrapper.close_wheel(kWheelHandle);
    CHECK(fake::state().count("POAClosePW") == 0);

    fake::state().fail_next("POAOpenPW", PW_ERROR_OPERATION_FAILED);
    CHECK_THROWS_AS(wrapper.open_wheel(kWheelHandle), AlpacaException);
    CHECK_FALSE(wheel.open);
    OpenWheel first(wrapper);
    OpenWheel second(wrapper);
    CHECK(fake::state().count("POAOpenPW") == 2);
    first.close();
    CHECK(wheel.open);
    CHECK(fake::state().count("POAClosePW") == 0);
    second.close();
    CHECK_FALSE(wheel.open);
    CHECK(fake::state().count("POAClosePW") == 1);
}

TEST_CASE("Phoenix SDK wrapper reports motion and recovers from a firmware error", "[playerone][pw-c-api]") {
    fake::reset();
    auto& wheel = add_wheel();
    auto& wrapper = PlayerOnePWSDKWrapper::instance();
    OpenWheel opened(wrapper);
    CHECK(wrapper.get_position(kWheelHandle) == 0);
    CHECK_FALSE(wrapper.is_moving(kWheelHandle));
    wrapper.goto_position(kWheelHandle, 2);
    CHECK(wrapper.is_moving(kWheelHandle));
    const auto reads = fake::state().count("POAGetCurrentPosition");
    CHECK(wrapper.get_position(kWheelHandle) == -1);
    CHECK(fake::state().count("POAGetCurrentPosition") == reads);
    wheel.finish_move();

    fake::state().fail_next("POAGetCurrentPosition", PW_ERROR_IS_MOVING);
    CHECK(wrapper.get_position(kWheelHandle) == -1);
    CHECK(wrapper.get_position(kWheelHandle) == 2);
    CHECK(wrapper.get_filter_alias(kWheelHandle, 2) == "Green");
    CHECK(wrapper.get_focus_offset(kWheelHandle, 2) == -17);
    CHECK_FALSE(wrapper.get_one_way(kWheelHandle));
    wrapper.set_one_way(kWheelHandle, true);
    CHECK(wrapper.get_one_way(kWheelHandle));
    wrapper.set_one_way(kWheelHandle, false);
    CHECK_FALSE(wrapper.get_one_way(kWheelHandle));

    wheel.firmware_error = true;
    try {
        static_cast<void>(wrapper.get_position(kWheelHandle));
        FAIL("The SDK returned PW_ERROR_FIRMWARE_ERROR");
    } catch (const AlpacaException& error) {
        CHECK(error.error_code() == AlpacaError::DriverException);
        CHECK(std::string(error.what()).find("PW_ERROR_FIRMWARE_ERROR") != std::string::npos);
    }
    wrapper.reset_wheel(kWheelHandle);
    CHECK(wrapper.get_position(kWheelHandle) == 0);
}

TEST_CASE("Phoenix SDK wrapper translates the API's error categories", "[playerone][pw-c-api]") {
    fake::reset();
    add_wheel();
    auto& wrapper = PlayerOnePWSDKWrapper::instance();
    const std::array errors{
        std::pair{PW_ERROR_INVALID_INDEX, AlpacaError::InvalidValue},
        std::pair{PW_ERROR_INVALID_HANDLE, AlpacaError::InvalidValue},
        std::pair{PW_ERROR_INVALID_ARGU, AlpacaError::InvalidValue},
        std::pair{PW_ERROR_NOT_OPENED, AlpacaError::NotConnected},
        std::pair{PW_ERROR_NOT_FOUND, AlpacaError::NotConnected},
        std::pair{PW_ERROR_IS_MOVING, AlpacaError::InvalidOperation},
        std::pair{PW_ERROR_POINTER, AlpacaError::DriverException},
    };

    for (const auto& [sdk_error, alpaca_error] : errors) {
        CAPTURE(sdk_error);
        fake::state().fail_next("POAGetPWProperties", sdk_error);
        try {
            static_cast<void>(wrapper.enumerate_wheels());
            FAIL("The SDK refused the property read");
        } catch (const AlpacaException& error) {
            CHECK(error.error_code() == alpaca_error);
            CHECK(std::string(error.what()) == std::string("POAGetPWProperties: ") + POAGetPWErrorString(sdk_error));
        }
    }
    CHECK(wrapper.enumerate_wheels().size() == 1);
}

TEST_CASE("Phoenix SDK wrapper bounds full-width wheel identity fields", "[playerone][pw-c-api]") {
    fake::reset();
    auto& wheel = add_wheel();
    std::fill_n(wheel.properties.Name, sizeof(wheel.properties.Name), 'N');
    std::fill_n(wheel.properties.SN, sizeof(wheel.properties.SN), 'S');
    wheel.properties.Reserved[0] = 'R';

    auto& wrapper = PlayerOnePWSDKWrapper::instance();
    PlayerOnePWInfo info{};
    REQUIRE(wrapper.get_wheel_info_by_index(0, info));
    CHECK(info.name == std::string(sizeof(wheel.properties.Name), 'N'));
    CHECK(info.serial_number == std::string(sizeof(wheel.properties.SN), 'S'));
}

// ---- #2959: the mutants a Mull run left alive ----

namespace {

int error_code_of(const std::function<void()>& call) {
    try {
        call();
    } catch (const AlpacaException& error) {
        return error.error_code();
    }
    return 0;
}

}  // namespace

// Falsified by: playerone_pw_wrapper.cpp:220 get_position drops the POAGetPWState result (a refused state read gives
// position 0); :167 goto_position drops POAGotoPosition's (a refused slot moves silently); :173 is_moving drops
// POAGetPWState's (false); :180 get_one_way drops POAGetOneWay's (false); :186 set_one_way drops POASetOneWay's; :192
// get_filter_alias drops POAGetPWFilterAlias's (""); :199 get_focus_offset drops POAGetPWFocusOffset's (0); :205
// reset_wheel drops POAResetPW's.
TEST_CASE("Phoenix SDK wrapper raises each wheel call the SDK refuses", "[playerone][pw-c-api]") {
    fake::reset();
    add_wheel();
    auto& wrapper = PlayerOnePWSDKWrapper::instance();
    OpenWheel opened(wrapper);

    fake::state().fail_next("POAGetPWState", PW_ERROR_NOT_FOUND);
    CHECK(error_code_of([&] { static_cast<void>(wrapper.get_position(kWheelHandle)); }) == AlpacaError::NotConnected);
    fake::state().fail_next("POAGetPWState", PW_ERROR_NOT_FOUND);
    CHECK(error_code_of([&] { static_cast<void>(wrapper.is_moving(kWheelHandle)); }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { wrapper.goto_position(kWheelHandle, 5); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { static_cast<void>(wrapper.get_filter_alias(kWheelHandle, 9)); }) ==
          AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { static_cast<void>(wrapper.get_focus_offset(kWheelHandle, 9)); }) ==
          AlpacaError::InvalidValue);
    fake::state().fail_next("POAGetOneWay", PW_ERROR_NOT_OPENED);
    CHECK(error_code_of([&] { static_cast<void>(wrapper.get_one_way(kWheelHandle)); }) == AlpacaError::NotConnected);
    fake::state().fail_next("POASetOneWay", PW_ERROR_NOT_OPENED);
    CHECK(error_code_of([&] { wrapper.set_one_way(kWheelHandle, true); }) == AlpacaError::NotConnected);
    fake::state().fail_next("POAResetPW", PW_ERROR_NOT_OPENED);
    CHECK(error_code_of([&] { wrapper.reset_wheel(kWheelHandle); }) == AlpacaError::NotConnected);
}

// Falsified by: playerone_pw_wrapper.cpp:212 close_wheel drops the POAClosePW result (a refused last close is silent).
TEST_CASE("Phoenix SDK wrapper raises a refused last close and forgets the open", "[playerone][pw-c-api]") {
    fake::reset();
    add_wheel();
    auto& wrapper = PlayerOnePWSDKWrapper::instance();
    wrapper.open_wheel(kWheelHandle);

    fake::state().fail_next("POAClosePW", PW_ERROR_OPERATION_FAILED);
    CHECK(error_code_of([&] { wrapper.close_wheel(kWheelHandle); }) == AlpacaError::DriverException);
    // The logical open is gone, so a second close never reaches the SDK.
    wrapper.close_wheel(kWheelHandle);
    CHECK(fake::state().count("POAClosePW") == 1);
    // The scripted refusal left the fake's wheel open; close it so the next case's reset() passes.
    CHECK(POAClosePW(kWheelHandle) == PW_OK);
}

namespace {

// A sysfs tree of hidraw nodes: class/hidraw/<node>/device links to devices/<instance>, whose uevent carries the
// HID_ID line, as the kernel lays it out.
class FakeSysfs {
public:
    FakeSysfs() : root_(std::filesystem::temp_directory_path() / ("pw-sysfs-" + std::to_string(::getpid()))) {
        std::filesystem::remove_all(root_);
        std::filesystem::create_directories(root_ / "class" / "hidraw");
        PlayerOnePWSDKWrapper::instance().set_sysfs_root_for_testing(root_.string());
    }
    FakeSysfs(const FakeSysfs&) = delete;
    FakeSysfs& operator=(const FakeSysfs&) = delete;
    ~FakeSysfs() {
        PlayerOnePWSDKWrapper::instance().set_sysfs_root_for_testing("/sys");
        std::error_code ec;
        std::filesystem::permissions(root_ / "devices", std::filesystem::perms::owner_all, ec);
        std::filesystem::remove_all(root_, ec);
    }

    void plug(const std::string& node, const std::string& instance, const std::string& hid_id) {
        const auto device = root_ / "devices" / instance;
        std::filesystem::create_directories(device);
        std::ofstream(device / "uevent") << "DRIVER=hid-generic\nHID_ID=" << hid_id << "\nHID_NAME=test\n";
        std::filesystem::create_directories(root_ / "class" / "hidraw" / node);
        std::filesystem::create_directory_symlink(device, root_ / "class" / "hidraw" / node / "device");
    }
    // Makes devices/ unreadable (0) or readable again (1): a stat of a device under it fails with EACCES.
    void set_devices_readable(bool readable) {
        std::filesystem::permissions(root_ / "devices",
                                     readable ? std::filesystem::perms::owner_all : std::filesystem::perms::none);
    }
    void pull(const std::string& node, const std::string& instance) {
        std::filesystem::remove_all(root_ / "class" / "hidraw" / node);
        std::filesystem::remove_all(root_ / "devices" / instance);
    }

private:
    std::filesystem::path root_;
};

constexpr const char* kWheelHidId = "0003:0000A0A0:0000F001";

}  // namespace

// Issue #3644: SDK 1.2.3 crashes on a command to a pulled wheel (its retry writes to a NULL handle), so the wrapper
// checks sysfs before each command and refuses a wheel gone from USB with NotConnected, without calling the SDK.
// Falsified by: playerone_pw_wrapper.cpp require_present_locked() returning early (POAGetPWState is called after the
// pull), or open_wheel() not recording the devices (nothing to check: the calls reach the SDK), or
// add_player_one_hid_devices() matching any HID device (the pulled keyboard below would lose the wheel), or the check
// comparing node names rather than device paths (the replug under the same node would pass).
TEST_CASE("Phoenix SDK wrapper refuses a wheel gone from USB without calling the SDK", "[playerone][pw-c-api]") {
    fake::reset();
    add_wheel();
    FakeSysfs sysfs;
    sysfs.plug("hidraw0", "0003:A0A0:F001.0005", kWheelHidId);
    sysfs.plug("hidraw1", "0003:046D:C31C.0002", "0003:0000046D:0000C31C");
    auto& wrapper = PlayerOnePWSDKWrapper::instance();
    OpenWheel open(wrapper);
    CHECK(wrapper.get_position(kWheelHandle) == 0);
    sysfs.pull("hidraw1", "0003:046D:C31C.0002");  // another vendor's HID device: not the wheel
    CHECK(wrapper.get_position(kWheelHandle) == 0);
    const auto states = fake::state().count("POAGetPWState");

    sysfs.pull("hidraw0", "0003:A0A0:F001.0005");
    const auto require_removed = [](const std::function<void()>& call) {
        try {
            call();
            FAIL("expected NotConnected");
        } catch (const AlpacaException& e) {
            CHECK(e.error_code() == AlpacaError::NotConnected);
            CHECK(std::string(e.what()).find("no longer on USB") != std::string::npos);
        }
    };
    require_removed([&] { (void)wrapper.get_position(kWheelHandle); });
    require_removed([&] { (void)wrapper.is_moving(kWheelHandle); });
    require_removed([&] { wrapper.goto_position(kWheelHandle, 2); });
    require_removed([&] { (void)wrapper.get_one_way(kWheelHandle); });
    require_removed([&] { wrapper.set_one_way(kWheelHandle, true); });
    require_removed([&] { (void)wrapper.get_filter_alias(kWheelHandle, 0); });
    require_removed([&] { (void)wrapper.get_focus_offset(kWheelHandle, 0); });
    require_removed([&] { wrapper.reset_wheel(kWheelHandle); });
    PlayerOnePWInfo info{};
    CHECK_FALSE(wrapper.get_wheel_info_by_handle(kWheelHandle, info));
    CHECK(fake::state().count("POAGetPWState") == states);
    CHECK(fake::state().count("POAGotoPosition") == 0);
    CHECK(fake::state().count("POAGetPWPropertiesByHandle") == 0);

    // Back under the same node with a new kernel number: still not the device that was opened.
    sysfs.plug("hidraw0", "0003:A0A0:F001.0006", kWheelHidId);
    require_removed([&] { (void)wrapper.get_position(kWheelHandle); });
    open.close();  // the close sends no command: it still reaches the SDK
    CHECK(fake::state().count("POAClosePW") == 1);

    // A fresh open records the device now on the bus.
    OpenWheel reopened(wrapper);
    CHECK(wrapper.get_position(kWheelHandle) == 0);
}

// Issue #3644: only a device directory that is gone is a removal; a sysfs that cannot be read is an ordinary failed
// read (DriverException, for the link-health count), and the SDK is still not called.
// Falsified by: playerone_pw_wrapper.cpp require_present_locked() ignoring the stat's error code (the unreadable
// device reads as gone: NotConnected), or calling the SDK when it cannot check (POAGetPWState is called).
TEST_CASE("Phoenix SDK wrapper reads an unreadable sysfs as a failed read, not a removal", "[playerone][pw-c-api]") {
    if (::geteuid() == 0) {
        WARN("running as root: a directory without permissions still reads");
        return;
    }
    fake::reset();
    add_wheel();
    FakeSysfs sysfs;
    sysfs.plug("hidraw0", "0003:A0A0:F001.0007", kWheelHidId);
    auto& wrapper = PlayerOnePWSDKWrapper::instance();
    OpenWheel open(wrapper);
    CHECK(wrapper.get_position(kWheelHandle) == 0);
    const auto states = fake::state().count("POAGetPWState");
    sysfs.set_devices_readable(false);
    try {
        (void)wrapper.get_position(kWheelHandle);
        FAIL("expected DriverException");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("could not check") != std::string::npos);
    }
    CHECK(fake::state().count("POAGetPWState") == states);
    sysfs.set_devices_readable(true);
    CHECK(wrapper.get_position(kWheelHandle) == 0);
}
