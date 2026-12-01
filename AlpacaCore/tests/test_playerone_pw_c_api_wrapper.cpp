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

#include <algorithm>
#include <array>
#include <cstring>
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

// Falsified by: playerone_pw_wrapper.cpp:150 get_position drops the POAGetPWState result (a refused state read gives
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

// Falsified by: playerone_pw_wrapper.cpp:143 close_wheel drops the POAClosePW result (a refused last close is silent).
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
