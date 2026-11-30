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

// KNOWN PARITY GAPS
// - A test finishes a move explicitly. The fake uses no clock or USB traffic.
// - Only the Phoenix Wheel calls used by the wrapper are implemented. The
//   fixture runs on one thread and closes its logical opens between cases.

#include "fake_playerone_pw_c_api.h"

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace alpacacore::test::fake_playerone_pw_c {

void Wheel::finish_move() {
    if (destination) {
        position = *destination;
        destination.reset();
    }
}

void State::fail_next(std::string_view function, PWErrors error) {
    if (error == PW_OK) throw std::invalid_argument("A scripted failure needs a wheel error");
    failures[function].push_back(error);
}

std::size_t State::count(std::string_view function) const {
    return static_cast<std::size_t>(std::count(calls.begin(), calls.end(), function));
}

State& state() {
    static State fake;
    return fake;
}

void reset() {
    if (std::any_of(state().wheels.begin(), state().wheels.end(), [](const Wheel& wheel) { return wheel.open; })) {
        throw std::logic_error("A Phoenix Wheel case left a wheel open");
    }
    state() = {};
}

}  // namespace alpacacore::test::fake_playerone_pw_c

namespace {

using alpacacore::test::fake_playerone_pw_c::state;
using alpacacore::test::fake_playerone_pw_c::Wheel;

std::optional<PWErrors> scripted_failure(std::string_view function) {
    auto& fake = state();
    fake.calls.push_back(function);
    auto failures = fake.failures.find(function);
    if (failures == fake.failures.end() || failures->second.empty()) return std::nullopt;
    const PWErrors result = failures->second.front();
    failures->second.pop_front();
    return result;
}

template <typename Operation>
PWErrors with_wheel(std::string_view function, int handle, bool require_open, Operation operation) {
    if (const auto failure = scripted_failure(function)) return *failure;
    auto& wheels = state().wheels;
    auto wheel = std::find_if(wheels.begin(), wheels.end(),
                              [handle](const Wheel& candidate) { return candidate.properties.Handle == handle; });
    if (wheel == wheels.end()) return PW_ERROR_INVALID_HANDLE;
    if (!wheel->listed) return PW_ERROR_NOT_FOUND;
    if (require_open && !wheel->open) return PW_ERROR_NOT_OPENED;
    return operation(*wheel);
}

bool valid_position(const Wheel& wheel, int position) {
    return position >= 0 && static_cast<std::size_t>(position) < wheel.slots.size();
}

}  // namespace

int POAGetPWCount() {
    auto& fake = state();
    fake.calls.push_back(__func__);
    return static_cast<int>(
        std::count_if(fake.wheels.begin(), fake.wheels.end(), [](const Wheel& wheel) { return wheel.listed; }));
}

PWErrors POAGetPWProperties(int index, PWProperties* properties) {
    if (const auto failure = scripted_failure(__func__)) return *failure;
    if (!properties) return PW_ERROR_POINTER;
    if (index < 0) return PW_ERROR_INVALID_INDEX;
    for (const Wheel& wheel : state().wheels) {
        if (!wheel.listed) continue;
        if (index-- != 0) continue;
        *properties = wheel.properties;
        return PW_OK;
    }
    return PW_ERROR_INVALID_INDEX;
}

PWErrors POAGetPWPropertiesByHandle(int handle, PWProperties* properties) {
    return with_wheel(__func__, handle, false, [properties](const Wheel& wheel) {
        if (!properties) return PW_ERROR_POINTER;
        *properties = wheel.properties;
        return PW_OK;
    });
}

PWErrors POAOpenPW(int handle) {
    return with_wheel(__func__, handle, false, [](Wheel& wheel) {
        if (wheel.open) return PW_ERROR_OPERATION_FAILED;
        wheel.open = true;
        return PW_OK;
    });
}

PWErrors POAClosePW(int handle) {
    return with_wheel(__func__, handle, false, [](Wheel& wheel) {
        wheel.open = false;
        wheel.destination.reset();
        return PW_OK;
    });
}

PWErrors POAGetCurrentPosition(int handle, int* position) {
    return with_wheel(__func__, handle, true, [position](const Wheel& wheel) {
        if (!position) return PW_ERROR_POINTER;
        if (wheel.firmware_error) return PW_ERROR_FIRMWARE_ERROR;
        if (wheel.destination) return PW_ERROR_IS_MOVING;
        *position = wheel.position;
        return PW_OK;
    });
}

PWErrors POAGotoPosition(int handle, int position) {
    return with_wheel(__func__, handle, true, [position](Wheel& wheel) {
        if (!valid_position(wheel, position)) return PW_ERROR_INVALID_ARGU;
        if (wheel.firmware_error) return PW_ERROR_FIRMWARE_ERROR;
        if (wheel.destination) return PW_ERROR_IS_MOVING;
        if (position != wheel.position) wheel.destination = position;
        return PW_OK;
    });
}

PWErrors POAGetOneWay(int handle, int* one_way) {
    return with_wheel(__func__, handle, true, [one_way](const Wheel& wheel) {
        if (!one_way) return PW_ERROR_POINTER;
        *one_way = wheel.one_way;
        return PW_OK;
    });
}

PWErrors POASetOneWay(int handle, int one_way) {
    return with_wheel(__func__, handle, true, [one_way](Wheel& wheel) {
        wheel.one_way = one_way;
        return PW_OK;
    });
}

PWErrors POAGetPWState(int handle, PWState* status) {
    return with_wheel(__func__, handle, false, [status](const Wheel& wheel) {
        if (!status) return PW_ERROR_POINTER;
        *status = PW_STATE_CLOSED;
        if (wheel.open) *status = wheel.destination ? PW_STATE_MOVING : PW_STATE_OPENED;
        return PW_OK;
    });
}

PWErrors POAGetPWFilterAlias(int handle, int position, char* alias, int length) {
    return with_wheel(__func__, handle, true, [=](const Wheel& wheel) {
        if (!alias) return PW_ERROR_POINTER;
        if (!valid_position(wheel, position) || length < MAX_NAME_LEN) return PW_ERROR_INVALID_ARGU;
        const std::string& text = wheel.slots[static_cast<std::size_t>(position)].alias;
        std::memset(alias, 0, static_cast<std::size_t>(length));
        std::memcpy(alias, text.data(), std::min(text.size(), static_cast<std::size_t>(length)));
        return PW_OK;
    });
}

PWErrors POAGetPWFocusOffset(int handle, int position, int* offset) {
    return with_wheel(__func__, handle, true, [=](const Wheel& wheel) {
        if (!offset) return PW_ERROR_POINTER;
        if (!valid_position(wheel, position)) return PW_ERROR_INVALID_ARGU;
        *offset = wheel.slots[static_cast<std::size_t>(position)].focus_offset;
        return PW_OK;
    });
}

PWErrors POAResetPW(int handle) {
    return with_wheel(__func__, handle, true, [](Wheel& wheel) {
        wheel.firmware_error = false;
        wheel.destination.reset();
        wheel.position = 0;
        return PW_OK;
    });
}

const char* POAGetPWErrorString(PWErrors error) {
    switch (error) {
        case PW_OK:
            return "PW_OK";
        case PW_ERROR_INVALID_INDEX:
            return "PW_ERROR_INVALID_INDEX";
        case PW_ERROR_INVALID_HANDLE:
            return "PW_ERROR_INVALID_HANDLE";
        case PW_ERROR_INVALID_ARGU:
            return "PW_ERROR_INVALID_ARGU";
        case PW_ERROR_NOT_OPENED:
            return "PW_ERROR_NOT_OPENED";
        case PW_ERROR_NOT_FOUND:
            return "PW_ERROR_NOT_FOUND";
        case PW_ERROR_IS_MOVING:
            return "PW_ERROR_IS_MOVING";
        case PW_ERROR_POINTER:
            return "PW_ERROR_POINTER";
        case PW_ERROR_OPERATION_FAILED:
            return "PW_ERROR_OPERATION_FAILED";
        case PW_ERROR_FIRMWARE_ERROR:
            return "PW_ERROR_FIRMWARE_ERROR";
    }
    return nullptr;
}

int POAGetPWAPIVer() { return state().api_version; }

const char* POAGetPWSDKVer() { return state().sdk_version; }
