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

// A fake of the ZWO C API (ASICamera2.h, EAF_focuser.h, EFW_filter.h, CAA_API.h) for the four SDK wrappers
// (issue #2878). fake_zwo_c_api.cpp defines every C function the wrappers call, with the header's own signature,
// and links into alpacacore_zwo_c_api_tests in place of the vendor .a files; this header is the cases' control
// surface. It sits below the ZWOSDK / ZWOEAFSDK / ZWOEFWSDK / ZWOCAASDK seams: the driver cases keep the seam fakes
// (fake_zwo_sdk.h and its siblings), and this one tests the wrappers alone.
//
// Each library keeps its units in slot order, in the SDK's own structs, plus the values the calls read and write.
// The fake answers the SDK's error codes and takes the harsher side where the header leaves room (decision 0015
// rule 4): a per-device call on a unit that is not open answers CLOSED, an unknown id INVALID_ID, a pulled camera
// ASI_ERROR_GENERAL_ERROR (what the ASI SDK answered on the rig, #1667) and a pulled accessory *_ERROR_REMOVED.
// script() makes the next calls of one function return the given codes without doing the work. Every entry point
// appends to its library's call ledger.
//
// Single-threaded: the cases call the wrappers from the test thread, so the state takes no lock, and no fake
// function blocks (decision 0015 rule 5). The wrappers are process-wide singletons whose open tables outlive a case,
// so a case closes every link it opens; reset() fails when a unit is still open.
//
// KNOWN PARITY GAPS (the real SDK, not modelled here):
// - No timing: an exposure, a focuser move, a wheel move and a rotator move finish only when a case says so.
// - No video capture, GPS, trigger, BLE, alias or battery calls: the wrappers make none, so none is defined.
// - The open count limit (*_ERROR_GENERAL_ERROR "number of opened ... reaches the maximum") is not modelled.

#pragma once

#include <ASICamera2.h>
#include <CAA_API.h>
#include <EAF_focuser.h>
#include <EFW_filter.h>

#include <cstddef>
#include <cstring>
#include <deque>
#include <functional>
#include <initializer_list>
#include <map>
#include <string>
#include <vector>

namespace alpacacore::test::fake_zwo_c {

/// A scripted entry that answers normally: script(fn, {kPass, CODE}) fails the second call only.
constexpr int kPass = -0x7fffffff;

/// One call a wrapper made: the C function and the id it named (the slot for a by-index call, -1 for none).
struct Call {
    std::string fn;
    int id;
};

/// What the four libraries share: the call ledger, the scripted codes and the SDK version string.
struct Library {
    std::vector<Call> calls;
    std::map<std::string, std::deque<int>> scripted;
    const char* sdk_version = "1, 0, 0";  // nullptr: the SDK returns no version string

    /// The next calls of @p fn return these codes, one each, without doing the work (a count for *GetNum).
    void script(const std::string& fn, std::initializer_list<int> codes) {
        auto& queue = scripted[fn];
        queue.insert(queue.end(), codes);
    }
    [[nodiscard]] std::size_t count(const std::string& fn) const {
        std::size_t n = 0;
        for (const auto& call : calls) n += call.fn == fn ? 1 : 0;
        return n;
    }
    /// The functions called on @p id, in order.
    [[nodiscard]] std::vector<std::string> calls_of(int id) const {
        std::vector<std::string> out;
        for (const auto& call : calls) {
            if (call.id == id) out.push_back(call.fn);
        }
        return out;
    }
};

/// Writes @p value into an SDK enum field as the C library would, even a value the C++ enum does not name
/// (memcpy, so no enum value is formed).
template <class Enum>
void put_raw(Enum& field, int value) {
    static_assert(sizeof(Enum) == sizeof(int));
    std::memcpy(&field, &value, sizeof(int));
}

/// Copies @p text into a fixed SDK char array, NUL-terminated when it fits and unterminated when it fills the array.
template <std::size_t N>
void put_text(char (&field)[N], const std::string& text) {
    std::memset(field, 0, N);
    std::memcpy(field, text.data(), text.size() < N ? text.size() : N);
}

struct AsiCamera {
    ASI_CAMERA_INFO info{};  // CameraID, Name, MaxWidth/MaxHeight, SupportedBins, SupportedVideoFormat, ...
    ASI_SN serial{};
    bool has_serial = true;  // false: ASIGetSerialNumber answers ASI_ERROR_GENERAL_ERROR
    bool listed = true;      // false: pulled, no longer enumerated; per-device calls answer ASI_ERROR_GENERAL_ERROR
    bool open = false;
    bool initialised = false;
    std::vector<ASI_CONTROL_CAPS> controls;
    std::map<int, long> values;  // by ASI_CONTROL_TYPE; unset reads the caps' DefaultValue
    std::map<int, bool> autos;
    int width = 0;
    int height = 0;
    int bin = 1;
    int image_type = ASI_IMG_RAW8;
    int start_x = 0;
    int start_y = 0;
    int exposure_status = ASI_EXP_IDLE;  // raw, so a case can give a status the header does not name
    bool last_dark = false;
    std::vector<unsigned char> frame;                // what ASIGetDataAfterExp copies once the status is SUCCESS
    std::vector<std::pair<int, bool>> guide_pulses;  // direction, on
};

struct AsiState : Library {
    std::vector<AsiCamera> cameras;
    /// Runs inside the next ASIStopExposure, once, before it touches a camera: another thread's call goes here.
    std::function<void()> inside_stop;
};

/// One EAF, EFW or CAA unit: the fields all three share.
template <class Info, class Sn>
struct AccessoryUnit {
    Info info{};  // ID, Name and the per-kind count (MaxStep or slotNum)
    Sn serial{};
    bool has_serial = true;  // false: *GetSerialNumber answers *_ERROR_NOT_SUPPORTED
    bool listed = true;      // false: pulled; the enumeration skips it and every call answers *_ERROR_REMOVED
    bool open = false;
    bool moving = false;
    bool hand_control = false;
    unsigned char firmware[3] = {1, 2, 3};
};

struct EafUnit : AccessoryUnit<EAF_INFO, EAF_SN> {
    EAF_TYPE type{};
    int position = 0;
    int max_step = 10000;
    int step_range = 60000;
    float temperature = 21.5F;
};

struct EfwUnit : AccessoryUnit<EFW_INFO, EFW_SN> {
    int position = 0;  // EFWGetPosition answers -1 while moving
    bool unidirectional = false;
    int hardware_error = 0;
};

struct CaaUnit : AccessoryUnit<CAA_INFO, CAA_SN> {
    CAA_TYPE type{};
    float degree = 0.0F;
    float max_degree = 360.0F;
    float temperature = 18.0F;  // a hand-controlled move answers CAA_ERROR_GENERAL_ERROR (the header's -273 case)
    bool reverse = false;
};

template <class Unit>
struct AccessoryState : Library {
    std::vector<Unit> units;
};

using EafState = AccessoryState<EafUnit>;
using EfwState = AccessoryState<EfwUnit>;
using CaaState = AccessoryState<CaaUnit>;

AsiState& asi();
EafState& eaf();
EfwState& efw();
CaaState& caa();

/// Clears all four libraries; throws std::logic_error when a unit is still open (a case leaked a link).
void reset();

}  // namespace alpacacore::test::fake_zwo_c
