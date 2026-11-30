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

// A fake of the SVBONY C API (SVBCameraSDK.h) for the SDK wrapper (issue #2900, the shape of #2878).
// fake_svbony_c_api.cpp defines every C function the wrapper calls, with the header's own signature, and links into
// alpacacore_svbony_c_api_tests in place of libSVBCameraSDK.a; this header is the cases' control surface. It sits
// below the SVBSDK seam: the driver cases keep FakeSVBSDK (fake_svbony_sdk.h), and this one tests the wrapper alone.
//
// The cameras sit in slot order, in the SDK's own structs, plus the values the calls read and write. The fake answers
// the SDK's error codes and takes the harsher side where the header leaves room (decision 0015 rule 4): a per-device
// call on an unknown id answers INVALID_ID, on a camera that is not open CAMERA_CLOSED, and on a pulled camera
// SVB_ERROR_GENERAL_ERROR (the ZWO rig answer, #1667; no SVBONY pull is recorded). SVBGetCameraPropertyEx and
// SVBGetSensorPixelSize need an open camera, as the wrapper's comments say some models do. script() makes the next
// calls of one function return the given codes without doing the work. Every entry point appends to the call ledger.
//
// Single-threaded: the cases call the wrapper from the test thread, so the state takes no lock, and no fake function
// blocks (decision 0015 rule 5). The wrapper is a process-wide singleton whose open table outlives a case, so a case
// closes every camera it opens; reset() fails when a camera is still open.
//
// KNOWN PARITY GAPS (the real SDK, not modelled here):
// - No timing: SVBGetVideoData answers a queued frame or SVB_ERROR_TIMEOUT at once, whatever iWaitms says, and
//   SVBPulseGuide returns at once instead of after the pulse.
// - SVBSetControlValue answers SVB_ERROR_GENERAL_ERROR for a value out of range or a read-only control; the header
//   also says it clamps, so the fake takes the error (the harsher reading).
// - No trigger, white balance, dropped-frame, upgrade or Ex ROI calls: the wrapper makes none, so none is defined.

#pragma once

#include <SVBCameraSDK.h>

#include <cstddef>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <map>
#include <string>
#include <vector>

namespace alpacacore::test::fake_svbony_c {

/// A scripted entry that answers normally: script(fn, {kPass, CODE}) fails the second call only.
constexpr int kPass = -0x7fffffff;

/// One call the wrapper made: the C function and the id it named (the slot for a by-index call, -1 for none).
struct Call {
    std::string fn;
    int id;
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

struct SvbCamera {
    SVB_CAMERA_INFO info{};          // FriendlyName, CameraSN, CameraID
    SVB_CAMERA_PROPERTY property{};  // MaxWidth/MaxHeight, bayer, SupportedBins, SupportedVideoFormat, ...
    SVB_CAMERA_PROPERTY_EX property_ex{};
    SVB_SN serial{};
    bool has_serial = true;  // false: SVBGetSerialNumber answers SVB_ERROR_GENERAL_ERROR ("no Serial Number")
    bool listed = true;      // false: pulled, no longer enumerated; per-device calls answer SVB_ERROR_GENERAL_ERROR
    bool open = false;
    float pixel_size = 3.76F;
    std::string firmware = "1.2.3";  // written into the caller's 64-byte buffer, unterminated when it fills it
    std::vector<SVB_CONTROL_CAPS> controls;
    std::map<int, long> values;  // by SVB_CONTROL_TYPE; unset reads the caps' DefaultValue
    std::map<int, bool> autos;
    int start_x = 0;
    int start_y = 0;
    int width = 0;
    int height = 0;
    int bin = 1;
    int image_type = SVB_IMG_RAW8;  // raw, so a case can give a type the header does not name
    int mode = SVB_MODE_NORMAL;
    bool capturing = false;
    bool auto_save = true;
    std::deque<std::vector<unsigned char>> frames;  // what SVBGetVideoData hands out, one per call, while capturing
    std::vector<int> waits;                         // the iWaitms of each SVBGetVideoData call
    std::vector<std::pair<int, int>> guide_pulses;  // direction, duration ms
};

struct SvbState {
    std::vector<SvbCamera> cameras;
    std::vector<Call> calls;
    std::map<std::string, std::deque<int>> scripted;
    const char* sdk_version = "1, 13, 0503";  // nullptr: the SDK returns no version string

    /// The next calls of @p fn return these codes, one each, without doing the work (a count for
    /// SVBGetNumOfConnectedCameras).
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

SvbState& svb();

/// Clears the library; throws std::logic_error when a camera is still open (a case leaked an open).
void reset();

}  // namespace alpacacore::test::fake_svbony_c
