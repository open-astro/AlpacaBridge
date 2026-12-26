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

// A fake of the QHY C API (qhyccd.h) for the QHY SDK wrapper (issue #2899), in the shape of the ZWO one (#2878).
// fake_qhy_c_api.cpp defines every C function qhy_sdk_wrapper.cpp calls, with the header's own signature, and links
// into alpacacore_qhy_c_api_tests in place of libqhyccd; this header is the cases' control surface. It sits below the
// QHYSDK seam: the driver cases keep FakeQHYSDK (fake_qhy_sdk.h), and this one tests the wrapper alone.
//
// The cameras are kept in scan order; a handle is the address of its camera's entry (a deque, so it never moves).
// The fake answers the SDK's codes and takes the harsher side where the header leaves room (decision 0015 rule 4):
// a call before InitQHYCCDResource, on an unknown handle, on a camera not open, or on a pulled camera answers
// QHYCCD_ERROR (what SDK 26.07.28.10 answered after a bare USB pull on the rig, #1985; QHYCCD_ERROR_DEVICELOSE is
// scripted); the chip, image and exposure calls also need InitQHYCCD, and a second OpenQHYCCD of an open camera
// fails. script() makes the next calls of one function return the given codes without doing the work. Every entry
// point appends to the call ledger.
//
// Single-threaded: the cases call the wrapper from the test thread, so the state takes no lock, and no fake function
// blocks (decision 0015 rule 5). There are two exceptions. In the unplug cases (#3878) a `during` hook runs unplug() on
// another thread while a fake call is in progress, and waits on progress() before the call goes on, which orders the
// two. In the two-camera cases (#3922) the hook calls the wrapper from another thread and waits for that call for a
// limited time: the call returns in that time, or the wrapper's own lock holds it until the first call is done. The
// wrapper is a process-wide singleton whose handle table outlives a case, so a case closes every camera it opens;
// reset() fails when one is still open. The SDK resource is process-wide too: the wrapper brings it up once per
// process, so reset() leaves the resource state and its ledger alone.
//
// KNOWN PARITY GAPS (the real SDK, not modelled here):
// - No timing: an exposure is ready, a guide pulse and a PID step return, and a wheel arrives only when a case says so.
// - Text outputs (id, model, read mode name, CFW status) are written as C strings, as the SDK does; the caller's
//   buffer size is not known to the SDK or to the fake.
// - No streaming, GPS, overscan, humidity, pressure or firmware calls: the wrapper makes none, so none is defined.

#pragma once

#define __CPP_MODE__ 1  // NOLINT(bugprone-reserved-identifier): the SDK's own switch, as the wrapper sets it
#include <alpacacore/vendor/qhy/detail/qhy_unplug_gate.h>
#include <qhyccd.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <initializer_list>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::test::fake_qhy_c {

/// A scripted entry that answers normally: script(fn, {kPass, CODE}) fails the second call only.
constexpr std::uint32_t kPass = 0x7ffffffeU;

/// One call the wrapper made: the C function and the camera id it named ("" for none or an unknown handle).
struct Call {
    std::string fn;
    std::string id;
};

struct Range {
    double min = 0.0;
    double max = 0.0;
    double step = 0.0;
};

struct Camera {
    std::string id;
    std::string model;
    bool has_model = true;  // false: GetQHYCCDModel answers QHYCCD_ERROR
    bool listed = true;     // false: pulled; the scan skips it and every per-device call answers QHYCCD_ERROR
    bool open = false;
    bool initialised = false;
    std::uint32_t type = DEVICETYPE_QHYMINICAM8M;  // GetQHYCCDType
    int stream_mode = -1;

    // GetQHYCCDChipInfo
    double chip_w = 23.5;
    double chip_h = 15.7;
    std::uint32_t image_w = 64;
    std::uint32_t image_h = 32;
    double pixel_w = 3.76;
    double pixel_h = 3.75;
    std::uint32_t bpp = 16;

    std::map<int, std::uint32_t> available;  // IsQHYCCDControlAvailable by CONTROL_ID; absent answers QHYCCD_ERROR
    std::map<int, double> params;            // GetQHYCCDParam; absent answers QHYCCD_ERROR (~4.29e9)
    std::map<int, Range> ranges;             // GetQHYCCDParamMinMaxStep; absent answers QHYCCD_ERROR
    std::vector<std::pair<int, double>> param_writes;

    std::uint32_t roi[4] = {0, 0, 0, 0};  // x, y, width, height as SetQHYCCDResolution got them
    std::uint32_t bin_x = 1;
    std::uint32_t bin_y = 1;
    std::uint32_t bits = 16;

    std::vector<std::string> read_modes = {"Standard"};
    std::uint32_t read_mode = 0;

    bool exposing = false;  // armed by ExpQHYCCDSingleFrame, ended by the download or a cancel
    std::uint32_t remaining = 0;
    std::uint32_t mem_length = 64 * 32 * 2;  // what GetQHYCCDMemLength answers; the frame never exceeds it
    std::vector<std::uint8_t> frame;         // what GetQHYCCDSingleFrame copies
    std::uint32_t frame_w = 0;
    std::uint32_t frame_h = 0;
    std::uint32_t frame_bpp = 0;
    std::uint32_t frame_channels = 0;
    int cancels = 0;
    std::uint32_t single_frame_timeout_ms = 60'000;  // the SDK's default

    std::vector<std::pair<std::uint32_t, std::uint16_t>> guides;  // direction, duration
    std::vector<double> temp_targets;
    std::string cfw_status = "0";  // what GetQHYCCDCFWStatus writes
    std::vector<std::string> cfw_orders;
};

/// The SDK resource the wrapper brings up once per process. reset() does not touch it.
struct Resource {
    bool up = false;
    bool released_with_open_camera = false;
    std::vector<std::string> calls;  // EnableQHYCCDMessage(false), ..., InitQHYCCDResource, GetQHYCCDSDKVersion
    std::uint32_t version[4] = {26, 7, 28, 10};
};

struct State {
    std::vector<Call> calls;
    std::map<std::string, std::deque<std::uint32_t>> scripted;
    std::deque<Camera> cameras;
    bool close_throws = false;                          // CloseQHYCCD closes the camera, then throws (libqhyccd is C++)
    std::function<void(const std::string& fn)> during;  // runs inside every camera and scan call, on its thread

    /// The next calls of @p fn return these codes, one each, without doing the work (a count for ScanQHYCCD).
    void script(const std::string& fn, std::initializer_list<std::uint32_t> codes) {
        auto& queue = scripted[fn];
        queue.insert(queue.end(), codes);
    }
    [[nodiscard]] std::size_t count(const std::string& fn) const {
        std::size_t n = 0;
        for (const auto& call : calls) n += call.fn == fn ? 1 : 0;
        return n;
    }
    /// The functions called on camera @p id, in order.
    [[nodiscard]] std::vector<std::string> calls_of(const std::string& id) const {
        std::vector<std::string> out;
        for (const auto& call : calls) {
            if (call.id == id) out.push_back(call.fn);
        }
        return out;
    }
};

/// The SDK's hotplug side: libusb's callbacks on the SDK's hotplug context, and the SDK's own unplug code (its
/// hotplug_callback_detach, read from the disassembly of 26.07.28.10).
struct Hotplug {
    struct Callback {
        int id = 0;
        libusb_hotplug_callback_fn fn = nullptr;
        int vendor = 0;  // LIBUSB_HOTPLUG_MATCH_ANY for every vendor
    };
    std::vector<Callback> callbacks;  // newest first, the order libusb runs them in
    int last_id = 0;
    bool refuse_registration = false;
    bool reports_out = true;                // false: the SDK's code never reaches its unplug event
    bool torn_down_during_a_call = false;   // the crash of #3878: the camera object deleted under a call
    void (*out_event)(char* id) = nullptr;  // RegisterPnpEventOut
    std::function<void()> before_out;       // runs on the hotplug thread, before the SDK reports the camera out
};

/// What another thread of a case may wait on (every other field here is unlocked). Counts since the process started.
struct Progress {
    std::atomic<int> unplugs{0};  // unplug() calls begun
    std::atomic<int> cancels{0};  // CancelQHYCCDExposingAndReadout calls ended
};

State& qhy();
Resource& resource();
Hotplug& hotplug();
Progress& progress();

/// The libusb calls over hotplug(). A camera's device number is its place in the scan order, on bus 1.
/// Registering on another context than the SDK's hotplug one fails: libusb would accept it and never call back in time.
vendor::qhy::detail::LibusbCalls fake_libusb();

/// The camera at @p index leaves USB: libusb's callbacks run, newest first, then the SDK closes and deletes the camera
/// and reports it out. Call it from another thread to model the SDK's hotplug thread.
void unplug(std::size_t index);

/// Clears the cameras, the ledger, the scripts and the hotplug side; throws std::logic_error when a camera is still
/// open (a case leaked a link).
void reset();

}  // namespace alpacacore::test::fake_qhy_c
