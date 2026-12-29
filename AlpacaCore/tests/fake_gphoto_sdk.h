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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/gphoto/gphoto_sdk_wrapper.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <vector>

namespace alpacacore::test {

/**
 * Drop this process's entries from the driver's on-disk sensor-geometry cache
 * (gphoto_camera_driver.cpp's kSensorCacheRelativePath, CWD-relative).
 *
 * Every fake-SDK connect that reaches the priming capture writes this file.
 * Left in place it makes the *next* run of these tests take the cache-hit
 * branch of set_connected(), which publishes Connected without ever calling
 * prime_sensor_geometry_and_cache -- so the priming/decode coverage these
 * tests exist for would evaporate silently on run 2 in a persistent build
 * directory. Call this first in any gphoto test case that connects.
 *
 * The file is real driver state (one TSV line per model), so deleting it
 * wholesale from a test binary run in a deployment working directory would
 * silently discard that rig's primed geometry for every model (review of
 * #546). Every fake model this suite connects carries the unique_test_model()
 * "[pid N]" suffix, so only lines keyed by THIS process's suffix are removed;
 * everything else in the file, including sibling test processes' entries, is
 * rewritten as read.
 */
inline void reset_gphoto_sensor_cache() {
    const std::filesystem::path path("config/gphoto_sensor_cache.tsv");
    std::error_code ec;
    if (!std::filesystem::exists(path, ec)) {
        return;
    }
    const std::string suffix = " [pid " + std::to_string(::getpid()) + "]";
    std::vector<std::string> kept;
    {
        std::ifstream in(path);
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream iss(line);
            std::string model;
            std::getline(iss, model, '\t');
            const bool mine = model.size() >= suffix.size() &&
                              model.compare(model.size() - suffix.size(), suffix.size(), suffix) == 0;
            if (!mine) {
                kept.push_back(line);
            }
        }
    }
    std::ofstream out(path, std::ios::trunc);
    for (const auto& line : kept) {
        out << line << '\n';
    }
}

/**
 * Suffix a fake camera model so it is unique to this process.
 *
 * The sensor cache is keyed by model string and lives in one CWD-relative
 * file, but catch_discover_tests() gives every TEST_CASE its own process and
 * run_all_tests.sh drives ctest with -j. Without this, a sibling test case
 * priming the same model concurrently could satisfy this one's cache lookup
 * between its reset_gphoto_sensor_cache() and its connect, silently skipping
 * the priming path it means to exercise. (AlpacaHTTP solves the same
 * CWD-sharing problem with per-test WORKING_DIRECTORY; the Catch2 tests here
 * are all one binary, so key separation is the equivalent.)
 * The serial makes each call unique too: a sibling's read-modify-write of the
 * file can restore a line this process's reset removed (issue #2448), and that
 * line must not match a later connect's model.
 */
inline std::string unique_test_model(const std::string& base) {
    static std::atomic<int> serial{0};
    return base + " #" + std::to_string(++serial) + " [pid " + std::to_string(::getpid()) + "]";
}

/**
 * Scripted fake for GPhotoSDK (issue #489 fault-injection seam).
 *
 * KNOWN PARITY GAPS (docs/decisions/0015-sdk-seams.md rule 4, "The fake is the harsher of the
 * two"; keep this list exhaustive and prefer closing a gap to documenting it):
 *  - `capture_result` defaults to an EMPTY `data` vector, where a real
 *    capture returns 20+ MB of RAW. Harmless only because FakeRawDecoder
 *    ignores the bytes; a test that exercises a real decoder path must fill
 *    `data` itself.
 *  - `has_widget` is inferred from map presence (choices / toggle_value /
 *    text_value), not from a widget tree, so a widget that exists with an
 *    EMPTY choice list cannot be modelled: it reads as absent.
 *  - `close_camera` and `get_gphoto_version` are the methods `throw_from`
 *    cannot target. Deliberate: `close_camera` mirrors the real
 *    close_session_locked, which raises no libgphoto2 error. Only the real
 *    close's std::lock_guard can throw (std::system_error); the one-shot
 *    `close_throws` knob models that, for the driver's two catches that guard
 *    a close (the destructor's set_connected(false), mark_device_gone_locked). `get_gphoto_version` mirrors the real
 *    gp_library_version() read, which takes no lock and cannot fail; it skips
 *    the call log, `throw_from`, `fail_from` and `before_call` so that
 *    LockedGPhotoSDK can forward it under its own mutex (open-astro#2148). A
 *    test that needs a failing version read would add a dedicated knob guarded
 *    by its own lock, not restore the call log here.
 *  - `set_choice_value` / `set_toggle_value` on an UNMODELLED widget insert a
 *    new map entry and succeed, where GPhotoSDKWrapper throws
 *    PropertyNotImplemented. Unreachable today (every production write is
 *    gated by has_widget or has_bulb_; the longexpnr write at connect is gated
 *    by has_widget), but lenient in the direction a fake must not be; a test
 *    that scripts an absent widget must not rely on the write failing. Script a
 *    failing write with `refuse_choice_writes` instead.
 *  - The mirror lock-up widgets (`mirrorlock`, `mirrorlockstatus`) are modelled
 *    as text widgets holding "0"/"1" (`mirrorlockstatus` also "2" after the
 *    first press). The real `mirrorlock` is a RANGE or TEXT widget
 *    (`_get_INT`); the wrapper's type-aware read turns it into the same
 *    string, so the fake skips that layer. The fake does not move `mirrorlockstatus` when the
 *    driver presses the shutter, and it does not model a camera that stalls
 *    in gp_camera_capture with mirror lock-up on (the real body times out
 *    after 60 s); a case asserts that capture_and_download is never called.
 *  - `drain_events` sleeps out its WHOLE budget where the real wrapper
 *    returns as each event lands and polls again; the fake is the slower of
 *    the two, so the hold loop's timing is exercised at its harshest.
 *  - With `skip_sleeps` set, `drain_events` returns at once and a "not ready"
 *    poll does not sleep either: a case then spends no real time in the bulb
 *    loops and moves a FakeTaskClock from `before_call` instead. Real time no
 *    longer bounds the loop, so such a case caps the calls and fails through
 *    the cap.
 *  - `poll_bulb_file_and_download` answers instantly, where the real wrapper
 *    blocks up to its timeout for the file-added event. A "not ready" poll
 *    (`bulb_file_polls_before_ready`) sleeps at most 10 ms of the timeout so
 *    a multi-poll case stays fast; a test must not read the wall-clock of
 *    that wait as the real one.
 *
 * Callers push one or more FakeCamera entries into `cameras` before
 * connecting (index == the Alpaca "cameraIndex"). Each fake camera carries
 * its own widget state (choices/current value, toggles, text) so tests can
 * script the widget-probing fallback behavior read_widget_config
 * relies on (e.g. "shutterspeed2" absent but "shutterspeed" present).
 *
 * Failure injection: add a method name to `throw_from` and every call to
 * that method throws AlpacaException regardless of arguments (not
 * `close_camera` or `get_gphoto_version`; see KNOWN PARITY GAPS).
 */
class FakeGPhotoSDK : public vendor::gphoto::GPhotoSDK {
public:
    struct FakeCamera {
        std::string model;
        std::string port;
        // widget name -> ordered choice list
        std::unordered_map<std::string, std::vector<std::string>> choices;
        // widget name -> current choice value
        std::unordered_map<std::string, std::string> choice_value;
        // widget name -> toggle state
        std::unordered_map<std::string, bool> toggle_value;
        // widget name -> text value
        std::unordered_map<std::string, std::string> text_value;
    };

    std::vector<FakeCamera> cameras;
    std::set<std::string> throw_from;
    // Makes every later call of `name` throw, until clear_fail_from(). Unlike throw_from it is locked, so a case may
    // set and clear it while the driver runs (contract sweep tier 3).
    void fail_from(const std::string& name) {
        std::lock_guard<std::mutex> lock(fail_from_mutex_);
        failing_name_ = name;
    }
    void clear_fail_from() {
        std::lock_guard<std::mutex> lock(fail_from_mutex_);
        failing_name_.clear();
    }
    // Persistent, not a one-shot: runs before every call except get_gphoto_version() until it is cleared (after the
    // call is counted, before throw_from), so a case can make one named call block or move a FakeTaskClock. Null in
    // every ordinary test; the contract sweep sets it on the connect call to hold a connect open, and the
    // [taskclock] cases set it to drive the exposure and bulb loops.
    // Ownership (as fake_qhy_sdk.h): set before the driver exists, never changed while a connect is in flight.
    std::function<void(const std::string&)> before_call;
    // One-shot: the next close_camera throws std::system_error before it closes, as the real close's
    // std::lock_guard can. Atomic because the exposure body closes a camera that left the bus on its own thread.
    std::atomic<bool> close_throws{false};
    // The widget name of the has_widget / get_choices / set_choice_value call now running, set before before_call
    // fires, so a hook can key a fault on the widget instead of counting calls (a call count shifts when a priming
    // capture or another connect step adds calls). Other calls leave it unchanged, so a hook checks the call name
    // first.
    std::string current_widget;
    // When true, drain_events() and poll_bulb_file_and_download() return at once instead of sleeping their
    // budget, so a case drives the driver's bulb loops with a FakeTaskClock from before_call and spends no real time.
    bool skip_sleeps{false};
    std::vector<std::string> call_log;

    int open_count{0};
    int close_count{0};
    std::string gphoto_version{"2.5.34"};

    // Canned result returned by capture_and_download / poll_bulb_file_and_download.
    vendor::gphoto::GPhotoCaptureResult capture_result;

    // Records every set_toggle_value(handle, "bulb", on) call, in order, so
    // bulb-sequence tests can assert true-then-false-then-download ordering.
    std::vector<bool> bulb_toggle_history;

    // Records every set_choice_value(handle, "eosremoterelease", value) call, in order (the Canon press/release
    // bulb path), so tests can assert press-then-release ordering.
    std::vector<std::string> remote_release_history;

    // Every successful set_choice_value, per widget and in order (eosremoterelease, longexpnr, ...), so a case can
    // assert a widget was written once, or not at all. A refused write is not recorded.
    std::unordered_map<std::string, std::vector<std::string>> choice_write_history;

    // Widgets whose set_choice_value throws "I/O in progress", as a Canon body in mode dial B does for
    // the shutter-speed widget (it owns the shutter and refuses the write).
    std::vector<std::string> refuse_choice_writes;

    // drain_events() bookkeeping: how many hold slices the driver pumped and
    // their summed budget, so a test can pin that the bulb hold is spent
    // polling the camera's events rather than sleeping (issue #569).
    int drain_events_calls{0};
    std::chrono::milliseconds drained_budget{0};

    // poll_bulb_file_and_download() bookkeeping. `bulb_file_polls_before_ready`
    // is how many polls answer "no file yet" (std::nullopt) before
    // capture_result is delivered; 0 delivers on the first poll. Every poll
    // is counted and its timeout recorded.
    int bulb_file_polls_before_ready{0};
    int bulb_file_polls{0};
    std::vector<std::chrono::milliseconds> bulb_file_poll_timeouts;

    std::vector<vendor::gphoto::GPhotoCameraInfo> enumerate_cameras() override {
        log_and_maybe_throw("enumerate_cameras");
        std::vector<vendor::gphoto::GPhotoCameraInfo> out;
        for (const auto& cam : cameras) {
            out.push_back({cam.model, cam.port});
        }
        return out;
    }

    // Empty when the port has no sysfs record. The worker gets a copy at connect and never touches the SDK log.
    std::function<bool()> usb_loss_check;
    std::string usb_port;
    std::function<bool()> make_usb_loss_check(const std::string& port) override {
        log_and_maybe_throw("make_usb_loss_check");
        usb_port = port;
        return usb_loss_check;
    }

    int open_camera(const std::string& model, const std::string& port) override {
        log_and_maybe_throw("open_camera");
        for (std::size_t i = 0; i < cameras.size(); ++i) {
            if (cameras[i].model == model && cameras[i].port == port) {
                int handle = static_cast<int>(i);
                ++open_count;
                open_balance_[handle] = true;
                return handle;
            }
        }
        throw AlpacaException("FakeGPhotoSDK: no matching camera for " + model + "/" + port, AlpacaError::NotConnected);
    }

    void close_camera(int handle) override {
        // Safe on an unknown handle, and throws only when close_throws is set. before_call may hold it, never throw
        // from it.
        call_log.push_back("close_camera");
        if (before_call) before_call("close_camera");
        if (close_throws.exchange(false)) {
            throw std::system_error(std::make_error_code(std::errc::resource_deadlock_would_occur),
                                    "FakeGPhotoSDK: injected close failure");
        }
        auto it = open_balance_.find(handle);
        if (it != open_balance_.end() && it->second) {
            it->second = false;
            ++close_count;
        }
    }

    // Like the real wrapper's gp_library_version() read: no call log and no before_call hook, so LockedGPhotoSDK can
    // forward it under its own mutex while another call holds the shared one (open-astro#2148).
    std::string get_gphoto_version() override { return gphoto_version; }

    std::string get_camera_summary(int handle) override {
        log_and_maybe_throw("get_camera_summary");
        return "Fake camera summary for " + camera_for(handle).model;
    }

    bool has_widget(int handle, const std::string& name) override {
        current_widget = name;
        log_and_maybe_throw("has_widget");
        const auto& cam = camera_for(handle);
        return cam.choices.count(name) != 0 || cam.toggle_value.count(name) != 0 || cam.text_value.count(name) != 0;
    }

    std::vector<std::string> get_choices(int handle, const std::string& name) override {
        current_widget = name;
        log_and_maybe_throw("get_choices");
        const auto& cam = camera_for(handle);
        auto it = cam.choices.find(name);
        return it != cam.choices.end() ? it->second : std::vector<std::string>{};
    }

    std::string get_choice_value(int handle, const std::string& name) override {
        log_and_maybe_throw("get_choice_value");
        auto& cam = camera_for(handle);
        auto it = cam.choice_value.find(name);
        if (it == cam.choice_value.end()) {
            throw AlpacaException("Widget not present: " + name, AlpacaError::PropertyNotImplemented);
        }
        return it->second;
    }

    void set_choice_value(int handle, const std::string& name, const std::string& value) override {
        current_widget = name;
        log_and_maybe_throw("set_choice_value");
        auto& cam = camera_for(handle);
        for (const auto& refused : refuse_choice_writes) {
            if (refused == name) {
                throw AlpacaException("Failed to set " + name + " = " + value + ": I/O in progress",
                                      AlpacaError::DriverException);
            }
        }
        cam.choice_value[name] = value;
        choice_write_history[name].push_back(value);
        if (name == "eosremoterelease") {
            remote_release_history.push_back(value);
        }
    }

    bool get_toggle_value(int handle, const std::string& name) override {
        log_and_maybe_throw("get_toggle_value");
        auto& cam = camera_for(handle);
        auto it = cam.toggle_value.find(name);
        if (it == cam.toggle_value.end()) {
            throw AlpacaException("Widget not present: " + name, AlpacaError::PropertyNotImplemented);
        }
        return it->second;
    }

    void set_toggle_value(int handle, const std::string& name, bool on) override {
        log_and_maybe_throw("set_toggle_value");
        auto& cam = camera_for(handle);
        cam.toggle_value[name] = on;
        if (name == "bulb") {
            bulb_toggle_history.push_back(on);
        }
    }

    std::string get_text_value(int handle, const std::string& name) override {
        log_and_maybe_throw("get_text_value");
        auto& cam = camera_for(handle);
        auto it = cam.text_value.find(name);
        if (it == cam.text_value.end()) {
            throw AlpacaException("Widget not present: " + name, AlpacaError::PropertyNotImplemented);
        }
        return it->second;
    }

    vendor::gphoto::GPhotoCaptureResult capture_and_download(int handle) override {
        log_and_maybe_throw("capture_and_download");
        camera_for(handle);  // validates handle
        return capture_result;
    }

    void drain_events(int handle, std::chrono::milliseconds budget) override {
        log_and_maybe_throw("drain_events");
        camera_for(handle);
        ++drain_events_calls;
        drained_budget += budget;
        if (!skip_sleeps) std::this_thread::sleep_for(budget);
    }

    std::optional<vendor::gphoto::GPhotoCaptureResult> poll_bulb_file_and_download(
        int handle, std::chrono::milliseconds timeout) override {
        log_and_maybe_throw("poll_bulb_file_and_download");
        camera_for(handle);
        ++bulb_file_polls;
        bulb_file_poll_timeouts.push_back(timeout);
        if (bulb_file_polls_before_ready > 0) {
            --bulb_file_polls_before_ready;
            if (!skip_sleeps) std::this_thread::sleep_for(std::min(timeout, std::chrono::milliseconds(10)));
            return std::nullopt;
        }
        return capture_result;
    }

private:
    std::unordered_map<int, bool> open_balance_;

    FakeCamera& camera_for(int handle) {
        call_log.push_back("camera_for");
        if (handle < 0 || static_cast<std::size_t>(handle) >= cameras.size()) {
            throw AlpacaException("FakeGPhotoSDK: unknown handle", AlpacaError::NotConnected);
        }
        return cameras[static_cast<std::size_t>(handle)];
    }

    void log_and_maybe_throw(const std::string& name) {
        call_log.push_back(name);
        if (before_call) before_call(name);
        bool failing = false;
        {
            std::lock_guard<std::mutex> lock(fail_from_mutex_);
            failing = failing_name_ == name;
        }
        if (failing || throw_from.count(name) != 0) {
            throw AlpacaException("FakeGPhotoSDK: injected failure in " + name, AlpacaError::DriverException);
        }
    }

    std::mutex fail_from_mutex_;
    std::string failing_name_;
};

}  // namespace alpacacore::test
