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
#include <alpacacore/vendor/touptek/shared_open_refs.h>
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::test {

/**
 * Scripted fake for the ToupTekSDK seam (issue #104).
 *
 * Capabilities:
 * - Fault injection: add a method name to `throw_from` and that call throws
 *   AlpacaException(DriverException) — e.g. throw_from.insert("put_trigger_mode")
 *   reproduces the PR #99 connect-path handle-leak scenario.
 * - Canned devices: fill `cameras` / `focusers` / `wheels`; enumerations return
 *   them verbatim, opens resolve ids against them.
 * - Ref-counted opens per the ToupTekSDK contract: same id twice returns the
 *   same handle; `physical_opens`/`physical_closes` count the real transitions
 *   and `underflow_closes` counts closes of handles that were not open (must
 *   stay 0 in a correct driver).
 * - Scripted wheel positions: `wheel_position_script` is consumed one read at
 *   a time (last value repeats), so homing/bounce sequences are testable.
 * - Moves that take time (`aaf_moving_reads`, `wheel_moving_reads`, both 0 =
 *   settle at once by default): the AAF and AFW report a move in progress for a
 *   number of reads after it starts. The ConformU factories set them (#2697).
 * - An AFW move the wheel drops (`wheel_dropped_moves`, #3420): the SDK takes it
 *   and the position reads -1 until a move to another slot, a home or an open
 *   (the wheel homes itself after an open). A second
 *   move to the same slot sends nothing and succeeds, as the SDK's S_FALSE does.
 * - An AFW still busy after its open (`wheel_busy_after_open` read on `wheel_clock`,
 *   #3420): a move sent within that time of the open is dropped the same way. The
 *   rig AFW-M dropped every move sent 0-1.5 s after the open and some sent at 3 s.
 *
 * KNOWN PARITY GAPS: a move lasts a count of reads, not a time, and the AAF
 * position does not sweep: it reads the start position until the move ends,
 * and a HALT stops the focuser there. The AFW home (reset_filter_wheel) settles
 * at once unless `wheel_position_script` scripts it.
 *
 * Not thread-hardened beyond a coarse recursive story: driver code already
 * serializes SDK access; tests drive one connect path at a time. Like the
 * wrapper, enumerate_cameras and open_camera_by_id share one lock, so an
 * enumeration waits for a held camera open.
 *
 * LIFETIME: drivers hold a plain ToupTekSDK& — the fake MUST outlive every
 * driver constructed on it. Declare the fake before the driver (locals
 * destroy in reverse order); never stash a driver beyond the fake's scope.
 */
class FakeToupTekSDK : public vendor::touptek::ToupTekSDK {
public:
    using ToupCameraInfo = vendor::touptek::ToupCameraInfo;
    using ToupFocuserInfo = vendor::touptek::ToupFocuserInfo;
    using ToupFilterWheelInfo = vendor::touptek::ToupFilterWheelInfo;
    using ToupExpRange = vendor::touptek::ToupExpRange;
    using ToupGainRange = vendor::touptek::ToupGainRange;
    using ToupROIFormat = vendor::touptek::ToupROIFormat;
    using ToupGuideDirection = vendor::touptek::ToupGuideDirection;

    // --- scripting knobs ---------------------------------------------------
    std::set<std::string> throw_from;
    // throw_from for a case that changes it while a driver may call the fake (a tier-3 fault mid-move): the same
    // injected failure, under the call-count lock.
    void fail_from(const std::string& fn) {
        std::lock_guard<std::mutex> lock(sync_->calls_mutex);
        sync_->failing.insert(fn);
    }
    void clear_fail(const std::string& fn) {
        std::lock_guard<std::mutex> lock(sync_->calls_mutex);
        sync_->failing.erase(fn);
    }
    // A pulled camera (issue #3254): every SDK call that takes a handle throws NotConnected, as the real wrapper does
    // for a removed device, until it is cleared. close_camera is not such a call (the wrapper's close never throws).
    void set_device_gone(bool gone) { sync_->gone = gone; }
    // A pulled device as the hardware answers it (issue #3635, rig probe 2026-12-13): the reads on the open handle
    // (AAF GETs, the wheel position, heater, fan, taillight) answer 0 with success, while writes and
    // check_device_answers() fail with the SDK's E_GEN_FAILURE, until it is cleared. Only the AAF was pulled on the
    // rig; the wheel, heater, fan and taillight reads carry the AAF's answer over as an assumption, the worst case
    // for the check (a plausible 0), not as rig evidence for those reads.
    void set_device_pulled(bool pulled) { sync_->pulled = pulled; }
    // A model that refuses Toupcam_get_FwVersion: check_device_answers() throws NotImplemented. Set before the
    // connect that should see it.
    bool refuses_device_check = false;
    // The SDK's own event thread calling back with @p event (TOUPCAM_EVENT_DISCONNECTED, say). A no-op when no
    // stream is running, as on hardware.
    void raise_event(unsigned event) {
        void (*callback)(unsigned, void*) = nullptr;
        void* ctx = nullptr;
        {
            std::lock_guard<std::mutex> lock(sync_->wait_mutex);
            callback = sync_->event_callback;
            ctx = sync_->event_ctx;
        }
        if (callback != nullptr) callback(event, ctx);
    }
    // Persistent, not a one-shot: runs before every call until it is cleared (after the call is counted, before
    // throw_from), so a case can make one named call block. Null in every ordinary test; the contract sweep
    // sets it on the connect call to hold a connect open.
    // Ownership (as fake_qhy_sdk.h): set before the driver exists, never changed while a connect is in flight.
    std::function<void(const std::string&)> before_call;
    // Runs once the event callback is registered, inside the driver's start_pull_mode() call: an event raised here
    // reaches a Connect that has not published its link yet. Same ownership as before_call.
    std::function<void()> after_start_pull_mode;
    // When true, a trigger's frame event is held (an exposure stays in flight)
    // until release_wait_image() or stop() raises it. Lets a test observe the
    // driver's mid-exposure behaviour. A stop raising the held frame is harsher
    // than hardware: it makes a frame race every abort and disconnect.
    void hold_wait_image(bool hold) {
        bool raise = false;
        {
            std::lock_guard<std::mutex> lock(sync_->wait_mutex);
            sync_->wait_hold = hold;
            if (!hold) {
                sync_->wait_cv.notify_all();
                raise = std::exchange(sync_->frame_pending, false);
            }
        }
        if (raise) raise_frame_event();
    }
    void release_wait_image() { hold_wait_image(false); }
    // Arm only after joining the previous acquisition. A stream-restart stop()
    // before the trigger must not release the next acquisition's hold.
    void hold_next_wait_image() {
        std::lock_guard<std::mutex> lock(sync_->wait_mutex);
        sync_->hold_next_wait = true;
        sync_->held_wait_entered = false;
    }
    bool wait_for_held_image(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(sync_->wait_mutex);
        return sync_->wait_cv.wait_for(lock, timeout, [this] { return sync_->held_wait_entered && sync_->wait_hold; });
    }
    bool deliver_frame = false;
    // The sensor temperature. Change it only while no driver thread reads it (the thermal poller parked on the clock).
    int temperature_deciC = 210;
    // True: a trigger's frame event follows the exposure time (put_exposure_us) in real time, from a timer
    // thread, instead of at once, as the SDK's does; a stop() or the destructor ends the wait with no event.
    // The ConformU factories set it: a frame that is ready at once leaves the camera no Exposing state for
    // ConformU to see. False (the default) keeps the at-once event every other test relies on. A hold
    // (hold_wait_image) still wins over it.
    bool real_time_exposure = false;
    // False: the camera never raises the frame event (a lost trigger), so only an
    // abort, a disconnect or the watchdog ends the body's frame wait.
    bool frame_events = true;
    // What is_guiding() answers: the SDK side of a pulse the driver started.
    bool guiding = false;
    // The direction of the last pulse_guide() call, unset before the first.
    std::optional<ToupGuideDirection> last_guide_direction;
    std::optional<std::pair<unsigned, unsigned>> delivered_dimensions;
    // What get_raw_format() answers as {four_cc, bits}; unset = mono 'YYYY', 16 bits. The driver re-reads
    // colour, Bayer pattern and bit depth from it at connect, so ToupCameraInfo::is_color/bayer/bit_depth_max
    // alone do not steer them.
    std::optional<std::pair<unsigned, unsigned>> raw_format;
    // What get_pixel_size() answers as {x, y} microns; unset = 3.76 square. The driver overwrites the
    // ToupCameraInfo pixel size with it at connect.
    std::optional<std::pair<float, float>> pixel_size_um;
    // What get_size() answers as {width, height}; unset = the enumerated camera size. get_final_size() ignores it.
    std::optional<std::pair<int, int>> size;
    // What get_tec_voltage_deciV() and get_tec_voltage_max_deciV() answer; set before the driver exists (the thermal
    // poller reads them).
    int tec_voltage_deciV = 0;
    int tec_voltage_max_deciV = 42;
    std::vector<std::uint8_t> frame_bytes;
    // Set: a pulled frame holds sensor_pixel(x, y) for the sensor pixel at the top left of each delivered pixel, by the
    // ROI and binning the camera has, so a case can tell where the image starts. It wins over frame_bytes.
    std::function<std::uint16_t(unsigned, unsigned)> sensor_pixel;
    // Thread-safe view of `calls` (the driver's background threads hit the
    // fake concurrently with the test body).
    int call_count(const char* fn) const {
        std::lock_guard<std::mutex> lock(sync_->calls_mutex);
        auto it = calls.find(fn);
        return it == calls.end() ? 0 : it->second;
    }
    std::vector<ToupCameraInfo> cameras;
    std::vector<ToupFocuserInfo> focusers;
    std::vector<ToupFilterWheelInfo> wheels;
    std::deque<int> wheel_position_script;  // consumed by get_filter_wheel_position
    int wheel_slot_count = 5;
    // After set_filter_wheel_position, this many position reads answer -1 (moving), as the AFW does while it turns;
    // then the target. 0 lands at once.
    int wheel_moving_reads = 0;
    // The next this many moves are accepted and never land (#3420): the position reads -1 from then on.
    int wheel_dropped_moves = 0;
    // With wheel_clock set, a move sent less than this long after the wheel's open is dropped as above (#3420).
    std::chrono::milliseconds wheel_busy_after_open{0};
    std::function<std::chrono::steady_clock::time_point()> wheel_clock;
    // With wheel_clock set, the wheel turns to slot 0 by itself for this long after each open and reads -1 meanwhile,
    // as the newer AFW does (#4119, 5.7 s from slot 0). A move sent during the turn is dropped as above.
    std::chrono::milliseconds wheel_turn_after_open{0};
    // After an AAF SETPOSITION, this many ISMOVING reads answer 1 and GETPOSITION answers the start position; the next
    // ISMOVING read lands the focuser on the target. A HALT ends the move at the start position. 0 lands at once.
    int aaf_moving_reads = 0;
    bool aaf_lose_set_reply = false;  // the AAF takes the next aaf_set() and the call then fails: the reply was lost
    // Per-(range_action, target_action) results for aaf_range; unlisted pairs
    // return 100000 so range validation is testable per action.
    std::map<std::pair<int, int>, int> aaf_range_script;
    // What get_serial_number() answers per camera id; an id not listed answers "FAKESN0001". Empty is a camera that
    // reports none. Set before the driver connects.
    std::map<std::string, std::string> serials;
    // Ids whose open fails as an open refused by the SDK does (another program holds the device): NotConnected.
    std::set<std::string> refused_opens;
    bool taillight_supported = true;
    int heat_max = 10;  // what get_heat_max() answers
    // What the version reads answer; set before the driver exists (the connect reads them, the SDK version is read
    // when the driver is built). An empty string is the wrapper's answer for a value the model refuses, and is the
    // default for the hardware, FPGA and production-date reads (decision 0015 item 4: the harsher answer; a case
    // that wants a value sets it). production_date is YYYYMMDD, as Toupcam_get_ProductionDate writes it.
    std::string sdk_version = "fake-1.0";
    std::string firmware_version = "fw-fake";
    std::string hw_version;
    std::string fpga_version;
    std::string production_date;
    // A fault for one AAF read: aaf_get(action) runs the listed callable, which throws, instead of answering
    // (throw_from fails every aaf_get). Set before the driver exists.
    std::map<int, std::function<void()>> aaf_get_fault;
    // What AAF ISMOVING answers; set before the driver reads it (the AAF registers are not synchronised).
    void set_aaf_moving(bool moving) { aaf_values_[vendor::touptek::ToupAAF::IsMoving] = moving ? 1 : 0; }
    // What AAF GETTEMP answers, in 0.1 degrees C; set before the driver reads it.
    void set_aaf_temperature_deciC(int deciC) { aaf_values_[vendor::touptek::ToupAAF::GetTemp] = deciC; }

    // --- observability -----------------------------------------------------
    std::map<std::string, int> calls;
    int physical_opens = 0;
    int physical_closes = 0;
    int underflow_closes = 0;
    std::string last_opened_id;

    int ref_count(const std::string& id) const { return refs_.count(id); }

    // The TEC state the camera starts with; set before a driver connects.
    void set_tec_state(bool on, int target_deciC) {
        tec_on_ = on;
        tec_target_ = target_deciC;
    }

    // Convenience: a plausible cooled mono camera with every capability the
    // drivers probe, so most tests only tweak what they care about.
    static ToupCameraInfo default_camera(const std::string& id, const std::string& name) {
        ToupCameraInfo info;
        info.id = id;
        info.name = name;
        info.model_name = "FakeCam Pro";
        info.max_width = 1920;
        info.max_height = 1080;
        info.pixel_size_um_x = 3.76F;
        info.pixel_size_um_y = 3.76F;
        info.is_color = false;
        info.supported_bins = {1, 2, 3, 4};  // MaxBin 4 lists every bin up to it
        info.supports_cooler = true;
        info.supports_tec_onoff = true;
        info.supports_trigger_software = true;
        info.supports_heat = true;
        info.supports_fan = true;
        info.max_fan_speed = 3;
        info.bit_depth_max = 16;
        return info;
    }

    // --- ToupTekSDK implementation ------------------------------------------
    std::string get_sdk_version() override { return hit("get_sdk_version"), sdk_version; }

    std::vector<ToupCameraInfo> enumerate_cameras() override {
        std::lock_guard<std::mutex> lock(sync_->sdk_mutex);
        hit("enumerate_cameras");
        auto copy = cameras;
        for (std::size_t i = 0; i < copy.size(); ++i) copy[i].index = static_cast<int>(i);
        return copy;
    }
    HToupcam open_camera_by_id(const std::string& id) override {
        std::lock_guard<std::mutex> lock(sync_->sdk_mutex);
        hit("open_camera_by_id");
        return open_shared(id);
    }
    void close_camera(HToupcam handle) override {
        hit("close_camera");
        close_shared(handle);
    }

    void start_pull_mode(HToupcam h, void (*event_callback)(unsigned, void*), void* ctx) override {
        hit("start_pull_mode");
        require_open(h);
        {
            std::lock_guard<std::mutex> lock(sync_->wait_mutex);
            sync_->event_callback = event_callback;
            sync_->event_ctx = ctx;
        }
        if (after_start_pull_mode) after_start_pull_mode();
    }
    void stop(HToupcam h) override {
        hit("stop");
        require_open(h);
        bool holding_a_frame = false;
        {
            std::lock_guard<std::mutex> lock(sync_->wait_mutex);
            holding_a_frame = sync_->frame_pending;
        }
        // A held frame races the stop. A hold with no frame yet stays for the next trigger: the first exposure after a
        // connect restarts the stream before it.
        if (holding_a_frame) release_wait_image();
        std::lock_guard<std::mutex> lock(sync_->wait_mutex);
        sync_->event_callback = nullptr;  // a stopped stream raises no more events
        ++sync_->timer_generation;        // and a timer thread still waiting out an exposure ends
        sync_->wait_cv.notify_all();
    }
    void put_trigger_mode(HToupcam h, int) override {
        hit("put_trigger_mode");
        require_open(h);
    }
    // The frame event follows at once, from this thread, unless a hold keeps it
    // back or real_time_exposure defers it to a timer thread for the exposure
    // time. deliver_frame decides whether the pull then finds a frame.
    void trigger(HToupcam h, unsigned short) override {
        hit("trigger");
        require_open(h);
        {
            std::lock_guard<std::mutex> lock(sync_->wait_mutex);
            if (sync_->hold_next_wait) {
                sync_->hold_next_wait = false;
                sync_->wait_hold = true;
                sync_->held_wait_entered = true;
                sync_->wait_cv.notify_all();
            }
            if (sync_->wait_hold) {
                sync_->frame_pending = true;
                return;
            }
            if (real_time_exposure) {
                start_exposure_timer();
                return;
            }
        }
        raise_frame_event();
    }
    bool pull_image(HToupcam h, void* buffer, int bits, int row_pitch, unsigned& actual_width,
                    unsigned& actual_height) override {
        hit("pull_image");
        require_open(h);
        if (!deliver_frame) {
            actual_width = 0;
            actual_height = 0;
            return false;
        }
        // Real SDK: ROI coordinates are in sensor resolution and digital
        // binning rounds the OUTPUT size down to even (toupcam.h,
        // TOUPCAM_OPTION_BINNING: "640/3 to get 212"), so a 2002-wide span at
        // bin 2 delivers 1000 columns, not 1001 (#977). Model that here rather
        // than answer the span the driver asked for; the harsher answer is the
        // one hardware gives. delivered_dimensions overrides it for malformed-
        // frame cases.
        unsigned modelled_width = roi_.width;
        unsigned modelled_height = roi_.height;
        if (bin_ >= 2) {
            modelled_width = (roi_.width / static_cast<unsigned>(bin_)) & ~1U;
            modelled_height = (roi_.height / static_cast<unsigned>(bin_)) & ~1U;
        }
        actual_width = delivered_dimensions ? delivered_dimensions->first : modelled_width;
        actual_height = delivered_dimensions ? delivered_dimensions->second : modelled_height;
        // Inject malformed metadata without touching pixels; the driver must
        // reject these dimensions before converting them to its signed geometry.
        if (actual_width > static_cast<unsigned>(std::numeric_limits<int>::max()) ||
            actual_height > static_cast<unsigned>(std::numeric_limits<int>::max())) {
            return true;
        }
        // Real SDK: nRowPitch is the destination stride and must hold a whole
        // delivered row; a shorter pitch is E_INVALIDARG (GPCMOS01200KPF,
        // 2026-10-14). The driver once relied on a short pitch to crop an
        // odd-NumX frame and every such sub-frame failed on hardware.
        if (row_pitch < 0 ||
            static_cast<std::size_t>(row_pitch) < static_cast<std::size_t>(actual_width) * (bits > 8 ? 2U : 1U)) {
            throw alpacacore::AlpacaException("Toupcam_PullImageV4: E_INVALIDARG",
                                              alpacacore::AlpacaError::DriverException);
        }
        const std::size_t required = static_cast<std::size_t>(row_pitch) * actual_height;
        if (buffer != nullptr && sensor_pixel) {
            const auto step = static_cast<unsigned>(std::max(bin_, 1));
            auto* const bytes = static_cast<std::uint8_t*>(buffer);
            for (unsigned row = 0; row < actual_height; ++row) {
                for (unsigned col = 0; col < actual_width; ++col) {
                    const std::uint16_t value = sensor_pixel(roi_.start_x + col * step, roi_.start_y + row * step);
                    const std::size_t row_start = static_cast<std::size_t>(row) * static_cast<std::size_t>(row_pitch);
                    if (bits > 8) {
                        bytes[row_start + col * 2U] = static_cast<std::uint8_t>(value & 0xFF);
                        bytes[row_start + col * 2U + 1U] = static_cast<std::uint8_t>(value >> 8);
                    } else {
                        bytes[row_start + col] = static_cast<std::uint8_t>(value);
                    }
                }
            }
            return true;
        }
        if (buffer != nullptr && !frame_bytes.empty()) {
            std::memcpy(buffer, frame_bytes.data(), std::min(required, frame_bytes.size()));
        }
        return true;
    }

    ToupExpRange get_exposure_range(HToupcam h) override {
        hit("get_exposure_range");
        require_open(h);
        return {100U, 3600000000U, 100000U};
    }
    unsigned get_exposure_us(HToupcam h) override {
        hit("get_exposure_us");
        require_open(h);
        return exposure_us_;
    }
    void put_exposure_us(HToupcam h, unsigned v) override {
        hit("put_exposure_us");
        require_open(h);
        exposure_us_ = v;
    }
    void put_auto_exposure(HToupcam h, bool) override {
        hit("put_auto_exposure");
        require_open(h);
    }
    ToupGainRange get_gain_range(HToupcam h) override {
        hit("get_gain_range");
        require_open(h);
        return {100, 300, 100};
    }
    unsigned short get_gain(HToupcam h) override {
        hit("get_gain");
        require_open(h);
        return gain_;
    }
    void put_gain(HToupcam h, unsigned short v) override {
        hit("put_gain");
        require_open(h);
        gain_ = v;
    }

    ToupROIFormat get_roi(HToupcam h) override {
        hit("get_roi");
        require_open(h);
        return roi_;
    }
    // The last ROI the driver programmed (sensor coordinates), for a test to
    // check the span it asked for without a handle.
    ToupROIFormat last_roi() const { return roi_; }
    void put_roi(HToupcam h, unsigned x, unsigned y, unsigned w, unsigned hh) override {
        hit("put_roi");
        require_open(h);
        roi_ = {x, y, w, hh};
    }
    void put_binning(HToupcam h, int bin) override {
        hit("put_binning");
        require_open(h);
        bin_ = bin;
    }
    int get_binning(HToupcam h) override {
        hit("get_binning");
        require_open(h);
        return bin_;
    }
    void put_bitdepth(HToupcam h, int v) override {
        hit("put_bitdepth");
        require_open(h);
        bitdepth_ = v;
    }
    int get_bitdepth(HToupcam h) override {
        hit("get_bitdepth");
        require_open(h);
        return bitdepth_;
    }
    void put_raw(HToupcam h, int) override {
        hit("put_raw");
        require_open(h);
    }
    int get_option(HToupcam h, unsigned option) override {
        hit("get_option");
        require_open(h);
        return options_[option];
    }
    void put_option(HToupcam h, unsigned option, int value) override {
        hit("put_option");
        require_open(h);
        options_[option] = value;
    }

    void get_size(HToupcam h, int& width, int& height) override {
        hit("get_size");
        require_open(h);
        lookup_size(h, width, height);
        if (size) {
            width = size->first;
            height = size->second;
        }
    }
    void get_final_size(HToupcam h, int& width, int& height) override {
        hit("get_final_size");
        require_open(h);
        // Independent of get_size so each is separately faultable/countable
        // (the real SDK's get_Size and get_FinalSize are distinct calls).
        lookup_size(h, width, height);
    }
    void get_raw_format(HToupcam h, unsigned& four_cc, unsigned& bits) override {
        hit("get_raw_format");
        require_open(h);
        four_cc = raw_format ? raw_format->first : 0x59595959;  // 'YYYY'
        bits = raw_format ? raw_format->second : 16;
    }

    int get_temperature_deciC(HToupcam h) override {
        hit("get_temperature_deciC");
        require_open(h);
        return temperature_deciC;
    }
    void put_tec_enable(HToupcam h, bool v) override {
        hit("put_tec_enable");
        require_open(h);
        tec_on_ = v;
        // ATR2600M (issue #1993): starting the cooler with the fan off turns the fan back on.
        if (v && fan_ == 0) fan_ = 1;
    }
    bool get_tec_enable(HToupcam h) override {
        hit("get_tec_enable");
        require_open(h);
        return tec_on_;
    }
    // The TEC set-point range in tenths of a degree C (what TOUPCAM_OPTION_TECTARGET_RANGE reports, -50 to +30 C
    // here). A set point outside it is E_INVALIDARG, which the wrapper maps to InvalidValue.
    // TODO: toupcam.h also reads a value at or below -2730 as "use the model's default"; not modelled here.
    static constexpr int kTecTargetMinDeciC{-500};
    static constexpr int kTecTargetMaxDeciC{300};
    void put_tec_target_deciC(HToupcam h, int v) override {
        hit("put_tec_target_deciC");
        require_open(h);
        if (v < kTecTargetMinDeciC || v > kTecTargetMaxDeciC) {
            throw alpacacore::AlpacaException("Toupcam_put_Option(TECTARGET): E_INVALIDARG",
                                              alpacacore::AlpacaError::InvalidValue);
        }
        tec_target_ = v;
    }
    int get_tec_target_deciC(HToupcam h) override {
        hit("get_tec_target_deciC");
        require_open(h);
        return tec_target_;
    }
    int get_tec_voltage_deciV(HToupcam h) override {
        hit("get_tec_voltage_deciV");
        require_open(h);
        return tec_voltage_deciV;
    }
    int get_tec_voltage_max_deciV(HToupcam h) override {
        hit("get_tec_voltage_max_deciV");
        require_open(h);
        return tec_voltage_max_deciV;
    }

    int get_high_fullwell(HToupcam h) override {
        hit("get_high_fullwell");
        require_open(h);
        return hfw_;
    }
    void put_high_fullwell(HToupcam h, bool v) override {
        hit("put_high_fullwell");
        require_open(h);
        hfw_ = v ? 1 : 0;
    }
    int get_cg(HToupcam h) override {
        hit("get_cg");
        require_open(h);
        return cg_;
    }
    void put_cg(HToupcam h, int v) override {
        hit("put_cg");
        require_open(h);
        cg_ = v;
    }
    int get_blacklevel(HToupcam h) override {
        hit("get_blacklevel");
        require_open(h);
        return blacklevel_;
    }
    void put_blacklevel(HToupcam h, int v) override {
        hit("put_blacklevel");
        require_open(h);
        blacklevel_ = v;
    }
    int get_blacklevel_max(HToupcam h, int deep_bits) override {
        hit("get_blacklevel_max");
        require_open(h);
        return 31 << (deep_bits - 8);
    }

    int get_heat_max(HToupcam h) override {
        hit("get_heat_max");
        require_open(h);
        return heat_max;
    }
    int get_heat(HToupcam h) override {
        hit("get_heat");
        require_open(h);
        if (sync_->pulled) return 0;
        return heat_;
    }
    void put_heat(HToupcam h, int v) override {
        hit("put_heat");
        require_open(h);
        require_not_pulled("put_heat");
        heat_ = v;
    }
    int get_fan(HToupcam h) override {
        hit("get_fan");
        require_open(h);
        if (sync_->pulled) return 0;
        return fan_;
    }
    void put_fan(HToupcam h, int v) override {
        hit("put_fan");
        require_open(h);
        require_not_pulled("put_fan");
        fan_ = v;
        // ATR2600M (issue #1993): the firmware stops the cooler when the fan stops, and a fan restart leaves it off.
        if (v == 0) tec_on_ = false;
    }
    int get_taillight(HToupcam h) override {
        hit("get_taillight");
        require_open(h);
        if (sync_->pulled) return 0;
        if (!taillight_supported) {
            throw AlpacaException("fake: taillight unsupported", AlpacaError::DriverException);
        }
        return taillight_;
    }
    void put_taillight(HToupcam h, bool v) override {
        hit("put_taillight");
        require_open(h);
        require_not_pulled("put_taillight");
        taillight_ = v ? 1 : 0;
    }

    std::string get_serial_number(HToupcam h) override {
        hit("get_serial_number");
        require_open(h);
        std::string serial = "FAKESN0001";
        for (const auto& [id, handle] : handles_by_id_) {
            if (const auto it = serials.find(id); handle == h && it != serials.end()) serial = it->second;
        }
        read_serials_[h] = serial;
        return serial;
    }
    // As the wrapper: empty until a driver has read the serial on this open.
    std::string get_open_camera_serial(const std::string& id) override {
        hit("get_open_camera_serial");
        const auto handle = refs_.find(id);
        const auto read = handle ? read_serials_.find(*handle) : read_serials_.end();
        return read != read_serials_.end() ? read->second : std::string();
    }
    std::string get_firmware_version(HToupcam h) override {
        hit("get_firmware_version");
        require_open(h);
        return firmware_version;
    }
    void check_device_answers(HToupcam h) override {
        hit("check_device_answers");
        require_open(h);
        if (refuses_device_check) {
            throw AlpacaException("fake: Toupcam_get_FwVersion: E_NOTIMPL", AlpacaError::NotImplemented);
        }
        require_not_pulled("Toupcam_get_FwVersion");
    }
    std::string get_hw_version(HToupcam h) override {
        hit("get_hw_version");
        require_open(h);
        return hw_version;
    }
    std::string get_fpga_version(HToupcam h) override {
        hit("get_fpga_version");
        require_open(h);
        return fpga_version;
    }
    std::string get_production_date(HToupcam h) override {
        hit("get_production_date");
        require_open(h);
        return production_date;
    }
    void get_pixel_size(HToupcam h, unsigned, float& x, float& y) override {
        hit("get_pixel_size");
        require_open(h);
        x = pixel_size_um ? pixel_size_um->first : 3.76F;
        y = pixel_size_um ? pixel_size_um->second : 3.76F;
    }

    void pulse_guide(HToupcam h, ToupGuideDirection direction, unsigned) override {
        hit("pulse_guide");
        require_open(h);
        last_guide_direction = direction;
    }
    bool is_guiding(HToupcam h) override {
        hit("is_guiding");
        require_open(h);
        return guiding;
    }

    std::vector<ToupFocuserInfo> enumerate_focusers() override {
        hit("enumerate_focusers");
        auto copy = focusers;
        for (std::size_t i = 0; i < copy.size(); ++i) copy[i].index = static_cast<int>(i);
        return copy;
    }
    HToupcam open_focuser_by_id(const std::string& id) override {
        hit("open_focuser_by_id");
        return open_shared(id);
    }
    void close_focuser(HToupcam handle) override {
        hit("close_focuser");
        close_shared(handle);
    }
    void aaf_set(HToupcam h, int action, int value, const char*) override {
        hit("aaf_set");
        require_open(h);
        require_not_pulled("aaf_set");
        require_aaf_direction(action, /*write=*/true);
        // SETZERO makes its value the current position (INDI's toupaaf SyncFocuser); nothing moves.
        if (action == vendor::touptek::ToupAAF::SetZero) {
            aaf_values_[vendor::touptek::ToupAAF::GetPosition] = value;
            return;
        }
        if (action == vendor::touptek::ToupAAF::Halt) {
            aaf_target_.reset();  // stops where it is: the move never left the start position
            aaf_moving_left_ = 0;
        }
        if (action == vendor::touptek::ToupAAF::SetPosition && aaf_moving_reads > 0) {
            aaf_target_ = value;
            aaf_moving_left_ = aaf_moving_reads;
        } else {
            aaf_values_[canonical_aaf_key(action)] = value;
        }
        if (std::exchange(aaf_lose_set_reply, false)) {
            throw AlpacaException("Toupcam_AAF: E_FAIL", AlpacaError::DriverException);
        }
    }
    int aaf_get(HToupcam h, int action, const char*) override {
        hit("aaf_get");
        require_open(h);
        require_aaf_direction(action, /*write=*/false);
        if (sync_->pulled) return 0;
        if (auto fault = aaf_get_fault.find(action); fault != aaf_get_fault.end()) fault->second();
        // The move lands on the ISMOVING read that ends it, so the GETPOSITION after a "moving" answer still reads
        // the start: the two reads of one status frame agree.
        if (action == vendor::touptek::ToupAAF::IsMoving && aaf_target_) {
            if (aaf_moving_left_ > 0) {
                --aaf_moving_left_;
                return 1;
            }
            aaf_values_[vendor::touptek::ToupAAF::GetPosition] = *aaf_target_;
            aaf_target_.reset();
        }
        return aaf_values_[canonical_aaf_key(action)];
    }
    int aaf_range(HToupcam h, int range_action, int target_action, const char*) override {
        hit("aaf_range");
        require_open(h);
        auto it = aaf_range_script.find({range_action, target_action});
        return it != aaf_range_script.end() ? it->second : 100000;
    }

    std::vector<ToupFilterWheelInfo> enumerate_filter_wheels() override {
        hit("enumerate_filter_wheels");
        auto copy = wheels;
        for (std::size_t i = 0; i < copy.size(); ++i) copy[i].index = static_cast<int>(i);
        return copy;
    }
    HToupcam open_filter_wheel_by_id(const std::string& id) override {
        hit("open_filter_wheel_by_id");
        if (wheel_clock) wheel_opened_at_ = wheel_clock();
        if (wheel_dropped_target_) {  // the wheel homes itself after an open, which recovers a dropped move
            wheel_dropped_target_.reset();
            wheel_position_ = 0;
        }
        if (wheel_turn_after_open.count() > 0) wheel_position_ = 0;
        return open_shared(id);
    }
    void close_filter_wheel(HToupcam handle) override {
        hit("close_filter_wheel");
        close_shared(handle);
    }
    int get_filter_wheel_slot_count(HToupcam h) override {
        hit("get_filter_wheel_slot_count");
        require_open(h);
        return wheel_slot_count;
    }
    void set_filter_wheel_slot_count(HToupcam h, int slot_count) override {
        hit("set_filter_wheel_slot_count");
        require_open(h);
        wheel_slot_count = slot_count;
    }
    void reset_filter_wheel(HToupcam h) override {
        hit("reset_filter_wheel");
        require_open(h);
        if (wheel_dropped_target_) {  // the home recovers a wheel that dropped a move
            wheel_dropped_target_.reset();
            wheel_position_ = 0;
        }
    }
    int get_filter_wheel_position(HToupcam h) override {
        hit("get_filter_wheel_position");
        require_open(h);
        if (sync_->pulled) return 0;
        if (wheel_clock && wheel_clock() - wheel_opened_at_ < wheel_turn_after_open) return -1;
        if (wheel_moving_left_ > 0) {
            --wheel_moving_left_;
            return -1;
        }
        if (wheel_target_) {
            wheel_position_ = *wheel_target_;
            wheel_target_.reset();
        }
        if (wheel_position_script.empty()) {
            return wheel_position_;
        }
        wheel_position_ = wheel_position_script.front();
        if (wheel_position_script.size() > 1) {
            wheel_position_script.pop_front();  // last entry repeats forever
        }
        return wheel_position_;
    }
    void set_filter_wheel_position(HToupcam h, int position) override {
        hit("set_filter_wheel_position");
        require_open(h);
        require_not_pulled("set_filter_wheel_position");
        if (wheel_dropped_target_ == position) return;  // S_FALSE: the SDK's target already, nothing is sent
        wheel_dropped_target_.reset();
        wheel_position_script.clear();
        const bool busy =
            wheel_clock && wheel_clock() - wheel_opened_at_ < std::max(wheel_busy_after_open, wheel_turn_after_open);
        if (busy || wheel_dropped_moves > 0) {
            if (!busy) --wheel_dropped_moves;
            wheel_dropped_target_ = position;
            wheel_target_.reset();
            wheel_moving_left_ = 0;
            wheel_position_ = -1;
            return;
        }
        if (wheel_moving_reads > 0) {
            wheel_target_ = position;
            wheel_moving_left_ = wheel_moving_reads;
            wheel_position_ = -1;
            return;
        }
        wheel_position_ = position;
    }

private:
    std::chrono::steady_clock::time_point wheel_opened_at_{};
    // Sync primitives live behind a unique_ptr so the fake stays movable
    // (tests build it in a helper and return it by value).
    struct Sync {
        std::mutex calls_mutex;
        std::set<std::string> failing;  // fail_from(), under calls_mutex
        // The wrapper's SDK mutex (toupcam_family_sdk.h), modelled for enumerate_cameras and
        // open_camera_by_id only: an open held on before_call holds it, as Api::Open does.
        std::mutex sdk_mutex;
        std::mutex wait_mutex;
        std::condition_variable wait_cv;
        bool wait_hold = false;
        bool hold_next_wait = false;
        bool held_wait_entered = false;
        bool frame_pending = false;       // a trigger's event the hold kept back
        std::atomic<bool> gone{false};    // set_device_gone()
        std::atomic<bool> pulled{false};  // set_device_pulled()
        void (*event_callback)(unsigned, void*) = nullptr;
        void* event_ctx = nullptr;
        // real_time_exposure: one thread per trigger, each waiting for its deadline. A stop() or the
        // destructor bumps the generation to end every wait that is still running; ~Sync joins them all.
        std::vector<std::thread> timers;
        unsigned timer_generation = 0;
        ~Sync() {
            {
                std::lock_guard<std::mutex> lock(wait_mutex);
                ++timer_generation;
                wait_cv.notify_all();
            }
            for (std::thread& timer : timers) timer.join();
        }
    };
    std::unique_ptr<Sync> sync_ = std::make_unique<Sync>();

    // Called with no fake lock held, as the SDK calls back from its own thread.
    void raise_frame_event() { raise_frame_event(*sync_, frame_events); }
    static void raise_frame_event(Sync& sync, bool frame_events) {
        void (*callback)(unsigned, void*) = nullptr;
        void* ctx = nullptr;
        {
            std::lock_guard<std::mutex> lock(sync.wait_mutex);
            callback = sync.event_callback;
            ctx = sync.event_ctx;
        }
        if (callback != nullptr && frame_events) callback(vendor::touptek::kToupEventImage, ctx);
    }

    // Called with wait_mutex held. The thread sees only the Sync (the fake may move) and what it copied.
    void start_exposure_timer() {
        Sync* sync = sync_.get();
        const bool events = frame_events;
        const unsigned generation = sync->timer_generation;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::microseconds(exposure_us_);
        sync->timers.emplace_back([sync, events, generation, deadline] {
            {
                std::unique_lock<std::mutex> lock(sync->wait_mutex);
                if (sync->wait_cv.wait_until(lock, deadline, [&] { return sync->timer_generation != generation; })) {
                    return;  // a stop() or the destructor ended the exposure
                }
            }
            raise_frame_event(*sync, events);
        });
    }

    void hit(const char* fn) {
        bool failing = false;
        {
            std::lock_guard<std::mutex> lock(sync_->calls_mutex);
            ++calls[fn];
            failing = sync_->failing.count(fn) != 0;
        }
        if (before_call) before_call(fn);
        if (failing || throw_from.count(fn) != 0) {
            throw AlpacaException(std::string("fake: injected failure in ") + fn, AlpacaError::DriverException);
        }
    }

    // toupcam.h documents no rejection of a read through a Set code or a write
    // through a Get code. TODO: the wrapper passes the code straight through, so
    // the SDK may run the write. The fake throws because that is the harsher
    // answer (ADR 0015 rule 4): a driver that mixes the pair up (get_position
    // reading SetPosition) must fail here, not round-trip by accident. Writes are
    // the Set* codes plus Halt; reads are the Get* codes plus IsMoving.
    static void require_aaf_direction(int action, bool write) {
        using namespace vendor::touptek;
        // The two lists copy the ToupAAF constants by hand: a new code must be added here.
        const bool is_write = action == ToupAAF::SetPosition || action == ToupAAF::SetZero ||
                              action == ToupAAF::SetDirection || action == ToupAAF::SetMaxIncrement ||
                              action == ToupAAF::SetFine || action == ToupAAF::SetCoarse ||
                              action == ToupAAF::SetBuzzer || action == ToupAAF::SetBacklash ||
                              action == ToupAAF::SetMaxStep || action == ToupAAF::Halt;
        const bool is_read =
            action == ToupAAF::GetPosition || action == ToupAAF::GetDirection || action == ToupAAF::GetMaxIncrement ||
            action == ToupAAF::GetFine || action == ToupAAF::GetCoarse || action == ToupAAF::GetBuzzer ||
            action == ToupAAF::GetBacklash || action == ToupAAF::GetAmbientTemp || action == ToupAAF::GetTemp ||
            action == ToupAAF::IsMoving || action == ToupAAF::GetMaxStep || action == ToupAAF::GetStepSize;
        if (write ? !is_write : !is_read) {
            throw AlpacaException(std::string("fake: aaf_") + (write ? "set" : "get") + " with a " +
                                      (write ? "read" : "write") + " action code",
                                  AlpacaError::DriverException);
        }
    }

    // AAF Set and Get use DISTINCT action codes for the same register
    // (SetPosition=0x01 reads back via GetPosition=0x02, etc.). Store both
    // sides of each pair under the Get code so writes round-trip on reads.
    static int canonical_aaf_key(int action) {
        using namespace vendor::touptek;
        switch (action) {
            case ToupAAF::SetPosition:
                return ToupAAF::GetPosition;
            case ToupAAF::SetDirection:
                return ToupAAF::GetDirection;
            case ToupAAF::SetMaxIncrement:
                return ToupAAF::GetMaxIncrement;
            case ToupAAF::SetFine:
                return ToupAAF::GetFine;
            case ToupAAF::SetCoarse:
                return ToupAAF::GetCoarse;
            case ToupAAF::SetBuzzer:
                return ToupAAF::GetBuzzer;
            case ToupAAF::SetBacklash:
                return ToupAAF::GetBacklash;
            case ToupAAF::SetMaxStep:
                return ToupAAF::GetMaxStep;
            default:
                return action;
        }
    }

    // Resolve the handle to ITS camera so multi-camera tests with differing
    // sensor sizes read the right dimensions.
    void lookup_size(HToupcam h, int& width, int& height) const {
        for (const auto& [id, handle] : handles_by_id_) {
            if (handle != h) continue;
            for (const auto& cam : cameras) {
                if (cam.id == id) {
                    width = cam.max_width;
                    height = cam.max_height;
                    return;
                }
            }
        }
        width = 1920;
        height = 1080;
    }

    HToupcam open_shared(const std::string& id) {
        if (!known_id(id)) {
            throw AlpacaException("fake: unknown device id '" + id + "'", AlpacaError::NotConnected);
        }
        if (refused_opens.count(id) != 0) {
            throw AlpacaException("fake: open of '" + id + "' refused", AlpacaError::NotConnected);
        }
        last_opened_id = id;
        // Same ref count the production wrapper runs (SharedOpenRefs).
        if (auto shared = refs_.acquire(id)) {
            return *shared;
        }
        ++physical_opens;
        auto handle = reinterpret_cast<HToupcam>(static_cast<std::uintptr_t>(next_handle_++));
        handles_by_id_[id] = handle;
        refs_.publish(id, handle);
        return handle;
    }

    void close_shared(HToupcam handle) {
        using Release = alpacacore::vendor::touptek::SharedOpenRefs<HToupcam>::Release;
        switch (refs_.release(handle)) {
            case Release::Untracked:
                ++underflow_closes;
                break;
            case Release::StillHeld:
                break;
            case Release::Last:
                ++physical_closes;
                read_serials_.erase(handle);
                for (auto it = handles_by_id_.begin(); it != handles_by_id_.end(); ++it) {
                    if (it->second == handle) {
                        handles_by_id_.erase(it);
                        break;
                    }
                }
                {
                    std::lock_guard<std::mutex> lock(sync_->wait_mutex);
                    sync_->event_callback = nullptr;  // the driver that registered it may be gone
                }
                break;
        }
    }

    // The wrapper's text and code for the SDK's E_GEN_FAILURE ("device not functioning").
    void require_not_pulled(const char* fn) const {
        if (sync_->pulled) {
            throw AlpacaException(std::string("fake: ") + fn + ": E_GEN_FAILURE", AlpacaError::DriverException);
        }
    }

    void require_open(HToupcam handle) const {
        if (sync_->gone) {
            throw AlpacaException("fake: device not found", AlpacaError::NotConnected);
        }
        for (const auto& [id, h] : handles_by_id_) {
            if (h == handle) return;
        }
        throw AlpacaException("fake: SDK call on a closed handle", AlpacaError::DriverException);
    }

    bool known_id(const std::string& id) const {
        for (const auto& c : cameras) {
            if (c.id == id) return true;
        }
        for (const auto& f : focusers) {
            if (f.id == id) return true;
        }
        for (const auto& w : wheels) {
            if (w.id == id) return true;
        }
        return false;
    }

    alpacacore::vendor::touptek::SharedOpenRefs<HToupcam> refs_;
    std::map<std::string, HToupcam> handles_by_id_;
    std::map<HToupcam, std::string> read_serials_;  // read since the open; an entry ends with its open
    std::uintptr_t next_handle_ = 1;

    unsigned exposure_us_ = 100000;
    unsigned short gain_ = 100;
    ToupROIFormat roi_{0, 0, 1920, 1080};
    int bin_ = 1;
    int bitdepth_ = 1;
    std::map<unsigned, int> options_;
    bool tec_on_ = false;
    int tec_target_ = 0;
    int hfw_ = 0;
    int cg_ = 0;
    int blacklevel_ = 0;
    int heat_ = 0;
    int fan_ = 0;
    // ON matches real ATR2600M cold-start: the tail LED lights at power-up,
    // which is why the thermal switch exposes it (users turn it OFF to avoid
    // reflections/light leaks). A fake that boots dark would hide the
    // driver's most common first action.
    int taillight_ = 1;
    std::map<int, int> aaf_values_;
    std::optional<int> aaf_target_;  // a SETPOSITION still moving (aaf_moving_reads)
    int aaf_moving_left_ = 0;
    int wheel_position_ = 0;
    std::optional<int> wheel_target_;  // a move still turning (wheel_moving_reads)
    int wheel_moving_left_ = 0;
    std::optional<int> wheel_dropped_target_;  // the SDK's target of a move the wheel dropped (wheel_dropped_moves)
};

}  // namespace alpacacore::test
