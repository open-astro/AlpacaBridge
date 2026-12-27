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
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/zwo/shared_open_table.h>
#include <alpacacore/vendor/zwo/zwo_sdk_wrapper.h>
#include <alpacacore/vendor/zwo/zwo_switch_driver.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::test {

// Opens go through the production SharedOpenTable (issue #1667), so the camera driver and the dew heater switch
// share one fake exactly as they share the wrapper: a per-device call outside with_link() is refused, and a retired
// link is NotConnected before the fake is touched. The raw_* bodies below are the unchecked fake; the public methods of
// the same name without the prefix run them under the table. get_data_after_exposure() runs unserialised, so a held
// download never blocks the table. The attached units are camera.camera_id with `serial`, or the id -> serial map of
// set_units() and replug(); every unit answers with the one `camera` state. KNOWN PARITY GAPS: a TargetTemperature
// write outside the control's range is refused, where the SDK clamps it and returns success (ASICamera2.h:443).
// get_camera_info_by_id() answers only an open camera, where ZWOSDKWrapper's works on a closed one (#738).
// With a CameraModel: an ASI533 exposure under 1 s stopped in its first fifth answered on the rig in 200 ms with a
// status other than Success, not recorded which; the model answers Failed, the harsher one (decision 0015 rule 4).
// A model's blocking stop holds a Locked decorator's mutex for the whole block (decision 0015 decision 5), so keep
// models out of [stress] cases.
class FakeZWOSDK final : public vendor::zwo::ZWOSDK {
public:
    using CameraInfo = vendor::zwo::ZWOCameraInfo;
    using ControlCaps = vendor::zwo::ZWOControlCaps;
    using ControlType = vendor::zwo::ZWOControlType;
    using ExposureStatus = vendor::zwo::ZWOExposureStatus;
    using ImageType = vendor::zwo::ZWOImageType;
    using ROIDescription = vendor::zwo::ZWOROIFormat;
    using StartPosition = vendor::zwo::ZWOStartPos;
    using GuideDirection = vendor::zwo::ZWOGuideDirection;

    CameraInfo camera = default_camera();
    std::vector<std::uint8_t> frame_bytes;
    std::string download_error;
    std::optional<ROIDescription> roi_readback_override;
    std::optional<StartPosition> start_readback_override;
    std::function<void(const std::string&)> before_call;
    bool fail_open{false};
    bool fail_close{false};
    // The cable is pulled: every per-device call on an open camera throws NotConnected, as the wrapper maps
    // ASI_ERROR_CAMERA_REMOVED, except the exposure status read, which answers Failed (ASI_EXP_FAILED, what the SDK
    // gave on the rig). A close still drops the handle and then throws the same; no unit enumerates or opens.
    std::atomic<bool> removed{false};
    // A bare cable pull as ASI SDK 1.41 answered it on the rig (#1667): no removal code. Every per-device call on an
    // open camera throws a generic DriverException (ASI_ERROR_GENERAL_ERROR), the exposure status read answers Failed,
    // a control read answers not readable, and the camera no longer enumerates or opens. replug() clears it.
    std::atomic<bool> pulled{false};
    // The serial the one camera reports, read at every open (a different unit behind the same id changes it).
    std::string serial{"FAKE-ZWO-17"};
    // The next N turn-offs of an ST4 guide output fail with a generic code on a camera that still enumerates (#3910).
    std::atomic<int> refuse_pulse_offs{0};
    // Runs inside the SDK's stop, after the table let it start: a case blocks here for a slow ASIStopExposure. Null in
    // every other test; set it before a driver connects.
    std::function<void(int camera_id)> inside_stop;
    bool stop_releases_download{true};
    bool auto_complete_exposure{true};
    bool fail_exposure_register_write{false};
    // The Exposure control's minimum in microseconds (get_control_caps); a camera whose shortest exposure is longer
    // than the SDK's 1 us default.
    long exposure_min_us{1};
    bool fail_exposure_start{false};
    // The is_dark of the last start_exposure the unit accepted (#3274).
    std::atomic<bool> last_start_dark{false};
    // A property read after open can fail even though discovery found the camera.
    bool fail_camera_info_by_id{false};
    // unreadable_slots and sdk_version are read without mutex_: set them before a driver connects or scans, never
    // while one can read them.
    // The slots enumerate_identified_cameras() reports it could not read (#3274).
    std::vector<vendor::zwo::ZwoUnreadableSlot> unreadable_slots;
    // What get_sdk_version() answers (#3274).
    std::string sdk_version{"fake-zwo-sdk-1.0"};
    // Every exposure start reports Failed until cleared: a driver retry meets the fault again (sweep tier 3).
    std::atomic<bool> fail_every_exposure{false};
    // false models a camera without a cooler: get_control_caps omits CoolerOn and CoolerPower.
    bool report_cooler_controls{true};
    std::optional<ControlCaps> bandwidth_caps =
        ControlCaps{ControlType::BandwidthOverload, "BandWidth", "USB traffic", 40, 100, 80, true, true};
    bool fail_bandwidth_write{false};
    bool fail_bandwidth_read{false};
    // The anti-dew heater read answers not readable (a generic code on a camera that still enumerates).
    std::atomic<bool> fail_heater_read{false};
    std::optional<long> bandwidth_readback;
    bool bandwidth_auto_readback{false};
    // Issue #722: the real SDK answers 0 (success) on the first temperature reads after open.
    int zero_temperature_reads_after_open{0};
    // Issue #1349: the ASI120MM (USB 2.0) fails an exposure longer than 3 s at its end when it starts
    // inside ~0.5 s of the previous download (measured: 5 s and 10 s fail at 0.3-0.45 s, clean at
    // 0.5 s; 1-3 s never failed). Set a clock to model it on a camera whose is_usb3 is false: such a
    // start reports Failed at once, where the camera reports it only at the end of the exposure. The
    // fake also fails the whole 0-0.5 s window, harsher than the rig, where a start below 0.3 s joins
    // a frame the camera began itself. USB 3.0 cameras, short exposures, and any fake without a clock
    // keep the plain behaviour.
    const util::TaskClock* usb2_settle_clock{nullptr};
    // Issue #2414: the clock an auto-completed exposure is timed on. Set, a start reports Working until the exposure
    // register's length has passed on it since the start, as a camera does, then Success. Unset, a start reports
    // Success at once, which the driver refuses as a frame that began before the start (and restarts) for an exposure
    // longer than its early-frame tolerance (20 ms plus 0.1 %). So that a case that forgot the clock does not chase a
    // stale-frame failure, such a start makes the next status read throw a message naming the misuse. A scripted
    // status (script_exposure_status) is served as scripted.
    const util::TaskClock* exposure_clock{nullptr};
    // Issue #2912 (needs exposure_clock): the ASI120MM Mini on SDK 1.41 (Pi 5 probe, 2026-11-30). Once a long
    // exposure (register over 100 ms) is stopped, every long start hands back a frame begun before it, ready
    // kStaleAfterStopEarly before the exposure's end (rig: 4603-4611 ms into a 5 s exposure), until a format write
    // runs with the register at 100 ms or under. The rig's other early times (about 40 ms early) are not modelled.
    bool stale_after_long_stop{false};
    static constexpr std::chrono::milliseconds kStaleAfterStopEarly{390};
    // The driver's early-frame tolerance (ZWOCameraDriver::early_frame_tolerance()): 20 ms plus 0.1 % of the exposure.
    static constexpr long kEarlyFrameToleranceUs{20'000};
    static constexpr long kEarlyFrameToleranceDivisor{1000};
    static constexpr std::chrono::milliseconds kUsb2FailWindow{500};
    static constexpr long kUsb2FailMinExposureUs{3'000'000};
    // Issue #2850 (ASI120MM Mini, SDK 1.41 debug log, Raspberry Pi 4): an exposure register above 100 ms runs the
    // sensor at its slowest clock (24, against 41 at 10 ms). A bin 2 format written at one clock and snapped at the
    // other never delivered its frame (EXP_FAILED), and every later frame at any bin failed until a power cycle;
    // reconnects did not clear it. On a camera whose is_usb3 is false such a start reports Failed and wedges the fake
    // until replug(), the only reset. Bin 1 failed the same way after a delivered frame and a frame-size change (the
    // #2862 collaborator run on the Pi 4); a bin 1 format written with no frame before it, or at the same size, is
    // exempt: its format written at the fast clock serves a long exposure (#2417).
    static constexpr long kSlowClockAboveUs{100'000};

    static CameraInfo default_camera() {
        CameraInfo info;
        info.camera_id = 17;
        info.name = "Fake ZWO Camera";
        info.max_width = 16;
        info.max_height = 8;
        info.is_color = false;
        info.supported_bins = {1, 2, 4};
        info.supported_formats = {ImageType::Raw16, ImageType::Raw8, ImageType::Y8, ImageType::Rgb24};
        info.pixel_size_um = 3.76;
        info.has_st4_port = true;
        info.has_cooler = true;
        info.bit_depth = 16;
        info.is_usb3 = true;
        return info;
    }

    // Measured behaviour of one real camera (the rig's ASI533MC Pro and ASI120MM Mini, Raspberry Pi 5, SDK 1.41, direct
    // SDK probes with the service stopped on 2026-11-26 and 2026-11-29). apply_model() makes the fake answer with it;
    // without one the fake keeps its plain behaviour. Geometry (camera.max_width and friends) is left to the test.
    struct CameraModel {
        std::vector<ControlCaps> caps;  // the camera's own control list, replacing the fake's default one
        // Ready time = exposure + overhead: the overhead of the last row whose exposure_us the exposure reaches.
        std::vector<std::pair<long, std::chrono::milliseconds>> overhead;
        // The ASI120MM Mini free-runs once its format is written with a long exposure register: the first start
        // after such a write delivers a frame it began itself, this fraction of the exposure after the start.
        double early_frame_fraction{0.0};
        // ASIStopExposure during an exposure blocks: for an exposure of at least stop_long_from, stop_long; shorter,
        // or with stop_waits_exposure, the time left plus stop_extra (capped at stop_cap). Afterwards the status
        // reads Success: the frame is there.
        std::chrono::milliseconds stop_long_from{0};
        std::chrono::milliseconds stop_long{0};
        bool stop_waits_exposure{false};
        std::chrono::milliseconds stop_extra{0};
        std::chrono::milliseconds stop_cap{0};
        // A stop within this fraction of an exposure shorter than stop_long_from: blocks stop_early, then Failed.
        double stop_early_fraction{0.0};
        std::chrono::milliseconds stop_early{0};
        // Cooler, in degrees C per second and cooler power percent per degree below the ambient temperature (the
        // Temperature control's value when the model is applied).
        double cool_rate{0.0};
        double warm_rate{0.0};
        double power_per_degree{0.0};
    };

    // ASI533MC Pro (USB 3.0, cooled). Overhead: 1-10 ms -> 422-439 ms, 100 ms-1 s -> 381-396 ms, 2-5 s -> 693-701 ms
    // (1-2 s not measured). No early frame. Stop: 395 ms from 3 s and 10 s exposures; a 500 ms exposure 200-631 ms.
    // Cooler from 26.0 C to a 21 C target: -3.0 C in 60 s at up to 12 % power; off, +0.8 C in 30 s.
    static CameraModel asi533mc_pro() {
        CameraModel m;
        m.caps = {{ControlType::Gain, "Gain", "Gain", 0, 600, 200, true, true},
                  {ControlType::Exposure, "Exposure", "Exposure Time(us)", 32, 2'000'000'000L, 10'000, true, true},
                  {ControlType::Offset, "Offset", "offset", 0, 100, 1, false, true},
                  {ControlType::BandwidthOverload, "BandWidth", "The total data transfer rate percentage", 40, 100, 50,
                   true, true},
                  {ControlType::Temperature, "Temperature", "Sensor temperature(degrees Celsius)", -500, 1000, 20,
                   false, false},
                  {ControlType::CoolerPower, "CoolPowerPerc", "Cooler power percent", 0, 100, 0, false, false},
                  {ControlType::TargetTemperature, "TargetTemp", "Target temperature(cool camera only)", -40, 30, 0,
                   false, true},
                  {ControlType::CoolerOn, "CoolerOn", "turn on/off cooler(cool camera only)", 0, 1, 0, false, true}};
        m.overhead = {{0, std::chrono::milliseconds(425)},
                      {100'000, std::chrono::milliseconds(385)},
                      {2'000'000, std::chrono::milliseconds(700)}};
        m.stop_long_from = std::chrono::milliseconds(1000);
        m.stop_long = std::chrono::milliseconds(395);
        m.stop_extra = std::chrono::milliseconds(380);
        m.stop_cap = std::chrono::milliseconds(700);
        m.stop_early_fraction = 0.2;  // the rig's 10 % stop of a 500 ms exposure; 50 % gave Success
        m.stop_early = std::chrono::milliseconds(200);
        m.cool_rate = 0.05;
        m.warm_rate = 0.027;
        m.power_per_degree = 4.0;
        return m;
    }

    // ASI120MM Mini (USB 2.0, no cooler, ST4). Overhead: 1-10 ms -> 368-444 ms, 100 ms-2 s -> 511-512 ms. Early frame:
    // with the register at 2 s when the format was written, frames came 434-2340 ms after the start (0.39 is the
    // 780 ms one). Stop: waits out the exposure plus 470 ms (3 s exposure stopped at 10/50/90 %: 3171/1971/772 ms),
    // at most 2.58 s (10 s exposures).
    static CameraModel asi120mm_mini() {
        CameraModel m;
        m.caps = {{ControlType::Gain, "Gain", "Gain", 0, 100, 50, true, true},
                  {ControlType::Exposure, "Exposure", "Exposure Time(us)", 64, 2'000'000'000L, 14'000, true, true},
                  {ControlType::Offset, "Offset", "offset", 0, 20, 0, false, true},
                  {ControlType::BandwidthOverload, "BandWidth", "The total data transfer rate percentage", 40, 100, 50,
                   true, true},
                  {ControlType::Temperature, "Temperature", "Sensor temperature(degrees Celsius)", -500, 1000, 20,
                   false, false}};
        m.overhead = {{0, std::chrono::milliseconds(370)}, {100'000, std::chrono::milliseconds(511)}};
        m.early_frame_fraction = 0.39;
        m.stop_waits_exposure = true;
        m.stop_extra = std::chrono::milliseconds(470);
        m.stop_cap = std::chrono::milliseconds(2580);
        return m;
    }

    // Answers with @p model from now on, timed on @p clock (it also becomes exposure_clock). Call before the driver
    // starts.
    void apply_model(CameraModel model, util::TaskClock& clock) {
        std::lock_guard lock(mutex_);
        exposure_clock = &clock;
        model_clock_ = &clock;
        camera.has_cooler = std::any_of(model.caps.begin(), model.caps.end(),
                                        [](const ControlCaps& c) { return c.type == ControlType::CoolerOn; });
        ambient_c_ = static_cast<double>(controls_[ControlType::Temperature]) / 10.0;
        cooler_temp_c_ = ambient_c_;
        model_ = std::move(model);
    }

    // The camera the ConformU fake server serves (conformu_camera_factories.h): bins 1 to 4 listed under MaxBin 4 and a
    // sensor whose binned size is a multiple of eight wide and even high at each of them, so every bin and the full
    // frame at it is a frame the driver accepts (the default camera's 16 pixels leave 4 at bin 4, which the width
    // alignment refuses). default_camera() keeps its 16 x 8 sensor: the unit cases pin its pixel patterns. USB 2.0, so
    // ConformU's binned exposures go through the #2850 clock rule (kSlowClockAboveUs).
    static CameraInfo conformu_camera() {
        CameraInfo info = default_camera();
        info.max_width = 192;
        info.max_height = 96;
        info.is_usb3 = false;
        info.supported_bins = {1, 2, 3, 4};
        return info;
    }

    // The TargetTemperature control's range in degrees C, the cooled ASI range (the control is in whole degrees).
    static constexpr long kTargetTemperatureMin{-40};
    static constexpr long kTargetTemperatureMax{30};

    void hold_download() {
        std::lock_guard lock(download_mutex_);
        download_held_ = true;
        download_entered_ = false;
    }

    void release_download() {
        {
            std::lock_guard lock(download_mutex_);
            download_held_ = false;
        }
        download_cv_.notify_all();
    }

    bool wait_for_download(std::chrono::milliseconds timeout) {
        std::unique_lock lock(download_mutex_);
        return download_cv_.wait_for(lock, timeout, [this] { return download_entered_; });
    }

    // The Exposure register at each USB Limit write, in order (the SDK paces USB from the clock it sets).
    std::vector<long> exposure_at_bandwidth_writes() const {
        std::lock_guard lock(mutex_);
        return exposure_at_bandwidth_writes_;
    }

    // The last value written to a control (the exposure register in microseconds, for one); 0 when none was.
    // A lookup, not operator[], so reading a control never adds an entry to the fake.
    long control_value(ControlType type) {
        std::lock_guard lock(mutex_);
        const auto it = controls_.find(type);
        return it == controls_.end() ? 0 : it->second;
    }

    int call_count(const std::string& name) const {
        std::lock_guard lock(mutex_);
        const auto it = calls_.find(name);
        return it == calls_.end() ? 0 : it->second;
    }

    bool wait_for_call_count(const std::string& name, int count, std::chrono::milliseconds timeout) const {
        std::unique_lock lock(mutex_);
        return calls_cv_.wait_for(lock, timeout, [&] {
            const auto it = calls_.find(name);
            return it != calls_.end() && it->second >= count;
        });
    }

    void script_exposure_status(std::vector<ExposureStatus> statuses) {
        std::lock_guard lock(mutex_);
        status_script_.assign(statuses.begin(), statuses.end());
    }

    void set_exposure_status_error(std::string message) {
        std::lock_guard lock(mutex_);
        exposure_status_error_ = std::move(message);
    }

    void set_exposure_status(ExposureStatus status) {
        std::lock_guard lock(mutex_);
        status_ = status;
    }

    /// Issue #2414 (needs exposure_clock): the next starts' frames are ready this long after their start, in start
    /// order, instead of after the exposure: a camera that delivers a frame it began itself before the start (the
    /// ASI120MM Mini started inside ~0.3 s of the previous download).
    void script_frame_ready_after(std::vector<std::chrono::nanoseconds> delays) {
        std::lock_guard lock(mutex_);
        ready_after_script_.assign(delays.begin(), delays.end());
    }

    /// Clock time of every start_exposure call, in call order (empty without usb2_settle_clock).
    std::vector<util::TaskClock::clock::time_point> start_times() const {
        std::lock_guard lock(mutex_);
        return start_times_;
    }

    /// Holders of the table's open for @p camera_id (the camera driver and the dew heater each hold one).
    std::size_t holders(int camera_id) const { return table_.open_count(camera_id); }

    int open_count() const {
        std::lock_guard lock(mutex_);
        return static_cast<int>(open_ids_.size());
    }

    /// Replaces the attached units (SDK id -> serial; "" is a camera that reports none).
    void set_units(std::map<int, std::string> units) {
        std::lock_guard lock(mutex_);
        units_ = std::move(units);
    }

    /// The cable is back with these units: `removed` clears, and the handles opened before the pull are gone.
    void replug(std::map<int, std::string> units) {
        std::lock_guard lock(mutex_);
        units_ = std::move(units);
        open_ids_.clear();
        clock_wedged_ = false;  // the power cycle (#2850)
        removed = false;
        pulled = false;
    }

    /// Per-device calls that reached a unit (a raw_* body); one the table refused first is not counted.
    int unit_touches() const {
        std::lock_guard lock(mutex_);
        return unit_touches_;
    }

    /// Directions of the pulse_guide_off calls an open unit accepted, in call order.
    std::vector<GuideDirection> guide_offs() const {
        std::lock_guard lock(mutex_);
        return guide_offs_;
    }

    bool closed_during_download() const {
        std::lock_guard lock(download_mutex_);
        return closed_during_download_;
    }

    std::vector<CameraInfo> enumerate_cameras(std::vector<vendor::zwo::ZwoUnreadableSlot>* = nullptr) override {
        hit("enumerate_cameras");
        std::vector<CameraInfo> cameras;
        std::lock_guard lock(mutex_);
        for (const auto& [id, unit_serial] : listed_units_locked()) {
            cameras.push_back(camera);
            cameras.back().camera_id = id;
            cameras.back().slot_index = static_cast<int>(cameras.size()) - 1;  // the SDK slot, as the wrapper sets it
        }
        return cameras;
    }

    std::vector<vendor::zwo::ZwoEnumeratedCamera> enumerate_identified_cameras(
        const std::string& only_model_name, std::vector<vendor::zwo::ZwoUnreadableSlot>* unreadable) override {
        hit("enumerate_identified_cameras");
        if (unreadable != nullptr) *unreadable = unreadable_slots;
        if (!only_model_name.empty() && only_model_name != camera.name) return {};
        std::vector<vendor::zwo::ZwoEnumeratedCamera> found;
        std::lock_guard lock(mutex_);
        for (const auto& [id, unit_serial] : listed_units_locked()) {
            found.push_back({static_cast<int>(found.size()), id, camera.name, unit_serial});
        }
        return found;
    }

    bool get_camera_info_by_id(int camera_id, CameraInfo& info) override {
        hit("get_camera_info_by_id");
        if (fail_camera_info_by_id) return false;
        const auto unchecked = table_.lock_unchecked();
        std::lock_guard lock(mutex_);
        const auto units = listed_units_locked();
        const auto unit = units.find(camera_id);
        if (unit == units.end()) return false;
        require_open_locked(camera_id);
        info = camera;
        info.camera_id = camera_id;
        info.slot_index = static_cast<int>(std::distance(units.begin(), unit));
        return true;
    }

    bool get_camera_info_by_index(int camera_index, CameraInfo& info) override {
        hit("get_camera_info_by_index");
        const auto unchecked = table_.lock_unchecked();
        std::lock_guard lock(mutex_);
        const auto units = listed_units_locked();
        if (camera_index < 0 || camera_index >= static_cast<int>(units.size())) return false;
        info = camera;
        info.camera_id = std::next(units.begin(), camera_index)->first;
        info.slot_index = camera_index;
        return true;
    }

    vendor::zwo::SharedOpenTable::Opened open_camera_link(int camera_id) override { return table_.open(camera_id); }

    void close_camera_link(int camera_id, std::uint64_t link) override { table_.close(camera_id, link); }

    void with_link(int camera_id, std::uint64_t link, const std::function<void()>& fn) override {
        table_.with_link(camera_id, link, fn);
    }

    std::vector<ControlCaps> raw_get_control_caps(int camera_id) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
        if (model_) return model_->caps;
        std::vector<ControlCaps> caps = {
            {ControlType::Exposure, "Exposure", "Exposure time", exposure_min_us, 3'600'000'000L, 100'000, false, true},
            {ControlType::Gain, "Gain", "Gain", 0, 500, 100, false, true},
            {ControlType::Offset, "Offset", "Offset", 0, 100, 10, false, true},
            {ControlType::Temperature, "Temperature", "Temperature", -500, 500, 0, false, false},
            {ControlType::CoolerOn, "Cooler", "Cooler", 0, 1, 0, false, true},
            {ControlType::CoolerPower, "Cooler Power", "Cooler power", 0, 100, 0, false, false},
            {ControlType::TargetTemperature, "Target Temperature", "Target temperature", kTargetTemperatureMin,
             kTargetTemperatureMax, 0, false, true},
            {ControlType::HighSpeedMode, "High Speed", "High speed", 0, 1, 0, false, true},
            {ControlType::AntiDewHeater, "Anti Dew", "Anti-dew heater", 0, 100, 0, false, true}};
        if (!report_cooler_controls) {
            std::erase_if(caps, [](const ControlCaps& c) {
                return c.type == ControlType::CoolerOn || c.type == ControlType::CoolerPower;
            });
        }
        if (bandwidth_caps) caps.push_back(*bandwidth_caps);
        return caps;
    }

    bool raw_get_control_value(int camera_id, ControlType type, long& value, bool& is_auto) {
        std::lock_guard lock(mutex_);
        last_read_generic_ = false;
        if (pulled && open_ids_.count(camera_id) != 0) {
            ++unit_touches_;
            last_read_generic_ = true;
            return false;  // the wrapper answers a generic code on this read as not readable
        }
        require_open_locked(camera_id);
        advance_cooler_locked();
        value = controls_[type];
        if (type == ControlType::Temperature && temperature_reads_since_open_++ < zero_temperature_reads_after_open) {
            value = 0;
        }
        is_auto = false;
        if (type == ControlType::AntiDewHeater && fail_heater_read) {
            last_read_generic_ = true;
            return false;
        }
        if (type == ControlType::BandwidthOverload) {
            if (fail_bandwidth_read) return false;
            value = bandwidth_readback.value_or(value);
            is_auto = bandwidth_auto_readback || bandwidth_auto_;
        }
        return true;
    }

    void raw_set_control_value(int camera_id, ControlType type, long value, bool is_auto) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
        if (type == ControlType::Exposure && fail_exposure_register_write) {
            fail_exposure_register_write = false;
            throw AlpacaException("scripted exposure-register failure", AlpacaError::DriverException);
        }
        if (type == ControlType::BandwidthOverload) {
            if (fail_bandwidth_write || !bandwidth_caps || !bandwidth_caps->is_writable ||
                value < bandwidth_caps->min_value || value > bandwidth_caps->max_value) {
                throw AlpacaException("scripted USB bandwidth write failure", AlpacaError::DriverException);
            }
            ++calls_["set_bandwidth"];
            bandwidth_auto_ = is_auto;
            const auto exposure = controls_.find(ControlType::Exposure);
            exposure_at_bandwidth_writes_.push_back(exposure == controls_.end() ? 0 : exposure->second);
        }
        // The SDK clamps a set point outside the control's range and returns success (ASICamera2.h:443); the fake
        // refuses it as the harsher answer (decision 0015 rule 4), so a driver that skips its own caps check fails.
        if (type == ControlType::TargetTemperature &&
            (value < kTargetTemperatureMin || value > kTargetTemperatureMax)) {
            throw AlpacaException("fake: TargetTemperature outside the control's range", AlpacaError::InvalidValue);
        }
        if (type == ControlType::CoolerOn || type == ControlType::TargetTemperature) advance_cooler_locked();
        controls_[type] = value;
    }

    ROIDescription raw_get_roi_format(int camera_id) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
        return roi_readback_override.value_or(roi_);
    }

    void raw_set_roi_format(int camera_id, int width, int height, int bin, ImageType type) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
        resized_after_frame_ = frame_delivered_ && (width != roi_.width || height != roi_.height);
        roi_ = {width, height, bin, type};
        if (exposure_register_locked() <= kSlowClockAboveUs) long_stopped_ = false;
        // ASISetROIFormat centres the ROI on the sensor; the caller sets the start position again after it.
        start_pos_ = {(camera.max_width / bin - width) / 2, (camera.max_height / bin - height) / 2};
        format_at_slow_clock_ = exposure_register_locked() > kSlowClockAboveUs;
        const auto exposure = controls_.find(ControlType::Exposure);
        long_format_pending_ =
            model_ && model_->early_frame_fraction > 0.0 && exposure != controls_.end() && exposure->second > 100'000;
    }

    StartPosition raw_get_start_pos(int camera_id) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
        return start_readback_override.value_or(start_pos_);
    }

    void raw_set_start_pos(int camera_id, int start_x, int start_y) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
        start_pos_ = {start_x, start_y};
    }

    void raw_start_exposure(int camera_id, bool is_dark) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
        if (fail_exposure_start) {
            fail_exposure_start = false;
            throw AlpacaException("scripted exposure-trigger failure", AlpacaError::DriverException);
        }
        last_start_dark = is_dark;
        status_ = auto_complete_exposure ? ExposureStatus::Success : ExposureStatus::Working;
        ready_at_.reset();
        if (auto_complete_exposure && exposure_clock != nullptr) {
            const auto exposure = controls_.find(ControlType::Exposure);
            std::chrono::nanoseconds ready_after =
                std::chrono::microseconds(exposure == controls_.end() ? 0 : exposure->second);
            if (model_) {
                const long exposure_us = exposure == controls_.end() ? 0 : exposure->second;
                ready_after += overhead_locked(exposure_us);
                if (long_format_pending_) {
                    ready_after = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::microseconds(exposure_us) * model_->early_frame_fraction);
                }
            }
            long_format_pending_ = false;
            if (!ready_after_script_.empty()) {
                ready_after = ready_after_script_.front();
                ready_after_script_.pop_front();
            } else if (stale_after_long_stop && long_stopped_ && exposure_register_locked() > kSlowClockAboveUs) {
                ready_after -= kStaleAfterStopEarly;
            }
            status_ = ExposureStatus::Working;
            started_at_ = exposure_clock->now();
            ready_at_ = exposure_clock->now() + ready_after;
        }
        if (fail_every_exposure) status_ = ExposureStatus::Failed;
        if (!camera.is_usb3) {
            const bool snap_at_slow_clock = exposure_register_locked() > kSlowClockAboveUs;
            const bool clock_bound_format = roi_.bin > 1 || resized_after_frame_;
            if (clock_bound_format && snap_at_slow_clock != format_at_slow_clock_) clock_wedged_ = true;
            if (clock_wedged_) status_ = ExposureStatus::Failed;
        }
        if (usb2_settle_clock != nullptr) {
            const auto now = usb2_settle_clock->now();
            start_times_.push_back(now);
            const auto exposure = controls_.find(ControlType::Exposure);
            const bool long_exposure = exposure != controls_.end() && exposure->second > kUsb2FailMinExposureUs;
            if (!camera.is_usb3 && long_exposure && last_download_time_.has_value() &&
                now - *last_download_time_ < kUsb2FailWindow) {
                status_ = ExposureStatus::Failed;
            }
        }
        if (status_ == ExposureStatus::Success && status_script_.empty()) {
            const auto exposure = controls_.find(ControlType::Exposure);
            if (exposure != controls_.end() &&
                exposure->second > kEarlyFrameToleranceUs + exposure->second / kEarlyFrameToleranceDivisor) {
                exposure_status_error_ =
                    "FakeZWOSDK misuse: a " + std::to_string(exposure->second) +
                    " us exposure completed at once with no exposure_clock; the driver refuses such a frame as stale "
                    "(#2414). Set exposure_clock";
            }
        }
    }

    void raw_stop_exposure(int camera_id) {
        if (inside_stop) inside_stop(camera_id);
        std::chrono::nanoseconds block{0};
        bool early = false;
        if (model_) {
            std::lock_guard lock(mutex_);
            require_open_locked(camera_id);
            if (status_ == ExposureStatus::Working && ready_at_) block = stop_block_locked(early);
        }
        if (block.count() > 0) {
            model_clock_->sleep_for(block);  // outside mutex_: the SDK call blocks, the fake does not
            {
                std::lock_guard lock(mutex_);
                require_open_locked(camera_id);
                // The frame is there (rig, #2721 probe), except after an early stop (see KNOWN PARITY GAPS).
                status_ = early ? ExposureStatus::Failed : ExposureStatus::Success;
                ready_at_.reset();
            }
            if (stop_releases_download) release_download();
            return;
        }
        {
            std::lock_guard lock(mutex_);
            require_open_locked(camera_id);
            if (status_ == ExposureStatus::Working && exposure_register_locked() > kSlowClockAboveUs) {
                long_stopped_ = true;
            }
            status_ = ExposureStatus::Idle;
            ready_at_.reset();
        }
        if (stop_releases_download) release_download();
    }

    ExposureStatus raw_get_exposure_status(int camera_id) {
        std::lock_guard lock(mutex_);
        if (removed || pulled) {
            ++unit_touches_;
            return ExposureStatus::Failed;
        }
        require_open_locked(camera_id);
        if (!exposure_status_error_.empty()) {
            const auto message = std::exchange(exposure_status_error_, {});
            throw AlpacaException(message, AlpacaError::DriverException);
        }
        if (!status_script_.empty()) {
            const auto status = status_script_.front();
            status_script_.pop_front();
            return status;
        }
        if (status_ == ExposureStatus::Working && ready_at_.has_value() && exposure_clock->now() >= *ready_at_) {
            status_ = ExposureStatus::Success;
            ready_at_.reset();
        }
        return status_;
    }

    void raw_get_data_after_exposure(int camera_id, std::uint8_t* buffer, long buffer_size) {
        {
            std::unique_lock lock(download_mutex_);
            {
                std::lock_guard sdk_lock(mutex_);
                require_open_locked(camera_id);
            }
            download_entered_ = true;
            download_in_progress_ = true;
            download_cv_.notify_all();
            download_cv_.wait(lock, [this] { return !download_held_; });
        }
        std::string error;
        {
            std::lock_guard lock(mutex_);
            error = download_error;
            if (error.empty()) {
                const auto copy_size = std::min(static_cast<std::size_t>(buffer_size), frame_bytes.size());
                if (copy_size > 0) std::memcpy(buffer, frame_bytes.data(), copy_size);
                frame_delivered_ = true;
            }
        }
        {
            std::lock_guard lock(download_mutex_);
            download_in_progress_ = false;
        }
        if (!error.empty()) throw AlpacaException(error, AlpacaError::DriverException);
        if (usb2_settle_clock != nullptr) {
            const auto now = usb2_settle_clock->now();
            std::lock_guard lock(mutex_);
            last_download_time_ = now;
        }
    }

    void raw_pulse_guide_on(int camera_id, GuideDirection) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
    }

    void raw_pulse_guide_off(int camera_id, GuideDirection direction) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
        if (refuse_pulse_offs > 0) {
            --refuse_pulse_offs;
            throw AlpacaException("ASIPulseGuideOff: ASI_ERROR_GENERAL_ERROR", AlpacaError::DriverException);
        }
        guide_offs_.push_back(direction);
    }

    std::string raw_get_serial_number(int camera_id) {
        std::lock_guard lock(mutex_);
        require_open_locked(camera_id);
        const std::string unit_serial = units_locked().at(camera_id);
        if (unit_serial.empty()) throw AlpacaException("fake ZWO camera has no serial", AlpacaError::DriverException);
        return unit_serial;
    }

    // The per-device interface: each runs its raw_* body under the caller's link (hit() first, so a before_call hook
    // never holds the table's mutex).
    std::vector<ControlCaps> get_control_caps(int camera_id) override {
        hit("get_control_caps");
        return table_.call(camera_id, [&] { return raw_get_control_caps(camera_id); });
    }
    // As the wrapper: the enumeration is checked after a not-readable answer that a generic code gave (a pulled
    // camera, fail_heater_read), not after one for a control the camera cannot read (fail_bandwidth_read).
    bool get_control_value(int camera_id, ControlType type, long& value, bool& is_auto) override {
        hit("get_control_value");
        return table_.call(
            camera_id, [&] { return raw_get_control_value(camera_id, type, value, is_auto); },
            [this](bool read) { return !read && last_read_generic_; });
    }
    void set_control_value(int camera_id, ControlType type, long value, bool is_auto) override {
        hit("set_control_value");
        table_.call(camera_id, [&] { raw_set_control_value(camera_id, type, value, is_auto); });
    }
    ROIDescription get_roi_format(int camera_id) override {
        hit("get_roi_format");
        return table_.call(camera_id, [&] { return raw_get_roi_format(camera_id); });
    }
    void set_roi_format(int camera_id, int width, int height, int bin, ImageType type) override {
        hit("set_roi_format");
        table_.call(camera_id, [&] { raw_set_roi_format(camera_id, width, height, bin, type); });
    }
    StartPosition get_start_pos(int camera_id) override {
        hit("get_start_pos");
        return table_.call(camera_id, [&] { return raw_get_start_pos(camera_id); });
    }
    void set_start_pos(int camera_id, int start_x, int start_y) override {
        hit("set_start_pos");
        table_.call(camera_id, [&] { raw_set_start_pos(camera_id, start_x, start_y); });
    }
    void start_exposure(int camera_id, bool is_dark) override {
        hit("start_exposure");
        table_.call(camera_id, [&] { raw_start_exposure(camera_id, is_dark); });
    }
    void stop_exposure(int camera_id) override {
        hit("stop_exposure");
        table_.call_exclusive(camera_id, [&] { raw_stop_exposure(camera_id); });
    }
    ExposureStatus get_exposure_status(int camera_id) override {
        hit("get_exposure_status");
        return table_.call(
            camera_id, [&] { return raw_get_exposure_status(camera_id); },
            [](ExposureStatus status) { return status == ExposureStatus::Failed; });
    }
    void get_data_after_exposure(int camera_id, std::uint8_t* buffer, long buffer_size) override {
        hit("get_data_after_exposure");
        table_.call_unserialised(camera_id, [&] { raw_get_data_after_exposure(camera_id, buffer, buffer_size); });
    }
    void pulse_guide_on(int camera_id, GuideDirection direction) override {
        hit("pulse_guide_on");
        table_.call(camera_id, [&] { raw_pulse_guide_on(camera_id, direction); });
    }
    void pulse_guide_off(int camera_id, GuideDirection direction) override {
        // Counted after the raw body, so a waiter on the count sees the direction in guide_offs().
        if (before_call) before_call("pulse_guide_off");
        try {
            table_.call(camera_id, [&] { raw_pulse_guide_off(camera_id, direction); });
        } catch (...) {
            count_call("pulse_guide_off");
            throw;
        }
        count_call("pulse_guide_off");
    }
    std::string get_serial_number(int camera_id) override {
        hit("get_serial_number");
        return table_.call(camera_id, [&] { return raw_get_serial_number(camera_id); });
    }

    std::string get_sdk_version() override {
        hit("get_sdk_version");
        return sdk_version;
    }

private:
    void hit(const std::string& name) {
        if (before_call) before_call(name);
        count_call(name);
    }

    void count_call(const std::string& name) {
        std::lock_guard lock(mutex_);
        ++calls_[name];
        calls_cv_.notify_all();
    }

    std::map<int, std::string> units_locked() const {
        return units_.value_or(std::map<int, std::string>{{camera.camera_id, serial}});
    }

    // The units the SDK enumerates: none once the cable is pulled.
    std::map<int, std::string> listed_units_locked() const {
        return pulled ? std::map<int, std::string>{} : units_locked();
    }

    // The table's real open (ASIOpenCamera, then ASIInitCamera) and close. An id that is not attached is
    // InvalidValue on the open (the wrapper's ASIOpenCamera mapping).
    void real_open(int camera_id) {
        hit("open_camera");
        {
            std::lock_guard lock(mutex_);
            if (removed || listed_units_locked().count(camera_id) == 0) {
                throw AlpacaException("fake ZWO camera id not attached", AlpacaError::InvalidValue);
            }
        }
        if (fail_open) throw AlpacaException("scripted open failure", AlpacaError::DriverException);
        {
            std::lock_guard lock(mutex_);
            open_ids_.insert(camera_id);
            last_download_time_.reset();  // a reopened camera has no download behind it
            temperature_reads_since_open_ = 0;
        }
        hit("init_camera");
    }

    void real_close(int camera_id) {
        hit("close_camera");
        {
            std::lock_guard lock(download_mutex_);
            closed_during_download_ = closed_during_download_ || download_in_progress_;
        }
        std::lock_guard lock(mutex_);
        if (open_ids_.erase(camera_id) == 0) {
            throw AlpacaException("fake ZWO camera is not open", AlpacaError::DriverException);
        }
        if (removed || pulled) throw AlpacaException("fake ZWO camera removed", AlpacaError::NotConnected);
        if (fail_close) throw AlpacaException("scripted close failure", AlpacaError::DriverException);
    }

    long exposure_register_locked() const {
        const auto it = controls_.find(ControlType::Exposure);
        return it == controls_.end() ? 0 : it->second;
    }

    // An id that is no longer attached answers ASI_ERROR_INVALID_ID, which the wrapper maps to NotConnected on a
    // per-device call, as it does ASI_ERROR_CAMERA_REMOVED.
    void require_open_locked(int camera_id) const {
        ++unit_touches_;
        if (units_locked().count(camera_id) == 0) {
            throw AlpacaException("fake ZWO camera id not attached", AlpacaError::NotConnected);
        }
        if (open_ids_.count(camera_id) == 0) {
            throw AlpacaException("fake ZWO operation requires an open camera", AlpacaError::DriverException);
        }
        if (removed) {
            throw AlpacaException("fake ZWO camera removed", AlpacaError::NotConnected);
        }
        if (pulled) {
            throw AlpacaException("fake ZWO camera: ASI_ERROR_GENERAL_ERROR", AlpacaError::DriverException);
        }
    }

    mutable std::mutex mutex_;
    mutable std::mutex download_mutex_;
    std::condition_variable download_cv_;
    std::map<std::string, int> calls_;
    mutable std::condition_variable calls_cv_;
    std::chrono::nanoseconds overhead_locked(long exposure_us) const {
        std::chrono::milliseconds overhead{0};
        for (const auto& [from_us, ms] : model_->overhead) {
            if (exposure_us >= from_us) overhead = ms;
        }
        return overhead;
    }

    std::chrono::nanoseconds stop_block_locked(bool& early) const {
        const auto exposure = std::chrono::microseconds(
            controls_.count(ControlType::Exposure) != 0 ? controls_.at(ControlType::Exposure) : 0);
        const auto elapsed = model_clock_->now() - *started_at_;
        const auto left = std::max(std::chrono::nanoseconds(0), exposure - elapsed);
        if (!model_->stop_waits_exposure && exposure >= model_->stop_long_from) return model_->stop_long;
        if (model_->stop_early_fraction > 0.0 &&
            std::chrono::duration<double>(elapsed) <
                std::chrono::duration<double>(exposure) * model_->stop_early_fraction) {
            early = true;
            return model_->stop_early;
        }
        return std::min<std::chrono::nanoseconds>(left + model_->stop_extra, model_->stop_cap);
    }

    // Moves the sensor temperature (tenths of a degree, as the SDK reports it) and the cooler power on the
    // exposure clock: toward the target at cool_rate while the cooler is on, back toward ambient at warm_rate off.
    void advance_cooler_locked() {
        if (!model_ || model_->cool_rate <= 0.0) return;
        const auto now = model_clock_->now();
        const double dt = cooler_at_ ? std::chrono::duration<double>(now - *cooler_at_).count() : 0.0;
        cooler_at_ = now;
        // Kept as a double: rounding the stored tenths on every read threw away each step under 0.05 C.
        double temp = cooler_temp_c_;
        const bool on = controls_[ControlType::CoolerOn] != 0;
        const double goal = on ? static_cast<double>(controls_[ControlType::TargetTemperature]) : ambient_c_;
        const double step = (on ? model_->cool_rate : model_->warm_rate) * dt;
        temp = temp > goal ? std::max(goal, temp - step) : std::min(goal, temp + step);
        cooler_temp_c_ = temp;
        controls_[ControlType::Temperature] = std::lround(temp * 10.0);
        controls_[ControlType::CoolerPower] =
            on ? std::lround(std::clamp((ambient_c_ - temp) * model_->power_per_degree, 0.0, 100.0)) : 0;
    }

    std::optional<CameraModel> model_;
    util::TaskClock* model_clock_{nullptr};
    double ambient_c_{15.0};
    double cooler_temp_c_{15.0};  // the modelled sensor temperature, unrounded
    std::optional<util::TaskClock::clock::time_point> cooler_at_;
    std::optional<util::TaskClock::clock::time_point> started_at_;
    bool long_format_pending_{false};  // ASI120 model: the format was written at a long register
    // Non-zero so a default connect+read takes the plain path; 0 is the #722 placeholder.
    std::map<ControlType, long> controls_{{ControlType::Temperature, 150}};
    bool bandwidth_auto_{false};
    std::vector<long> exposure_at_bandwidth_writes_;
    ROIDescription roi_{};
    bool format_at_slow_clock_{false};  // the exposure register was above kSlowClockAboveUs at the last format write
    bool clock_wedged_{false};          // #2850: every exposure fails until replug()
    bool frame_delivered_{false};       // a frame was downloaded since the fake was built
    bool resized_after_frame_{false};   // the last format write changed the frame size after a delivered frame
    StartPosition start_pos_{};
    ExposureStatus status_{ExposureStatus::Idle};
    std::deque<ExposureStatus> status_script_;
    std::deque<std::chrono::nanoseconds> ready_after_script_;
    // When the exposure an auto-completing start began on exposure_clock turns Success.
    std::optional<util::TaskClock::clock::time_point> ready_at_;
    bool long_stopped_{false};  // #2912: a long exposure was stopped and no fast-clock format write followed
    std::string exposure_status_error_;
    std::vector<util::TaskClock::clock::time_point> start_times_;
    std::optional<util::TaskClock::clock::time_point> last_download_time_;
    std::optional<std::map<int, std::string>> units_;
    std::vector<GuideDirection> guide_offs_;
    std::set<int> open_ids_;
    mutable int unit_touches_{0};
    int temperature_reads_since_open_{0};
    // Whether the last not-readable control answer came from a generic code; written and read under the table's
    // mutex (in one call()), so no other call sees it between the two.
    bool last_read_generic_{false};
    bool download_held_{false};
    bool download_entered_{false};
    bool download_in_progress_{false};
    bool closed_during_download_{false};
    vendor::zwo::SharedOpenTable table_{vendor::zwo::SharedOpenTable::Ops{
        [this](int id) { real_open(id); },
        [this](int id) { real_close(id); },
        [this](int id) { return raw_get_serial_number(id); },
        [this](int id) {
            count_call("listed");  // under the table's mutex: no before_call hook
            std::lock_guard lock(mutex_);
            return listed_units_locked().count(id) != 0;
        },
    }};
};

// Scripted ZWODewHeaterSdk for the dew heater switch. Thread-safe: the driver
// calls the SDK without its own lock, so the stress registration reaches this
// fake from several threads. Setup fields (cameras, heater_by_id,
// serial_by_id) are written before the driver exists and only read after; the
// rest is atomic or behind call_mutex_. No method blocks except the explicit delays:
// open_delay_ms holds open_camera_link(), read_delay_ms a get_control_value() and write_delay_ms
// a set_control_value() in flight (getters-never-wait tests). The *_entered flags and `busy`
// are polled from another thread; close_camera_link() sets closed_while_busy when a delayed call is
// still in flight. Opens and links go through a SharedOpenTable: the caps, value and serial calls are checked
// against the caller's link before the fake is touched (DriverException outside with_link(), NotConnected on a
// closed link). KNOWN PARITY GAPS: the call bodies run outside the table, so they are not serialised and a loss
// code retires nothing (the shared-open cases wrap FakeZWOSDK in ZWOSdkDewHeaterSdk for that).
class FakeDewHeaterSdk final : public vendor::zwo::ZWODewHeaterSdk {
public:
    std::atomic<int> reads{0};
    std::atomic<bool> fail_reads{false};
    std::atomic<int> last_read_id{-1};
    std::atomic<int> enumerations{0};
    std::atomic<int> serial_reads{0};
    std::atomic<long> heater{40};
    std::atomic<int> open_delay_ms{0};
    std::atomic<int> read_delay_ms{0};
    std::atomic<int> write_delay_ms{0};
    std::atomic<bool> open_entered{false};
    std::atomic<bool> read_entered{false};
    std::atomic<bool> write_entered{false};
    std::atomic<int> busy{0};
    std::atomic<bool> closed_while_busy{false};

    std::vector<vendor::zwo::ZWOCameraInfo> cameras;
    // Per SDK id; an id absent from a non-empty map has no heater / reads "FAKE1".
    std::map<int, bool> heater_by_id;
    std::map<int, std::string> serial_by_id;
    // A missing value fails the by-id read. An empty string is a successful read with no name.
    std::optional<std::string> info_name;
    // The heater control's IsWritable.
    bool heater_writable{true};
    // The slots enumerate_cameras_reporting_unreadable() reports it could not read.
    std::vector<vendor::zwo::ZwoUnreadableSlot> unreadable;
    // Null by default. Called first in every per-camera call with its name ("open", "close", "caps", "read", "write",
    // "serial"); a hook that throws fails that call, after the table checked the caller's link. Set it before the
    // driver calls in; it runs on the calling thread.
    std::function<void(const std::string&)> before_call;

    /// Every camera id any per-camera call (info, open, init, close, caps,
    /// value read, serial) was made with.
    std::set<int> touched_ids() const {
        std::lock_guard<std::mutex> lock(call_mutex_);
        return touched_;
    }

    std::vector<vendor::zwo::ZWOCameraInfo> enumerate_cameras() override {
        ++enumerations;
        return cameras;
    }
    std::vector<vendor::zwo::ZWOCameraInfo> enumerate_cameras_reporting_unreadable(
        std::vector<vendor::zwo::ZwoUnreadableSlot>* slots) override {
        if (slots != nullptr) *slots = unreadable;
        return ZWODewHeaterSdk::enumerate_cameras_reporting_unreadable(slots);
    }
    bool get_camera_info_by_id(int id, vendor::zwo::ZWOCameraInfo& info) override {
        touch(id);
        if (!info_name) return false;
        info.camera_id = id;
        info.name = *info_name;
        return true;
    }
    vendor::zwo::SharedOpenTable::Opened open_camera_link(int id) override {
        const InFlight in_flight(*this, open_delay_ms, open_entered);
        touch(id);
        hook("open");
        return table_.open(id);
    }
    void close_camera_link(int id, std::uint64_t link) override {
        if (busy.load() > 0) closed_while_busy = true;
        touch(id);
        table_.close(id, link);
        hook("close");
    }
    void with_link(int id, std::uint64_t link, const std::function<void()>& fn) override {
        table_.with_link(id, link, fn);
    }
    std::vector<vendor::zwo::ZWOControlCaps> get_control_caps(int id) override {
        table_.call(id, [] {});
        touch(id);
        hook("caps");
        if (!heater_by_id.empty()) {
            const auto it = heater_by_id.find(id);
            if (it == heater_by_id.end() || !it->second) {
                return {};
            }
        }
        vendor::zwo::ZWOControlCaps cap;
        cap.type = vendor::zwo::ZWOControlType::AntiDewHeater;
        cap.max_value = 100;
        cap.is_writable = heater_writable;
        return {cap};
    }
    bool get_control_value(int id, vendor::zwo::ZWOControlType, long& value, bool& is_auto) override {
        table_.call(id, [] {});
        const InFlight in_flight(*this, read_delay_ms, read_entered);
        touch(id);
        ++reads;
        last_read_id = id;
        hook("read");
        if (fail_reads) {
            return false;
        }
        value = heater;
        is_auto = false;
        return true;
    }
    void set_control_value(int id, vendor::zwo::ZWOControlType, long value, bool) override {
        table_.call(id, [] {});
        const InFlight in_flight(*this, write_delay_ms, write_entered);
        touch(id);
        hook("write");
        heater = value;
    }
    std::string get_serial_number(int id) override {
        table_.call(id, [] {});
        touch(id);
        ++serial_reads;
        hook("serial");
        const auto it = serial_by_id.find(id);
        return it == serial_by_id.end() ? "FAKE1" : it->second;
    }

private:
    // Marks a call in flight for its whole duration, sleeping `delay_ms` first.
    struct InFlight {
        InFlight(FakeDewHeaterSdk& fake, const std::atomic<int>& delay_ms, std::atomic<bool>& entered) : fake_(fake) {
            ++fake_.busy;
            entered = true;
            if (delay_ms.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms.load()));
        }
        ~InFlight() { --fake_.busy; }
        InFlight(const InFlight&) = delete;
        InFlight& operator=(const InFlight&) = delete;
        FakeDewHeaterSdk& fake_;
    };

    void touch(int id) {
        std::lock_guard<std::mutex> lock(call_mutex_);
        touched_.insert(id);
    }
    void hook(const std::string& call) const {
        if (before_call) before_call(call);
    }

    mutable std::mutex call_mutex_;
    std::set<int> touched_;
    vendor::zwo::SharedOpenTable table_{vendor::zwo::SharedOpenTable::Ops{
        [](int) {},
        [](int) {},
        [this](int id) {
            const auto it = serial_by_id.find(id);
            return it == serial_by_id.end() ? std::string("FAKE1") : it->second;
        },
    }};
};

}  // namespace alpacacore::test
