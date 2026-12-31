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

#include <alpacacore/vendor/playerone/playerone_sdk_wrapper.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_timed_completion.h"

namespace alpacacore::test {

// KNOWN PARITY GAPS: one fully modelled camera. add_listed_camera() adds more
// that enumerate, open (ref-counted per id, like the wrapper's usage_ count),
// probe their own caps and keep their own heater/fan values, but cannot expose; no
// hot-plug enumeration; image-ready is immediate unless set_timing_clock() times the
// exposure (#2693); set_image_size/start/bin
// model the state changes but not additional model-specific SDK alignment.
// set_id_forgotten() forgets every camera at once (the SDK forgets only the pulled
// one) and leaves the enumeration listing it; a relink must clear it first (#3639).
// hold_image_data intentionally ignores the SDK timeout to model a late return
// and is always released by explicit test release or stop_exposure(). The SDK
// returns only success/timeout, not an actual byte count, so a partial successful
// write cannot be detected by the driver or faithfully represented here.
//
// stop_exposure() discards the frame, as POAStopExposure does on hardware
// (issue #1023, Ceres 462M, SDK 3.10.0): the camera is back in STATE_OPENED at
// once, POAImageReady never turns true and POAGetImageData fails with
// POA_ERROR_OPERATION_FAILED. A download already blocked inside
// POAGetImageData when the stop lands was not observed on hardware; the fake
// fails it the same way, the harsher of the two possible answers.
class FakePlayerOneSDK final : public vendor::playerone::PlayerOneSDK {
public:
    using CameraInfo = vendor::playerone::PlayerOneCameraInfo;
    using ConfigCaps = vendor::playerone::PlayerOneConfigCaps;
    using ImageFormat = vendor::playerone::PlayerOneImageFormat;

    FakePlayerOneSDK() {
        camera_.index = 0;
        camera_.camera_id = 17;
        camera_.name = "Fake Player One Camera";
        camera_.sensor_model = "FakeSensor";
        camera_.serial_number = "fake-17";
        camera_.max_width = 16;
        camera_.max_height = 8;
        camera_.bit_depth = 16;
        camera_.pixel_size_um = 2.9;  // POACameraProperties::pixelSize of a Ceres-M (IMX462); the SDK never reports 0
        camera_.supported_bins = {1, 2};
        camera_.supported_formats = {ImageFormat::Raw16, ImageFormat::Raw8, ImageFormat::Rgb24};
        caps_.has_gain = true;
        caps_.gain_writable = true;
        caps_.gain_min = 0;
        caps_.gain_max = 100;
        caps_.has_offset = true;
        caps_.offset_writable = true;
        caps_.offset_min = 0;
        caps_.offset_max = 255;
        caps_.has_exposure = true;
        caps_.exposure_min_us = 1;
        caps_.exposure_max_us = 10'000'000;
    }

    std::string get_sdk_version() override {
        if (before_call) before_call("get_sdk_version");
        std::lock_guard<std::mutex> lock(mutex_);
        return sdk_version_;
    }
    std::vector<CameraInfo> enumerate_cameras() override {
        if (before_call) before_call("enumerate_cameras");
        std::lock_guard<std::mutex> lock(mutex_);
        if (no_cameras_) return {};
        std::vector<CameraInfo> cameras;
        if (primary_present_) cameras.push_back(camera_);
        for (const auto& listed : listed_) cameras.push_back(listed.info);
        if (reverse_listing_) std::reverse(cameras.begin(), cameras.end());
        for (std::size_t i = 0; i < cameras.size(); ++i) cameras[i].index = static_cast<int>(i);
        if (skip_first_slot_)
            throw AlpacaException("POAGetCameraProperties at slot 0: invalid camera id", AlpacaError::NotConnected);
        return cameras;
    }
    void open_camera(int camera_id) override {
        if (before_call) before_call("open_camera");
        alpacacore::test::connect_hold(open_delay_);  // connect_hold_gate.h
        std::lock_guard<std::mutex> lock(mutex_);
        if (id_forgotten_.load()) {
            // POAOpenCamera on an id the SDK no longer knows: InvalidValue through the wrapper (issue #3639).
            throw alpacacore::AlpacaException("POAOpenCamera: invalid camera id",
                                              alpacacore::AlpacaError::InvalidValue);
        }
        if (auto* listed = find_listed_locked(camera_id)) {
            ++listed->open_refs;
        } else {
            ++open_refs_;
        }
        open_count_.fetch_add(1);
    }
    // The wrapper's check of an open another device holds: an open from before the replug is dead, and closing it is
    // what lets the next open reach the camera.
    void close_stale_open(int) override {
        if (before_call) before_call("close_stale_open");
        std::lock_guard<std::mutex> lock(mutex_);
        if (open_refs_ > 0 && (replugged_.load() || replugged_silently_.load())) {
            replugged_ = false;
            replugged_silently_ = false;
        }
    }
    bool camera_replugged(int) override {
        if (before_call) before_call("camera_replugged");
        return replugged_.load() || replugged_silently_.load() || left_usb_.load();
    }
    bool camera_left_usb(int) override {
        if (before_call) before_call("camera_left_usb");
        return left_usb_.load();
    }
    void init_camera(int camera_id) override {
        if (before_call) before_call("init_camera");
        std::lock_guard<std::mutex> lock(mutex_);
        // The real wrapper's throw_on_error() maps POA_ERROR_ACCESS_DENIED to NotConnected.
        if (init_failure_) {
            throw alpacacore::AlpacaException("POAInitCamera: scripted init failure",
                                              alpacacore::AlpacaError::NotConnected);
        }
        require_open_locked("init_camera", camera_id);
        // POAInitCamera restores the camera's defaults: cooler off, setpoint 0 (Uranus-C PRO, issue #1998).
        cooler_on_ = false;
        target_c_ = 0;
    }
    void close_camera(int camera_id) override {
        if (before_call) before_call("close_camera");
        std::lock_guard<std::mutex> lock(mutex_);
        if (auto* listed = find_listed_locked(camera_id)) {
            if (listed->open_refs > 0) --listed->open_refs;
        } else if (camera_id != camera_.camera_id) {
            return;  // no such camera: nothing closes, so open_count() and close_count() differ
        } else {
            if (downloads_in_flight_ != 0) close_during_download_.store(true);
            if (open_refs_ > 0) --open_refs_;
        }
        close_count_.fetch_add(1);
    }
    CameraInfo get_camera_properties_by_id(int camera_id) override {
        if (before_call) before_call("get_camera_properties_by_id");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_camera_properties_by_id", camera_id);
        if (auto* listed = find_listed_locked(camera_id)) return listed->info;
        return camera_;
    }
    ConfigCaps probe_config_caps(int camera_id) override {
        if (before_call) before_call("probe_config_caps");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("probe_config_caps", camera_id);
        if (auto* listed = find_listed_locked(camera_id)) return listed->caps;
        return caps_;
    }

    long get_config_int(int, int config_id, bool* is_auto = nullptr) override {
        if (before_call) before_call("get_config_int");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_config_int");
        if (is_auto) *is_auto = false;
        if (config_id == 0) return exposure_us_;
        return config_id == 1 ? gain_.load() : 0;
    }
    void set_config_int(int, int config_id, long value, bool) override {
        if (before_call) before_call("set_config_int");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_config_int");
        if (config_id == 0) exposure_us_ = value;
        if (config_id == 1) gain_ = value;
    }
    double get_config_float(int, int, bool* is_auto = nullptr) override {
        if (before_call) before_call("get_config_float");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_config_float");
        if (is_auto) *is_auto = false;
        return 0.0;
    }
    bool get_config_bool(int, int, bool* is_auto = nullptr) override {
        if (before_call) before_call("get_config_bool");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_config_bool");
        if (is_auto) *is_auto = false;
        return false;
    }
    void set_config_float(int, int, double, bool) override {
        if (before_call) before_call("set_config_float");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_config_float");
    }
    void set_config_bool(int, int, bool, bool) override {
        if (before_call) before_call("set_config_bool");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_config_bool");
    }

    ImageFormat get_image_format(int) override {
        if (before_call) before_call("get_image_format");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_image_format");
        return returned_format_.value_or(format_);
    }
    void set_image_format(int, ImageFormat format) override {
        if (before_call) before_call("set_image_format");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_image_format");
        format_ = format;
    }
    void get_image_size(int, int& width, int& height) override {
        if (before_call) before_call("get_image_size");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_image_size");
        width = returned_width_.value_or(width_);
        height = returned_height_.value_or(height_);
    }
    void set_image_size(int, int width, int height) override {
        if (before_call) before_call("set_image_size");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_image_size");
        width_ = width;
        height_ = height;
        image_size_set_count_.fetch_add(1);
    }
    void get_image_start_pos(int, int& start_x, int& start_y) override {
        if (before_call) before_call("get_image_start_pos");
        std::unique_lock<std::mutex> lock(mutex_);
        require_open_locked("get_image_start_pos");
        start_readback_started_.store(true);
        start_readback_cv_.notify_all();
        if (hold_start_readback_) {
            start_readback_cv_.wait(lock, [this] { return !hold_start_readback_; });
        }
        start_x = returned_start_x_.value_or(start_x_);
        start_y = returned_start_y_.value_or(start_y_);
    }
    void set_image_start_pos(int, int start_x, int start_y) override {
        if (before_call) before_call("set_image_start_pos");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_image_start_pos");
        start_x_ = start_x;
        start_y_ = start_y;
    }
    int get_image_bin(int) override {
        if (before_call) before_call("get_image_bin");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_image_bin");
        return bin_;
    }
    void set_image_bin(int, int bin) override {
        if (before_call) before_call("set_image_bin");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_image_bin");
        bin_ = bin;
        width_ = camera_.max_width / bin;
        height_ = camera_.max_height / bin;
        start_x_ = 0;
        start_y_ = 0;
    }

    void start_exposure(int camera_id, bool) override {
        if (before_call) before_call("start_exposure");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("start_exposure");
        exposure_camera_id_ = camera_id;
        stopped_ = false;
        exposure_started_ = true;
        ready_ = ready_on_start_.load();
        timing_.start(std::chrono::microseconds(exposure_us_));
        image_data_started_.store(false);
        image_data_finished_.store(false);
        exposure_start_count_.fetch_add(1);
    }
    void stop_exposure(int) override {
        if (before_call) before_call("stop_exposure");
        std::unique_lock<std::mutex> lock(mutex_);
        require_open_locked("stop_exposure");
        stop_count_.fetch_add(1);
        if (stop_failure_.load()) {
            // A slow failing stop (#1745): the lock is dropped until the body has polled readiness this many
            // more times, so the body's poll runs while the stop is in flight. Bounded, so a body that stops
            // polling ends the wait instead of hanging the test.
            const int polls = stop_failure_polls_.load();
            if (polls > 0) {
                const int target = image_ready_polls_.load() + polls;
                lock.unlock();
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
                while (image_ready_polls_.load() < target && std::chrono::steady_clock::now() < deadline) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                lock.lock();
            }
            if (ready_on_stop_failure_.load()) ready_ = true;
            throw std::runtime_error("scripted stop-exposure failure");
        }
        if (exposure_started_) {
            stopped_ = true;
            ready_ = false;
            exposure_started_ = false;
            download_cv_.notify_all();
        }
    }
    vendor::playerone::PlayerOneCameraState get_camera_state(int) override {
        if (before_call) before_call("get_camera_state");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_camera_state");
        return vendor::playerone::PlayerOneCameraState::Opened;
    }
    bool image_ready(int) override {
        if (before_call) before_call("image_ready");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("image_ready");
        image_ready_polls_.fetch_add(1);
        if (readiness_error_.load()) throw std::runtime_error("scripted image-ready failure");
        return ready_.load() && timing_.ready();
    }
    bool get_image_data(int, std::uint8_t* buffer, std::size_t buffer_size, int timeout_ms) override {
        if (before_call) before_call("get_image_data");
        std::unique_lock<std::mutex> lock(mutex_);
        require_open_locked("get_image_data");
        image_data_started_.store(true);
        ++downloads_in_flight_;
        download_cv_.notify_all();
        const auto finish_download = [this] {
            --downloads_in_flight_;
            image_data_finished_.store(true);
            exposure_started_ = false;
        };
        if (hold_image_data_) {
            const auto released = [this] { return !hold_image_data_ || stopped_; };
            const bool completed = ignore_download_timeout_
                                       ? (download_cv_.wait(lock, released), true)
                                       : download_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), released);
            if (!completed) {
                finish_download();
                return false;
            }
        }
        if (stopped_) {
            finish_download();
            throw std::runtime_error("POAGetImageData failed: POA_ERROR_OPERATION_FAILED after POAStopExposure");
        }
        if (download_failure_) {
            finish_download();
            throw std::runtime_error("scripted image download failure");
        }
        if (frame_data_.size() < buffer_size) {
            finish_download();
            return false;
        }
        std::copy_n(frame_data_.begin(), buffer_size, buffer);
        finish_download();
        return true;
    }

    void pulse_guide_on(int, vendor::playerone::PlayerOneGuideDirection direction) override {
        if (before_call) before_call("pulse_guide_on");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("pulse_guide_on");
        last_pulse_direction_ = direction;
    }
    void pulse_guide_off(int camera_id, vendor::playerone::PlayerOneGuideDirection) override {
        if (before_call) before_call("pulse_guide_off");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("pulse_guide_off");
        pulse_off_camera_id_ = camera_id;
        pulse_off_count_.fetch_add(1);
        if (pulse_off_failure_.load()) throw std::runtime_error("scripted pulse-off failure");
    }
    // One temperature for every camera; the open check is the asked camera's (the thermal switch reads a listed one).
    double get_temperature_c(int camera_id) override {
        if (before_call) before_call("get_temperature_c");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_temperature_c", camera_id);
        if (device_gone_) {
            // The real wrapper's throw_on_error() maps POA_ERROR_DEVICE_NOT_FOUND to NotConnected.
            throw alpacacore::AlpacaException("POAGetConfig: device not found", alpacacore::AlpacaError::NotConnected);
        }
        return temperature_c_;
    }
    bool get_cooler_on(int) override {
        if (before_call) before_call("get_cooler_on");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_cooler_on");
        return cooler_on_;
    }
    void set_cooler_on(int, bool on) override {
        if (before_call) before_call("set_cooler_on");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_cooler_on");
        cooler_on_ = on;
        ++cooler_writes_;
    }
    int get_target_temp_c(int) override {
        if (before_call) before_call("get_target_temp_c");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_target_temp_c");
        return target_c_;
    }
    void set_target_temp_c(int, int target_c) override {
        if (before_call) before_call("set_target_temp_c");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_target_temp_c");
        target_c_ = target_c;
        ++target_writes_;
    }
    // Writes of POA_COOLER / POA_TARGET_TEMP since the fake was made.
    int cooler_writes() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return cooler_writes_;
    }
    int target_writes() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return target_writes_;
    }
    int get_cooler_power_percent(int) override {
        if (before_call) before_call("get_cooler_power_percent");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_cooler_power_percent");
        if (cooler_power_failure_) {
            // The real wrapper throws an AlpacaException from throw_on_error().
            throw alpacacore::AlpacaException("scripted cooler-power read failure",
                                              alpacacore::AlpacaError::DriverException);
        }
        return cooler_power_;
    }
    double get_egain(int) override {
        if (before_call) before_call("get_egain");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_egain");
        if (egain_failure_) {
            throw alpacacore::AlpacaException("scripted EGAIN read failure", alpacacore::AlpacaError::DriverException);
        }
        return egain_;
    }
    // POA_HEATER_POWER and POA_FAN_POWER keep the value written, per camera, from the control's default. As
    // POAGetConfig/POASetConfig do, a camera without the control fails POA_ERROR_INVALID_CONFIG, a read-only one
    // refuses the write (POA_ERROR_CONF_CANNOT_WRITE) and a value outside [min, max] fails POA_ERROR_OUT_OF_LIMIT; the
    // wrapper's map_poa_error() codes for each.
    int get_heater_power_percent(int camera_id) override {
        if (before_call) before_call("get_heater_power_percent");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_heater_power_percent", camera_id);
        const auto& caps = caps_locked(camera_id);
        require_control("POAGetConfig(int)", caps.has_heater_power);
        return thermal_locked(camera_id).heater;
    }
    void set_heater_power_percent(int camera_id, int percent) override {
        if (before_call) before_call("set_heater_power_percent");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_heater_power_percent", camera_id);
        const auto& caps = caps_locked(camera_id);
        require_writable(caps.has_heater_power, caps.heater_power_writable, percent, caps.heater_power_min,
                         caps.heater_power_max);
        thermal_locked(camera_id).heater = percent;
    }
    int get_fan_power_percent(int camera_id) override {
        if (before_call) before_call("get_fan_power_percent");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("get_fan_power_percent", camera_id);
        const auto& caps = caps_locked(camera_id);
        require_control("POAGetConfig(int)", caps.has_fan_power);
        return thermal_locked(camera_id).fan;
    }
    void set_fan_power_percent(int camera_id, int percent) override {
        if (before_call) before_call("set_fan_power_percent");
        std::lock_guard<std::mutex> lock(mutex_);
        require_open_locked("set_fan_power_percent", camera_id);
        const auto& caps = caps_locked(camera_id);
        require_writable(caps.has_fan_power, caps.fan_power_writable, percent, caps.fan_power_min, caps.fan_power_max);
        thermal_locked(camera_id).fan = percent;
    }

    void set_returned_size(int width, int height) {
        std::lock_guard<std::mutex> lock(mutex_);
        returned_width_ = width;
        returned_height_ = height;
    }
    void set_returned_format(ImageFormat format) {
        std::lock_guard<std::mutex> lock(mutex_);
        returned_format_ = format;
    }
    void set_supported_formats(std::vector<ImageFormat> formats) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.supported_formats = std::move(formats);
        if (std::find(camera_.supported_formats.begin(), camera_.supported_formats.end(), ImageFormat::Rgb24) !=
            camera_.supported_formats.end()) {
            camera_.is_color = true;
            camera_.bayer = vendor::playerone::PlayerOneBayerPattern::RG;
        }
    }
    // POACameraProperties::bitDepth of the default camera.
    void set_bit_depth(int bit_depth) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.bit_depth = bit_depth;
    }
    void set_sensor_model(std::string model) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.sensor_model = std::move(model);
    }
    void set_has_st4_port(bool has_port) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.has_st4_port = has_port;
    }
    void set_temperature_control_available(bool available) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.has_cooler = available;
        caps_.has_cooler = available;
        caps_.has_target_temp = available;
        caps_.target_temp_min = -50;
        caps_.target_temp_max = 20;
    }
    // The heater and fan the default camera reports (POA_HEATER_POWER, POA_FAN_POWER).
    void set_thermal_controls(bool heater, bool fan) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.has_cooler = camera_.has_cooler || heater || fan;
        caps_.has_heater_power = heater;
        caps_.heater_power_writable = heater;
        caps_.heater_power_max = heater ? 100 : 0;
        caps_.has_fan_power = fan;
        caps_.fan_power_writable = fan;
        caps_.fan_power_max = fan ? 100 : 0;
        thermal_ = {static_cast<int>(caps_.heater_power_default), static_cast<int>(caps_.fan_power_default)};
    }
    // A further camera, enumerated after the default one. Its camera_id must
    // differ from the default camera's (17).
    void add_listed_camera(CameraInfo info, ConfigCaps caps) {
        std::lock_guard<std::mutex> lock(mutex_);
        const ThermalPower power{static_cast<int>(caps.heater_power_default), static_cast<int>(caps.fan_power_default)};
        listed_.push_back({std::move(info), caps, 0, power});
    }
    // Opens not yet balanced by a close, for the camera with this id.
    int open_refs(int camera_id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& listed : listed_) {
            if (listed.info.camera_id == camera_id) return listed.open_refs;
        }
        return camera_id == camera_.camera_id ? open_refs_ : 0;
    }
    void skip_first_slot(bool skip) {
        std::lock_guard lock(mutex_);
        skip_first_slot_ = skip;
    }
    void set_listing(bool primary_present, bool reversed) {
        std::lock_guard lock(mutex_);
        primary_present_ = primary_present;
        reverse_listing_ = reversed;
    }
    void set_serial(std::string serial) {
        std::lock_guard lock(mutex_);
        camera_.serial_number = std::move(serial);
    }
    void set_no_cameras(bool no_cameras) {
        std::lock_guard<std::mutex> lock(mutex_);
        no_cameras_ = no_cameras;
    }
    void set_open_delay(std::chrono::milliseconds delay) { open_delay_ = delay; }
    // Runs at the top of every SDK call with the call's name, outside the fake's lock, so a test can hold the call or
    // make it throw (a std or a non-std exception). Set it before the driver runs; a case that changes what it does
    // later keeps that choice in an atomic the hook reads.
    std::function<void(const std::string&)> before_call;
    void set_sdk_version(std::string version) {
        std::lock_guard<std::mutex> lock(mutex_);
        sdk_version_ = std::move(version);
    }
    // POACameraProperties::isColorCamera and bayerPattern of the default camera.
    void set_color(bool is_color, vendor::playerone::PlayerOneBayerPattern bayer) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.is_color = is_color;
        camera_.bayer = bayer;
    }
    // The default camera's POACameraProperties::maxWidth and maxHeight.
    void set_sensor_size(int max_width, int max_height) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.max_width = max_width;
        camera_.max_height = max_height;
    }
    // The default camera's POACameraProperties::cameraID.
    void set_camera_id(int camera_id) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.camera_id = camera_id;
    }
    // Edits the default camera's capabilities (what probe_config_caps() answers).
    void update_caps(const std::function<void(ConfigCaps&)>& edit) {
        std::lock_guard<std::mutex> lock(mutex_);
        edit(caps_);
    }
    // What get_image_start_pos() answers instead of the start last set, as set_returned_size() does for the size.
    void set_returned_start(int start_x, int start_y) {
        std::lock_guard<std::mutex> lock(mutex_);
        returned_start_x_ = start_x;
        returned_start_y_ = start_y;
    }
    void set_camera_name(std::string name) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_.name = std::move(name);
    }
    std::string camera_name() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_.name;
    }
    void set_hold_image_data(bool hold, bool ignore_timeout = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        hold_image_data_ = hold;
        ignore_download_timeout_ = ignore_timeout;
        if (!hold) download_cv_.notify_all();
    }
    void set_hold_start_readback(bool hold) {
        std::lock_guard<std::mutex> lock(mutex_);
        hold_start_readback_ = hold;
        start_readback_started_.store(false);
        if (!hold) start_readback_cv_.notify_all();
    }
    bool start_readback_started() const { return start_readback_started_.load(); }
    void set_init_failure(bool fail) {
        std::lock_guard<std::mutex> lock(mutex_);
        init_failure_ = fail;
    }
    void set_download_failure(bool fail) {
        std::lock_guard<std::mutex> lock(mutex_);
        download_failure_ = fail;
    }
    void set_pulse_off_failure(bool fail) { pulse_off_failure_ = fail; }
    void set_stop_failure(bool fail) { stop_failure_ = fail; }
    // A failing stop lasts until the body has polled readiness `polls` more times (0 = fails at once).
    void set_stop_failure_polls(int polls) { stop_failure_polls_ = polls; }
    int image_ready_polls() const { return image_ready_polls_.load(); }
    void set_cooler_power_failure(bool fail) {
        std::lock_guard<std::mutex> lock(mutex_);
        cooler_power_failure_ = fail;
    }
    // What POA_COOLER_POWER answers, unclamped as the SDK hands it over.
    void set_cooler_power(int percent) {
        std::lock_guard<std::mutex> lock(mutex_);
        cooler_power_ = percent;
    }
    // Advertise POA_EGAIN (read by connect through probe_config_caps) and the e-/ADU it answers.
    void set_egain(double e_per_adu) {
        std::lock_guard<std::mutex> lock(mutex_);
        caps_.has_egain = true;
        egain_ = e_per_adu;
    }
    void set_egain_failure(bool fail) {
        std::lock_guard<std::mutex> lock(mutex_);
        egain_failure_ = fail;
    }
    // What POA_TEMPERATURE answers. A pulled camera answers -300 with POA_OK (rig, #2717 comment of 2026-11-28).
    void set_temperature(double celsius) {
        std::lock_guard<std::mutex> lock(mutex_);
        temperature_c_ = celsius;
    }
    // Issue #3639: the SDK re-enumerated after a pull and no longer knows the camera's id. Every per-device call that
    // checks the open fails as POA_ERROR_INVALID_ID does through the wrapper (NotConnected); the close still succeeds.
    void set_id_forgotten(bool forgotten) { id_forgotten_.store(forgotten); }
    // Issue #3688: a pull and a replug that no call saw. The SDK still knows the id, every per-device call that
    // checks the open fails with a generic error (DriverException through the wrapper, as POA_ERROR_OPERATION_FAILED
    // is), and camera_replugged() answers true, as the wrapper's sysfs check does for the renumbered device.
    void set_replugged(bool replugged) { replugged_.store(replugged); }
    // Issue #3688, as the rig showed it (Ceres 462M, SDK 3.11.0, 2026-12-20): after the replug the old open answers
    // every call with success and readiness stays false (set_image_ready(false)); only camera_replugged() tells.
    // camera_left_usb() stays false for both knobs above: another Player One device was on the bus at the open, so the
    // wrapper cannot say which one left.
    void set_replugged_silently(bool replugged) { replugged_silently_.store(replugged); }
    // Issue #3897: the same silent replug with this camera the only Player One device on the bus at the open, so
    // camera_left_usb() answers true as well.
    void set_left_usb(bool left) { left_usb_.store(left); }
    // The temperature read fails as POA_ERROR_DEVICE_NOT_FOUND does through the wrapper (NotConnected).
    void set_device_gone(bool gone) {
        std::lock_guard<std::mutex> lock(mutex_);
        device_gone_ = gone;
    }
    void set_ready_on_stop_failure(bool ready) { ready_on_stop_failure_ = ready; }
    void set_image_ready(bool ready) {
        ready_on_start_ = ready;
        ready_ = ready;
    }
    void set_readiness_error(bool fail) { readiness_error_ = fail; }
    /// Times each exposure on `clock` (nullptr, the default: ready at once): POAImageReady turns true only once the
    /// POA_EXPOSURE value has passed since start_exposure, as on a camera (#2693). Set before a driver connects.
    void set_timing_clock(util::TaskClock* clock) {
        std::lock_guard<std::mutex> lock(mutex_);
        timing_.set_clock(clock);
    }
    void set_frame_data(std::vector<std::uint8_t> data) {
        std::lock_guard<std::mutex> lock(mutex_);
        frame_data_ = std::move(data);
    }
    int open_count() const { return open_count_.load(); }
    int close_count() const { return close_count_.load(); }
    int pulse_off_count() const { return pulse_off_count_.load(); }
    // The direction of the last pulse_guide_on(), nullopt before the first.
    std::optional<vendor::playerone::PlayerOneGuideDirection> last_pulse_direction() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return last_pulse_direction_;
    }
    // The camera id the last pulse_guide_off() was given, nullopt before the first.
    std::optional<int> pulse_off_camera_id() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return pulse_off_camera_id_;
    }
    int stop_count() const { return stop_count_.load(); }
    int exposure_start_count() const { return exposure_start_count_.load(); }
    // The camera id the last start_exposure() was given, nullopt before the first.
    std::optional<int> exposure_camera_id() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return exposure_camera_id_;
    }
    bool image_data_started() const { return image_data_started_.load(); }
    bool image_data_finished() const { return image_data_finished_.load(); }
    bool close_during_download() const { return close_during_download_.load(); }
    bool operation_after_close() const { return operation_after_close_.load(); }
    bool opened() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return open_refs_ > 0;
    }
    int image_size_set_count() const { return image_size_set_count_.load(); }
    std::pair<int, int> last_set_image_size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return {width_, height_};
    }

private:
    struct ThermalPower {
        int heater{0};
        int fan{0};
    };
    struct ListedCamera {
        CameraInfo info;
        ConfigCaps caps;
        int open_refs{0};
        ThermalPower thermal{};
    };

    const ConfigCaps& caps_locked(int camera_id) {
        if (const auto* listed = find_listed_locked(camera_id)) return listed->caps;
        return caps_;
    }
    ThermalPower& thermal_locked(int camera_id) {
        if (auto* listed = find_listed_locked(camera_id)) return listed->thermal;
        return thermal_;
    }
    static void require_control(const char* call, bool present) {
        if (!present) {
            throw alpacacore::AlpacaException(std::string(call) + ": invalid config",
                                              alpacacore::AlpacaError::InvalidValue);
        }
    }
    static void require_writable(bool present, bool writable, int value, long min, long max) {
        require_control("POASetConfig(int)", present);
        if (!writable) {
            throw alpacacore::AlpacaException("POASetConfig(int): config cannot write",
                                              alpacacore::AlpacaError::NotImplemented);
        }
        if (value < min || value > max) {
            throw alpacacore::AlpacaException("POASetConfig(int): the value out of limit",
                                              alpacacore::AlpacaError::InvalidValue);
        }
    }

    ListedCamera* find_listed_locked(int camera_id) {
        for (auto& listed : listed_) {
            if (listed.info.camera_id == camera_id) return &listed;
        }
        return nullptr;
    }

    // Without an id: the default camera, which every exposure call means.
    void require_open_locked(const char* operation, std::optional<int> camera_id = std::nullopt) {
        if (id_forgotten_.load()) {
            // POA_ERROR_INVALID_ID through the wrapper (issue #3639).
            throw alpacacore::AlpacaException(std::string(operation) + ": invalid camera id",
                                              alpacacore::AlpacaError::NotConnected);
        }
        if (replugged_.load()) {
            // A generic failure on the old plug's handle (issue #3688).
            throw alpacacore::AlpacaException(std::string(operation) + ": operation failed",
                                              alpacacore::AlpacaError::DriverException);
        }
        if (camera_id.has_value()) {
            if (const auto* listed = find_listed_locked(*camera_id)) {
                if (listed->open_refs > 0) return;
                operation_after_close_.store(true);
                throw std::runtime_error(std::string(operation) + " on a closed fake camera");
            }
        }
        if (open_refs_ <= 0) {
            operation_after_close_.store(true);
            throw std::runtime_error(std::string(operation) + " on a closed fake camera");
        }
    }

    mutable std::mutex mutex_;
    bool cooler_on_ = false;
    int target_c_ = 0;
    int cooler_writes_ = 0;
    int target_writes_ = 0;
    std::condition_variable start_readback_cv_;
    CameraInfo camera_{};
    ConfigCaps caps_{};
    ThermalPower thermal_{};  // the default camera's heater and fan
    std::condition_variable download_cv_;
    int open_refs_{0};
    std::vector<ListedCamera> listed_;
    bool init_failure_{false};
    bool download_failure_{false};
    bool cooler_power_failure_{false};
    int cooler_power_ = 0;
    bool egain_failure_{false};
    double egain_{1.0};
    bool hold_image_data_{false};
    bool ignore_download_timeout_{false};
    bool hold_start_readback_{false};
    bool stopped_{false};
    bool exposure_started_{false};
    int downloads_in_flight_{0};
    bool primary_present_ = true;
    bool reverse_listing_ = false;
    bool skip_first_slot_ = false;
    bool no_cameras_{false};
    std::chrono::milliseconds open_delay_{0};
    ImageFormat format_{ImageFormat::Raw16};
    std::optional<ImageFormat> returned_format_;
    int width_{16};
    int height_{8};
    int start_x_{0};
    int start_y_{0};
    int bin_{1};
    long exposure_us_{1};
    FakeTimedCompletion timing_;  // the exposure, under mutex_ (#2693)
    std::optional<int> returned_width_;
    std::optional<int> returned_height_;
    std::optional<int> returned_start_x_;
    std::optional<int> returned_start_y_;
    std::string sdk_version_{"fake-playerone-sdk"};
    double temperature_c_{-5.0};
    bool device_gone_{false};
    std::optional<vendor::playerone::PlayerOneGuideDirection> last_pulse_direction_;
    std::optional<int> exposure_camera_id_;
    std::optional<int> pulse_off_camera_id_;
    std::vector<std::uint8_t> frame_data_ = std::vector<std::uint8_t>(16 * 8 * 2, 0);
    std::atomic<bool> ready_{true};
    std::atomic<bool> ready_on_start_{true};
    std::atomic<bool> readiness_error_{false};
    std::atomic<bool> image_data_started_{false};
    std::atomic<bool> image_data_finished_{false};
    std::atomic<long> gain_{10};
    std::atomic<int> open_count_{0};
    std::atomic<int> close_count_{0};
    std::atomic<int> pulse_off_count_{0};
    std::atomic<bool> pulse_off_failure_{false};
    std::atomic<bool> stop_failure_{false};
    std::atomic<int> stop_failure_polls_{0};
    std::atomic<int> image_ready_polls_{0};
    std::atomic<bool> ready_on_stop_failure_{false};
    std::atomic<int> stop_count_{0};
    std::atomic<int> exposure_start_count_{0};
    std::atomic<int> image_size_set_count_{0};
    std::atomic<bool> close_during_download_{false};
    std::atomic<bool> operation_after_close_{false};
    std::atomic<bool> id_forgotten_{false};
    std::atomic<bool> replugged_{false};
    std::atomic<bool> replugged_silently_{false};
    std::atomic<bool> left_usb_{false};
    std::atomic<bool> start_readback_started_{false};
};

}  // namespace alpacacore::test
