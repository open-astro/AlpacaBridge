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

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/camera_frame_request.h>
#include <alpacacore/util/capture_session.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/frame_layout.h>
#include <alpacacore/util/image_validation.h>
#include <alpacacore/util/link_epoch.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/svbony/svbony_camera_driver.h>
#include <alpacacore/vendor/svbony/svbony_frame_validation.h>
#include <alpacacore/vendor/svbony/svbony_sdk_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>

#include "svbony_camera_binding.h"
#include "svbony_identity_text.h"

namespace alpacacore::vendor::svbony {

namespace {

// RG is the origin; the others shift one or both axes by a pixel. Both callers refuse None first.
std::pair<int, int> bayer_offsets(SVBBayerPattern pattern) {
    const bool shift_x = pattern == SVBBayerPattern::BG || pattern == SVBBayerPattern::GR;
    const bool shift_y = pattern == SVBBayerPattern::BG || pattern == SVBBayerPattern::GB;
    return {shift_x ? 1 : 0, shift_y ? 1 : 0};
}

bool supports_format(const std::vector<SVBImageType>& formats, SVBImageType type) {
    return std::find(formats.begin(), formats.end(), type) != formats.end();
}

// The frame-request texts (#2261) in SVBONY's words. A NumX or NumY of 0 or less, which no setter stores, would
// answer the effective-ROI text StartExposure checks first.
constexpr util::CameraRequestTexts kRequestTexts = [] {
    util::CameraRequestTexts texts;
    texts.frame_size_not_positive = "ROI is not valid for exposure";
    return texts;
}();
static_assert(util::all_texts_set(kRequestTexts), "every frame-request text is set");

// CWE-117: an SDK error text reaches the log and a client-facing NotConnected message; no control characters.
std::string printable(std::string text) {
    std::replace_if(
        text.begin(), text.end(), [](char ch) { return static_cast<unsigned char>(ch) < 0x20 || ch == 0x7f; }, '?');
    return text;
}

// The text an unconfirmed SDK capture stop keeps: the session's failure (ImageReady, ImageArray) and the refusal of
// the settings writers while capture_stop_failed_ is set.
constexpr const char* kCaptureStopNotConfirmed =
    "SVBONY capture stop was not confirmed; retry AbortExposure or disconnect and reconnect before changing settings";

} // namespace

class SVBONYCameraDriver : public CameraDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    SVBONYCameraDriver(int device_number, int camera_index, SVBSDK& sdk, util::TaskClock& clock,
                       CameraBinding binding = {})
        : AsyncConnectable("SVBONY"),
          sdk_(sdk),
          clock_(clock),
          device_number_(device_number),
          camera_index_(camera_index),
          binding_(std::move(binding)),
          camera_id_(-1),
          serial_number_(),
          camera_info_(),
          camera_info_valid_(false),
          control_caps_(),
          image_type_(SVBImageType::Raw8),
          bin_x_(1),
          bin_y_(1),
          num_x_(0),
          num_y_(0),
          roi_width_effective_(0),
          roi_height_effective_(0),
          roi_start_x_effective_(0),
          roi_start_y_effective_(0),
          start_x_(0),
          start_y_(0) {
        seams_.pulse_spawn.bind(pulse_slot_);
        // Catalog registration must not touch hardware. Standalone drivers preload capabilities.
        if (!binding_.claims) refresh_cached_camera_info_if_needed();
    }

    ~SVBONYCameraDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        // The pulse drain reaches the SDK and the session (a loss): joined before either goes (#2735).
        close_pulses();
        // The SDK stop first, then the join: the exposure body is gone before the camera closes (decision 0020
        // rules 5 and 8).
        (void)stop_and_join_exposure();
        if (link_.is_open() || opened_.load()) {
            try {
                // Qualified: virtual dispatch is gone in a destructor anyway; saying so explicitly keeps
                // clang-analyzer's VirtualCall happy. Also tears down a camera whose link was lost.
                SVBONYCameraDriver::set_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("SVBONY", "Error during destruction: " + std::string(e.what()));
            }
        }
    }

    int get_device_number() const override {
        return device_number_;
    }

    std::string get_name() const override {
        // Registration logs Name under the registry lock. Catalog devices use only the stored or learned model.
        if (!binding_.claims) const_cast<SVBONYCameraDriver*>(this)->refresh_cached_camera_info_if_needed();
        std::lock_guard<std::mutex> lock(mutex_);
        if (camera_info_valid_ && !camera_info_.name.empty()) {
            return util::branded_name("SVBONY", camera_info_.name);
        }
        return binding_.name.empty() ? "SVBONY Camera" : util::branded_name("SVBONY", binding_.name);
    }

    DeviceType get_device_type() const override {
        return DeviceType::Camera;
    }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!serial_number_.empty()) {
            return "SVBONY_SN_" + serial_number_;
        }
        return "SVBONY_" + std::to_string(device_number_);
    }

    std::string get_description() const override {
        return "SVBONY Camera Driver";
    }

    std::string get_driver_info() const override {
        return "AlpacaCore SVBONY Camera Driver";
    }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Real on-board camera firmware (SVBGetCameraFirmwareVersion), web UI only
    // (never in DriverInfo). The SVBONY SDK exposes actual device firmware,
    // unlike the ZWO/QHY/Player One SDKs; it is cached at connect (see
    // set_connected). Guarded by its OWN narrow firmware_mutex_, NOT the class
    // mutex_, so a configureddevices poll returns immediately.
    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_.empty()) {
            return std::nullopt;
        }
        return firmware_;
    }

    // Vendor SDK (library) version, surfaced in the web UI only (never in
    // DriverInfo). SVBONY reports both this and the real device firmware above;
    // the SDK version is a constant pointer, so reading it per poll is cheap.
    std::optional<std::string> get_device_sdk_version() const override {
        auto version = sdk_.get_sdk_version();
        if (version.empty()) {
            return std::nullopt;
        }
        return version;
    }

    int get_interface_version() const override {
        return 4;  // ICameraV4 (Platform 7)
    }

    // Lock-free: one atomic load of the link word (check_docs_drift.py classifies get_connected() by its body).
    bool get_connected() const override { return util::LostLinkLatch::is_open(link_.load()); }

    // Decision 0009 rule 5: the SDK error text of the call that lost the link, kept until the next Connect or
    // Disconnect.
    std::string get_link_fault() const override { return link_.reason(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // Serialize the synchronous ASCOM setter across the complete SDK
        // transition. AsyncConnectable coordinates async requests, but it
        // cannot see a sync disconnect that arrives while this slow open runs.
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        // Decision 0020 rule 8: no disconnect below leaves the camera connected. The gates return only when nothing
        // is held, and every other path closes the link (begin_transition()) before it can return or throw, so the
        // session and the pulses closed here stay closed until the next Connect opens them.
        if (!connected) {
            // Decision 0020 rules 5, 6 and 8: stop the SDK capture, then join the exposure body, both BEFORE
            // mutex_ is taken and before the close, so the disconnect never tears down the SDK session under a
            // live body (the sync path and the async connection task both come here). The join runs even when
            // this call then returns as idempotent. disconnect_and_join() closes the session, so a StartExposure
            // that passed its connection check before this disconnect raises NotConnected and runs no body. A
            // stop that fails is kept for ImageReady (session fail) and the disconnect goes on to close the camera.
            (void)stop_and_join_exposure();
            // #2735: the same for the pulse drain. A queued pulse sends nothing; the one inside SVBPulseGuide, which
            // has no cancel, is waited for (at most its own duration). A PulseGuide from here on raises NotConnected.
            close_pulses();
        }
        std::unique_lock<std::mutex> lock(mutex_);
        // A connect whose link was lost still holds driver state and possibly the dead handle until a Disconnect or
        // Connect tears it down (decision 0009 rule 4).
        const bool held = link_.is_open() || opened_.load();
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down.
        if (!connected && record_disconnect_if_connect_in_flight(held)) {
            return;
        }
        if (connected && consume_pending_disconnect(link_.is_open())) {
            return;
        }
        if (connected ? link_.is_open() : !held) {
            // Idempotent (ASCOM): a redundant Connect/Disconnect is a no-op and must
            // NOT reset exposure state. The Platform-7 `connect` endpoint calls
            // connect() unconditionally, so wiping here would abort an in-flight
            // exposure or discard a just-completed image. Matches the QHY driver.
            if (!connected) {
                link_.begin_disconnect();
            }
            return;
        }

        auto& sdk = sdk_;
        // A new epoch first: from here a call that captured the old link can no longer drop the new one, and a
        // Connect after a loss reads as disconnected until it publishes (decision 0009 rule 3). The loss reason is
        // cleared with it (rule 5, also when the close below throws), and a Connect consumes the loss stamp.
        if (connected) {
            (void)link_.begin_connect();
        } else {
            link_.begin_disconnect();  // the loss stamp stays for the next Connect (Alternative E)
        }

        // Decision 0016 rule 4: the SDK handshake and close run under transition_mutex_ with mutex_
        // released, so Name and the other identity getters answer while they run. Set before mutex_ is
        // released, so a name refresh can never slip between the unlock and the flag.
        transition_in_flight_.store(true);
        struct ClearInFlight {
            std::atomic<bool>& flag;
            ~ClearInFlight() { flag.store(false); }
        } clear_in_flight{transition_in_flight_};

        if (connected) {
            // Everything the handshake learns lands in locals and is published under mutex_ at the end,
            // so a failed connect publishes nothing.
            lock.unlock();
            // A Connect after a lost link (decision 0009 rule 4) opens the camera afresh: the body the loss left is
            // joined (with mutex_ released, decision 0020 rule 6), which also clears its kept failure and the last
            // exposure, and the dead handle is closed before the new open. After a Disconnect the session is
            // already closed and cleared.
            if (opened_.load()) {
                session_.disconnect_and_join();
            }
            close_pulses();  // the pulse drain a lost link left (#2735)
            release_open(/*swallow_all=*/true);
            opened_.store(false);
            SVBCameraInfo info = select_camera(sdk.enumerate_cameras(), binding_.serial);
            const auto reservation = reserve_camera(info.serial_number);
            const int resolved_id = info.camera_id;
            ALPACA_LOG_INFO("SVBONY", "SDK version: " + sdk.get_sdk_version());
            sdk.open_camera(resolved_id);
            open_id_.store(resolved_id);
            // A failed publication must release the SDK handle too, even if allocating the
            // cached identity throws. Never close the camera with the state mutex held.
            struct PendingOpen {
                SVBONYCameraDriver& driver;
                std::unique_lock<std::mutex>& state;
                bool published = false;
                ~PendingOpen() {
                    if (published) return;
                    if (state.owns_lock()) state.unlock();
                    driver.close_after_failed_connect();
                }
            } pending{*this, lock};
            std::unordered_map<SVBControlType, SVBControlCaps> caps;
            SVBImageType image_type = SVBImageType::Raw8;
            int roi_width = 0;
            int roi_height = 0;
            std::string serial;
            try {
                // Some models report properties only after open. The order can change even during open,
                // so verify the open ID and the unique CameraSN before any write.
                auto fresh = select_camera(sdk.enumerate_cameras(), info.serial_number);
                if (fresh.camera_id != resolved_id || fresh.serial_number != info.serial_number) {
                    throw AlpacaException("SVBONY camera " + printable(info.serial_number) + " changed during open",
                                          AlpacaError::NotConnected);
                }
                if (fresh.max_width <= 0 || fresh.max_height <= 0) {
                    throw AlpacaException("SVBONY camera sensor dimensions unavailable after open",
                                          AlpacaError::DriverException);
                }
                info = std::move(fresh);
                // Reset any leftover state from a previous session before
                // touching mode/controls. Some models (notably SV905C2) start in
                // an inconsistent state where SVBSetControlValue returns
                // SVB_ERROR_GENERAL_ERROR until defaults are restored. Tolerate
                // failure on cameras/SDK builds that don't support the call.
                try {
                    sdk.restore_default_param(resolved_id);
                    ALPACA_LOG_DEBUG("SVBONY", "SVBRestoreDefaultParam succeeded");
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("SVBONY", "SVBRestoreDefaultParam failed: " + std::string(e.what()));
                }
                sdk.set_camera_mode_normal(resolved_id);
                sdk.set_auto_save_param(resolved_id, false);

                for (const auto& cap : sdk.get_control_caps(resolved_id)) {
                    caps[cap.type] = cap;
                }
                image_type = select_default_image_type(info);

                // Full frame, 1x1 bin, origin 0,0, so update_effective_roi_locked() reduces to the
                // sensor size aligned down to the SVBONY divisors (width%8, height%2).
                roi_width = info.max_width - (info.max_width % 8);
                roi_height = info.max_height - (info.max_height % 2);
                if (roi_width > 0 && roi_height > 0) {
                    sdk.set_roi_format(resolved_id, 0, 0, roi_width, roi_height, 1);
                    sdk.set_output_image_type(resolved_id, image_type);
                }

                // Control warm-up: write every writable control to its default
                // value at connect time. SV905C2 (and possibly other SVBONY
                // models) rejects SVBSetControlValue(SVB_GAIN, ...) with
                // SVB_ERROR_GENERAL_ERROR until at least one control has been
                // written via SVBSetControlValue post-open. Iterating every
                // writable control here puts the SDK into a state where later
                // client writes succeed. Failures are tolerated — they'll be
                // surfaced again the next time the client touches that control.
                for (const auto& kv : caps) {
                    const auto& c = kv.second;
                    if (!c.is_writable) continue;
                    try {
                        sdk.set_control_value(resolved_id, kv.first, c.default_value, false);
                        ALPACA_LOG_DEBUG("SVBONY",
                                         "Warmup write " + c.name + "=" + std::to_string(c.default_value) + " OK");
                    } catch (const std::exception& e) {
                        ALPACA_LOG_DEBUG("SVBONY", "Warmup write " + c.name + "=" + std::to_string(c.default_value) +
                                                       " failed: " + e.what());
                    }
                }

                // Refresh pixel size now that camera is open
                try {
                    float px = sdk.get_sensor_pixel_size(resolved_id);
                    info.pixel_size_um = static_cast<double>(px);
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): enumeration may have set it
                    // pixel size may have been set during enumeration
                }

                serial = sdk.get_serial_number(resolved_id);
                // Cache the real camera firmware once (web UI only). Querying it on
                // every configureddevices poll would hit the SDK each time; a failed
                // query must not fail the connect. Stored under firmware_mutex_ (not
                // the class mutex_) so the poll-time getter never blocks on the SDK.
                std::string fw;
                try {
                    fw = sdk.get_firmware_version(resolved_id);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("SVBONY", "Camera firmware query failed: " + std::string(e.what()));
                }
                {
                    std::lock_guard<std::mutex> fwlock(firmware_mutex_);
                    firmware_ = std::move(fw);
                }
            } catch (const AlpacaException&) {
                throw;
            } catch (const std::exception& e) {
                throw AlpacaException(std::string("Failed to configure SVBONY camera: ") + e.what(),
                                      AlpacaError::DriverException);
            }

            {
                std::lock_guard<std::mutex> lost(lost_mutex_);
                unit_label_ = serial.empty() ? "SVBONY camera id " + std::to_string(resolved_id)
                                             : "SVBONY camera " + printable(serial);
            }
            // Stage both strings before committing a learned identity. A failed allocation
            // leaves the old binding and the provisional reservation untouched.
            auto learned_serial = info.serial_number;
            // An unbound slot may have changed cameras. Reuse a previous model only for a known serial.
            auto learned_name = info.name.empty() && !binding_.serial.empty() ? binding_.name : info.name;
            // Before the publish: until it, a PulseGuide still meets the link check under mutex_.
            open_pulses();
            lock.lock();
            camera_id_ = resolved_id;
            camera_info_ = std::move(info);
            camera_info_valid_ = true;
            control_caps_ = std::move(caps);
            image_type_ = image_type;
            bin_x_ = 1;
            bin_y_ = 1;
            start_x_ = 0;
            start_y_ = 0;
            num_x_ = camera_info_.max_width;
            num_y_ = camera_info_.max_height;
            roi_start_x_effective_ = 0;
            roi_start_y_effective_ = 0;
            roi_width_effective_ = roi_width;
            roi_height_effective_ = roi_height;
            roi_dirty_ = false;
            serial_number_ = std::move(serial);
            record_capture_stop_locked(/*failed=*/false);
            reset_pulse_guide_state_locked();
            session_.open();
            binding_.reservation = reservation;
            if (!learned_serial.empty() && (binding_.serial != learned_serial || binding_.name != learned_name)) {
                binding_.serial = std::move(learned_serial);
                identity_unsaved_ = true;
            }
            binding_.name = std::move(learned_name);
            opened_.store(true);
            link_.publish_open();
            pending.published = true;
            lock.unlock();
            if (identity_unsaved_ && binding_.store) {
                try {
                    binding_.store(binding_.serial, binding_.name);
                    identity_unsaved_ = false;
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("SVBONY", "Cannot save camera identity: " + std::string(e.what()));
                }
            }
            return;
        }

        // Disconnecting. Clear driver state and publish disconnected BEFORE
        // the SDK close so a racing operational call fails fast at its
        // connection check instead of hitting a just-closed camera, and a
        // throwing close can't trap the driver half-connected — same order as
        // the switch/EFW siblings, per the driver-lifecycle.instructions.md disconnect rule (#116).
        // The exposure body is already joined and the session closed (stop_and_join_exposure() above), so no
        // exposure can start in the gap; the close then runs with mutex_ released. A camera whose link was lost
        // comes here too: its Disconnect completes (decision 0009 rule 4).
        camera_id_ = -1;
        camera_info_ = {};
        camera_info_valid_ = false;
        // Cached control caps are per-camera: cleared BEFORE the SDK close so
        // the range getters (GainMax/OffsetMax/ExposureMax, …) can never serve
        // a previous camera's ranges after disconnect (M17).
        control_caps_.clear();
        serial_number_.clear();
        {
            std::lock_guard<std::mutex> fwlock(firmware_mutex_);
            firmware_.clear();
        }
        reset_pulse_guide_state_locked();
        opened_.store(false);
        // Operational members fail ensure_connected_locked() from here on, so none reaches the SDK
        // while the camera closes; capture_stop_failed_ is still written under mutex_.
        lock.unlock();
        const int close_id = open_id_.load();
        if (close_id < 0) {
            // Nothing open: never opened, or the handle a lost link left was closed already.
            std::lock_guard<std::mutex> relock(mutex_);
            record_capture_stop_locked(/*failed=*/false);
            return;
        }
        bool stop_failed = false;
        try {
            sdk.stop_video_capture(close_id);
        } catch (const std::exception& e) {
            stop_failed = true;
            ALPACA_LOG_WARN("SVBONY", "stop_video_capture during disconnect failed: " + std::string(e.what()));
        }
        // While the close runs, capture_stop_failed_ can be true with the link already closed, as
        // before this change. Its readers (StartExposure, the settings writers) sit behind
        // ensure_connected(), so no client sees it; it is reset after the close.
        {
            std::lock_guard<std::mutex> relock(mutex_);
            record_capture_stop_locked(stop_failed);
        }
        release_open(/*swallow_all=*/false);
        std::lock_guard<std::mutex> relock(mutex_);
        record_capture_stop_locked(/*failed=*/false);
    }

    int get_bayer_offset_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!camera_info_valid_ || !camera_info_.is_color || camera_info_.bayer_pattern == SVBBayerPattern::None ||
            (image_type_ != SVBImageType::Raw8 && image_type_ != SVBImageType::Raw16)) {
            throw AlpacaException("Bayer offsets not supported", AlpacaError::PropertyNotImplemented);
        }
        return bayer_offsets(camera_info_.bayer_pattern).first;
    }

    int get_bayer_offset_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!camera_info_valid_ || !camera_info_.is_color || camera_info_.bayer_pattern == SVBBayerPattern::None ||
            (image_type_ != SVBImageType::Raw8 && image_type_ != SVBImageType::Raw16)) {
            throw AlpacaException("Bayer offsets not supported", AlpacaError::PropertyNotImplemented);
        }
        return bayer_offsets(camera_info_.bayer_pattern).second;
    }

    int get_bin_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return bin_x_;
    }

    void set_bin_x(int bin_x) override { set_bin_locked(bin_x); }

    int get_bin_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return bin_y_;
    }

    void set_bin_y(int bin_y) override { set_bin_locked(bin_y); }

    // Decision 0020 rule 3: a failed exposure (an unconfirmed capture stop included) reads Idle; ImageReady and
    // ImageArray raise its message.
    CameraState get_camera_state() const override {
        ensure_connected();
        return session_.camera_state();
    }

    int get_camera_x_size() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return camera_info_valid_ ? camera_info_.max_width : 0;
    }

    int get_camera_y_size() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return camera_info_valid_ ? camera_info_.max_height : 0;
    }

    bool get_can_abort_exposure() const override {
        return true;
    }

    bool get_can_asymmetric_bin() const override {
        return false;
    }

    bool get_can_fast_readout() const override {
        return can_get_control(SVBControlType::FrameSpeedMode);
    }

    bool get_can_get_cooler_power() const override {
        return can_get_control(SVBControlType::CoolerPower);
    }

    bool get_can_pulse_guide() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_info_valid_ && camera_info_.supports_pulse_guide;
    }

    bool get_can_set_ccd_temperature() const override {
        return can_get_control(SVBControlType::TargetTemperature);
    }

    bool get_can_stop_exposure() const override { return false; }

    double get_ccd_temperature() const override {
        ensure_connected();
        long value = get_control_value_or_throw(SVBControlType::CurrentTemperature);
        // SVBONY temperature is in 0.1C units
        return static_cast<double>(value) / 10.0;
    }

    bool get_cooler_on() const override {
        ensure_connected();
        if (!can_get_control(SVBControlType::CoolerEnable)) {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
            throw AlpacaException("This SVBONY camera has no cooler", AlpacaError::PropertyNotImplemented);
        }
        long value = get_control_value_or_throw(SVBControlType::CoolerEnable);
        return value != 0;
    }

    void set_cooler_on(bool cooler_on) override {
        ensure_connected();
        if (!can_get_control(SVBControlType::CoolerEnable)) {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
            throw AlpacaException("This SVBONY camera has no cooler", AlpacaError::PropertyNotImplemented);
        }
        set_control_value_or_throw(SVBControlType::CoolerEnable, cooler_on ? 1 : 0);
    }

    double get_cooler_power() const override {
        ensure_connected();
        if (!can_get_control(SVBControlType::CoolerPower)) {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
            throw AlpacaException("This SVBONY camera cannot report cooler power", AlpacaError::PropertyNotImplemented);
        }
        long value = get_control_value_or_throw(SVBControlType::CoolerPower);
        return static_cast<double>(value);
    }

    double get_electrons_per_adu() const override {
        ensure_connected();
        // The SVBONY SDK does not expose electrons per ADU, so there is no honest value (issue #1277).
        throw AlpacaException("ElectronsPerADU is not available for SVBONY cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    double get_exposure_max() const override {
        ensure_connected();  // caps are cleared at disconnect (M17): NotConnected, not stale ranges
        auto caps = get_control_caps_or_throw(SVBControlType::Exposure);
        // SVBONY exposure is in microseconds
        return static_cast<double>(caps.max_value) / 1'000'000.0;
    }

    double get_exposure_min() const override {
        ensure_connected();
        auto caps = get_control_caps_or_throw(SVBControlType::Exposure);
        return static_cast<double>(caps.min_value) / 1'000'000.0;
    }

    double get_exposure_resolution() const override {
        ensure_connected();
        return 0.000001;
    }

    bool get_fast_readout() const override {
        ensure_connected();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
            control_caps_or_throw_locked(SVBControlType::FrameSpeedMode);
            if (frame_speed_dirty_) {
                return pending_frame_speed_ == 2;
            }
        }
        long value = get_control_value_or_throw(SVBControlType::FrameSpeedMode);
        return value == 2; // 0=low, 1=medium, 2=high
    }

    void set_fast_readout(bool fast_readout) override {
        ensure_connected();
        long desired = fast_readout ? 2 : 0;
        // SVBSetControlValue for FrameSpeedMode takes ~1.1s on some cameras.
        // Defer the actual SDK write to start_exposure to stay within ASCOM timing.
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const auto& caps = control_caps_or_throw_locked(SVBControlType::FrameSpeedMode);
        if (desired < caps.min_value || desired > caps.max_value) {
            throw AlpacaException("Control value out of range", AlpacaError::InvalidValue);
        }
        ensure_settings_safe_locked();
        pending_frame_speed_ = desired;
        frame_speed_dirty_ = true;
    }

    double get_full_well_capacity() const override {
        ensure_connected();
        // The SVBONY SDK has no full-well figure; the ADU saturation is not electrons (issue #1277).
        throw AlpacaException("FullWellCapacity is not available for SVBONY cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    int get_gain() const override {
        ensure_connected();
        return static_cast<int>(get_control_value_or_throw(SVBControlType::Gain));
    }

    void set_gain(int gain) override {
        ensure_connected();
        set_gain_value_or_throw(gain);
    }

    int get_gain_max() const override {
        ensure_connected();  // caps cleared at disconnect (M17)
        auto caps = get_control_caps_or_throw(SVBControlType::Gain);
        return static_cast<int>(caps.max_value);
    }

    int get_gain_min() const override {
        ensure_connected();
        auto caps = get_control_caps_or_throw(SVBControlType::Gain);
        return static_cast<int>(caps.min_value);
    }

    std::vector<std::string> get_gains() const override {
        ensure_connected();
        throw AlpacaException("Gain descriptions not supported", AlpacaError::PropertyNotImplemented);
    }

    bool get_has_shutter() const override {
        ensure_connected();
        return false; // SVBONY cameras do not have mechanical shutters
    }

    double get_heat_sink_temperature() const override {
        ensure_connected();
        // The SVBONY SDK has no heat-sink or ambient reading; SVB_CURRENT_TEMPERATURE is the sensor (#3375).
        throw AlpacaException("HeatSinkTemperature is not available for SVBONY cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    ImageArray get_image_array() const override {
        ensure_connected();
        std::shared_ptr<const ImageArray> image;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
            image = session_.image();
        }
        // Keep the published image alive with a cheap immutable snapshot, then
        // copy its payload for the Alpaca return value outside the state lock.
        return *image;
    }

    std::string get_image_array_variant() const override {
        ensure_connected();
        return "Int32";
    }

    bool get_image_ready() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return session_.image_ready();
    }

    // True from a PulseGuide until the drain has sent every queued pulse and the last one returned from SVBPulseGuide
    // (#2735). Then the newest sent pulse's failure is raised (the ASCOM async FAQ): a later PulseGuide reads true
    // again until its own pulse replaces it, and a Connect or Disconnect clears it. Disconnected or lost, it is
    // NotConnected with the loss reason first (decision 0009 rule 3, #2792); a pulse that lost the link kept that text.
    // pulse_draining_ is read once, under mutex_ (the short state lock), as on Player One (#2942).
    bool get_is_pulse_guiding() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!camera_info_valid_ || !camera_info_.supports_pulse_guide) {
            throw AlpacaException("Pulse guide not supported", AlpacaError::PropertyNotImplemented);
        }
        if (pulse_draining_.load()) {
            return true;
        }
        if (pulse_failure_) {
            throw AlpacaException(pulse_failure_->second, pulse_failure_->first);
        }
        return false;
    }

    double get_last_exposure_duration() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return session_.last_exposure_duration();
    }

    std::chrono::system_clock::time_point get_last_exposure_start_time() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return session_.last_exposure_start_time();
    }

    int get_max_adu() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!camera_info_valid_ || camera_info_.bit_depth <= 0) {
            return 0;
        }
        if (image_type_ == SVBImageType::Raw8 || image_type_ == SVBImageType::Y8 ||
            image_type_ == SVBImageType::Rgb24) {
            return std::numeric_limits<std::uint8_t>::max();
        }
        return static_cast<int>((1ULL << camera_info_.bit_depth) - 1ULL);
    }

    int get_max_bin_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (camera_info_.supported_bins.empty()) {
            return 1;
        }
        return *std::max_element(camera_info_.supported_bins.begin(),
                                 camera_info_.supported_bins.end());
    }

    int get_max_bin_y() const override {
        return get_max_bin_x();
    }

    int get_num_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return num_x_;
    }

    void set_num_x(int num_x) override { set_roi_size_locked(num_x, std::nullopt); }

    int get_num_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return num_y_;
    }

    void set_num_y(int num_y) override { set_roi_size_locked(std::nullopt, num_y); }

    int get_offset() const override {
        ensure_connected();
        return static_cast<int>(get_control_value_or_throw(SVBControlType::Offset));
    }

    void set_offset(int offset) override {
        ensure_connected();
        // Sensor register: rejected mid-exposure (M15).
        set_control_value_or_throw(SVBControlType::Offset, offset,
                                   /*reject_during_exposure=*/true);
    }

    int get_offset_max() const override {
        ensure_connected();  // caps cleared at disconnect (M17)
        auto caps = get_control_caps_or_throw(SVBControlType::Offset);
        return static_cast<int>(caps.max_value);
    }

    int get_offset_min() const override {
        ensure_connected();
        auto caps = get_control_caps_or_throw(SVBControlType::Offset);
        return static_cast<int>(caps.min_value);
    }

    std::vector<std::string> get_offsets() const override {
        ensure_connected();
        throw AlpacaException("Offset descriptions not supported", AlpacaError::PropertyNotImplemented);
    }

    // On the TaskClock from the SDK capture start (CaptureControl::exposure_started), after the deferred writes.
    double get_percent_completed() const override {
        ensure_connected();
        return session_.percent_completed();
    }

    double get_pixel_size_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return camera_info_valid_ ? camera_info_.pixel_size_um : 0.0;
    }

    double get_pixel_size_y() const override {
        return get_pixel_size_x();
    }

    int get_readout_mode() const override {
        if (!has_frame_speed_mode()) return 0;
        return get_fast_readout() ? 1 : 0;
    }

    void set_readout_mode(int mode) override {
        if (mode != 0 && mode != 1) {
            throw AlpacaException("Invalid readout mode", AlpacaError::InvalidValue);
        }
        ensure_connected();
        if (!can_get_control(SVBControlType::FrameSpeedMode)) {
            if (mode != 0) {
                throw AlpacaException("Readout mode not supported", AlpacaError::NotImplemented);
            }
            return;
        }
        set_fast_readout(mode == 1);
    }

    std::vector<std::string> get_readout_modes() const override {
        if (has_frame_speed_mode()) {
            return {"Normal", "High Speed"};
        }
        return {"Normal"};
    }

    // The SDK names the camera model, not the sensor part, and a model is not a sensor name (ICameraV4: "" if unknown).
    std::string get_sensor_name() const override {
        ensure_connected();
        return {};
    }

    SensorType get_sensor_type() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        // image_type_ is Raw8 (the constructor) or a select_default_image_type() pick: Raw16, Raw8, Rgb24, Y16, Y8.
        if (!camera_info_valid_ || image_type_ == SVBImageType::Y8 || image_type_ == SVBImageType::Y16) {
            return SensorType::Monochrome;
        }
        if (image_type_ == SVBImageType::Rgb24) return SensorType::Color;
        if (!camera_info_.is_color) return SensorType::Monochrome;  // Raw8 or Raw16 from here
        if (camera_info_.bayer_pattern == SVBBayerPattern::None) {
            throw AlpacaException("Bayer sensor pattern is unavailable", AlpacaError::PropertyNotImplemented);
        }
        return SensorType::RGGB;
    }

    double get_set_ccd_temperature() const override {
        ensure_connected();
        // SVBONY target temperature is in 0.1C units
        long value = get_control_value_or_throw(SVBControlType::TargetTemperature);
        return static_cast<double>(value) / 10.0;
    }

    void set_set_ccd_temperature(double temperature) override {
        util::check_ccd_setpoint(temperature);
        const double temperature_tenths = temperature * 10.0;
        if (!std::isfinite(temperature_tenths) ||
            temperature_tenths < static_cast<double>(std::numeric_limits<long>::min()) ||
            temperature_tenths >= static_cast<double>(std::numeric_limits<long>::max())) {
            throw AlpacaException("CCD temperature is out of range", AlpacaError::InvalidValue);
        }
        ensure_connected();
        // SVBONY target temperature is in 0.1C units
        set_control_value_or_throw(SVBControlType::TargetTemperature, std::lround(temperature_tenths));
    }

    int get_start_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return start_x_;
    }

    void set_start_x(int start_x) override { set_start_pos_locked(start_x, std::nullopt); }

    int get_start_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return start_y_;
    }

    void set_start_y(int start_y) override { set_start_pos_locked(std::nullopt, start_y); }

    double get_sub_exposure_duration() const override {
        ensure_connected();
        throw AlpacaException("Sub-exposure duration not supported", AlpacaError::NotImplemented);
    }

    void set_sub_exposure_duration(double) override {
        ensure_connected();
        throw AlpacaException("Sub-exposure duration not supported", AlpacaError::NotImplemented);
    }

    // Decision 0020 rules 3 and 5. An idle AbortExposure changes nothing (a kept failure stays), except that it
    // retries an SDK capture stop that an earlier abort or exposure could not confirm.
    void abort_exposure() override {
        ensure_connected();
        bool exposing = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
            // An AbortExposure inside a StartExposure's start window is recorded; the session applies it as that
            // start publishes the exposure (decision 0020 rule 9). It used to return and the exposure ran. Recorded
            // before the state is read: a start that publishes Exposing in between makes record_abort() false and
            // the read below sees that exposure, where a read first saw Idle and the abort was dropped.
            if (!capture_stop_failed_ && session_.record_abort()) {
                return;
            }
            const CameraState state = session_.camera_state();
            exposing = state == CameraState::Exposing || state == CameraState::Download;
            if (!exposing && !capture_stop_failed_) {
                return;  // nothing running and no start reserved
            }
            // The check, the stopping mark and the SDK stop in one hold of mutex_, which the body's capture start
            // also takes: the stop meets the exposure that was checked, never one a racing StartExposure began.
            if (exposing) session_.set_stopping(true);  // a read the stop breaks is not a failure (#1745)
            try {
                on_link(LinkCaller::StateLocked, [&] { sdk_.stop_video_capture(camera_id_); });
                record_capture_stop_locked(/*failed=*/false);
            } catch (const std::exception& e) {
                if (!link_.is_open()) throw;  // the stop met a removed camera: NotConnected with the loss reason
                record_capture_stop_locked(/*failed=*/true);
                if (exposing) {
                    session_.set_stopping(false);  // the exposure is not stopped: fail it with the stop's text
                    session_.fail(kCaptureStopNotConfirmed);
                }
                throw AlpacaException(std::string("AbortExposure could not stop SVBONY video capture: ") + e.what(),
                                      AlpacaError::DriverException);
            }
        }
        // Cancels and joins the body, with mutex_ released; bounded by one 500 ms SVBGetVideoData read.
        if (exposing) session_.abort();
    }

    void pulse_guide(int direction, int duration) override {
        if (direction < 0 || direction > 3) {
            throw AlpacaException("Invalid pulse guide direction", AlpacaError::InvalidValue);
        }
        if (duration <= 0) {
            throw AlpacaException("Invalid pulse guide duration", AlpacaError::InvalidValue);
        }
        if (duration > kDefaultMaxPulseGuideMs) {  // #2292
            throw AlpacaException("Pulse guide duration must be <= " + std::to_string(kDefaultMaxPulseGuideMs) + " ms",
                                  AlpacaError::InvalidValue);
        }
        ensure_connected();
        if (!get_can_pulse_guide()) {
            throw AlpacaException("Pulse guide not supported", AlpacaError::NotImplemented);
        }

        // ASCOM GuideDirections 0..3, checked above.
        constexpr SVBGuideDirection kDirections[] = {SVBGuideDirection::North, SVBGuideDirection::South,
                                                     SVBGuideDirection::East, SVBGuideDirection::West};
        const SVBGuideDirection guide_direction = kDirections[direction];

        // #2735: SVBPulseGuide returns only after the pulse, so the pulses run in pulse_slot_ and PulseGuide returns at
        // once (ConformU's 1 s target), as on the QHY camera (#1736). The pulse goes on a driver-side queue, and one
        // drain body sends the queue in request order, as on the ZWO telescope (#2263). Only a call that finds no drain
        // starts one, so start() never supersedes a drain that still has pulses to send (decision 0006 rule 6). With
        // kMaxQueuedPulses pulses already queued behind the one in the SDK, the pulse is refused with InvalidOperation
        // and nothing changes. pulse_initiator_mutex_ keeps every other PulseGuide and the close out from the queue
        // write to the start, so a refused start rolls back exactly; no body takes it.
        std::lock_guard<std::mutex> initiator(pulse_initiator_mutex_);
        if (!pulses_open_) {
            throw_not_connected();
        }
        bool start_drain = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected();
            if (pulse_queue_.size() >= kMaxQueuedPulses) {
                throw AlpacaException("PulseGuide refused: " + std::to_string(kMaxQueuedPulses) +
                                          " pulses are already queued behind the pulse in progress",
                                      AlpacaError::InvalidOperation);
            }
            pulse_queue_.push_back(QueuedPulse{camera_id_, guide_direction, duration});
            start_drain = !pulse_draining_.load();
            pulse_draining_.store(true);
        }
        if (!start_drain) {
            return;  // the running drain sends it after the pulses before it
        }
        try {
            // start() waits only when more than three replaced drains have not returned yet, at most kStaleReapTimeout
            // (2 s), and it holds pulse_initiator_mutex_ while it waits, so close_pulses() can wait as long. A drain
            // is replaced only after its last section, which holds no lock and sends nothing, so it returns at once.
            pulse_slot_.start([this](util::OperationContext& ctx) { drain_pulses(ctx); });
        } catch (...) {
            // A refused start changes nothing. This call found no drain, so the queue holds only its own pulse. A loss
            // that saw the flag left the handle to the drain, so the handle is closed here (#2748).
            std::lock_guard<std::mutex> lock(mutex_);
            pulse_queue_.clear();
            pulse_draining_.store(false);
            close_lost_handle_locked(/*other_in_sdk=*/session_.busy());
            throw;
        }
    }

    void start_exposure(double duration, bool light) override {
        // #2259 canonical order (util/camera_frame_request.h). 0 (ASCOM's minimum exposure) runs at the SDK minimum.
        const double requested_exposure_us = util::check_exposure_duration(duration);
        ensure_connected();
        (void)light; // SVBONY SDK does not have a dark frame parameter

        auto caps = get_control_caps_or_throw(SVBControlType::Exposure);
        const long exposure_us = util::exposure_microseconds(requested_exposure_us, caps.min_value, caps.max_value);

        int active_camera_id = -1;
        FrameConfig frame_config;
        // Decision 0020 rule 9: reserved under mutex_ with the settings snapshot, so a gain/offset/geometry write
        // cannot slip in before session_.start() has published Exposing (M15); a second start is refused.
        util::CaptureReservation reservation;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
            validate_exposure_roi_locked();
            reservation = session_.reserve();
            if (capture_stop_failed_) {
                throw AlpacaException(
                    "SVBONY capture stop was not confirmed; retry AbortExposure or disconnect and reconnect before "
                    "another exposure",
                    AlpacaError::DriverException);
            }
            active_camera_id = camera_id_;
            frame_config = frame_config_locked();
        }

        // Decision 0020: the exposure body, run by the session's one slot, so the previous body has returned before
        // this one writes the exposure register or starts a capture. Deferred SDK writes (Exposure, ROI,
        // FrameSpeedMode) happen here so that StartExposure returns quickly and ConformU sees fast API timing.
        auto body = [this, active_camera_id, exposure_us, frame_config](util::CaptureControl& c) {
            const auto cancelled = [&c] { return c.stop_reason() != util::StopReason::None; };
            // Every SDK call of the body is a device call: a removal code from one is a lost link (decision 0009).
            const auto call = [this](auto&& fn) { return on_link(LinkCaller::Body, fn); };
            // A body that meets a lost link closes the dead handle on its way out, after its last SDK call.
            struct CloseIfLost {
                SVBONYCameraDriver& driver;
                ~CloseIfLost() {
                    // A destructor must not throw: a failed lock or close leaves the handle to the next
                    // Disconnect or Connect, as a loss that lands just as the body returns does.
                    try {
                        driver.close_handle_after_body();
                    } catch (...) {  // NOLINT(bugprone-empty-catch): a destructor must not throw
                    }
                }
            } close_if_lost{*this};
            const int id = active_camera_id;
            auto& sdk = sdk_;
            // Deferred-write bookkeeping lives outside the try so the catch can
            // re-mark ONLY the stage that did not apply (M16): clearing the
            // dirty flags at snapshot time and never restoring them meant one
            // transient SVBSetROIFormat/FrameSpeedMode failure silently broke
            // every later exposure (stale ROI / speed never re-applied).
            bool need_roi_update = false;
            bool need_speed_update = false;
            bool roi_applied = false;
            bool speed_applied = false;
            bool capture_start_attempted = false;
            bool capture_stopped = false;
            try {
                if (cancelled()) return;
                long speed_value = 0;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    need_roi_update = roi_dirty_;
                    need_speed_update = frame_speed_dirty_;
                    speed_value = pending_frame_speed_;
                }
                call([&] { sdk.set_control_value(id, SVBControlType::Exposure, exposure_us, false); });
                // Apply deferred SDK writes outside the mutex so
                // get_image_ready() polls are not blocked.
                if (need_roi_update && frame_config.roi_width > 0 && frame_config.roi_height > 0) {
                    call([&] {
                        sdk.set_roi_format(id, frame_config.roi_start_x, frame_config.roi_start_y,
                                           frame_config.roi_width, frame_config.roi_height, frame_config.bin_x);
                    });
                    call([&] { sdk.set_output_image_type(id, frame_config.image_type); });
                    roi_applied = true;
                    std::lock_guard<std::mutex> lock(mutex_);
                    roi_dirty_ = false;
                }
                if (cancelled()) return;
                if (need_speed_update) {
                    long cur_speed = 0;
                    bool cur_auto = false;
                    if (!call([&] {
                            return sdk.get_control_value(id, SVBControlType::FrameSpeedMode, cur_speed, cur_auto);
                        }) ||
                        cur_speed != speed_value) {
                        call([&] { sdk.set_control_value(id, SVBControlType::FrameSpeedMode, speed_value, false); });
                    }
                    speed_applied = true;
                    std::lock_guard<std::mutex> lock(mutex_);
                    frame_speed_dirty_ = false;
                }

                const auto frame_roi = call([&] { return sdk.get_roi_format(id); });
                const auto frame_type = call([&] { return sdk.get_output_image_type(id); });
                if (frame_roi.width <= 0 || frame_roi.height <= 0 || frame_roi.bin <= 0 || frame_roi.start_x < 0 ||
                    frame_roi.start_y < 0) {
                    util::throw_invalid_camera_image("SVBONY SDK returned invalid ROI metadata");
                }
                if (frame_roi.start_x != frame_config.roi_start_x || frame_roi.start_y != frame_config.roi_start_y ||
                    frame_roi.width != frame_config.roi_width || frame_roi.height != frame_config.roi_height ||
                    frame_roi.bin != frame_config.bin_x) {
                    util::throw_invalid_camera_image("SVBONY SDK ROI readback does not match the requested frame");
                }
                if (frame_type != frame_config.image_type) {
                    util::throw_invalid_camera_image("SVBONY SDK returned an unsupported image format");
                }
                const std::size_t buffer_size =
                    required_frame_storage(frame_config.roi_width, frame_config.roi_height, frame_config.image_type);
                if (buffer_size > static_cast<std::size_t>(std::numeric_limits<long>::max())) {
                    util::throw_invalid_camera_image("SVBONY frame storage exceeds SDK buffer-size range");
                }
                {
                    // The final cancellation check and the capture start under mutex_, which AbortExposure holds
                    // from its state check through its SDK stop.
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (cancelled()) return;
                    if (capture_stop_failed_) {
                        throw AlpacaException(
                            "SVBONY capture stop was not confirmed; retry AbortExposure or disconnect and "
                            "reconnect",
                            AlpacaError::DriverException);
                    }
                    capture_start_attempted = true;
                    // ICameraV4: the time the camera started to collect photons, not the StartExposure call;
                    // the deferred FrameSpeedMode write above can take about a second (issue #1477).
                    c.exposure_started();
                    call([&] { sdk.start_video_capture(id); });
                }

                std::vector<std::uint8_t> buffer(buffer_size);

                // SVBGetVideoData reports no image before its finite wait as
                // TIMEOUT; retry that result while the sensor integrates and
                // surface every other SDK error without spinning. Each 500 ms
                // read is the poll step (decision 0020 rule 4); the body makes no
                // sleep of its own, and AbortExposure's SDK stop ends the read.
                // TODO: verify on hardware that start/stop flushes queued video frames; the SDK exposes
                // neither a frame timestamp nor a sequence here, and documents no queue-reset guarantee.
                const long exposure_wait_ms = exposure_us / 1000;
                const int total_wait_ms = exposure_wait_ms > std::numeric_limits<int>::max() - 10000L
                                              ? std::numeric_limits<int>::max()
                                              : std::max(10000, static_cast<int>(exposure_wait_ms + 10000L));
                const auto deadline = clock_.now() + std::chrono::milliseconds(total_wait_ms);
                bool got_frame = false;
                int attempts = 0;
                // A zero wait_for applies the session watchdog on every pass, so the loop ends at its deadline
                // even when no getter polls (rule 4).
                while (c.wait_for(std::chrono::nanoseconds::zero()) && clock_.now() < deadline) {
                    if (call([&] {
                            return sdk.get_video_data(id, buffer.data(), static_cast<long>(buffer.size()), 500);
                        }) == SVBVideoDataResult::Frame) {
                        got_frame = true;
                        break;
                    }
                    ++attempts;
                }

                const std::uint64_t stop_seen = capture_stop_epoch();
                try {
                    call([&] { sdk.stop_video_capture(id); });
                    capture_stopped = true;
                    std::lock_guard<std::mutex> lock(mutex_);
                    record_body_capture_stop_locked(/*failed=*/false, stop_seen);
                } catch (const std::exception& e) {
                    if (!link_.is_open()) throw;  // a removal: NotConnected with the loss reason
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        record_body_capture_stop_locked(/*failed=*/true, stop_seen);
                    }
                    throw AlpacaException(std::string("SVBONY could not stop video capture: ") + e.what(),
                                          AlpacaError::DriverException);
                }

                if (cancelled()) return;  // an abort, a disconnect or the watchdog: the session holds the state
                if (!got_frame) {
                    ALPACA_LOG_WARN("SVBONY",
                                    "Exposure failed: no frame after " + std::to_string(attempts) + " attempts");
                    throw AlpacaException("SVBONY camera did not deliver a frame before the timeout",
                                          AlpacaError::DriverException);
                }

                // Convert and validate locally; publish neither data nor ready
                // until the entire frame has passed validation.
                ImageArray image = frame_image(buffer, frame_config);
                static_cast<void>(c.image_ready(std::make_shared<const ImageArray>(std::move(image))));
            } catch (const std::exception& e) {
                // Decision 0020 rule 5: a body that ends early stops the SDK capture it started. A lost link makes no
                // further attempt.
                bool stopped = !capture_start_attempted || capture_stopped;
                const std::uint64_t stop_seen = capture_stop_epoch();
                if (!stopped && link_.is_open()) {
                    try {
                        call([&] { sdk.stop_video_capture(id); });
                        stopped = true;
                    } catch (const std::exception& stop_error) {
                        // Preserve uncertain capture state until Stop succeeds
                        // or disconnect closes and reopens the physical handle.
                        ALPACA_LOG_WARN("SVBONY", "stop_video_capture after exposure failure failed: " +
                                                      std::string(stop_error.what()));
                    }
                }
                {
                    // Re-mark only the deferred stage that did NOT apply, so the
                    // next exposure retries it instead of running with stale
                    // ROI/speed forever (M16). Re-marking an applied stage would
                    // just cost a redundant re-apply, so the split matters only
                    // for correctness of the failed one.
                    std::lock_guard<std::mutex> lock(mutex_);
                    // A body that started no capture has no stop result of its own: recording one would clear a
                    // stop the body before it could not confirm (#2890).
                    if (link_.is_open() && capture_start_attempted) {
                        record_body_capture_stop_locked(/*failed=*/!stopped, stop_seen);
                    }
                    if (need_roi_update && !roi_applied) roi_dirty_ = true;
                    if (need_speed_update && !speed_applied) frame_speed_dirty_ = true;
                }
                if (cancelled()) {
                    ALPACA_LOG_DEBUG("SVBONY", "Exposure body cancelled: " + std::string(e.what()));
                    return;
                }
                ALPACA_LOG_WARN("SVBONY", "Exposure failed: " + std::string(e.what()));
                throw;  // the session keeps the message for ImageReady and ImageArray (decision 0020 rule 3)
            }
        };
        // The rounded and clamped exposure register is the duration (LastExposureDuration, issue #1477).
        // An AbortExposure recorded while the start was reserved ends it here, before any body runs (rule 9).
        if (session_.start(std::move(reservation), static_cast<double>(exposure_us) / 1'000'000.0, std::move(body))) {
            ALPACA_LOG_DEBUG("SVBONY", "StartExposure ended by an AbortExposure that arrived while it started");
        }
    }

    void stop_exposure() override {
        ensure_connected();
        throw AlpacaException("SVBONY SDK cannot stop an exposure while preserving its acquired image",
                              AlpacaError::MethodNotImplemented);
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_.consume_lost_at();
    }

    // The test seams, for seams_for_testing().
    SvbonyCameraSeams& seams() { return seams_; }

private:
    struct FrameConfig {
        int width{};
        int height{};
        int start_x{};
        int start_y{};
        int roi_start_x{};
        int roi_start_y{};
        int roi_width{};
        int roi_height{};
        int bin_x{};
        SVBImageType image_type{SVBImageType::Unknown};
    };

    SVBSDK& sdk_;
    util::TaskClock& clock_;
    int device_number_;
    SvbonyCameraSeams seams_;  // test seams, bound in the constructor; empty in production
    int camera_index_;
    bool identity_unsaved_ = false;  // transition_mutex_, retry failed saves on reconnect
    CameraBinding binding_;          // CameraSN from enumeration, independent of the post-open hex UniqueID
    int camera_id_;
    std::string serial_number_;
    // firmware_ has its OWN narrow mutex, not the class mutex_, so a poll-time
    // get_device_firmware() never waits on a getter's or operation's lock.
    mutable std::mutex firmware_mutex_;
    std::string firmware_;  // cached at connect; web-UI only (guarded by firmware_mutex_)
    SVBCameraInfo camera_info_;
    bool camera_info_valid_;

    std::unordered_map<SVBControlType, SVBControlCaps> control_caps_;

    // Connected (decision 0009): an epoch word, so a removal captured before a relink never drops the new link; the
    // loss reason (rule 5) and the loss stamp (rule 3) with it (issue #3308). Its mutex is a leaf.
    mutable util::LostLinkLatch link_;
    // True from a Connect's publish until a Disconnect or the next Connect tears that connection down; it stays true
    // across a lost link, whose driver state and dead handle wait for that teardown. Written under transition_mutex_
    // and mutex_.
    std::atomic<bool> opened_{false};
    // The id this driver opened and has not closed (-1 none). Closed once, by whoever exchanges it out: the
    // Disconnect, the next Connect, or the loss (release_open()).
    mutable std::atomic<int> open_id_{-1};
    // Vendor-local leaf under mutex_ (driver lifecycle: shared leaf mutexes): the unit label.
    // Taken with nothing else acquired under it.
    mutable std::mutex lost_mutex_;
    std::string unit_label_;  // "SVBONY camera <serial>", set at connect
    // True while set_connected runs its SDK handshake or close with mutex_ released.
    std::atomic<bool> transition_in_flight_{false};
    mutable std::mutex mutex_;
    std::mutex transition_mutex_;

    SVBImageType image_type_;
    int bin_x_;
    int bin_y_;
    int num_x_;
    int num_y_;
    // SDK-facing ROI (aligned to the SVBONY divisors; see
    // update_effective_roi_locked). num_x_/num_y_/start_x_/start_y_ keep the
    // client-requested Alpaca values; these hold what SVBSetROIFormat gets.
    int roi_width_effective_;
    int roi_height_effective_;
    int roi_start_x_effective_;
    int roi_start_y_effective_;
    int start_x_;
    int start_y_;

    bool roi_dirty_{true};
    bool frame_speed_dirty_{false};
    long pending_frame_speed_{0};

    mutable bool capture_stop_failed_{false};  // guarded by mutex_; blocks reuse until a successful stop/close
    // Bumped by every capture-stop result the driver records outside a body (AbortExposure, Disconnect, Connect),
    // under mutex_: a body's own stop result, read before a newer one, never overwrites it.
    mutable std::uint64_t capture_stop_epoch_{0};

    // Pulse guide (#2735). pulse_initiator_mutex_ orders pulse_guide(), close_pulses() and open_pulses(), is taken
    // before mutex_ and never by a body; it guards pulses_open_ (false from a Disconnect's close of the pulse slot
    // until the next Connect publishes). Under mutex_: pulse_queue_ holds the pulses the client asked for that the
    // drain has not taken yet, in request order; pulse_draining_ is true from the request that finds no drain until
    // the drain finds the queue empty after its last pulse returned (IsPulseGuiding, read without the lock too); and
    // pulse_failure_ keeps the failure of the newest pulse the drain sent.
    struct QueuedPulse {
        int id = -1;  // camera_id_ at the request: a close ends the queue before the id changes
        SVBGuideDirection direction = SVBGuideDirection::North;
        int duration_ms = 0;
    };
    // Three, as the slot's kMaxStaleBodies: ConformU sends one pulse at a time; a guider that has four pulses waiting
    // has lost its timing, and is told so at once.
    static constexpr std::size_t kMaxQueuedPulses = 3;
    std::mutex pulse_initiator_mutex_;
    bool pulses_open_{false};
    std::deque<QueuedPulse> pulse_queue_;
    std::atomic<bool> pulse_draining_{false};
    std::optional<std::pair<int, std::string>> pulse_failure_;

    // Decision 0020: the exposure, its state, the LastExposure* values, the kept failure and the watchdog (the
    // exposure + 15 s of SDK overhead, deferred writes and the SVBGetVideoData loop). Declared after every member
    // the exposure body touches: destroyed first, so the body is joined before they die. Mutable because the
    // loss path of a const getter fails the exposure in flight.
    mutable util::CaptureSession session_{"SVBONY", clock_, std::chrono::seconds(15)};
    // The pulse drain (#2735, decision 0006). Declared after every member the drain uses, the session included (a
    // loss fails the exposure in flight): destroyed first, so the drain is joined before they die.
    util::OperationGeneration pulse_generation_;
    util::AsyncOperation pulse_slot_{"svbony-pulse-guide", pulse_generation_, clock_};

    // Which lock a device call's caller holds, so a loss closes the dead handle under mutex_ (on_link()).
    enum class LinkCaller : std::uint8_t {
        StateLocked,  // the caller holds mutex_ (with_camera-style short calls)
        Unlocked,     // the caller holds no driver lock (AbortExposure is StateLocked; the pulse drain is this)
        Body,         // the exposure body: its own throw ends the exposure, and it closes the handle on its way out
    };

    void ensure_connected() const {
        if (!link_.is_open()) {
            throw_not_connected();
        }
    }

    // NotConnected, with the loss reason once the link was lost (decision 0009 rule 5).
    [[noreturn]] void throw_not_connected() const { link_.throw_not_connected("Camera not connected"); }

    // Runs one device SDK call of the open camera. NotConnected from the call (the wrapper's
    // SVB_ERROR_CAMERA_REMOVED or SVB_ERROR_CAMERA_CLOSED, and only those) is a lost link at once (decision 0009
    // rule 2a, issue #1986); every other error, SVB_ERROR_INVALID_ID's InvalidValue and a timeout included, surfaces
    // as itself and keeps the link. The driver's own NotConnected never comes through here. Takes no driver lock
    // except as note_loss() says for `caller`.
    template <typename Fn>
    auto on_link(LinkCaller caller, Fn&& fn) const -> decltype(fn()) {
        const auto captured = link_.load();
        try {
            return fn();
        } catch (const std::exception& e) {
            if (!util::is_link_loss(e)) {
                throw;
            }
            note_loss(captured, e, caller);
            throw_not_connected();
        }
    }

    // Decision 0009 rule 3: Connected reads false, the reason is kept, one WARN, the exposure in flight fails with
    // the reason and the dead handle is closed. A link that a Disconnect, a relink or another call closed first is
    // left alone (LostLinkLatch), so a loss is applied and logged once.
    void note_loss(util::LostLinkLatch::Word captured, const std::exception& e, LinkCaller caller) const {
        std::string label;
        {
            std::lock_guard<std::mutex> lost(lost_mutex_);
            label = unit_label_;
        }
        const std::string reason = printable(e.what());
        // Decision 0009 rules 3 and 5: the reason and the task-clock stamp are latched with the loss, in one step.
        if (!link_.mark_lost(captured, reason, clock_.now())) {
            return;
        }
        ALPACA_LOG_WARN("SVBONY", label + " lost: " + reason);
        if (caller == LinkCaller::Body) {
            return;  // the body's own throw ends the exposure with the reason, and it closes the handle on its way out
        }
        session_.fail(reason);  // a no-op when nothing is exposing; the body then ends on its next check
        if (caller == LinkCaller::StateLocked) {
            close_handle_after_loss_locked();
        } else {
            std::lock_guard<std::mutex> lock(mutex_);
            close_handle_after_loss_locked();
        }
    }

    // Closes the dead handle at the loss unless a body may still be inside an SDK call on it: an exposure body
    // (session_.busy()) or the pulse drain, which may be inside SVBPulseGuide from the request that sets
    // pulse_draining_ until the section that clears it (#2748). That body closes it on its way out
    // (close_lost_handle_locked()). Requires mutex_.
    void close_handle_after_loss_locked() const {
        if (session_.busy() || pulse_draining_.load()) {
            return;
        }
        release_open(/*swallow_all=*/true);
    }

    // Run under mutex_ by a body on its way out, after its last SDK call: closes the handle a loss left open, unless
    // the other body may still be inside an SDK call on it (`other_in_sdk`), which then closes it on its way out. When
    // both bodies leave together, one may see the other still running and the other see it gone, and the handle waits
    // for the next Disconnect or Connect: the best effort decision 0009 point 3 allows.
    void close_lost_handle_locked(bool other_in_sdk) const {
        if (!other_in_sdk && !link_.is_open() && opened_.load()) {
            release_open(/*swallow_all=*/true);
        }
    }

    // Run by every exposure body on its way out, after its last SDK call.
    void close_handle_after_body() const {
        std::lock_guard<std::mutex> lock(mutex_);
        close_lost_handle_locked(/*other_in_sdk=*/pulse_draining_.load());
    }

    // Closes the id this driver opened, if it has not been closed. A removal-class error (the camera is gone) is
    // logged and swallowed, so a Disconnect of a lost camera completes (decision 0009 rule 4); any other close error
    // surfaces unless `swallow_all` (a loss or a Connect tidying up a dead handle).
    void release_open(bool swallow_all) const {
        const int id = open_id_.exchange(-1);
        if (id < 0) {
            return;
        }
        try {
            sdk_.close_camera(id);
        } catch (const std::exception& e) {
            if (!swallow_all && !util::is_link_loss(e)) {
                throw;
            }
            ALPACA_LOG_WARN("SVBONY", "close of camera id " + std::to_string(id) + " failed: " + printable(e.what()));
        }
    }

    // Decision 0020 rule 5: AbortExposure's discipline for a Disconnect and the destructor. The SDK stop runs under
    // mutex_ (one short call, like AbortExposure's) with the exposure marked stopping, so the read the stop breaks
    // is not kept as a failure; a stop that fails is kept for ImageReady instead. Then the body is cancelled and
    // joined, and the session closed, with mutex_ released. Returns false when the stop failed.
    bool stop_and_join_exposure() {
        bool stopped = true;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const int id = open_id_.load();
            if (id >= 0 && session_.busy()) {
                session_.set_stopping(true);
                try {
                    sdk_.stop_video_capture(id);
                    record_capture_stop_locked(/*failed=*/false);
                } catch (const std::exception& e) {
                    stopped = false;
                    record_capture_stop_locked(/*failed=*/true);
                    session_.set_stopping(false);
                    session_.fail(kCaptureStopNotConfirmed);
                    ALPACA_LOG_WARN("SVBONY",
                                    "stop_video_capture before the exposure join failed: " + printable(e.what()));
                }
            }
        }
        session_.abort();
        session_.disconnect_and_join();
        return stopped;
    }

    // Connect and Disconnect, after close_pulses() joined the drain: a kept pulse failure ends here.
    void reset_pulse_guide_state_locked() { pulse_failure_.reset(); }

    // The pulse drain (#2735): sends the queued pulses in request order, one SVBPulseGuide call at a time with no
    // driver lock held. pulse_guide() starts it when it finds no drain (pulse_draining_); the drain clears that flag
    // in the section where it finds the queue empty, and in that section it also closes the handle a loss left open
    // while it ran (#2748); after it, it sends nothing and writes nothing. A cancelled drain (close_pulses()) leaves
    // the queue, the flag and the handle to the close, and sends nothing more. No drain is superseded while it has
    // pulses to send; a superseded one has already left its last section (decision 0006 rule 6). Each pulse the drain
    // sends writes its result to pulse_failure_, so it is the newest sent pulse's.
    void drain_pulses(util::OperationContext& ctx) {
        while (true) {
            QueuedPulse pulse;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (ctx.stop_reason() != util::StopReason::None) {
                    return;
                }
                if (pulse_queue_.empty()) {
                    pulse_draining_.store(false);
                    close_lost_handle_locked(/*other_in_sdk=*/session_.busy());
                    return;
                }
                pulse = pulse_queue_.front();
                pulse_queue_.pop_front();
            }
            std::optional<std::pair<int, std::string>> failure;
            try {
                ensure_connected();  // a pulse queued behind a lost link fails with the loss reason
                on_link(LinkCaller::Unlocked, [&] { sdk_.pulse_guide(pulse.id, pulse.direction, pulse.duration_ms); });
            } catch (const AlpacaException& e) {
                failure.emplace(e.error_code(), e.what());
            } catch (const std::exception& e) {
                failure.emplace(AlpacaError::DriverException, e.what());
            } catch (...) {
                failure.emplace(AlpacaError::DriverException, "SVBONY pulse guide failed: non-std exception");
            }
            if (failure) {
                ALPACA_LOG_WARN("SVBONY", "PulseGuide failed: " + printable(failure->second));
            }
            std::lock_guard<std::mutex> lock(mutex_);
            if (ctx.stop_reason() != util::StopReason::None) {
                return;
            }
            pulse_failure_ = std::move(failure);
        }
    }

    // Disconnect, a Connect and the destructor: refuse new pulses, join the drain and drop what it had queued. Called
    // without mutex_ (the drain takes it). A drain inside SVBPulseGuide, which takes no cancel, is waited for: at most
    // its pulse, kDefaultMaxPulseGuideMs. A queued pulse sends nothing. A handle a loss left to the cancelled drain is
    // closed by the caller, which closes the camera next (release_open()).
    void close_pulses() {
        {
            std::lock_guard<std::mutex> initiator(pulse_initiator_mutex_);
            pulses_open_ = false;
        }
        pulse_slot_.cancel_all_and_join();
        std::lock_guard<std::mutex> lock(mutex_);
        pulse_queue_.clear();
        pulse_draining_.store(false);
    }

    void open_pulses() {
        std::lock_guard<std::mutex> initiator(pulse_initiator_mutex_);
        pulses_open_ = true;
    }

    FrameConfig frame_config_locked() const {
        return FrameConfig{num_x_,
                           num_y_,
                           start_x_,
                           start_y_,
                           roi_start_x_effective_,
                           roi_start_y_effective_,
                           roi_width_effective_,
                           roi_height_effective_,
                           bin_x_,
                           image_type_};
    }

    void validate_exposure_roi_locked() const {
        if (roi_width_effective_ <= 0 || roi_height_effective_ <= 0) {
            throw AlpacaException("ROI is not valid for exposure", AlpacaError::InvalidValue);
        }
        if (!camera_info_valid_) return;
        util::check_frame_on_sensor(util::CameraFrame{bin_x_, bin_y_, num_x_, num_y_, start_x_, start_y_},
                                    camera_info_.max_width / bin_x_, camera_info_.max_height / bin_y_, kRequestTexts);
    }

    static int align_roi_dimension(int value, int multiple) { return value - (value % multiple); }

    // Recompute the SDK-facing ROI from the client-requested geometry
    // (ascom-contract.instructions.md "Camera ROI alignment"): keep the requested
    // NumX/NumY/StartX/StartY on the Alpaca interface, pad the SDK span UP to
    // the SVBONY divisors (width%8, height%2) so no requested pixel is lost
    // (aligning DOWN dropped up to 7 right columns / 1 bottom row and
    // zero-padded them into the image), and crop back to the requested window
    // in frame_image. If padding pushes the span past the sensor
    // edge, shift the SDK origin left/up instead of shrinking, so the requested
    // window stays inside the delivered frame. A request that exceeds even the
    // aligned full frame clamps down; the unreachable edge rows/cols stay
    // zero-padded, exactly as before. Requires mutex_ held.
    void update_effective_roi_locked() {
        roi_width_effective_ = 0;
        roi_height_effective_ = 0;
        roi_start_x_effective_ = 0;
        roi_start_y_effective_ = 0;
        if (!camera_info_valid_ || num_x_ <= 0 || num_y_ <= 0 || bin_x_ <= 0 || bin_y_ <= 0) {
            return;
        }
        const int max_w = camera_info_.max_width / bin_x_;
        const int max_h = camera_info_.max_height / bin_y_;
        const int max_w_aligned = align_roi_dimension(max_w, 8);
        const int max_h_aligned = align_roi_dimension(max_h, 2);
        const int pad_w = (8 - (num_x_ % 8)) % 8;
        const int pad_h = num_y_ % 2;
        const int eff_w = num_x_ > max_w_aligned - pad_w ? max_w_aligned : num_x_ + pad_w;
        const int eff_h = num_y_ > max_h_aligned - pad_h ? max_h_aligned : num_y_ + pad_h;
        if (eff_w <= 0 || eff_h <= 0) {
            return;  // start_exposure rejects the ROI as invalid
        }
        int sdk_sx = start_x_;
        int sdk_sy = start_y_;
        if (sdk_sx > max_w - eff_w) sdk_sx = max_w - eff_w;
        if (sdk_sy > max_h - eff_h) sdk_sy = max_h - eff_h;
        if (sdk_sx < 0) sdk_sx = 0;
        if (sdk_sy < 0) sdk_sy = 0;
        roi_width_effective_ = eff_w;
        roi_height_effective_ = eff_h;
        roi_start_x_effective_ = sdk_sx;
        roi_start_y_effective_ = sdk_sy;
    }

    // Called under transition_mutex_. An edit can reserve the number before the old driver closes its handle.
    std::shared_ptr<const util::CameraClaim> reserve_camera(const std::string& serial) const {
        if (!binding_.claims || serial.empty()) return {};
        auto ticket = binding_.reservation;
        if (!ticket) ticket = binding_.claims->reserve(device_number_, serial);
        if (!ticket || ticket->blocked()) {
            throw AlpacaException("Another SVBONY entry holds camera " + printable(serial), AlpacaError::NotConnected);
        }
        return ticket;
    }

    // Caller holds transition_mutex_ (Connect) or mutex_ (a disconnected Name refresh).
    SVBCameraInfo select_camera(const std::vector<SVBCameraInfo>& cameras, const std::string& serial) const {
        if (serial.empty()) {
            if (cameras.empty()) throw AlpacaException("No SVBONY cameras detected", AlpacaError::NotConnected);
            if (camera_index_ < 0 || camera_index_ >= static_cast<int>(cameras.size())) {
                throw AlpacaException("Camera index not found", AlpacaError::InvalidValue);
            }
            const auto& row = cameras[static_cast<std::size_t>(camera_index_)];
            if (row.serial_number.empty()) return row;
            return by_serial(cameras, row.serial_number);
        }
        return by_serial(cameras, serial);
    }

    SVBCameraInfo by_serial(const std::vector<SVBCameraInfo>& cameras, const std::string& serial) const {
        if (!valid_identity_text(serial)) {
            throw AlpacaException("SVBONY camera has an invalid serial number", AlpacaError::NotConnected);
        }
        const SVBCameraInfo* selected = nullptr;
        for (const auto& row : cameras) {
            if (row.serial_number != serial) continue;
            if (selected) {
                throw AlpacaException("Multiple SVBONY cameras report serial " + printable(serial),
                                      AlpacaError::NotConnected);
            }
            selected = &row;
        }
        if (!selected) {
            throw AlpacaException(
                "SVBONY camera " + printable(binding_.name) + " (" + printable(serial) + ") is not attached",
                AlpacaError::NotConnected);
        }
        return *selected;
    }

    void refresh_cached_camera_info_if_needed() {
        // A connect or disconnect in flight owns the SDK: the real wrapper serialises enumerate_cameras
        // behind its open and close, so the enumerate would wait them out. A lost link keeps its connection's
        // info until the Disconnect or Connect that tears it down.
        if (link_.is_open() || opened_.load() || transition_in_flight_.load()) {
            return;
        }

        try {
            const auto cameras = sdk_.enumerate_cameras();
            std::lock_guard<std::mutex> lock(mutex_);
            // A connect that ran during enumeration owns the cached information (decision 0016 rule 6).
            if (link_.is_open() || opened_.load() || transition_in_flight_.load()) return;
            camera_info_ = select_camera(cameras, binding_.serial);
            camera_info_valid_ = true;
            camera_id_ = camera_info_.camera_id;
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG("SVBONY", "Unable to refresh camera info: " + std::string(e.what()));
        }
    }

    static SVBImageType select_default_image_type(const SVBCameraInfo& info) {
        constexpr SVBImageType kColorFormats[] = {SVBImageType::Raw16, SVBImageType::Raw8, SVBImageType::Rgb24,
                                                  SVBImageType::Y16, SVBImageType::Y8};
        constexpr SVBImageType kMonoFormats[] = {SVBImageType::Raw16, SVBImageType::Y16, SVBImageType::Raw8,
                                                 SVBImageType::Y8, SVBImageType::Rgb24};
        const auto& preferred_formats = info.is_color ? kColorFormats : kMonoFormats;
        for (const auto type : preferred_formats) {
            if (supports_format(info.supported_formats, type)) {
                return type;
            }
        }
        throw AlpacaException(
            "SVBONY camera reports no supported image format; verify this camera is supported by the installed SVBONY "
            "SDK",
            AlpacaError::DriverException);
    }

    bool can_get_control(SVBControlType type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return control_caps_.find(type) != control_caps_.end();
    }

    // ReadoutMode and ReadoutModes: NotConnected while disconnected, when the caps are empty.
    bool has_frame_speed_mode() const {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return control_caps_.find(SVBControlType::FrameSpeedMode) != control_caps_.end();
    }

    // Requires mutex_ held. The reference is only valid while the lock is.
    const SVBControlCaps& control_caps_or_throw_locked(SVBControlType type) const {
        auto it = control_caps_.find(type);
        if (it == control_caps_.end()) {
            throw AlpacaException("Control not supported", AlpacaError::NotImplemented);
        }
        return it->second;
    }

    // By value: returning a reference out of the locked map was a dangling
    // read once a reconnect reloaded control_caps_ (same audit as issue #116).
    SVBControlCaps get_control_caps_or_throw(SVBControlType type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return control_caps_or_throw_locked(type);
    }

    // Caps check, id read, and SDK call under ONE mutex_ hold (driver-lifecycle.instructions.md
    // shape (a)) — the previous shape snapshotted the id and called the SDK
    // unlocked, racing a concurrent disconnect's close (issue #116).
    long get_control_value_or_throw(SVBControlType type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        control_caps_or_throw_locked(type);
        bool is_auto = false;
        long value = 0;
        if (!on_link(LinkCaller::StateLocked,
                     [&] { return sdk_.get_control_value(camera_id_, type, value, is_auto); })) {
            throw AlpacaException("Failed to get control value", AlpacaError::DriverException);
        }
        return value;
    }

    void set_gain_value_or_throw(long value) const {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const auto& caps = control_caps_or_throw_locked(SVBControlType::Gain);
        if (!caps.is_writable) {
            throw AlpacaException("Control is read-only", AlpacaError::InvalidOperation);
        }
        if (value < caps.min_value || value > caps.max_value) {
            throw AlpacaException("Control value out of range", AlpacaError::InvalidValue);
        }
        ensure_settings_safe_locked();
        long current = 0;
        bool is_auto = false;
        if (on_link(LinkCaller::StateLocked,
                    [&] { return sdk_.get_control_value(camera_id_, SVBControlType::Gain, current, is_auto); }) &&
            is_auto) {
            on_link(LinkCaller::StateLocked,
                    [&] { sdk_.set_control_value(camera_id_, SVBControlType::Gain, current, false); });
        }
        on_link(LinkCaller::StateLocked,
                [&] { sdk_.set_control_value(camera_id_, SVBControlType::Gain, value, false); });
    }

    void set_control_value_or_throw(SVBControlType type, long value, bool reject_during_exposure = false) const {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const auto& caps = control_caps_or_throw_locked(type);
        if (!caps.is_writable) {
            throw AlpacaException("Control is read-only", AlpacaError::InvalidOperation);
        }
        if (value < caps.min_value || value > caps.max_value) {
            throw AlpacaException("Control value out of range", AlpacaError::InvalidValue);
        }
        ensure_capture_stop_confirmed_locked();
        if (reject_during_exposure) {
            ensure_not_exposing_locked();
        }
        on_link(LinkCaller::StateLocked, [&] { sdk_.set_control_value(camera_id_, type, value, false); });
    }

    // Reject runtime sensor-register / geometry writes while an exposure body may be applying deferred SDK settings
    // or acquiring a frame. Requires mutex_ held, the lock start_exposure reserves its start under (M15; decision
    // 0020 rule 9): the session answers for the reservation, Exposing, Download and a failed or cancelled body still
    // returning with no frame ready.
    void ensure_not_exposing_locked() const { session_.ensure_settings_unlocked(); }

    // An open link always has the camera_id_ its Connect opened: the Connect sets it before publish_open(), and a
    // Disconnect or a refresh writes it only with the link closed.
    void ensure_connected_locked() const {
        if (!link_.is_open()) {
            throw_not_connected();
        }
    }

    // The unconfirmed stop first: it is the lasting refusal, while a body that is only returning from a failed
    // stop keeps the session busy for a moment.
    void ensure_settings_safe_locked() const {
        ensure_capture_stop_confirmed_locked();
        ensure_not_exposing_locked();
    }

    // A capture-stop result from AbortExposure, a Disconnect or a Connect. Requires mutex_.
    void record_capture_stop_locked(bool failed) const {
        capture_stop_failed_ = failed;
        ++capture_stop_epoch_;
    }

    // A body's own stop result, kept only when no newer result was recorded since `seen`. Requires mutex_.
    void record_body_capture_stop_locked(bool failed, std::uint64_t seen) const {
        if (capture_stop_epoch_ == seen) {
            capture_stop_failed_ = failed;
        }
    }

    std::uint64_t capture_stop_epoch() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return capture_stop_epoch_;
    }

    void ensure_capture_stop_confirmed_locked() const {
        if (capture_stop_failed_) {
            throw AlpacaException(kCaptureStopNotConfirmed, AlpacaError::DriverException);
        }
    }

    // Balance the SDK open when post-open configuration throws (H9). The
    // close itself must not mask the original error. Runs with mutex_ released.
    void close_after_failed_connect() {
        const int id = open_id_.exchange(-1);  // stored by the open this follows
        try {
            sdk_.close_camera(id);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("SVBONY", "close_camera after failed connect also failed: " + std::string(e.what()));
        }
    }

    // Runs fn(camera_id) while holding mutex_, so a concurrent disconnect
    // cannot close the camera underneath the SDK call (driver-lifecycle.instructions.md shape (a)).
    // Fast register/control calls only — the exposure body and the
    // duration-blocking pulse drain keep their bare id snapshots. Must NOT
    // be called with mutex_ already held (non-recursive mutex).
    template <typename Fn>
    auto with_camera(Fn&& fn) const -> decltype(fn(0)) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camera_id_ < 0) {
            throw AlpacaException("Camera ID not set", AlpacaError::NotConnected);
        }
        return fn(camera_id_);
    }

    // #2259 canonical order for the geometry setters: the static value check, the connection, the camera's
    // supported values, then the exposing check. The supported list is the connected camera's (disconnect clears
    // camera_info_valid_), so a disconnected write of a positive bin answers NotConnected. BinX and BinY both set
    // both axes: CanAsymmetricBin is false.
    void set_bin_locked(int bin) {
        util::check_bin(bin);
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        util::check_bin_supported(
            bin, camera_info_valid_ ? std::span<const int>(camera_info_.supported_bins) : std::span<const int>());
        // Geometry write: rejected mid-exposure, checked under the same
        // mutex_ hold that start_exposure reserves its start under (M15; decision 0020 rule 9).
        ensure_settings_safe_locked();
        if (bin_x_ == bin && bin_y_ == bin) {
            return;
        }
        bin_x_ = bin;
        bin_y_ = bin;
        // Defer SVBSetROIFormat to exposure start for fast response time.
        num_x_ = camera_info_.max_width / bin_x_;
        num_y_ = camera_info_.max_height / bin_y_;
        start_x_ = 0;
        start_y_ = 0;
        update_effective_roi_locked();
        roi_dirty_ = true;
    }

    // width/height (or sx/sy) of std::nullopt means "leave that axis unchanged",
    // resolved UNDER mutex_: each public setter passes only its own axis, so a
    // concurrent setter for the other axis can no longer be clobbered by a stale
    // pre-lock get_num_x()/get_num_y() snapshot (lost-update TOCTOU).
    void set_roi_size_locked(std::optional<int> width_opt, std::optional<int> height_opt) {
        if (width_opt) util::check_frame_size(*width_opt);
        if (height_opt) util::check_frame_size(*height_opt);
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const int width = width_opt.value_or(num_x_);
        const int height = height_opt.value_or(num_y_);
        util::check_frame_size(width);
        util::check_frame_size(height);
        ensure_settings_safe_locked();
        if (num_x_ == width && num_y_ == height) {
            return;
        }
        num_x_ = width;
        num_y_ = height;
        // SDK-facing ROI: pad UP to the SVBONY divisors and crop back at
        // image-build time; NumX/NumY keep the requested values.
        update_effective_roi_locked();
        roi_dirty_ = true;
    }

    void set_start_pos_locked(std::optional<int> sx_opt, std::optional<int> sy_opt) {
        if (sx_opt) util::check_frame_start(*sx_opt);
        if (sy_opt) util::check_frame_start(*sy_opt);
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const int sx = sx_opt.value_or(start_x_);
        const int sy = sy_opt.value_or(start_y_);
        util::check_frame_start(sx);
        util::check_frame_start(sy);
        ensure_settings_safe_locked();
        if (start_x_ == sx && start_y_ == sy) {
            return;
        }
        start_x_ = sx;
        start_y_ = sy;
        update_effective_roi_locked();
        roi_dirty_ = true;
    }

    // `config` passed validate_exposure_roi_locked(): NumX, NumY and the effective ROI are positive, and the type is
    // one select_default_image_type() picked.
    ImageArray frame_image(const std::vector<std::uint8_t>& buffer, const FrameConfig& config) const {
        const int out_width = config.width;
        const int out_height = config.height;
        const int eff_width = config.roi_width;
        const int eff_height = config.roi_height;
        validate_frame_storage(buffer, eff_width, eff_height, config.image_type);

        // The SDK frame is eff_width x eff_height starting at the (possibly
        // shifted) roi_start_*_effective_ origin; the requested window begins
        // crop_x/crop_y pixels into it (update_effective_roi_locked pads the
        // span UP and shifts the origin rather than shrinking, so the window
        // is normally fully covered; any residual uncovered edge stays 0).
        const int crop_x = std::max(0, config.start_x - config.roi_start_x);
        const int crop_y = std::max(0, config.start_y - config.roi_start_y);

        util::FrameFormat format = util::FrameFormat::Mono8;
        if (config.image_type == SVBImageType::Rgb24) {
            format = util::FrameFormat::Bgr24;  // SVBONY RGB24 is stored B,G,R per pixel; Alpaca planes are R,G,B.
        } else if (config.image_type == SVBImageType::Raw16 || config.image_type == SVBImageType::Y16) {
            format = util::FrameFormat::Mono16;
        }
        const util::FrameLayout layout{format, static_cast<std::size_t>(eff_width), eff_width, eff_height};
        const util::FrameWindow window{crop_x, crop_y, out_width, out_height};
        return util::build_frame_image(buffer, layout, window, util::FrameEdgeRule::ZeroFill, "SVBONY");
    }
};

std::unique_ptr<CameraDriver> create_svbony_camera(int device_number, int camera_index) {
    return create_svbony_camera(device_number, camera_index, SVBSDKWrapper::instance());
}

std::unique_ptr<CameraDriver> create_svbony_camera(int device_number, int camera_index, SVBSDK& sdk,
                                                   util::TaskClock& clock) {
    return std::make_unique<SVBONYCameraDriver>(device_number, camera_index, sdk, clock);
}

std::unique_ptr<CameraDriver> create_svbony_camera(int number, int index, SVBSDK& sdk, CameraBinding binding) {
    return std::make_unique<SVBONYCameraDriver>(number, index, sdk, util::default_task_clock(), std::move(binding));
}

SvbonyCameraSeams& seams_for_testing(CameraDriver& driver) { return dynamic_cast<SVBONYCameraDriver&>(driver).seams(); }

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CameraDriver& driver) {
    return dynamic_cast<SVBONYCameraDriver&>(driver).consume_link_lost_at_for_testing();
}

} // namespace alpacacore::vendor::svbony
