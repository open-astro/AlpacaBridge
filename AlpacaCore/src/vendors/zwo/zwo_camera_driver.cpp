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
#include <alpacacore/util/version_format.h>
#include <alpacacore/vendor/zwo/zwo_camera_driver.h>
#include <alpacacore/vendor/zwo/zwo_sdk_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "zwo_fields.h"

namespace alpacacore::vendor::zwo {

namespace {

std::pair<int, int> bayer_offsets(ZWOBayerPattern pattern) {
    switch (pattern) {
        case ZWOBayerPattern::RG:
            return {0, 0};
        case ZWOBayerPattern::BG:
            return {1, 1};
        case ZWOBayerPattern::GR:
            return {1, 0};
        case ZWOBayerPattern::GB:
            return {0, 1};
        default:
            return {0, 0};
    }
}

bool supports_format(const std::vector<ZWOImageType>& formats, ZWOImageType type) {
    return std::find(formats.begin(), formats.end(), type) != formats.end();
}

// CWE-117: the serial and SDK error texts are device text; control characters never reach the log or a client.
std::string printable(std::string text) {
    std::replace_if(
        text.begin(), text.end(), [](char ch) { return static_cast<unsigned char>(ch) < 0x20 || ch == 0x7f; }, '?');
    return text;
}

}  // namespace

class ZWOCameraDriver : public CameraDriver, protected alpacacore::AsyncConnectable {
    struct CaptureFormat {
        ZWOImageType sdk = ZWOImageType::Raw8;
        util::FrameFormat pixels = util::FrameFormat::Mono8;
    };

public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    ZWOCameraDriver(int device_number, ZwoCameraBinding binding, ZWOSDK& sdk, util::TaskClock& clock)
        : AsyncConnectable("ZWO"),
          device_number_(device_number),
          binding_(std::move(binding)),
          camera_id_(binding_.identity.camera_id),
          sdk_(sdk),
          clock_(clock),
          serial_number_(),
          camera_info_(),
          camera_info_valid_(false),
          control_caps_(),
          bin_x_(1),
          bin_y_(1),
          num_x_(0),
          num_y_(0),
          roi_width_effective_(0),
          roi_height_effective_(0),
          roi_crop_x_(0),
          roi_crop_y_(0),
          start_x_(0),
          start_y_(0),
          pulse_guiding_(false),
          dev_(*this) {
        seams_.pulse_spawn.bind(pulse_slot_);
        seams_.exposure_spawn.bind(session_);
        preload_camera_info_locked();
    }

    // The test seams, for seams_for_testing().
    ZwoCameraSeams& seams() { return seams_; }

    ~ZWOCameraDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        stop_pulse_timer();  // before the SDK stop, which holds this camera's calls back for up to 3.18 s
        // The SDK stop first, then the join: the exposure body is gone before the camera closes (decision 0020 rule 5).
        // A stop on a camera that is not open is refused by on_link() without touching the SDK.
        stop_sdk_exposure(current_camera_id());
        session_.disconnect_and_join();
        if (link_.is_open()) {
            try {
                apply_connected(false);  // non-virtual: no virtual dispatch during destruction
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("ZWO", "Error during destruction: " + std::string(e.what()));
            }
        }
        finish_pulses();  // a lost link skipped the Disconnect above
    }

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        const_cast<ZWOCameraDriver*>(this)->refresh_cached_camera_info_if_needed();
        std::lock_guard<std::mutex> lock(mutex_);
        if (camera_info_valid_ && !camera_info_.name.empty()) {
            return util::branded_name("ZWO", camera_info_.name);
        }
        // Never read from the SDK: the model the entry is bound to (issue #1958).
        const std::string expected = expected_model();
        return expected.empty() ? "ZWO Camera" : util::branded_name("ZWO", expected);
    }

    DeviceType get_device_type() const override { return DeviceType::Camera; }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        // Never derived from the device number or the enumeration index: both
        // move between starts, and the ASCOM UniqueID must not.
        return zwo_unique_id(serial_number_.empty() ? binding_.identity.serial : serial_number_, binding_.unique_id);
    }

    std::string get_description() const override { return "ZWO ASI Camera Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore ZWO Camera Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Vendor SDK (library) version, surfaced in the web UI only (never in
    // DriverInfo). ASIGetSDKVersion() returns "1, 7, 7, 0"; render as "1.7.7.0".
    std::optional<std::string> get_device_sdk_version() const override {
        auto version = sdk_.get_sdk_version();
        // get_sdk_version() returns the literal "unknown" when ASIGetSDKVersion()
        // yields nullptr — suppress the row rather than show "unknown".
        if (version.empty() || version == "unknown") {
            return std::nullopt;
        }
        return util::normalize_dotted_version(version);
    }

    int get_interface_version() const override {
        return 4;  // ICameraV4 (Platform 7)
    }

    bool get_connected() const override { return link_.is_open(); }

    // Decision 0009 rule 5: why the link was lost, kept until the next Connect or Disconnect.
    std::string get_link_fault() const override { return link_.reason(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override { apply_connected(connected); }

    void apply_connected(bool connected) {
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down.
        if (!connected && record_disconnect_if_connect_in_flight(link_.is_open())) {
            return;
        }
        if (connected && consume_pending_disconnect(link_.is_open())) {
            return;
        }
        if (connected == link_.is_open()) {
            // Idempotent (ASCOM): a redundant Connect/Disconnect is a no-op and must
            // NOT reset exposure state. The Platform-7 `connect` endpoint calls
            // connect() unconditionally, so wiping here would abort an in-flight
            // exposure or discard a just-completed image. Matches the QHY driver.
            // A lost link reads as disconnected, so a Disconnect after a loss lands here and completes: it
            // clears the loss text (decision 0009 rule 5) but keeps the loss stamp (Alternative E), and the next
            // Connect releases what the loss left.
            if (!connected) {
                finish_pulses();  // the timer a loss cancelled
                link_.begin_disconnect();
            }
            return;
        }
        // A new epoch first: Connected reads false from here on, before anything that can wait on the SDK, so
        // an exposure body stuck in a hung SDK call cannot keep a Disconnect from showing (issue #1667), and a
        // call that captured the old link can no longer drop the new one (decision 0009 rule 3). The loss reason is
        // cleared with it, and a Connect consumes the loss stamp, so the next loss is stamped afresh (a camera times
        // no motion by it); a Disconnect keeps the stamp for that Connect (Alternative E).
        std::optional<util::LostLinkLatch::time_point> lost_at;
        if (connected) {
            lost_at = link_.begin_connect();
        } else {
            link_.begin_disconnect();
        }

        if (!connected) {
            // A pulse in flight ends now, its turn-off sent on the open the close below drops (async_operation.h
            // Rule 8). Before the SDK stop: ASIStopExposure holds this camera's calls back for up to 3.18 s.
            stop_pulse_timer();
            // Decision 0020 rules 5 and 6: stop the SDK exposure, then join the body, both before mutex_ is taken and
            // before the close. A body in ASIGetDataAfterExp is joined when that call returns (no timeout, but it
            // copies a frame the SDK already holds: 8 to 10 ms for an 18 MB frame on the rig, #2721), and one an
            // AbortExposure left in ASIStopExposure when the stop returns (up to 3.18 s on the rig). The join is last
            // and closes the session, so a StartExposure that passed its connection check before this Disconnect raises
            // NotConnected and runs no body.
            stop_sdk_exposure(current_camera_id());
            session_.disconnect_and_join();
        } else {
            // Joins a body left from a link loss and clears its kept failure and the last exposure; the session
            // reopens when the connect publishes.
            session_.disconnect_and_join();
        }
        std::unique_lock<std::mutex> lock(mutex_);

        if (connected) {
            // Decision 0016 rule 4: the handshake runs under transition_mutex_ with mutex_
            // released, so Name and the other identity getters answer while the SDK opens.
            // Everything it learns lands in locals and is published under mutex_ at the end.
            // A preloaded name stands when the SDK cannot answer by id.
            ZWOCameraInfo info = camera_info_;
            bool info_valid = camera_info_valid_;
            connect_in_flight_.store(true);
            lock.unlock();
            struct ClearInFlight {
                std::atomic<bool>& flag;
                ~ClearInFlight() { flag.store(false); }
            } clear_in_flight{connect_in_flight_};

            // Before the open below, so no turn-off from the old link outlives it.
            finish_pulses();
            release_open();  // an open left from a lost link: the table retired it, so this only forgets it
            seams_.on_relink(lost_at);
            const int resolved_id = resolve_camera_id();
            const auto opened = sdk_.open_camera_link(resolved_id);
            open_id_.store(resolved_id);
            open_link_.store(opened.link);
            // Guard the ENTIRE remaining init: an open left unreleased on a throw is held for ever
            // (driver-lifecycle.instructions.md connect rule, same shape as the EAF/EFW/CAA siblings).
            std::unordered_map<ZWOControlType, ZWOControlCaps> caps;
            CaptureFormat image_format;
            int max_width = 0;
            int max_height = 0;
            int roi_width = 0;
            int roi_height = 0;
            try {
                sdk_.with_link(resolved_id, opened.link, [&] {
                    ZWOCameraInfo fresh;
                    if (sdk_.get_camera_info_by_id(resolved_id, fresh)) {
                        info = std::move(fresh);
                        info_valid = true;
                    }
                    for (const auto& cap : dev_.get_control_caps(resolved_id)) {
                        caps[cap.type] = cap;
                    }
                    shorten_exposure_register(resolved_id, caps);
                    apply_usb_bandwidth(resolved_id, caps, info.name);
                    image_format = select_default_format(info, info_valid);

                    max_width = info_valid ? info.max_width : 0;
                    max_height = info_valid ? info.max_height : 0;
                    roi_width = max_width - (max_width % 8);
                    roi_height = max_height - (max_height % 2);

                    if (roi_width > 0 && roi_height > 0) {
                        dev_.set_roi_format(resolved_id, roi_width, roi_height, 1, image_format.sdk);
                        dev_.set_start_pos(resolved_id, 0, 0);
                    }
                });
                // Published after with_link returns, so mutex_ is never taken under the SDK lock.
                // The serial was read at the open. Some cameras have none: non-fatal, connect with an
                // empty serial (same policy as the EAF/EFW/CAA siblings).
                std::lock_guard<std::mutex> publish(mutex_);
                camera_id_ = resolved_id;
                camera_info_ = info;
                camera_info_valid_ = info_valid;
                control_caps_ = std::move(caps);
                image_format_ = image_format;
                bin_x_ = 1;
                bin_y_ = 1;
                start_x_ = 0;
                start_y_ = 0;
                num_x_ = max_width;
                num_y_ = max_height;
                format_needs_restore_ = false;
                roi_width_effective_ = roi_width;
                roi_height_effective_ = roi_height;
                roi_crop_x_ = 0;
                roi_crop_y_ = 0;
                serial_number_ = opened.serial;
                if (opened.serial.empty()) {
                    ALPACA_LOG_WARN("ZWO", "Camera serial number unavailable");
                } else {
                    // Every later Connect scans for this serial, so a replug that moved the camera to another SDK id,
                    // or swapped two cameras' ids, still opens the same camera and never another (issue #1667).
                    bound_serial_ = opened.serial;
                }
                {
                    std::lock_guard<std::mutex> lost(lost_mutex_);
                    unit_label_ = opened.serial.empty() ? "ZWO camera id " + std::to_string(resolved_id)
                                                        : "ZWO camera " + printable(opened.serial);
                }
                reset_exposure_state_locked();
                first_temperature_read_pending_.store(true);
                session_.open();
                link_.publish_open();
            } catch (...) {
                try {
                    release_open();
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("ZWO", "close of the camera after failed connect: " + std::string(e.what()));
                }
                throw;
            }
            report_identity_learned(opened.serial, info.name);
            return;
        }

        // Clear driver state before the SDK close so a racing operational call fails fast at its
        // connection check instead of hitting a just-closed camera, and a throwing close can't trap the
        // driver half-connected — same order as the switch/EFW/CAA/EAF
        // siblings, per the driver-lifecycle.instructions.md disconnect rule (issue #116). The
        // disconnected state itself was published by begin_connect()/begin_disconnect() above.
        const std::optional<int> close_id = camera_id_;
        serial_number_.clear();
        camera_id_.reset();
        reset_exposure_state_locked();
        lock.unlock();
        // A pulse that started since the stop above, and every turn-off the camera refused so far.
        const std::string still_on = finish_pulses();
        if (close_id.has_value()) {
            release_open();
        }
        if (!still_on.empty()) {
            throw AlpacaException(still_on, AlpacaError::DriverException);
        }
    }

    int get_bayer_offset_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!camera_info_valid_ || !camera_info_.is_color) {
            throw AlpacaException("Bayer offsets not supported", AlpacaError::PropertyNotImplemented);
        }
        return bayer_offsets(camera_info_.bayer_pattern).first;
    }

    int get_bayer_offset_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!camera_info_valid_ || !camera_info_.is_color) {
            throw AlpacaException("Bayer offsets not supported", AlpacaError::PropertyNotImplemented);
        }
        return bayer_offsets(camera_info_.bayer_pattern).second;
    }

    int get_bin_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return bin_x_;
    }

    void set_bin_x(int bin_x) override { set_bin_locked(bin_x); }

    int get_bin_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return bin_y_;
    }

    void set_bin_y(int bin_y) override { set_bin_locked(bin_y); }

    // Decision 0020 rule 3: the state is the session's; a failed exposure reads Idle, and ImageReady and ImageArray
    // raise its failure (a sticky Error state once cascaded one transient ASI_EXP_FAILED into 18 ConformU issues).
    CameraState get_camera_state() const override {
        ensure_connected();
        return session_.camera_state();
    }

    int get_camera_x_size() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return camera_info_valid_ ? camera_info_.max_width : 0;
    }

    int get_camera_y_size() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return camera_info_valid_ ? camera_info_.max_height : 0;
    }

    bool get_can_abort_exposure() const override { return true; }

    bool get_can_asymmetric_bin() const override { return false; }

    bool get_can_fast_readout() const override { return can_get_control(ZWOControlType::HighSpeedMode); }

    bool get_can_get_cooler_power() const override { return can_get_control(ZWOControlType::CoolerPower); }

    bool get_can_pulse_guide() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_info_valid_ && camera_info_.has_st4_port;
    }

    bool get_can_set_ccd_temperature() const override { return can_get_control(ZWOControlType::TargetTemperature); }

    bool get_can_stop_exposure() const override { return true; }

    double get_ccd_temperature() const override {
        ensure_connected();
        long value = get_control_value_or_throw(ZWOControlType::Temperature);
        // Issue #722: the SDK answers success with 0 on the first temperature read
        // after open (an ASI533MC Pro shows the real value by ~250 ms). A genuine
        // 0.0 C must stay reportable, so only the first read of a connection, and
        // only while it reads 0, re-reads on a bounded budget (5 x 50 ms), then
        // returns what it has. Later reads are never delayed or cached.
        if (first_temperature_read_pending_.exchange(false) && value == 0) {
            for (int attempt = 0; attempt < kFirstTemperatureRetries && value == 0; ++attempt) {
                clock_.sleep_for(kFirstTemperatureRetryDelay);
                value = get_control_value_or_throw(ZWOControlType::Temperature);
            }
        }
        return static_cast<double>(value) / 10.0;
    }

    bool get_cooler_on() const override {
        ensure_connected();
        if (!can_get_control(ZWOControlType::CoolerOn)) {
            throw AlpacaException("This ZWO camera has no cooler", AlpacaError::PropertyNotImplemented);
        }
        long value = get_control_value_or_throw(ZWOControlType::CoolerOn);
        return value != 0;
    }

    void set_cooler_on(bool cooler_on) override {
        ensure_connected();
        if (!can_get_control(ZWOControlType::CoolerOn)) {
            throw AlpacaException("This ZWO camera has no cooler", AlpacaError::PropertyNotImplemented);
        }
        set_control_value_or_throw(ZWOControlType::CoolerOn, cooler_on ? 1 : 0);
    }

    double get_cooler_power() const override {
        ensure_connected();
        if (!can_get_control(ZWOControlType::CoolerPower)) {
            throw AlpacaException("This ZWO camera cannot report cooler power", AlpacaError::PropertyNotImplemented);
        }
        long value = get_control_value_or_throw(ZWOControlType::CoolerPower);
        return static_cast<double>(value);
    }

    double get_electrons_per_adu() const override {
        ensure_connected();
        // ASI_CAMERA_INFO.ElecPerADU is one static figure; ASCOM wants e-/ADU in the current mode, which follows
        // gain. The SDK has no per-gain query, so there is no honest value (issue #1277).
        throw AlpacaException("ElectronsPerADU is not available for ZWO cameras", AlpacaError::PropertyNotImplemented);
    }

    double get_exposure_max() const override {
        ensure_connected();
        auto caps = get_control_caps_or_throw(ZWOControlType::Exposure);
        return static_cast<double>(caps.max_value) / 1'000'000.0;
    }

    double get_exposure_min() const override {
        ensure_connected();
        auto caps = get_control_caps_or_throw(ZWOControlType::Exposure);
        return static_cast<double>(caps.min_value) / 1'000'000.0;
    }

    double get_exposure_resolution() const override {
        ensure_connected();
        return 0.000001;
    }

    bool get_fast_readout() const override {
        ensure_connected();
        if (!can_get_control(ZWOControlType::HighSpeedMode)) {
            throw AlpacaException("Fast readout not supported", AlpacaError::NotImplemented);
        }
        long value = get_control_value_or_throw(ZWOControlType::HighSpeedMode);
        return value != 0;
    }

    void set_fast_readout(bool fast_readout) override {
        ensure_connected();
        if (!can_get_control(ZWOControlType::HighSpeedMode)) {
            throw AlpacaException("Fast readout not supported", AlpacaError::NotImplemented);
        }
        set_frame_control_or_throw(ZWOControlType::HighSpeedMode, fast_readout ? 1 : 0);
    }

    double get_full_well_capacity() const override {
        ensure_connected();
        // The SDK has no full-well field; e-/ADU x max ADU would inherit the static ElecPerADU (see
        // get_electrons_per_adu), so there is no honest value (issue #1277).
        throw AlpacaException("FullWellCapacity is not available for ZWO cameras", AlpacaError::PropertyNotImplemented);
    }

    int get_gain() const override {
        ensure_connected();
        return static_cast<int>(get_control_value_or_throw(ZWOControlType::Gain));
    }

    void set_gain(int gain) override {
        ensure_connected();
        set_frame_control_or_throw(ZWOControlType::Gain, gain);
    }

    int get_gain_max() const override {
        ensure_connected();
        auto caps = get_control_caps_or_throw(ZWOControlType::Gain);
        return static_cast<int>(caps.max_value);
    }

    int get_gain_min() const override {
        ensure_connected();
        auto caps = get_control_caps_or_throw(ZWOControlType::Gain);
        return static_cast<int>(caps.min_value);
    }

    std::vector<std::string> get_gains() const override {
        ensure_connected();
        throw AlpacaException("Gain descriptions not supported", AlpacaError::PropertyNotImplemented);
    }

    bool get_has_shutter() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return camera_info_valid_ && camera_info_.has_shutter;
    }

    double get_heat_sink_temperature() const override {
        ensure_connected();
        // ASICamera2.h has no heat-sink or ambient reading; ASI_TEMPERATURE is the sensor, not a substitute (#3375).
        throw AlpacaException("HeatSinkTemperature is not available for ZWO cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    // A copy of the frame the body downloaded; no SDK call (decision 0016 rule 1).
    ImageArray get_image_array() const override {
        ensure_connected();
        std::shared_ptr<const ImageArray> image;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected();
            if (session_.starting()) {
                throw AlpacaException::asked_too_early("Exposure start is in progress");
            }
            image = session_.image();
        }
        return *image;
    }

    std::string get_image_array_variant() const override {
        ensure_connected();
        return "Int32";
    }

    bool get_image_ready() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        if (session_.starting()) {
            return false;  // the new start discards the previous frame
        }
        return session_.image_ready();
    }

    bool get_is_pulse_guiding() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        if (!camera_info_valid_ || !camera_info_.has_st4_port) {
            throw AlpacaException("Pulse guide not supported", AlpacaError::PropertyNotImplemented);
        }
        // Only a turn-off the camera took ends a pulse: past its deadline the output may still be on (#3910).
        if (!pulse_failure_.empty()) {
            throw AlpacaException(pulse_failure_, AlpacaError::DriverException);
        }
        return pulse_guiding_;
    }

    double get_last_exposure_duration() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return session_.last_exposure_duration();
    }

    std::chrono::system_clock::time_point get_last_exposure_start_time() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return session_.last_exposure_start_time();
    }

    int get_max_adu() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        if (!camera_info_valid_ || camera_info_.bit_depth <= 0) {
            return 0;
        }
        return static_cast<int>((1ULL << camera_info_.bit_depth) - 1ULL);
    }

    int get_max_bin_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        if (camera_info_.supported_bins.empty()) {
            return 1;
        }
        return *std::max_element(camera_info_.supported_bins.begin(), camera_info_.supported_bins.end());
    }

    int get_max_bin_y() const override { return get_max_bin_x(); }

    int get_num_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return num_x_;
    }

    void set_num_x(int num_x) override { set_roi_size_locked(num_x, std::nullopt); }

    int get_num_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return num_y_;
    }

    void set_num_y(int num_y) override { set_roi_size_locked(std::nullopt, num_y); }

    int get_offset() const override {
        ensure_connected();
        return static_cast<int>(get_control_value_or_throw(ZWOControlType::Offset));
    }

    void set_offset(int offset) override {
        ensure_connected();
        set_frame_control_or_throw(ZWOControlType::Offset, offset);
    }

    int get_offset_max() const override {
        ensure_connected();
        auto caps = get_control_caps_or_throw(ZWOControlType::Offset);
        return static_cast<int>(caps.max_value);
    }

    int get_offset_min() const override {
        ensure_connected();
        auto caps = get_control_caps_or_throw(ZWOControlType::Offset);
        return static_cast<int>(caps.min_value);
    }

    std::vector<std::string> get_offsets() const override {
        ensure_connected();
        throw AlpacaException("Offset descriptions not supported", AlpacaError::PropertyNotImplemented);
    }

    double get_percent_completed() const override {
        ensure_connected();
        return session_.percent_completed();
    }

    double get_pixel_size_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return camera_info_valid_ ? camera_info_.pixel_size_um : 0.0;
    }

    double get_pixel_size_y() const override { return get_pixel_size_x(); }

    int get_readout_mode() const override {
        if (!has_high_speed_mode()) {
            return 0;
        }
        return get_fast_readout() ? 1 : 0;
    }

    void set_readout_mode(int mode) override {
        if (!can_get_control(ZWOControlType::HighSpeedMode)) {
            ensure_connected();  // the caps are empty while disconnected (#1919)
            if (mode != 0) {
                throw AlpacaException("Readout mode not supported", AlpacaError::NotImplemented);
            }
            return;
        }
        if (mode != 0 && mode != 1) {
            throw AlpacaException("Invalid readout mode", AlpacaError::InvalidValue);
        }
        set_fast_readout(mode == 1);
    }

    std::vector<std::string> get_readout_modes() const override {
        if (has_high_speed_mode()) {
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
        ensure_connected();
        if (!camera_info_valid_ || !camera_info_.is_color) {
            return SensorType::Monochrome;
        }
        return SensorType::RGGB;
    }

    double get_set_ccd_temperature() const override {
        ensure_connected();
        long value = get_control_value_or_throw(ZWOControlType::TargetTemperature);
        return static_cast<double>(value);
    }

    void set_set_ccd_temperature(double temperature) override {
        util::check_ccd_setpoint(temperature);
        ensure_connected();
        set_control_value_or_throw(ZWOControlType::TargetTemperature, static_cast<long>(std::lround(temperature)));
    }

    int get_start_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return start_x_;
    }

    void set_start_x(int start_x) override { set_start_pos_locked(start_x, std::nullopt); }

    int get_start_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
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

        constexpr std::array directions{ZWOGuideDirection::North, ZWOGuideDirection::South, ZWOGuideDirection::East,
                                        ZWOGuideDirection::West};
        const auto guide_direction = directions[static_cast<std::size_t>(direction)];

        // Serialises the SDK write and the timer start against the stop paths (stop_pulse_timer), so a pulse either
        // lands before a Disconnect's join, which turns it off, or finds the camera closed.
        std::lock_guard<std::mutex> pulse_lifecycle(pulse_lifecycle_mutex_);
        {
            // The claim (decision 0006 rule 3): the SDK write, the generation bump and the flags under pulse_mutex_,
            // which the timer body holds from taking a turn-off to sending it, so a turn-off due from the running
            // body goes out before this pulse starts, or the body sees itself superseded and leaves it to the new one.
            // The bump then the flags under the driver mutex_, as the rule says.
            std::lock_guard<std::mutex> plock(pulse_mutex_);
            const auto refused = first_refused_off();
            if (refused != pending_offs_.end()) {  // fail closed: no new pulse while an output is stuck on
                throw AlpacaException(refused->error, AlpacaError::InvalidOperation);
            }
            std::uint64_t pulse_link = 0;
            const auto pulse_word = link_.load();
            const int pulse_camera_id = with_camera([&](int id) {
                dev_.pulse_guide_on(id, guide_direction);
                pulse_link = open_link_.load();
                return id;
            });
            std::lock_guard<std::mutex> lock(mutex_);
            pulse_generation_.bump();
            pending_offs_.push_back({clock_.now() + std::chrono::milliseconds(duration),
                                     pulse_camera_id,
                                     pulse_link,
                                     pulse_word,
                                     guide_direction,
                                     {}});
            pulse_guiding_ = true;
        }
        // The new body supersedes the running one (decision 0006 rule 2) and takes over its pending turn-offs, so a
        // pulse on another axis still ends at its own time.
        try {
            pulse_slot_.start([this](util::OperationContext& ctx) { run_pulse_timer(ctx); });
        } catch (...) {
            end_pulses_with_retries();  // no timer will end them
            throw;
        }
    }

    void start_exposure(double duration, bool light) override {
        // #2259 canonical order (util/camera_frame_request.h): a duration invalid whatever the camera is, then the
        // connection, then the camera's own range. 0 (a bias frame) and anything below the SDK minimum run at the
        // minimum (ExposureMin).
        const double requested_us = util::check_exposure_duration(duration);
        ensure_connected();
        auto caps = get_control_caps_or_throw(ZWOControlType::Exposure);
        const long exposure_us = util::exposure_microseconds(requested_us, caps.min_value, caps.max_value);

        ExposureRequest request;
        // Decision 0020 rule 9: reserved under mutex_ with the frame snapshot, so a geometry write cannot slip in
        // before session_.start() has published Exposing; a second start or an exposure running is refused.
        util::CaptureReservation reservation;
        request.exposure_us = exposure_us;
        request.is_dark = !light;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected();
            if (!valid_roi_size_locked(num_x_, num_y_, start_x_, start_y_)) {
                throw AlpacaException("ROI is not valid for exposure", AlpacaError::InvalidValue);
            }
            reservation = session_.reserve();
            stop_requested_.store(false);  // a StopExposure from here on is meant for this exposure
            request.camera_id = camera_id_.value();
            request.frame = ExposureFrame{num_x_,
                                          num_y_,
                                          roi_width_effective_,
                                          roi_height_effective_,
                                          bin_x_,
                                          start_x_ - roi_crop_x_,
                                          start_y_ - roi_crop_y_,
                                          roi_crop_x_,
                                          roi_crop_y_,
                                          image_format_};
            request.formats = camera_info_.supported_formats;
            request.usb3 = camera_info_valid_ && camera_info_.is_usb3;
        }

        const double exposure_s = static_cast<double>(exposure_us) / 1'000'000.0;
        // Decision 0020 rule 4: the deadline holds the first attempt, both retries, their pacing, the USB 2.0 settle
        // and the download (start + 3 x duration + 15 s).
        const auto margin = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::duration<double>(kExposureRetries * exposure_s)) +
                            kWatchdogGrace;
        // An AbortExposure recorded while the start was reserved ends it here, before any body runs (rule 9).
        if (session_.start(
                std::move(reservation), exposure_s,
                [this, request](util::CaptureControl& c) { run_exposure(c, request); }, margin)) {
            ALPACA_LOG_DEBUG("ZWO", "StartExposure ended by an AbortExposure that arrived while it started");
        }
    }

    // Decision 0020 rule 5: nothing (and no SDK call) while Idle or Ready; refused in Download (ASIGetDataAfterExp
    // cannot be cancelled); while Exposing, the session's cancel without a join, and the body sends the SDK stop
    // (stop_left_running) on its own thread. ASIStopExposure blocks for the rest of a short exposure plus ~0.4 s, up to
    // 3.18 s measured on an ASI120MM Mini (#2721), so the client call returns within one status poll step instead. A
    // failed SDK stop is logged by the body. The next StartExposure, and a BinX/BinY, NumX/NumY or StartX/StartY write,
    // waits for that body (kStopWait, 5 s) and is refused only if the stop outlasts it (#2831).
    void abort_exposure() override {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected();
        }
        // An AbortExposure inside a StartExposure's start window is recorded; the session applies it as that start
        // publishes the exposure (decision 0020 rule 9). It used to return and the exposure ran. Recorded before the
        // state is read: a start that publishes Exposing in between makes record_abort() false and the read below
        // sees that exposure, where a read first saw Idle and the abort was dropped.
        if (session_.record_abort()) {
            return;
        }
        const CameraState state = session_.camera_state();
        if (state == CameraState::Download) {
            throw AlpacaException("Cannot abort while image download is in progress", AlpacaError::InvalidOperation);
        }
        if (state != CameraState::Exposing) {
            return;  // nothing running and no start reserved (an abort in a start window was recorded above)
        }
        // The exposure that owns the session is the one stopped, and its stopping mark (a body failure the stop
        // causes is dropped, not kept, #1745) is set in the same session hold as its token is read (#2043), so a
        // body that has not triggered yet never does. Not under exposure_sdk_mutex_: a body in an SDK stop holds it.
        mark_exposure_stopping();
        session_.cancel();
    }

    // ASCOM: ends the exposure early and reads the frame out (#4188). The body sends the SDK stop at its next status
    // poll step, no earlier than kStopKeepsFrameAfter into the exposure, and publishes the frame; this call returns at
    // once. Ignored when nothing is exposing, and in Download, where the exposure is over.
    void stop_exposure() override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        // starting() first: a start leaves its reservation and publishes Exposing in one step.
        if (session_.starting() || session_.camera_state() == CameraState::Exposing) {
            stop_requested_.store(true);
        }
    }

private:
    struct ExposureFrame {
        int width;
        int height;
        int effective_width;
        int effective_height;
        int bin;
        int start_x;
        int start_y;
        int crop_x;
        int crop_y;
        CaptureFormat format;
    };

    // What one exposure body needs, snapshotted by start_exposure under mutex_: the body reads no driver geometry.
    struct ExposureRequest {
        int camera_id{-1};
        long exposure_us{0};
        bool is_dark{false};
        ExposureFrame frame{};
        std::vector<ZWOImageType> formats;
        bool usb3{false};
    };

    // The exposure body (decision 0020 rule 4), on the session's thread with no driver lock held across an SDK call:
    // the USB 2.0 settle, the trigger, the status poll with the retries, the readback check, the download and the
    // frame. A NotConnected from a device call (a removal; on_link() has dropped the link) ends it at once.
    void run_exposure(util::CaptureControl& c, const ExposureRequest& request) {
        const int id = request.camera_id;
        bool sdk_failed = false;  // the exposure ended with the SDK's failed status (#4393)
        try {
            if (!settle_after_usb2_download(c, request)) {
                return;
            }
            const auto first_trigger = clock_.now();
            if (!trigger_exposure(c, request, false)) {
                return;
            }
            // Issue #2187: a retry is one more full exposure, and a guide client waits for the frame for the exposure
            // plus a fixed grace before it drops the camera (PHD2: 15 s). A retry starts only when it can be expected
            // to end within kRetryBudget of the exposure's own end, the expectation being the length of the attempt
            // that just failed, or a full exposure when the failure came earlier (the ASI120MM Mini reports
            // ASI_EXP_FAILED 1.9-2.3 s after the trigger of a 1 s exposure); otherwise the failure is kept at once,
            // so the client hears of it and retakes its frame.
            const auto retry_ends_by = first_trigger + std::chrono::microseconds(request.exposure_us) + kRetryBudget;
            auto attempt_started = first_trigger;
            int retries_left = kExposureRetries;
            std::optional<util::TaskClock::clock::time_point> last_retry;
            std::optional<double> stopped_after_s;  // set once a StopExposure ended the exposure
            for (;;) {
                ZWOExposureStatus status = ZWOExposureStatus::Idle;
                try {
                    status = dev_.get_exposure_status(id);
                } catch (const AlpacaException& e) {
                    if (e.error_code() == AlpacaError::NotConnected) throw;
                    throw AlpacaException("exposure status read failed: " + std::string(e.what()),
                                          AlpacaError::DriverException);
                }
                // Issue #2414: a frame the SDK reports ready before this attempt's exposure could have ended began
                // before the trigger (an ASI120MM Mini started inside ~0.3 s of the previous download delivers a frame
                // the camera began itself, ready a fixed time after that download), so it predates the client's
                // request. It is never published: it is discarded and the exposure restarted, under the same retry
                // count and budget as a failed attempt. Measured from attempt_started, taken before the trigger, so
                // the SDK's own start latency only makes a fresh frame later.
                const auto exposure = std::chrono::microseconds(request.exposure_us);
                const bool early = status == ZWOExposureStatus::Success &&
                                   clock_.now() - attempt_started < exposure - early_frame_tolerance(exposure);
                if (status == ZWOExposureStatus::Success && !early) {
                    break;
                }
                if (status == ZWOExposureStatus::Failed || early) {
                    // The transient ASI_EXP_FAILED class (USB timing hiccups, the INDI ASI driver's policy): re-trigger
                    // up to kExposureRetries times before the failure is kept. Found by ConformU 4.4 on an ASI2600MM
                    // Pro. The retries are paced so a transient USB condition has a chance to clear. An early frame
                    // (#2414) is retaken the same way: the retry's stop drops it in the SDK, so it is never read.
                    // TODO(#2414): confirm on an ASI120MM Mini rig that ASIStopExposure after Success drops the stale
                    // frame and that the next ASIStartExposure gives a fresh frame (no repeated early Success).
                    const std::string what = early ? "camera delivered a frame that began before the exposure started"
                                                   : "camera exposure failed";
                    const auto failed_at = clock_.now();
                    const auto attempt_took = failed_at - attempt_started;
                    const auto took_ms = std::chrono::duration_cast<std::chrono::milliseconds>(attempt_took).count();
                    const std::string cause =
                        early ? "frame ready " + std::to_string(took_ms) + " ms after the trigger of a " +
                                    std::to_string(request.exposure_us / 1000) + " ms exposure (stale frame discarded)"
                              : "exposure failed (transient SDK/USB error)";
                    if (retries_left <= 0) {
                        sdk_failed = !early;
                        ALPACA_LOG_ERROR("ZWO", cause + "; no retry left after " + std::to_string(kExposureRetries) +
                                                    " retries; reporting failure to the client");
                        throw AlpacaException(what + " after SDK retries", AlpacaError::DriverException);
                    }
                    // A retry is at least a full exposure, and takes as long as the attempt that just failed when
                    // the failure came late (the SDK reports it after the exposure's end on the rig).
                    const auto retry_length = std::max<util::TaskClock::clock::duration>(attempt_took, exposure);
                    if (failed_at + kExposureRetryInterval + retry_length > retry_ends_by) {
                        sdk_failed = !early;
                        ALPACA_LOG_ERROR("ZWO", cause + "; a retry would not end within " +
                                                    std::to_string(kRetryBudget.count()) +
                                                    " s of the exposure's end (this attempt took " +
                                                    std::to_string(took_ms) + " ms); reporting failure to the client");
                        throw AlpacaException(what + "; a retry would run past the client's exposure wait",
                                              AlpacaError::DriverException);
                    }
                    if (last_retry.has_value()) {
                        const auto since = clock_.now() - *last_retry;
                        if (since < kExposureRetryInterval && !c.wait_for(kExposureRetryInterval - since)) {
                            stop_left_running(id);
                            return;
                        }
                    }
                    last_retry = clock_.now();
                    --retries_left;
                    ALPACA_LOG_WARN("ZWO", cause + "; retrying, " + std::to_string(retries_left) + " retries left");
                    try {
                        attempt_started = clock_.now();
                        if (!trigger_exposure(c, request, true)) return;
                    } catch (const AlpacaException& e) {
                        if (e.error_code() == AlpacaError::NotConnected) throw;
                        ALPACA_LOG_WARN("ZWO", "exposure retry re-trigger failed: " + printable(e.what()));
                        throw AlpacaException("exposure retry re-trigger failed: " + std::string(e.what()),
                                              AlpacaError::DriverException);
                    }
                    continue;
                }
                if (stop_requested_.load() && clock_.now() - attempt_started >= kStopKeepsFrameAfter) {
                    stopped_after_s = stop_and_keep_frame(c, request, attempt_started);
                    if (!stopped_after_s.has_value()) return;  // an abort or a disconnect ended the exposure
                    break;
                }
                if (!c.wait_for(kStatusPollInterval)) {
                    stop_left_running(id);
                    return;
                }
            }

            // Success: the frame is read only if the camera still reports the geometry this exposure was taken with.
            validate_frame_format(id, request.frame, request.formats);
            std::vector<std::uint8_t> buffer(image_buffer_size(request.frame));
            c.reading_out();
            // ASIGetDataAfterExp takes no timeout, so an AbortExposure is refused in Download and a Disconnect waits
            // for it. It copies a frame the SDK already transferred before ASI_EXP_SUCCESS: 8 to 10 ms for an 18 MB
            // frame on the rig (#2721).
            dev_.get_data_after_exposure(id, buffer.data(), static_cast<long>(buffer.size()));
            {
                std::lock_guard<std::mutex> sdk_lock(exposure_sdk_mutex_);
                sdk_running_ = false;
            }
            last_download_ns_.store(clock_.now().time_since_epoch().count());
            frame_since_connect_.store(true);
            ImageArray image = frame_image(buffer, request.frame);
            static_cast<void>(c.image_ready(std::make_shared<const ImageArray>(std::move(image)), stopped_after_s));
        } catch (const std::exception& e) {
            stop_left_running(id);
            if (c.stop_reason() != util::StopReason::None) {
                ALPACA_LOG_DEBUG("ZWO", "exposure body cancelled: " + printable(e.what()));
                return;
            }
            std::string message = "ZWO image acquisition failed: " + std::string(e.what());
            // A failure after a StopExposure can be the stop's own (kStopKeepsFrameAfter), so it does not count.
            if (sdk_failed && !stop_requested_.load() && camera_looks_stuck()) {
                message += std::string("; ") + kReplugAdvice;
            }
            throw AlpacaException(message, AlpacaError::DriverException);
        }
    }

    // Counts an exposure the SDK failed after the driver's retries. True from the second one on while no frame has
    // arrived since the Connect: the ASI120MM Mini then fails every exposure until its USB cable is unplugged, and no
    // reconnect, service restart or USB reset from the host clears it (#2850, #4393). Called by the exposure body only.
    bool camera_looks_stuck() {
        if (frame_since_connect_.load()) return false;
        const int failures = failures_since_connect_.fetch_add(1) + 1;
        if (failures == kStuckAfterFailures) {
            ALPACA_LOG_ERROR("ZWO", "no frame since the connect and " + std::to_string(failures) +
                                        " failed exposures in a row: " + kReplugAdvice);
        }
        return failures >= kStuckAfterFailures;
    }

    // Issue #1349. On a USB 2.0 camera (ASI120MM) a long exposure started 0.3-0.45 s after the
    // previous ASIGetDataAfterExp ends in ASI_EXP_FAILED, which the retry then repairs at the cost of a
    // second full exposure. Rig-measured on an ASI120MM Mini (beta5, SDK 1.40, 4-9 frames per point):
    // 5 s and 10 s exposures fail at those gaps and are clean from 0.5 s; 1, 2 and 3 s exposures never
    // failed at any gap from 0.15 s to 0.5 s. So only an exposure longer than
    // kUsb2SettleMinExposure waits, until kUsb2PostDownloadSettle after the download, and a guide
    // loop of short exposures restarts at once. Below 0.3 s the camera also delivers every other
    // frame early: the next frame becomes ready a fixed time after the previous download whatever the
    // start time, so it looks started by the camera itself; the wait avoids that for long exposures,
    // and for short ones the status poll refuses such a frame and retakes it (#2414). USB 3.0 cameras
    // show neither.
    // The wait runs in the body (decision 0020 rule 4), so StartExposure returns at once. False when the body must
    // stop.
    bool settle_after_usb2_download(util::CaptureControl& c, const ExposureRequest& request) {
        const double duration_s = static_cast<double>(request.exposure_us) / 1'000'000.0;
        if (request.usb3 || duration_s <= kUsb2SettleMinExposure.count()) return true;
        const auto downloaded_ns = last_download_ns_.load();
        if (downloaded_ns == kNoDownload) return true;
        const util::TaskClock::clock::time_point downloaded_at{util::TaskClock::clock::duration(downloaded_ns)};
        const auto remaining = kUsb2PostDownloadSettle - (clock_.now() - downloaded_at);
        if (remaining <= util::TaskClock::clock::duration::zero()) return true;
        return c.wait_for(remaining);
    }

    // Writes the exposure register and triggers the exposure (a retry stops the failed one first), under
    // exposure_sdk_mutex_ so it is ordered with the driver's own stop: an exposure the driver already stopped is not
    // triggered (false). The stamp is the trigger, not setup latency (zwo.instructions.md). The register is written
    // again on a retry: the SDK is not guaranteed to keep it across an ASI_EXP_FAILED.
    bool trigger_exposure(util::CaptureControl& c, const ExposureRequest& request, bool retry) {
        std::lock_guard<std::mutex> sdk_lock(exposure_sdk_mutex_);
        if (stop_token_ == c.token()) {
            return false;
        }
        if (retry) {
            // A stop on a failed camera is a no-op; skipping it could make every retry fail at once.
            try {
                dev_.stop_exposure(request.camera_id);
            } catch (const std::exception& e) {
                if (!link_.is_open()) throw;  // a removal: no retry on a camera that is gone (issue #1667)
                ALPACA_LOG_DEBUG("ZWO", "best-effort stop before retry failed: " + printable(e.what()));
            }
            sdk_running_ = false;
        }
        // #2850 (ASI120MM Mini, SDK 1.41, Pi 4): a format written at one clock and snapped at the other never delivers
        // the frame and wedges the camera until a power cycle (bin 2, and bin 1 after a frame and a size change), so
        // the format is rewritten at the exposure's own clock. A long exposure then runs the slower RAW16 pacing.
        // #2912 (ASI120MM Mini, SDK 1.41, Pi 5 probe 2026-11-30): after a stopped long exposure (an abort, a retake),
        // a long start with only that slow-clock write behind it hands back a frame begun before the trigger, start
        // after start, so every long trigger first writes the format at the fast clock: fresh 6 of 6 times at 2 s,
        // plain and after an abort, where the slow-clock write alone was early 3 of 3 times after an abort.
        const bool slow_clock = request.exposure_us > kSlowClockAboveUs;
        const auto& f = request.frame;
        const auto write_format = [&] {
            dev_.set_roi_format(request.camera_id, f.effective_width, f.effective_height, f.bin, f.format.sdk);
            dev_.set_start_pos(request.camera_id, f.start_x, f.start_y);
        };
        if (slow_clock) {
            dev_.set_control_value(request.camera_id, ZWOControlType::Exposure, kFormatWriteExposureUs, false);
            write_format();
        }
        dev_.set_control_value(request.camera_id, ZWOControlType::Exposure, request.exposure_us, false);
        if (slow_clock || format_clock_slow_.load() || format_needs_restore_.load()) {
            write_format();
            format_needs_restore_ = false;
        }
        format_clock_slow_ = slow_clock;
        c.exposure_started();
        dev_.start_exposure(request.camera_id, request.is_dark);
        sdk_running_ = true;
        return true;
    }

    // StopExposure (#4188): ends the SDK exposure and returns the seconds it exposed, or nothing when an abort or a
    // disconnect has taken the exposure. Throws when the camera gives no frame. Rig, SDK 1.41, 2026-12-28 (ASI533MC Pro
    // and ASI120MM Mini): after ASIStopExposure the status reads ASI_EXP_SUCCESS and ASIGetDataAfterExp gives the
    // frame. The call returns about kStopReadout after the sensor stopped, and on an exposure too short to be cut (1 s
    // on the 533; on the Mini, most stops of a 3 s one) after the exposure's own end, so its return, not its start,
    // tells the length.
    std::optional<double> stop_and_keep_frame(util::CaptureControl& c, const ExposureRequest& request,
                                              util::TaskClock::clock::time_point started) {
        const auto called = clock_.now();
        bool ended = false;
        {
            std::lock_guard<std::mutex> sdk_lock(exposure_sdk_mutex_);
            ended = stop_token_ == c.token();
            if (!ended) {
                dev_.stop_exposure(request.camera_id);
                sdk_running_ = false;
            }
        }
        if (ended) {
            // An abort or a disconnect came first. An abort leaves the SDK stop to this body; a disconnect sent its
            // own.
            stop_left_running(request.camera_id);
            return std::nullopt;
        }
        const auto exposed = std::max(called, clock_.now() - kStopReadout) - started;
        if (c.stop_reason() != util::StopReason::None) {
            return std::nullopt;
        }
        if (dev_.get_exposure_status(request.camera_id) != ZWOExposureStatus::Success) {
            throw AlpacaException("the camera gave no frame after StopExposure", AlpacaError::DriverException);
        }
        return std::min(std::chrono::duration<double>(exposed).count(),
                        static_cast<double>(request.exposure_us) / 1'000'000.0);
    }

    // A body that ends early (a cancel, the watchdog, a throw) stops the SDK exposure it started, unless the driver
    // stopped it already or the camera is gone.
    void stop_left_running(int camera_id) {
        std::lock_guard<std::mutex> sdk_lock(exposure_sdk_mutex_);
        if (!sdk_running_) return;
        sdk_running_ = false;
        if (!link_.is_open()) return;
        try {
            dev_.stop_exposure(camera_id);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("ZWO", "stop_exposure on body exit failed: " + printable(e.what()));
        }
    }

    // Marks the exposure that owns the session as stopping and records its token. With none, the last token stays: an
    // aborted body can still be on its way to a retry, and only that token keeps it from the trigger (#4367).
    void mark_exposure_stopping() {
        if (const std::uint64_t token = session_.begin_stop(); token != 0) stop_token_ = token;
    }

    // The driver's SDK stop for a Disconnect or the destructor: marks the exposure that owns the session as
    // stopping (its failure is dropped, not kept) and records its token, so a body that has not triggered yet
    // never does, then stops the camera. Best effort: a failure is logged. Called without mutex_.
    void stop_sdk_exposure(std::optional<int> camera_id) {
        std::lock_guard<std::mutex> sdk_lock(exposure_sdk_mutex_);
        mark_exposure_stopping();
        sdk_running_ = false;
        if (!camera_id.has_value()) return;
        try {
            dev_.stop_exposure(camera_id.value());
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("ZWO", "stop_exposure during disconnect failed: " + printable(e.what()));
        }
    }

    std::optional<int> current_camera_id() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_id_;
    }

    int device_number_;
    ZwoCameraBinding binding_;
    std::optional<int> camera_id_;
    ZWOSDK& sdk_;
    util::TaskClock& clock_;
    ZwoCameraSeams seams_;  // test seams, bound in the constructor; empty in production
    std::string serial_number_;
    ZWOCameraInfo camera_info_;
    bool camera_info_valid_;

    std::unordered_map<ZWOControlType, ZWOControlCaps> control_caps_;

    // Connected (issue #1500), the loss reason (decision 0009 rule 5) and the loss stamp (rule 3): begin_connect(),
    // begin_disconnect() and publish_open() in set_connected(), mark_lost() when a device call shows the camera is
    // gone (rule 2a; issue #3308). Its own mutex is a leaf (taken under mutex_ or with none held), never taken under
    // lost_mutex_.
    mutable util::LostLinkLatch link_;
    // The open this driver holds (open_link_ 0 = none): written by set_connected() under transition_mutex_ only,
    // read by any thread running a device call. Both are set before publish_open() and reset (0, -1) by
    // release_open() before its close.
    std::atomic<int> open_id_{-1};
    std::atomic<std::uint64_t> open_link_{0};
    // A leaf lock (taken under mutex_ or with none held, takes no other): the log label.
    mutable std::mutex lost_mutex_;
    std::string unit_label_{"ZWO camera"};
    // Under transition_mutex_: the serial every Connect binds once one is known (in memory, not persisted).
    std::string bound_serial_;
    std::string reported_serial_;  // connect path only, under transition_mutex_
    std::string reported_name_;    // connect path only, under transition_mutex_
    // True while set_connected(true) runs its SDK handshake with mutex_ released.
    std::atomic<bool> connect_in_flight_{false};
    // True from connect until the first CCDTemperature read of the connection (#722).
    mutable std::atomic<bool> first_temperature_read_pending_{false};
    static constexpr int kFirstTemperatureRetries = 5;
    static constexpr std::chrono::milliseconds kFirstTemperatureRetryDelay{50};
    std::mutex transition_mutex_;
    mutable std::mutex mutex_;

    CaptureFormat image_format_;
    int bin_x_;
    int bin_y_;
    int num_x_;
    int num_y_;
    int roi_width_effective_;
    int roi_height_effective_;
    // Offset of the client-requested start inside the padded SDK ROI (the
    // applied start is shifted left/up when the pad would overflow the
    // sensor); frame_image crops at this offset.
    int roi_crop_x_;
    int roi_crop_y_;
    int start_x_;
    int start_y_;

    static constexpr int kExposureRetries = 2;
    // See settle_after_usb2_download(): the body waits up to this long before the trigger.
    static constexpr std::chrono::milliseconds kUsb2PostDownloadSettle{600};
    static constexpr std::chrono::duration<double> kUsb2SettleMinExposure{3.0};
    static constexpr std::int64_t kNoDownload = std::numeric_limits<std::int64_t>::min();
    // TaskClock time (ns since its epoch) of the last successful ASIGetDataAfterExp on this connection, or
    // kNoDownload. Written by the body, read by the next body; reset by a connect and a disconnect.
    mutable std::atomic<std::int64_t> last_download_ns_{kNoDownload};
    // #4393: whether a frame was read on this connection, and how many exposures the SDK failed before one was.
    // Written by the exposure body and, with no body running, by the connect.
    std::atomic<bool> frame_since_connect_{false};
    std::atomic<int> failures_since_connect_{0};
    static constexpr int kStuckAfterFailures = 2;
    static constexpr const char* kReplugAdvice =
        "the camera has sent no image since it was connected. Unplug its USB cable, plug it in again, then connect "
        "again";
    static constexpr std::chrono::milliseconds kExposureRetryInterval{250};
    // Issue #2187: a retry starts only when it is expected to end within this of the exposure's own end, measured
    // from the first trigger. PHD2 drops a camera whose frame is not ready 15 s past the exposure; 10 s leaves the
    // download and the client's poll inside that. A 1 s guide exposure keeps both retries (each attempt ~2.2 s on
    // the rig); a 5 s one keeps one. Since a retry counts at least one full exposure, a first failure reported more
    // than ~10 s after the trigger is never retried, whatever the exposure length, so a 10 s or longer exposure is
    // retried only when its failure comes within its first ~10 s.
    static constexpr std::chrono::seconds kRetryBudget{10};
    // The status poll's step (Player One's readiness step) and the session's default margin (Player One's grace,
    // the SVBONY margin); each start passes kExposureRetries x duration + this (decision 0020 rule 4).
    static constexpr std::chrono::milliseconds kStatusPollInterval{50};
    // A StopExposure is sent to the SDK no earlier than this into the exposure (#4188). Rig, SDK 1.41 (ASI533MC Pro,
    // ASI120MM Mini): a stop at 5, 50 or 150 ms ended in ASI_EXP_FAILED with no frame, one at 300 ms gave the frame.
    static constexpr std::chrono::milliseconds kStopKeepsFrameAfter{500};
    // ASIStopExposure returns this long after the sensor stopped (rig: 389 to 400 ms on the ASI533MC Pro).
    static constexpr std::chrono::milliseconds kStopReadout{400};
    static constexpr long kSlowClockAboveUs = 100'000;  // SDK 1.41: a longer exposure register runs the slowest clock
    static constexpr long kFormatWriteExposureUs = 10'000;  // under kSlowClockAboveUs
    // Issue #2414: how much earlier than its trigger plus the exposure a frame may be reported ready and still count
    // as fresh. A fresh frame cannot be ready before then except by the sensor rounding the exposure to whole lines
    // (well under 1 ms) and the camera's clock running fast against the host's (crystals hold 50-100 ppm; the 0.1 %
    // term is ten times that). The fixed 20 ms absorbs scheduling and SDK call jitter around the stamp. On the rig the
    // client had the stale frames 0.92-0.95 s after a 1 s StartExposure, download included; any frame seen 21 ms or
    // more early in a 1 s exposure is refused, and with the 50 ms status poll one ready 71 ms or more early always is.
    static constexpr std::chrono::milliseconds kEarlyFrameTolerance{20};
    static constexpr long kEarlyFrameToleranceDivisor = 1000;  // the 0.1 % term
    static std::chrono::microseconds early_frame_tolerance(std::chrono::microseconds exposure) {
        return kEarlyFrameTolerance + exposure / kEarlyFrameToleranceDivisor;
    }
    static constexpr std::chrono::seconds kWatchdogGrace{15};
    // How long StartExposure and the geometry setters wait for an aborted body's ASIStopExposure: up to 3.18 s
    // measured on an ASI120MM Mini (#2721), so the session's 2 s default refused abort-then-start there (#2831).
    static constexpr std::chrono::milliseconds kStopWait{5000};
    // A leaf of the exposure path, never held with mutex_: orders the body's trigger with the driver's SDK stop, so an
    // exposure the driver stopped is never triggered after it, and a stopped one is not stopped twice. Lock order:
    // exposure_sdk_mutex_ -> session mutex -> SDK-wrapper mutex.
    mutable std::mutex exposure_sdk_mutex_;
    // The session token of the exposure the driver stopped last (CaptureSession::begin_stop(), #2043); 0 before
    // the first stop. A body compares it with its own CaptureControl::token().
    // Atomic: AbortExposure writes it without exposure_sdk_mutex_ (#2721).
    std::atomic<std::uint64_t> stop_token_{0};
    // A StopExposure arrived for the exposure that is starting or running (#4188). Written under mutex_, cleared as a
    // start is reserved, read by the body's status poll.
    std::atomic<bool> stop_requested_{false};
    // Whether the last frame-format write ran at the slow clock (#2850): the setters' writes are fast (#2417), the
    // exposure body's rewrite follows its exposure.
    std::atomic<bool> format_clock_slow_{false};
    // A rejected SDK geometry write can leave a partial window. Reapply the committed frame before the next trigger.
    std::atomic<bool> format_needs_restore_{false};
    bool sdk_running_{false};  // the body triggered an SDK exposure nothing has stopped yet

    // True from a pulse's start until the camera took the last pending turn-off. Under mutex_, as pulse_failure_.
    bool pulse_guiding_;
    // Why a guide output could not be turned off; empty when none is stuck on. IsPulseGuiding raises it.
    std::string pulse_failure_;
    // A started pulse's turn-off: sent at `deadline` on the open it was started on, so it never reaches a camera
    // reopened since (decision 0009 rule 3). It stays pending until the camera takes it or is gone (#3910).
    struct PendingOff {
        util::TaskClock::clock::time_point deadline;
        int camera_id;
        std::uint64_t link;
        util::LostLinkLatch::Word word;  // the connection it belongs to, for note_loss()
        ZWOGuideDirection direction;
        std::string error;  // the last refused turn-off; empty before one
    };
    // A refused turn-off is sent again this much later, for as long as the camera is connected; a Disconnect and a
    // PulseGuide whose timer did not start send it kPulseOffAttempts times.
    static constexpr std::chrono::milliseconds kPulseOffRetry{250};
    static constexpr int kPulseOffAttempts = 3;
    // Serialises pulse_guide() with stop_pulse_timer(). Lock order: transition_mutex_, pulse_lifecycle_mutex_,
    // pulse_mutex_, mutex_; the timer body takes pulse_mutex_, then mutex_ for the flag.
    std::mutex pulse_lifecycle_mutex_;
    // The claim lock for pulse_slot_ (decision 0006 rule 3): guards pending_offs_, and pulse_guide() bumps
    // pulse_generation_ under it and mutex_.
    std::mutex pulse_mutex_;
    std::vector<PendingOff> pending_offs_;
    util::OperationGeneration pulse_generation_;
    // The pulse-guide timer body; Disconnect, Connect and the destructor cancel and join it (stop_pulse_timer), a
    // link loss cancels it.
    mutable util::AsyncOperation pulse_slot_{"zwo-camera-pulse", pulse_generation_, clock_};

    // Sends each pulse's turn-off when it is due. Superseded, it returns and the new body takes over the list;
    // cancelled, it ends every pending pulse now.
    void run_pulse_timer(util::OperationContext& ctx) {
        for (;;) {
            util::TaskClock::clock::time_point next = util::TaskClock::clock::time_point::max();
            {
                std::lock_guard<std::mutex> plock(pulse_mutex_);
                if (pending_offs_.empty()) {
                    return;
                }
                for (const auto& off : pending_offs_) {
                    next = std::min(next, off.deadline);
                }
            }
            const auto now = clock_.now();
            if (!ctx.wait_for(next > now ? next - now : util::TaskClock::clock::duration::zero())) {
                end_pulses(util::TaskClock::clock::time_point::max(), &ctx);
                return;
            }
            end_pulses(clock_.now(), &ctx);
        }
    }

    // Caller holds pulse_mutex_.
    std::vector<PendingOff>::const_iterator first_refused_off() const {
        return std::find_if(pending_offs_.begin(), pending_offs_.end(),
                            [](const PendingOff& off) { return !off.error.empty(); });
    }

    // Publishes what IsPulseGuiding answers from the pending turn-offs. Caller holds pulse_mutex_.
    void publish_pulse_state() {
        const auto refused = first_refused_off();
        std::lock_guard<std::mutex> lock(mutex_);
        pulse_guiding_ = !pending_offs_.empty();
        pulse_failure_ = refused == pending_offs_.end() ? std::string() : refused->error;
    }

    // Sends the turn-off of every pending pulse due by `due_by`, on its own link, once. From a body, only while the
    // body is not superseded (decision 0006 rule 6). Takes pulse_mutex_, then mutex_ for the published state.
    void end_pulses(util::TaskClock::clock::time_point due_by, const util::OperationContext* ctx) {
        std::lock_guard<std::mutex> plock(pulse_mutex_);
        if (ctx != nullptr && ctx->stop_reason() == util::StopReason::Superseded) {
            return;
        }
        std::stable_sort(pending_offs_.begin(), pending_offs_.end(),
                         [](const PendingOff& a, const PendingOff& b) { return a.deadline < b.deadline; });
        for (auto off = pending_offs_.begin(); off != pending_offs_.end();) {
            off = off->deadline <= due_by && turn_off(*off) ? pending_offs_.erase(off) : std::next(off);
        }
        publish_pulse_state();
    }

    // True when the pulse is over: the camera took the turn-off, or is gone (it has no output left to stop). Else the
    // error is kept and the turn-off is due again after kPulseOffRetry. Caller holds pulse_mutex_.
    bool turn_off(PendingOff& off) {
        const std::string output = std::string("ST4 guide output ") + direction_name(off.direction);
        try {
            // A stale link is refused by the table without touching the camera.
            sdk_.with_link(off.camera_id, off.link, [&] { sdk_.pulse_guide_off(off.camera_id, off.direction); });
        } catch (const std::exception& e) {
            if (util::is_link_loss(e)) {
                ALPACA_LOG_WARN("ZWO", output + " not turned off, the camera is gone: " + printable(e.what()));
                note_loss(off.word, e);
                return true;
            }
            if (off.error.empty()) {
                ALPACA_LOG_WARN("ZWO", output + " could not be turned off, trying again: " + printable(e.what()));
            }
            off.error = output + " could not be turned off and may still be on: " + e.what();
            off.deadline = clock_.now() + kPulseOffRetry;
            return false;
        }
        if (!off.error.empty()) {
            ALPACA_LOG_INFO("ZWO", output + " turned off after a refused turn-off");
        }
        return true;
    }

    static const char* direction_name(ZWOGuideDirection direction) {
        switch (direction) {
            case ZWOGuideDirection::North:
                return "North";
            case ZWOGuideDirection::South:
                return "South";
            case ZWOGuideDirection::East:
                return "East";
            case ZWOGuideDirection::West:
                break;
        }
        return "West";
    }

    // Ends every pending pulse now with no timer body running, up to kPulseOffAttempts turn-offs each. True when none
    // is left.
    bool end_pulses_with_retries() {
        for (int attempt = 1;; ++attempt) {
            end_pulses(util::TaskClock::clock::time_point::max(), nullptr);
            {
                std::lock_guard<std::mutex> plock(pulse_mutex_);
                if (pending_offs_.empty()) {
                    return true;
                }
            }
            if (attempt == kPulseOffAttempts) {
                return false;
            }
            clock_.sleep_for(kPulseOffRetry);
        }
    }

    // The last step before the open is dropped: joins the timer and ends every pending pulse. An output the camera
    // still does not turn off is logged, forgotten (its link goes away) and returned as the error text, else "".
    std::string finish_pulses() {
        stop_pulse_timer();
        if (end_pulses_with_retries()) {
            return {};
        }
        std::lock_guard<std::mutex> plock(pulse_mutex_);
        std::string text;
        for (const auto& off : pending_offs_) {
            text += off.error + "; ";
        }
        text += "unplug the ST4 guide cable or the camera's USB cable";
        pending_offs_.clear();
        publish_pulse_state();
        ALPACA_LOG_ERROR("ZWO", printable(text));
        return text;
    }

    // async_operation.h Rule 8: cancels and joins the timer, which sends every pending turn-off first. Called without
    // mutex_ held; Disconnect and Connect call it under transition_mutex_.
    void stop_pulse_timer() {
        std::lock_guard<std::mutex> pulse_lifecycle(pulse_lifecycle_mutex_);
        pulse_slot_.cancel_all_and_join();
    }

    void ensure_connected() const {
        if (!link_.is_open()) {
            throw_not_connected();
        }
    }

    [[noreturn]] void throw_not_connected() const { link_.throw_not_connected("Camera not connected"); }

    // Runs one device call under the open this driver holds. A call for another id than the open's is a stale
    // snapshot from before a reconnect (or any id after Disconnect): refused without touching the new link. A
    // NotConnected from the call (a removal code; the table already retired the open and closed the dead handle, or
    // refused a link it retired) drops the link at once, per decision 0009 rule 2a and #1656; any other error
    // surfaces as itself. Takes no driver lock but the leaves lost_mutex_ and the latch's, one after the other, so it
    // may run with mutex_ held.
    template <typename Fn>
    auto on_link(int camera_id, Fn&& fn) const {
        using Result = decltype(fn());
        const auto captured = link_.load();
        if (camera_id != open_id_.load()) {
            throw AlpacaException("Camera not connected", AlpacaError::NotConnected);
        }
        try {
            if constexpr (std::is_void_v<Result>) {
                sdk_.with_link(camera_id, open_link_.load(), [&] { fn(); });
            } else {
                std::optional<Result> result;
                sdk_.with_link(camera_id, open_link_.load(), [&] { result.emplace(fn()); });
                // NOLINTNEXTLINE(bugprone-unchecked-optional-access) -- with_link runs its callback or throws.
                return std::move(result).value();
            }
        } catch (const std::exception& e) {
            if (!util::is_link_loss(e)) {
                throw;
            }
            note_loss(captured, e);
            throw_not_connected();
        }
    }

    void note_loss(util::LostLinkLatch::Word captured, const std::exception& e) const {
        std::string label;
        {
            std::lock_guard<std::mutex> lost(lost_mutex_);
            label = unit_label_;
        }
        // Decision 0009 rules 3 and 5: the reason and the task-clock stamp are latched with the loss, in one step.
        if (!link_.mark_lost(captured, label + " was removed from USB; Connect again when it is back", clock_.now())) {
            return;  // a disconnect, a relink or another call got there first
        }
        // May run with mutex_ held, so cancel only (async_operation.h Rule 7); the next Disconnect, Connect or the
        // destructor joins the timer. Neither the slot nor the test callback may run under a leaf lock.
        pulse_slot_.cancel();
        seams_.after_loss_cancel();
        ALPACA_LOG_WARN("ZWO", label + " lost (" + printable(e.what()) + ")");
    }

    // Drops this driver's open, if any. A close that fails because the camera is gone is logged and swallowed (a
    // Disconnect after a replug must complete); any other close error surfaces. Caller holds transition_mutex_.
    void release_open() {
        const std::uint64_t link = open_link_.exchange(0);
        const int id = open_id_.exchange(-1);
        if (link == 0) {
            return;
        }
        try {
            sdk_.close_camera_link(id, link);
        } catch (const std::exception& e) {
            if (!util::is_link_loss(e)) {
                throw;
            }
            ALPACA_LOG_WARN("ZWO", "close of a removed camera: " + printable(e.what()));
        }
    }

    // The per-device SDK calls, each under this driver's open (on_link). Same names as ZWOSDK, so a call site reads
    // as before. Never used for enumeration or info lookups, which need no link.
    class OpenCalls {
    public:
        explicit OpenCalls(ZWOCameraDriver& driver) : driver_(driver) {}
        std::vector<ZWOControlCaps> get_control_caps(int id) {
            return driver_.on_link(id, [&] { return driver_.sdk_.get_control_caps(id); });
        }
        bool get_control_value(int id, ZWOControlType type, long& value, bool& is_auto) {
            return driver_.on_link(id, [&] { return driver_.sdk_.get_control_value(id, type, value, is_auto); });
        }
        void set_control_value(int id, ZWOControlType type, long value, bool is_auto) {
            driver_.on_link(id, [&] { driver_.sdk_.set_control_value(id, type, value, is_auto); });
        }
        ZWOROIFormat get_roi_format(int id) {
            return driver_.on_link(id, [&] { return driver_.sdk_.get_roi_format(id); });
        }
        void set_roi_format(int id, int width, int height, int bin, ZWOImageType type) {
            driver_.on_link(id, [&] { driver_.sdk_.set_roi_format(id, width, height, bin, type); });
        }
        ZWOStartPos get_start_pos(int id) {
            return driver_.on_link(id, [&] { return driver_.sdk_.get_start_pos(id); });
        }
        void set_start_pos(int id, int start_x, int start_y) {
            driver_.on_link(id, [&] { driver_.sdk_.set_start_pos(id, start_x, start_y); });
        }
        void start_exposure(int id, bool is_dark) {
            driver_.on_link(id, [&] { driver_.sdk_.start_exposure(id, is_dark); });
        }
        void stop_exposure(int id) {
            driver_.on_link(id, [&] { driver_.sdk_.stop_exposure(id); });
        }
        ZWOExposureStatus get_exposure_status(int id) {
            return driver_.on_link(id, [&] { return driver_.sdk_.get_exposure_status(id); });
        }
        void get_data_after_exposure(int id, std::uint8_t* buffer, long buffer_size) {
            driver_.on_link(id, [&] { driver_.sdk_.get_data_after_exposure(id, buffer, buffer_size); });
        }
        void pulse_guide_on(int id, ZWOGuideDirection direction) {
            driver_.on_link(id, [&] { driver_.sdk_.pulse_guide_on(id, direction); });
        }

    private:
        ZWOCameraDriver& driver_;
    };
    mutable OpenCalls dev_;
    // Declared after every member the exposure body touches: destroyed first, so the body is joined before they die.
    util::CaptureSession session_{"ZWO", clock_, kWatchdogGrace, kStopWait};

    // Decision 0020 rules 5 and 9: a frame setting is refused while a start is reserved, while an exposure exposes or
    // downloads, and while a cancelled or failed body is still returning (it may still be in the SDK) after the
    // setter's kStopWait wait (session_.wait_until_idle(), taken before mutex_). A write keeps a Ready frame: a
    // geometry write is the next exposure's frame (#3839), and a Gain, Offset or FastReadout write does not touch it.
    // Called by the geometry setters and set_frame_control_or_throw() (Gain, Offset, FastReadout, ReadoutMode); the
    // cooler setters stay writable (#3840). Caller holds mutex_.
    void ensure_frame_settings_mutable_locked() const { session_.ensure_settings_unlocked(); }

    // The SDK's ROI and start readback must match the exposure's frame. Takes no driver lock (the body calls it).
    void validate_frame_format(int camera_id, const ExposureFrame& frame, const std::vector<ZWOImageType>& formats) {
        const ZWOROIFormat actual = dev_.get_roi_format(camera_id);
        const ZWOStartPos actual_start = dev_.get_start_pos(camera_id);
        if (actual.width <= 0 || actual.height <= 0 || actual.bin <= 0 || actual.image_type == ZWOImageType::Unknown ||
            actual.width != frame.effective_width || actual.height != frame.effective_height ||
            actual.bin != frame.bin || actual.image_type != frame.format.sdk || actual_start.start_x != frame.start_x ||
            actual_start.start_y != frame.start_y || !supports_format(formats, actual.image_type)) {
            util::throw_invalid_camera_image("ZWO ROI readback does not match the exposure frame");
        }
    }

    void reset_exposure_state_locked() {
        last_download_ns_.store(kNoDownload);
        frame_since_connect_.store(false);
        failures_since_connect_.store(0);
        // A disconnect racing an in-flight pulse must not leave
        // IsPulseGuiding=true for a freshly reconnected client.
        pulse_guiding_ = false;
        pulse_failure_.clear();
    }

    // Whether the frame fits (#2261): the shared sensor check, then the ZWO alignment (width%8, height%2 after
    // binning) must leave a frame. StartExposure refuses a frame that does not with one ZWO text; a setter only
    // leaves the SDK window as it was.
    std::optional<std::pair<int, int>> valid_roi_size_locked(int width, int height, int start_x, int start_y) const {
        if (!camera_info_valid_ ||
            util::frame_sensor_misfit(util::CameraFrame{bin_x_, bin_y_, width, height, start_x, start_y},
                                      camera_info_.max_width / bin_x_, camera_info_.max_height / bin_y_) != nullptr) {
            return std::nullopt;
        }
        int adjusted_width = 0;
        int adjusted_height = 0;
        if (!adjust_roi_size_locked(width, height, bin_x_, adjusted_width, adjusted_height)) return std::nullopt;
        return std::pair{adjusted_width, adjusted_height};
    }

    // Align UP to the SDK divisor (pad), per the ascom-contract.instructions.md "Camera ROI
    // alignment" rule: keep the client-requested geometry for the interface,
    // pad the SDK ROI so it fully COVERS the request, and stride-crop the
    // delivered frame back to the requested size (ToupTek reference
    // approach) — never align down and fabricate black edge columns.
    static int align_roi_dimension(int value, int multiple, int limit) {
        const int last_aligned = limit - (limit % multiple);
        if (value >= last_aligned) return last_aligned;
        const int rem = value % multiple;
        return rem == 0 ? value : value + (multiple - rem);
    }

    bool adjust_roi_size_locked(int requested_width, int requested_height, int bin, int& adjusted_width,
                                int& adjusted_height) const {
        // Both callers have sensor metadata. Validated frame requests fit the sensor, and a bin change
        // requests the full binned sensor. An SDK reporting no usable, aligned pixels still refuses the ROI.
        if (requested_width <= 0 || requested_height <= 0) return false;
        const int max_width = camera_info_.max_width / bin;
        const int max_height = camera_info_.max_height / bin;

        const int candidate_width = align_roi_dimension(requested_width, 8, max_width);
        const int candidate_height = align_roi_dimension(requested_height, 2, max_height);
        if (candidate_width <= 0 || candidate_height <= 0) {
            return false;
        }

        adjusted_width = candidate_width;
        adjusted_height = candidate_height;
        return true;
    }

    // The padded ROI can push start+width past the sensor when the client
    // requests an edge-touching sub-frame; shift the applied start left/up so
    // the SDK window stays on-sensor while still covering the requested
    // region, and record the crop offset so frame_image reads
    // the requested pixels out of the padded buffer (ToupTek approach).
    void apply_start_pos_locked(int camera_id, int start_x, int start_y, int width, int height) {
        const int max_width = camera_info_.max_width / bin_x_;
        const int max_height = camera_info_.max_height / bin_y_;
        const int applied_x = std::clamp(start_x, 0, std::max(0, max_width - width));
        const int applied_y = std::clamp(start_y, 0, std::max(0, max_height - height));
        dev_.set_start_pos(camera_id, applied_x, applied_y);
        roi_crop_x_ = start_x - applied_x;
        roi_crop_y_ = start_y - applied_y;
    }

    // Runs with mutex_ released: the sink writes the stored entry. A failed save never fails the connect.
    void report_identity_learned(const std::string& serial, const std::string& reported_name) {
        // A camera with no serial still stores its name, so later connects open only that model.
        if (!serial.empty() && binding_.connect_claims) binding_.connect_claims->claim(device_number_, serial);
        const std::string name = trim_zwo_name(reported_name);
        const bool new_serial = !serial.empty() && binding_.identity.serial.empty() && serial != reported_serial_;
        const bool new_name = binding_.identity.camera_name.empty() && !name.empty() && name != reported_name_;
        if ((!new_serial && !new_name) || !binding_.on_identity_learned) return;
        try {
            binding_.on_identity_learned(new_serial ? serial : std::string(), new_name ? name : std::string());
            reported_serial_ = serial;
            reported_name_ = name;
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("ZWO", "Could not store the learned camera identity: " + std::string(e.what()));
        }
    }

    // Touches no driver state, so it runs with mutex_ released.
    int resolve_camera_id() {
        std::vector<ZwoUnreadableSlot> unreadable;
        const auto found = sdk_.enumerate_identified_cameras(trim_zwo_name(binding_.identity.camera_name), &unreadable);
        // Once a serial is known, every Connect binds it, never the id or index the entry started from.
        ZwoConfiguredIdentity identity = binding_.identity;
        if (identity.serial.empty() && !bound_serial_.empty()) {
            identity.serial = bound_serial_;
        }
        std::set<std::string> claimed = binding_.claimed_serials;
        if (binding_.connect_claims) claimed.merge(binding_.connect_claims->others(device_number_));
        const auto result = resolve_zwo_camera(identity, found, claimed);
        if (!result.camera.has_value()) {
            // The camera this entry means may be the slot the SDK could not read: say so.
            std::string message = result.message;
            if (identity.serial.empty() && trim_zwo_name(identity.camera_name).empty()) {
                message = describe_unbound_zwo_camera(identity, message, &found);
            }
            const std::string hint = describe_unreadable_zwo_slots(unreadable);
            if (!hint.empty()) {
                message += ". " + hint;
            }
            ALPACA_LOG_WARN("ZWO", message);
            throw AlpacaException(message, result.failure == ZwoResolveFailure::IndexOutOfRange
                                               ? AlpacaError::InvalidValue
                                               : AlpacaError::NotConnected);
        }
        const auto& camera = result.camera.value();
        ALPACA_LOG_INFO("ZWO", "Using camera index " + std::to_string(camera.index) + ": " + camera.name + " (ID " +
                                   std::to_string(camera.camera_id) + ")");
        return camera.camera_id;
    }

    // The SDK read runs with mutex_ released: under LockedZWOSDK the decorator lock is taken before mutex_ on the
    // connect path, so holding mutex_ across the read would invert the order.
    void preload_camera_info_locked() {
        std::optional<int> camera_id;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Called only from the constructor, before it publishes any camera metadata.
            camera_id = camera_id_;
        }

        try {
            if (camera_id.has_value()) {
                ZWOCameraInfo info;
                if (sdk_.get_camera_info_by_id(camera_id.value(), info)) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    // Same rule as the refresh below: another camera at this id is not this entry (#1958).
                    const std::string expected = expected_model();
                    if (!expected.empty() && trim_zwo_name(info.name) != expected) {
                        return;
                    }
                    camera_info_ = info;
                    camera_info_valid_ = true;
                }
            }
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG("ZWO", "Unable to preload camera info: " + std::string(e.what()));
        }
    }

    // The model this entry is bound to: its stored cameraName, trimmed. Empty when the entry has none, and then a
    // by-id read is taken as it is. Only an entry that has not connected since it was registered reads by id: a
    // Disconnect clears camera_id_, and the camera_info_ of the last Connect stays. binding_ is written only by the
    // constructor, so this needs no lock.
    std::string expected_model() const { return trim_zwo_name(binding_.identity.camera_name); }

    void refresh_cached_camera_info_if_needed() {
        // A connect in flight owns the SDK: the by-id read would wait out its open.
        if (link_.is_open() || connect_in_flight_.load()) {
            return;
        }

        std::optional<int> camera_id;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            camera_id = camera_id_;
        }

        // By id only, and cheap (no camera is opened): the name is shown on
        // every management poll. The id is a hint; the next connect resolves
        // the camera again by serial, so a stale id is never rebound here.
        try {
            if (camera_id.has_value()) {
                ZWOCameraInfo info;
                if (sdk_.get_camera_info_by_id(camera_id.value(), info)) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    // A connect ran while the by-id read was out: it owns camera_info_ now
                    // (decision 0016 rule 6), and this read may come from a stale id.
                    if (link_.is_open() || connect_in_flight_.load() || camera_id_ != camera_id) {
                        return;
                    }
                    // The id is only a hint: while the bound camera is away the SDK can give the same id to
                    // another camera, and its model must not become this entry's name (issue #1958).
                    const std::string expected = expected_model();
                    if (!expected.empty() && trim_zwo_name(info.name) != expected) {
                        return;
                    }
                    camera_info_ = info;
                    camera_info_valid_ = true;
                }
            }
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG("ZWO", "Unable to refresh camera info: " + std::string(e.what()));
        }
    }

    // ASI SDK 1.41 (rig SDK debug log, ASI120MM Mini): with the exposure register above 100 ms the SDK runs the
    // sensor at its slowest clock, and a frame-format or USB Limit write there paces RAW16 above the USB Limit
    // (23.95 MB/s at limit 40 instead of 17.20; frames lose bytes on a Pi 4 USB2 path). The SDK reloads the last
    // exposure from ASIconfig.xml at every open, so the register is set short before the connect's and the setters'
    // writes. Each exposure writes its own value before it triggers (trigger_exposure()): one over 100 ms writes the
    // format at the short register and then at its own (#2850, #2912) every time, one up to 100 ms rewrites it only
    // after a slow-clock write, so the fast pacing holds for exposures up to 100 ms only.
    void shorten_exposure_register(int camera_id,
                                   const std::unordered_map<ZWOControlType, ZWOControlCaps>& control_caps) {
        long exposure_us = kFormatWriteExposureUs;
        if (const auto it = control_caps.find(ZWOControlType::Exposure); it != control_caps.end()) {
            exposure_us = std::clamp(exposure_us, it->second.min_value, it->second.max_value);
        }
        dev_.set_control_value(camera_id, ZWOControlType::Exposure, exposure_us, false);
        format_clock_slow_ = false;
    }

    // Runs with mutex_ released: the caps and the camera name come from the connect in flight.
    void apply_usb_bandwidth(int camera_id, const std::unordered_map<ZWOControlType, ZWOControlCaps>& control_caps,
                             const std::string& camera_name) {
        const auto it = control_caps.find(ZWOControlType::BandwidthOverload);
        if (it == control_caps.end() || !it->second.is_writable) {
            if (binding_.usb_bandwidth) {
                throw AlpacaException("USB Limit is not writable on this camera; clear usbBandwidth in setup",
                                      AlpacaError::DriverException);
            }
            ALPACA_LOG_INFO("ZWO", camera_name + ": USB Limit unavailable; leaving SDK setting unchanged");
            return;
        }
        const auto& caps = it->second;
        if (caps.min_value > caps.max_value) {
            throw AlpacaException("USB Limit: camera reported an invalid range", AlpacaError::DriverException);
        }
        const auto requested = binding_.usb_bandwidth;
        if (requested &&
            (*requested < 0 || *requested > 100 || *requested < caps.min_value || *requested > caps.max_value)) {
            throw AlpacaException("USB Limit usbBandwidth must be within the camera range " +
                                      std::to_string(caps.min_value) + ".." + std::to_string(caps.max_value) +
                                      " (setup accepts 0..100)",
                                  AlpacaError::DriverException);
        }
        const auto default_bandwidth = static_cast<long>(catalog::kZwoCamUsbBandwidth.default_value);
        const long applied =
            requested ? static_cast<long>(*requested) : std::clamp(default_bandwidth, caps.min_value, caps.max_value);
        try {
            dev_.set_control_value(camera_id, ZWOControlType::BandwidthOverload, applied, false);
            long actual = 0;
            bool is_auto = false;
            if (!dev_.get_control_value(camera_id, ZWOControlType::BandwidthOverload, actual, is_auto)) {
                throw AlpacaException("camera did not return the USB Limit readback", AlpacaError::DriverException);
            }
            if (actual != applied || is_auto) {
                if (requested) {
                    throw AlpacaException("camera did not confirm the requested value in manual mode",
                                          AlpacaError::DriverException);
                }
                ALPACA_LOG_WARN("ZWO", camera_name + ": USB Limit default requested " +
                                           std::to_string(default_bandwidth) + " (clamped to " +
                                           std::to_string(applied) + "), read back " + std::to_string(actual) +
                                           (is_auto ? " auto" : " manual") + "; continuing connection");
                return;
            }
        } catch (const std::exception& e) {
            throw AlpacaException("USB Limit: " + std::string(e.what()), AlpacaError::DriverException);
        }
        ALPACA_LOG_INFO(
            "ZWO", camera_name + " (camera id " + std::to_string(camera_id) + "): USB Limit " +
                       (requested ? std::to_string(*requested) : "default " + std::to_string(default_bandwidth)) +
                       " applied " + std::to_string(applied) + " manual; range " + std::to_string(caps.min_value) +
                       ".." + std::to_string(caps.max_value) + ", SDK default " + std::to_string(caps.default_value));
    }

    static CaptureFormat select_default_format(const ZWOCameraInfo& camera_info, bool camera_info_valid) {
        if (!camera_info_valid) {
            return {ZWOImageType::Raw8, util::FrameFormat::Mono8};
        }
        if (supports_format(camera_info.supported_formats, ZWOImageType::Raw16)) {
            return {ZWOImageType::Raw16, util::FrameFormat::Mono16};
        }
        if (supports_format(camera_info.supported_formats, ZWOImageType::Raw8)) {
            return {ZWOImageType::Raw8, util::FrameFormat::Mono8};
        }
        if (supports_format(camera_info.supported_formats, ZWOImageType::Y8)) {
            return {ZWOImageType::Y8, util::FrameFormat::Mono8};
        }
        if (supports_format(camera_info.supported_formats, ZWOImageType::Rgb24)) {
            return {ZWOImageType::Rgb24, util::FrameFormat::Bgr24};
        }
        util::throw_invalid_camera_image("camera reports no supported image format");
    }

    bool can_get_control(ZWOControlType type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return control_caps_.find(type) != control_caps_.end();
    }

    // ReadoutMode and ReadoutModes: NotConnected while disconnected, when the caps are empty.
    bool has_high_speed_mode() const {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return control_caps_.find(ZWOControlType::HighSpeedMode) != control_caps_.end();
    }

    // Requires mutex_ held. The reference is only valid while the lock is.
    const ZWOControlCaps& control_caps_or_throw_locked(ZWOControlType type) const {
        auto it = control_caps_.find(type);
        if (it == control_caps_.end()) {
            throw AlpacaException("Control not supported", AlpacaError::NotImplemented);
        }
        return it->second;
    }

    // By value: returning a reference out of the locked map was a dangling
    // read once a reconnect reloaded control_caps_ (same audit as issue #116).
    ZWOControlCaps get_control_caps_or_throw(ZWOControlType type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return control_caps_or_throw_locked(type);
    }

    // Under mutex_: Disconnect clears the ID before releasing the SDK open. An operation can reach this
    // check after its public connection check, for example when a temperature retry wakes after Disconnect.
    int camera_id_locked() const {
        if (!camera_id_) throw AlpacaException("Camera ID not set", AlpacaError::NotConnected);
        return *camera_id_;
    }

    // Caps check, id read, and SDK call under ONE mutex_ hold (driver-lifecycle.instructions.md
    // shape (a)) — the previous shape snapshotted the id and called the SDK
    // unlocked, racing a concurrent disconnect's close (issue #116).
    long get_control_value_or_throw(ZWOControlType type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        control_caps_or_throw_locked(type);
        bool is_auto = false;
        long value = 0;
        if (!dev_.get_control_value(camera_id_locked(), type, value, is_auto)) {
            throw AlpacaException("Failed to get control value", AlpacaError::DriverException);
        }
        return value;
    }

    // CoolerOn and TargetTemperature: writable while an exposure runs, the cooler does not touch the frame.
    void set_control_value_or_throw(ZWOControlType type, long value) const {
        std::lock_guard<std::mutex> lock(mutex_);
        check_control_write_locked(type, value);
        dev_.set_control_value(camera_id_locked(), type, value, false);
    }

    // Gain, Offset and HighSpeedMode (FastReadout, ReadoutMode): sensor settings the running frame would pick up
    // half-way, so an exposure refuses them (#3840), after the range check. Same wait and check as the geometry
    // setters.
    void set_frame_control_or_throw(ZWOControlType type, long value) {
        (void)session_.wait_until_idle();  // an aborted body's SDK stop (#2831); refused below if it outlasts kStopWait
        std::lock_guard<std::mutex> lock(mutex_);
        check_control_write_locked(type, value);
        ensure_frame_settings_mutable_locked();
        dev_.set_control_value(camera_id_locked(), type, value, false);
    }

    // Requires mutex_ held.
    void check_control_write_locked(ZWOControlType type, long value) const {
        const auto& caps = control_caps_or_throw_locked(type);
        if (!caps.is_writable) {
            throw AlpacaException("Control is read-only", AlpacaError::InvalidOperation);
        }
        if (value < caps.min_value || value > caps.max_value) {
            throw AlpacaException("Control value out of range", AlpacaError::InvalidValue);
        }
    }

    // Runs fn(camera_id) while holding mutex_, so a concurrent disconnect
    // cannot close the camera underneath the SDK call (driver-lifecycle.instructions.md shape (a)).
    // Fast register/control calls only — never blocking waits or downloads.
    // Must NOT be called with mutex_ already held (non-recursive mutex).
    template <typename Fn>
    auto with_camera(Fn&& fn) const -> decltype(fn(0)) {
        std::lock_guard<std::mutex> lock(mutex_);
        return fn(camera_id_locked());
    }

    // #2259 canonical order for the geometry setters: the static value check, the connection, the camera's
    // supported values, then the exposing check.
    void set_bin_locked(int bin) {
        util::check_bin(bin);
        ensure_connected();
        (void)session_.wait_until_idle();  // an aborted body's SDK stop (#2831); refused below if it outlasts kStopWait
        std::lock_guard<std::mutex> lock(mutex_);
        const int active_camera_id = camera_id_locked();
        util::check_bin_supported(
            bin, camera_info_valid_ ? std::span<const int>(camera_info_.supported_bins) : std::span<const int>());
        ensure_frame_settings_mutable_locked();
        const int max_width = camera_info_.max_width / bin;
        const int max_height = camera_info_.max_height / bin;
        int width = 0;
        int height = 0;
        if (!adjust_roi_size_locked(max_width, max_height, bin, width, height)) {
            throw AlpacaException("ROI size invalid for binning", AlpacaError::InvalidValue);
        }
        shorten_exposure_register(active_camera_id, control_caps_);
        format_needs_restore_ = true;
        dev_.set_roi_format(active_camera_id, width, height, bin, image_format_.sdk);
        dev_.set_start_pos(active_camera_id, 0, 0);
        format_needs_restore_ = false;
        bin_x_ = bin;
        bin_y_ = bin;
        num_x_ = max_width;
        num_y_ = max_height;
        roi_width_effective_ = width;
        roi_height_effective_ = height;
        roi_crop_x_ = 0;
        roi_crop_y_ = 0;
        start_x_ = 0;
        start_y_ = 0;
    }

    // width/height (or sx/sy) of std::nullopt means "leave that axis unchanged",
    // resolved UNDER mutex_: each public setter passes only its own axis, so a
    // concurrent setter for the other axis can no longer be clobbered by a stale
    // pre-lock get_num_x()/get_num_y() snapshot (lost-update TOCTOU).
    void set_roi_size_locked(std::optional<int> width_opt, std::optional<int> height_opt) {
        if (width_opt) util::check_frame_size(*width_opt);
        if (height_opt) util::check_frame_size(*height_opt);
        ensure_connected();
        (void)session_.wait_until_idle();  // an aborted body's SDK stop (#2831); refused below if it outlasts kStopWait
        std::lock_guard<std::mutex> lock(mutex_);
        const int active_camera_id = camera_id_locked();
        ensure_frame_settings_mutable_locked();
        const int width = width_opt.value_or(num_x_);
        const int height = height_opt.value_or(num_y_);
        util::check_frame_size(width);
        util::check_frame_size(height);
        apply_roi_if_valid_locked(active_camera_id, width, height, start_x_, start_y_, true);
        num_x_ = width;
        num_y_ = height;
    }

    void set_start_pos_locked(std::optional<int> start_x_opt, std::optional<int> start_y_opt) {
        if (start_x_opt) util::check_frame_start(*start_x_opt);
        if (start_y_opt) util::check_frame_start(*start_y_opt);
        ensure_connected();
        (void)session_.wait_until_idle();  // an aborted body's SDK stop (#2831); refused below if it outlasts kStopWait
        std::lock_guard<std::mutex> lock(mutex_);
        const int active_camera_id = camera_id_locked();
        ensure_frame_settings_mutable_locked();
        const int start_x = start_x_opt.value_or(start_x_);
        const int start_y = start_y_opt.value_or(start_y_);
        util::check_frame_start(start_x);
        util::check_frame_start(start_y);
        apply_roi_if_valid_locked(active_camera_id, num_x_, num_y_, start_x, start_y, false);
        start_x_ = start_x;
        start_y_ = start_y;
    }

    void apply_roi_if_valid_locked(int camera_id, int width, int height, int start_x, int start_y, bool size_changed) {
        const auto size = valid_roi_size_locked(width, height, start_x, start_y);
        if (!size) return;
        const auto [effective_width, effective_height] = *size;
        const bool write_size = size_changed || format_needs_restore_ || effective_width != roi_width_effective_ ||
                                effective_height != roi_height_effective_;
        format_needs_restore_ = true;
        if (write_size) {
            shorten_exposure_register(camera_id, control_caps_);
            dev_.set_roi_format(camera_id, effective_width, effective_height, bin_x_, image_format_.sdk);
        }
        apply_start_pos_locked(camera_id, start_x, start_y, effective_width, effective_height);
        roi_width_effective_ = effective_width;
        roi_height_effective_ = effective_height;
        format_needs_restore_ = false;
    }

    static std::size_t image_buffer_size(const ExposureFrame& frame) {
        // validate_frame_format has matched these positive dimensions to the SDK readback.
        const auto width = static_cast<std::size_t>(frame.effective_width);
        const auto height = static_cast<std::size_t>(frame.effective_height);
        const auto bpp = util::frame_format_bytes_per_pixel(frame.format.pixels);
        constexpr auto limit = static_cast<std::size_t>(std::numeric_limits<long>::max());
        if (width > limit / height / bpp) {
            util::throw_invalid_camera_image("ZWO frame size exceeds the SDK buffer limit");
        }
        return width * height * bpp;
    }

    // The ImageArray of one downloaded frame: the SDK buffer is effective_width x effective_height, the window starts
    // crop_x, crop_y into it, and an uncovered edge reads 0.
    static ImageArray frame_image(const std::vector<std::uint8_t>& buffer, const ExposureFrame& frame) {
        const util::FrameLayout layout{frame.format.pixels, static_cast<std::size_t>(frame.effective_width),
                                       frame.effective_width, frame.effective_height};
        const util::FrameWindow window{frame.crop_x, frame.crop_y, frame.width, frame.height};
        return util::build_frame_image(buffer, layout, window, util::FrameEdgeRule::ZeroFill, "ZWO");
    }
};

std::unique_ptr<CameraDriver> create_zwo_camera(int device_number, int camera_id) {
    ZwoCameraBinding binding;
    binding.identity.camera_id = camera_id;
    binding.unique_id = generate_zwo_unique_id();
    return create_zwo_camera_bound(device_number, binding);
}

std::unique_ptr<CameraDriver> create_zwo_camera(int device_number, int camera_id, ZWOSDK& sdk, util::TaskClock& clock) {
    ZwoCameraBinding binding;
    binding.identity.camera_id = camera_id;
    binding.unique_id = generate_zwo_unique_id();
    return create_zwo_camera_bound(device_number, binding, sdk, clock);
}

ZwoCameraSeams& seams_for_testing(CameraDriver& driver) { return dynamic_cast<ZWOCameraDriver&>(driver).seams(); }

std::unique_ptr<CameraDriver> create_zwo_camera_by_index(int device_number, int camera_index) {
    ZwoCameraBinding binding;
    binding.identity.camera_index = camera_index;
    binding.unique_id = generate_zwo_unique_id();
    return create_zwo_camera_bound(device_number, binding);
}

std::unique_ptr<CameraDriver> create_zwo_camera_bound(int device_number, const ZwoCameraBinding& binding) {
    return create_zwo_camera_bound(device_number, binding, ZWOSDKWrapper::instance());
}

std::vector<ZwoEnumeratedCamera> enumerate_zwo_cameras(const std::string& only_model_name) {
    return ZWOSDKWrapper::instance().enumerate_identified_cameras(trim_zwo_name(only_model_name));
}

std::unique_ptr<CameraDriver> create_zwo_camera_by_index(int device_number, int camera_index, ZWOSDK& sdk,
                                                         util::TaskClock& clock) {
    ZwoCameraBinding binding;
    binding.identity.camera_index = camera_index;
    binding.unique_id = generate_zwo_unique_id();
    return create_zwo_camera_bound(device_number, binding, sdk, clock);
}

std::unique_ptr<CameraDriver> create_zwo_camera_bound(int device_number, const ZwoCameraBinding& binding, ZWOSDK& sdk,
                                                      util::TaskClock& clock) {
    return std::make_unique<ZWOCameraDriver>(device_number, binding, sdk, clock);
}

}  // namespace alpacacore::vendor::zwo
