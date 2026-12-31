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
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/playerone/playerone_camera_driver.h>
#include <alpacacore/vendor/playerone/playerone_sdk_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "playerone_camera_binding.h"

namespace alpacacore::vendor::playerone {

namespace {

std::pair<int, int> bayer_offsets(PlayerOneBayerPattern pattern) {
    switch (pattern) {
        case PlayerOneBayerPattern::RG:
            return {0, 0};
        case PlayerOneBayerPattern::BG:
            return {1, 1};
        case PlayerOneBayerPattern::GR:
            return {1, 0};
        case PlayerOneBayerPattern::GB:
            return {0, 1};
        default:
            return {0, 0};
    }
}

SensorType bayer_to_sensor_type(PlayerOneBayerPattern pattern) {
    // AlpacaCore's SensorType enum only names RGGB — CMYG/LRGB don't apply to
    // Player One sensors, and there's no dedicated BGGR/GRBG/GBRG value. Report
    // the mono/color split accurately and fall back to RGGB for any color
    // pattern; the Bayer-offset properties carry the actual layout for clients
    // that need to debayer.
    if (pattern == PlayerOneBayerPattern::None) return SensorType::Monochrome;
    return SensorType::RGGB;
}

// The buffer layout of a Player One pixel format; Player One RGB24 is B,G,R per pixel, and Alpaca planes are R,G,B.
util::FrameFormat frame_format(PlayerOneImageFormat format) {
    switch (format) {
        case PlayerOneImageFormat::Raw16:
            return util::FrameFormat::Mono16;
        case PlayerOneImageFormat::Raw8:
        case PlayerOneImageFormat::Mono8:
            return util::FrameFormat::Mono8;
        case PlayerOneImageFormat::Rgb24:
            return util::FrameFormat::Bgr24;
        case PlayerOneImageFormat::Unknown:
            break;
    }
    alpacacore::util::throw_invalid_camera_image("unsupported Player One pixel format");
}

bool format_is_supported(const std::vector<PlayerOneImageFormat>& supported, PlayerOneImageFormat candidate) {
    return std::find(supported.begin(), supported.end(), candidate) != supported.end();
}

std::string to_lower_copy(std::string_view s) {
    std::string out(s);
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

// Action parameters arrive as the raw HTTP form value; accept an optionally
// whitespace-padded integer and nothing else.
int parse_power_percent(std::string_view parameters, const char* action_name) {
    std::string trimmed(parameters);
    const auto first = trimmed.find_first_not_of(" \t\r\n");
    const auto last = trimmed.find_last_not_of(" \t\r\n");
    if (first == std::string::npos) {
        throw AlpacaException(std::string(action_name) + " requires an integer percent parameter",
                              AlpacaError::InvalidValue);
    }
    trimmed = trimmed.substr(first, last - first + 1);
    int value = 0;
    const auto* begin = trimmed.data();
    const auto* end = trimmed.data() + trimmed.size();
    auto [ptr, ec] = std::from_chars(begin, end, value);
    if (ec != std::errc{} || ptr != end) {
        throw AlpacaException(std::string(action_name) + " parameter must be an integer percent: '" + trimmed + "'",
                              AlpacaError::InvalidValue);
    }
    return value;
}

PlayerOneImageFormat choose_default_format(const PlayerOneCameraInfo& info) {
    // Prefer RAW16 for anything >8-bit so we keep the sensor's full dynamic
    // range; fall back to RAW8 on 8-bit-only sensors.
    if (info.bit_depth > 8 && format_is_supported(info.supported_formats, PlayerOneImageFormat::Raw16)) {
        return PlayerOneImageFormat::Raw16;
    }
    if (format_is_supported(info.supported_formats, PlayerOneImageFormat::Raw8)) {
        return PlayerOneImageFormat::Raw8;
    }
    // Last resort — take whatever the camera claims first.
    if (!info.supported_formats.empty()) return info.supported_formats.front();
    return PlayerOneImageFormat::Raw16;
}

// The frame-request texts (#2261) in Player One's words.
constexpr util::CameraRequestTexts kRequestTexts = [] {
    util::CameraRequestTexts texts;
    texts.duration_invalid = "Exposure duration must be non-negative";
    texts.duration_overflow = "Exposure duration must be non-negative";
    texts.frame_start_off_sensor = "ROI extends beyond sensor bounds";
    return texts;
}();
static_assert(util::all_texts_set(kRequestTexts), "every frame-request text is set");

}  // namespace

class PlayerOneCameraDriver : public CameraDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    PlayerOneCameraDriver(int device_number, CameraBinding binding, PlayerOneSDK& sdk,
                          std::chrono::steady_clock::duration completion_grace, util::TaskClock& clock)
        : AsyncConnectable("PlayerOne"),
          device_number_(device_number),
          binding_(std::move(binding)),
          sdk_(sdk),
          completion_grace_(completion_grace),
          clock_(clock),
          pulse_slot_("PlayerOne pulse guide", pulse_generation_, clock_),
          session_("PlayerOne", clock_, completion_grace_) {
        seams_.pulse_spawn.bind(pulse_slot_);
        preload_camera_info();
    }

    ~PlayerOneCameraDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        // The SDK stop first, then the join: the body must be gone before the camera closes.
        const std::string stop_error = stop_sdk_exposure();
        if (!stop_error.empty()) {
            ALPACA_LOG_WARN("PlayerOne", "Error stopping the exposure during destruction: " + stop_error);
        }
        session_.disconnect_and_join();
        if (link_.is_open() || !link_.reason().empty()) {
            try {
                apply_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("PlayerOne", "Error during destruction: " + std::string(e.what()));
                force_release_camera();
            }
        }
        // Disconnected, no pulse body runs (the disconnect joined it) and none is kept failing (the disconnect cleared
        // it); pulse_slot_ joins anything else as it is destroyed.
    }

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        // Decision 0016 rule 1: no SDK call here. cached_name_ is set at construction and at connect, and
        // survives a disconnect.
        std::lock_guard<std::mutex> lock(mutex_);
        if (!cached_name_.empty()) {
            return util::branded_name("Player One", cached_name_);
        }
        return "Player One Camera";
    }

    DeviceType get_device_type() const override { return DeviceType::Camera; }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (camera_info_valid_ && !camera_info_.serial_number.empty()) {
            return "PLAYERONE_SN_" + camera_info_.serial_number;
        }
        return "PLAYERONE_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return "Player One Camera Driver"; }
    std::string get_driver_info() const override { return "AlpacaCore Player One Camera Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Vendor SDK (library) version, surfaced in the web UI only (never in DriverInfo).
    std::optional<std::string> get_device_sdk_version() const override {
        auto version = sdk_.get_sdk_version();
        if (version.empty()) {
            return std::nullopt;
        }
        return version;
    }

    int get_interface_version() const override { return 4; }  // ICameraV4 (Platform 7)

    // Lock-free: one atomic load of the link word (check_docs_drift.py classifies get_connected() by its body).
    bool get_connected() const override { return util::LinkEpoch::is_open(link_.load()); }

    // Decision 0009 rule 5: the loss reason, kept until the next Connect or Disconnect.
    std::string get_link_fault() const override { return link_.reason(); }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_.consume_lost_at();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override { apply_connected(connected); }

    // The body of set_connected(), non-virtual so the destructor can run it without a virtual call.
    void apply_connected(bool connected) {
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        std::unique_lock<std::mutex> pulse_lifecycle_lock(pulse_guide_lifecycle_mutex_, std::defer_lock);
        std::string exposure_stop_error;
        if (!connected) {
            // Stop the SDK exposure, then join the body BEFORE taking mutex_ and closing the camera, so the
            // disconnect never tears down the SDK session under a live exposure body (the sync path and the
            // async connection task both come here). The join is outside mutex_: the body takes mutex_ to
            // publish. disconnect_and_join() closes the session first, so a StartExposure that passed its
            // connection check before this disconnect raises NotConnected and runs no body. A failed stop
            // leaves the exposure running: fail() keeps the error for ImageReady, nothing is joined and the
            // camera stays connected.
            // A body failure the SDK stop causes is dropped, not kept (#1745): stop_sdk_exposure() marks it.
            seams_.before_disconnect_stop();
            exposure_stop_error = stop_sdk_exposure();
            seams_.after_disconnect_stop();
            if (!exposure_stop_error.empty()) {
                session_.fail(exposure_stop_error);
            } else {
                // The SDK stop discarded the frame, so a live body would poll to its deadline. Cancel and join
                // it now (a no-op when nothing runs: a Ready frame and a kept failure stay) so a pulse stop
                // that throws below leaves the camera idle, not Exposing.
                session_.abort();
            }
            // The pulse stop comes before the join: it can throw and leave the camera connected, and the
            // join clears the Ready frame, the kept failure and LastExposure*.
            pulse_lifecycle_lock.lock();
            stop_pulse_guide_thread_locked();
            // A disconnect that leaves the camera connected (a failed SDK or pulse stop) returns or throws before
            // this close, so a StartExposure never meets a closed session on a connected camera: past it, every
            // path below publishes connected_ false (a connect in flight records the disconnect only while
            // connected_ is already false).
            if (exposure_stop_error.empty()) {
                session_.disconnect_and_join();
            }
        }
        std::unique_lock<std::mutex> lock(mutex_);
        // Read under mutex_: a call that holds it can be the one that finds the loss (issue #3922). The link cannot
        // open again while this holds transition_mutex_, so the answer stands after mutex_ is released for the joins.
        if (connected && !link_.is_open() && !link_.reason().empty()) {
            // A relink after a loss: the failed body is joined before the open it may still use is closed, and so is
            // the lost session's pulse timer, whose turn-off on the old id must never reach the new session (#3639).
            lock.unlock();
            session_.disconnect_and_join();
            pulse_lifecycle_lock.lock();
            pulse_slot_.cancel_all_and_join();
            // Not held across the handshake below: a PulseGuide that passed its connection check before the loss
            // waits only for the join.
            pulse_lifecycle_lock.unlock();
            lock.lock();
        }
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
        if (!connected && !exposure_stop_error.empty()) {
            throw AlpacaException(exposure_stop_error, AlpacaError::DriverException);
        }
        // A Disconnect of a lost link (Connected already reads false) still tears down: it drops the kept loss reason
        // (decision 0009 rule 5) and closes an open the loss left behind.
        if (connected == link_.is_open() && (connected || link_.reason().empty())) {
            // Idempotent (ASCOM): a redundant Connect/Disconnect is a no-op and must
            // NOT reset exposure state. The Platform-7 `connect` endpoint calls
            // connect() unconditionally, so wiping here would abort an in-flight
            // exposure or discard a just-completed image. Matches the QHY driver.
            return;
        }

        auto& sdk = sdk_;

        if (connected) {
            // Decision 0016 rule 4: the handshake runs under transition_mutex_ with mutex_
            // released, so Name and the other identity getters answer while the SDK opens.
            // Everything it learns lands in locals and is published under mutex_ at the end.
            // A new epoch first, the loss reason cleared with it: a call that captured the lost link cannot drop this
            // one. The relink consumes the loss stamp (decision 0009 rule 3) and closes an open the loss left.
            (void)link_.begin_connect();
            release_open_locked();
            connect_in_flight_.store(true);
            const std::optional<bool> session_cooler_on = session_cooler_on_;
            const std::optional<int> session_target_c = session_target_c_;
            lock.unlock();
            struct ClearInFlight {
                std::atomic<bool>& flag;
                ~ClearInFlight() { flag.store(false); }
            } clear_in_flight{connect_in_flight_};

            PlayerOneCameraInfo info = binding_.select(sdk.enumerate_cameras());
            const auto serial = info.serial_number;
            // A failed open releases a provisional claim when this scope ends.
            auto claim = binding_.reserve(device_number_, serial);
            const int camera_id = info.camera_id;

            ALPACA_LOG_INFO("PlayerOne", "SDK version: " + sdk.get_sdk_version());
            ALPACA_LOG_INFO("PlayerOne", "Opening camera index " + std::to_string(info.index) +
                                             " (id=" + std::to_string(camera_id) + "): " + info.name);

            // The thermal switch can still hold an open from before a pull and a replug (issue #3922).
            sdk.close_stale_open(camera_id);
            sdk.open_camera(camera_id);

            // Guard the whole post-open init: one close here balances the ref-counted open on every failure.
            try {
                // Check before init: it can reset cooler and temperature settings.
                const auto refresh_identity = [&] {
                    try {
                        auto fresh = sdk.get_camera_properties_by_id(camera_id);
                        // Keep our enumeration index but take the fresh identity fields.
                        int idx = info.index;
                        info = fresh;
                        info.index = idx;
                    } catch (const std::exception& e) {
                        if (!serial.empty()) {
                            throw AlpacaException("Cannot verify Player One camera " + serial + " after open",
                                                  AlpacaError::NotConnected);
                        }
                        ALPACA_LOG_DEBUG("PlayerOne", "get_camera_properties_by_id failed: " + std::string(e.what()));
                    }

                    if (info.serial_number != serial) {
                        throw AlpacaException("Player One camera identity changed during connect",
                                              AlpacaError::NotConnected);
                    }
                };
                refresh_identity();
                try {
                    sdk.init_camera(camera_id);
                } catch (const std::exception& e) {
                    throw AlpacaException(std::string("POAInitCamera failed: ") + e.what(),
                                          AlpacaError::DriverException);
                }

                // Probe capabilities from POAGetConfigAttributes — this gives us
                // ranges and writability for every POAConfig this camera exposes.
                PlayerOneConfigCaps caps;
                try {
                    caps = sdk.probe_config_caps(camera_id);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("PlayerOne", "probe_config_caps failed: " + std::string(e.what()));
                }

                // Initialization fills in localPath and other properties. Check the serial again.
                refresh_identity();

                // Select default image format (prefer RAW16 on ≥10-bit sensors).
                const PlayerOneImageFormat format = choose_default_format(info);
                try {
                    sdk.set_image_format(camera_id, format);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("PlayerOne", "set_image_format failed: " + std::string(e.what()));
                }
                bool format_verified = false;
                try {
                    static_cast<void>(frame_format(format));
                    format_verified = sdk.get_image_format(camera_id) == format;
                } catch (const std::exception& e) {
                    ALPACA_LOG_DEBUG("PlayerOne", "image format readback failed: " + std::string(e.what()));
                }
                if (!format_verified) {
                    throw AlpacaException("Unable to configure a supported Player One image format",
                                          AlpacaError::DriverException);
                }

                // Default ROI = full sensor at bin 1. POASetImageBin resets the
                // size/start, so do it first then push the full frame.
                try {
                    sdk.set_image_bin(camera_id, 1);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("PlayerOne", "set_image_bin(1) failed: " + std::string(e.what()));
                }
                try {
                    sdk.set_image_start_pos(camera_id, 0, 0);
                    sdk.set_image_size(camera_id, info.max_width, info.max_height);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("PlayerOne", "initial ROI setup failed: " + std::string(e.what()));
                }

                // Re-query so our cache matches what the SDK actually accepted
                // (width%4==0 / height%2==0 alignment may have trimmed values).
                int w = info.max_width;
                int h = info.max_height;
                int sx = 0;
                int sy = 0;
                int bin = 1;
                try {
                    sdk.get_image_size(camera_id, w, h);
                } catch (const std::exception& e) {
                    ALPACA_LOG_DEBUG("PlayerOne", "initial image-size readback failed: " + std::string(e.what()));
                } catch (...) {
                    ALPACA_LOG_WARN("PlayerOne", "initial image-size readback threw a non-standard exception");
                }
                try {
                    sdk.get_image_start_pos(camera_id, sx, sy);
                } catch (const std::exception& e) {
                    ALPACA_LOG_DEBUG("PlayerOne", "initial start-position readback failed: " + std::string(e.what()));
                } catch (...) {
                    ALPACA_LOG_WARN("PlayerOne", "initial start-position readback threw a non-standard exception");
                }
                try {
                    bin = sdk.get_image_bin(camera_id);
                } catch (const std::exception& e) {
                    ALPACA_LOG_DEBUG("PlayerOne", "initial bin readback failed: " + std::string(e.what()));
                } catch (...) {
                    ALPACA_LOG_WARN("PlayerOne", "initial bin readback threw a non-standard exception");
                }

                const bool supported_bin = bin > 0 && std::find(info.supported_bins.begin(), info.supported_bins.end(),
                                                                bin) != info.supported_bins.end();
                const int binned_width = supported_bin ? info.max_width / bin : 0;
                const int binned_height = supported_bin ? info.max_height / bin : 0;
                if (!supported_bin || info.max_width <= 0 || info.max_height <= 0 || w <= 0 || h <= 0 || sx < 0 ||
                    sy < 0 || w > binned_width || h > binned_height || sx > binned_width - w ||
                    sy > binned_height - h) {
                    throw AlpacaException("Player One SDK returned invalid sensor or ROI geometry",
                                          AlpacaError::DriverException);
                }

                restore_session_cooler(camera_id, info, caps, session_cooler_on, session_target_c);

                lock.lock();
                open_id_ = camera_id;
                camera_info_ = info;
                camera_info_valid_ = true;
                if (!info.name.empty()) cached_name_ = info.name;
                caps_ = caps;
                active_format_ = format;
                bin_ = bin;
                num_x_ = w;
                num_y_ = h;
                start_x_ = sx;
                start_y_ = sy;
                roi_dirty_ = false;
                format_dirty_ = false;
            } catch (...) {
                try {
                    sdk.close_camera(camera_id);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("PlayerOne", "close_camera after connect failure: " + std::string(e.what()));
                } catch (...) {
                    ALPACA_LOG_WARN("PlayerOne", "close_camera after connect failure threw a non-standard exception");
                }
                throw;
            }

            reset_exposure_state_locked();
            session_.open();
            link_.publish_open();
            lock.unlock();
            binding_.remember(std::move(claim), info);
            return;
        }

        // Disconnecting. Clear driver state and publish disconnected BEFORE
        // the SDK close so a racing operational call fails fast at its
        // connection check instead of hitting a just-closed camera, and a
        // throwing close can't trap the driver half-connected — same order as
        // the switch/EFW siblings, per the driver-lifecycle.instructions.md disconnect rule (#116).
        // The exposure body is already joined (disconnect_and_join() above).
        camera_info_ = {};
        camera_info_valid_ = false;
        caps_ = {};
        reset_exposure_state_locked();
        link_.begin_disconnect();  // the loss stamp stays for the next Connect (decision 0009 Alternative E)
        release_open_locked();
    }

    std::vector<std::string> get_supported_actions() const override {
        // Static driver capability list per the ASCOM spec; whether the
        // connected model actually has a heater/fan is reported at call time.
        return {"GetHeaterPower", "SetHeaterPower", "GetFanPower", "SetFanPower"};
    }
    std::string action(std::string_view action_name, std::string_view parameters) override {
        const std::string name = to_lower_copy(action_name);
        if (name == "getheaterpower") {
            ensure_connected();
            ensure_heater_supported();
            return std::to_string(with_camera([this](int id) { return sdk_.get_heater_power_percent(id); }));
        }
        if (name == "setheaterpower") {
            ensure_connected();
            ensure_heater_supported();
            int percent = parse_power_percent(parameters, "SetHeaterPower");
            validate_heater_range(percent);
            with_camera([&](int id) { sdk_.set_heater_power_percent(id, percent); });
            return "";
        }
        if (name == "getfanpower") {
            ensure_connected();
            ensure_fan_supported();
            return std::to_string(with_camera([this](int id) { return sdk_.get_fan_power_percent(id); }));
        }
        if (name == "setfanpower") {
            ensure_connected();
            ensure_fan_supported();
            int percent = parse_power_percent(parameters, "SetFanPower");
            validate_fan_range(percent);
            with_camera([&](int id) { sdk_.set_fan_power_percent(id, percent); });
            return "";
        }
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }
    bool can_action(std::string_view action_name) const override {
        const std::string name = to_lower_copy(action_name);
        return name == "getheaterpower" || name == "setheaterpower" || name == "getfanpower" || name == "setfanpower";
    }

    int get_bayer_offset_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!camera_info_valid_ || !camera_info_.is_color) {
            throw AlpacaException("Bayer offsets not supported", AlpacaError::PropertyNotImplemented);
        }
        return bayer_offsets(camera_info_.bayer).first;
    }
    int get_bayer_offset_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!camera_info_valid_ || !camera_info_.is_color) {
            throw AlpacaException("Bayer offsets not supported", AlpacaError::PropertyNotImplemented);
        }
        return bayer_offsets(camera_info_.bayer).second;
    }

    int get_bin_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return bin_;
    }
    void set_bin_x(int bin_x) override { set_bin_common(bin_x); }
    int get_bin_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return bin_;
    }
    void set_bin_y(int bin_y) override { set_bin_common(bin_y); }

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

    bool get_can_abort_exposure() const override { return true; }
    bool get_can_asymmetric_bin() const override { return false; }
    bool get_can_fast_readout() const override { return false; }
    bool get_can_get_cooler_power() const override { return cooler_available_copy(); }
    bool get_can_pulse_guide() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_info_valid_ && camera_info_.has_st4_port;
    }
    bool get_can_set_ccd_temperature() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_info_valid_ && camera_info_.has_cooler && caps_.has_target_temp;
    }
    bool get_can_stop_exposure() const override {
        // StopExposure would have to hand back the frame acquired so far, but
        // POAStopExposure discards it: on a Ceres 462M (SDK 3.10.0) the camera
        // is back in STATE_OPENED 60 ms after the stop, POAImageReady never
        // turns true and POAGetImageData fails (issue #1023). AbortExposure is
        // the supported way to end an exposure early.
        return false;
    }

    double get_ccd_temperature() const override {
        ensure_connected();
        return with_camera([this](int id) {
            const double celsius = sdk_.get_temperature_c(id);
            // A pulled camera answers -300 with POA_OK (rig, #2717): loss evidence, never a reading (issue #3254).
            if (celsius < kAbsoluteZeroC) {
                throw AlpacaException(
                    "Player One camera gone: the SDK reported a CCD temperature of " + std::to_string(celsius) + " C",
                    AlpacaError::NotConnected);
            }
            return celsius;
        });
    }

    bool get_cooler_on() const override {
        ensure_connected();
        if (!cooler_available_copy()) {
            throw AlpacaException("This Player One camera has no cooler", AlpacaError::PropertyNotImplemented);
        }
        return with_camera([this](int id) { return sdk_.get_cooler_on(id); });
    }
    void set_cooler_on(bool cooler_on) override {
        ensure_connected();
        if (!cooler_available_copy()) {
            throw AlpacaException("This Player One camera has no cooler", AlpacaError::PropertyNotImplemented);
        }
        // Recorded under the same mutex_ hold as the write (with_camera takes it), so the remembered value is the
        // one the camera last received; re-applied after a reconnect (issue #1998).
        with_camera([&](int id) {
            sdk_.set_cooler_on(id, cooler_on);
            session_cooler_on_ = cooler_on;
        });
    }
    double get_cooler_power() const override {
        ensure_connected();
        if (!cooler_available_copy()) {
            throw AlpacaException("This Player One camera has no cooler", AlpacaError::PropertyNotImplemented);
        }
        // An SDK failure propagates like get_cooler_on() does; it is never reported as 0 % power.
        int pct = with_camera([this](int id) { return sdk_.get_cooler_power_percent(id); });
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        return static_cast<double>(pct);
    }

    double get_electrons_per_adu() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        // POA_EGAIN is the per-gain e-/ADU; without it, or when the read fails, there is no honest value
        // (issue #1277), never a 1.0 stand-in.
        if (!caps_.has_egain) {
            throw AlpacaException("ElectronsPerADU is not available for this Player One camera",
                                  AlpacaError::PropertyNotImplemented);
        }
        try {
            return on_camera_locked([this](int id) { return sdk_.get_egain(id); });
        } catch (const std::exception& e) {
            if (util::is_link_loss(e)) {
                throw;  // the camera is gone (#3639), not an EGAIN the model lacks
            }
            throw AlpacaException("ElectronsPerADU could not be read from this Player One camera",
                                  AlpacaError::PropertyNotImplemented);
        }
    }

    double get_exposure_max() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_exposure) {
            throw AlpacaException("Exposure not supported", AlpacaError::NotImplemented);
        }
        return static_cast<double>(caps_.exposure_max_us) / 1'000'000.0;
    }
    double get_exposure_min() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_exposure) {
            throw AlpacaException("Exposure not supported", AlpacaError::NotImplemented);
        }
        return static_cast<double>(caps_.exposure_min_us) / 1'000'000.0;
    }
    double get_exposure_resolution() const override {
        ensure_connected();
        return 0.000001;
    }

    bool get_fast_readout() const override {
        ensure_connected();
        throw AlpacaException("Fast readout not supported", AlpacaError::NotImplemented);
    }
    void set_fast_readout(bool) override {
        ensure_connected();
        throw AlpacaException("Fast readout not supported", AlpacaError::NotImplemented);
    }

    double get_full_well_capacity() const override {
        ensure_connected();
        // The Player One SDK has no full-well figure; the ADU saturation is not electrons (issue #1277).
        throw AlpacaException("FullWellCapacity is not available for Player One cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    int get_gain() const override {
        ensure_connected();
        return static_cast<int>(with_camera([this](int id) {
            return sdk_.get_config_int(id, /*config_id=*/1);  // POA_GAIN
        }));
    }
    void set_gain(int gain) override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_gain) {
            throw AlpacaException("Gain not supported", AlpacaError::PropertyNotImplemented);
        }
        if (!caps_.gain_writable) {
            throw AlpacaException("Gain is read-only", AlpacaError::NotImplemented);
        }
        if (gain < caps_.gain_min || gain > caps_.gain_max) {
            throw AlpacaException("Gain out of range", AlpacaError::InvalidValue);
        }
        ensure_not_exposing_locked();  // M15 — sensor register, rejected mid-exposure
        on_camera_locked([&](int id) { sdk_.set_config_int(id, /*config_id=*/1, static_cast<long>(gain), false); });
    }
    int get_gain_max() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_gain) {
            throw AlpacaException("Gain not supported", AlpacaError::PropertyNotImplemented);
        }
        return static_cast<int>(caps_.gain_max);
    }
    int get_gain_min() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_gain) {
            throw AlpacaException("Gain not supported", AlpacaError::PropertyNotImplemented);
        }
        return static_cast<int>(caps_.gain_min);
    }
    std::vector<std::string> get_gains() const override {
        ensure_connected();
        throw AlpacaException("Gain descriptions not supported", AlpacaError::PropertyNotImplemented);
    }

    bool get_has_shutter() const override {
        ensure_connected();
        return false;
    }
    double get_heat_sink_temperature() const override {
        ensure_connected();
        throw AlpacaException("Heat sink temperature not supported", AlpacaError::NotImplemented);
    }

    ImageArray get_image_array() const override {
        ensure_connected();
        std::shared_ptr<const ImageArray> image;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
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
        ensure_connected_locked();
        return session_.image_ready();
    }

    bool get_is_pulse_guiding() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!camera_info_valid_ || !camera_info_.has_st4_port) {
            throw AlpacaException("Pulse guide not supported", AlpacaError::PropertyNotImplemented);
        }
        if (!pulse_guide_failure_.empty()) {
            throw AlpacaException(pulse_guide_failure_, AlpacaError::DriverException);
        }
        return pulse_guiding_.load();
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
        if (!camera_info_valid_ || camera_info_.bit_depth <= 0) return 0;
        return static_cast<int>((1ULL << camera_info_.bit_depth) - 1ULL);
    }

    int get_max_bin_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        // Never empty while connected: the connect refuses a camera whose bin is not in the list.
        return *std::max_element(camera_info_.supported_bins.begin(), camera_info_.supported_bins.end());
    }
    int get_max_bin_y() const override { return get_max_bin_x(); }

    int get_num_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return num_x_;
    }
    void set_num_x(int num_x) override { set_roi_size_common(num_x, std::nullopt); }
    int get_num_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return num_y_;
    }
    void set_num_y(int num_y) override { set_roi_size_common(std::nullopt, num_y); }

    int get_offset() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_offset) {
            throw AlpacaException("Offset not supported", AlpacaError::PropertyNotImplemented);
        }
        return static_cast<int>(on_camera_locked([this](int id) { return sdk_.get_config_int(id, /*config_id=*/7); }));
    }
    void set_offset(int offset) override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_offset) {
            throw AlpacaException("Offset not supported", AlpacaError::PropertyNotImplemented);
        }
        if (!caps_.offset_writable) {
            throw AlpacaException("Offset is read-only", AlpacaError::NotImplemented);
        }
        if (offset < caps_.offset_min || offset > caps_.offset_max) {
            throw AlpacaException("Offset out of range", AlpacaError::InvalidValue);
        }
        ensure_not_exposing_locked();  // M15 — sensor register, rejected mid-exposure
        on_camera_locked([&](int id) { sdk_.set_config_int(id, /*config_id=*/7, static_cast<long>(offset), false); });
    }
    int get_offset_max() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_offset) {
            throw AlpacaException("Offset not supported", AlpacaError::PropertyNotImplemented);
        }
        return static_cast<int>(caps_.offset_max);
    }
    int get_offset_min() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_offset) {
            throw AlpacaException("Offset not supported", AlpacaError::PropertyNotImplemented);
        }
        return static_cast<int>(caps_.offset_min);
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
        ensure_connected_locked();
        return camera_info_valid_ ? camera_info_.pixel_size_um : 0.0;
    }
    double get_pixel_size_y() const override {
        // Player One reports a single square pixel size, so X == Y.
        return get_pixel_size_x();
    }

    int get_readout_mode() const override {
        ensure_connected();
        return 0;
    }
    void set_readout_mode(int mode) override {
        // ReadoutModes is {"Normal"}: any other index is out of range, InvalidValue even while disconnected.
        if (mode != 0) {
            throw AlpacaException("Invalid readout mode", AlpacaError::InvalidValue);
        }
        ensure_connected();
    }
    std::vector<std::string> get_readout_modes() const override {
        ensure_connected();
        return {"Normal"};
    }

    std::string get_sensor_name() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (camera_info_valid_ && !camera_info_.sensor_model.empty()) {
            return camera_info_.sensor_model;
        }
        return std::string();  // unknown: "" (ICameraV4 SensorName)
    }
    SensorType get_sensor_type() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!camera_info_valid_ || !camera_info_.is_color) return SensorType::Monochrome;
        return bayer_to_sensor_type(camera_info_.bayer);
    }

    double get_set_ccd_temperature() const override {
        ensure_connected();
        if (!get_can_set_ccd_temperature()) {
            throw AlpacaException("Set CCD temperature not supported", AlpacaError::NotImplemented);
        }
        return static_cast<double>(with_camera([this](int id) { return sdk_.get_target_temp_c(id); }));
    }
    void set_set_ccd_temperature(double temperature) override {
        util::check_ccd_setpoint(temperature);
        ensure_connected();
        if (!get_can_set_ccd_temperature()) {
            throw AlpacaException("Set CCD temperature not supported", AlpacaError::NotImplemented);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
            if (temperature < static_cast<double>(caps_.target_temp_min) ||
                temperature > static_cast<double>(caps_.target_temp_max) ||
                temperature < static_cast<double>(std::numeric_limits<int>::min()) ||
                temperature > static_cast<double>(std::numeric_limits<int>::max())) {
                throw AlpacaException("Target temperature out of range", AlpacaError::InvalidValue);
            }
        }
        const int target_c = static_cast<int>(std::lround(temperature));
        // Recorded under the write's mutex_ hold, as in set_cooler_on(); re-applied after a reconnect (issue #1998).
        with_camera([&](int id) {
            sdk_.set_target_temp_c(id, target_c);
            session_target_c_ = target_c;
        });
    }

    int get_start_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return start_x_;
    }
    void set_start_x(int start_x) override { set_start_pos_common(start_x, std::nullopt); }
    int get_start_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        return start_y_;
    }
    void set_start_y(int start_y) override { set_start_pos_common(std::nullopt, start_y); }

    double get_sub_exposure_duration() const override {
        ensure_connected();
        throw AlpacaException("Sub-exposure duration not supported", AlpacaError::NotImplemented);
    }
    void set_sub_exposure_duration(double) override {
        ensure_connected();
        throw AlpacaException("Sub-exposure duration not supported", AlpacaError::NotImplemented);
    }

    void abort_exposure() override {
        ensure_connected();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected_locked();
            // A StartExposure between its settings snapshot and Exposing: the session records the abort and that
            // start stops the exposure once it runs (decision 0020 rule 9). Recorded before the state is read: a
            // start that publishes Exposing in between makes record_abort() false and the read below sees that
            // exposure, where a read first saw Idle and the abort was dropped.
            if (session_.record_abort()) {
                return;
            }
            const CameraState state = session_.camera_state();
            if (state != CameraState::Exposing && state != CameraState::Download) {
                return;  // nothing runs
            }
            // A NotConnected from these calls is a lost link (on_camera_locked, #3639): the loss fails the exposure.
            const auto ready = [this] { return on_camera_locked([this](int id) { return sdk_.image_ready(id); }); };
            if (state == CameraState::Download || (sdk_exposure_started_ && ready())) {
                throw AlpacaException("AbortExposure is not possible while the image is being downloaded",
                                      AlpacaError::InvalidOperation);
            }
            if (sdk_exposure_started_) {
                session_.set_stopping(true);  // a download the stop breaks is not a failure (#1745)
                try {
                    on_camera_locked([this](int id) { sdk_.stop_exposure(id); });
                } catch (const std::exception& e) {
                    session_.set_stopping(false);  // the exposure runs on, or the loss failed it
                    // A stop that found the camera gone needs no readiness read: it would only fail the same way.
                    if (!util::is_link_loss(e) && ready()) {
                        throw AlpacaException("AbortExposure is no longer possible because image readout has begun",
                                              AlpacaError::InvalidOperation);
                    }
                    throw;
                } catch (...) {
                    session_.set_stopping(false);
                    if (ready()) {
                        throw AlpacaException("AbortExposure is no longer possible because image readout has begun",
                                              AlpacaError::InvalidOperation);
                    }
                    throw;
                }
                sdk_exposure_started_ = false;
            }
        }
        // Cancels and joins the body; bounded by one readiness poll step or one get_image_data timeout.
        session_.abort();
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
        seams_.pulse_gap();
        if (!get_can_pulse_guide()) {
            throw AlpacaException("Pulse guide not supported", AlpacaError::NotImplemented);
        }
        PlayerOneGuideDirection dir = PlayerOneGuideDirection::North;
        switch (direction) {
            case 0:
                dir = PlayerOneGuideDirection::North;
                break;
            case 1:
                dir = PlayerOneGuideDirection::South;
                break;
            case 2:
                dir = PlayerOneGuideDirection::East;
                break;
            case 3:
                dir = PlayerOneGuideDirection::West;
                break;
        }

        // Serialize timer replacement with disconnect/destruction. The timer
        // body is joined by the slot, so the injected SDK remains alive through pulse-off.
        std::unique_lock<std::mutex> pulse_lifecycle_lock(pulse_guide_lifecycle_mutex_);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (pulse_guiding_.load()) {
                throw AlpacaException("A pulse guide is already in progress", AlpacaError::InvalidOperation);
            }
        }
        util::LostLinkLatch::Word pulse_word{};  // the session this pulse belongs to (#3639)
        const int pulse_camera_id = [&] {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!camera_info_valid_ || camera_info_.camera_id < 0) {
                throw AlpacaException("Camera ID not available", AlpacaError::NotConnected);
            }
            const int id = camera_info_.camera_id;
            pulse_word = link_.load();
            if (!util::LostLinkLatch::is_open(pulse_word)) {
                link_.throw_not_connected("Camera not connected");  // lost since the check above (#3639)
            }
            pulse_link_ = pulse_word;  // the running pulse's session, for the Disconnect's retried turn-off
            on_camera_locked([&](int camera_id) { sdk_.pulse_guide_on(camera_id, dir); });
            pulse_guide_failure_.clear();
            active_pulse_direction_ = dir;
            pulse_guiding_.store(true);
            return id;
        }();
        auto pulse_task = [this, pulse_camera_id, pulse_word, dir, duration](util::OperationContext& ctx) {
            // A cancel (disconnect, destruction) ends the wait early and the pulse still turns off.
            static_cast<void>(ctx.wait_for(std::chrono::milliseconds(duration)));
            try {
                sdk_.pulse_guide_off(pulse_camera_id, dir);
                std::lock_guard<std::mutex> state_lock(mutex_);
                pulse_guiding_.store(false);
                pulse_guide_failure_.clear();
                active_pulse_direction_.reset();
            } catch (const std::exception& e) {
                std::lock_guard<std::mutex> state_lock(mutex_);
                if (end_pulse_on_loss_locked(e, pulse_word)) {
                    return;
                }
                ALPACA_LOG_WARN("PlayerOne", "pulse_guide_off failed: " + std::string(e.what()));
                pulse_guide_failure_ = std::string("Player One pulse guide could not be stopped: ") + e.what();
            } catch (...) {
                ALPACA_LOG_WARN("PlayerOne", "pulse_guide_off threw a non-standard exception");
                std::lock_guard<std::mutex> state_lock(mutex_);
                pulse_guide_failure_ = "Player One pulse guide could not be stopped";
            }
        };
        try {
            pulse_slot_.start(std::move(pulse_task));
        } catch (const std::exception& e) {
            try {
                sdk_.pulse_guide_off(pulse_camera_id, dir);
            } catch (const std::exception& off_error) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (end_pulse_on_loss_locked(off_error, pulse_word)) {
                    link_.throw_not_connected("Camera not connected");  // the camera is gone (#3639)
                }
                pulse_guide_failure_ = std::string("Player One pulse guide could not be stopped: ") + off_error.what();
                throw AlpacaException(
                    "Player One pulse timer could not start and the guide output could not be "
                    "stopped; keep the camera connected and retry disconnect",
                    AlpacaError::DriverException);
            } catch (...) {
                std::lock_guard<std::mutex> lock(mutex_);
                pulse_guide_failure_ = "Player One pulse guide could not be stopped";
                throw AlpacaException(
                    "Player One pulse timer could not start and the guide output could not be "
                    "stopped; keep the camera connected and retry disconnect",
                    AlpacaError::DriverException);
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                pulse_guiding_.store(false);
                pulse_guide_failure_.clear();
                active_pulse_direction_.reset();
            }
            throw AlpacaException("Could not start Player One pulse timer: " + std::string(e.what()),
                                  AlpacaError::DriverException);
        }
    }

    void start_exposure(double duration, bool light) override {
        (void)light;  // Player One has no mechanical shutter; dark zero-duration frames use ExposureMin.

        // The session's start() turns a NaN, an infinite or a huge duration into an undefined duration_cast, so
        // none of them may reach it: check_exposure_duration() refuses them (util/camera_frame_request.h). They are
        // invalid whatever the camera is, so they precede the connection check (#2259).
        const double requested_us = util::check_exposure_duration(duration, kRequestTexts);
        ensure_connected();

        long exposure_us_long = 0;
        int id = 0;
        int active_bin = 0;
        int active_start_x = 0;
        int active_start_y = 0;
        int active_num_x = 0;
        int active_num_y = 0;
        int sensor_width = 0;
        int sensor_height = 0;
        bool dirty_format = false;
        bool dirty_roi = false;
        PlayerOneImageFormat active_format = PlayerOneImageFormat::Raw16;
        util::LostLinkLatch::Word
            body_link{};  // the session the body runs on: its removal evidence loses only that one
        // Decision 0020 rule 9: reserved under mutex_ with the settings snapshot, so a gain/offset/geometry write
        // cannot slip in before session_.start() has published Exposing (M15). A refused or throwing start releases
        // it; an exposure running or starting refuses the reservation with InvalidOperation.
        util::CaptureReservation reservation;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            exposure_us_long = validate_exposure_request_locked(requested_us);
            reservation = session_.reserve();
            // Retries the stop a failed earlier exposure left running.
            const std::string exposure_stop_error = stop_sdk_exposure_locked();
            if (!exposure_stop_error.empty()) {
                throw AlpacaException(exposure_stop_error, AlpacaError::DriverException);
            }
            if (!link_.is_open()) {
                link_.throw_not_connected("Camera not connected");  // that stop found the camera gone (#3639)
            }
            body_link = link_.load();
            id = camera_info_.camera_id;
            active_bin = bin_;
            active_start_x = start_x_;
            active_start_y = start_y_;
            active_num_x = num_x_;
            active_num_y = num_y_;
            sensor_width = camera_info_.max_width;
            sensor_height = camera_info_.max_height;
            dirty_format = format_dirty_;
            dirty_roi = roi_dirty_;
            active_format = active_format_;
        }

        auto body = [this, body_link, id, exposure_us_long, active_bin, active_start_x, active_start_y, active_num_x,
                     active_num_y, sensor_width, sensor_height, dirty_format, dirty_roi,
                     active_format](util::CaptureControl& c) {
            auto& sdk = sdk_;
            const auto cancelled = [&c] { return c.stop_reason() != util::StopReason::None; };
            // A body that ends early leaves the SDK exposure running: a failure, or a cancel (the watchdog, or a
            // disconnect that raced the driver's own stop) with no stop before it. Stop it before returning.
            const auto stop_running_exposure = [this, &sdk, id] {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!sdk_exposure_started_) return;
                try {
                    sdk.stop_exposure(id);
                    sdk_exposure_started_ = false;
                } catch (const std::exception& e) {
                    ALPACA_LOG_DEBUG("PlayerOne", "stop_exposure on body exit failed: " + std::string(e.what()));
                } catch (...) {
                    ALPACA_LOG_WARN("PlayerOne", "stop_exposure on body exit threw a non-standard exception");
                }
            };
            try {
                if (cancelled()) return;
                // Reconfiguring bin/format requires the camera be in STATE_OPENED
                // (not exposing). Stop defensively in case a prior exposure was
                // still running.
                if (dirty_format || dirty_roi) {
                    try {
                        sdk.stop_exposure(id);
                    } catch (const std::exception& e) {
                        ALPACA_LOG_DEBUG("PlayerOne", "pre-exposure stop failed: " + std::string(e.what()));
                    }
                }

                if (dirty_format) {
                    try {
                        sdk.set_image_format(id, active_format);
                    } catch (const std::exception& e) {
                        ALPACA_LOG_WARN("PlayerOne", std::string("set_image_format failed: ") + e.what());
                    }
                    if (sdk.get_image_format(id) != active_format) {
                        alpacacore::util::throw_invalid_camera_image("camera did not apply the requested pixel format");
                    }
                    sdk.set_image_bin(id, active_bin);
                    std::lock_guard<std::mutex> lock(mutex_);
                    format_dirty_ = false;
                }

                // Player One SDK requires width%4==0, height%2==0. Align DOWN
                // for the SDK call — the returned ImageArray is built at the
                // user's requested dims so clients see what they set.
                int sdk_w = active_num_x - (active_num_x % 4);
                int sdk_h = active_num_y - (active_num_y % 2);
                if (sdk_w <= 0) sdk_w = 4;
                if (sdk_h <= 0) sdk_h = 2;
                const int minimum_sdk_w = sdk_w;
                const int minimum_sdk_h = sdk_h;
                int sdk_start_x = active_start_x;
                int sdk_start_y = active_start_y;

                if (dirty_roi) {
                    // Order: size first (inside sensor at current bin), then
                    // start. POASetImageBin resets size/start so we always
                    // push both again.
                    sdk.set_image_size(id, sdk_w, sdk_h);
                    sdk.set_image_start_pos(id, active_start_x, active_start_y);
                    // Read back — SDK may have further aligned values.
                    try {
                        sdk.get_image_size(id, sdk_w, sdk_h);
                    } catch (const std::exception& e) {
                        ALPACA_LOG_DEBUG("PlayerOne", "ROI size readback failed: " + std::string(e.what()));
                    } catch (...) {
                        ALPACA_LOG_WARN("PlayerOne", "ROI size readback threw a non-standard exception");
                    }
                    if (sdk_w < minimum_sdk_w || sdk_h < minimum_sdk_h) {
                        alpacacore::util::throw_invalid_camera_image(
                            "camera applied an ROI smaller than the aligned requested dimensions");
                    }
                    int rx = active_start_x;
                    int ry = active_start_y;
                    try {
                        sdk.get_image_start_pos(id, rx, ry);
                    } catch (const std::exception& e) {
                        ALPACA_LOG_DEBUG("PlayerOne", "ROI start-position readback failed: " + std::string(e.what()));
                    } catch (...) {
                        ALPACA_LOG_WARN("PlayerOne", "ROI start-position readback threw a non-standard exception");
                    }
                    const int max_start_x = sensor_width / active_bin - sdk_w;
                    const int max_start_y = sensor_height / active_bin - sdk_h;
                    if (rx < 0 || ry < 0 || rx > max_start_x || ry > max_start_y) {
                        alpacacore::util::throw_invalid_camera_image(
                            "camera applied an ROI start outside the binned sensor bounds");
                    }
                    sdk_start_x = rx;
                    sdk_start_y = ry;
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        start_x_ = rx;
                        start_y_ = ry;
                        roi_dirty_ = false;
                    }
                }

                // Set the exposure — POA_EXPOSURE's value is microseconds (long).
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (cancelled()) return;
                    sdk.set_config_int(id, /*config_id=*/0, exposure_us_long, false);  // POA_EXPOSURE
                    c.exposure_started();
                    sdk_exposure_started_ = true;
                    sdk.start_exposure(id, /*single_frame=*/true);
                }

                // Snapshot ROI (after any SDK alignment) so the buffer size
                // matches the image the SDK will deliver.
                int sdk_frame_w = sdk_w;
                int sdk_frame_h = sdk_h;
                sdk.get_image_size(id, sdk_frame_w, sdk_frame_h);
                if (sdk.get_image_format(id) != active_format) {
                    alpacacore::util::throw_invalid_camera_image(
                        "camera pixel format does not match the selected decoder");
                }
                const util::FrameFormat layout_format = frame_format(active_format);
                if (sdk_frame_w < sdk_w || sdk_frame_h < sdk_h || sdk_frame_w < minimum_sdk_w ||
                    sdk_frame_h < minimum_sdk_h) {
                    alpacacore::util::throw_invalid_camera_image("frame dimensions are smaller than the aligned ROI");
                }
                const int max_frame_w = sensor_width / active_bin - sdk_start_x;
                const int max_frame_h = sensor_height / active_bin - sdk_start_y;
                if (sdk_frame_w > max_frame_w || sdk_frame_h > max_frame_h) {
                    alpacacore::util::throw_invalid_camera_image("frame dimensions exceed the binned sensor bounds");
                }

                // At least the aligned ROI (4 x 2, checked above) and at most INT_MAX x INT_MAX x 3 bytes: a 64-bit
                // size_t holds it.
                static_assert(sizeof(std::size_t) >= 8, "the frame byte count needs a 64-bit size_t");
                const std::size_t buffer_bytes = static_cast<std::size_t>(sdk_frame_w) *
                                                 static_cast<std::size_t>(sdk_frame_h) *
                                                 util::frame_format_bytes_per_pixel(layout_format);

                // Poll for image readiness so a cancel short-circuits without a long blocking get_image_data.
                bool ready = false;
                std::string readiness_failure;
                for (;;) {
                    try {
                        if (sdk.image_ready(id)) {
                            ready = true;
                            break;
                        }
                    } catch (const std::exception& e) {
                        if (util::is_link_loss(e)) {
                            throw;  // removal evidence (#3639): the catch below loses the link
                        }
                        readiness_failure = std::string("Player One readiness check failed: ") + e.what();
                        ALPACA_LOG_WARN("PlayerOne", std::string("image_ready failed: ") + e.what());
                        break;
                    }
                    if (!c.wait_for(std::chrono::milliseconds(50))) break;
                }
                if (!ready) {
                    // Cancelled or past the deadline (the session already holds its own state), or the readiness
                    // check failed.
                    stop_running_exposure();
                    if (!cancelled() && !readiness_failure.empty()) {
                        throw AlpacaException(readiness_failure, AlpacaError::DriverException);
                    }
                    // #3688 (rig, Ceres 462M, 2026-12-20): after a pull and a replug no call saw, the old open
                    // answers every call with success and readiness never turns true, so the exposure ends at its
                    // deadline with no SDK failure. A frame that never came from a renumbered camera is the lost
                    // link; the session keeps its own failure. A link a Disconnect or a relink already moved on is
                    // left alone (mark_lost() compares the body's session). An exposure cancelled with no failure (an
                    // AbortExposure: the watchdog's deadline also cancels, but keeps a failure) asks nothing: no call
                    // failed, and the check reads any Player One device's replug as this one's.
                    if (cancelled() && !session_.failure()) {
                        return;
                    }
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (const std::string replugged = replug_reason(id); !replugged.empty()) {
                        if (link_.mark_lost(body_link, replugged, clock_.now())) {
                            ALPACA_LOG_WARN("PlayerOne",
                                            "Camera " + camera_info_.serial_number + " lost: " + replugged);
                        }
                    }
                    return;
                }

                c.reading_out();
                std::vector<std::uint8_t> raw(buffer_bytes, 0);
                const bool got = !cancelled() && sdk.get_image_data(id, raw.data(), raw.size(), kDownloadTimeoutMs);
                if (!got) {
                    stop_running_exposure();
                    if (!cancelled()) {
                        ALPACA_LOG_WARN("PlayerOne", "get_image_data timed out after ready=true");
                        throw AlpacaException("Player One image download timed out before the exposure deadline",
                                              AlpacaError::DriverException);
                    }
                    return;
                }
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    sdk_exposure_started_ = false;
                }
                ImageArray img = frame_image(raw, sdk_frame_w, sdk_frame_h, active_num_x, active_num_y, layout_format);
                static_cast<void>(c.image_ready(std::make_shared<const ImageArray>(std::move(img))));
            } catch (const std::exception& e) {
                stop_running_exposure();
                if (cancelled()) {
                    ALPACA_LOG_DEBUG("PlayerOne", "Exposure body cancelled: " + std::string(e.what()));
                    return;
                }
                if (util::is_link_loss(e)) {
                    // Decision 0009 rule 2a (#3639): a NotConnected from the body's own SDK call (the camera's id
                    // forgotten after a re-enumeration, or a removal code) is a lost link at once. The body is still
                    // running, so the open stays until the next Connect or Disconnect, and the body's own throw
                    // fails the exposure.
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (link_.mark_lost(body_link, e.what(), clock_.now())) {
                        ALPACA_LOG_WARN("PlayerOne", "Camera " + camera_info_.serial_number + " lost: " + e.what());
                    }
                    throw;
                }
                // #3688: any failure of a camera unplugged and plugged back in is the same lost link, and the
                // exposure fails with NotConnected and the reason.
                {
                    std::lock_guard<std::mutex> lock(mutex_);  // replug_reason() reads camera_info_
                    if (const std::string replugged = replug_reason(id); !replugged.empty()) {
                        if (link_.mark_lost(body_link, replugged, clock_.now())) {
                            ALPACA_LOG_WARN("PlayerOne",
                                            "Camera " + camera_info_.serial_number + " lost: " + replugged);
                        }
                        throw AlpacaException(replugged, AlpacaError::NotConnected);
                    }
                }
                ALPACA_LOG_WARN("PlayerOne", "Exposure failed: " + std::string(e.what()));
                throw;
            } catch (...) {
                stop_running_exposure();
                if (cancelled()) return;
                ALPACA_LOG_WARN("PlayerOne", "Exposure failed with a non-standard exception");
                throw AlpacaException("Player One exposure failed with a non-standard SDK error",
                                      AlpacaError::DriverException);
            }
        };
        // An AbortExposure that arrived while this start was reserved was recorded, not dropped (rule 9): the session
        // applies it as it publishes the exposure, so the body never runs and no SDK exposure starts.
        if (session_.start(std::move(reservation), static_cast<double>(exposure_us_long) / 1'000'000.0,
                           std::move(body))) {
            ALPACA_LOG_DEBUG("PlayerOne", "StartExposure ended by an AbortExposure that arrived while it started");
        }
    }

    void stop_exposure() override {
        ensure_connected();
        throw AlpacaException("StopExposure is not supported (CanStopExposure is false); use AbortExposure",
                              AlpacaError::MethodNotImplemented);
    }

    // The test seams, for seams_for_testing().
    PlayerOneCameraSeams& seams() { return seams_; }

private:
    int device_number_;
    PlayerOneCameraSeams seams_;  // test seams, bound in the constructor; empty in production
    CameraBinding binding_;
    PlayerOneSDK& sdk_;
    const std::chrono::steady_clock::duration completion_grace_;
    util::TaskClock& clock_;
    static constexpr int kDownloadTimeoutMs = 5000;  // one get_image_data call; the session watchdog bounds the rest
    static constexpr double kAbsoluteZeroC = -273.15;
    PlayerOneCameraInfo camera_info_{};
    bool camera_info_valid_{false};
    // Under mutex_: the last name the SDK reported (start-up or connect), kept across disconnect.
    std::string cached_name_;
    PlayerOneConfigCaps caps_{};
    // Under mutex_: the last CoolerOn and SetCCDTemperature (whole degrees C) a client set through this driver,
    // written back after each connect (restore_session_cooler(), issue #1998). Memory only; never persisted.
    std::optional<bool> session_cooler_on_;
    std::optional<int> session_target_c_;

    // Connected, the loss reason and the loss stamp as one value (decision 0009, issue #3254).
    mutable util::LostLinkLatch link_;
    // Under mutex_: the camera id this driver holds open in the SDK wrapper's ref-counted table, -1 when none. A loss
    // closes it at once unless an exposure body may still be inside an SDK call; then the next Connect or Disconnect
    // closes it.
    mutable int open_id_{-1};
    // True while set_connected(true) runs its SDK handshake with mutex_ released.
    std::atomic<bool> connect_in_flight_{false};
    std::mutex transition_mutex_;
    mutable std::mutex mutex_;

    int bin_{1};
    int start_x_{0};
    int start_y_{0};
    int num_x_{0};
    int num_y_{0};
    bool roi_dirty_{false};
    bool format_dirty_{false};
    PlayerOneImageFormat active_format_{PlayerOneImageFormat::Raw16};

    // An SDK exposure is running that the SDK has not yet been told to stop.
    bool sdk_exposure_started_{false};

    mutable std::atomic<bool> pulse_guiding_{false};
    std::string pulse_guide_failure_;
    std::optional<PlayerOneGuideDirection> active_pulse_direction_;
    // Under mutex_: the link word the running pulse began on, so a turn-off that meets a gone camera loses only that
    // session (#3639).
    util::LostLinkLatch::Word pulse_link_{};
    std::mutex pulse_guide_lifecycle_mutex_;
    util::OperationGeneration pulse_generation_;
    util::AsyncOperation pulse_slot_;  // the pulse-off timer body; destroyed (joined) before the members it uses

    // Declared after every member the exposure body touches: destroyed first, so the body is joined before they die.
    mutable util::CaptureSession session_;

    void ensure_connected() const {
        if (!link_.is_open()) {
            link_.throw_not_connected("Camera not connected");
        }
    }

    void ensure_connected_locked() const { ensure_connected(); }

    // Reject runtime sensor-register / geometry writes while a frame is
    // integrating: the exposure body polls/downloads holding no lock, so a
    // mid-exposure write would race the live integration. Requires mutex_
    // held — the same lock start_exposure reserves its start under (M15;
    // decision 0020 rule 9). The session answers for the reservation, Exposing,
    // Download and a cancelled or failed body still returning with no frame ready;
    // Player One adds its own SDK term: an SDK exposure not yet told to stop.
    void ensure_not_exposing_locked() const {
        if (sdk_exposure_started_) {  // the session's own refusal text, so every path reads the same
            throw AlpacaException("PlayerOne: cannot change camera settings during an exposure",
                                  AlpacaError::InvalidOperation);
        }
        session_.ensure_settings_unlocked();
    }

    // StartExposure's device stage (#2259 steps 3 and 4): the exposure range, then the frame against the sensor.
    // Returns the microseconds the SDK gets.
    long validate_exposure_request_locked(double requested_us) const {
        ensure_connected_locked();  // connected under mutex_: camera_info_ is the validated connect geometry
        if (!caps_.has_exposure) {
            throw AlpacaException("Exposure not supported", AlpacaError::NotImplemented);
        }
        const long exposure_us =
            util::exposure_microseconds(requested_us, caps_.exposure_min_us, caps_.exposure_max_us, kRequestTexts);

        const int bin = bin_;  // a supported bin, 1 or more (connect and set_bin_common check it)
        util::check_frame_on_sensor(util::CameraFrame{bin, bin, num_x_, num_y_, start_x_, start_y_},
                                    camera_info_.max_width / bin, camera_info_.max_height / bin, kRequestTexts);
        return exposure_us;
    }

    // Runs fn(camera_id) while holding mutex_, so a concurrent disconnect
    // cannot close the camera underneath the SDK call (driver-lifecycle.instructions.md shape (a)).
    // Fast register/control calls only — the exposure body keeps its bare
    // id snapshot because it must not hold mutex_ across the blocking image
    // wait. Must NOT be called with mutex_ already held (non-recursive).
    //
    // Decision 0009 rule 2a: NotConnected from the call (the wrapper's POA_ERROR_NOT_OPENED, DEVICE_NOT_FOUND or
    // ACCESS_DENIED, POA_ERROR_INVALID_ID once anything re-enumerated (issue #3639), or the -300 temperature
    // sentinel) is a lost link at once (issue #3254).
    template <typename Fn>
    auto with_camera(Fn&& fn) const -> decltype(fn(0)) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!link_.is_open() || !camera_info_valid_ || camera_info_.camera_id < 0) {
            link_.throw_not_connected("Camera ID not available");
        }
        return on_camera_locked(std::forward<Fn>(fn));
    }

    // with_camera() for a caller that already holds mutex_ and has checked the open: runs fn(camera_id), and a
    // NotConnected from it, or any failure once the camera was unplugged and plugged back in (#3688), is a lost link
    // at once (decision 0009 rule 2a, issues #3254 and #3639), thrown as NotConnected with the loss reason. So is a
    // camera that has left USB, asked before the call: after a replug the old open answers Gain and Offset with
    // success, so no failure would ever tell (#3897).
    template <typename Fn>
    auto on_camera_locked(Fn&& fn) const -> decltype(fn(0)) {
        const auto captured = link_.load();
        if (const std::string gone = left_usb_reason(camera_info_.camera_id); !gone.empty()) {
            note_loss_locked(captured, gone);
            link_.throw_not_connected("Camera not connected");
        }
        try {
            return fn(camera_info_.camera_id);
        } catch (const std::exception& e) {
            const std::string reason =
                util::is_link_loss(e) ? std::string(e.what()) : replug_reason(camera_info_.camera_id);
            if (reason.empty()) {
                throw;
            }
            note_loss_locked(captured, reason);
            link_.throw_not_connected("Camera not connected");
        }
    }

    // Issue #3688: after a pull and a replug that no call saw, the SDK knows the camera's id again and the old open
    // answers only generic errors. The wrapper finds the USB device renumbered: the reason for the loss, or "" when
    // it does not (a check that failed is no evidence). Asked only after a call failed. Requires mutex_ (it reads
    // camera_info_); the wrapper's mutex is a leaf under it.
    std::string replug_reason(int camera_id) const {
        try {
            if (sdk_.camera_replugged(camera_id)) {
                return "Player One camera " + camera_info_.serial_number +
                       " was unplugged and plugged back in since it was connected";
            }
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): a check that failed is no evidence
        }
        return {};
    }

    // Issue #3897: the reason when the camera has left USB since its open, or "" when it has not or the check failed.
    // camera_left_usb(), not camera_replugged(): no call failed here, so another Player One device's replug (a guide
    // camera, a Phoenix wheel) must not drop this camera. Sysfs reads only. Requires mutex_, as replug_reason().
    std::string left_usb_reason(int camera_id) const {
        try {
            if (sdk_.camera_left_usb(camera_id)) {
                return "Player One camera " + camera_info_.serial_number + " left USB since it was connected";
            }
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): a check that failed is no evidence
        }
        return {};
    }

    // Decision 0009 rule 3: Connected reads false, members refuse with the reason, one WARN, the loss stamped once on
    // the task clock, an exposure in flight fails with the reason, and the dead handle is closed. A link a Disconnect,
    // a relink or another call closed first is left alone. Requires mutex_.
    void note_loss_locked(util::LostLinkLatch::Word captured, const std::string& reason) const {
        if (link_.mark_lost(captured, reason, clock_.now())) {
            ALPACA_LOG_WARN("PlayerOne", "Camera " + camera_info_.serial_number + " lost: " + reason);
            session_.fail(reason);  // a no-op when nothing is exposing
            if (!session_.busy()) {
                release_open_locked();  // a body still inside an SDK call keeps it until the next Connect or Disconnect
            }
        }
    }

    // Closes the open this driver holds, if any. The wrapper's close never throws. Requires mutex_.
    void release_open_locked() const {
        const int id = std::exchange(open_id_, -1);
        if (id >= 0) {
            sdk_.close_camera(id);
        }
    }

    // Issue #1998: on the Uranus-C PRO the open after a Disconnect runs POAInitCamera, which restores the camera's
    // defaults (cooler off, setpoint 0), so a client that reconnected mid-session lost its cooling unannounced. Write
    // back the CoolerOn and SetCCDTemperature a client set through this driver since the server started: runtime
    // memory, never persisted, so a server restart starts from the camera's own defaults (the "December heater"
    // rule in playerone.instructions.md). The setpoint goes first, then the cooler. Runs during connect with mutex_
    // released, on the camera just opened; a failure is logged and the connect goes on, since CoolerOn then reads
    // the camera's real state.
    void restore_session_cooler(int camera_id, const PlayerOneCameraInfo& info, const PlayerOneConfigCaps& caps,
                                std::optional<bool> cooler_on, std::optional<int> target_c) {
        if (!info.has_cooler) return;
        if (target_c.has_value() && caps.has_target_temp &&
            (*target_c < caps.target_temp_min || *target_c > caps.target_temp_max)) {
            ALPACA_LOG_DEBUG("PlayerOne", "Not restoring SetCCDTemperature " + std::to_string(*target_c) +
                                              " C: outside this camera's range " +
                                              std::to_string(caps.target_temp_min) + ".." +
                                              std::to_string(caps.target_temp_max));
        } else if (target_c.has_value() && caps.has_target_temp) {
            try {
                sdk_.set_target_temp_c(camera_id, *target_c);
                ALPACA_LOG_INFO("PlayerOne", "Restored SetCCDTemperature " + std::to_string(*target_c) +
                                                 " C from before the reconnect");
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("PlayerOne",
                                "Could not restore SetCCDTemperature after reconnect: " + std::string(e.what()));
            }
        }
        if (cooler_on.has_value() && caps.has_cooler) {
            try {
                sdk_.set_cooler_on(camera_id, *cooler_on);
                ALPACA_LOG_INFO("PlayerOne", std::string("Restored CoolerOn ") + (*cooler_on ? "true" : "false") +
                                                 " from before the reconnect");
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("PlayerOne", "Could not restore CoolerOn after reconnect: " + std::string(e.what()));
            }
        }
    }

    bool cooler_available_copy() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_info_valid_ && camera_info_.has_cooler && caps_.has_cooler;
    }

    void ensure_heater_supported() const {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_heater_power) {
            throw AlpacaException("Dew heater not supported by this camera", AlpacaError::NotImplemented);
        }
    }

    void ensure_fan_supported() const {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.has_fan_power) {
            throw AlpacaException("Radiator fan not supported by this camera", AlpacaError::NotImplemented);
        }
    }

    void validate_heater_range(int percent) const {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.heater_power_writable) {
            throw AlpacaException("Dew heater is read-only", AlpacaError::InvalidOperation);
        }
        if (percent < caps_.heater_power_min || percent > caps_.heater_power_max) {
            throw AlpacaException("Heater power out of range [" + std::to_string(caps_.heater_power_min) + ", " +
                                      std::to_string(caps_.heater_power_max) + "]",
                                  AlpacaError::InvalidValue);
        }
    }

    void validate_fan_range(int percent) const {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (!caps_.fan_power_writable) {
            throw AlpacaException("Radiator fan is read-only", AlpacaError::InvalidOperation);
        }
        if (percent < caps_.fan_power_min || percent > caps_.fan_power_max) {
            throw AlpacaException("Fan power out of range [" + std::to_string(caps_.fan_power_min) + ", " +
                                      std::to_string(caps_.fan_power_max) + "]",
                                  AlpacaError::InvalidValue);
        }
    }

    void reset_exposure_state_locked() {
        // A disconnect racing an in-flight pulse must not leave
        // IsPulseGuiding=true for a freshly reconnected client.
        pulse_guiding_.store(false);
        pulse_guide_failure_.clear();
        active_pulse_direction_.reset();
        sdk_exposure_started_ = false;
    }

    // Requires mutex_. A pulse turn-off that met removal evidence (NotConnected, #3639): the session the pulse began on
    // (`word`) is lost (decision 0009 rule 2a) and the pulse ends, with no failure kept, since a lost camera has no
    // guide output left to stop. A pulse of an older session than the running one changes nothing of the running
    // pulse. Returns false, changing nothing, for any other failure.
    bool end_pulse_on_loss_locked(const std::exception& e, util::LostLinkLatch::Word word) {
        if (!util::is_link_loss(e)) {
            return false;
        }
        note_loss_locked(word, e.what());
        if (word == pulse_link_) {
            pulse_guiding_.store(false);
            pulse_guide_failure_.clear();
            active_pulse_direction_.reset();
        }
        return true;
    }

    // Stops the SDK exposure a body started and returns the error ("" on success). The body is joined
    // separately (session_.abort() / disconnect_and_join()).
    std::string stop_sdk_exposure() {
        std::lock_guard<std::mutex> lock(mutex_);
        // Marked under mutex_ with the stop: an exposure that starts after an unlocked mark is not marked, and the
        // download the stop breaks would be kept as a failure (#3571). A no-op when nothing is exposing.
        session_.set_stopping(true);
        return stop_sdk_exposure_locked();
    }

    std::string stop_sdk_exposure_locked() {
        if (!link_.is_open() || !camera_info_valid_ || camera_info_.camera_id < 0 || !sdk_exposure_started_) {
            return {};
        }
        std::string stop_error;
        const auto captured = link_.load();
        try {
            sdk_.stop_exposure(camera_info_.camera_id);
            sdk_exposure_started_ = false;
        } catch (const std::exception& e) {
            if (util::is_link_loss(e)) {
                // The camera is gone (decision 0009 rule 2a, #3639): no exposure is left to stop, and the Disconnect
                // completes (rule 4). The loss fails the exposure in flight.
                note_loss_locked(captured, e.what());
                sdk_exposure_started_ = false;
                return {};
            }
            stop_error = "Player One could not stop the camera exposure: " + std::string(e.what());
            ALPACA_LOG_WARN("PlayerOne", stop_error);
        } catch (...) {
            stop_error = "Player One could not stop the camera exposure";
            ALPACA_LOG_WARN("PlayerOne", stop_error + " (non-standard SDK exception)");
        }
        return stop_error;
    }

    void stop_pulse_guide_thread_locked() {
        pulse_slot_.cancel_all_and_join();
        int camera_id = -1;
        std::optional<PlayerOneGuideDirection> direction;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!link_.is_open()) {
                // A lost camera has no guide output left to stop: its Disconnect completes (decision 0009 rule 4).
                reset_exposure_state_locked();
                return;
            }
            if (pulse_guide_failure_.empty() || !active_pulse_direction_) return;
            camera_id = camera_info_.camera_id;
            direction = active_pulse_direction_;
        }
        try {
            sdk_.pulse_guide_off(camera_id, *direction);
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (end_pulse_on_loss_locked(e, pulse_link_)) {
                reset_exposure_state_locked();
                return;  // a lost camera has no guide output left to stop: the Disconnect completes (rule 4)
            }
            pulse_guide_failure_ = std::string("Player One pulse guide could not be stopped: ") + e.what();
            throw AlpacaException(
                "Player One pulse guide could not be stopped; keep the camera connected and "
                "retry disconnect",
                AlpacaError::DriverException);
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            pulse_guide_failure_ = "Player One pulse guide could not be stopped";
            throw AlpacaException(
                "Player One pulse guide could not be stopped; keep the camera connected and "
                "retry disconnect",
                AlpacaError::DriverException);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            pulse_guiding_.store(false);
            pulse_guide_failure_.clear();
            active_pulse_direction_.reset();
        }
    }

    void force_release_camera() noexcept {
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        std::lock_guard<std::mutex> pulse_lock(pulse_guide_lifecycle_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        camera_info_ = {};
        camera_info_valid_ = false;
        caps_ = {};
        reset_exposure_state_locked();
        link_.begin_disconnect();
        const int camera_id = std::exchange(open_id_, -1);
        if (camera_id >= 0) {
            try {
                sdk_.close_camera(camera_id);
            } catch (const std::exception& e) {
                ALPACA_LOG_ERROR("PlayerOne", "Forced camera close after shutdown failure: " + std::string(e.what()));
            } catch (...) {
                ALPACA_LOG_ERROR("PlayerOne",
                                 "Forced camera close after shutdown failure threw a non-standard exception");
            }
        }
    }

    void preload_camera_info() {
        // Enumerate outside mutex_ (decision 0016 rule 1); the constructor has no other thread yet.
        try {
            camera_info_ = binding_.select(sdk_.enumerate_cameras());
            camera_info_valid_ = true;
            cached_name_ = camera_info_.name;
        } catch (const std::exception& e) {
            cached_name_ = binding_.name;
            ALPACA_LOG_DEBUG("PlayerOne", "Preload enumerate failed: " + std::string(e.what()));
        }
    }

    // #2259 canonical order for the geometry setters: the static value check, the connection, the camera's
    // supported values, then the exposing check.
    // BinX and BinY both come here with the one value (CanAsymmetricBin is false).
    void set_bin_common(int bin) {
        util::check_bin(bin, kRequestTexts);
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();  // connected under mutex_: camera_info_ is valid
        util::check_bin_supported(bin, camera_info_.supported_bins, kRequestTexts);
        // Geometry write: rejected mid-exposure, checked under the same
        // mutex_ hold that start_exposure reserves its start under (M15; decision 0020 rule 9).
        ensure_not_exposing_locked();
        if (bin_ == bin) return;
        bin_ = bin;
        // Binning in the Player One SDK resets size/start — mirror that in
        // our cache so the driver's next set_num_x/y uses the right base.
        // Align to SDK requirements (width%4==0, height%2==0).
        int w = camera_info_.max_width / bin_;
        int h = camera_info_.max_height / bin_;
        num_x_ = w - (w % 4);
        num_y_ = h - (h % 2);
        start_x_ = 0;
        start_y_ = 0;
        format_dirty_ = true;
        roi_dirty_ = true;
    }

    // width/height (or sx/sy) of std::nullopt means "leave that axis unchanged",
    // resolved UNDER mutex_: each public setter passes only its own axis, so a
    // concurrent setter for the other axis can no longer be clobbered by a stale
    // pre-lock get_num_x()/get_num_y() snapshot (lost-update TOCTOU).
    void set_roi_size_common(std::optional<int> width_opt, std::optional<int> height_opt) {
        if (width_opt) util::check_frame_size(*width_opt, kRequestTexts);
        if (height_opt) util::check_frame_size(*height_opt, kRequestTexts);
        ensure_connected();
        // ASCOM convention: setters are lenient, StartExposure does the
        // sensor-bounds validation. ConformU's "Reject Bad XSize/YSize" tests
        // set values beyond sensor dimensions and expect the error at
        // StartExposure rather than here.
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const int width = width_opt.value_or(num_x_);
        const int height = height_opt.value_or(num_y_);
        util::check_frame_size(width, kRequestTexts);
        util::check_frame_size(height, kRequestTexts);
        ensure_not_exposing_locked();  // M15 — see set_bin_common
        if (num_x_ == width && num_y_ == height) return;
        num_x_ = width;
        num_y_ = height;
        roi_dirty_ = true;
    }

    void set_start_pos_common(std::optional<int> sx_opt, std::optional<int> sy_opt) {
        if (sx_opt) util::check_frame_start(*sx_opt, kRequestTexts);
        if (sy_opt) util::check_frame_start(*sy_opt, kRequestTexts);
        ensure_connected();
        // ASCOM convention: setters are lenient, StartExposure validates.
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const int sx = sx_opt.value_or(start_x_);
        const int sy = sy_opt.value_or(start_y_);
        util::check_frame_start(sx, kRequestTexts);
        util::check_frame_start(sy, kRequestTexts);
        ensure_not_exposing_locked();  // M15 — see set_bin_common
        if (start_x_ == sx && start_y_ == sy) return;
        start_x_ = sx;
        start_y_ = sy;
        roi_dirty_ = true;
    }

    // The SDK buffer is src_w x src_h (aligned); the client gets out_w x out_h from its top-left corner. Any
    // trailing row or column the buffer lacks reads 0.
    static ImageArray frame_image(const std::vector<std::uint8_t>& buffer, int src_w, int src_h, int out_w, int out_h,
                                  util::FrameFormat layout_format) {
        const util::FrameLayout layout{layout_format, static_cast<std::size_t>(std::max(src_w, 0)), src_w, src_h};
        const util::FrameWindow window{0, 0, out_w, out_h};
        return util::build_frame_image(buffer, layout, window, util::FrameEdgeRule::ZeroFill, "Player One");
    }
};

PlayerOneCameraSeams& seams_for_testing(CameraDriver& driver) {
    return dynamic_cast<PlayerOneCameraDriver&>(driver).seams();
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CameraDriver& driver) {
    return dynamic_cast<PlayerOneCameraDriver&>(driver).consume_link_lost_at_for_testing();
}

std::unique_ptr<CameraDriver> create_playerone_camera(int device_number, int camera_index) {
    return create_playerone_camera(device_number, camera_index, PlayerOneSDKWrapper::instance());
}

std::unique_ptr<CameraDriver> create_playerone_camera(int device_number, int camera_index, PlayerOneSDK& sdk,
                                                      std::chrono::steady_clock::duration completion_grace,
                                                      util::TaskClock& clock) {
    CameraBinding binding;
    binding.index = camera_index;
    return std::make_unique<PlayerOneCameraDriver>(device_number, std::move(binding), sdk, completion_grace, clock);
}

std::unique_ptr<CameraDriver> create_playerone_camera(int device_number, CameraBinding binding, PlayerOneSDK& sdk) {
    return std::make_unique<PlayerOneCameraDriver>(device_number, std::move(binding), sdk, std::chrono::seconds(15),
                                                   util::default_task_clock());
}

}  // namespace alpacacore::vendor::playerone
