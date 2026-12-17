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

// iOptron iGuider guide camera: a UVC camera behind V4L2 (no vendor SDK).
//
// The camera streams continuously from connect to disconnect, and an exposure
// is the first suitable frame of that stream. Both halves come from the vendor's
// Windows driver, confirmed on Linux by INDI (PR #2012): the stream is never
// stopped between exposures, because a stopped iGuider often does not restart
// (the kernel's uvcvideo driver does not clear the endpoint halt that Windows
// clears), and the stream is started at the shortest exposure and set to the
// requested one only after the first frame, because a stream started at a long
// exposure takes up to ~4x that exposure to deliver anything.
//
// Threads and locks: one stream worker, run in the stream_ slot, owns every
// V4L2 call from the end of connect until disconnect joins it. An exposure is a
// util::CaptureSession body (decision 0020) that waits in
// CaptureControl::wait_for_signal() until the worker hands it a settled frame,
// and publishes it. mutex_ is a short state lock and is never held across a
// V4L2 call; connect does its I/O under transition_mutex_ only (decision 0016).
//
// Link loss (decision 0009): a stall or V4L2 error latches a fault, which the
// next frame clears. The link is LOST at once when the camera is gone (an
// unplug: IGuiderDeviceGone), or when a fault has stood for
// util::kLinkStalenessBound; the worker then closes the camera and stops, and
// only the client's Connect relinks.

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/camera_frame_request.h>
#include <alpacacore/util/capture_session.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/frame_layout.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/ioptron/ioptron_iguider_camera_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_iguider_v4l2.h>
#include <alpacacore/vendor/ioptron/ioptron_iguider_v4l2_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::ioptron {

namespace {

constexpr const char* kLog = "iGuider";

constexpr int kWidth = 1280;
constexpr int kHeight = 960;
constexpr double kPixelSizeUm = 3.75;
// Sensor figures from the vendor's ASCOM driver (ASCOM.iOptroniGuider.Camera 1.3.x).
constexpr double kElectronsPerAdu = 1.28;
constexpr double kFullWellCapacity = 14500.0;
constexpr int kMaxAdu = 255;

// Gain g in [0, 13] maps onto the UVC gain control's 64..480, step 32.
constexpr int kGainMin = 0;
constexpr int kGainMax = 13;
constexpr std::int32_t gain_to_uvc(int gain) { return 64 + 32 * gain; }

constexpr std::int32_t kManualExposure = 1;  // V4L2_EXPOSURE_MANUAL

// Connect waits this long for the first frame. ConformU abandons a Platform 7
// Connect after 5 s of Connecting, and the first frame at the shortest exposure
// takes ~150 ms (INDI PR #2012).
constexpr auto kFirstFrameTimeout = std::chrono::seconds(3);
// One read_frame() wait: also the worst-case delay before the worker sees a stop.
constexpr auto kReadTimeout = std::chrono::milliseconds(200);
// A frame finishes arriving about one readout after its integration ends
// (2.4 MB at 9 fps over USB 2.0). An unchanged-settings frame is used only when
// it arrived at least duration + this after the request.
constexpr double kReadoutMarginSeconds = 0.12;
// A control write reaches the frames late: measured on the rig (2026-10-21), a
// new exposure first showed on the 3rd or 4th frame after the write, the frame
// in flight and up to two more still at the old value. So the 4th frame after
// a write is the first one used.
constexpr int kSettleFrames = 4;
// No frame for this long latches a link fault and restarts the stream (the
// vendor driver and INDI both use 10 s).
constexpr auto kStallTimeout = std::chrono::seconds(10);
static_assert(kStallTimeout < util::kLinkStalenessBound,
              "decision 0009: the loss bound must exceed the latch threshold");
// After a V4L2 failure, wait this long before restarting the stream.
constexpr auto kRetryInterval = std::chrono::seconds(1);
// An exposure with no frame this long after its last possible frame fails.
constexpr auto kExposureGrace = std::chrono::seconds(10);

std::chrono::nanoseconds seconds_to_duration(double seconds) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(seconds));
}

struct Roi {
    int start_x = 0;
    int start_y = 0;
    int num_x = kWidth;
    int num_y = kHeight;
    bool operator==(const Roi&) const = default;
};

// Whether the subframe lies on the sensor (util/camera_frame_request.h, #2261; it never adds start + num, which can
// overflow int: StartX = INT_MAX, NumX = 1).
bool roi_fits(const Roi& roi) {
    return util::frame_sensor_misfit(util::CameraFrame{1, 1, roi.num_x, roi.num_y, roi.start_x, roi.start_y}, kWidth,
                                     kHeight) == nullptr;
}

// The frame-request texts (#2261) in the iGuider's words. The duration text names ExposureMax, the longest step.
static_assert(kIGuiderDurations.back() == 3.5, "the duration text names ExposureMax");
constexpr const char* kDurationText = "Exposure duration must be between 0 and 3.500000 seconds";
constexpr util::CameraRequestTexts kRequestTexts = [] {
    util::CameraRequestTexts texts;
    texts.duration_invalid = kDurationText;
    texts.duration_overflow = kDurationText;
    texts.bin_not_positive = "The iGuider does not bin; BinX/BinY must be 1";
    texts.bin_not_supported = "The iGuider does not bin; BinX/BinY must be 1";
    return texts;
}();
static_assert(util::all_texts_set(kRequestTexts), "every frame-request text is set");
constexpr int kIGuiderBins[] = {1};

}  // namespace

class IGuiderCameraDriver final : public CameraDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    IGuiderCameraDriver(int device_number, std::string device_path, IGuiderV4L2& v4l2, util::TaskClock& clock)
        : AsyncConnectable("iGuider"),
          v4l2_(v4l2),
          clock_(clock),
          device_number_(device_number),
          configured_path_(std::move(device_path)),
          session_("iGuider", clock, kExposureGrace),
          stream_("iGuider stream", stream_generation_, clock) {}

    void set_stream_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        stream_.set_spawn_for_testing(std::move(spawn));
    }

    void set_exposure_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        session_.set_spawn_for_testing(std::move(spawn));
    }

    ~IGuiderCameraDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        // The teardown itself, not set_connected(false): no virtual call from a
        // destructor (clang-analyzer VirtualCall). No connection task is left
        // to record or consume a disconnect, so the base gates have no work.
        {
            std::lock_guard<std::mutex> transition_lock(transition_mutex_);
            if (connected_.load()) {
                try {
                    stop_and_close();
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN(kLog, "Error during destruction: " + std::string(e.what()));
                }
            }
        }
        // A failed connect never starts the worker; this joins one in any other case.
        stream_.cancel_all_and_join();
    }

    // ---- Common members ---------------------------------------------------

    int get_device_number() const override { return device_number_; }
    std::string get_name() const override { return "iOptron iGuider"; }
    DeviceType get_device_type() const override { return DeviceType::Camera; }
    std::string fallback_unique_id() const override { return "IOPTRON_IGUIDER_" + std::to_string(device_number_); }
    std::string get_description() const override { return "iOptron iGuider guide camera"; }
    std::string get_driver_info() const override { return "AlpacaCore iOptron iGuider Camera Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 4; }  // ICameraV4 (Platform 7)

    bool get_connected() const override { return connected_.load() && !link_lost_.load(); }
    ALPACA_ASYNC_CONNECT_FORWARDERS()

    std::string get_link_fault() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return link_fault_;
    }

    CameraState session_state_for_testing() const { return session_.camera_state(); }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    void set_connected(bool connected) override {
        // The connect does seconds of V4L2 I/O; this serialises a sync
        // disconnect against it, which the base gates cannot see (#528).
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        // Only the client's Connect relinks a lost link: it tears the dead
        // session down and connects afresh (decision 0009, point 4).
        if (connected && connected_.load() && link_lost_.load()) stop_and_close();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Base gates BEFORE the idempotency check (async_connectable.h).
            if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
            if (connected && consume_pending_disconnect(connected_.load())) return;
            if (connected == connected_.load()) return;
        }
        if (connected) {
            (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
            open_and_start();
        } else {
            stop_and_close();
        }
    }

    // ---- Capabilities (static) -------------------------------------------

    bool get_can_abort_exposure() const override { return true; }
    bool get_can_asymmetric_bin() const override { return false; }
    bool get_can_fast_readout() const override { return false; }
    bool get_can_get_cooler_power() const override { return false; }
    bool get_can_pulse_guide() const override { return false; }
    bool get_can_set_ccd_temperature() const override { return false; }
    bool get_can_stop_exposure() const override { return false; }
    bool get_has_shutter() const override { return false; }

    // ---- Sensor --------------------------------------------------------------

    int get_camera_x_size() const override { return connected_value(kWidth); }
    int get_camera_y_size() const override { return connected_value(kHeight); }
    double get_pixel_size_x() const override { return connected_value(kPixelSizeUm); }
    double get_pixel_size_y() const override { return connected_value(kPixelSizeUm); }
    int get_max_adu() const override { return connected_value(kMaxAdu); }
    double get_electrons_per_adu() const override { return connected_value(kElectronsPerAdu); }
    double get_full_well_capacity() const override { return connected_value(kFullWellCapacity); }
    SensorType get_sensor_type() const override { return connected_value(SensorType::Monochrome); }
    // The vendor does not publish the sensor part number (an AR0130 by its
    // figures, unconfirmed); ASCOM asks for an empty string when it is unknown.
    std::string get_sensor_name() const override { return connected_value(std::string()); }

    int get_bayer_offset_x() const override { not_implemented_when_connected("BayerOffsetX"); }
    int get_bayer_offset_y() const override { not_implemented_when_connected("BayerOffsetY"); }

    // ---- Binning, subframe, readout ------------------------------------------

    int get_bin_x() const override { return connected_value(1); }
    int get_bin_y() const override { return connected_value(1); }
    void set_bin_x(int bin) override { set_bin(bin); }
    void set_bin_y(int bin) override { set_bin(bin); }
    int get_max_bin_x() const override { return connected_value(1); }
    int get_max_bin_y() const override { return connected_value(1); }

    int get_num_x() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_link_locked();
        return roi_.num_x;
    }
    int get_num_y() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_link_locked();
        return roi_.num_y;
    }
    int get_start_x() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_link_locked();
        return roi_.start_x;
    }
    int get_start_y() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_link_locked();
        return roi_.start_y;
    }
    // The window is checked against the sensor at StartExposure (ASCOM); a
    // setter refuses only what no window can hold.
    void set_num_x(int value) override { set_roi_member(value, 1, &Roi::num_x); }
    void set_num_y(int value) override { set_roi_member(value, 1, &Roi::num_y); }
    void set_start_x(int value) override { set_roi_member(value, 0, &Roi::start_x); }
    void set_start_y(int value) override { set_roi_member(value, 0, &Roi::start_y); }

    int get_readout_mode() const override { return connected_value(0); }
    void set_readout_mode(int mode) override {
        if (mode != 0) throw AlpacaException("Invalid readout mode", AlpacaError::InvalidValue);
        ensure_connected();
    }
    std::vector<std::string> get_readout_modes() const override {
        return connected_value(std::vector<std::string>{"Normal"});
    }

    bool get_fast_readout() const override { not_implemented_when_connected("FastReadout"); }
    void set_fast_readout(bool) override { not_implemented_when_connected("FastReadout"); }

    // ---- Gain and offset -------------------------------------------------

    int get_gain() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_link_locked();
        return gain_;
    }

    void set_gain(int gain) override {
        if (gain < kGainMin || gain > kGainMax) {
            throw AlpacaException(
                "Gain must be between " + std::to_string(kGainMin) + " and " + std::to_string(kGainMax),
                AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_link_locked();
        gain_ = gain;  // the stream worker writes it before its next frame
    }

    int get_gain_max() const override { return connected_value(kGainMax); }
    int get_gain_min() const override { return connected_value(kGainMin); }
    std::vector<std::string> get_gains() const override { not_implemented_when_connected("Gains"); }

    int get_offset() const override { not_implemented_when_connected("Offset"); }
    void set_offset(int) override { not_implemented_when_connected("Offset"); }
    int get_offset_max() const override { not_implemented_when_connected("OffsetMax"); }
    int get_offset_min() const override { not_implemented_when_connected("OffsetMin"); }
    std::vector<std::string> get_offsets() const override { not_implemented_when_connected("Offsets"); }

    // ---- Cooling (none) ------------------------------------------------------

    double get_ccd_temperature() const override { not_implemented_when_connected("CCDTemperature"); }
    double get_heat_sink_temperature() const override { not_implemented_when_connected("HeatSinkTemperature"); }
    bool get_cooler_on() const override { not_implemented_when_connected("CoolerOn"); }
    void set_cooler_on(bool) override { not_implemented_when_connected("CoolerOn"); }
    double get_cooler_power() const override { not_implemented_when_connected("CoolerPower"); }
    double get_set_ccd_temperature() const override { not_implemented_when_connected("SetCCDTemperature"); }
    void set_set_ccd_temperature(double) override { not_implemented_when_connected("SetCCDTemperature"); }

    // ---- Exposure ------------------------------------------------------------

    double get_exposure_min() const override { return connected_value(kIGuiderDurations.front()); }
    double get_exposure_max() const override { return connected_value(kIGuiderDurations.back()); }
    // The steps are not uniform (0.01 s up to 0.2 s, 0.5 s above 1 s); this is
    // the finest, as the vendor driver reports. StartExposure rounds to a step
    // and LastExposureDuration reports the step taken.
    double get_exposure_resolution() const override { return connected_value(0.01); }

    double get_sub_exposure_duration() const override { not_implemented_when_connected("SubExposureDuration"); }
    void set_sub_exposure_duration(double) override { not_implemented_when_connected("SubExposureDuration"); }

    void start_exposure(double duration, bool /*light: no shutter*/) override {
        // #2259 step 1 (util/camera_frame_request.h), then the iGuider's static ExposureMax (a vendor limit: the
        // discrete exposure steps end at 3.5 s), both before the connection check.
        util::check_exposure_duration(duration, kRequestTexts);
        if (duration > kIGuiderDurations.back()) {
            throw AlpacaException(kDurationText, AlpacaError::InvalidValue);
        }
        util::CaptureReservation reservation;
        double taken = 0.0;
        std::chrono::nanoseconds margin{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected();
            if (!roi_fits(roi_)) {
                throw AlpacaException("Subframe StartX/StartY + NumX/NumY exceeds the 1280x960 sensor",
                                      AlpacaError::InvalidValue);
            }
            ensure_link_locked();
            reservation = session_.reserve();  // #2259 step 5: InvalidOperation while one is in flight (rule 9)
            const std::size_t step = iguider_exposure_step(duration);
            taken = kIGuiderDurations[step];
            // The frames the settle waits out run at the exposure being replaced.
            const double replaced = kIGuiderDurations[iguider_tick_step(desired_ticks_)];
            desired_ticks_ = kIGuiderTicks[step];
            exposure_ticks_ = desired_ticks_;
            exposure_duration_ = taken;
            exposure_roi_ = roi_;
            request_time_ = clock_.now();
            // The watchdog leaves room for the settle frames at the longer of the two exposures and one frame at the
            // new one, then the grace.
            const double settle_seconds = kSettleFrames * (std::max(taken, replaced) + kReadoutMarginSeconds);
            margin = seconds_to_duration(settle_seconds + kReadoutMarginSeconds) + kExposureGrace;
            handed_.reset();
        }
        try {
            // True when an AbortExposure came during the reservation: no body ran, nothing to undo.
            (void)session_.start(
                std::move(reservation), taken, [this](util::CaptureControl& control) { exposure_body(control); },
                margin);
        } catch (...) {
            drop_handoff();  // a frame handed to a body that never started
            throw;
        }
    }

    void abort_exposure() override {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected();
            // A start between its reservation and Exposing: the session applies the abort there (rule 9).
            if (session_.record_abort()) return;
        }
        // The stream never stops (it would not restart), so there is no SDK exposure to stop first (rule 5).
        session_.abort();
        drop_handoff();
    }

    void stop_exposure() override {
        ensure_connected();
        throw AlpacaException("iGuider cannot stop an exposure early (CanStopExposure is false)",
                              AlpacaError::MethodNotImplemented);
    }

    CameraState get_camera_state() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        if (!link_fault_.empty()) return CameraState::Error;
        return session_.camera_state();  // the session applies the watchdog
    }

    bool get_image_ready() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_link_locked();
        return session_.image_ready();  // raises a kept failure (rule 3)
    }

    ImageArray get_image_array() const override {
        std::shared_ptr<const ImageArray> image;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected();
            ensure_link_locked();
            image = session_.image();
        }
        return *image;  // copy outside the state lock
    }

    std::string get_image_array_variant() const override {
        ensure_connected();
        return "Int32";
    }

    // Progress runs from the request against the exposure plus its readout, and stays below 100 until the frame is in.
    double get_percent_completed() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_link_locked();
        if (session_.camera_state() != CameraState::Exposing) return session_.percent_completed();
        const double total = exposure_duration_ + kReadoutMarginSeconds;
        const double elapsed = std::chrono::duration<double>(clock_.now() - request_time_).count();
        return std::clamp(elapsed / total * 100.0, 0.0, 99.0);
    }

    double get_last_exposure_duration() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return session_.last_exposure_duration();
    }

    std::chrono::system_clock::time_point get_last_exposure_start_time() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        (void)session_.last_exposure_duration();  // InvalidOperation until an image succeeds.
        // uvcvideo advertises SOE even for host arrival timestamps; no verified iGuider photon-start source.
        throw AlpacaException("iGuider does not provide a verified exposure start timestamp",
                              AlpacaError::PropertyNotImplemented);
    }

    // ---- Guiding (through the mount, not the camera) -----------------------

    bool get_is_pulse_guiding() const override {
        ensure_connected();
        return false;
    }

    void pulse_guide(int, int) override {
        ensure_connected();
        throw AlpacaException("iGuider has no ST-4 port; guide through the mount (CanPulseGuide is false)",
                              AlpacaError::MethodNotImplemented);
    }

private:
    // What the stream worker last wrote to the camera, and its stall bookkeeping.
    struct StreamState {
        std::int32_t applied_ticks = kIGuiderTicks.front();
        std::int32_t applied_gain = gain_to_uvc(kGainMin);
        int frames_since_change = 0;
        util::TaskClock::clock::time_point change_time{};
        util::TaskClock::clock::time_point last_frame{};
        bool awaiting_first_frame = false;  // after a restart: hold the controls until a frame lands
        bool needs_restart = false;
        std::optional<util::TaskClock::clock::time_point> fault_since;  // when the standing fault latched
        bool restart_logged = false;                                    // one INFO restart line per fault
    };

    IGuiderV4L2& v4l2_;
    util::TaskClock& clock_;
    const int device_number_;
    const std::string configured_path_;

    std::atomic<bool> connected_{false};
    // Decision 0009: set under mutex_ by the stream worker when the link is
    // lost, cleared by the next connect. connected_ stays the session flag, so
    // a Disconnect still tears the session down.
    std::atomic<bool> link_lost_{false};
    // Decision 0009 rule 3: when the link was lost, on the task clock; consumed by the next Connect.
    util::LinkLostStamp link_lost_at_;
    mutable std::mutex mutex_;  // short state lock; never held across a V4L2 call
    std::mutex transition_mutex_;

    // Guarded by mutex_.
    int handle_ = -1;
    int gain_ = kGainMin;
    std::int32_t desired_ticks_ = kIGuiderTicks.front();
    Roi roi_;
    std::string link_fault_;  // latched stream fault; empty while frames flow, kept after a loss

    // The last request, guarded by mutex_. StartExposure writes it while it holds the session's reservation, so it
    // describes the exposure whenever the session reads Exposing.
    std::int32_t exposure_ticks_ = 0;
    double exposure_duration_ = 0.0;
    Roi exposure_roi_;
    util::TaskClock::clock::time_point request_time_{};
    // The frame the stream worker hands the exposure body, guarded by mutex_; handoff_cv_ wakes the worker when the
    // body has taken it or ended.
    std::shared_ptr<const ImageArray> handed_;
    std::condition_variable handoff_cv_;

    // The exposure: state, kept failure and LastExposure (decision 0020). Before the stream slot, which uses it.
    util::CaptureSession session_;

    // Last members: destroyed first, so the worker is joined before anything it touches.
    util::OperationGeneration stream_generation_;
    util::AsyncOperation stream_;

    void ensure_connected() const {
        if (!connected_.load() || link_lost_.load()) {
            throw AlpacaException("Camera not connected", AlpacaError::NotConnected);
        }
    }

    // A faulted link refuses reads and writes (decision 0009, rule 1). Caller holds mutex_.
    void ensure_link_locked() const {
        if (!link_fault_.empty()) {
            throw AlpacaException("iGuider communications compromised: " + link_fault_, AlpacaError::DriverException);
        }
    }

    template <class T>
    T connected_value(T value) const {
        ensure_connected();
        return value;
    }

    [[noreturn]] void not_implemented_when_connected(const char* member) const {
        ensure_connected();
        throw AlpacaException(std::string(member) + " is not supported by the iGuider",
                              AlpacaError::PropertyNotImplemented);
    }

    // The one bin is known without the camera, so the supported-bin check runs before the connection check.
    void set_bin(int bin) {
        util::check_bin(bin, kRequestTexts);
        util::check_bin_supported(bin, kIGuiderBins, kRequestTexts);
        (void)session_.wait_until_idle();  // an exposure the watchdog ended may still be returning (rule 6: no mutex_)
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        session_.ensure_settings_unlocked();
    }

    // The value checks stay here, not in check_frame_size()/check_frame_start(): the iGuider's text names the value,
    // and the module's texts are static.
    void set_roi_member(int value, int minimum, int Roi::*member) {
        if (value < minimum) {
            throw AlpacaException("Subframe value " + std::to_string(value) + " is out of range",
                                  AlpacaError::InvalidValue);
        }
        (void)session_.wait_until_idle();  // as in set_bin()
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_link_locked();
        // #2259 canonical order, last step: a geometry write during an exposure is InvalidOperation, as on every
        // other camera. The exposure keeps its own window (exposure_roi_), so this is the contract's answer rather
        // than a guard against a torn frame.
        session_.ensure_settings_unlocked();
        roi_.*member = value;
    }

    void reset_session_locked() {
        gain_ = kGainMin;
        desired_ticks_ = kIGuiderTicks.front();
        roi_ = Roi{};
        link_fault_.clear();
        link_lost_.store(false);
    }

    // Drops a handed frame and wakes the stream worker waiting on it: the body took it or ended, or never ran.
    void drop_handoff() {
        std::lock_guard<std::mutex> lock(mutex_);
        handed_.reset();
        handoff_cv_.notify_all();
    }

    // The exposure body (decision 0020 rule 4): it waits on the task clock, bounded by the session watchdog, for the
    // stream worker to hand it a frame, then publishes it. A frame handed before the body began is taken at once.
    void exposure_body(util::CaptureControl& control) {
        struct DropOnExit {
            IGuiderCameraDriver& driver;
            ~DropOnExit() { driver.drop_handoff(); }
        } const drop{*this};
        control.exposure_started();
        do {
            std::shared_ptr<const ImageArray> image;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                image = handed_;
            }
            if (image) {
                (void)control.image_ready(std::move(image));  // false, and dropped, once aborted or timed out
                return;
            }
        } while (control.wait_for_signal());
    }

    // ---- Connect / disconnect (under transition_mutex_, never mutex_) ------

    std::string resolve_path() {
        if (!configured_path_.empty()) return configured_path_;
        const auto found = v4l2_.enumerate();
        if (found.empty()) {
            throw AlpacaException(
                "No iOptron iGuider found. Check that it is plugged in (lsusb shows 0130:1466) and that the "
                "service user is in the 'video' group, or set its device path in the web UI.",
                AlpacaError::DriverException);
        }
        if (found.size() > 1) {
            ALPACA_LOG_INFO(kLog, std::to_string(found.size()) + " iGuiders found; using " + found.front().path +
                                      ". Set a device path to choose another.");
        }
        return found.front().path;
    }

    void close_quietly(int handle) noexcept {
        try {
            v4l2_.close(handle);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN(kLog, "Closing the iGuider failed: " + std::string(e.what()));
        }
    }

    void open_and_start() {
        const std::string path = resolve_path();
        const int handle = v4l2_.open(path);
        // Everything after the open closes the handle on failure: nothing else
        // would, since connected_ is still false.
        try {
            v4l2_.set_control(handle, IGuiderControl::AutoExposure, kManualExposure);
            v4l2_.set_control(handle, IGuiderControl::ExposureAbsolute, kIGuiderTicks.front());
            v4l2_.set_control(handle, IGuiderControl::Gain, gain_to_uvc(kGainMin));
            v4l2_.start_stream(handle, kWidth, kHeight);
            wait_for_first_frame(handle, path);
        } catch (const AlpacaException&) {
            close_quietly(handle);
            throw;
        } catch (const std::exception& e) {
            close_quietly(handle);
            throw AlpacaException(std::string("iGuider connect failed: ") + e.what(), AlpacaError::DriverException);
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            handle_ = handle;
            reset_session_locked();
            session_.open();  // rule 8: a disconnect closed it; transition_mutex_ means none is running
        }
        try {
            stream_.start([this, handle](util::OperationContext& ctx) { stream_body(ctx, handle); });
        } catch (...) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                handle_ = -1;
            }
            close_quietly(handle);
            throw;
        }
        connected_.store(true);
        ALPACA_LOG_INFO(kLog, "Connected to " + path + " (1280x960 mono, streaming)");
    }

    void wait_for_first_frame(int handle, const std::string& path) {
        std::vector<std::uint8_t> luma;
        const auto deadline = clock_.now() + kFirstFrameTimeout;
        // Also bounded by a count of reads the clock did not move across, so a
        // frozen test clock cannot spin forever. Only those count: a dropped
        // frame returns at once, and counting it would cut the 3 s budget short.
        constexpr int kMaxFrozenReads = static_cast<int>(kFirstFrameTimeout / kReadTimeout);
        int frozen_reads = 0;
        while (frozen_reads < kMaxFrozenReads && clock_.now() < deadline) {
            const auto before = clock_.now();
            if (v4l2_.read_frame(handle, luma, kReadTimeout)) return;
            if (clock_.now() == before) ++frozen_reads;
        }
        throw AlpacaException("iGuider at " + path +
                                  " opened but sent no frames within 3 s. Re-plug it into a USB port on the computer "
                                  "itself (not a hub) and connect again.",
                              AlpacaError::DriverException);
    }

    void stop_and_close() {
        int handle = -1;
        {
            // Publish disconnected and clear state BEFORE the close, so an
            // operation racing it fails at its connection check.
            std::lock_guard<std::mutex> lock(mutex_);
            handle = handle_;
            handle_ = -1;
            reset_session_locked();
            connected_.store(false);
        }
        // Without mutex_ (decision 0020 rule 6, slot rule 10): ends the exposure body and clears the image, the
        // failure and the last exposure; then a worker waiting on a handed frame is released and joined.
        session_.disconnect_and_join();
        drop_handoff();
        stream_.cancel_all_and_join();
        {
            // The worker may have latched a fault between the clear above and the join.
            std::lock_guard<std::mutex> lock(mutex_);
            link_fault_.clear();
        }
        if (handle >= 0) close_quietly(handle);
        ALPACA_LOG_INFO(kLog, "Disconnected");
    }

    // ---- Stream worker (the only V4L2 caller while connected) --------------

    void stream_body(util::OperationContext& ctx, int handle) {
        std::vector<std::uint8_t> luma;
        StreamState s;
        s.last_frame = clock_.now();
        s.change_time = s.last_frame;
        s.frames_since_change = 1;  // connect already took one frame at these settings
        while (ctx.stop_reason() == util::StopReason::None) {
            try {
                if (s.needs_restart) restart_stream(handle, s);
                apply_settings(handle, s);
                if (v4l2_.read_frame(handle, luma, kReadTimeout)) {
                    on_frame(luma, s);
                } else if (clock_.now() - s.last_frame >= kStallTimeout) {
                    latch_link_fault("no frame for " + std::to_string(kStallTimeout.count()) + " s", s);
                    s.needs_restart = true;
                    s.last_frame = clock_.now();  // one restart per stall period
                }
            } catch (const IGuiderDeviceGone& e) {
                lose_link(handle, e.what());
                return;
            } catch (const std::exception& e) {
                latch_link_fault(e.what(), s);
                s.needs_restart = true;
                if (!ctx.wait_for(kRetryInterval)) return;
            }
            if (s.fault_since && clock_.now() - *s.fault_since >= util::kLinkStalenessBound) {
                lose_link(handle, get_link_fault());
                return;
            }
        }
    }

    void restart_stream(int handle, StreamState& s) {
        if (s.restart_logged) {
            ALPACA_LOG_DEBUG(kLog, "Restarting the iGuider stream again");
        } else {
            ALPACA_LOG_INFO(kLog, "Restarting the iGuider stream");
            s.restart_logged = true;
        }
        v4l2_.stop_stream(handle);
        v4l2_.set_control(handle, IGuiderControl::ExposureAbsolute, kIGuiderTicks.front());
        v4l2_.start_stream(handle, kWidth, kHeight);
        s.applied_ticks = kIGuiderTicks.front();
        s.applied_gain = -1;  // write it again once frames flow
        s.frames_since_change = 0;
        s.change_time = clock_.now();
        s.last_frame = s.change_time;
        s.awaiting_first_frame = true;
        s.needs_restart = false;
    }

    void apply_settings(int handle, StreamState& s) {
        if (s.awaiting_first_frame) return;
        std::int32_t ticks = 0;
        std::int32_t gain = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ticks = desired_ticks_;
            gain = gain_to_uvc(gain_);
        }
        if (ticks != s.applied_ticks) {
            v4l2_.set_control(handle, IGuiderControl::ExposureAbsolute, ticks);
            s.applied_ticks = ticks;
            s.frames_since_change = 0;
            s.change_time = clock_.now();
        }
        if (gain != s.applied_gain) {
            v4l2_.set_control(handle, IGuiderControl::Gain, gain);
            s.applied_gain = gain;
            s.frames_since_change = 0;
            s.change_time = clock_.now();
        }
    }

    void on_frame(const std::vector<std::uint8_t>& luma, StreamState& s) {
        const auto arrival = clock_.now();
        s.last_frame = arrival;
        s.awaiting_first_frame = false;
        s.fault_since.reset();
        s.restart_logged = false;
        ++s.frames_since_change;
        clear_link_fault();

        Roi roi;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!frame_serves_request_locked(s, arrival)) return;
            roi = exposure_roi_;
        }

        // read_frame delivers a complete sensor-sized luma plane. StartExposure already checked the immutable crop.
        constexpr util::FrameLayout layout{util::FrameFormat::Mono8, kWidth, kWidth, kHeight};
        const util::FrameWindow window{roi.start_x, roi.start_y, roi.num_x, roi.num_y};
        auto image = std::make_shared<const ImageArray>(
            util::build_frame_image(luma, layout, window, util::FrameEdgeRule::ZeroFill, kLog));
        std::unique_lock<std::mutex> lock(mutex_);
        // Aborted, timed out or replaced by a request this frame does not serve while it was converted.
        if (!frame_serves_request_locked(s, arrival) || exposure_roi_ != roi) return;
        handed_ = std::move(image);
        session_.signal();
        // Wait until the body has published it, so no later frame or getter races the publish. Re-checked on the
        // task clock: a body the watchdog failed before it began never takes the frame.
        while (handed_ && session_.camera_state() == CameraState::Exposing) {
            (void)clock_.wait_for(lock, handoff_cv_, kReadTimeout, [this] { return !handed_; });
        }
    }

    // Caller holds mutex_. Whether a frame that arrived at `arrival`, at the stream's current settings, serves the
    // exposure in flight: the session reads Exposing, the frame has the requested exposure and is past the settle
    // frames, and it integrated wholly after the request: either the controls changed after it and the settle frames
    // have passed, or it arrived a full exposure plus readout after it.
    bool frame_serves_request_locked(const StreamState& s, util::TaskClock::clock::time_point arrival) const {
        if (session_.camera_state() != CameraState::Exposing) return false;
        if (s.applied_ticks != exposure_ticks_ || s.frames_since_change < kSettleFrames) return false;
        const bool settled_after_request = s.change_time >= request_time_;
        const bool long_enough =
            arrival - request_time_ >= seconds_to_duration(exposure_duration_ + kReadoutMarginSeconds);
        return settled_after_request || long_enough;
    }

    void latch_link_fault(const std::string& reason, StreamState& s) {
        if (!s.fault_since) s.fault_since = clock_.now();
        std::lock_guard<std::mutex> lock(mutex_);
        if (link_fault_.empty()) {
            ALPACA_LOG_ERROR(kLog, "iGuider stream fault: " + reason + "; restarting the stream");
        }
        link_fault_ = reason;
    }

    // Decision 0009, point 3: Connected reads false and every member throws
    // NotConnected until the client's Connect; the fault text stays for the
    // management listing until then. The worker closes its own handle (it is
    // the only V4L2 caller); a Disconnect that already took handle_ closes it.
    void lose_link(int handle, const std::string& reason) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (handle_ != handle) return;  // a Disconnect is tearing the session down
            handle_ = -1;
            link_fault_ = reason;
            // Decision 0009 rule 3: stamped once, on the task clock, by the call that latched the loss. Before the
            // latch, so a client that sees Connected false and Connects consumes a stamp that is already there. The
            // stamp's mutex is a leaf.
            link_lost_at_.note(clock_.now());
            link_lost_.store(true);
        }
        ALPACA_LOG_ERROR(kLog, "iGuider link lost: " + reason + "; connect again to resume");
        session_.abort();  // ends the exposure in flight; the next Connect's disconnect_and_join clears the rest
        drop_handoff();
        close_quietly(handle);
    }

    void clear_link_fault() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!link_fault_.empty()) {
            ALPACA_LOG_INFO(kLog, "iGuider stream recovered");
            link_fault_.clear();
        }
    }
};

std::unique_ptr<CameraDriver> create_iguider_camera(int device_number, const std::string& device_path) {
    return create_iguider_camera(device_number, device_path, IGuiderV4L2Wrapper::instance());
}

std::unique_ptr<CameraDriver> create_iguider_camera(int device_number, const std::string& device_path,
                                                    IGuiderV4L2& v4l2, util::TaskClock& clock) {
    return std::make_unique<IGuiderCameraDriver>(device_number, device_path, v4l2, clock);
}

void set_iguider_stream_spawn_for_testing(CameraDriver& camera,
                                          std::function<std::thread(std::function<void()>)> spawn) {
    dynamic_cast<IGuiderCameraDriver&>(camera).set_stream_spawn_for_testing(std::move(spawn));
}

void set_iguider_exposure_spawn_for_testing(CameraDriver& camera,
                                            std::function<std::thread(std::function<void()>)> spawn) {
    dynamic_cast<IGuiderCameraDriver&>(camera).set_exposure_spawn_for_testing(std::move(spawn));
}

CameraState iguider_session_state_for_testing(CameraDriver& camera) {
    return dynamic_cast<IGuiderCameraDriver&>(camera).session_state_for_testing();
}

std::optional<util::TaskClock::clock::time_point> consume_iguider_link_lost_at_for_testing(CameraDriver& camera) {
    return dynamic_cast<IGuiderCameraDriver&>(camera).consume_link_lost_at_for_testing();
}

}  // namespace alpacacore::vendor::ioptron
