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
#include <alpacacore/util/thermal_reading.h>
#include <alpacacore/util/version_format.h>
#include <alpacacore/vendor/touptek/touptek_camera_driver.h>
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "camera_by_serial.h"
#include "camera_identity_text.h"

namespace alpacacore::vendor::touptek {

namespace {

// FourCC codes reported by Toupcam_get_RawFormat. Bayer layouts here are for
// the raw sensor (not the output after any rotation/flip).
constexpr unsigned kFourCC_RGGB = 0x42474752; // 'R','G','G','B'
constexpr unsigned kFourCC_BGGR = 0x52474742; // 'B','G','G','R'
constexpr unsigned kFourCC_GRBG = 0x47425247; // 'G','R','B','G'
constexpr unsigned kFourCC_GBRG = 0x47524247; // 'G','B','R','G'
constexpr unsigned kFourCC_YYYY = 0x59595959; // mono

// The frame-request texts (#2261) in ToupTek's words (Altair rides them).
constexpr util::CameraRequestTexts kRequestTexts = [] {
    util::CameraRequestTexts texts;
    texts.duration_invalid = "Exposure duration must be non-negative";
    texts.frame_start_off_sensor = "ROI extends beyond sensor bounds";
    return texts;
}();
static_assert(util::all_texts_set(kRequestTexts), "every frame-request text is set");

ToupBayerPattern four_cc_to_bayer(unsigned four_cc) {
    switch (four_cc) {
    case kFourCC_RGGB: return ToupBayerPattern::RG;
    case kFourCC_BGGR: return ToupBayerPattern::BG;
    case kFourCC_GRBG: return ToupBayerPattern::GR;
    case kFourCC_GBRG: return ToupBayerPattern::GB;
    default:           return ToupBayerPattern::None;
    }
}

std::pair<int, int> bayer_offsets(ToupBayerPattern pattern) {
    switch (pattern) {
    case ToupBayerPattern::RG: return {0, 0};
    case ToupBayerPattern::BG: return {1, 1};
    case ToupBayerPattern::GR: return {1, 0};
    case ToupBayerPattern::GB: return {0, 1};
    default:                   return {0, 0};
    }
}

// Toupcam_get_ProductionDate writes YYYYMMDD; shown as YYYY-MM-DD. Anything
// else is shown as the SDK wrote it.
std::string format_production_date(const std::string& date) {
    if (date.size() == 8 && std::all_of(date.begin(), date.end(), [](char c) { return c >= '0' && c <= '9'; })) {
        return date.substr(0, 4) + "-" + date.substr(4, 2) + "-" + date.substr(6, 2);
    }
    return date;
}

// The web UI's one Firmware string (issue #1997): the firmware version, then the
// hardware version, FPGA version and production date in parentheses. A value
// the model does not report (empty) is left out; empty when none is reported.
std::string compose_firmware(const std::string& firmware, const std::string& hardware, const std::string& fpga,
                             const std::string& production_date) {
    std::string details;
    const auto add = [&details](const std::string& label, const std::string& value) {
        if (value.empty()) return;
        if (!details.empty()) details += ", ";
        details += label + " " + value;
    };
    add("hardware", hardware);
    add("FPGA", fpga);
    add("production date", production_date.empty() ? production_date : format_production_date(production_date));
    if (firmware.empty()) return details;
    if (details.empty()) return firmware;
    return firmware + " (" + details + ")";
}

// The SDK (library) version for the web UI, read once: Toupcam_Version() is a
// static string, so it is known before any connect. "unknown" is no version.
std::optional<std::string> read_sdk_version(ToupTekSDK& sdk) {
    std::string version;
    try {
        version = sdk.get_sdk_version();
    } catch (const std::exception&) {
        return std::nullopt;
    }
    if (version.empty() || version == "unknown") {
        return std::nullopt;
    }
    return util::normalize_dotted_version(version);
}

} // namespace

// final: the destructor's #1995 test drives a StartExposure while ~ToupTekCameraDriver
// runs, which is well defined only while this is the most-derived class.
class ToupTekCameraDriver final : public CameraDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    ToupTekCameraDriver(int device_number, ToupCameraBinding binding, ToupTekSDK& sdk, ToupCameraBranding branding,
                        util::TaskClock& clock)
        : AsyncConnectable(branding.label),
          branding_(std::move(branding)),
          sdk_(sdk),
          clock_(clock),
          device_number_(device_number),
          binding_(std::move(binding)),
          handle_(nullptr),
          camera_info_(),
          camera_info_valid_(false),
          serial_number_(),
          sdk_version_(read_sdk_version(sdk)),
          bin_(1),
          start_x_(0),
          start_y_(0),
          num_x_(0),
          num_y_(0),
          stream_clean_(false),
          pulse_guiding_(false),
          session_(branding_.label, clock_, kWatchdogMargin) {
        seams_.pulse_spawn.bind(pulse_slot_);
        // May fail while another device, or this entry's old driver, holds it: the connect claims again or refuses.
        if (binding_.claims && !binding_.serial.empty()) (void)binding_.claims->claim(this, binding_.serial);
        preload_camera_info();
    }

    ~ToupTekCameraDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        // The SDK stop first, then the join: the body must be gone before the camera closes (decision 0020 rule 5).
        session_.set_stopping(true);  // the broken frame wait is not kept as a failure
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closing_ = true;
            stop_unclean_stream_locked();
        }
        seams_.disconnect_gap.run_noexcept();  // test seam: the window closing_ guards
        session_.disconnect_and_join();
        stop_thermal_poller();
        pulse_slot_.cancel_all_and_join();
        if (link_.is_open() || !link_.reason().empty()) {
            try {
                // Qualified: virtual dispatch is gone in a destructor anyway;
                // saying so explicitly keeps clang-analyzer's VirtualCall happy.
                ToupTekCameraDriver::set_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(branding_.label, "Error during destruction: " + std::string(e.what()));
            }
        }
        if (binding_.claims) binding_.claims->release(this);
    }

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!camera_info_.name.empty()) {
            return util::branded_name(branding_.label, camera_info_.name);
        }
        return branding_.label + " Camera";
    }

    DeviceType get_device_type() const override { return DeviceType::Camera; }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!serial_number_.empty()) {
            return branding_.unique_id_prefix + "_SN_" + serial_number_;
        }
        return branding_.unique_id_prefix + "_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return branding_.label + " Camera Driver"; }
    std::string get_driver_info() const override { return "AlpacaCore " + branding_.label + " Camera Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 4; }  // ICameraV4 (Platform 7)

    // The camera's own firmware, with its hardware and FPGA versions and its
    // production date, for the web UI only (never DriverInfo; issue #1997). Read
    // at connect and cleared at disconnect, so it is empty (no firmware) while
    // disconnected; served from firmware_mutex_, never the SDK.
    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_.empty()) {
            return std::nullopt;
        }
        return firmware_;
    }

    // The SDK (library) version, for the web UI only, read once when the driver
    // is built, so the getter makes no SDK call (e.g. "60.31488.20260519").
    std::optional<std::string> get_device_sdk_version() const override { return sdk_version_; }

    // Lock-free: one atomic load of the link word (check_docs_drift.py classifies get_connected() by its body).
    bool get_connected() const override { return util::LinkEpoch::is_open(link_.load()); }

    // Decision 0009 rule 5: the loss reason, kept until the next Connect or Disconnect.
    std::string get_link_fault() const override { return link_.reason(); }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_.consume_lost_at();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // A disconnect during an in-flight connect is recorded BEFORE the
        // transition lock is taken: the connect task holds that lock across the
        // SDK open, so recording after it would block until the connect is over.
        // A recorded disconnect on a connect that completes is honoured by the
        // task tail (deferred disconnect), so it still wins.
        if (!connected && record_disconnect_if_connect_in_flight(link_.is_open())) {
            return;
        }
        // transition_mutex_ spans the whole connect/disconnect and is taken by
        // no getter, so mutex_ stays free during the SDK open (decision 0016
        // item 4). The link opens, a Disconnect closes it, and the handle and the
        // identity change, only inside this lock (a loss closes the link from any
        // thread, but never opens it); mutex_ is taken just to publish them, or to
        // clear the link and the handle (the identity stays for the getters).
        // transition_mutex_ also serialises the thermal poller's start (connect
        // path, below) against its stop (disconnect path).
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        // A lost link (decision 0009 rule 4): a Disconnect still tears down, and a Connect tears down what the loss
        // left (a failed body, the poller, the handle the poller had not closed yet) before it relinks.
        // Under transition_mutex_ a link only goes from open to lost, so is_open() is read first: once it reads
        // closed, the reason read after it is final.
        bool open = link_.is_open();
        bool lost = !open && !link_.reason().empty();
        if (!connected || lost) {
            // Stop the SDK exposure, then join the body, BEFORE taking mutex_ and
            // closing the handle: the body pulls its frame on a raw handle snapshot,
            // so closing under it is a use-after-close (decision 0020 rule 5).
            // disconnect_and_join() wakes the body's frame wait; a body failure the
            // stop causes is dropped, not kept. closing_, set with the stop, is what refuses a StartExposure that
            // passed its connection check before disconnect_and_join() closes the
            // session: it raises NotConnected and runs no body. The join runs
            // without mutex_ (the body takes mutex_).
            session_.set_stopping(true);
            {
                std::lock_guard<std::mutex> lock(mutex_);
                closing_ = true;  // set with the stop: no StartExposure parks a body after it
                if (stop_unclean_stream_locked()) {
                    format_dirty_ = true;
                    roi_dirty_ = true;
                }
            }
            seams_.disconnect_gap();  // test seam: the window closing_ guards
            session_.disconnect_and_join();
            // The poller takes mutex_ on every tick, so stop and join its slot
            // out here too -- before mutex_ is taken and the handle closed.
            stop_thermal_poller();
            if (!connected) {
                // A loss during the teardown (the SDK event, the poller's last read) is not a redundant Disconnect:
                // it still closes the handle and drops the reason (decision 0009 rule 5).
                open = link_.is_open();
                lost = !open && !link_.reason().empty();
            }
        }
        // Base gates BEFORE the idempotency check: a connect must honor a newer
        // pending disconnect by staying down. Both read the snapshot above: a Connect that found the link open
        // stays a no-op if a loss lands now, and the poller or the next call closes it (no teardown ran here).
        if (connected && consume_pending_disconnect(open)) {
            return;  // the task's tail runs the Disconnect, which clears closing_ and closes a lost link's handle
        }
        if (connected == open && (connected || !lost)) {
            // Connect/disconnect are idempotent (ASCOM): a redundant call while
            // already in the requested state is a no-op. A redundant Connect must
            // NOT reset exposure state — the Platform-7 `connect` endpoint calls
            // connect() unconditionally (no !get_connected() guard, unlike the
            // legacy Connected=true PUT), so wiping here would abort an in-flight
            // exposure (CameraState flips to Idle mid-frame, and a concurrent
            // set_gain/set_readout_mode could then pass ensure_not_exposing and
            // write registers into the live frame) or discard a just-completed image
            // (ImageReady/LastExposure cleared, frame unretrievable). Matches
            // the QHY driver, which already returns here without resetting.
            // A redundant Disconnect set closing_ above and skips the
            // reset_connection_state_locked() that clears it, so clear it here.
            if (!connected) {
                std::lock_guard<std::mutex> lock(mutex_);
                closing_ = false;
            }
            return;
        }

        auto& sdk = sdk_;

        if (connected) {
            // A relink after a loss: close the dead handle, then a new epoch (the reason cleared, the loss stamp
            // consumed). A call that captured the lost link cannot drop the new one.
            if (lost) {
                close_held_handle();
            }
            (void)link_.begin_connect();
            removed_event_ = false;  // any earlier handle is closed: only this open's events count
            // Enumerate and resolve the target camera.
            auto cameras = sdk.enumerate_cameras();
            ALPACA_LOG_INFO(branding_.label, "SDK version: " + sdk_version_.value_or("unknown"));
            // Opened, and known to be this entry's camera, before the first write to it.
            const OpenedToupCamera opened = open_bound_camera(cameras);
            HToupcam handle = opened.handle;
            // The identity is built in locals and published under mutex_ at the
            // end, so no getter sees a half-configured camera (item 3).
            ToupCameraInfo info = cameras[opened.slot];
            ALPACA_LOG_INFO(branding_.label, "Opened camera " + describe_toup_camera(cameras, opened.slot));

            // Configure: disable auto-exposure, enable RAW output, select
            // 16-bit bitdepth when the sensor supports it, and arm software
            // trigger mode before starting pull-mode streaming.
            try {
                sdk.put_auto_exposure(handle, false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(branding_.label, "put_AutoExpoEnable failed: " + std::string(e.what()));
            }

            try {
                sdk.put_raw(handle, 1);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(branding_.label, "put_Option(RAW) failed: " + std::string(e.what()));
            }

            if (info.bit_depth_max > 8) {
                try {
                    sdk.put_bitdepth(handle, 1);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN(branding_.label, "put_Option(BITDEPTH=1) failed: " + std::string(e.what()));
                }
            }

            // Everything from here until the link is published open must release the
            // freshly opened handle on failure: the destructor only closes when
            // the link is open or lost, so an unguarded throw (put_trigger_mode,
            // get_firmware_version, start_pull_mode all propagate) would leak the SDK
            // open — the ref-counted open never balances — and hand a stale handle to
            // the next reconnect. Guard the whole post-open configuration in one try.
            std::string firmware;
            std::string hardware;
            std::string fpga;
            std::string production_date;
            std::optional<bool> cooler_on;
            std::optional<int> cooler_target;
            try {
                sdk.put_trigger_mode(handle, 1);  // software trigger

                // Refresh frame dimensions and Bayer pattern from the open camera.
                int width = 0;
                int height = 0;
                try {
                    sdk.get_size(handle, width, height);
                } catch (const std::exception& e) {
                    // Best-effort: keep the preloaded sensor size on failure.
                    ALPACA_LOG_DEBUG(branding_.label, "get_Size failed: " + std::string(e.what()));
                }
                if (width > 0 && height > 0) {
                    info.max_width = width;
                    info.max_height = height;
                }

                try {
                    unsigned four_cc = 0;
                    unsigned bpp = 0;
                    sdk.get_raw_format(handle, four_cc, bpp);
                    if (four_cc == kFourCC_YYYY || (info.flags & 0x10) /* FLAG_MONO */) {
                        info.is_color = false;
                        info.bayer = ToupBayerPattern::None;
                    } else {
                        info.is_color = true;
                        info.bayer = four_cc_to_bayer(four_cc);
                    }
                    if (bpp > 0) {
                        info.bit_depth_max = static_cast<int>(bpp);
                    }
                } catch (const std::exception& e) {
                    // Best-effort: keep the preloaded colour/format info on failure.
                    ALPACA_LOG_DEBUG(branding_.label, "get_RawFormat failed: " + std::string(e.what()));
                }

                try {
                    float px = 0.0f;
                    float py = 0.0f;
                    sdk.get_pixel_size(handle, 0xffffffffu, px, py);
                    if (px > 0.0f) info.pixel_size_um_x = px;
                    if (py > 0.0f) info.pixel_size_um_y = py;
                } catch (const std::exception& e) {
                    // Best-effort: keep the preloaded pixel size on failure.
                    ALPACA_LOG_DEBUG(branding_.label, "get_PixelSize failed: " + std::string(e.what()));
                }

                firmware = sdk.get_firmware_version(handle);
                // Shown beside the firmware in the web UI only (issue #1997); a
                // model that cannot answer one leaves it out, and never fails the
                // connect over it.
                const auto best_effort = [&](const char* what, auto read) -> decltype(read()) {
                    try {
                        return read();
                    } catch (const std::exception& e) {
                        ALPACA_LOG_DEBUG(branding_.label, std::string(what) + " failed: " + e.what());
                        return {};
                    }
                };
                hardware = best_effort("get_HwVersion", [&] { return sdk.get_hw_version(handle); });
                fpga = best_effort("get_FpgaVersion", [&] { return sdk.get_fpga_version(handle); });
                production_date = best_effort("get_ProductionDate", [&] { return sdk.get_production_date(handle); });
                // What CoolerOn and SetCCDTemperature answer during an exposure (cooler_read).
                if (info.supports_cooler) {
                    cooler_on =
                        best_effort("get_Option(TEC)", [&] { return std::optional(sdk.get_tec_enable(handle)); });
                }
                if (info.supports_tec_onoff) {
                    cooler_target = best_effort("get_Option(TECTARGET)",
                                                [&] { return std::optional(sdk.get_tec_target_deciC(handle)); });
                }

                sdk.start_pull_mode(handle, &ToupTekCameraDriver::on_event_static, this);
            } catch (const AlpacaException&) {
                abandon_open(handle);
                throw;
            } catch (const std::exception& e) {
                abandon_open(handle);
                throw AlpacaException("Failed to configure " + branding_.label + " camera: " + e.what(),
                                      AlpacaError::DriverException);
            }

            {
                // Its own independent leaf lock, taken with only transition_mutex_
                // held and never nested under mutex_: a configureddevices poll does
                // not wait behind mutex_ (driver lifecycle instructions).
                // Published before Connected goes true below, so no poll sees a
                // connected camera without its Firmware row.
                std::lock_guard<std::mutex> lock(firmware_mutex_);
                firmware_ = compose_firmware(firmware, hardware, fpga, production_date);
            }
            const std::string camera_name = info.name;
            {
                // Publish under mutex_ (the short state lock) only now: identity,
                // limits and the handle appear together.
                std::lock_guard<std::mutex> lock(mutex_);
                camera_info_ = std::move(info);
                camera_info_valid_ = true;
                serial_number_ = opened.serial;
                handle_ = handle;
                bin_ = 1;
                start_x_ = 0;
                start_y_ = 0;
                // Even sensor size (see set_bin_locked / start_exposure): at bin 1
                // this only differs from the raw size on an odd-dimension sensor.
                num_x_ = camera_info_.max_width & ~1;
                num_y_ = camera_info_.max_height & ~1;
                // The first exposure writes both: the camera keeps the last session's binning and ROI while the
                // thermal switch holds the shared handle open, and what a new open resets is not documented.
                roi_dirty_ = true;
                format_dirty_ = true;
                reset_connection_state_locked();
                cooler_on_.value = cooler_on;
                cooler_target_.value = cooler_target;
                // start_pull_mode above established a reusable stream. A client
                // may send AbortExposure while no exposure is active (PHD2 does
                // this when Loop stops); that must not tear this stream down.
                stream_clean_ = true;
                // The disconnect closed the session (decision 0020 rule 8).
                session_.open();
                link_.publish_open();
                if (removed_event_) {
                    note_removed_event();  // the camera left while it was being opened; the poller closes the handle
                }
            }
            // Started with mutex_ released (never joined here -- see the top of
            // this function); its first tick primes the caches before the
            // client's first DeviceState poll.
            start_thermal_poller();
            remember_camera(opened.serial, camera_name);
            return;
        }

        // Disconnecting. Clear state under mutex_ (and readout_mutex_, after it),
        // then release mutex_ and close the handle outside it, still under
        // readout_mutex_ and transition_mutex_ (decision 0016 items 4 and 6): any
        // in-flight get/set_readout_mode / set_gain / set_offset -- which run
        // under readout_mutex_ with a handle snapshot -- has completed before
        // Toupcam_Close. A getter does not wait for the SDK close itself, but can
        // still wait behind a concurrent ReadoutMode read, which holds mutex_ while it
        // waits on readout_mutex_ (decision 0016 item 6). The exposure body is
        // already joined (disconnect_and_join() above), which also cleared the
        // image, the kept failure and LastExposure*.
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (link_.is_open()) send_held_cooler_writes_locked();
        }
        close_held_handle();
    }

    // Opens the camera this entry means. Under transition_mutex_, mutex_ free; the caller owns the returned open.
    OpenedToupCamera open_bound_camera(const std::vector<ToupCameraInfo>& cameras) {
        if (!binding_.serial.empty()) {
            if (binding_.claims && !binding_.claims->claim(this, binding_.serial)) refuse_claimed(binding_.serial);
            return open_toup_camera_by_serial(
                sdk_, cameras, {binding_.serial, binding_.camera_name, binding_.camera_index}, branding_.label);
        }
        if (cameras.empty()) {
            throw AlpacaException("No " + branding_.label + " cameras detected", AlpacaError::NotConnected);
        }
        const std::optional<std::size_t> slot = slot_by_index(cameras);
        if (!slot) {
            throw AlpacaException("Camera index out of range", AlpacaError::InvalidValue);
        }
        HToupcam handle = sdk_.open_camera_by_id(cameras[*slot].id);
        try {
            const std::string serial = sdk_.get_serial_number(handle);
            // Before any write: the open is shared, so it can be the one another camera device is exposing on.
            if (binding_.claims && toup_serial_names_a_camera(serial) && !binding_.claims->claim(this, serial)) {
                refuse_claimed(serial);
            }
            return {*slot, handle, serial};
        } catch (...) {
            abandon_open(handle);
            throw;
        }
    }

    [[noreturn]] void refuse_claimed(const std::string& serial) const {
        throw AlpacaException("The " + branding_.label + " camera with serial number " + serial +
                                  " is already used by another camera device. The camera order may have changed: set "
                                  "this device's camera index or serial number to its own camera.",
                              AlpacaError::NotConnected);
    }

    // A connect that failed after its open: the camera is closed, and one this entry is not bound to is free again.
    void abandon_open(HToupcam handle) {
        if (binding_.claims && binding_.serial.empty()) binding_.claims->release(this);
        sdk_.close_camera(handle);
    }

    // The listing position cameraIndex selects, if it is in range.
    std::optional<std::size_t> slot_by_index(const std::vector<ToupCameraInfo>& cameras) const {
        if (binding_.camera_index < 0 || binding_.camera_index >= static_cast<int>(cameras.size())) {
            return std::nullopt;
        }
        return static_cast<std::size_t>(binding_.camera_index);
    }

    // After a successful connect: every later connect opens this camera and no other (issue #4124), and the config
    // entry stores it. Under transition_mutex_, mutex_ free. A failed save never fails the connect; the next connect
    // tries it again.
    void remember_camera(const std::string& serial, const std::string& name) {
        if (!toup_serial_names_a_camera(serial)) return;  // stays bound by index
        const std::string stored_name = toup_camera_name_valid(name) ? name : std::string();
        if (binding_.serial != serial || binding_.camera_name != stored_name) identity_unsaved_ = true;
        binding_.serial = serial;
        binding_.camera_name = stored_name;
        if (!identity_unsaved_ || !binding_.on_identity_learned) return;
        try {
            binding_.on_identity_learned(serial, stored_name);
            identity_unsaved_ = false;
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN(branding_.label, "Could not store the camera's serial number: " + std::string(e.what()));
        }
    }

    // Clears the connection state, ends the link (the loss stamp stays for the next Connect, decision 0009
    // Alternative E) and closes the handle. Under transition_mutex_, the exposure body already joined.
    void close_held_handle() {
        {
            std::lock_guard<std::mutex> lock(firmware_mutex_);
            firmware_.clear();
        }
        std::unique_lock<std::mutex> state_lock(mutex_);
        std::lock_guard<std::mutex> rlock(readout_mutex_);
        HToupcam handle = std::exchange(handle_, nullptr);
        // camera_info_ stays: no getter asks the SDK for it again, which a second
        // ToupTek device's open can hold (decision 0016 rule 1); connect overwrites it.
        serial_number_.clear();
        reset_connection_state_locked();
        link_.begin_disconnect();
        state_lock.unlock();
        close_handle(handle);
    }

    void close_handle(HToupcam handle) {
        if (handle) {
            try {
                sdk_.stop(handle);
            } catch (const std::exception& e) {
                ALPACA_LOG_DEBUG(branding_.label, "Stop before close failed: " + std::string(e.what()));
            }
            sdk_.close_camera(handle);
        }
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
        ensure_connected();
        return bin_;
    }
    void set_bin_x(int bin_x) override { set_bin_locked(bin_x); }
    int get_bin_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return bin_;
    }
    void set_bin_y(int bin_y) override { set_bin_locked(bin_y); }

    CameraState get_camera_state() const override {
        ensure_connected();
        return session_.camera_state();  // the session applies the watchdog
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
    bool get_can_fast_readout() const override { return false; }
    bool get_can_get_cooler_power() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_info_valid_ && camera_info_.supports_cooler;
    }
    bool get_can_pulse_guide() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_info_valid_ && camera_info_.supports_pulse_guide;
    }
    bool get_can_set_ccd_temperature() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return camera_info_valid_ && camera_info_.supports_tec_onoff;
    }
    bool get_can_stop_exposure() const override {
        // StopExposure would have to hand back the frame acquired so far, but Toupcam_Stop ends the stream without a
        // frame event, so a triggered frame cannot be ended early and kept (#4188). AbortExposure discards it.
        return false;
    }

    // Toupcam_get_Temperature and the TEC get_Option reads are synchronous USB
    // control transfers (~50-70 ms each on an SBC). DeviceState reads
    // CCDTemperature and CoolerPower in one call (HeatSinkTemperature throws, #3375),
    // so served live that is ~0.12 s against a 0.1 s fast-response target -- and ConformU
    // times the FIRST DeviceState after connect, so an on-demand cache cannot
    // help. A background poller (thermal_poll_loop) refreshes the readings every
    // kThermalPollInterval; the getters serve the cached value while it is
    // younger than kThermalCacheMaxAge and fall back to a live read otherwise
    // (during an exposure: cache_serves_locked).
    double get_ccd_temperature() const override {
        ensure_connected();
        auto& sdk = sdk_;
        std::lock_guard<std::mutex> lock(mutex_);
        refuse_thermal_read_while_closing_locked();
        return with_handle_locked([&](HToupcam h) {
            if (!cache_serves_locked(temperature_cache_valid_, temperature_cache_time_, "CCDTemperature")) {
                read_temperature_locked(h, sdk);
            }
            return temperature_cache_c_;
        });
    }

    bool get_cooler_on() const override {
        ensure_connected();
        require_cooler();
        return cooler_read(cooler_on_, "CoolerOn", [this](HToupcam h) { return sdk_.get_tec_enable(h); });
    }
    void set_cooler_on(bool cooler_on) override {
        ensure_connected();
        require_cooler();
        cooler_write(cooler_on_, cooler_on, [this](HToupcam h, bool on) { sdk_.put_tec_enable(h, on); });
    }
    double get_cooler_power() const override {
        ensure_connected();
        require_cooler();
        auto& sdk = sdk_;
        // Both reads under one with_handle so they come from the same open.
        // Served from the thermal poller's cache when fresh (see
        // get_ccd_temperature); TEC_VOLTAGE_MAX is a per-model constant read
        // once per connection. A failed live read propagates (issue #3377).
        int v = 0;
        int vmax = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            refuse_thermal_read_while_closing_locked();
            with_handle_locked([&](HToupcam h) {
                if (cooler_on_.value == false) return;  // ICameraV4: zero while CoolerOn is false
                if (!cache_serves_locked(tec_cache_valid_, tec_cache_time_, "CoolerPower")) {
                    read_tec_voltage_locked(h, sdk);
                }
                v = tec_voltage_deciV_;
                vmax = tec_voltage_max_deciV_;
            });
        }
        if (vmax <= 0) return 0.0;
        double pct = (static_cast<double>(v) / static_cast<double>(vmax)) * 100.0;
        if (pct < 0.0) pct = 0.0;
        if (pct > 100.0) pct = 100.0;
        return pct;
    }

    double get_electrons_per_adu() const override {
        ensure_connected();
        // The ToupTek SDK exposes no e-/ADU, so there is no honest value (issue #1277).
        throw AlpacaException("ElectronsPerADU is not available for " + branding_.label + " cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    double get_exposure_max() const override {
        ensure_connected();
        auto& sdk = sdk_;
        auto r = with_handle([&](HToupcam h) { return sdk.get_exposure_range(h); });
        return static_cast<double>(r.max_us) / 1'000'000.0;
    }
    double get_exposure_min() const override {
        ensure_connected();
        auto& sdk = sdk_;
        auto r = with_handle([&](HToupcam h) { return sdk.get_exposure_range(h); });
        return static_cast<double>(r.min_us) / 1'000'000.0;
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
        // The SDK exposes no full-well figure (only the High Full Well mode switch); the ADU saturation is not
        // electrons, so there is no honest value (issue #1277).
        throw AlpacaException("FullWellCapacity is not available for " + branding_.label + " cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    int get_gain() const override {
        ensure_connected();
        auto& sdk = sdk_;
        return static_cast<int>(with_handle([&](HToupcam h) { return sdk.get_gain(h); }));
    }
    void set_gain(int gain) override {
        ensure_connected();
        auto& sdk = sdk_;
        // Read the valid range, range-check, and write the register under mutex_ +
        // readout_mutex_ held together (same fix as set_offset). The range was
        // previously read OUTSIDE readout_mutex_, so a concurrent reconnect to a
        // different model (different gain range) could stale the bound between the
        // check and the write. Holding both locks also makes the exposure check
        // atomic with the write, and reads handle_ directly under the lock rather
        // than a pre-lock snapshot. Lock order mutex_ -> readout_mutex_ -> SDK.
        std::lock_guard<std::mutex> lock(mutex_);
        std::lock_guard<std::mutex> rlock(readout_mutex_);
        with_handle_locked([&](HToupcam h) {
            auto range = sdk.get_gain_range(h);
            if (gain < range.min || gain > range.max) {
                throw AlpacaException("Gain out of range", AlpacaError::InvalidValue);
            }
            ensure_not_exposing();
            sdk.put_gain(h, static_cast<unsigned short>(gain));
        });
    }
    int get_gain_max() const override {
        ensure_connected();
        auto& sdk = sdk_;
        return static_cast<int>(with_handle([&](HToupcam h) { return sdk.get_gain_range(h).max; }));
    }
    int get_gain_min() const override {
        ensure_connected();
        auto& sdk = sdk_;
        return static_cast<int>(with_handle([&](HToupcam h) { return sdk.get_gain_range(h).min; }));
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
        // Toupcam_get_Temperature is the sensor, not a heat-sink or ambient reading (#3375).
        throw AlpacaException("HeatSinkTemperature is not available for " + branding_.label + " cameras",
                              AlpacaError::PropertyNotImplemented);
    }

    ImageArray get_image_array() const override {
        std::shared_ptr<const ImageArray> image;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected();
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
        return session_.image_ready();
    }

    // A failed read is never "finished" (issue #3835): a client waiting for the pulse would move on while the camera
    // may still be pulsing. A lost link raises NotConnected with the loss reason, any other failure the SDK's error.
    bool get_is_pulse_guiding() const override {
        ensure_connected();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ensure_connected();
            if (!camera_info_valid_ || !camera_info_.supports_pulse_guide) {
                throw AlpacaException("Pulse guide not supported", AlpacaError::PropertyNotImplemented);
            }
        }
        if (!pulse_guiding_.load()) return false;
        try {
            // The flag is cleared under the mutex_ hold of the read: a PulseGuide sends its pulse under mutex_ before
            // it sets the flag, so an answer about the pulse before never clears the flag of the next one.
            const bool guiding = with_handle([&](HToupcam h) {
                const bool running = sdk_.is_guiding(h);
                if (!running) pulse_guiding_.store(false);
                return running;
            });
            seams_.guiding_read();  // test seam: the next PulseGuide lands here
            return guiding;
        } catch (const std::exception& e) {
            if (util::is_link_loss(e)) throw;
            throw AlpacaException(std::string("IsPulseGuiding read failed: ") + e.what(), AlpacaError::DriverException);
        }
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
        if (!camera_info_valid_ || camera_info_.bit_depth_max <= 0) return 0;
        return static_cast<int>((1ULL << camera_info_.bit_depth_max) - 1ULL);
    }

    int get_max_bin_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        if (camera_info_.supported_bins.empty()) return 1;
        return *std::max_element(camera_info_.supported_bins.begin(),
                                 camera_info_.supported_bins.end());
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

    // ASCOM Offset maps to the ToupTek black level (TOUPCAM_OPTION_BLACKLEVEL),
    // available on cameras that report TOUPCAM_FLAG_BLACKLEVEL (e.g. the ATR2600M
    // / IMX571). Cameras without it throw PropertyNotImplemented, as before.
    int get_offset() const override {
        ensure_connected();
        auto& sdk = sdk_;
        return with_handle([&](HToupcam h) {
            ensure_blacklevel_supported_locked();  // same mutex_ hold as the read
            return sdk.get_blacklevel(h);
        });
    }
    void set_offset(int offset) override {
        auto& sdk = sdk_;
        // Compute the max bound (which scales with the live bit depth), range-check,
        // and write the register under mutex_ + readout_mutex_ held together. The
        // bound was previously computed OUTSIDE readout_mutex_, so a concurrent
        // reconnect that changed the bit depth between the check and the write left
        // the accepted bound stale (spurious SDK DriverException). Holding both locks
        // also makes the exposure check atomic with the write (start_exposure
        // reserves its start under mutex_). Lock order mutex_ ->
        // readout_mutex_ -> SDK, so the bound is read from handle_ directly, not via
        // offset_max_value() (which would re-take mutex_).
        std::lock_guard<std::mutex> lock(mutex_);
        std::lock_guard<std::mutex> rlock(readout_mutex_);
        with_handle_locked([&](HToupcam h) {
            ensure_blacklevel_supported_locked();  // same mutex_ hold as the write
            const int max = sdk.get_blacklevel_max(h, camera_info_.bit_depth_max);
            if (offset < 0 || offset > max) {
                throw AlpacaException("Offset out of range", AlpacaError::InvalidValue);
            }
            ensure_not_exposing();
            sdk.put_blacklevel(h, offset);
        });
    }
    int get_offset_max() const override {
        ensure_connected();
        return offset_max_value();  // support checked inside, under the same lock
    }
    int get_offset_min() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        ensure_blacklevel_supported_locked();
        return 0;  // TOUPCAM_BLACKLEVEL_MIN
    }
    std::vector<std::string> get_offsets() const override {
        ensure_connected();
        // Integer offset mode (OffsetMin/OffsetMax), so the named-offsets list is
        // deliberately not implemented, matching the other camera drivers.
        throw AlpacaException("Offset descriptions not supported",
                              AlpacaError::PropertyNotImplemented);
    }

    double get_percent_completed() const override {
        ensure_connected();
        return session_.percent_completed();  // from the trigger, on the task clock
    }

    double get_pixel_size_x() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return camera_info_valid_ ? camera_info_.pixel_size_um_x : 0.0;
    }
    double get_pixel_size_y() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        return camera_info_valid_ ? camera_info_.pixel_size_um_y : 0.0;
    }

    // ASCOM ReadoutModes fold the ToupTek conversion-gain (HCG/LCG/HDR) and High
    // Full Well hardware modes into one flat, NINA-friendly dropdown. Each mode
    // fully specifies the state it applies on both axes, so reads round-trip to a
    // stable index. Cameras with neither capability keep the single "Normal"
    // mode and behave exactly as before. See readout_mode_specs_locked().
    int get_readout_mode() const override {
        ensure_connected();  // ASCOM: properties throw NotConnected when
                             // disconnected — even the single-mode early return
                             // below must not short-circuit that (matches the setter)
        auto& sdk = sdk_;
        std::vector<ReadoutModeSpec> specs;
        int cur_cg = 0;
        bool cur_hfw = false;
        {
            // Derive the mode list, the capability flags (which axes exist), AND
            // read both SDK registers under mutex_ + readout_mutex_ held together,
            // so all come from ONE connection: a disconnect (or disconnect+reconnect
            // to a different model) cannot leave a pre-lock specs snapshot paired
            // with register reads from the new handle. This mirrors set_readout_mode,
            // which likewise derives its spec via readout_mode_specs_locked() under
            // the same locks. readout_mutex_ also makes the two register reads atomic
            // w.r.t. set_readout_mode's two-step CG+HFW apply.
            std::lock_guard<std::mutex> lock(mutex_);
            std::lock_guard<std::mutex> rlock(readout_mutex_);
            specs = readout_mode_specs_locked();
            const bool has_cg = camera_info_valid_ && camera_info_.supports_cg;
            const bool has_hfw = camera_info_valid_ && camera_info_.supports_high_fullwell;
            // Normal-only camera: neither axis exists, so no SDK register read is
            // issued (cur_cg/cur_hfw stay at their defaults) — the size==1 shortcut
            // below then reports mode 0 without a wasted round-trip.
            with_handle_locked([&](HToupcam h) {
                cur_cg = has_cg ? sdk.get_cg(h) : 0;
                cur_hfw = has_hfw && sdk.get_high_fullwell(h) != 0;
            });
        }
        if (specs.size() == 1) {
            return 0;  // Only "Normal".
        }
        for (std::size_t i = 0; i < specs.size(); ++i) {
            const auto& s = specs[i];
            if ((!s.set_cg || s.cg == cur_cg) && (!s.set_hfw || s.hfw == cur_hfw)) {
                return static_cast<int>(i);
            }
        }
        // Current CG/HFW register combination isn't one our specs enumerate (each
        // spec fully determines both axes, so this should be unreachable unless
        // the camera powers up in an undocumented mode). Log it so a real
        // occurrence is observable instead of silently reporting mode 0.
        ALPACA_LOG_WARN(branding_.label, "Readout mode registers (CG=" + std::to_string(cur_cg) + ", HFW=" +
                                             (cur_hfw ? "1" : "0") + ") match no enumerated mode; reporting mode 0");
        return 0;
    }
    void set_readout_mode(int mode) override {
        auto& sdk = sdk_;
        // Derive the spec, validate the handle, and apply the CG/HFW writes with
        // mutex_ + readout_mutex_ held together, reading handle_ AND the mode list
        // from ONE connection snapshot (both off camera_info_/handle_ under mutex_).
        // This matches get_readout_mode, which likewise re-derives capabilities
        // under both locks, so a disconnect+reconnect to a different model cannot
        // pair an old model's CG/HFW spec with the new handle. readout_mutex_ keeps
        // the two-axis apply atomic w.r.t. get_readout_mode's paired reads, and the
        // exposure check under it closes the TOCTOU where an exposure could begin
        // between the check and the writes. Lock order mutex_ -> readout_mutex_.
        std::lock_guard<std::mutex> lock(mutex_);
        std::lock_guard<std::mutex> rlock(readout_mutex_);
        // Range check first so an out-of-range index is InvalidValue even while
        // disconnected (same precedence as the switch driver's validate_switch_id).
        // While disconnected the list is the one read at start-up or the last connect
        // ("Normal" with no identity).
        const auto specs = readout_mode_specs_locked();
        if (mode < 0 || mode >= static_cast<int>(specs.size())) {
            throw AlpacaException("Readout mode index out of range", AlpacaError::InvalidValue);
        }
        // Then the connection (handle_ and the link change together under mutex_),
        // so a Normal-only camera still throws NotConnected rather than succeeding.
        with_handle_locked([&](HToupcam h) {
            const auto& s = specs[static_cast<std::size_t>(mode)];
            ensure_not_exposing();
            // A single "Normal" mode sets neither axis: no SDK write, but the
            // ensure_not_exposing() check above still rejects a mid-exposure change.
            //
            // Write order matters when LEAVING High Full Well: disable HFW before
            // writing CG, in case the firmware treats the two as mutually exclusive
            // and rejects OPTION_CG while OPTION_HIGH_FULLWELL is still enabled —
            // that would throw with only half the mode applied (camera stuck in
            // HFW). Entering HFW keeps the CG-first order for the same reason.
            if (s.set_hfw && !s.hfw) {
                sdk.put_high_fullwell(h, false);
            }
            if (s.set_cg) {
                sdk.put_cg(h, s.cg);
            }
            if (s.set_hfw && s.hfw) {
                sdk.put_high_fullwell(h, true);
            }
        });
    }
    std::vector<std::string> get_readout_modes() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        const auto specs = readout_mode_specs_locked();
        std::vector<std::string> names;
        names.reserve(specs.size());
        for (const auto& s : specs) {
            names.push_back(s.name);
        }
        return names;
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
        if (!camera_info_valid_ || !camera_info_.is_color) return SensorType::Monochrome;
        return SensorType::RGGB;
    }

    double get_set_ccd_temperature() const override {
        ensure_connected();
        require_ccd_setpoint();
        const int t = cooler_read(cooler_target_, "SetCCDTemperature",
                                  [this](HToupcam h) { return sdk_.get_tec_target_deciC(h); });
        return static_cast<double>(t) / 10.0;
    }
    void set_set_ccd_temperature(double temperature) override {
        util::check_ccd_setpoint(temperature);
        // The TEC target is an int of tenths: refuse NaN and what would wrap into range rather than set another target,
        // and -2730 or below, which selects the model's default target (toupcam.h, TOUPCAM_OPTION_TECTARGET).
        const double tenths = std::round(temperature * 10.0);
        if (!(tenths > kTecTargetDefaultDeciC && tenths <= std::numeric_limits<int>::max())) {
            throw AlpacaException("CCD temperature is out of range", AlpacaError::InvalidValue);
        }
        ensure_connected();
        require_ccd_setpoint();
        cooler_write(cooler_target_, static_cast<int>(tenths),
                     [this](HToupcam h, int deci) { sdk_.put_tec_target_deciC(h, deci); });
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
        ToupGuideDirection dir = ToupGuideDirection::North;
        switch (direction) {
        case 0: dir = ToupGuideDirection::North; break;
        case 1: dir = ToupGuideDirection::South; break;
        case 2: dir = ToupGuideDirection::East;  break;
        case 3: dir = ToupGuideDirection::West;  break;
        }
        auto& sdk = sdk_;
        // Serialise pulse guides against each other (M18): the SDK writes and
        // the slot starts of two concurrent calls stay in the same order.
        // Lock order: pulse_guide_lifecycle_mutex_ -> mutex_ (via with_handle);
        // the timer body never takes it.
        std::lock_guard<std::mutex> pg_lifecycle_lock(pulse_guide_lifecycle_mutex_);
        with_handle([&](HToupcam h) { sdk.pulse_guide(h, dir, static_cast<unsigned>(duration)); });
        // The new pulse supersedes the running timer, never joins it. Bumping the
        // generation under pulse_guide_mutex_ together with the flag means the
        // old body, which ends the pulse only under that mutex and only while
        // still current, can no longer clear this pulse's flag; there is no
        // flicker when one pulse immediately supersedes another.
        {
            std::lock_guard<std::mutex> plock(pulse_guide_mutex_);
            pulse_generation_.bump();
            pulse_guiding_.store(true);
        }
        try {
            pulse_slot_.start([this, duration](util::OperationContext& ctx) {
                if (!ctx.wait_for(std::chrono::milliseconds(duration))) return;  // superseded or cancelled
                std::lock_guard<std::mutex> plock(pulse_guide_mutex_);
                if (ctx.stop_reason() == util::StopReason::None) {
                    pulse_guiding_.store(false);  // natural completion
                }
            });
        } catch (...) {
            pulse_guiding_.store(false);  // no timer will end the pulse
            throw;
        }
    }

    // --- Background thermal poller ---------------------------------------
    // All cache fields are guarded by mutex_ (callers hold it via with_handle).

    // The session counts a Disconnect as an exposure body until its join ends, so cache_serves_locked() would name an
    // exposure that may not exist. Outside with_handle_locked(), which takes a NotConnected for a lost link.
    void refuse_thermal_read_while_closing_locked() const {
        if (closing_) link_.throw_not_connected("Camera not connected");
    }

    // True: the getter serves the cached value. False: it reads the camera.
    // No thermal USB control transfer may be issued while a frame is pending
    // (measured with Toupcam_WaitImageV4 parked: the SDK answers E_UNEXPECTED /
    // drops the frame, seen on the ATR585M at bin 3-4). So during an exposure
    // the last reading is served until util::kThermalReadingLimit, and after
    // that (or with no reading at all) the getter throws InvalidOperation
    // instead of reading (issue #3924).
    // Freshness is tracked PER quantity (temperature vs TEC voltage): a
    // temperature-only fallback read must not mark the TEC reading fresh, or
    // DeviceState (temperature first, then CoolerPower) right after connect
    // would serve the zero-initialised TEC values.
    bool cache_serves_locked(bool valid, util::TaskClock::clock::time_point stamped, const char* member) const {
        std::optional<std::chrono::nanoseconds> age;
        if (valid) age = clock_.now() - stamped;
        if (exposure_body_running()) {
            util::require_current_thermal_reading(age, member);
            return true;
        }
        return age && *age < kThermalCacheMaxAge;
    }

    // Each live read stamps only its own reading, so a getter's fallback read
    // (poller stalled or not yet primed) is reused by the next caller within
    // kThermalCacheMaxAge instead of every call hitting the SDK.
    void read_temperature_locked(HToupcam h, ToupTekSDK& sdk) const {
        temperature_cache_c_ = static_cast<double>(sdk.get_temperature_deciC(h)) / 10.0;
        temperature_cache_time_ = clock_.now();
        temperature_cache_valid_ = true;
    }

    void read_tec_voltage_locked(HToupcam h, ToupTekSDK& sdk) const {
        tec_voltage_deciV_ = sdk.get_tec_voltage_deciV(h);
        if (!tec_voltage_max_valid_) {
            tec_voltage_max_deciV_ = sdk.get_tec_voltage_max_deciV(h);
            tec_voltage_max_valid_ = true;
        }
        tec_cache_time_ = clock_.now();
        tec_cache_valid_ = true;
    }

    // Called without mutex_ held (decision 0006 rule 4).
    void start_thermal_poller() {
        thermal_slot_.start([this](util::OperationContext& ctx) { thermal_poll_loop(ctx); });
    }

    // Cancels and joins the poller; called without mutex_ held.
    void stop_thermal_poller() { thermal_slot_.cancel_all_and_join(); }

    void thermal_poll_loop(util::OperationContext& ctx) {
        auto& sdk = sdk_;
        bool first = true;
        for (;;) {
            // First tick runs immediately (primes the cache); later ticks
            // wait out the interval unless stopped.
            if (!first && !ctx.wait_for(kThermalPollInterval)) return;
            first = false;
            if (ctx.stop_reason() != util::StopReason::None) return;
            // Never touch the SDK while a frame is integrating (see
            // cache_serves_locked); the cache just ages until it ends.
            HToupcam lost_handle = nullptr;
            util::LostLinkLatch::Word captured = link_.load();
            try {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!handle_) return;
                if (exposure_body_running()) continue;
                if (link_.is_open()) send_held_cooler_writes_locked();
                // A StartExposure between its reservation and session_.start() has no body yet but will read handle_.
                if (!link_.is_open() && session_.starting()) continue;
                if (!link_.is_open()) {
                    // A lost link: the handle is closed below, outside mutex_ (a body that may still be in an SDK
                    // call waits for the next tick, or for the next Connect or Disconnect).
                    lost_handle = std::exchange(handle_, nullptr);
                } else {
                    read_temperature_locked(handle_, sdk);
                    if (camera_info_valid_ && camera_info_.supports_cooler) {
                        read_tec_voltage_locked(handle_, sdk);
                    }
                }
            } catch (const std::exception& e) {
                // NotConnected from the device is a lost link (decision 0009 rule 2a). Any other transient SDK
                // failure (e.g. USB hiccup mid-exposure): keep the last good values; the getters fall back to a
                // live read once the cache ages out.
                if (util::is_link_loss(e)) {
                    note_loss(captured, e.what());
                } else {
                    ALPACA_LOG_DEBUG(branding_.label, "Thermal poll failed: " + std::string(e.what()));
                }
            }
            if (lost_handle) {
                close_handle(lost_handle);
                return;
            }
        }
    }

    void start_exposure(double duration, bool light) override {
        (void)light;

        // #2259 canonical order (util/camera_frame_request.h): a duration invalid whatever the camera is
        // (non-finite, negative, or too large to convert to microseconds) precedes the connection check.
        const double requested_us = util::check_exposure_duration(duration, kRequestTexts);
        ensure_connected();

        auto& sdk = sdk_;
        // The range read runs on this thread through with_handle(), which holds
        // mutex_ across Toupcam_get_ExpTimeRange. The body reads handle_ itself
        // (see below).
        auto range = with_handle([&](HToupcam h) { return sdk.get_exposure_range(h); });

        // The range fits unsigned, so the microseconds the module returns do too.
        const auto exposure_us = static_cast<unsigned>(util::exposure_microseconds(
            requested_us, static_cast<long>(range.min_us), static_cast<long>(range.max_us), kRequestTexts));

        // Decision 0020 rule 9: reserved under mutex_ with the settings snapshot below, so a register or geometry
        // write cannot slip in before session_.start() has published Exposing; a second start is refused.
        util::CaptureReservation reservation;
        int active_bin = 0;
        int active_num_x = 0;
        int active_num_y = 0;
        AxisRoi axis_x;
        AxisRoi axis_y;
        bool dirty_format = false;
        bool dirty_roi = false;
        bool active_16bit = true;
        bool saved_stream_clean = false;
        std::uint64_t generation = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (closing_) {
                throw AlpacaException("Not connected", AlpacaError::NotConnected);
            }
            // A loss between the connection check above and this lock: the poller may be about to close the handle.
            // The reservation below and then the running body keep it open (the poller skips a lost link's close
            // while session_.starting() or busy()).
            if (!link_.is_open() || !handle_) {
                link_.throw_not_connected("Not connected");
            }
            // Validate before refusing or stopping anything.
            validate_exposure_roi_locked();
            // Before the trigger, so back-to-back exposures do not keep a cooler write waiting. Not while an exposure
            // or its body holds the camera: the reservation below then refuses, or the write waits for the poller.
            if (!session_.settings_locked()) {
                send_held_cooler_writes_locked();
                if (!link_.is_open()) link_.throw_not_connected("Not connected");
            }
            reservation = session_.reserve();
            // A body the watchdog failed can still be in an SDK call: stop its stream
            // now (decision 0020 rule 5), before the snapshot, because the stop
            // dirties the stream configuration.
            if (session_.busy() && stop_unclean_stream_locked()) {
                format_dirty_ = true;
                roi_dirty_ = true;
            }
            // Pull at the sensor's actual bit depth (M14): connect only enables
            // the 16-bit BITDEPTH option when bit_depth_max > 8, so a RAW8-only
            // camera streams 1 byte/pixel — pulling it as 16-bit with a 2-byte
            // row pitch garbles every frame. Snapshot the mode with the rest of
            // the geometry so the body's bits/pitch/buffer stay consistent.
            active_16bit = camera_info_.bit_depth_max > 8;
            active_bin = bin_;
            active_num_x = num_x_;
            active_num_y = num_y_;
            dirty_format = format_dirty_;
            dirty_roi = roi_dirty_;

            axis_x = axis_roi(start_x_, num_x_, bin_, camera_info_.max_width & ~1);
            axis_y = axis_roi(start_y_, num_y_, bin_, camera_info_.max_height & ~1);

            format_dirty_ = false;
            roi_dirty_ = false;
            // From this point until a frame is published successfully, an abort,
            // timeout or failure must stop and re-initialise the stream before it
            // is reused. The body marks it clean only in the generation-checked
            // publication block at the end.
            saved_stream_clean = stream_clean_;
            stream_clean_ = false;
            generation = abort_generation_.load();
        }

        auto body = [this, generation, exposure_us, active_bin, active_num_x, active_num_y, axis_x, axis_y,
                     dirty_format, dirty_roi, active_16bit](util::CaptureControl& c) {
            auto& sdk_local = sdk_;
            const auto cancelled = [&c] { return c.stop_reason() != util::StopReason::None; };
            // Assumes mutex_ is held. False once an abort, a disconnect or a later
            // StartExposure has stopped the stream this body uses.
            const auto current_locked = [this, generation] { return abort_generation_.load() == generation; };
            // A body that ends without a frame stops the stream it started (decision
            // 0020 rule 5), unless the driver already did. True when it had.
            const auto stop_own_stream = [this, &current_locked] {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!current_locked()) return true;
                if (stop_unclean_stream_locked()) {
                    format_dirty_ = true;
                    roi_dirty_ = true;
                }
                return false;
            };
            HToupcam handle = nullptr;
            util::LostLinkLatch::Word captured = 0;
            {
                // Read here, not in start_exposure: a disconnect stops this body and
                // joins it before Toupcam_Close, so the handle stays open throughout.
                // Never null: the connect publishes handle_ before session_.open(), a
                // disconnect joins this body (session_.disconnect_and_join()) before it
                // clears handle_, and the poller closes a lost link's handle only while no
                // start is reserved and no body is busy (start_exposure checks the link
                // under its reservation).
                std::lock_guard<std::mutex> lock(mutex_);
                handle = handle_;
                captured = link_.load();
            }
            // Track which reconfigure stages actually completed, so the catch
            // re-marks ONLY the stage that failed — re-marking an
            // already-applied stage would trigger a spurious stream restart on
            // the next exposure.
            bool format_applied = false;
            bool roi_applied = false;
            bool published = false;
            std::exception_ptr failure;
            std::string failure_text;
            try {
                // Reconfiguring bitdepth / pixel format / binning requires the
                // stream to be stopped (SDK returns E_WRONG_THREAD otherwise).
                if (dirty_format) {
                    try {
                        sdk_local.stop(handle);
                    } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): already stopped is harmless
                        // Stopping an already-stopped stream is harmless; ignore.
                    }
                    sdk_local.put_binning(handle, active_bin);
                    sdk_local.put_trigger_mode(handle, 1);
                    {
                        // An abort that landed during the restart stopped the stream
                        // already; starting it again would undo the abort and park
                        // the body in a frame wait. Check under mutex_ (the abort
                        // bumps the generation under the same lock as its stop()).
                        std::lock_guard<std::mutex> lock(mutex_);
                        if (!current_locked() || cancelled()) throw ExposureAborted{};
                        sdk_local.start_pull_mode(handle, &ToupTekCameraDriver::on_event_static, this);
                    }
                    format_applied = true;  // flag cleared at snapshot time
                }

                if (dirty_roi) {
                    sdk_local.put_roi(handle, static_cast<unsigned>(axis_x.origin),
                                      static_cast<unsigned>(axis_y.origin), static_cast<unsigned>(axis_x.span),
                                      static_cast<unsigned>(axis_y.span));
                    roi_applied = true;  // flag cleared at snapshot time
                }

                sdk_local.put_exposure_us(handle, exposure_us);
                // Stamp LastExposureStartTime at the SDK trigger — the point the
                // exposure actually begins — not at start_exposure() call time.
                // Reconfiguring a dirty format/ROI (stop stream, re-configure,
                // restart) can take ~2 s before the trigger, and a timestamp set
                // at the call would read that much early, failing ConformU 4.5.0's
                // LastExposureStartTime accuracy check.
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!current_locked() || cancelled()) throw ExposureAborted{};
                    c.exposure_started();
                    sdk_local.trigger(handle, 1);
                }

                // Buffer rows are stride_px wide at the sensor's byte depth (RAW8
                // = 1 byte/pixel, >8-bit = 16-bit little-endian; M14): the frame
                // the SDK will deliver (axis_x.expected, wider than num for an odd
                // NumX or StartX), or the columns asked for when the SDK delivers one
                // fewer (the edge fill). The row count is the larger of the two the same way,
                // plus two rows of crash-insurance: the SDK writes got_h rows
                // before any check here can run.
                const std::size_t bytes_per_pixel = active_16bit ? 2 : 1;
                const int stride_px = std::max(axis_x.expected, axis_x.lead + active_num_x);
                const int buffer_rows = std::max(axis_y.expected, axis_y.lead + active_num_y) + 2;
                std::vector<std::uint8_t> pixel_buffer(static_cast<std::size_t>(stride_px) * bytes_per_pixel *
                                                       static_cast<std::size_t>(buffer_rows));

                unsigned got_w = 0;
                unsigned got_h = 0;
                // Decision 0020 rule 4: the frame event (on_event_static) wakes this
                // wait; the watchdog deadline bounds it, and an abort, a disconnect or
                // the watchdog ends it without a pull. Then one non-blocking pull.
                // rowPitch = stride_px * bytes_per_pixel: Toupcam_PullImageV4's
                // nRowPitch is the destination row stride in OUR buffer and must
                // hold a whole delivered row — a pitch shorter than the frame's
                // row (the requested width against a one-wider frame) is
                // E_INVALIDARG on hardware. frame_image reads the
                // active_num_x columns after axis_x.lead of each stride_px-wide row.
                const bool got = c.wait_for_signal() &&
                                 sdk_local.pull_image(handle, pixel_buffer.data(), active_16bit ? 16 : 8,
                                                      stride_px * static_cast<int>(bytes_per_pixel), got_w, got_h);

                if (!got) {
                    throw AlpacaException("The camera failed to deliver the exposure frame",
                                          AlpacaError::DriverException);
                }
                c.reading_out();

                if (got_w > static_cast<unsigned>(std::numeric_limits<int>::max()) ||
                    got_h > static_cast<unsigned>(std::numeric_limits<int>::max())) {
                    alpacacore::util::throw_invalid_camera_image("ToupTek frame dimensions exceed supported limits");
                }
                // axis_roi() predicts the SDK's frame size
                // exactly (even-padded span, even-rounded binned output). A
                // frame below that is malformed (#913) and must not be padded
                // into a plausible image; a frame at it that is still one row or
                // column short of num is the sensor-edge fill (#977).
                if (::alpacacore::logging::get_log_level() <= ::alpacacore::logging::LogLevel::Debug) {
                    ALPACA_LOG_DEBUG("ToupTek",
                                     "Frame " + std::to_string(got_w) + "x" + std::to_string(got_h) + " for ROI " +
                                         std::to_string(axis_x.span) + "x" + std::to_string(axis_y.span) + " at bin " +
                                         std::to_string(active_bin) + " (expected " + std::to_string(axis_x.expected) +
                                         "x" + std::to_string(axis_y.expected) + ", requested " +
                                         std::to_string(active_num_x) + "x" + std::to_string(active_num_y) + ")");
                }
                if (got_w < static_cast<unsigned>(axis_x.expected) || got_h < static_cast<unsigned>(axis_y.expected)) {
                    alpacacore::util::throw_invalid_camera_image(
                        "ToupTek frame is smaller than the frame the ROI predicts");
                }

                auto image = std::make_shared<const ImageArray>(frame_image(
                    pixel_buffer, active_16bit, stride_px, {axis_x.lead, axis_y.lead, active_num_x, active_num_y},
                    static_cast<int>(got_w), static_cast<int>(got_h)));
                {
                    // An abort or a disconnect that stopped the stream discards the
                    // frame even when the read succeeded; the session drops it past
                    // the watchdog deadline (the failure it keeps then says so).
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (current_locked() && c.image_ready(std::move(image))) {
                        stream_clean_ = true;
                        published = true;
                    }
                }
            } catch (const ExposureAborted&) {
                ALPACA_LOG_DEBUG(branding_.label, "Exposure aborted before the frame started");
            } catch (const std::exception& e) {
                failure = std::current_exception();
                failure_text = e.what();
                // Every NotConnected here comes from the SDK: a lost link (decision 0009 rule 2a).
                if (util::is_link_loss(e)) note_loss(captured, failure_text);
                // Re-mark only the stage that did NOT complete, so the next
                // exposure re-applies the failed reconfigure without needlessly
                // restarting the stream for one that already succeeded.
                std::lock_guard<std::mutex> lock(mutex_);
                if (dirty_format && !format_applied) format_dirty_ = true;
                if (dirty_roi && !roi_applied) roi_dirty_ = true;
            }
            if (published) {
                seams_.frame_published();  // test seam: the body returns after the frame
                return;
            }
            const bool stopped_by_driver = stop_own_stream();
            if (!failure) return;
            if (stopped_by_driver || cancelled()) {
                // The stop broke the wait, or the session already ended the exposure.
                ALPACA_LOG_DEBUG(branding_.label, "Exposure body ended after a stop: " + failure_text);
                return;
            }
            ALPACA_LOG_WARN(branding_.label, "Exposure failed: " + failure_text);
            std::rethrow_exception(failure);  // kept by the session until the next StartExposure
        };
        // No body ran when the start is refused (NotConnected, or the previous body still finishing) or when an
        // AbortExposure recorded during the reservation ended it as it published (issue #1996,
        // decision 0020 rule 9): the stream and the settings still need what they needed.
        const auto restore_unstarted = [&] {
            std::lock_guard<std::mutex> lock(mutex_);
            // Not on a camera a disconnect has closed or is closing: its stop already
            // ended the stream, and handle_ stays set until after disconnect_and_join().
            if (handle_ && !closing_) stream_clean_ = saved_stream_clean;
            format_dirty_ = format_dirty_ || dirty_format;
            roi_dirty_ = roi_dirty_ || dirty_roi;
        };
        bool aborted = false;
        try {
            aborted =
                session_.start(std::move(reservation), static_cast<double>(exposure_us) / 1'000'000.0, std::move(body));
        } catch (...) {
            restore_unstarted();
            throw;
        }
        if (aborted) restore_unstarted();
    }

    void stop_exposure() override {
        ensure_connected();
        throw AlpacaException("StopExposure is not supported (CanStopExposure is false); use AbortExposure",
                              AlpacaError::MethodNotImplemented);
    }

    void abort_exposure() override {
        ensure_connected();
        bool exposing = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // A StartExposure is between its settings snapshot and session_.start()
            // publishing Exposing, which can take up to the start timeout behind a
            // body the watchdog left in the SDK. The session records the abort and
            // applies it as that start publishes, so no body runs and the exposure
            // never runs to the end after the client was told it was aborted
            // (issue #1996, decision 0020 rule 9). Recorded before the state is read:
            // a start that publishes Exposing in between makes record_abort() false,
            // and the read below then sees that exposure and stops it. Read first, the
            // state was Idle, the record failed and the abort was dropped.
            if (session_.record_abort()) {
                return;
            }
            const CameraState state = session_.camera_state();
            exposing = state == CameraState::Exposing || state == CameraState::Download;
            if (exposing) {
                session_.set_stopping(true);  // a frame wait the stop breaks is not a failure
            } else {
                // A completed exposure: drop its frame. A kept failure stays until the
                // next StartExposure or a reconnect (decision 0020 rule 3).
                session_.discard_image();
            }
            // A completed exposure leaves a reusable pull-mode stream: keep it. For an
            // active, failed or timed-out exposure, stop() is the SDK stop before the
            // join (decision 0020 rule 5); session_.abort() wakes the body's frame wait. Held under mutex_ so a
            // concurrent disconnect can't close the handle in the gap.
            if (stop_unclean_stream_locked()) {
                // Stream was stopped; force the next exposure to re-init it. Mark the
                // ROI dirty too as a defensive safety net in case a future SDK resets
                // ROI on restart.
                format_dirty_ = true;
                roi_dirty_ = true;
            }
        }
        if (exposing) {
            session_.abort();  // wakes the body's frame wait and joins it
        }
    }

    // The test seams, for seams_for_testing().
    ToupTekCameraSeams& seams() { return seams_; }

private:
    // Injected SDK seam (issue #104): production passes the singleton
    // wrapper; tests pass a scripted fake. Reference outlives the driver
    // (singleton, or test-scoped fake created before the driver).
    // Identity strings (ToupTek, or an OEM brand on the same SDK); fixed at
    // construction, so read without a lock.
    const ToupCameraBranding branding_;
    ToupTekSDK& sdk_;
    util::TaskClock& clock_;
    int device_number_;
    ToupTekCameraSeams seams_;  // test seams, bound in the constructor; empty in production
    // Which camera to open; the connect fills in what it learned. Constructor, set_connected() (transition_mutex_)
    // and destructor only.
    ToupCameraBinding binding_;
    bool identity_unsaved_{false};
    HToupcam handle_;
    ToupCameraInfo camera_info_;
    bool camera_info_valid_;
    std::string serial_number_;
    // The web UI Firmware string (compose_firmware), published by the connect
    // just before Connected goes true and cleared by the disconnect before the close. Its own
    // independent leaf mutex: the connect and disconnect take it with only transition_mutex_
    // held, never nested under mutex_, so get_device_firmware() never waits on mutex_ or the
    // SDK (driver lifecycle instructions, decision 0016 item 4).
    mutable std::mutex firmware_mutex_;
    std::string firmware_;
    const std::optional<std::string> sdk_version_;  // read at construction; fixed

    // Connected, the loss reason and the loss stamp as one value (decision 0009, issue #3254).
    mutable util::LostLinkLatch link_;
    // The SDK raised its disconnected event since the last Connect began (issue #3689). Store-then-load on both sides
    // (on_event_static() stores this, then reads link_; Connect publishes link_, then reads this) needs the default
    // seq_cst ordering on both atomics: with acquire/release each side could miss the other's store and no side
    // would latch the loss.
    std::atomic<bool> removed_event_{false};
    // Bumped with every stream stop (stop_unclean_stream_locked, under mutex_). The
    // exposure body compares it under mutex_ before restarting the stream, before
    // the trigger and before publishing, so an abort, a disconnect or a later
    // StartExposure that lands mid-body is not undone.
    std::atomic<uint64_t> abort_generation_{0};
    struct ExposureAborted {};
    // Spans the whole of set_connected() (connect handshake and disconnect close);
    // no getter takes it, so mutex_ is free during the SDK open (decision 0016).
    // It also serialises the thermal poller's start (connect) against its stop
    // (disconnect). Lock order: transition_mutex_ -> mutex_ -> readout_mutex_ ->
    // SDK-wrapper mutex; the session's mutex is a leaf under mutex_, and
    // session_.start(), abort() and disconnect_and_join() run without mutex_
    // (decision 0020 rule 6). Connect takes mutex_ only to publish the identity and
    // handle; disconnect stops and joins the exposure body, clears state under
    // mutex_ + readout_mutex_, releases mutex_, then closes the handle under
    // readout_mutex_.
    std::mutex transition_mutex_;
    mutable std::mutex mutex_;
    // Serialises the two-step CG+HFW apply in set_readout_mode against the
    // paired reads in get_readout_mode, so a reader never observes a
    // half-applied combination that isn't in the enumerated specs.
    mutable std::mutex readout_mutex_;

    int bin_;
    int start_x_;
    int start_y_;
    int num_x_;
    int num_y_;
    bool roi_dirty_{false};
    bool format_dirty_{false};

    // Guarded by mutex_. True only when pull mode is running and the last
    // exposure (if any) published a frame without an abort/failure/timeout.
    // An idle camera does not imply a stopped body: a body the watchdog failed
    // can still be in an SDK call until it returns.
    bool stream_clean_;
    // Guarded by mutex_. Set with the disconnect's SDK stop, cleared on connect:
    // a StartExposure in the gap before disconnect_and_join() closes the session
    // would otherwise run a body that triggers on a camera being closed (decision
    // 0020 rule 5).
    bool closing_{false};

    // Thermal cache fed by thermal_poll_loop (all guarded by mutex_).
    static constexpr std::chrono::milliseconds kThermalPollInterval{1000};
    static constexpr std::chrono::milliseconds kThermalCacheMaxAge{3000};
    mutable double temperature_cache_c_{0.0};
    mutable int tec_voltage_deciV_{0};
    mutable int tec_voltage_max_deciV_{0};
    mutable bool tec_voltage_max_valid_{false};
    mutable util::TaskClock::clock::time_point temperature_cache_time_{};
    mutable bool temperature_cache_valid_{false};
    mutable util::TaskClock::clock::time_point tec_cache_time_{};
    mutable bool tec_cache_valid_{false};
    // One TEC option (issue #3922), guarded by mutex_. A TEC transfer during an exposure can make the SDK drop the
    // frame (see cache_serves_locked), so CoolerOn and SetCCDTemperature then answer `value` and a write is held.
    template <typename T>
    struct CoolerSetting {
        std::optional<T> value;  // the last one read from the camera or written by a client; empty when unknown
        bool held = false;       // `value` still has to be sent
        std::string failure;     // why a held write did not reach the camera; kept until the next write, a refused one
                                 // too, or Connect
    };
    static constexpr int kTecTargetDefaultDeciC{-2730};
    mutable CoolerSetting<bool> cooler_on_;
    mutable CoolerSetting<int> cooler_target_;  // 0.1 degrees C
    // Poller lifecycle: one periodic body in a slot (decision 0006); disconnect
    // and the destructor cancel and join it.
    util::OperationGeneration thermal_generation_;
    util::AsyncOperation thermal_slot_{"touptek-thermal", thermal_generation_, clock_};

    mutable std::atomic<bool> pulse_guiding_;
    // The claim lock for pulse_slot_ (decision 0006 rule 3): pulse_guide bumps
    // pulse_generation_ under it, and the timer body ends a pulse only under it.
    std::mutex pulse_guide_mutex_;
    util::OperationGeneration pulse_generation_;
    // The timer body that clears pulse_guiding_ after the pulse duration; the
    // destructor cancels and joins it.
    util::AsyncOperation pulse_slot_{"touptek-pulse", pulse_generation_, clock_};
    // Serialises pulse_guide calls (SDK write plus timer start).
    std::mutex pulse_guide_lifecycle_mutex_;

    // Past start + duration + this, the session fails the exposure (watchdog).
    // The body's frame wait has no timeout of its own: this bounds it.
    static constexpr std::chrono::seconds kWatchdogMargin{15};
    // The exposure (decision 0020). Declared after every member the body touches:
    // destroyed first, so the body is joined before they die.
    mutable util::CaptureSession session_;

    static void on_event_static(unsigned event, void* ctx) {
        // Pull-mode callbacks fire on an SDK-owned thread. Do not touch the
        // handle here — close/stop from this context deadlocks (SDK contract).
        // A frame wakes the exposure body, which pulls it (decision 0020 rule 4).
        if (event == kToupEventImage) {
            static_cast<ToupTekCameraDriver*>(ctx)->session_.signal();
        } else if (event == kToupEventDisconnected) {
            // The SDK says the camera left the bus (decision 0009 rule 2a). Only the leaf latch and the session are
            // touched here; the poller, or the next Connect or Disconnect, closes the handle.
            auto* self = static_cast<ToupTekCameraDriver*>(ctx);
            // Set before the link is read: a Connect still opening the camera has no open link to lose yet and reads
            // this after it publishes one, so one of the two sides always latches the loss.
            self->removed_event_ = true;
            self->note_removed_event();
        }
    }

    void ensure_connected() const {
        if (!link_.is_open()) {
            link_.throw_not_connected("Camera not connected");
        }
    }

    // Decision 0009 rule 3: Connected reads false, members refuse with the reason, one WARN, the loss stamped once on
    // the task clock, an exposure in flight fails with the reason. A link a Disconnect, a relink or another call
    // closed first is left alone. Needs no driver lock (the SDK's event thread calls it).
    void note_loss(util::LostLinkLatch::Word captured, const std::string& reason) const {
        if (link_.mark_lost(captured, reason, clock_.now())) {
            ALPACA_LOG_WARN(branding_.label, "Camera lost: " + reason);
            session_.fail(reason);  // a no-op when nothing is exposing
        }
    }

    void note_removed_event() const { note_loss(link_.load(), branding_.label + " camera disconnected (SDK event)"); }

    // Runs fn(handle_) with mutex_ HELD across the SDK call. set_connected(false)
    // nulls handle_ under mutex_ before it closes the handle, so holding it here
    // means a concurrent disconnect cannot Toupcam_Close the handle mid-call — closing the
    // use-after-close window that a bare handle snapshot left open (it released
    // mutex_ before the SDK call). Use this for every fast SDK option
    // read/write. Do NOT use it for a frame pull (Toupcam_PullImageV4) or
    // the exposure body, which must not hold mutex_ across them. Callers that also need
    // readout_mutex_ (set_gain/set_offset/get/set_readout_mode) take both locks
    // and call with_handle_locked(), to stay atomic against the two-step readout-mode apply.
    // Trailing return type (not bare `auto`) so the type is known at the call
    // sites above this definition — a deduced `auto` return can't be used before
    // the function's definition is seen.
    template <typename Fn>
    auto with_handle(Fn&& fn) const -> decltype(fn(handle_)) {
        std::lock_guard<std::mutex> lock(mutex_);
        return with_handle_locked(std::forward<Fn>(fn));
    }

    // with_handle() for a caller that already holds mutex_: refuses a closed or lost link, and a NotConnected from
    // the SDK is a lost link (decision 0009 rule 2a).
    template <typename Fn>
    auto with_handle_locked(Fn&& fn) const -> decltype(fn(handle_)) {
        if (!handle_ || !link_.is_open()) {
            link_.throw_not_connected("Camera not connected");
        }
        const auto captured = link_.load();
        try {
            return fn(handle_);
        } catch (const std::exception& e) {
            if (!util::is_link_loss(e)) {
                throw;
            }
            note_loss(captured, e.what());
            link_.throw_not_connected("Camera not connected");
        }
    }

    // Reject runtime sensor-register writes (readout mode / gain / offset) while
    // a frame is integrating: the exposure body waits for the frame event
    // holding no lock, so a mid-exposure register write would race the live
    // integration and yield a mixed-state or stalled frame with no error.
    // Requires mutex_ held, the lock start_exposure reserves its start under (decision
    // 0020 rule 9): the session answers for the reservation, Exposing, Download and a
    // failed or cancelled body still returning with no frame ready.
    void ensure_not_exposing() const { session_.ensure_settings_unlocked(); }

    // The sensor is bounded by its EVEN size (Toupcam_put_Roi needs an even sensor span; see start_exposure).
    void validate_exposure_roi_locked() const {
        util::check_frame_on_sensor(util::CameraFrame{bin_, bin_, num_x_, num_y_, start_x_, start_y_},
                                    (camera_info_.max_width & ~1) / bin_, (camera_info_.max_height & ~1) / bin_,
                                    kRequestTexts);
    }

    // CoolerOn and CoolerPower are "not implemented" on a camera without a cooler (ICameraV4).
    void require_cooler() const {
        if (!get_can_get_cooler_power()) {
            throw AlpacaException("Cooler not supported", AlpacaError::NotImplemented);
        }
    }

    // One ASCOM ReadoutMode entry. set_cg / set_hfw say whether this camera has
    // that axis (uniform across all specs for a given camera); cg / hfw are the
    // values that mode applies.
    struct ReadoutModeSpec {
        std::string name;
        bool set_cg{};
        int cg{};
        bool set_hfw{};
        bool hfw{};
    };

    // Build the readout-mode list from the camera's conversion-gain (HCG/LCG/HDR)
    // and High Full Well capabilities. Order is stable so an index means the same
    // mode across get/set. Always returns at least one entry ("Normal").
    // Assumes mutex_ is held. Callers that also hold readout_mutex_ and read
    // handle_ (get/set_readout_mode) use this to derive the mode list from the
    // SAME connection snapshot as the handle, so a disconnect+reconnect to a
    // different model can't pair an old model's spec with the new handle.
    std::vector<ReadoutModeSpec> readout_mode_specs_locked() const {
        const bool cg = camera_info_valid_ && camera_info_.supports_cg;
        const bool cghdr = camera_info_valid_ && camera_info_.supports_cghdr;
        const bool hfw = camera_info_valid_ && camera_info_.supports_high_fullwell;
        std::vector<ReadoutModeSpec> specs;
        if (cg && hfw) {
            specs.push_back({"HCG", true, 1, true, false});
            specs.push_back({"LCG", true, 0, true, false});
            specs.push_back({"High Full Well", true, 0, true, true});
            if (cghdr) {
                specs.push_back({"HDR", true, 2, true, false});
            }
        } else if (cg) {
            specs.push_back({"HCG", true, 1, false, false});
            specs.push_back({"LCG", true, 0, false, false});
            if (cghdr) {
                specs.push_back({"HDR", true, 2, false, false});
            }
        } else if (hfw) {
            specs.push_back({"Normal", false, 0, true, false});
            specs.push_back({"High Full Well", false, 0, true, true});
        } else {
            specs.push_back({"Normal", false, 0, false, false});
        }
        return specs;
    }

    // Assumes mutex_ is held. Checked inside the SAME lock hold as the SDK
    // call/return it guards: a take-and-release helper left a TOCTOU where a
    // reconnect to a model without TOUPCAM_FLAG_BLACKLEVEL between the check and
    // the body surfaced an SDK error (DriverException) instead of the expected
    // PropertyNotImplemented.
    void ensure_blacklevel_supported_locked() const {
        if (!camera_info_valid_ || !camera_info_.supports_blacklevel) {
            throw AlpacaException("Offset (black level) not supported by this camera",
                                  AlpacaError::PropertyNotImplemented);
        }
    }

    int offset_max_value() const {
        auto& sdk = sdk_;
        // handle_ and camera_info_.bit_depth_max read together under one mutex_ hold
        // (via with_handle), so the SDK read uses a live handle and a consistent
        // bit depth.
        return with_handle([&](HToupcam h) {
            ensure_blacklevel_supported_locked();  // same mutex_ hold as the read
            return sdk.get_blacklevel_max(h, camera_info_.bit_depth_max);
        });
    }

    // SetCCDTemperature is "not implemented" on a camera whose TEC takes no target (ICameraV4).
    void require_ccd_setpoint() const {
        if (!get_can_set_ccd_temperature()) {
            throw AlpacaException("SetCCDTemperature not supported", AlpacaError::PropertyNotImplemented);
        }
    }

    template <typename T, typename Read>
    T cooler_read(CoolerSetting<T>& setting, const char* member, Read&& read) const {
        return with_handle([&](HToupcam h) {
            if (!setting.failure.empty()) {
                throw AlpacaException(setting.failure, AlpacaError::DriverException);
            }
            if (!setting.held && !session_.settings_locked()) {
                setting.value = read(h);
            }
            if (!setting.value) {
                throw AlpacaException::asked_too_early(std::string(member) + " has not been read from the camera yet");
            }
            return *setting.value;
        });
    }

    template <typename T, typename Write>
    void cooler_write(CoolerSetting<T>& setting, T value, Write&& write) {
        with_handle([&](HToupcam h) {
            const bool hold = session_.settings_locked();
            // A write the camera refuses ends an older failure too. It leaves a held value: that one is still to be
            // sent.
            setting.failure.clear();
            if (!hold) write(h, value);
            setting = {value, hold, {}};
        });
    }

    // Sends the cooler writes held during an exposure, the target first. Requires mutex_, an open link and no frame
    // in progress. It never throws: a removal code is a lost link, any other failure is kept for the getter.
    void send_held_cooler_writes_locked() {
        send_held(cooler_target_, "SetCCDTemperature", [this](int deci) { sdk_.put_tec_target_deciC(handle_, deci); });
        send_held(cooler_on_, "CoolerOn", [this](bool on) { sdk_.put_tec_enable(handle_, on); });
    }

    template <typename T, typename Write>
    void send_held(CoolerSetting<T>& setting, const char* member, Write&& write) {
        if (!setting.held || !setting.value) return;
        setting.held = false;
        try {
            write(*setting.value);
        } catch (const std::exception& e) {
            setting.value.reset();
            setting.failure = std::string("The ") + member + " write held during the exposure failed: " + e.what();
            // INFO: a value a client sent can cause it (decision 0007 rule 9). note_loss() warns about a lost link.
            ALPACA_LOG_INFO(branding_.label, setting.failure);
            if (util::is_link_loss(e)) note_loss(link_.load(), e.what());
        }
    }

    // Assumes mutex_ is held. The exposure state lives in session_, which the
    // disconnect clears (disconnect_and_join).
    void reset_connection_state_locked() {
        temperature_cache_valid_ = false;
        tec_cache_valid_ = false;
        tec_voltage_max_valid_ = false;
        cooler_on_ = {};
        cooler_target_ = {};
        stream_clean_ = false;
        closing_ = false;
    }

    // A body has not returned: a frame may be integrating, where a thermal
    // control transfer makes the SDK drop it.
    bool exposure_body_running() const { return session_.busy(); }

    // Assumes mutex_ is held. Returns true when the pull-mode stream was not
    // reusable and therefore had to be stopped (or treated as stopped if the
    // best-effort SDK call failed).
    bool stop_unclean_stream_locked() {
        if (stream_clean_) return false;
        abort_generation_.fetch_add(1);
        if (handle_) {
            try {
                sdk_.stop(handle_);
            } catch (const std::exception& e) {  // treated as stopped
                if (util::is_link_loss(e)) note_loss(link_.load(), e.what());
            }
        }
        return true;
    }

    void preload_camera_info() {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_info_.name = binding_.camera_name;
        try {
            auto cameras = sdk_.enumerate_cameras();
            const std::size_t none = cameras.size();
            std::size_t slot = slot_by_index(cameras).value_or(none);
            // With a stored model name, only a camera of that model stands in before the connect: the one at the
            // index can be another entry's camera now (issue #4124).
            if (!binding_.camera_name.empty() && (slot == none || cameras[slot].name != binding_.camera_name)) {
                const auto same = std::find_if(cameras.begin(), cameras.end(), [this](const ToupCameraInfo& camera) {
                    return camera.name == binding_.camera_name;
                });
                slot = static_cast<std::size_t>(same - cameras.begin());
            }
            if (slot != none) {
                camera_info_ = cameras[slot];
                camera_info_valid_ = true;
            }
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG(branding_.label, "Preload enumerate failed: " + std::string(e.what()));
        }
    }

    // #2259 canonical order for the geometry setters: the static value check, the connection, the camera's
    // supported values, then the exposing check.
    // BinX and BinY are one value here (square binning): each setter sets both.
    void set_bin_locked(int bin) {
        util::check_bin(bin, kRequestTexts);
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        // Check the exposure state under mutex_ (with readout_mutex_, lock order
        // mutex_ -> readout_mutex_) so it is atomic with the geometry mutation below
        // and with start_exposure reserving its start (rule 9) — a bare pre-lock check
        // is a TOCTOU (matches set_gain / set_readout_mode).
        std::lock_guard<std::mutex> rlock(readout_mutex_);
        util::check_bin_supported(bin, camera_info_.supported_bins, kRequestTexts);
        ensure_not_exposing();
        if (bin_ == bin) return;
        bin_ = bin;
        // Bound by the EVEN sensor size, matching start_exposure's max_w/max_h
        // (Toupcam_put_Roi needs an even sensor span). Using the raw size here
        // would let num_x_ exceed what start_exposure allows on an odd-width
        // sensor and throw "ROI size exceeds sensor dimensions" at full frame.
        num_x_ = (camera_info_.max_width & ~1) / bin_;
        num_y_ = (camera_info_.max_height & ~1) / bin_;
        start_x_ = 0;
        start_y_ = 0;
        format_dirty_ = true;
        roi_dirty_ = true;
    }

    // width/height (or sx/sy) of std::nullopt means "leave that axis unchanged",
    // resolved UNDER mutex_: each public setter passes only its own axis, so a
    // concurrent setter for the other axis can no longer be clobbered by a stale
    // pre-lock get_num_x()/get_num_y() snapshot (lost-update TOCTOU).
    void set_roi_size_locked(std::optional<int> width_opt, std::optional<int> height_opt) {
        if (width_opt) util::check_frame_size(*width_opt, kRequestTexts);
        if (height_opt) util::check_frame_size(*height_opt, kRequestTexts);
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        std::lock_guard<std::mutex> rlock(readout_mutex_);  // TOCTOU close — see set_bin_locked
        const int width = width_opt.value_or(num_x_);
        const int height = height_opt.value_or(num_y_);
        util::check_frame_size(width, kRequestTexts);
        util::check_frame_size(height, kRequestTexts);
        ensure_not_exposing();
        if (num_x_ == width && num_y_ == height) return;
        num_x_ = width;
        num_y_ = height;
        roi_dirty_ = true;
    }

    // Any StartX and StartY is accepted: Toupcam_put_Roi takes even offsets only, so axis_roi() reads from the even
    // sensor pixel before an odd one and frame_image() crops the difference.
    void set_start_pos_locked(std::optional<int> sx_opt, std::optional<int> sy_opt) {
        if (sx_opt) util::check_frame_start(*sx_opt, kRequestTexts);
        if (sy_opt) util::check_frame_start(*sy_opt, kRequestTexts);
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected();
        std::lock_guard<std::mutex> rlock(readout_mutex_);  // TOCTOU close — see set_bin_locked
        const int sx = sx_opt.value_or(start_x_);
        const int sy = sy_opt.value_or(start_y_);
        util::check_frame_start(sx, kRequestTexts);
        util::check_frame_start(sy, kRequestTexts);
        ensure_not_exposing();
        if (start_x_ == sx && start_y_ == sy) return;
        start_x_ = sx;
        start_y_ = sy;
        roi_dirty_ = true;
    }

    // One axis of the ROI for `num` binned pixels from `start`. The caller has checked that they fit even_max / bin,
    // even_max being the sensor size rounded down to even (the largest span Toupcam_put_Roi takes).
    struct AxisRoi {
        int origin{0};    // put_Roi offset, in sensor pixels
        int span{0};      // put_Roi size, in sensor pixels
        int lead{0};      // delivered pixels before `start`, for frame_image() to crop
        int expected{0};  // delivered pixels, in binned pixels
    };

    // Toupcam_put_Roi takes even offsets and sizes in sensor pixels; an odd one is refused and no frame comes. An odd
    // start * bin is odd * odd, so the ROI starts one binned pixel earlier, which is even, and the image drops that
    // pixel: the origin is exact and the Bayer phase stays the sensor's. An odd size is rounded up to even.
    //
    // Digital binning ALSO rounds the OUTPUT size down to even (toupcam.h, TOUPCAM_OPTION_BINNING: "640/3 to get
    // 212"), so an odd count at bin >= 2 comes back one pixel short even over an even span (#977, measured on the
    // SC571CC and SC715C: span 2002 at bin 2 delivers 1000, not 1001). Where the sensor has the room, the span grows
    // to the next even output size and the extra pixel is cropped. Where it has not (the odd maximum of the axis, e.g.
    // 4168 / 3 = 1389, or a sub-frame that ends at the edge), the SDK delivers one pixel fewer and frame_image()
    // fills it from its neighbour. The origin never moves to make the grown span fit.
    static AxisRoi axis_roi(int start, int num, int bin, int even_max) {
        AxisRoi roi;
        roi.lead = (start * bin) & 1;
        roi.origin = (start - roi.lead) * bin;
        const int count = roi.lead + num;
        roi.span = count * bin;
        roi.span += roi.span & 1;
        if (bin >= 2 && (count & 1)) {
            const int grown = (count + 1) * bin;
            if (roi.origin + grown <= even_max) roi.span = grown;
        }
        roi.expected = bin >= 2 ? (roi.span / bin) & ~1 : roi.span;
        return roi;
    }

    // Buffer holds stride_px-wide rows at 1 (RAW8) or 2 (16-bit, little-endian native) bytes per pixel, the same
    // stride passed as PullImageV4's nRowPitch (M14). `window` is the client's frame in it: the pixels before it are
    // axis_roi()'s lead, those after it its padding.
    //
    // At most one row and one column can be missing (axis_roi()); they are filled from their neighbour rather than
    // failing every full-frame exposure at that bin. Anything shorter is a malformed frame (#913), and the exposure
    // body has already checked the frame against the size axis_roi() predicted.
    static ImageArray frame_image(const std::vector<std::uint8_t>& buffer, bool is_16bit, int stride_px,
                                  const alpacacore::util::FrameWindow& window, int actual_width, int actual_height) {
        // A delivered frame wider than the pitch or taller than the buffer holds only what fits: the columns and rows
        // past that are not image the buffer carries.
        const std::size_t stride = static_cast<std::size_t>(std::max(stride_px, 0));
        const std::size_t row_bytes = stride * (is_16bit ? 2 : 1);
        const int rows_held =
            row_bytes == 0
                ? 0
                : static_cast<int>(std::min<std::size_t>(buffer.size() / row_bytes, std::numeric_limits<int>::max()));
        const alpacacore::util::FrameLayout layout{
            is_16bit ? alpacacore::util::FrameFormat::Mono16 : alpacacore::util::FrameFormat::Mono8, stride,
            std::min(actual_width, stride_px), std::min(actual_height, rows_held)};
        return alpacacore::util::build_frame_image(buffer, layout, window,
                                                   alpacacore::util::FrameEdgeRule::ReplicateOne, "ToupTek");
    }
};

std::unique_ptr<CameraDriver> create_touptek_camera(int device_number, int camera_index) {
    return create_touptek_camera(device_number, camera_index, ToupTekSDKWrapper::instance());
}

std::unique_ptr<CameraDriver> create_touptek_camera(int device_number, int camera_index, ToupTekSDK& sdk,
                                                    util::TaskClock& clock) {
    ToupCameraBinding binding;
    binding.camera_index = camera_index;
    return create_touptek_camera(device_number, std::move(binding), sdk, clock);
}

std::unique_ptr<CameraDriver> create_touptek_camera(int device_number, ToupCameraBinding binding, ToupTekSDK& sdk,
                                                    util::TaskClock& clock) {
    return create_toupcam_family_camera(device_number, std::move(binding), sdk,
                                        ToupCameraBranding{"ToupTek", "TOUPTEK"}, clock);
}

std::unique_ptr<CameraDriver> create_toupcam_family_camera(int device_number, int camera_index, ToupTekSDK& sdk,
                                                           ToupCameraBranding branding, util::TaskClock& clock) {
    ToupCameraBinding binding;
    binding.camera_index = camera_index;
    return create_toupcam_family_camera(device_number, std::move(binding), sdk, std::move(branding), clock);
}

std::unique_ptr<CameraDriver> create_toupcam_family_camera(int device_number, ToupCameraBinding binding,
                                                           ToupTekSDK& sdk, ToupCameraBranding branding,
                                                           util::TaskClock& clock) {
    return std::make_unique<ToupTekCameraDriver>(device_number, std::move(binding), sdk, std::move(branding), clock);
}

bool ToupCameraClaims::claim(const AlpacaDriver* owner, const std::string& serial, std::optional<int> replaces) {
    const int number = owner->get_device_number();
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& [driver, held] : serials_) {
        if (driver != owner && held.serial == serial && held.device_number != replaces) return false;
    }
    serials_.insert_or_assign(owner, Claim{number, serial});
    return true;
}

std::optional<int> ToupCameraClaims::owner_number(const std::string& serial) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& [driver, held] : serials_) {
        if (held.serial == serial) return held.device_number;
    }
    return std::nullopt;
}

void ToupCameraClaims::release(const AlpacaDriver* owner) {
    std::lock_guard<std::mutex> lock(mutex_);
    serials_.erase(owner);
}

ToupTekCameraSeams& seams_for_testing(CameraDriver& driver) {
    return dynamic_cast<ToupTekCameraDriver&>(driver).seams();
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CameraDriver& driver) {
    return dynamic_cast<ToupTekCameraDriver&>(driver).consume_link_lost_at_for_testing();
}

} // namespace alpacacore::vendor::touptek
