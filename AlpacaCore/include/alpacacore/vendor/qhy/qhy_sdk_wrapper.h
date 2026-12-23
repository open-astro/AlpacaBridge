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

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/util/error_handling.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::vendor::qhy {

namespace detail {
struct LibusbCalls;
}

using CoolerOffAction = std::function<void()>;

/**
 * @brief Basic camera info returned by enumeration (no open required).
 *
 * Full chip info (pixel size, dimensions, capabilities) is populated after
 * the camera is opened and initialized via get_chip_info().
 */
struct QHYCameraInfo {
    std::string camera_id;        //!< unique string ID from SDK (e.g., "QHY600-Pro-M-c7b72b")
    std::string model;            //!< camera model name (e.g., "QHY600-Pro-M")
    uint32_t max_width{};         //!< maximum image width in pixels
    uint32_t max_height{};        //!< maximum image height in pixels
    double pixel_size_x_um{};     //!< pixel width in microns
    double pixel_size_y_um{};     //!< pixel height in microns
    uint32_t bpp{};               //!< bits per pixel (native depth)
    bool is_color{};              //!< true if Bayer color sensor
    uint32_t bayer_pattern{};     //!< BAYER_ID from SDK: BAYER_GB=1, BAYER_GR=2, BAYER_BG=3, BAYER_RG=4 (0 = monochrome)
    bool has_cooler{};            //!< true if camera has TEC cooler
    bool has_st4_port{};          //!< true if camera has ST-4 guide port
    bool has_shutter{};           //!< true if camera has mechanical shutter
};

/**
 * @brief Min/max/step range for a camera control parameter.
 */
struct QHYControlRange {
    double min{};
    double max{};
    double step{};
    bool available{};
};

/**
 * @brief QHY CONTROL_ID constants mirrored from qhyccdstruct.h.
 *
 * These allow the camera driver to reference controls without including
 * the QHY SDK headers directly.
 */
namespace control {
    constexpr int BRIGHTNESS        = 0;
    constexpr int CONTRAST          = 1;
    constexpr int GAIN              = 6;
    constexpr int OFFSET            = 7;
    constexpr int EXPOSURE          = 8;   //!< exposure time in microseconds
    constexpr int SPEED             = 9;
    constexpr int TRANSFERBIT       = 10;
    constexpr int CURTEMP           = 14;  //!< current CCD temperature (Celsius)
    constexpr int CURPWM            = 15;  //!< current cooler PWM (0-100)
    constexpr int MANULPWM          = 16;  //!< manual cooler PWM set
    constexpr int COOLER            = 18;  //!< capability: has cooler
    constexpr int ST4PORT           = 19;  //!< capability: has ST-4 port
    constexpr int CAM_COLOR         = 20;  //!< capability: is color camera
    constexpr int BIN1X1            = 21;  //!< capability: 1x1 binning
    constexpr int BIN2X2            = 22;  //!< capability: 2x2 binning
    constexpr int BIN3X3            = 23;  //!< capability: 3x3 binning
    constexpr int BIN4X4            = 24;  //!< capability: 4x4 binning
    constexpr int MECHANICALSHUTTER = 25;  //!< capability: mechanical shutter
    constexpr int CFWPORT = 17;            //!< capability: has color filter wheel port
    constexpr int CHIPTEMP          = 32;  //!< capability: chip temperature sensor
    constexpr int BITS8             = 34;  //!< capability: 8-bit output
    constexpr int BITS16            = 35;  //!< capability: 16-bit output
    constexpr int CFWSLOTSNUM = 44;        //!< query: color filter wheel slot count
    constexpr int IS_EXPOSING_DONE  = 45;  //!< poll: 1 if exposure complete
} // namespace control

/**
 * @brief QHY guide port direction constants (QHY convention).
 *
 * Note: Differs from Alpaca (0=North, 1=South, 2=East, 3=West).
 * QHY guide direction mapping:
 *   0 = EAST  (RA+)
 *   1 = NORTH (Dec+)
 *   2 = SOUTH (Dec-)
 *   3 = WEST  (RA-)
 */
namespace guide_direction {
    constexpr uint32_t EAST  = 0;
    constexpr uint32_t NORTH = 1;
    constexpr uint32_t SOUTH = 2;
    constexpr uint32_t WEST  = 3;
} // namespace guide_direction

/// Asked once the call owns the camera, right before the SDK call starts; false never starts it. Empty: always wanted.
/// It runs with the wrapper's call mutex held, so it takes no driver lock (issue #3910).
using StillWanted = std::function<bool()>;

/**
 * @brief Abstract interface over the QHYCCD SDK operations the drivers use.
 *
 * This is the fault-injection seam (issue #321): production code talks to the
 * QHYSDKWrapper singleton below; tests substitute a scripted fake
 * (AlpacaCore/tests/fake_qhy_sdk.h) that can throw from any specific call,
 * return canned enumerations/positions, and count opens vs closes — so the
 * connect paths are exercisable without hardware. The QHY SDK is the one
 * vendor blob that cannot run at all on a USB-less host: the first libqhyccd
 * call spawns PnpEventListenerThread, which segfaults in
 * libusb_hotplug_register_callback when libusb_init failed. Any QHY connect
 * or `[stress]` test therefore MUST run against the fake and never touch the
 * singleton — that is the rule for anything added here, not a description of
 * current coverage: the connect tests on this branch follow it, and the
 * `[stress]` registration (issue #321) has to satisfy it before the two QHY
 * entries can come off the allow-list in check_stress_registration.py.
 * Each create_qhy_* factory has an overload taking a QHYSDK&; the
 * default overload passes the singleton.
 *
 * Contract notes for implementors (fakes included):
 * - Methods report failure by THROWING AlpacaException, never by return code
 *   (except the documented bool returns on get_camera_model, get_chip_info,
 *   is_control_available, start_single_frame and get_single_frame).
 * - QHYCCD_ERROR_DEVICELOSE, the removal code, is NotConnected on every call that reports a code (issues #1985, #3254):
 *   the drivers treat it as a lost link (decision 0009 point 2(a)). A bare USB pull answers the generic error
 *   instead, which the drivers tell from a failed call by asking is_camera_listed() whether the camera is listed.
 * - open_camera/close_camera are reference-counted per camera_id: the physical
 *   open happens on the first opener and the physical close when the last
 *   owner releases, so a camera driver and the CFW driver on the same physical
 *   device (e.g. the miniCam8M's integrated wheel) each get an independent
 *   open/close lifecycle over one shared handle.
 * - A fake MUST NOT block in any method. The camera driver joins its exposure
 *   body and its temperature, telemetry, cooler-off and pulse-guide bodies with
 *   no time bound (issue #1736), so a blocking fake hangs its disconnect or
 *   teardown.
 *
 * LIFETIME: drivers hold a plain QHYSDK&, so the SDK object MUST outlive every driver constructed
 * on it. Declare the fake before the driver (locals destroy in reverse order);
 * never stash a driver beyond the fake's scope.
 */
class QHYSDK {
public:
    // Destructor is protected and NON-virtual (below), not public and virtual:
    // nothing ever owns a QHYSDK*. Drivers hold a QHYSDK&, and every
    // implementation is either a function-local static
    // (QHYSDKWrapper) or a stack object (FakeQHYSDK, LockedQHYSDK). A public
    // virtual destructor here would make `delete static_cast<QHYSDK*>(&...)`
    // compile against the singleton, since access for delete is checked on the
    // static type.

    // ── Enumeration ──────────────────────────────────────────────────────────

    /**
     * @brief Scan and enumerate connected QHY cameras.
     *
     * Returns basic info (camera_id + model) for each camera found.
     * Chip dimensions and capabilities require calling get_chip_info() after
     * open_camera() + init_camera().
     */
    virtual std::vector<QHYCameraInfo> enumerate_cameras() = 0;

    /**
     * @brief Whether the SDK's camera list still holds @p camera_id (issue #3254, decision 0009 point 2).
     *
     * The evidence a bare USB pull leaves, which answers the generic error instead of a removal code. A slot the SDK
     * cannot read counts as this camera.
     * @throws AlpacaException DriverException when the scan itself failed: a failed scan is no evidence.
     */
    virtual bool is_camera_listed(const std::string& camera_id) = 0;

    /**
     * @brief Whether a QHY USB device on the bus at this camera's open has since left it, replugged or not
     * (issue #3688, decision 0009 point 2).
     *
     * The evidence a pull and replug leaves: the camera is listed again, but the kernel renumbered its device, so
     * the open handle is dead. Reads only sysfs. False for a camera that is not open, and when sysfs cannot be read.
     * Not matched to this camera alone: a replug of another QHY USB device reads the same, so it is asked only after a
     * call failed.
     */
    virtual bool camera_replugged(const std::string& camera_id) = 0;

    /**
     * @brief Whether this camera has certainly left USB since its open: every QHY USB device on the bus then has gone
     * or been renumbered (issues #3526, #3878).
     *
     * For a check with no failed call behind it: a replug of another QHY device (a guide camera) never answers true.
     * With another QHY device still on the bus a pull of this camera answers false too, and only a failed call finds
     * it. Reads only sysfs and never waits behind an open or an SDK call. False for a camera that is not open, and when
     * sysfs cannot be read. The integrated wheel asks it from an idle Position read, at most once a second; move_cfw()
     * and get_cfw_position() ask it before they reach the SDK and throw NotConnected when it answers true.
     */
    virtual bool camera_left_usb(const std::string& camera_id) = 0;

    /**
     * @brief Get the model name for a camera ID without opening it.
     */
    virtual bool get_camera_model(const std::string& camera_id, std::string& model) = 0;

    // ── Lifecycle ─────────────────────────────────────────────────────────────

    /**
     * @brief Open (or share) the physical handle for a camera.
     *
     * Reference-counted by camera_id: a camera driver and an accessory driver
     * on the same physical device (e.g. the miniCam8M's integrated CFW) can
     * both call this for the same id and each get an independent open/close
     * lifecycle -- the underlying OpenQHYCCD fires once, on the first opener,
     * and CloseQHYCCD only when the last owner calls close_camera().
     */
    virtual void open_camera(const std::string& camera_id) = 0;
    virtual void init_camera(const std::string& camera_id) = 0;
    virtual void close_camera(const std::string& camera_id) = 0;

    /**
     * @brief Register the exposure worker's liveness flag for a camera_id.
     *
     * The camera driver calls this once per exposure, with a flag that is true
     * until its exposure body leaves the SDK, so open_camera() below can refuse
     * to open a SECOND physical handle to the same device while an exposure
     * call might still be in flight on the OLD handle -- through the camera
     * driver's own reconnect or the paired CFW driver reconnecting
     * independently (they share one physical handle). Since #1736 the camera
     * driver joins its body before it closes, so the refusal is a backstop.
     * Stored outside the handle map so it survives that map entry being
     * erased by close_camera() -- which is exactly the moment it's needed.
     */
    virtual void register_exposure_worker(const std::string& camera_id,
                                          std::shared_ptr<std::atomic<bool>> running_flag) = 0;

    // ── Chip info (requires open + init) ────────────────────────────────────

    /**
     * @brief Populate full QHYCameraInfo after open+init.
     *
     * Calls GetQHYCCDChipInfo and capability checks.
     */
    virtual bool get_chip_info(const std::string& camera_id, QHYCameraInfo& info) = 0;

    // ── Control parameters ───────────────────────────────────────────────────

    virtual bool is_control_available(const std::string& camera_id, int control_id) = 0;
    virtual double get_param(const std::string& camera_id, int control_id) = 0;
    virtual QHYControlRange get_param_range(const std::string& camera_id, int control_id) = 0;
    virtual void set_param(const std::string& camera_id, int control_id, double value) = 0;

    // Retain this physical handle now; the returned action may run after logical close.
    virtual CoolerOffAction prepare_cooler_off(const std::string& camera_id,
                                               std::shared_ptr<std::atomic<bool>> running_flag) = 0;

    // ── Image configuration ──────────────────────────────────────────────────

    virtual void set_resolution(const std::string& camera_id, uint32_t start_x, uint32_t start_y, uint32_t width,
                                uint32_t height) = 0;
    virtual void set_bin_mode(const std::string& camera_id, uint32_t wbin, uint32_t hbin) = 0;
    virtual void set_bits_mode(const std::string& camera_id, uint32_t bits) = 0;
    virtual uint32_t get_mem_length(const std::string& camera_id) = 0;

    // ── Exposure ─────────────────────────────────────────────────────────────

    /**
     * @brief Start a single frame exposure.
     * @return true if SDK returned QHYCCD_READ_DIRECTLY (old cameras — read immediately)
     */
    virtual bool start_single_frame(const std::string& camera_id) = 0;

    /**
     * @brief GetQHYCCDExposureRemaining: 100 or less means the exposure is over (qhyccd.h). Does not block.
     */
    virtual uint32_t get_exposure_remaining(const std::string& camera_id) = 0;

    /**
     * @brief Blocking call that waits for a single frame and copies it into buffer.
     *
     * buffer must be pre-allocated to at least get_mem_length() bytes.
     * @param still_wanted  see StillWanted: false never starts the read
     * @return true on success, false on failure or when the read was not started
     */
    virtual bool get_single_frame(const std::string& camera_id, uint8_t* buffer, uint32_t& width, uint32_t& height,
                                  uint32_t& bpp, uint32_t& channels, const StillWanted& still_wanted = nullptr) = 0;

    /**
     * @brief Bounds get_single_frame() in the SDK (SetQHYCCDSingleFrameTimeOut). Best effort.
     *
     * A camera that refuses the write keeps the SDK's 60 s default: logged, not thrown. A removed camera throws.
     */
    virtual void set_single_frame_timeout(const std::string& camera_id, uint32_t timeout_ms) = 0;

    /**
     * @brief Cancel the current exposure (and discard the frame).
     *
     * Uses CancelQHYCCDExposingAndReadout — all cameras support this.
     */
    virtual void cancel_exposure(const std::string& camera_id) = 0;

    // ── Guide port ──────────────────────────────────────────────────────────

    /**
     * @brief Issue a pulse guide command.
     *
     * @param qhy_direction  QHY direction: EAST=0, NORTH=1, SOUTH=2, WEST=3
     * @param duration_ms    Duration in milliseconds
     * @param still_wanted   see StillWanted: false never starts the pulse
     * @return false when the pulse was not started
     */
    virtual bool guide(const std::string& camera_id, uint32_t qhy_direction, uint16_t duration_ms,
                       const StillWanted& still_wanted = nullptr) = 0;

    // ── Temperature ──────────────────────────────────────────────────────────

    /**
     * @brief Drive the TEC toward target_temp_c using the SDK's PID controller.
     *
     * Must be called periodically (approximately every second) while cooling
     * is active.
     */
    virtual void control_temp(const std::string& camera_id, double target_temp_c) = 0;

    // ── Filter wheel (integrated CFW) ────────────────────────────────────────

    /**
     * @brief Move the integrated color filter wheel to a slot.
     * @param position 0-based slot index.
     * @throws AlpacaException NotConnected for QHYCCD_ERROR_DEVICELOSE (the camera is gone, issue #1985),
     *         DriverException for any other failure.
     */
    virtual void move_cfw(const std::string& camera_id, int position) = 0;

    /**
     * @brief Read the CFW's current settled position.
     * @return 0-based slot index, or -1 if the wheel is still moving/unsettled or the read failed.
     * @throws AlpacaException NotConnected for QHYCCD_ERROR_DEVICELOSE (the camera is gone, issue #1985).
     */
    virtual int get_cfw_position(const std::string& camera_id) = 0;

    // ── Readout modes ────────────────────────────────────────────────────────

    virtual uint32_t get_num_readout_modes(const std::string& camera_id) = 0;
    virtual std::string get_readout_mode_name(const std::string& camera_id, uint32_t mode_index) = 0;
    virtual void set_readout_mode(const std::string& camera_id, uint32_t mode_index) = 0;

    // ── Misc ─────────────────────────────────────────────────────────────────

    virtual std::string get_sdk_version() = 0;

protected:
    // See the note at the top of the class: protected + non-virtual, so no
    // caller can delete through a QHYSDK*, while every implementation is still
    // destroyed normally through its own static type.
    ~QHYSDK() = default;
};

/**
 * @brief Singleton wrapper around the QHYCCD SDK.
 *
 * Manages SDK resource lifetime (InitQHYCCDResource / ReleaseQHYCCDResource),
 * camera handle lifecycle, and exposes all per-camera SDK operations.
 * SDK headers are not exposed; all types are standard C++.
 *
 * The SDK resource comes up lazily, on the first call that needs it, rather
 * than in the constructor — see Impl's constructor comment in the .cpp for
 * why (constructing this must never crash a USB-less host).
 */
/// How long the unplug gate waits (#3878).
struct QHYUnplugLimits {
    /// An unplug, for our SDK calls in progress: longer than the longest, a guide pulse. After it the SDK goes on as it
    /// did without the gate, so a call that never returns cannot stop its hotplug thread for good.
    std::chrono::milliseconds calls = std::chrono::milliseconds(kDefaultMaxPulseGuideMs) + std::chrono::seconds(10);
    /// A close or a scan, for the SDK's own teardown of a camera that left, which takes milliseconds.
    std::chrono::milliseconds teardown = std::chrono::seconds(1);
};

class QHYSDKWrapper final : public QHYSDK {
public:
    static QHYSDKWrapper& instance();

    std::vector<QHYCameraInfo> enumerate_cameras() override;
    bool is_camera_listed(const std::string& camera_id) override;
    bool camera_replugged(const std::string& camera_id) override;
    bool camera_left_usb(const std::string& camera_id) override;
    /// Test-only: read the USB snapshots under @p root instead of /sys, for opens from now on (#3878).
    void set_sysfs_root_for_testing(const std::filesystem::path& root);
    /// Test-only: the libusb calls the unplug gate uses, for opens from now on, and its limits (#3878). Empty calls
    /// look the library up again.
    void set_libusb_for_testing(const detail::LibusbCalls& calls, const QHYUnplugLimits& limits = {});
    bool get_camera_model(const std::string& camera_id, std::string& model) override;

    void open_camera(const std::string& camera_id) override;
    void init_camera(const std::string& camera_id) override;
    void close_camera(const std::string& camera_id) override;
    void register_exposure_worker(const std::string& camera_id,
                                  std::shared_ptr<std::atomic<bool>> running_flag) override;

    bool get_chip_info(const std::string& camera_id, QHYCameraInfo& info) override;

    bool is_control_available(const std::string& camera_id, int control_id) override;
    double get_param(const std::string& camera_id, int control_id) override;
    QHYControlRange get_param_range(const std::string& camera_id, int control_id) override;
    void set_param(const std::string& camera_id, int control_id, double value) override;
    CoolerOffAction prepare_cooler_off(const std::string& camera_id,
                                       std::shared_ptr<std::atomic<bool>> running_flag) override;

    void set_resolution(const std::string& camera_id, uint32_t start_x, uint32_t start_y, uint32_t width,
                        uint32_t height) override;
    void set_bin_mode(const std::string& camera_id, uint32_t wbin, uint32_t hbin) override;
    void set_bits_mode(const std::string& camera_id, uint32_t bits) override;
    uint32_t get_mem_length(const std::string& camera_id) override;

    bool start_single_frame(const std::string& camera_id) override;
    uint32_t get_exposure_remaining(const std::string& camera_id) override;
    bool get_single_frame(const std::string& camera_id, uint8_t* buffer, uint32_t& width, uint32_t& height,
                          uint32_t& bpp, uint32_t& channels, const StillWanted& still_wanted = nullptr) override;
    void set_single_frame_timeout(const std::string& camera_id, uint32_t timeout_ms) override;
    void cancel_exposure(const std::string& camera_id) override;

    bool guide(const std::string& camera_id, uint32_t qhy_direction, uint16_t duration_ms,
               const StillWanted& still_wanted = nullptr) override;

    void control_temp(const std::string& camera_id, double target_temp_c) override;

    void move_cfw(const std::string& camera_id, int position) override;
    int get_cfw_position(const std::string& camera_id) override;

    uint32_t get_num_readout_modes(const std::string& camera_id) override;
    std::string get_readout_mode_name(const std::string& camera_id, uint32_t mode_index) override;
    void set_readout_mode(const std::string& camera_id, uint32_t mode_index) override;

    std::string get_sdk_version() override;

private:
    class Impl;
    std::unique_ptr<Impl> pimpl_;

    QHYSDKWrapper();
    // No `override`: QHYSDK's destructor is protected and non-virtual, so this
    // does not override anything. It still runs on the function-local static's
    // destruction at exit, which is the only way this object is ever destroyed.
    ~QHYSDKWrapper();

    QHYSDKWrapper(const QHYSDKWrapper&) = delete;
    QHYSDKWrapper& operator=(const QHYSDKWrapper&) = delete;
};

/// QHYCCD_ERROR (0xFFFFFFFF) as QHYSDK::get_param() returns it: GetQHYCCDParam()
/// answers it for an unsupported control or a failed read.
inline constexpr double kParamReadError = 4294967295.0;

/**
 * @brief Convert a QHYSDK::get_param() result to int (issue #510).
 *
 * A plain static_cast<int> of the QHYCCD_ERROR sentinel, or of any double
 * outside int's range, is undefined behaviour. Throws DriverException
 * ("QHY SDK returned no value for <control_name>") when the value is not
 * finite, is the sentinel, or is outside [INT_MIN, INT_MAX]; otherwise
 * returns the value truncated toward zero.
 */
inline int param_to_int(double value, std::string_view control_name) {
    if (!std::isfinite(value) || value == kParamReadError ||
        value < static_cast<double>(std::numeric_limits<int>::min()) ||
        value > static_cast<double>(std::numeric_limits<int>::max())) {
        throw AlpacaException("QHY SDK returned no value for " + std::string(control_name),
                              AlpacaError::DriverException);
    }
    return static_cast<int>(value);
}

} // namespace alpacacore::vendor::qhy
