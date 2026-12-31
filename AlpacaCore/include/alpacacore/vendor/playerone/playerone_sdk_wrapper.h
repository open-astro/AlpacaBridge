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

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace alpacacore::vendor::playerone {

enum class PlayerOneBayerPattern {
    None,
    RG,
    BG,
    GR,
    GB
};

enum class PlayerOneGuideDirection {
    North = 0,
    South = 1,
    East = 2,
    West = 3
};

enum class PlayerOneImageFormat {
    Raw8,
    Raw16,
    Rgb24,
    Mono8,
    Unknown
};

// Subset of POACameraState mirrored so the public header does not pull in
// PlayerOneCamera.h. Values match the SDK enum.
enum class PlayerOneCameraState {
    Closed = 0,
    Opened = 1,
    Exposing = 2
};

struct PlayerOneCameraInfo {
    int index{};
    int camera_id{-1};         // SDK handle (POACameraProperties::cameraID)
    std::string name;          // cameraModelName + optional userCustomID
    std::string sensor_model;  // sensorModelName (e.g. "IMX462")
    std::string serial_number; // POACameraProperties::SN
    int max_width{};
    int max_height{};
    int bit_depth{};
    bool is_color{};
    bool is_usb3{};
    PlayerOneBayerPattern bayer{PlayerOneBayerPattern::None};
    double pixel_size_um{};
    std::vector<int> supported_bins;
    std::vector<PlayerOneImageFormat> supported_formats;
    bool has_st4_port{};
    bool has_cooler{};
};

// Capability snapshot built from POAGetConfigAttributes during connect.
// Holds only the fields the driver needs — we do not leak POAConfigAttributes.
struct PlayerOneConfigCaps {
    bool has_gain{};
    bool gain_writable{};
    long gain_min{};
    long gain_max{};
    long gain_default{};
    bool gain_supports_auto{};

    bool has_offset{};
    bool offset_writable{};
    long offset_min{};
    long offset_max{};
    long offset_default{};

    bool has_exposure{};        // POA_EXPOSURE (us, long)
    long exposure_min_us{};
    long exposure_max_us{};
    long exposure_default_us{};

    bool has_temperature{};     // POA_TEMPERATURE (float, read)
    bool has_cooler{};          // POA_COOLER
    bool has_target_temp{};     // POA_TARGET_TEMP
    long target_temp_min{};
    long target_temp_max{};
    bool has_cooler_power{};    // POA_COOLER_POWER
    bool has_egain{};           // POA_EGAIN
    bool has_usb_bandwidth{};   // POA_USB_BANDWIDTH_LIMIT
    long usb_bandwidth_min{};
    long usb_bandwidth_max{};
    bool has_fan_power{};
    bool fan_power_writable{};
    long fan_power_min{};
    long fan_power_max{};
    long fan_power_default{};
    bool has_heater_power{};
    bool heater_power_writable{};
    long heater_power_min{};
    long heater_power_max{};
    long heater_power_default{};
    bool has_guide_st4{};       // at least one of POA_GUIDE_NORTH/SOUTH/EAST/WEST
};

// Camera-driver SDK seam. It is deliberately non-owning: the implementation
// must outlive its driver and any operation started by that driver.
class PlayerOneSDK {
public:
    virtual std::string get_sdk_version() = 0;
    // All slots in SDK order. An unreadable slot fails the scan with AlpacaException.
    virtual std::vector<PlayerOneCameraInfo> enumerate_cameras() = 0;
    virtual void open_camera(int camera_id) = 0;
    // Closes an open another device still holds when it no longer reaches the camera (issue #3922): after a pull and a
    // replug the thermal switch can hold the old plug's open, which a camera's Connect would share. Asks the open for
    // the temperature: a reading below absolute zero, or a code that means the camera is gone, is a dead open. The
    // holders keep their count, and the next open_camera() opens the camera again. Nothing for a camera that is not
    // open or whose open answers. Call it only from a camera's Connect, when no exposure can run on the open.
    virtual void close_stale_open(int camera_id) = 0;
    virtual void init_camera(int camera_id) = 0;
    virtual void close_camera(int camera_id) = 0;
    // Whether a Player One USB device on the bus at this camera's open has since left it, replugged or not
    // (issue #3688, decision 0009 point 2): the evidence a pull and a replug that no call saw leaves. Reads only
    // sysfs; false for a camera that is not open and when sysfs cannot be read. Not matched to this camera alone (a
    // replug of another Player One USB device reads the same), so ask it only after a call failed.
    virtual bool camera_replugged(int camera_id) = 0;
    // Whether this camera has certainly left USB since its open: every Player One USB device on the bus then has gone
    // or been renumbered (issue #3897). For a check with no failed call behind it: a replug of another Player One
    // device (a guide camera, a Phoenix wheel) never answers true, and with one still on the bus a pull of this camera
    // answers false too. Reads only sysfs; false for a camera that is not open and when sysfs cannot be read.
    virtual bool camera_left_usb(int camera_id) = 0;
    virtual PlayerOneCameraInfo get_camera_properties_by_id(int camera_id) = 0;
    virtual PlayerOneConfigCaps probe_config_caps(int camera_id) = 0;
    virtual long get_config_int(int camera_id, int config_id, bool* is_auto = nullptr) = 0;
    virtual void set_config_int(int camera_id, int config_id, long value, bool is_auto = false) = 0;
    virtual double get_config_float(int camera_id, int config_id, bool* is_auto = nullptr) = 0;
    virtual bool get_config_bool(int camera_id, int config_id, bool* is_auto = nullptr) = 0;
    virtual void set_config_float(int camera_id, int config_id, double value, bool is_auto = false) = 0;
    virtual void set_config_bool(int camera_id, int config_id, bool value, bool is_auto = false) = 0;
    virtual PlayerOneImageFormat get_image_format(int camera_id) = 0;
    virtual void set_image_format(int camera_id, PlayerOneImageFormat format) = 0;
    virtual void get_image_size(int camera_id, int& width, int& height) = 0;
    virtual void set_image_size(int camera_id, int width, int height) = 0;
    virtual void get_image_start_pos(int camera_id, int& start_x, int& start_y) = 0;
    virtual void set_image_start_pos(int camera_id, int start_x, int start_y) = 0;
    virtual int get_image_bin(int camera_id) = 0;
    virtual void set_image_bin(int camera_id, int bin) = 0;
    virtual void start_exposure(int camera_id, bool single_frame) = 0;
    virtual void stop_exposure(int camera_id) = 0;
    virtual PlayerOneCameraState get_camera_state(int camera_id) = 0;
    virtual bool image_ready(int camera_id) = 0;
    virtual bool get_image_data(int camera_id, std::uint8_t* buffer, std::size_t buffer_size, int timeout_ms) = 0;
    virtual void pulse_guide_on(int camera_id, PlayerOneGuideDirection direction) = 0;
    virtual void pulse_guide_off(int camera_id, PlayerOneGuideDirection direction) = 0;
    virtual double get_temperature_c(int camera_id) = 0;
    virtual bool get_cooler_on(int camera_id) = 0;
    virtual void set_cooler_on(int camera_id, bool on) = 0;
    virtual int get_target_temp_c(int camera_id) = 0;
    virtual void set_target_temp_c(int camera_id, int target_c) = 0;
    virtual int get_cooler_power_percent(int camera_id) = 0;
    virtual double get_egain(int camera_id) = 0;
    virtual int get_heater_power_percent(int camera_id) = 0;
    virtual void set_heater_power_percent(int camera_id, int percent) = 0;
    virtual int get_fan_power_percent(int camera_id) = 0;
    virtual void set_fan_power_percent(int camera_id, int percent) = 0;

protected:
    ~PlayerOneSDK() = default;
};

/**
 * Thin wrapper around the Player One Camera SDK v3.11.0.
 *
 * - Singleton: enumeration state (POAGetCameraCount) is process-wide.
 * - A std::mutex serializes calls into the SDK. Blocking calls (get_image_data)
 *   release the mutex internally so abort / disconnect paths aren't wedged
 *   behind a long wait.
 * - Driver code tracks the SDK's int cameraID; the wrapper's open_camera /
 *   close_camera calls return no handle (the ID is all we need).
 *
 * POAErrors != POA_OK is translated to AlpacaException via throw_on_error().
 */
class PlayerOneSDKWrapper final : public PlayerOneSDK {
public:
    static PlayerOneSDKWrapper& instance();

    std::string get_sdk_version() override;
    int get_api_version();

    std::vector<PlayerOneCameraInfo> enumerate_cameras() override;

    // Opens + inits the camera. Open/close are reference-counted so the
    // camera and switch (dew heater / fan) devices can share one SDK handle:
    // the camera is physically closed only when the last user disconnects.
    void open_camera(int camera_id) override;
    void close_stale_open(int camera_id) override;
    void init_camera(int camera_id) override;
    void close_camera(int camera_id) override;
    bool camera_replugged(int camera_id) override;
    bool camera_left_usb(int camera_id) override;
    // Test-only: read the USB snapshots under root instead of /sys, for opens from now on (#3897).
    void set_sysfs_root_for_testing(const std::filesystem::path& root);

    // Re-read the properties struct for a specific ID (useful after setting
    // userCustomID or to pull serial_number once opened).
    PlayerOneCameraInfo get_camera_properties_by_id(int camera_id) override;

    // Capability probe — walks POAGetConfigAttributes(0..count).
    PlayerOneConfigCaps probe_config_caps(int camera_id) override;

    // Generic config access. Caller is responsible for knowing the value type.
    long get_config_int(int camera_id, int config_id, bool* is_auto = nullptr) override;
    double get_config_float(int camera_id, int config_id, bool* is_auto = nullptr) override;
    bool get_config_bool(int camera_id, int config_id, bool* is_auto = nullptr) override;
    void set_config_int(int camera_id, int config_id, long value, bool is_auto = false) override;
    void set_config_float(int camera_id, int config_id, double value, bool is_auto = false) override;
    void set_config_bool(int camera_id, int config_id, bool value, bool is_auto = false) override;

    // ROI / format / binning. After every setter, re-query (SDK may align).
    PlayerOneImageFormat get_image_format(int camera_id) override;
    void set_image_format(int camera_id, PlayerOneImageFormat format) override;
    void get_image_size(int camera_id, int& width, int& height) override;
    void set_image_size(int camera_id, int width, int height) override;
    void get_image_start_pos(int camera_id, int& start_x, int& start_y) override;
    void set_image_start_pos(int camera_id, int start_x, int start_y) override;
    int get_image_bin(int camera_id) override;
    void set_image_bin(int camera_id, int bin) override;

    // Exposure flow.
    void start_exposure(int camera_id, bool single_frame) override;
    void stop_exposure(int camera_id) override;
    PlayerOneCameraState get_camera_state(int camera_id) override;
    bool image_ready(int camera_id) override;

    // Blocks up to timeout_ms. Does NOT hold the wrapper mutex during the
    // wait. Throws on non-timeout errors. Returns true on success, false on
    // timeout.
    bool get_image_data(int camera_id, std::uint8_t* buffer, std::size_t buffer_size, int timeout_ms) override;

    // ST4 pulse guide low-level: driver handles duration via std::thread.
    // direction maps to POA_GUIDE_NORTH/SOUTH/EAST/WEST.
    void pulse_guide_on(int camera_id, PlayerOneGuideDirection direction) override;
    void pulse_guide_off(int camera_id, PlayerOneGuideDirection direction) override;

    // Cooler helpers (thin wrappers over set_config_*).
    double get_temperature_c(int camera_id) override;
    bool get_cooler_on(int camera_id) override;
    void set_cooler_on(int camera_id, bool on) override;
    int get_target_temp_c(int camera_id) override;
    void set_target_temp_c(int camera_id, int target_c) override;
    int get_cooler_power_percent(int camera_id) override;
    double get_egain(int camera_id) override;

    // Dew heater ("lens heater") and radiator fan power, percent [0-100].
    int get_heater_power_percent(int camera_id) override;
    void set_heater_power_percent(int camera_id, int percent) override;
    int get_fan_power_percent(int camera_id) override;
    void set_fan_power_percent(int camera_id, int percent) override;

    // Sensor mode (optional — 0 means not supported).
    int get_sensor_mode_count(int camera_id);

private:
    class Impl;
    std::unique_ptr<Impl> pimpl_;

    PlayerOneSDKWrapper();
    ~PlayerOneSDKWrapper();
};

} // namespace alpacacore::vendor::playerone
