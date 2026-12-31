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

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/shared_link.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::vendor::celestron {

struct CelestronPortInfo {
    std::string port_path;       // e.g., "/dev/ttyUSB1"
    std::string device_id;       // e.g., "usb-Prolific_Technology_Inc._USB-Serial_Controller_D-if00-port0"
    std::string firmware_version; // HC firmware version from probe, e.g., "5.35"
};

// Scans /dev/serial/by-id/ for Prolific/FTDI/CP210x USB-serial adapters,
// probes each with NexStar echo command to identify Celestron mounts.
std::vector<CelestronPortInfo> enumerate_celestron_ports();

/// Test seam for enumerate_celestron_ports(): @p roots is where the scan looks. A default-constructed
/// value restores the real paths.
struct CelestronScanHooks {
    catalog::AttachedDeviceRoots roots;
};
void set_celestron_scan_hooks_for_testing(CelestronScanHooks hooks);

/// The USB descriptor tokens of a Celestron mount adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& celestron_usb_tokens();

enum class ConnectionType {
    Serial,
    Network
};

struct ConnectionInfo {
    ConnectionType type = ConnectionType::Serial;

    // Serial connection
    std::string port_path;
    int baud_rate = 9600;

    // Network connection
    std::string host;
    int tcp_port = 2000;

    // Per-command response timeout (NexStar spec says up to 3.5s worst case)
    int response_timeout_ms = 5000;
};

struct LocationInfo {
    double latitude_degrees = 0.0;
    double longitude_degrees = 0.0;
};

struct TimeInfo {
    int hour = 0;
    int minute = 0;
    int second = 0;
    int month = 1;
    int day = 1;
    int year = 0; // two-digit year (e.g., 25 for 2025)
    int timezone_offset_minutes = 0;
    bool dst_enabled = false;
};

/// There is one link per process. Each driver has a wrapper object of its own on it, which knows the session that its
/// connect() opened (util::SharedLink, #3906): once another object has connected, its exchanges fail with NotConnected,
/// its disconnect() does nothing, link_alive() is false and link_fault() keeps its own reason until the link of a
/// second object is lost too (one fault text per link), then it is empty.
class CelestronProtocolWrapper {
public:
    /// A driver's own object on the one link, with no session yet.
    CelestronProtocolWrapper();
    ~CelestronProtocolWrapper();
    CelestronProtocolWrapper(const CelestronProtocolWrapper&) = delete;
    CelestronProtocolWrapper& operator=(const CelestronProtocolWrapper&) = delete;

    /// The object that acts on whatever session there is: its disconnect() closes any driver's link.
    static CelestronProtocolWrapper& instance();

    /// Over TCP the lookup and the connect go through util::connect_tcp() (#2712): they end within 7000 ms,
    /// or within 50 ms of @p cancel being set (the driver's AsyncConnectable::connect_cancel()).
    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel = nullptr);
    void disconnect() noexcept;
    bool is_connected() const;
    /// Why the last connect() returned false, written for the operator (a port
    /// another device holds, a failed open); empty when no reason is known.
    std::string last_connect_error() const;
    /// False once an exchange over serial has seen the port gone (a hangup on a read, or EIO/ENXIO/ENODEV/EBADF on a
    /// write: the util::SerialLink verdict since #2262); the port is then already released and the exchange threw
    /// NotConnected (decision 0009 rule 2a). Cleared by the next connect(). Lock-free.
    bool link_alive() const noexcept;
    /// Why the link was lost, or empty; kept until the next connect() for the driver's get_link_fault() (decision
    /// 0009 rule 5). Takes only a small text mutex that no exchange holds, so it never waits on the wire.
    std::string link_fault() const;

    std::string send_command(const std::string& command, bool require_hash_terminator = true,
                             int timeout_ms_override = 0);
    void send_command_blind(const std::string& command);

    std::string get_handset_firmware_version();
    int get_model_id();
    std::string get_model_name();
    /// Accepts binary or ASCII 0/1. A malformed reply is a driver error.
    bool is_aligned();
    bool is_goto_in_progress();
    void cancel_goto();
    int get_tracking_mode();
    void set_tracking_mode(int mode);
    void move_axis_fixed_rate(int axis, int rate);
    void move_axis_variable_rate(int axis, double rate_deg_per_sec);
    /// The last commands before disconnect() (#3904): the rate-0 frames of each given axis. All their replies together
    /// get @p budget; once one is late the rest are written without waiting. Throws when a write failed or a reply is
    /// missing, so the stop is not known to have arrived.
    void stop_axes_before_close(bool ra, bool dec, std::chrono::milliseconds budget);

    std::pair<uint32_t, uint32_t> get_ra_dec_raw(bool precise);
    std::pair<uint32_t, uint32_t> get_alt_az_raw(bool precise);
    void goto_ra_dec_raw(uint32_t ra_raw, uint32_t dec_raw, bool precise);
    void sync_ra_dec_raw(uint32_t ra_raw, uint32_t dec_raw, bool precise);

    // MC_LEVEL_START / MC_LEVEL_DONE — hardware home (both axes).
    // Moves each axis to its physical home/index switch position.
    // Supported on mounts with hardware home switches (CGX, CGX-L, CGE Pro).
    void level_start(int axis);
    bool is_level_done(int axis);

    // Known AUX bus device addresses.
    static constexpr int DEV_RA_MC    = 0x10;
    static constexpr int DEV_DEC_MC   = 0x11;
    static constexpr int DEV_FOCUSER  = 0x12;
    static constexpr int DEV_HC       = 0x04;
    static constexpr int DEV_HC_PLUS  = 0x0D;
    static constexpr int DEV_GPS      = 0xB0;
    static constexpr int DEV_RTC      = 0xB2;
    static constexpr int DEV_WIFI     = 0xB5;
    static constexpr int DEV_BAT      = 0xB6;
    static constexpr int DEV_DEW      = 0x17;
    static constexpr int DEV_LIGHT    = 0xBF;
    static constexpr int DEV_RA_SW    = 0x30;
    static constexpr int DEV_DEC_SW   = 0x31;
    static constexpr int DEV_DEC_AG   = 0x32;

    struct BusDevice {
        int address = 0;
        std::string name;
        std::string firmware_version;
    };

    // Scans known device addresses and returns those that respond.
    std::vector<BusDevice> probe_bus();

    // Pulse guiding via MTR_AUX_GUIDE (0x26).
    // velocity: signed percentage of sidereal rate (-100 to +100).
    // duration_cs: time in centiseconds (10ms units, max 255 = 2550ms).
    void pulse_guide_axis(int axis, int velocity, int duration_cs);

    // Pier side via HC 'p' command. Returns 'W' (west/normal) or 'E' (east/through-the-pole).
    char get_pier_side();

    // Autoguide rate (percentage of sidereal).
    void set_autoguide_rate(int axis, double percent);

    // Slew completion polling via MC pass-through (per-axis, more granular than 'L').
    bool is_slew_done(int axis);

    // MC_GET_POSITION (0x01) — read 24-bit encoder position directly from motor controller.
    // Use when HC is unavailable (fw 0.0) and 'E'/'e' commands return zeroes.
    uint32_t get_mc_position(int axis);

    // MC_GOTO_FAST (0x02) — pass-through GOTO at max rate, bypasses HC.
    void mc_goto_fast(int axis, uint32_t position);

    // MC_SET_POSITION (0x04) — set position counter without moving (pass-through Sync).
    void mc_set_position(int axis, uint32_t position);

    // GPS module on the AUX bus (device 0xB0) via pass-through: GPS_LINKED (0x37) and the receiver's own
    // GPS_GET_LAT (0x01) / GPS_GET_LONG (0x02). Unlike get_location() (the hand controller's stored site),
    // these read the GPS module. The coordinates are valid only while linked is true.
    struct GpsReading {
        bool linked = false;
        double latitude_degrees = 0.0;   // north positive
        double longitude_degrees = 0.0;  // east positive
    };
    GpsReading get_gps_reading();

    LocationInfo get_location();
    void set_location(const LocationInfo& info);
    TimeInfo get_time();
    void set_time(const TimeInfo& info);
    /// Calls `prepare` under the per-link I/O lock and writes the time it returns in that same exchange, so no
    /// other command (a motion command included) reaches the mount between the caller's check and the write.
    /// Returns false, with nothing sent, when `prepare` returns nullopt. `prepare` must not call this wrapper.
    bool set_time_if(const std::function<std::optional<TimeInfo>()>& prepare);

    /// The hand controller's answer to `J`, read inside set_time_if_alignment_checked()'s exchange.
    struct AlignmentAnswer {
        bool answered = false;  // false: `J` threw or answered a byte other than 0 or 1, and `error` says why
        bool aligned = false;   // meaningful only when answered
        std::string error;
    };
    /// set_time_if() with the alignment query first: sends `J` under the same per-link I/O lock, then calls
    /// `prepare` with the answer, so no command (a client's alignment or a motion) reaches the mount between the
    /// query, the caller's checks and the write. A failed `J` does not throw; `prepare` gets answered == false.
    /// Returns false, with no time write sent, when `prepare` returns nullopt. `prepare` must not call this wrapper.
    bool set_time_if_alignment_checked(const std::function<std::optional<TimeInfo>(const AlignmentAnswer&)>& prepare);

private:
    class Impl;
    explicit CelestronProtocolWrapper(bool any_session);
    static const std::shared_ptr<Impl>& shared_impl();
    util::SharedLinkHandle<Impl> pimpl_;
};

} // namespace alpacacore::vendor::celestron
