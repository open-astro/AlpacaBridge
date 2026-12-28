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
#include <alpacacore/util/tcp_connect.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::vendor::zwo {

enum class ConnectionType {
    Serial,
    Network,
    // Auto-detect the transport: probe USB serial ports first, then the
    // mount's WiFi access point, and connect to whatever ZWO mount answers.
    Auto
};

/// A model this driver can name. Display only (#2204): an unlisted model still connects, as "ZWO Telescope".
bool is_zwo_mount_model(std::string_view model);

// A ZWO mount discovered by enumerate_zwo_mounts(): any model that answers :GVP# with a valid :GMA# serial,
// verified by a hash-terminated :GVP reply on either transport.
struct ZWODeviceInfo {
    ConnectionType type = ConnectionType::Serial;
    std::string port_path;   // serial transport
    std::string host;        // network transport
    int tcp_port = 4030;     // network transport
    std::string model_name;  // e.g. "AM5N" from :GVP
    std::string label;       // by-id symlink name, the port for a raw node, or "WiFi AP"
};

struct ConnectionInfo {
    ConnectionType type = ConnectionType::Serial;

    // Serial connection
    std::string port_path;
    int baud_rate = 9600;

    // Network connection
    std::string host;
    int tcp_port = 4030;

    // Per-command timeout
    int response_timeout_ms = 5000;
};

/// The USB descriptor tokens of a ZWO mount's own USB port: the raw-node filter of the scan below matches them, and
/// the catalog registers them as the telescope's USB identity for the attacheddevices listing (#2312).
const std::vector<std::string>& zwo_mount_usb_tokens();

/// The mount's Wi-Fi endpoint Auto probes after the serial scan. The defaults are the hand controller's access
/// point (protocol docs: 192.168.4.1, TCP 4030); a test points it at a loopback mount.
struct ZwoWifiTarget {
    std::string host = "192.168.4.1";
    int port = 4030;
};

/// Enumerate ZWO mounts reachable on this host for ConnectionType::Auto: the shared serial scan
/// (util::scan_serial_ports, decision 0029) over @p roots, then the Wi-Fi endpoint. Serial results come first,
/// in scan order (a port a connected ZWO mount holds keeps its place with no model), then Wi-Fi.
/// @p probe_timeout_ms bounds each reply wait of a probe, serial and Wi-Fi alike.
std::vector<ZWODeviceInfo> enumerate_zwo_mounts(int probe_timeout_ms = 1500,
                                                const catalog::AttachedDeviceRoots& roots = {},
                                                const ZwoWifiTarget& wifi = {});

enum class MountMode {
    Unknown,
    Equatorial,
    AltAzimuth
};

// The start of the error goto_target() throws when ":MS" gets no reply or "N/A" (#2408): the driver stops the mount.
inline constexpr std::string_view kGotoNotConfirmed = "GOTO not confirmed";

struct EquatorialCoordinates {
    double ra_hours = 0.0;
    double dec_degrees = 0.0;
};

struct HorizontalCoordinates {
    double azimuth_degrees = 0.0;
    double altitude_degrees = 0.0;
};

struct SiteInfo {
    double latitude_degrees = 0.0;
    double longitude_degrees = 0.0;  // East-positive; the wrapper converts the west-positive wire value.
};

struct TimeInfo {
    int month = 1;
    int day = 1;
    int year = 2000;
    int hour = 0;
    int minute = 0;
    int second = 0;
    int timezone_offset_minutes = 0;
};

struct StatusInfo {
    bool no_tracking = false;
    bool stop_or_tracking = false;
    bool low_power = false;
    bool at_home = false;
    MountMode mode = MountMode::Unknown;
    bool ra_stall = false;
    bool dec_stall = false;
    bool ra_guiding = false;
    bool dec_guiding = false;
    std::string raw;
};

enum class ParkStatus {
    Unknown = -1,
    NotParked = 0,
    InProgress = 1,
    Completed = 2,
    Error = 3
};

class ZWOMountProtocolWrapper {
public:
    // Driver links require identity admission under the I/O lock; raw transport users keep the default mode.
    // @p resolver looks up a host name for the explicit network connect (default getaddrinfo); a test injects a slow
    // one. The network connect budget covers lookup, ownership and the TCP handshake together (#2711).
    // @p roots and @p wifi are where ConnectionType::Auto looks (enumerate_zwo_mounts); the defaults are the real ones.
    explicit ZWOMountProtocolWrapper(bool require_identity = false, catalog::AttachedDeviceRoots roots = {},
                                     ZwoWifiTarget wifi = {}, util::TcpResolver resolver = {},
                                     int network_connect_timeout_ms = 7000);
    ~ZWOMountProtocolWrapper();
    ZWOMountProtocolWrapper(const ZWOMountProtocolWrapper&) = delete;
    ZWOMountProtocolWrapper& operator=(const ZWOMountProtocolWrapper&) = delete;

    /// @p cancel (the driver's AsyncConnectable::connect_cancel(), #2712) stops a network connect's lookup, endpoint
    /// claim wait and TCP connect within 50 ms; without it cancel_pending_io() does.
    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel = nullptr);
    void disconnect();
    bool is_connected() const;
    bool link_lost() const;
    void cancel_pending_io();
    /// The last commands before disconnect() (#3904), sent after cancel_pending_io(), which every other exchange obeys:
    /// each of @p commands blind, with a 40 ms drain. Throws at the first failed write, or when the link is lost.
    void send_final_stops(const std::vector<std::string>& commands);
    void try_disconnect();
    /// Test seam (#2753, #3921): over TCP, @p hook sees each command of every wrapper before it is sent and returns 0
    /// to send it or an errno to fail that send with, nothing written and the socket left up. A hangup errno (EPIPE,
    /// ...) loses the link as in production. An empty function clears it. The hook runs under the exchange lock and
    /// must not call the wrapper.
    static void set_send_fault_for_testing(std::function<int(const std::string& command)> hook);
    /// Test-only (#3371): called before an exchange waits for the I/O lock, with false once a client exchange is
    /// counted as waiting and with true once a background exchange has yielded (set it while no exchange runs).
    void set_io_wait_hook_for_testing(std::function<void(bool background)> hook);
    /// Why the last connect() returned false, written for the operator (a port
    /// another device holds, a failed open); empty when no reason is known.
    std::string last_connect_error() const;

    std::string send_command(const std::string& command,
                             bool require_hash_terminator = true,
                             int timeout_ms_override = 0);
    void send_command_blind(const std::string& command);

    /// open-astro#2165: marks the calling thread as background I/O (the driver's telemetry poll) while it lives.
    /// Before each of its exchanges a background thread yields the I/O lock to every client exchange already
    /// waiting for it, so a client write or stop waits for at most the one background exchange in flight, not a
    /// whole poll cycle. Not nestable; one per thread.
    class BackgroundIoScope {
    public:
        BackgroundIoScope();
        ~BackgroundIoScope();
        BackgroundIoScope(const BackgroundIoScope&) = delete;
        BackgroundIoScope& operator=(const BackgroundIoScope&) = delete;
    };

    std::string get_mount_info();
    /// Throws when the reply is not twelve hex characters, quoting @p identity_reply (the :GVP# answer) when given.
    std::string get_mount_serial_number(std::string_view identity_reply = {});
    // Call only after fresh model/serial verification and the driver's identity claim.
    void finish_identity_check();

    EquatorialCoordinates get_current_equatorial(int timeout_ms_override = 0);
    HorizontalCoordinates get_current_horizontal();

    void set_target_ra(double ra_hours);
    void set_target_dec(double dec_degrees);
    void sync_target_equatorial(double ra_hours, double dec_degrees);

    bool goto_target();
    void sync_target();
    void abort_motion();

    StatusInfo get_status();

    bool get_tracking_enabled();
    void set_tracking_enabled(bool enabled);

    int get_tracking_rate();
    void set_tracking_rate(int rate);

    void set_move_rate_sidereal_multiple(double multiple);
    void start_move_east();
    void stop_move_east();
    void start_move_west();
    void stop_move_west();
    void start_move_north();
    void stop_move_north();
    void start_move_south();
    void stop_move_south();

    void pulse_guide(int direction, int duration_ms);
    double get_guide_rate();
    /// Sends @p guide_rate (a sidereal multiple, 0.10-0.90) and returns the mount's readback, after the x15
    /// fallback encoding too; the caller compares it with the request. Only an unreadable readback returns the request.
    double set_guide_rate(double guide_rate);

    SiteInfo get_site_info();
    void set_site_info(const SiteInfo& info);
    /// #2408: a ":SMGE" whose site and go-ahead are decided inside the exchange, as set_time_info_if() does for the
    /// time. Returns whether it was sent (and acknowledged: a refused write throws like set_site_info()).
    bool set_site_info_if(const std::function<std::optional<SiteInfo>()>& decide);

    TimeInfo get_time_info();
    void set_time_info(const TimeInfo& info);
    /// open-astro#2419 follow-up: a ":SMTI" whose time and go-ahead are decided inside the exchange. `decide` runs
    /// under the I/O lock, on a settled line just before the write; it may take the driver's state lock but never
    /// calls this wrapper. It returns the time to send, or nullopt to send nothing. Returns whether it was sent (and
    /// acknowledged: a refused write throws like set_time_info()).
    bool set_time_info_if(const std::function<std::optional<TimeInfo>()>& decide);

    char get_mount_direction();

    void go_home();
    void park();
    bool set_custom_park_here();
    bool unpark();
    ParkStatus get_park_status();

private:
    class Impl;
    std::unique_ptr<Impl> pimpl_;
};

// The reply parsing, apart from the link, for the fuzz target. Each takes the reply as send_command() returns it and
// throws AlpacaException when it is not usable.
namespace detail {

StatusInfo parse_status(const std::string& reply);   // ":GU"
double parse_guide_rate(const std::string& reply);   // ":Ggr"
SiteInfo parse_site_info(const std::string& reply);  // ":GMGE"
TimeInfo parse_time_info(const std::string& reply);  // ":GMTI"

}  // namespace detail

} // namespace alpacacore::vendor::zwo
