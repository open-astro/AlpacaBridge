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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

struct ifaddrs;

namespace alpacacore::vendor::ioptron {

struct iOptronPortInfo {
    std::string port_path;
    std::string device_id;
    std::string model_code;
};

struct iOptronNetworkHostInfo {
    std::string host;
    int tcp_port = 0;
    std::string model_code;
};

std::vector<iOptronPortInfo> enumerate_ioptron_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The USB descriptor tokens of a iOptron mount adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& ioptron_mount_usb_tokens();

/// The auto-detect probe of one serial port: :MountInfo# under a serial-port
/// probe claim (waits out another scan's probe of the same port). Returns the
/// 4-digit model code, or empty when no mount answers.
std::string probe_ioptron_serial_port(const std::string& port_path);

std::vector<iOptronNetworkHostInfo> enumerate_ioptron_network_hosts();

/// The auto-detect probe of one network endpoint: :MountInfo# over a short TCP
/// connection. Returns the 4-digit model code, or empty when no mount answers.
std::string probe_ioptron_network_host(const std::string& host, int tcp_port);

/// Test seam for the auto-detect search: @p on_probe sees every
/// probe_ioptron_serial_port() and probe_ioptron_network_host() call (the
/// endpoint as the path, or "host:port"); @p enumerate_ports and
/// @p enumerate_hosts, when set, replace the full scans. Empty members restore
/// the real behaviour.
///
/// The rest set the environment the real network sweep reads, so a case runs it over loopback:
/// @p known_addresses replaces the iOptron default addresses of its first phase, @p probe_ports the two
/// TCP ports it probes (8899, 4030), @p local_subnets the host's IPv4 interfaces (getifaddrs) and
/// @p route_table the routing table it reads each interface's gateway from (/proc/net/route), and @p connect_wait how
/// long each of its two phases waits for the pending connects (2.5 s, then 1.2 s).
struct iOptronScanSubnet {
    std::uint32_t base = 0;  // host byte order
    std::uint32_t mask = 0;
    std::uint32_t self = 0;
    std::string iface_name;
};
struct iOptronScanHooks {
    std::function<void(const std::string&)> on_probe;
    std::function<std::vector<iOptronPortInfo>()> enumerate_ports;
    std::function<std::vector<iOptronNetworkHostInfo>()> enumerate_hosts;
    std::optional<std::vector<std::pair<std::string, int>>> known_addresses;
    std::optional<std::vector<int>> probe_ports;
    std::function<std::vector<iOptronScanSubnet>()> local_subnets;
    std::string route_table;
    std::optional<std::chrono::milliseconds> connect_wait;
};
void set_ioptron_scan_hooks_for_testing(iOptronScanHooks hooks);

/// The sweep's subnets from a getifaddrs() list: each up, non-loopback IPv4 interface with a netmask, one entry per
/// distinct subnet, appended to @p subnets.
void ioptron_subnets_from_interfaces(const struct ::ifaddrs* list, std::vector<iOptronScanSubnet>& subnets);

std::string model_code_to_name(const std::string& code);

/**
 * @brief Connection type for iOptron mount.
 */
enum class ConnectionType {
    Serial,   // USB serial port connection
    Network   // WiFi TCP socket connection
};

/**
 * @brief Connection information for iOptron mount.
 */
struct ConnectionInfo {
    ConnectionType type = ConnectionType::Serial;

    // For Serial connection:
    std::string port_path;  // "/dev/ttyUSB0" or "COM3"
    int baud_rate = 9600;   // Standard RS-232 baud rate

    // For Network connection:
    std::string host;       // IP address or hostname
    int tcp_port = 4030;    // Default port (CEM60-EC: 4030, HEM27: 8899, etc.)

    /**
     * @brief Per-command response timeout in milliseconds.
     *
     * Some mounts (or transport layers like WiFi bridges) can take several
     * seconds to return the first character of a response, especially for
     * the initial connection / :MountInfo# query.
     *
     * We default to 5000 ms to stay comfortably below typical Alpaca client
     * HTTP timeouts (~10 s) while still allowing enough time for a healthy
     * mount to respond. Higher layers (e.g. AlpacaHTTP or a custom server)
     * can override this if needed.
     */
    int response_timeout_ms = 5000;
};

/**
 * @brief Mount information from :MountInfo# command.
 */
struct MountInfo {
    std::string model_code;  // e.g., "0026" for CEM26
    std::string model_name;   // e.g., "CEM26"
    bool has_encoder = false; // EC models have encoders
};

/**
 * @brief Mount position in RA/Dec.
 */
struct Position {
    double ra_hours = 0.0;      // Right ascension in hours
    double dec_degrees = 0.0;   // Declination in degrees
    int side_of_pier = -1;      // 0=pier east (OTA west), 1=pier west (OTA east), 2=indeterminate
    int pointing_state = -1;    // 0=counterweight up, 1=normal
};

/**
 * @brief Mount position in Alt/Az.
 */
struct AltAz {
    double altitude_degrees = 0.0;  // Altitude in degrees
    double azimuth_degrees = 0.0;  // Azimuth in degrees
};

/// The reply to a :MS1# GOTO (issue #2396). A missing or unknown reply is not acceptance.
enum class GotoReply : std::uint8_t {
    Accepted,    ///< "1" (a run of '1's: stale blind-command acks ahead of it)
    Refused,     ///< "0": below the altitude limit or outside the mechanical limits
    NoReply,     ///< nothing before the reply timeout
    Unexpected,  ///< any other bytes
};

/**
 * @brief Mount status information.
 */
struct MountStatus {
    bool is_tracking = false;
    bool is_slewing = false;
    bool is_parked = false;
    bool is_at_home = false;
    int system_status = 0;  // From :GLS# response
    int tracking_rate = 0;  // 0=sidereal, 1=lunar, 2=solar, 3=King, 4=custom
};

/**
 * @brief Site information (longitude, latitude, etc.).
 */
struct SiteInfo {
    double longitude_degrees = 0.0;  // East is positive
    double latitude_degrees = 0.0;  // North is positive
    bool is_northern_hemisphere = true;
    int timezone_offset_minutes = 0;  // Minutes from UTC
    bool dst_observed = false;
    int gps_status = 0;  // :GLS# GPS digit: 0 no or failed GPS module, 1 GPS works but no valid data, 2 valid GPS data
};

/**
 * @brief Clean C++ interface wrapping iOptron RS-232 protocol.
 *
 * This wrapper isolates the RS-232 command protocol and transport layer
 * (serial/TCP) from the driver implementation. All platform-specific code
 * is hidden using the PIMPL pattern.
 */
class iOptronProtocolWrapper {
public:
    /// Each driver owns its wrapper: the port, the loss latch and the lock are this object's own, so no call of one
    /// configured entry reaches or closes another entry's mount (#3906). connect() refuses while another wrapper has
    /// the vendor's one link per bridge (util::SingleLink).
    iOptronProtocolWrapper();
    /// Disconnects.
    ~iOptronProtocolWrapper();
    iOptronProtocolWrapper(const iOptronProtocolWrapper&) = delete;
    iOptronProtocolWrapper& operator=(const iOptronProtocolWrapper&) = delete;

    /// The connected wrapper, or null: a case reaches the wrapper of the driver under test through it.
    static iOptronProtocolWrapper* link_holder_for_testing() noexcept;

    /**
     * @brief Connect to the mount.
     *
     * @param info Connection information (serial port or network)
     * @param cancel Over TCP the lookup and the connect go through util::connect_tcp() (#2712): they end within
     *        7000 ms, or within 50 ms of this flag being set (the driver's AsyncConnectable::connect_cancel()).
     * @return true if connection successful, false otherwise
     */
    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel = nullptr);

    /**
     * @brief Disconnect from the mount.
     */
    void disconnect();

    /**
     * @brief Why the last connect() returned false, written for an operator
     *        (e.g. the serial port is held by another connected device).
     *        Empty when connect() gave no specific reason.
     */
    std::string last_connect_error() const;

    /**
     * @brief Check if connected to mount.
     */
    bool is_connected() const;

    /**
     * @brief False once an exchange has seen the transport gone (a hangup on a read, a blind command's ack drain
     *        included, or on a write: over serial EIO/ENXIO/ENODEV/EBADF, over TCP util::socket_hangup_errno()), or
     *        lose_link() was called; the port or socket is then already released and the exchange threw NotConnected
     *        (decision 0009 rule 2a). A TCP reply timeout, EHOSTUNREACH or ENETUNREACH stays a DriverException.
     *        Cleared by the next successful connect(). Lock-free.
     */
    bool link_alive() const noexcept;

    /**
     * @brief Why the link was lost, or empty. Kept after the loss for the driver's get_link_fault() (decision 0009
     *        rule 5); cleared by disconnect(), which the driver runs before it reconnects over a lost link.
     *        Takes only a small text mutex that no exchange holds, so it never waits on the wire.
     */
    std::string link_fault() const;

    /**
     * @brief Test seam (#2753): over TCP, @p hook sees each command of every wrapper before it is sent and returns 0 to
     * send it or an errno to fail that send with, nothing written and the socket left up, as a send timeout or
     * EHOSTUNREACH fails on a live link. A hangup errno (EPIPE, ECONNRESET, ...) loses the link as in production. An
     * empty function clears it. The hook runs under the wrapper's exchange lock and must not call the wrapper. No
     *        effect over serial.
     */
    static void set_send_fault_for_testing(std::function<int(const std::string& command)> hook);

    /**
     * @brief Lose the link for @p reason (decision 0009 rule 2b, a fault the driver has seen stand past the
     *        staleness bound): release the port or socket, keep @p reason for link_fault() and report link_alive()
     *        false, as a pulled cable does. Waits for an exchange in flight. A no-op while not connected.
     */
    void lose_link(const std::string& reason);

    // Mount information queries
    
    /**
     * @brief Get mount model information.
     *
     * Sends :MountInfo# command.
     */
    MountInfo get_mount_info();
    
    /**
     * @brief Get current RA/Dec position.
     *
     * Sends :GEP# command.
     */
    Position get_position();
    
    /**
     * @brief Get current Alt/Az position.
     *
     * Sends :GAC# command.
     */
    AltAz get_alt_az();
    
    /**
     * @brief Get mount status.
     *
     * Sends :GLS# command.
     */
    MountStatus get_status();
    
    /**
     * @brief Get site information (longitude, latitude, etc.).
     *
     * Sends :GLS# and :GUT# commands.
     */
    SiteInfo get_site_info();

    /**
     * @brief The site information with the timezone and DST taken from a :GUT# reply already read.
     *
     * Sends :GLS# only. @p gut_reply is a read_utc_reply() result; its timezone/DST fields need the first
     * 17 characters only, so a reply whose UTC field is unusable still gives them (issue #1784).
     */
    SiteInfo get_site_info(const std::string& gut_reply);

    /**
     * @brief Get the :GLS# part of the site information (longitude, latitude, GPS digit, hemisphere).
     *
     * Sends :GLS# only; timezone and DST stay at their defaults.
     */
    SiteInfo get_site_location();

    /**
     * @brief Get parking position.
     *
     * Sends :GPC# command.
     */
    AltAz get_park_position();

    // Mount motion commands
    
    /**
     * @brief Set target RA.
     *
     * Sends :SRATTTTTTTTT# command.
     *
     * @param ra_hours Right ascension in hours
     */
    void set_target_ra(double ra_hours);
    
    /**
     * @brief Set target Dec.
     *
     * Sends :Sd[+/-]TTTTTTTT# command.
     *
     * @param dec_degrees Declination in degrees
     */
    void set_target_dec(double dec_degrees);

    /**
     * @brief Slew to target RA/Dec (normal position).
     *
     * Sends :MS1# command. There is no counterweight-up (:MS2#) form: a refused GOTO is an error, never re-aimed
     * (issue #2395).
     *
     * @return GotoReply::Accepted on "1", Refused on "0" (below the altitude limit or past a mechanical limit),
     *         NoReply on no reply at all, Unexpected on anything else. Only Accepted is acceptance (issue #2396).
     */
    GotoReply slew_to_ra_dec();

    /**
     * @brief Stop all slewing.
     *
     * Sends :Q# command.
     */
    void stop_slewing();
    
    /**
     * @brief Start tracking.
     *
     * Sends :ST1# command.
     */
    void start_tracking();
    
    /**
     * @brief Stop tracking.
     *
     * Sends :ST0# command.
     */
    void stop_tracking();
    
    /**
     * @brief Sync to target coordinates.
     *
     * Sends :CM# command after setting target RA/Dec.
     */
    void sync_to_coordinates();
    
    // Parking commands
    
    /**
     * @brief Park the mount.
     *
     * Sends :MP1# command.
     *
     * @return true if park accepted, false if park failed
     */
    /// zero_distance_workaround: HAE29C-only — see park() impl. When true and
    /// the mount is already at its park position, follows :MP1# with :ST0# to
    /// finalize the otherwise-wedged park state.
    bool park(bool zero_distance_workaround = false);

    /**
     * @brief Unpark the mount.
     *
     * Sends :MP0# command.
     */
    void unpark();
    
    /**
     * @brief Set parking position.
     *
     * Sends :SPATTTTTTTTT# and :SPHTTTTTTTT# commands.
     *
     * @param alt_degrees Altitude in degrees
     * @param az_degrees Azimuth in degrees
     */
    void set_park_position(double alt_degrees, double az_degrees);
    
    // Home position commands
    
    /**
     * @brief Go to zero (home) position.
     *
     * Sends :MH# command.
     */
    void go_to_home();

    /**
     * @brief Auto-search zero (home) position.
     *
     * Sends :MSH# command blind. Uses homing sensors.
     * Available on CEM120, CEM70, GEM45, CEM40 series per the v3.10 spec; hardware-verified on the HAE29C EQ
     * (0036, issue #2420). The ack is a bare '1' with no '#', possibly sent only when the search ends, so the
     * command is not read back: completion is seen by polling :GLS# for system status 7.
     */
    void find_home();
    
    // Pulse guiding commands
    
    /**
     * @brief Pulse guide in specified direction.
     *
     * Sends :ZSXXXXX#, :ZQXXXXX#, :ZEXXXXX#, or :ZCXXXXX# command.
     *
     * @param direction 0=North (Dec+), 1=South (Dec-), 2=East (RA+), 3=West (RA-)
     * @param duration_ms Duration in milliseconds (0-99999)
     */
    void pulse_guide(int direction, int duration_ms);
    
    // Site settings
    
    /**
     * @brief Set site longitude.
     *
     * Sends :SLOsTTTTTTTT# command.
     *
     * @param longitude_degrees Longitude in degrees (East is positive)
     */
    void set_longitude(double longitude_degrees);
    
    /**
     * @brief Set site latitude.
     *
     * Sends :SLAsTTTTTTTT# command.
     *
     * @param latitude_degrees Latitude in degrees (North is positive)
     */
    void set_latitude(double latitude_degrees);
    
    /**
     * @brief Set hemisphere.
     *
     * Sends :SHE0# (Southern) or :SHE1# (Northern).
     *
     * @param is_northern true for Northern, false for Southern
     */
    void set_hemisphere(bool is_northern);
    
    /**
     * @brief Set UTC time.
     *
     * Sends :SUTXXXXXXXXXXXXX# command.
     *
     * @param utc_time UTC time point
     */
    void set_utc_time(std::chrono::system_clock::time_point utc_time);
    
    /**
     * @brief Get UTC time from the mount.
     *
     * Sends :GUT# command.
     */
    std::chrono::system_clock::time_point get_utc_time();

    /**
     * @brief One :GUT# exchange, the reply without its status prefix and terminator, unparsed.
     *
     * The connect reads it once for both the UTC sample (parse_utc_time()) and the site's timezone and DST
     * (get_site_info(const std::string&)), issue #1784.
     */
    std::string read_utc_reply();

    /**
     * @brief The UTC time in a read_utc_reply() result; throws when the reply is not a valid v3.10 time.
     */
    static std::chrono::system_clock::time_point parse_utc_time(const std::string& gut_reply);

    /**
     * @brief Set timezone offset.
     *
     * Sends :SGsMMM# command.
     *
     * @param offset_minutes Minutes offset from UTC (DST not included)
     */
    void set_timezone_offset(int offset_minutes);
    
    /**
     * @brief Set daylight saving time.
     *
     * Sends :SDS0# or :SDS1# command.
     *
     * @param observed true if DST observed, false otherwise
     */
    void set_dst_observed(bool observed);
    
    // Tracking rate commands
    
    /**
     * @brief Set tracking rate.
     *
     * Sends :RTx# command.
     *
     * @param rate 0=sidereal, 1=lunar, 2=solar, 3=King, 4=custom
     */
    void set_tracking_rate(int rate);

    /**
     * @brief Set custom tracking rate.
     *
     * Sends :RRnnnnn# command.
     *
     * @param rate_multiplier Rate multiplier (0.1000 to 1.9000 × sidereal)
     */
    void set_custom_tracking_rate(double rate_multiplier);
    
    // Guiding rate commands
    
    /**
     * @brief Get guiding rates.
     *
     * Sends :AG# command.
     *
     * @return Pair of (RA_rate, Dec_rate) as fractions of sidereal
     */
    std::pair<double, double> get_guide_rates();

    /**
     * @brief Get the mount's altitude limit (issue #2766).
     *
     * Sends :GAL#. The reply is "snn#": a sign and two digits, -89 to +89 degrees. The driver only reads the limit;
     * it never writes it (:SAL).
     *
     * @return The altitude limit in whole degrees
     * @throws AlpacaException on no reply or a reply that is not exactly that shape
     */
    int get_altitude_limit();

    /**
     * @brief Set guiding rates.
     *
     * Sends :RGnnnn# command.
     *
     * @param ra_rate RA guiding rate (0.01 to 0.90 × sidereal)
     * @param dec_rate Dec guiding rate (0.10 to 0.99 × sidereal)
     */
    void set_guide_rates(double ra_rate, double dec_rate);
    
    // Low-level protocol access (for advanced use)
    
    /**
     * @brief Send command and get response.
     *
     * Low-level protocol access. Most users should use the high-level methods.
     *
     * @param command RS-232 command (without # terminator)
     * @return Response string (without # terminator)
     */
    std::string send_command(const std::string& command,
                             bool require_hash_terminator = true,
                             int timeout_ms_override = 0);
    
    /**
     * @brief Send command without waiting for response.
     *
     * @param command RS-232 command (without # terminator)
     */
    void send_command_blind(const std::string& command);

    /**
     * @brief Drain any stale bytes from the serial/network input buffer.
     */
    void flush_input();

private:
    // PIMPL pattern - hides platform-specific implementation
    class Impl;
    std::unique_ptr<Impl> pimpl_;
};

// The reply parsing, apart from the link, for the fuzz target. Each throws AlpacaException when the reply is not
// usable. The :GEP#, :GAC# and :GLS# forms drop a status prefix themselves; parse_utc_time() above is the :GUT# time.
namespace detail {

Position parse_position(const std::string& reply);                         // :GEP#
AltAz parse_alt_az(const std::string& reply);                              // :GAC#
MountStatus parse_status(const std::string& reply);                        // :GLS#
SiteInfo parse_site_location(const std::string& reply);                    // :GLS#
AltAz parse_park_position(const std::string& response);                    // :GPC#
std::pair<double, double> parse_guide_rates(const std::string& response);  // :AG#
int parse_altitude_limit(const std::string& response);                     // :GAL#
// Timezone and DST from a :GUT# reply without its status prefix, into `site`.
void apply_gut_site_fields(SiteInfo& site, const std::string& gut_response);

}  // namespace detail

} // namespace alpacacore::vendor::ioptron
