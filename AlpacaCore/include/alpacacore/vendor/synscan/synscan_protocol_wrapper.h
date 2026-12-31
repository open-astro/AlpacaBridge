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
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::vendor::synscan {

struct SynScanPortInfo {
    std::string port_path;
    std::string device_id;
    std::string firmware_version;
};

std::vector<SynScanPortInfo> enumerate_synscan_ports();

/// Test seam for enumerate_synscan_ports(): @p roots is where the scan looks. A default-constructed
/// value restores the real paths.
struct SynScanScanHooks {
    catalog::AttachedDeviceRoots roots;
};
void set_synscan_scan_hooks_for_testing(SynScanScanHooks hooks);

/// The USB descriptor tokens of a SynScan mount adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& synscan_usb_tokens();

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
    int tcp_port = 11880;

    // Per-command response timeout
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
/// its disconnect() and set_interrupt() do nothing, link_alive() is false and link_fault() keeps its own reason
/// until the link of a second object is lost too (one fault text per link), then it is empty.
class SynScanProtocolWrapper {
public:
    /// A driver's own object on the one link, with no session yet.
    SynScanProtocolWrapper();
    ~SynScanProtocolWrapper();
    SynScanProtocolWrapper(const SynScanProtocolWrapper&) = delete;
    SynScanProtocolWrapper& operator=(const SynScanProtocolWrapper&) = delete;

    /// The object that acts on whatever session there is: its disconnect() closes any driver's link.
    static SynScanProtocolWrapper& instance();

    /// Over TCP the lookup and the connect go through util::connect_tcp() (#2712): they end within 7000 ms,
    /// or within 50 ms of @p cancel being set (the driver's AsyncConnectable::connect_cancel()).
    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel = nullptr);
    void disconnect();
    bool is_connected() const;
    /// A disconnect is coming (issue #2070): while set, a reply read in flight ends at once and every exchange that
    /// reads fails with NotConnected, with no fault text and no link loss, so the driver's teardown never waits out a
    /// silent handset's response timeout behind the wrapper's lock. Never waits on the wire; cleared by passing false
    /// or by the next connect().
    void set_interrupt(bool interrupt) noexcept;
    /// Why the last connect() returned false, written for the operator (a port
    /// another device holds, a failed open); empty when no reason is known.
    std::string last_connect_error() const;
    /// False once an exchange over serial has seen the port gone (a hangup on a read, or EIO/ENXIO/ENODEV/EBADF on a
    /// write); the port is then already released and the exchange threw NotConnected (decision 0009 rule 2a).
    /// Cleared by the next connect(). Lock-free.
    bool link_alive() const noexcept;
    /// Why the link was lost, or empty; kept until the next connect() for the driver's get_link_fault() (decision
    /// 0009 rule 5). Takes only a small text mutex that no exchange holds, so it never waits on the wire.
    std::string link_fault() const;

    std::string send_command(const std::string& command,
                             bool require_hash_terminator = true,
                             int timeout_ms_override = 0);
    std::string send_raw_command(const std::string& bytes,
                                 bool require_hash_terminator = true,
                                 int timeout_ms_override = 0);
    void send_command_blind(const std::string& command);

    /// Protocol echo ("K" + byte -> byte + "#"), the handset's own link check.
    /// True on an exact match. A mismatched token is first read past: tokens
    /// keep being read for the rest of one response timeout, since right
    /// after the port opens the first token can be a stale reply from the
    /// previous session with the real echo queued behind it. If none matches,
    /// the echo is sent once more (a real handset can garble a single byte).
    /// False if that also yields no match or either attempt times out: a port
    /// that only ever answers something other than the echo is not
    /// trustworthy enough to proceed into the handshake that follows, since
    /// those queries are individually caught and swallowed.
    bool echo_test();

    std::string get_handset_firmware_version();
    int get_model_id();
    /// `J`: true when the handset holds a star alignment. Throws on a timeout or on a reply that is neither
    /// chr(0)/'0' nor chr(1)/'1'.
    bool is_aligned();
    bool is_goto_in_progress();
    void cancel_goto();
    char get_pointing_state();
    int get_tracking_mode();
    void set_tracking_mode(int mode);
    void move_axis_fixed_rate(int axis, int rate);
    void move_axis_variable_rate(int axis, double rate_deg_per_sec);
    /// The last commands before disconnect() (#3904), sent although set_interrupt(true) is on: the rate-0 frames of
    /// each given axis, then @p tracking_mode when it is not 0. The replies together get @p budget; once one is late
    /// the rest are written without waiting (some firmware does not answer a move). An echo at the end shows whether
    /// the handset took them; without it they go out again. Throws when a write failed or no echo came in the budget.
    void stop_axes_before_close(bool ra, bool dec, int tracking_mode, std::chrono::milliseconds budget);

    std::pair<uint32_t, uint32_t> get_ra_dec_raw(bool precise);
    std::pair<uint32_t, uint32_t> get_alt_az_raw(bool precise);
    void goto_ra_dec_raw(uint32_t ra_raw, uint32_t dec_raw, bool precise);
    void goto_alt_az_raw(uint32_t az_raw, uint32_t alt_raw, bool precise);
    void sync_ra_dec_raw(uint32_t ra_raw, uint32_t dec_raw, bool precise);

    LocationInfo get_location();
    void set_location(const LocationInfo& info);
    TimeInfo get_time();
    void set_time(const TimeInfo& info);

    /// Test seam (#2753): over TCP, @p hook sees each command before it is sent and returns 0 to send it or an errno
    /// to fail that send with, nothing written and the socket left up, as a send timeout or EHOSTUNREACH fails on a
    /// live link. A hangup errno (EPIPE, ECONNRESET, ...) loses the link as in production. An empty function clears
    /// it. The hook runs under the wrapper's exchange lock and must not call the wrapper. No effect over serial.
    void set_send_fault_for_testing(std::function<int(const std::string& command)> hook);

private:
    class Impl;
    explicit SynScanProtocolWrapper(bool any_session);
    static const std::shared_ptr<Impl>& shared_impl();
    util::SharedLinkHandle<Impl> pimpl_;
};

} // namespace alpacacore::vendor::synscan
