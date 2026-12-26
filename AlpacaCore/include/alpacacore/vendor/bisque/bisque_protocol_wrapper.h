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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <string>

namespace alpacacore::vendor::bisque {

struct ConnectionInfo {
    std::string host = "localhost";
    int tcp_port = 3040;
    int response_timeout_ms = 3000;
};

struct Position {
    double ra_hours = 0.0;
    double dec_degrees = 0.0;
};

struct AltAz {
    double altitude_degrees = 0.0;
    double azimuth_degrees = 0.0;
};

class BisqueProtocolWrapper {
public:
    static BisqueProtocolWrapper& instance();

    /// Opens the TCP link through util::connect_tcp() (#2712): the lookup and the connect end within 7000 ms, or
    /// within 50 ms of @p cancel being set. False, with last_connect_error(), when it cannot.
    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel = nullptr);
    /// Closes the TCP link; a no-op when none is open. Never throws: it takes the link lock and closes the socket.
    void disconnect() noexcept;
    bool is_connected() const;
    /// Closes the link only while `session` is the one held; a session another device opened since is left alone.
    void disconnect_session(std::uint64_t session) noexcept;
    /// False once TheSkyX closed or reset the connection during an exchange (decision 0009 rule 2a): the wrapper
    /// logged it, closed the socket and threw NotConnected; every later exchange is NotConnected. Cleared by a
    /// successful connect(), disconnect(), disconnect_session() and release_if_lost(). Lock-free, so a getter may read
    /// it.
    bool link_alive() const noexcept;
    /// True while `session` is the latest session opened and no hangup lost it (it stays true after that session's own
    /// release, until the next connect()). A driver asks for its own session, so another device's connect never reads
    /// as its relink; it checks its own connected state beside it.
    bool link_alive(std::uint64_t session) const noexcept;
    /// The id of the last session connect() opened (0 before the first). Lock-free.
    std::uint64_t session() const noexcept;
    /// How many hangups the wrapper has met; never reset. A caller compares it before and after an exchange to tell a
    /// hangup that ended the exchange (TheSkyX may have run the command) from a refusal before the send.
    std::uint64_t hangup_count() const noexcept;
    /// Releases `session` when a hangup lost it; a live session, another device's, or none is left alone. The lost
    /// session stays held until then, so connect() refuses a second device under it.
    void release_if_lost(std::uint64_t session) noexcept;
    /// Why the last connect() returned false (the host, the port and the reason); empty when it gave none.
    std::string last_connect_error() const;

    // TheSkyX mount connection handshake.
    // Sends ConnectAndDoNotUnpark, checks IsConnected.
    // Special: returns "1" on success (no error prefix).
    bool handshake();

    // Current position queries.
    Position get_ra_dec();
    AltAz get_alt_az();

    // UTC of the remote TheSkyX computer, only when UseComputerClock is enabled.
    std::chrono::system_clock::time_point get_utc_date();

    // A command with a `session` argument goes out only while that session (session()) is the one held, and throws
    // NotConnected otherwise: one that waited for the link lock must not reach a later session (#4049). 0 is any
    // session, for a stop.

    // Slew (async — sets Asynchronous=true, fires SlewToRaDec).
    void slew_to_ra_dec(double ra_hours, double dec_degrees, std::uint64_t session = 0);
    bool is_slew_complete();

    // Sync to coordinates.
    void sync_to_coordinates(double ra_hours, double dec_degrees, std::uint64_t session = 0);

    // Abort all motion.
    void abort();

    // Parking.
    void park(std::uint64_t session = 0);
    void unpark(std::uint64_t session = 0);
    bool is_parked();
    void set_park_position(std::uint64_t session = 0);

    // Tracking control.
    // on: 1=enable, 0=disable.
    // ignore_rates: 1=use sidereal, 0=use custom ra_rate/dec_rate.
    // ra_rate/dec_rate: arcseconds per second.
    void set_tracking(bool on, bool ignore_rates, double ra_rate, double dec_rate, std::uint64_t session = 0);
    bool is_tracking();

    // Home.
    void find_home(std::uint64_t session = 0);

    // Pier side: 1 = west side of pier, else = east.
    int get_pier_side();

    // Open loop motion (manual jogging).
    // direction: 0=North, 1=South, 2=East, 3=West.
    // rate: 0-based index into slewspeeds table.
    void start_open_loop_motion(int direction, int rate, std::uint64_t session = 0);
    void stop_open_loop_motion();

    // Direct guide via sky6DirectGuide.MoveTelescope.
    // ra_arcsec/dec_arcsec: displacement in arcseconds.
    void guide(double ra_arcsec, double dec_arcsec, int timeout_ms, std::uint64_t session = 0);

    // Low-level command execution.
    // Wraps js_body in TheSkyX boilerplate, sends over TCP, reads response.
    // Returns the parsed value portion of the response.
    std::string send_command(const std::string& js_body, int timeout_ms = 0);

    // Wraps js_body in try/catch OK pattern.
    // Throws AlpacaException on failure.
    void send_ok_command(const std::string& js_body, int timeout_ms = 0);

    /// Test seam (#4049): `hook` runs on the caller of each command that answers OK, before the command waits for the
    /// link lock; the wrapper holds no lock. An empty hook removes it.
    void set_before_command_hook_for_testing(std::function<void()> hook);

private:
    BisqueProtocolWrapper();
    ~BisqueProtocolWrapper();

    class Impl;
    std::unique_ptr<Impl> pimpl_;
};

// True when `e` is TheSkyX answering a wrapped command with its error text: the script ran and failed, so the
// command started nothing. False for a reply that never came, a send that failed or a closed socket, after which
// TheSkyX may still have taken the command (#2410).
bool is_theskyx_refusal(const std::exception& e);

} // namespace alpacacore::vendor::bisque
