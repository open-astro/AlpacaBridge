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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/util/tcp_connect.h>
#include <alpacacore/vendor/bisque/bisque_protocol_wrapper.h>
#include <errno.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace alpacacore::vendor::bisque {

namespace {

constexpr const char* kErrorPrefix = "|No error. Error = 0.";
constexpr int kErrorPrefixLen = 21; // strlen("|No error. Error = 0.")
// The message of a wrapped command TheSkyX answered with an error (is_theskyx_refusal()).
constexpr std::string_view kRefusalPrefix = "TheSkyX command failed: ";

// Thrown only for a wrapped command TheSkyX answered with something other than OK: the type, not the text, tells
// is_theskyx_refusal() that TheSkyX ran the script (#2410).
class TheSkyXRefusal : public AlpacaException {
public:
    using AlpacaException::AlpacaException;
};

// Socket read timeout granularity (ms). This controls how often we poll
// the socket for data via recv(). A shorter value means we detect the '#'
// terminator sooner but spend more CPU in the poll loop.
constexpr int kSocketPollTimeoutMs = 200;

} // namespace

class BisqueProtocolWrapper::Impl {
public:
    Impl() = default;

    ~Impl() {
        disconnect();
    }

    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel) {
        constexpr int kConnectTimeoutMs = 7000;
        std::lock_guard<std::mutex> lock(mutex_);
        if (connected_) {
            // The protocol wrapper is a per-vendor singleton: a second device
            // connecting through it would silently steal/tear down the first
            // device's connection. Refuse instead. A session a hangup lost stays
            // held until its driver releases it (release_if_lost()), so another
            // device cannot take the wrapper, and clear the loss, under it.
            throw AlpacaException(
                "Only one Bisque/TheSkyX mount per bridge: the shared Bisque "
                "protocol wrapper is already connected");
        }
        connection_info_ = info;
        last_connect_error_.clear();

        // Bounded by one deadline, lookup included, and by @p cancel (#2711, #2712): this holds the wrapper lock, and
        // a bare blocking connect() to an unreachable host would stall every exchange for the kernel's ~127 s.
        const std::string endpoint = info.host + ":" + std::to_string(info.tcp_port);
        const util::TcpConnectResult connected = util::connect_tcp(info.host, info.tcp_port, kConnectTimeoutMs, cancel);
        if (connected.fd < 0) {
            last_connect_error_ = "could not connect to TheSkyX at " + endpoint + ": " + connected.error;
            // Client-triggerable, so below WARNING (decision 0007 rule 9); the client gets the reason.
            ALPACA_LOG_INFO("Bisque", "Network connect failed: " + last_connect_error_);
            return false;
        }
        socket_fd_ = connected.fd;

        configure_timeouts();
        connected_ = true;
        session_word_.store(((session_word_.load() >> 1) + 1) << 1);  // a new session, not lost
        ALPACA_LOG_INFO("Bisque", "Connected to TheSkyX at " + info.host +
                        ":" + std::to_string(info.tcp_port));
        return true;
    }

    void disconnect() noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        disconnect_locked();
        // An explicit Disconnect forgets the verdict (decision 0009 rule 5).
        session_word_.store(session_word_.load() & ~kLostBit);
    }

    // Closes `session` only: a session another device opened since is left alone.
    void disconnect_session(std::uint64_t session) noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::uint64_t word = session_word_.load();
        if ((word >> 1) == session) {
            disconnect_locked();
            session_word_.store(word & ~kLostBit);
        }
    }

    bool link_alive() const noexcept { return (session_word_.load() & kLostBit) == 0; }
    bool link_alive(std::uint64_t session) const noexcept { return session_word_.load() == (session << 1); }
    std::uint64_t session() const noexcept { return session_word_.load() >> 1; }
    std::uint64_t hangup_count() const noexcept { return hangups_.load(); }

    // Releases `session` when a hangup lost it; a live session, another device's, or none is left alone. While the
    // loss stands the wrapper stays held (connect() refuses), so only its owner releases it.
    void release_if_lost(std::uint64_t session) noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::uint64_t word = session_word_.load();
        if (word == ((session << 1) | kLostBit)) {
            disconnect_locked();
            session_word_.store(word & ~kLostBit);
        }
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return connected_ && link_alive();
    }

    std::string last_connect_error() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return last_connect_error_;
    }

    bool handshake() {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();

        std::string cmd =
            "/* Java Script */"
            "var Out;"
            "sky6RASCOMTele.ConnectAndDoNotUnpark();"
            "Out = sky6RASCOMTele.IsConnected + '#';";

        write_locked(cmd);
        std::string response = read_until_hash_locked(connection_info_.response_timeout_ms);

        // Handshake is special: response is just "1#" (no error prefix).
        if (response == "1") {
            ALPACA_LOG_INFO("Bisque", "TheSkyX handshake successful");
            return true;
        }

        ALPACA_LOG_ERROR("Bisque", "TheSkyX handshake failed: " + response);
        return false;
    }

    Position get_ra_dec() {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();

        std::string cmd =
            "/* Java Script */"
            "var Out;"
            "sky6RASCOMTele.GetRaDec();"
            "Out = String(sky6RASCOMTele.dRa) + ',' + String(sky6RASCOMTele.dDec) + '#';";

        write_locked(cmd);
        std::string response = read_until_hash_locked(connection_info_.response_timeout_ms);
        std::string value = strip_error_prefix(response);

        Position pos;
        if (std::sscanf(value.c_str(), "%lf,%lf", &pos.ra_hours, &pos.dec_degrees) != 2) {
            throw AlpacaException("Failed to parse RA/Dec from TheSkyX: " + value);
        }
        return pos;
    }

    AltAz get_alt_az() {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();

        std::string cmd =
            "/* Java Script */"
            "var Out;"
            "sky6RASCOMTele.GetAzAlt();"
            "Out = String(sky6RASCOMTele.dAz) + ',' + String(sky6RASCOMTele.dAlt) + '#';";

        write_locked(cmd);
        std::string response = read_until_hash_locked(connection_info_.response_timeout_ms);
        std::string value = strip_error_prefix(response);

        AltAz altaz;
        if (std::sscanf(value.c_str(), "%lf,%lf", &altaz.azimuth_degrees, &altaz.altitude_degrees) != 2) {
            throw AlpacaException("Failed to parse Az/Alt from TheSkyX: " + value);
        }
        return altaz;
    }

    std::chrono::system_clock::time_point get_utc_date() {
        // Paramount's time source is the TheSkyX computer in UseComputerClock mode (vendor notes).
        const auto value = send_command(
            "sky6StarChart.DocumentProperty(5);"
            "Out = (sky6StarChart.DocPropOut != 0 ? String(new Date().getTime()) : 'unavailable') + '#';",
            0);
        if (value == "unavailable") {
            throw AlpacaException("UTCDate is unavailable: enable Use Computer Clock in TheSkyX",
                                  AlpacaError::InvalidOperation);
        }
        int64_t millis = 0;
        const auto parsed = std::from_chars(value.data(), value.data() + value.size(), millis);
        using clock = std::chrono::system_clock;
        using std::chrono::duration_cast;
        using std::chrono::milliseconds;
        if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
            millis < duration_cast<milliseconds>(clock::duration::min()).count() ||
            millis > duration_cast<milliseconds>(clock::duration::max()).count()) {
            throw AlpacaException("Invalid UTC milliseconds from TheSkyX: " + value, AlpacaError::DriverException);
        }
        return clock::time_point(duration_cast<clock::duration>(milliseconds(millis)));
    }

    void slew_to_ra_dec(double ra_hours, double dec_degrees, std::uint64_t session) {
        char body[256];
        std::snprintf(body, sizeof(body),
                      "sky6RASCOMTele.Asynchronous = true;"
                      "sky6RASCOMTele.SlewToRaDec(%g, %g,'');",
                      ra_hours, dec_degrees);
        send_ok_command_internal(body, 0, session);
    }

    bool is_slew_complete() {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();

        std::string cmd =
            "/* Java Script */"
            "var Out;"
            "Out = sky6RASCOMTele.IsSlewComplete + '#';";

        write_locked(cmd);
        std::string response = read_until_hash_locked(connection_info_.response_timeout_ms);
        std::string value = strip_error_prefix(response);

        int completion = 0;
        const auto [end, error] = std::from_chars(value.data(), value.data() + value.size(), completion);
        if (error != std::errc{} || end != value.data() + value.size()) {
            throw AlpacaException("Failed to parse IsSlewComplete from TheSkyX: " + value);
        }
        return completion != 0;
    }

    void sync_to_coordinates(double ra_hours, double dec_degrees, std::uint64_t session) {
        char body[256];
        std::snprintf(body, sizeof(body),
                      "sky6RASCOMTele.Sync(%g, %g,'');",
                      ra_hours, dec_degrees);
        send_ok_command_internal(body, 0, session);
    }

    void abort() {
        send_ok_command_internal("sky6RASCOMTele.Abort();", 0);
    }

    void park(std::uint64_t session) {
        send_ok_command_internal(
            "sky6RASCOMTele.Asynchronous = true;"
            "sky6RASCOMTele.ParkAndDoNotDisconnect();",
            0, session);
    }

    void unpark(std::uint64_t session) { send_ok_command_internal("sky6RASCOMTele.Unpark();", 0, session); }

    bool is_parked() {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();

        std::string cmd =
            "/* Java Script */"
            "var Out;"
            "Out = sky6RASCOMTele.IsParked() + '#';";

        write_locked(cmd);
        std::string response = read_until_hash_locked(connection_info_.response_timeout_ms);
        std::string value = strip_error_prefix(response);

        if (value == "true") return true;
        if (value == "false") return false;

        throw AlpacaException("Failed to parse IsParked from TheSkyX: " + value);
    }

    void set_park_position(std::uint64_t session) {
        send_ok_command_internal("sky6RASCOMTele.SetParkPosition();", 0, session);
    }

    void set_tracking(bool on, bool ignore_rates, double ra_rate, double dec_rate, std::uint64_t session) {
        char body[256];
        std::snprintf(body, sizeof(body),
                      "sky6RASCOMTele.SetTracking(%d, %d, %g, %g);",
                      on ? 1 : 0, ignore_rates ? 1 : 0, ra_rate, dec_rate);
        send_ok_command_internal(body, 0, session);
    }

    bool is_tracking() {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();

        std::string cmd =
            "/* Java Script */"
            "var Out;"
            "Out = sky6RASCOMTele.IsTracking + '#';";

        write_locked(cmd);
        std::string response = read_until_hash_locked(connection_info_.response_timeout_ms);
        std::string value = strip_error_prefix(response);

        double rate = 0.0;
        if (std::sscanf(value.c_str(), "%lf", &rate) != 1) {
            throw AlpacaException("Failed to parse IsTracking from TheSkyX: " + value);
        }
        return rate > 0.0;
    }

    void find_home(std::uint64_t session) {
        // Asynchronous send, as park(): the caller polls IsSlewComplete, so no exchange holds the link for the whole
        // home and the status poll keeps publishing frames (decision 0010 rule 7).
        // TODO: confirm on a Paramount that IsSlewComplete reports a FindHome started with Asynchronous = true.
        send_ok_command_internal(
            "sky6RASCOMTele.Asynchronous = true;"
            "sky6RASCOMTele.FindHome();",
            0, session);
    }

    int get_pier_side() {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();

        std::string cmd =
            "/* Java Script */"
            "var Out;"
            "sky6RASCOMTele.DoCommand(11, \"Pier Side\");"
            "Out = sky6RASCOMTele.DoCommandOutput + '#';";

        write_locked(cmd);
        std::string response = read_until_hash_locked(connection_info_.response_timeout_ms);
        std::string value = strip_error_prefix(response);

        int pier_side = 0;
        if (std::sscanf(value.c_str(), "%d", &pier_side) != 1) {
            throw AlpacaException("Failed to parse pier side from TheSkyX: " + value);
        }
        return pier_side;
    }

    void start_open_loop_motion(int direction, int rate, std::uint64_t session) {
        char body[128];
        std::snprintf(body, sizeof(body),
                      "sky6RASCOMTele.DoCommand(9,'%d|%d');",
                      direction, rate);
        send_ok_command_internal(body, 0, session);
    }

    void stop_open_loop_motion() {
        send_ok_command_internal("sky6RASCOMTele.DoCommand(10,'');", 0);
    }

    void guide(double ra_arcsec, double dec_arcsec, int timeout_ms, std::uint64_t session) {
        char body[256];
        // The driver owns the asynchronous operation state on a worker thread.
        // Keep DirectGuide synchronous here so return means the displacement
        // has completed; sky6RASCOMTele.Asynchronous does not govern this API.
        std::snprintf(body, sizeof(body),
                      "sky6DirectGuide.lAsynchronous = 0;"
                      "sky6DirectGuide.MoveTelescope(%g, %g);",
                      ra_arcsec, dec_arcsec);
        send_ok_command_internal(body, timeout_ms, session);
    }

    std::string send_command(const std::string& js_body, int timeout_ms) {
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();

        std::string cmd =
            "/* Java Script */"
            "var Out;" + js_body;

        int effective_timeout = timeout_ms > 0 ? timeout_ms : connection_info_.response_timeout_ms;

        write_locked(cmd);
        std::string response = read_until_hash_locked(effective_timeout);
        return strip_error_prefix(response);
    }

    void send_ok_command(const std::string& js_body, int timeout_ms) {
        send_ok_command_internal(js_body, timeout_ms);
    }

    void set_before_command_hook_for_testing(std::function<void()> hook) {
        std::lock_guard<std::mutex> lock(test_hook_mutex_);
        before_command_hook_ = std::move(hook);
    }

private:
    void disconnect_locked() noexcept {
        if (socket_fd_ >= 0) {
            close(socket_fd_);
            socket_fd_ = -1;
        }
        connected_ = false;
    }

    void check_connected_locked() const {
        if (!connected_) {
            throw AlpacaException("Not connected to TheSkyX",
                                  AlpacaError::NotConnected);
        }
        if (!link_alive()) {
            throw AlpacaException("TheSkyX link lost; reconnect to resume", AlpacaError::NotConnected);
        }
    }

    void configure_timeouts() {
        timeval timeout{};
        timeout.tv_sec = 0;
        timeout.tv_usec = kSocketPollTimeoutMs * 1000;
        setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(socket_fd_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    }

    void write_locked(const std::string& data) {
        discard_stale_input_locked();
        // send_all loops over partial/interrupted sends so a trailing '#'
        // terminator is never dropped; MSG_NOSIGNAL keeps a dropped peer from
        // delivering SIGPIPE and killing the server.
        if (!util::send_all(socket_fd_, data.c_str(), data.length(), MSG_NOSIGNAL)) {
            // A send that says the connection is gone (EPIPE, ECONNRESET, ENOTCONN, EBADF, ENOTSOCK) is a lost link;
            // a send timeout is a failed exchange for the poll's fault latch.
            const int err = errno;
            fail_exchange_locked("Failed to send command to TheSkyX: " + util::errno_string(err),
                                 util::socket_hangup_errno(err));
        }
    }

    // Anything already in the receive buffer before a command is sent is not
    // that command's reply: a reply that arrived after its request timed out,
    // or the rest of one read only in part. Left there, it is read as the next
    // command's reply and every later reply stays one behind (issue #772).
    void discard_stale_input_locked() {
        char buf[256];
        std::size_t discarded = 0;
        while (true) {
            // MSG_DONTWAIT: never waits, so holding mutex_ here is fine.
            // NOLINTNEXTLINE(clang-analyzer-unix.BlockInCriticalSection): MSG_DONTWAIT never waits
            const ssize_t n = recv(socket_fd_, buf, sizeof(buf), MSG_DONTWAIT);
            if (n <= 0) {
                break;  // empty (EAGAIN) or closed; a closed peer fails the read that follows
            }
            discarded += static_cast<std::size_t>(n);
        }
        if (discarded > 0) {
            ALPACA_LOG_WARN("Bisque", "Discarded " + std::to_string(discarded) +
                                          " stale bytes from TheSkyX before the next command");
        }
    }

    std::string read_until_hash_locked(int timeout_ms) {
        std::string response;
        auto start = std::chrono::steady_clock::now();

        while (true) {
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - start).count();
            if (elapsed > timeout_ms) {
                throw AlpacaException("Timeout reading response from TheSkyX");
            }

            char ch = 0;
            ssize_t bytes_received = recv(socket_fd_, &ch, 1, 0);
            if (bytes_received == 1) {
                if (ch == '#') {
                    return response;
                }
                response += ch;
            } else if (bytes_received == 0) {
                fail_exchange_locked("TheSkyX connection closed", true);
            } else if (const int err = errno; util::socket_hangup_errno(err)) {
                fail_exchange_locked("TheSkyX connection closed: " + util::errno_string(err), true);
            }
            // Otherwise (EAGAIN/EWOULDBLOCK when the SO_RCVTIMEO slice ended with no byte, EINTR, or another error)
            // read again until the deadline: only a hangup ends the exchange early.
        }
    }

    // Fails the exchange. Decision 0009 rule 2a: when TheSkyX closed or reset the connection (`hangup`: EOF, or
    // ECONNRESET, EPIPE and the other util::socket_hangup_errno() values), the link is lost now, not at the poll's
    // staleness bound: logs once (every later exchange fails in check_connected_locked()), closes the socket, latches
    // the session's loss bit for the driver (its Connected getter and its poll) and fails with NotConnected. The
    // session stays held (connected_ true) until the driver's disconnect_session() or release_if_lost(), so a second
    // Bisque device cannot connect under the loss and clear it. Anything else (a send timeout) is a failed exchange,
    // a DriverException the poll's fault latch counts. Caller holds mutex_ inside an exchange; the driver calls the
    // wrapper with its own locks free, so no driver lock is taken under this one.
    [[noreturn]] void fail_exchange_locked(const std::string& reason, bool hangup) {
        if (hangup) {
            ALPACA_LOG_ERROR("Bisque", "TheSkyX link lost on " + connection_info_.host + ":" +
                                           std::to_string(connection_info_.tcp_port) + ": " + reason +
                                           " (socket closed; reconnect to resume)");
            session_word_.store(session_word_.load() | kLostBit);
            hangups_.fetch_add(1);
            if (socket_fd_ >= 0) {
                close(socket_fd_);
                socket_fd_ = -1;
            }
        }
        throw AlpacaException(reason, hangup ? AlpacaError::NotConnected : AlpacaError::DriverException);
    }

    std::string strip_error_prefix(const std::string& response) {
        if (response.size() >= static_cast<size_t>(kErrorPrefixLen) &&
            response.compare(0, kErrorPrefixLen, kErrorPrefix) == 0) {
            return response.substr(kErrorPrefixLen);
        }
        throw AlpacaException("TheSkyX error: " + response);
    }

    // `session`: the only session the command may go out in; 0 is any (#4049).
    void send_ok_command_internal(const std::string& js_body, int timeout_ms, std::uint64_t session = 0) {
        run_before_command_hook();
        std::lock_guard<std::mutex> lock(mutex_);
        check_connected_locked();
        if (session != 0 && session != this->session()) {
            throw AlpacaException("The connection to TheSkyX ended before the command was sent",
                                  AlpacaError::NotConnected);
        }

        std::string cmd =
            "/* Java Script */"
            "var Out;"
            "try {"
            + js_body +
            "Out  = 'OK#'; }"
            "catch (err) {Out = err; }";

        int effective_timeout = timeout_ms > 0 ? timeout_ms : connection_info_.response_timeout_ms;

        write_locked(cmd);
        std::string response = read_until_hash_locked(effective_timeout);

        if (response != "|No error. Error = 0.OK") {
            throw TheSkyXRefusal(std::string(kRefusalPrefix) + response);
        }
    }

    void run_before_command_hook() {
        std::function<void()> hook;
        {
            std::lock_guard<std::mutex> lock(test_hook_mutex_);
            hook = before_command_hook_;
        }
        if (hook) hook();
    }

    std::mutex test_hook_mutex_;                 // leaf; never held while the hook runs
    std::function<void()> before_command_hook_;  // guarded by test_hook_mutex_

    mutable std::mutex mutex_;
    int socket_fd_ = -1;
    bool connected_ = false;
    ConnectionInfo connection_info_;
    std::string last_connect_error_;  // under mutex_
    // The session id (bits 1 and up, one more per successful connect()) and its loss bit (bit 0, set by
    // fail_exchange_locked() on a hangup, cleared by disconnect(), disconnect_session() and release_if_lost()) in one
    // word, so a reader never pairs one session's id with another's loss. Written under mutex_, read lock-free.
    static constexpr std::uint64_t kLostBit = 1;
    std::atomic<std::uint64_t> session_word_{0};
    std::atomic<std::uint64_t> hangups_{0};  // hangups fail_exchange_locked() met, never reset: did one end a call?
};

bool is_theskyx_refusal(const std::exception& e) { return dynamic_cast<const TheSkyXRefusal*>(&e) != nullptr; }

// Singleton
BisqueProtocolWrapper& BisqueProtocolWrapper::instance() {
    static BisqueProtocolWrapper wrapper;
    return wrapper;
}

BisqueProtocolWrapper::BisqueProtocolWrapper() : pimpl_(std::make_unique<Impl>()) {}
BisqueProtocolWrapper::~BisqueProtocolWrapper() = default;

bool BisqueProtocolWrapper::connect(const ConnectionInfo& info, const std::atomic<bool>* cancel) {
    return pimpl_->connect(info, cancel);
}
std::string BisqueProtocolWrapper::last_connect_error() const { return pimpl_->last_connect_error(); }
void BisqueProtocolWrapper::disconnect() noexcept { pimpl_->disconnect(); }
bool BisqueProtocolWrapper::is_connected() const { return pimpl_->is_connected(); }
bool BisqueProtocolWrapper::link_alive() const noexcept { return pimpl_->link_alive(); }
bool BisqueProtocolWrapper::link_alive(std::uint64_t session) const noexcept { return pimpl_->link_alive(session); }
std::uint64_t BisqueProtocolWrapper::session() const noexcept { return pimpl_->session(); }
std::uint64_t BisqueProtocolWrapper::hangup_count() const noexcept { return pimpl_->hangup_count(); }
void BisqueProtocolWrapper::release_if_lost(std::uint64_t session) noexcept { pimpl_->release_if_lost(session); }
void BisqueProtocolWrapper::disconnect_session(std::uint64_t session) noexcept { pimpl_->disconnect_session(session); }
bool BisqueProtocolWrapper::handshake() { return pimpl_->handshake(); }
Position BisqueProtocolWrapper::get_ra_dec() { return pimpl_->get_ra_dec(); }
AltAz BisqueProtocolWrapper::get_alt_az() { return pimpl_->get_alt_az(); }
std::chrono::system_clock::time_point BisqueProtocolWrapper::get_utc_date() { return pimpl_->get_utc_date(); }
void BisqueProtocolWrapper::slew_to_ra_dec(double ra, double dec, std::uint64_t session) {
    pimpl_->slew_to_ra_dec(ra, dec, session);
}
bool BisqueProtocolWrapper::is_slew_complete() { return pimpl_->is_slew_complete(); }
void BisqueProtocolWrapper::sync_to_coordinates(double ra, double dec, std::uint64_t session) {
    pimpl_->sync_to_coordinates(ra, dec, session);
}
void BisqueProtocolWrapper::abort() { pimpl_->abort(); }
void BisqueProtocolWrapper::park(std::uint64_t session) { pimpl_->park(session); }
void BisqueProtocolWrapper::unpark(std::uint64_t session) { pimpl_->unpark(session); }
bool BisqueProtocolWrapper::is_parked() { return pimpl_->is_parked(); }
void BisqueProtocolWrapper::set_park_position(std::uint64_t session) { pimpl_->set_park_position(session); }
void BisqueProtocolWrapper::set_tracking(bool on, bool ign, double ra, double dec, std::uint64_t session) {
    pimpl_->set_tracking(on, ign, ra, dec, session);
}
bool BisqueProtocolWrapper::is_tracking() { return pimpl_->is_tracking(); }
void BisqueProtocolWrapper::find_home(std::uint64_t session) { pimpl_->find_home(session); }
int BisqueProtocolWrapper::get_pier_side() { return pimpl_->get_pier_side(); }
void BisqueProtocolWrapper::start_open_loop_motion(int dir, int rate, std::uint64_t session) {
    pimpl_->start_open_loop_motion(dir, rate, session);
}
void BisqueProtocolWrapper::stop_open_loop_motion() { pimpl_->stop_open_loop_motion(); }
void BisqueProtocolWrapper::guide(double ra, double dec, int timeout_ms, std::uint64_t session) {
    pimpl_->guide(ra, dec, timeout_ms, session);
}
std::string BisqueProtocolWrapper::send_command(const std::string& js, int t) { return pimpl_->send_command(js, t); }
void BisqueProtocolWrapper::send_ok_command(const std::string& js, int t) { pimpl_->send_ok_command(js, t); }
void BisqueProtocolWrapper::set_before_command_hook_for_testing(std::function<void()> hook) {
    pimpl_->set_before_command_hook_for_testing(std::move(hook));
}

} // namespace alpacacore::vendor::bisque
