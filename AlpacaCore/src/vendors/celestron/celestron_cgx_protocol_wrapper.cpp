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
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/tcp_connect.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol_wrapper.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <filesystem>
#include <map>
#include <string>
#include <utility>

namespace alpacacore::vendor::celestron {

namespace {

constexpr std::uint8_t kAuxStart = 0x3b;
constexpr std::size_t kMaximumFrameSize = 32;
constexpr auto kMaximumExchangeTimeout = std::chrono::seconds(5);
constexpr std::uint32_t kAuxPositionModulus = 1U << 24;

constexpr std::uint8_t kTcpSource = 0x20;                        // SkyPortal clients talk from 0x20; USB from 0x00
constexpr auto kTcpRetryAfter = std::chrono::milliseconds(300);  // rig 2026-11-20: WiFi reply p99 33 ms, max 134 ms
constexpr int kTcpMaxResends = 2;  // rig 2026-11-21: during a home a query and its first re-send were both lost
constexpr auto kTcpBacklogQuiet = std::chrono::milliseconds(200);
constexpr auto kTcpBacklogBound = std::chrono::seconds(2);
constexpr auto kUsbDefaultTimeout = std::chrono::milliseconds(500);
constexpr auto kTcpDefaultTimeout = std::chrono::milliseconds(1000);  // user decision 2: room for the 300 ms re-send

// The SkyPortal endpoints held by a TCP link, process-wide, so two devices never share one adapter: "host:port" to the
// holder's owner name. The mutex is a leaf under the wrapper's I/O lock: map operations only.
struct TcpEndpointRegistry {
    std::mutex mutex;
    std::map<std::string, std::string> holders;
};
TcpEndpointRegistry& tcp_endpoints() {
    static auto* registry = new TcpEndpointRegistry();  // NOLINT(cppcoreguidelines-owning-memory): exit order
    return *registry;
}

template <speed_t Baud>
void configure_aux_serial(struct termios& tty) {
    ::cfmakeraw(&tty);
    tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tty.c_cflag |= CS8 | CREAD | CLOCAL;
    ::cfsetispeed(&tty, Baud);
    ::cfsetospeed(&tty, Baud);
}

const char* link_prefix(bool tcp) { return tcp ? "Celestron CGX TCP: " : "Celestron CGX USB: "; }

[[noreturn]] void throw_link_error(bool tcp, const std::string& message) {
    throw AlpacaException(link_prefix(tcp) + message, AlpacaError::DriverException);
}

// A wire deadline that passed. Callers see the DriverException; only the TCP read retry tells it apart.
class AuxTimeout final : public AlpacaException {
public:
    using AlpacaException::AlpacaException;
};

// The caller of a read stopped waiting for its reply before the exchange's deadline (#4315). Not a fault of the link.
class AuxReadCutShort final : public AlpacaException {
public:
    AuxReadCutShort() : AlpacaException("Celestron CGX AUX read cut short by its caller") {}
};

[[noreturn]] void throw_timeout(bool tcp) {
    throw AuxTimeout(std::string(link_prefix(tcp)) + "AUX transaction timed out", AlpacaError::DriverException);
}

// The requests the TCP link re-sends, because a second copy changes nothing more than the first: the read-only motor
// queries (position, model, home done, slew done, guide active and version) and, slice 5c (user decision amending
// decision 3), the absolute tracking-rate writes (0x06, 0x07), which name the whole rate. The rig lost a tracking-off
// reply in a GOTO's correction loop (2026-11-21 23:41), and each leg now writes a rate twice.
bool resendable(const AuxFrame& request) {
    if (request.destination != 0x10 && request.destination != 0x11) return false;
    if (request.command == 0x06 || request.command == 0x07)
        return request.payload.size() == 2 || request.payload.size() == 3;
    if (!request.payload.empty()) return false;
    switch (request.command) {
        case 0x01:
        case 0x05:
        case 0x12:
        case 0x13:
        case 0x27:
        case 0xfe:
            return true;
        default:
            return false;
    }
}

// The motion and label commands whose lost TCP reply the axis status can settle (slice 3): home start, GOTO fast and
// slow, set position, guide pulse and the stop (MC_MOVE_POS 0). They are never re-sent; the rate writes (0x06, 0x07)
// have no readback and are re-sent instead (resendable()).
bool confirmable(const AuxFrame& request) {
    if (request.destination != 0x10 && request.destination != 0x11) return false;
    switch (request.command) {
        case 0x0b:
            return request.payload.empty();
        case 0x02:
        case 0x17:
        case 0x04:
            return request.payload.size() == 3;
        case 0x26:
            return request.payload.size() == 2;
        case 0x24:
            return request.payload == std::vector<std::uint8_t>{0x00};
        default:
            return false;
    }
}

// Encoder counts within which two readings are the same place: the driver's two-count label tolerance.
constexpr std::int64_t kConfirmCounts = 2;

std::uint32_t u24(const std::vector<std::uint8_t>& bytes) {
    return (static_cast<std::uint32_t>(bytes[0]) << 16) | (static_cast<std::uint32_t>(bytes[1]) << 8) | bytes[2];
}

// The distance between two 24-bit encoder positions, the short way round.
std::int64_t count_distance(std::uint32_t a, std::uint32_t b) {
    const std::int64_t delta =
        (static_cast<std::int64_t>(a) - static_cast<std::int64_t>(b)) & (kAuxPositionModulus - 1);
    return std::min<std::int64_t>(delta, kAuxPositionModulus - delta);
}

// A status query to the axis `wire` addressed, from the same source.
AuxFrame status_query(const AuxFrame& wire, std::uint8_t command) {
    return AuxFrame{.source = wire.source, .destination = wire.destination, .command = command, .payload = {}};
}

// The bytes after the start byte sum to zero with their checksum.
bool checksum_valid(const std::vector<std::uint8_t>& bytes, std::size_t frame_size) {
    unsigned int sum = 0;
    for (std::size_t i = 1; i < frame_size; ++i) sum += bytes[i];
    return (sum & 0xffU) == 0;
}

// errno values that say the TCP connection itself is gone (decision 0009 rule 2a).
bool tcp_connection_gone(int code) {
    return code == ECONNRESET || code == EPIPE || code == ENOTCONN || code == EBADF || code == ENOTSOCK;
}

std::uint8_t axis_address(CgxAxis axis) {
    switch (axis) {
        case CgxAxis::RightAscension:
        case CgxAxis::Declination:
            return static_cast<std::uint8_t>(axis);
    }
    throw AlpacaException("Celestron CGX AUX axis is invalid", AlpacaError::InvalidValue);
}

void require_empty_ack(bool tcp, const AuxFrame& response, const char* operation) {
    if (!response.payload.empty()) {
        throw_link_error(tcp, std::string(operation) + " returned an unexpected payload");
    }
}

bool decode_axis_completion(bool tcp, const AuxFrame& response, const char* operation) {
    if (response.payload.size() != 1 || (response.payload[0] != 0x00 && response.payload[0] != 0xff)) {
        throw_link_error(tcp, std::string(operation) + " returned an invalid completion status");
    }
    return response.payload[0] == 0xff;
}

std::uint32_t decode_position(bool tcp, const AuxFrame& response) {
    if (response.payload.size() != 3) {
        throw_link_error(tcp, "MC_GET_POSITION returned a payload that is not 24 bits");
    }
    return u24(response.payload);
}

bool decode_guide_active(bool tcp, const AuxFrame& response) {
    if (response.payload.size() != 1 || response.payload[0] > 1) {
        throw_link_error(tcp, "MC_AUX_GUIDE_ACTIVE returned an invalid status");
    }
    return response.payload[0] == 1;
}

}  // namespace

detail::CgxIoOps detail::cgx_posix_io() { return {::tcflush, ::poll, ::read, ::write, ::recv, util::set_nonblocking}; }

// poll() takes whole milliseconds. A positive wait shorter than 1 ms still gets one millisecond.
int detail::cgx_poll_timeout_ms(std::chrono::steady_clock::duration remaining) {
    const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(remaining).count();
    return remaining > std::chrono::steady_clock::duration::zero()
               ? static_cast<int>(std::max<std::int64_t>(1, milliseconds))
               : 0;
}

CelestronCgxProtocol::~CelestronCgxProtocol() { disconnect(); }

void CelestronCgxProtocol::connect_serial(const std::string& port_path, AuxLinkSpeed speed,
                                          std::chrono::milliseconds probe_wait) {
    if (port_path.empty()) {
        throw_link_error(false, "a serial port path is required");
    }

    std::lock_guard<std::mutex> lock(mutex_);
    link_lost_.store(false);
    recovered_retries_.store(0);
    {
        std::lock_guard<std::mutex> loss(loss_mutex_);
        loss_reason_.clear();
    }
    // A connect, failed or done, starts with a clear verdict on the link too (the fd kept across a logical
    // disconnect included); a new port moved in below brings its own clear one.
    link_.clear_loss();
    std::error_code path_error;
    const std::filesystem::path canonical = std::filesystem::canonical(port_path, path_error);
    const std::string registry_path = path_error ? port_path : canonical.string();
    struct stat held {
    }, current{};
    if (serial_fd_ >= 0 && registry_path == link_.key() && ::fstat(serial_fd_, &held) == 0 &&
        ::stat(port_path.c_str(), &current) == 0 && held.st_nlink != 0 && held.st_dev == current.st_dev &&
        held.st_ino == current.st_ino && held.st_rdev == current.st_rdev) {
        // The held fd kept collecting bus traffic while logically disconnected (rig 2026-11-22: an hour of stale
        // frames failed the first reply's checksum), so every reuse starts from clear input, as a fresh open does.
        if (io_.flush(serial_fd_, TCIFLUSH) != 0) {
            fail_serial_locked("input flush before reconnect", errno);
        }
        receive_buffer_.clear();
        // Recovery after a desync keeps no ownership gap. The failed exchange already advanced the session
        // generation and invalidated references; healthy_ stays false until a reply (decision 0009 rule 1).
        desynchronized_ = false;
        return;
    }
    disconnect_locked();
    tcp_.store(false);  // a socket held before was closed above
    // SerialLink (#1202) claims the port (a port another connected device
    // holds is refused, naming it; another device's probe is waited out),
    // takes TIOCEXCL and keeps the fd non-blocking. The lock is Required: the
    // process-local registry cannot exclude another daemon's serial probe, and
    // decision 0011 keeps this fd across logical disconnects.
    const auto configure =
        speed == AuxLinkSpeed::Baud9600 ? configure_aux_serial<B9600> : configure_aux_serial<B115200>;
    std::string error;
    util::SerialLink link = util::SerialLink::open(port_path, util::SerialClaimKind::Link, owner_, configure, &error,
                                                   probe_wait, util::SerialExclusive::Required);
    if (!link) {
        if (util::serial_port_holder(port_path)) {
            throw AlpacaException("Celestron CGX USB: " + error, AlpacaError::InvalidOperation);
        }
        throw_link_error(false, error);
    }
    if (io_.flush(link.fd(), TCIFLUSH) != 0) {
        throw_link_error(false, "cannot clear stale AUX input before reconnect: " + util::errno_string(errno));
    }

    link_ = std::move(link);
    receive_buffer_.clear();
    serial_fd_ = link_.fd();
    ++session_generation_;
    healthy_.store(true);
}

void CelestronCgxProtocol::connect_tcp(const std::string& host, int port, std::chrono::milliseconds timeout,
                                       const std::atomic<bool>* cancel) {
    if (host.empty()) {
        throw AlpacaException("Celestron CGX TCP: no adapter host is set", AlpacaError::InvalidValue);
    }
    if (port < 1 || port > 65535) {
        throw AlpacaException("Celestron CGX TCP: the port must be between 1 and 65535", AlpacaError::InvalidValue);
    }
    if (timeout <= std::chrono::milliseconds::zero() || timeout > kMaximumExchangeTimeout) {
        throw AlpacaException("Celestron CGX TCP: the connect timeout must be between 1 and 5000 ms",
                              AlpacaError::InvalidValue);
    }
    const std::string endpoint = "the adapter at " + host + " port " + std::to_string(port);
    // One deadline for the lookup and the connect (#2712). The lookup runs before the I/O lock is taken.
    const auto deadline = util::TcpDeadline::in(static_cast<int>(timeout.count()));
    const util::TcpLookup lookup = util::lookup_tcp_host(host, port, AF_UNSPEC, deadline, cancel);
    if (!lookup.error.empty()) {
        throw_link_error(true, "cannot connect to " + endpoint + ": " + lookup.error);
    }
    // The claim key is an address as looked up, so two spellings of one IPv6 address are one endpoint.
    const auto key_of = [port](const util::TcpAddress& address) {
        std::array<char, INET6_ADDRSTRLEN> text{};
        const auto& storage = address.storage;
        ::inet_ntop(storage.ss_family,
                    storage.ss_family == AF_INET
                        ? static_cast<const void*>(&reinterpret_cast<const sockaddr_in*>(&storage)->sin_addr)
                        : static_cast<const void*>(&reinterpret_cast<const sockaddr_in6*>(&storage)->sin6_addr),
                    text.data(), text.size());
        return std::string(text.data()) + ":" + std::to_string(port);
    };

    std::lock_guard<std::mutex> lock(mutex_);
    link_lost_.store(false);
    recovered_retries_.store(0);
    {
        std::lock_guard<std::mutex> loss(loss_mutex_);
        loss_reason_.clear();
    }
    disconnect_locked();
    link_.clear_loss();
    // Each address in turn, as util::connect_tcp() does (a name such as localhost can resolve to ::1 before 127.0.0.1);
    // each is claimed before its connect and released when that connect fails. Bounded: this runs under the I/O lock,
    // and a blocking connect to a host that is gone would hold it for the kernel's ~127 s.
    std::string failure;
    for (const auto& address : lookup.addresses) {
        const std::string key = key_of(address);
        {
            auto& registry = tcp_endpoints();
            std::lock_guard<std::mutex> claim(registry.mutex);
            const auto [holder, claimed] = registry.holders.emplace(key, owner_);
            if (!claimed) {
                throw AlpacaException("Celestron CGX TCP: " + endpoint + " is in use by " + holder->second,
                                      AlpacaError::InvalidOperation);
            }
        }
        tcp_endpoint_ = key;
        tcp_.store(true);
        const util::TcpConnectResult connected = util::connect_tcp_address(address, deadline, cancel);
        if (connected.fd >= 0) {
            serial_fd_ = connected.fd;
            break;
        }
        failure = connected.error;
        disconnect_locked();  // releases this address's claim
        if (std::chrono::steady_clock::now() >= deadline.at || (cancel != nullptr && cancel->load())) break;
    }
    if (serial_fd_ < 0) {
        throw_link_error(true, "cannot connect to " + endpoint + ": " + failure);
    }
    try {
        // Every read and write below waits with poll(), on a non-blocking socket as before.
        if (!io_.set_nonblocking(serial_fd_)) {
            throw_link_error(true, "cannot make the socket non-blocking: " + util::errno_string(errno));
        }
        drain_backlog_locked();
    } catch (...) {
        disconnect_locked();
        throw;
    }
    ++session_generation_;
    healthy_.store(true);
}

// The Gen4 adapter replays frames of an earlier session on a fresh connection (216 of them once, replies to source
// 0x20 among them, October rig log), and those would answer our first queries. Discard input until the socket has
// been quiet for kTcpBacklogQuiet, at most kTcpBacklogBound; exchange() discards any straggler before each send.
void CelestronCgxProtocol::drain_backlog_locked() {
    const auto bound = std::chrono::steady_clock::now() + kTcpBacklogBound;
    std::size_t discarded = 0;
    while (std::chrono::steady_clock::now() < bound) {
        pollfd descriptor{};
        descriptor.fd = serial_fd_;
        descriptor.events = POLLIN;
        const auto deadline = std::min(std::chrono::steady_clock::now() + kTcpBacklogQuiet, bound);
        const int ready =
            io_.poll(&descriptor, 1, detail::cgx_poll_timeout_ms(deadline - std::chrono::steady_clock::now()));
        if (ready == 0) break;
        if (ready < 0) {
            if (errno == EINTR) continue;
            throw_link_error(true, "socket poll failed: " + util::errno_string(errno));
        }
        discarded += discard_input_locked();
    }
    if (discarded > 0) {
        ALPACA_LOG_INFO("Celestron CGX", owner_ + ": discarded " + std::to_string(discarded) +
                                             " bytes the WiFi adapter sent before the first request");
    }
}

// TCP only: drops the receive buffer and every byte the socket holds now, without waiting (the startup backlog: its
// reports are stale too).
std::size_t CelestronCgxProtocol::discard_input_locked() {
    read_available_locked();
    const std::size_t discarded = receive_buffer_.size();
    receive_buffer_.clear();
    return discarded;
}

// TCP only: before a request is sent and on resync(), drops what the socket holds now, without waiting: bytes that
// arrive before a request is sent cannot be its reply (a duplicate after a re-send, a backlog straggler). A motor
// report among them is still handled, so it is never dropped unacknowledged.
void CelestronCgxProtocol::drain_input_locked(std::chrono::steady_clock::time_point deadline) {
    read_available_locked();
    // Over TCP a buffered frame has passed its checksum, so it always decodes.
    while (const auto bytes = buffered_frame_locked()) {
        static_cast<void>(take_report_locked(decode_aux_frame(*bytes), deadline));
    }
    receive_buffer_.clear();
}

// TCP only: appends every byte the socket holds now to the receive buffer, without waiting.
void CelestronCgxProtocol::read_available_locked() {
    std::array<std::uint8_t, 128> incoming{};
    while (true) {
        // NOLINTNEXTLINE(clang-analyzer-unix.BlockInCriticalSection): MSG_DONTWAIT on an O_NONBLOCK socket
        const ssize_t count = io_.receive(serial_fd_, incoming.data(), incoming.size(), MSG_DONTWAIT);
        if (count > 0) {
            receive_buffer_.insert(receive_buffer_.end(), incoming.begin(),
                                   incoming.begin() + static_cast<std::ptrdiff_t>(count));
        } else if (count == 0) {
            lose_link_locked("the adapter closed the connection");
        } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return;
        } else if (errno != EINTR) {
            fail_socket_locked("recv", errno);
        }
    }
}

// A failed socket call: a connection that is gone is a lost link (decision 0009 rule 2a); any other error closes the
// socket, since a half-sent frame or an unknown stream state must not reach the next command.
void CelestronCgxProtocol::fail_socket_locked(const char* operation, int code) {
    const auto error = util::errno_string(code);
    if (tcp_connection_gone(code)) lose_link_locked(std::string(operation) + ": " + error);
    disconnect_locked();
    throw_link_error(true, std::string("socket ") + operation + " failed: " + error);
}

// A flush on a held serial fd can be the first operation to observe an unplug, just like a read or write.
void CelestronCgxProtocol::fail_serial_locked(const char* operation, int code) {
    const auto error = util::errno_string(code);
    if (link_.note_error(code)) lose_link_locked(std::string(operation) + ": " + error);
    disconnect_locked();
    throw_link_error(false, std::string("serial ") + operation + " failed: " + error);
}

void CelestronCgxProtocol::resync() {
    std::lock_guard<std::mutex> lock(mutex_);
    resync_locked();
}

void CelestronCgxProtocol::resync_locked() {
    if (serial_fd_ < 0) {
        throw AlpacaException("Celestron AUX link is not connected", AlpacaError::NotConnected);
    }
    if (!desynchronized_) {
        return;
    }
    if (tcp_.load()) {
        drain_input_locked(std::chrono::steady_clock::now() + kTcpRetryAfter);  // tcflush() fails on a socket
    } else if (io_.flush(serial_fd_, TCIFLUSH) != 0) {
        fail_serial_locked("input flush before recovery", errno);
    }
    receive_buffer_.clear();
    desynchronized_ = false;  // healthy_ stays false until a reply (decision 0009 rule 1)
}

void CelestronCgxProtocol::disconnect() {
    std::lock_guard<std::mutex> lock(mutex_);
    disconnect_locked();
    // An explicit disconnect forgets the link's verdict (decision 0009 rule 5); lose_link_locked(), the port release
    // after a loss, keeps it.
    link_.clear_loss();
}

std::string CelestronCgxProtocol::link_fault() const {
    std::lock_guard<std::mutex> lock(loss_mutex_);
    return loss_reason_;
}

bool CelestronCgxProtocol::is_connected() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return serial_fd_ >= 0;
}

std::chrono::milliseconds CelestronCgxProtocol::checked_timeout(Timeout requested) const {
    const auto timeout = requested.value_or(tcp_.load() ? kTcpDefaultTimeout : kUsbDefaultTimeout);
    if (timeout <= std::chrono::milliseconds::zero() || timeout > kMaximumExchangeTimeout) {
        throw AlpacaException("Celestron CGX AUX timeout must be between 1 and 5000 ms", AlpacaError::InvalidValue);
    }
    return timeout;
}

AuxFrame CelestronCgxProtocol::exchange(const AuxFrame& request, Timeout requested) {
    const auto timeout = checked_timeout(requested);
    std::lock_guard<std::mutex> lock(mutex_);
    return exchange_locked(request, timeout);
}

AuxFrame CelestronCgxProtocol::resync_and_exchange(const AuxFrame& request, Timeout requested) {
    const auto timeout = checked_timeout(requested);
    std::lock_guard<std::mutex> lock(mutex_);
    resync_locked();
    return exchange_locked(request, timeout);
}

// `patience`, for a read-only query: the caller waits only this long for the reply, at most `timeout`, and gets
// AuxReadCutShort when that was less than `timeout`. The exchange keeps `timeout` for everything it writes, so no half
// frame is left behind.
AuxFrame CelestronCgxProtocol::exchange_locked(const AuxFrame& request, std::chrono::milliseconds timeout,
                                               std::optional<std::chrono::milliseconds> patience) {
    if (serial_fd_ < 0) {
        throw AlpacaException(tcp_.load() ? "Celestron CGX TCP is not connected" : "Celestron CGX USB is not connected",
                              AlpacaError::NotConnected);
    }
    const bool tcp = tcp_.load();
    AuxFrame wire = request;
    if (tcp) wire.source = kTcpSource;  // the source is the transport's, so callers build one frame for both
    if (desynchronized_) {
        throw_link_error(tcp_.load(), "AUX response timed out previously; reconnect before issuing another command");
    }

    const auto started = std::chrono::steady_clock::now();
    const auto deadline = started + timeout;
    const auto log_failure = [&](std::string_view reason) noexcept {
        try {
            const auto elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started);
            ALPACA_LOG_ERROR("Celestron CGX", "AUX transaction failed: source=" + std::to_string(wire.source) +
                                                  " destination=" + std::to_string(wire.destination) +
                                                  " command=" + std::to_string(wire.command) +
                                                  " elapsed_ms=" + std::to_string(elapsed.count()) + " timeout_ms=" +
                                                  std::to_string(timeout.count()) + " error=" + std::string(reason));
        } catch (...) {
            // Diagnostics must never replace the original transaction failure.
            return;
        }
    };
    std::vector<std::uint8_t> request_bytes;
    try {
        request_bytes = encode_aux_frame(wire);
    } catch (const std::invalid_argument& error) {
        throw_link_error(tcp_.load(), std::string("invalid AUX request: ") + error.what());
    }
    bool request_started = false;
    try {
        request_started = true;
        if (tcp) drain_input_locked(deadline);
        // A motion or label command over TCP is never re-sent: AUX has no transaction id, so a second copy could act
        // twice. When its reply has not come in 300 ms, the axis status says whether it took effect (slice 3).
        const bool confirm = tcp && confirmable(wire) && started + kTcpRetryAfter < deadline;
        std::optional<std::uint32_t> before;  // a GOTO's progress is measured from here
        if (confirm && (wire.command == 0x02 || wire.command == 0x17))
            before = decode_position(true, query_locked(status_query(wire, 0x01), deadline));
        const auto sent = std::chrono::steady_clock::now();
        write_frame_locked(request_bytes, deadline);
        if (!confirm)
            return await_reply_locked(wire, request_bytes, started, deadline, started + patience.value_or(timeout));
        try {
            const auto confirm_at = std::min(sent + kTcpRetryAfter, deadline);
            return await_reply_locked(wire, request_bytes, sent, confirm_at, confirm_at);
        } catch (const AuxTimeout&) {
            if (!took_effect_locked(wire, before, deadline)) {
                throw AuxTimeout(
                    "Celestron CGX TCP: AUX transaction timed out, and the axis status shows the command "
                    "did not take effect",
                    AlpacaError::DriverException);
            }
        }
        ALPACA_LOG_WARN("Celestron CGX",
                        "no reply over TCP in 300 ms: destination=" + std::to_string(wire.destination) +
                            " command=" + std::to_string(wire.command) + "; the axis status shows it took effect");
        ++recovered_retries_;  // a counter, not a fault (user decision 5)
        return AuxFrame{.source = wire.destination, .destination = wire.source, .command = wire.command, .payload = {}};
    } catch (const AuxReadCutShort&) {
        throw;  // the link is as it was: healthy, in its session, and at worst one late reply behind
    } catch (const std::invalid_argument& error) {
        if (request_started) {
            log_failure(error.what());
            desynchronized_ = true;
            ++session_generation_;
            healthy_.store(false);
        }
        throw_link_error(tcp_.load(), std::string("invalid AUX response: ") + error.what());
    } catch (const std::exception& error) {  // everything an exchange throws is a std::exception
        if (request_started) {
            log_failure(error.what());
            desynchronized_ = true;
            ++session_generation_;
            healthy_.store(false);
        }
        throw;
    }
}

// Reads the reply to `wire`, written at `sent`, until `deadline`. A read-only query or an absolute rate write over TCP
// whose reply has not come is written again 300 and 600 ms after it first went out, each time only while the deadline
// is later. No read waits past `give_up`: one that ends there before `deadline` throws AuxReadCutShort.
AuxFrame CelestronCgxProtocol::await_reply_locked(const AuxFrame& wire, const std::vector<std::uint8_t>& bytes,
                                                  std::chrono::steady_clock::time_point sent,
                                                  std::chrono::steady_clock::time_point deadline,
                                                  std::chrono::steady_clock::time_point give_up) {
    const bool tcp = tcp_.load();
    // The SkyPortal adapter sometimes TCP-acks a request and never puts it on the bus (about 1 in 1,300 to 2,900 idle,
    // rig 2026-11-20). During a home the losses come in bursts while the home-switch boards talk (rig 2026-11-21: a
    // query and its first re-send both lost), so a read-only query or a rate write gets two re-sends.
    const bool retryable = tcp && resendable(wire);
    int resends = 0;
    auto last_sent = sent;
    while (true) {
        const auto resend_at = sent + kTcpRetryAfter * (resends + 1);
        const bool may_resend = retryable && resends < kTcpMaxResends && resend_at < give_up;
        std::vector<std::uint8_t> frame;
        try {
            frame = read_frame_locked(may_resend ? resend_at : give_up);
        } catch (const AuxTimeout&) {
            if (!may_resend && give_up < deadline) throw AuxReadCutShort();
            if (!may_resend) throw;
            ++resends;
            ALPACA_LOG_WARN("Celestron CGX",
                            "no reply over TCP in " + std::to_string((kTcpRetryAfter * resends).count()) +
                                " ms: destination=" + std::to_string(wire.destination) +
                                " command=" + std::to_string(wire.command) + "; re-sent (" + std::to_string(resends) +
                                " of " + std::to_string(kTcpMaxResends) + ")");
            write_frame_locked(bytes, deadline);
            last_sent = std::chrono::steady_clock::now();
            continue;
        }
        const AuxFrame response = decode_aux_frame(frame);
        if (tcp && take_report_locked(response, deadline)) continue;
        // The reply swaps our addresses: a request echo (AMW006) and traffic for other devices never match.
        if (response.source == wire.destination && response.destination == wire.source &&
            response.command == wire.command) {
            healthy_.store(true);
            if (resends > 0) {
                ++recovered_retries_;  // one per lost reply recovered, a counter, not a fault (decision 5)
                drain_stragglers_locked(wire, resends, last_sent, give_up);
            }
            return response;
        }
        // AUX carries no transaction id. Discard traffic for another address or
        // command while preserving the one deadline for this exchange.
    }
}

// TCP only, after a reply to a re-sent `wire`: the other copies' replies may still be on their way, and one that
// landed after the next identical request went out would be taken for its reply (AUX has no transaction id, #2540).
// The drain before each send cannot drop it. Reads until `copies` more replies to `wire` have come, or 300 ms after
// the last copy went out (`last_sent`; a reply later than that is a lost one, as the re-send itself assumes), or the
// exchange's deadline, whichever is first.
void CelestronCgxProtocol::drain_stragglers_locked(const AuxFrame& wire, int copies,
                                                   std::chrono::steady_clock::time_point last_sent,
                                                   std::chrono::steady_clock::time_point deadline) {
    const auto until = std::min(last_sent + kTcpRetryAfter, deadline);
    while (copies > 0) {
        AuxFrame response;
        try {
            // TCP only: a buffered frame has passed its checksum, so it always decodes.
            response = decode_aux_frame(read_frame_locked(until));
        } catch (const AuxTimeout&) {
            return;
        }
        if (take_report_locked(response, deadline)) continue;
        if (response.source == wire.destination && response.destination == wire.source &&
            response.command == wire.command)
            --copies;
    }
}

// TCP only, inside an exchange: one status query to the axis `wire` addressed, within the exchange's deadline.
AuxFrame CelestronCgxProtocol::query_locked(const AuxFrame& query, std::chrono::steady_clock::time_point deadline) {
    const auto bytes = encode_aux_frame(query);
    drain_input_locked(deadline);  // a late reply to the command is dropped here, never taken for this one
    const auto sent = std::chrono::steady_clock::now();
    write_frame_locked(bytes, deadline);
    return await_reply_locked(query, bytes, sent, deadline, deadline);
}

// Whether the axis status shows that `wire`, whose reply was lost, took effect (slice 3, user decision 3). `before`
// is a GOTO axis's position read just before the GOTO went out.
bool CelestronCgxProtocol::took_effect_locked(const AuxFrame& wire, std::optional<std::uint32_t> before,
                                              std::chrono::steady_clock::time_point deadline) {
    const auto position = [&] { return decode_position(true, query_locked(status_query(wire, 0x01), deadline)); };
    const auto done = [&](std::uint8_t command, const char* operation) {
        return decode_axis_completion(true, query_locked(status_query(wire, command), deadline), operation);
    };
    switch (wire.command) {
        case 0x0b:  // searching is proof; done is not, since a mount homed earlier reads done without a new search
            return !done(0x12, "MC_LEVEL_DONE");
        case 0x02:
        case 0x17: {
            // Closer to the target than before is proof; done at the target covers a GOTO with nowhere to go. Only
            // with the axis untracked: tracking toward the target reads closer with no GOTO (sidereal is ~58 counts per
            // 300 ms). The driver turns tracking off before every GOTO it sends (#2541).
            const bool finished = done(0x13, "MC_SLEW_DONE");
            const auto target = u24(wire.payload);
            const auto remaining = count_distance(position(), target);
            return (before && remaining + kConfirmCounts < count_distance(*before, target)) ||
                   (finished && remaining <= kConfirmCounts);
        }
        case 0x04:
            return count_distance(position(), u24(wire.payload)) <= kConfirmCounts;
        case 0x26:
            return decode_guide_active(true, query_locked(status_query(wire, 0x27), deadline));
        default: {
            // 0x24, the stop: confirmable() admits no other command. Still is what a stop is for: done, and two
            // positions a round trip apart agree (an idle axis counts). An axis still tracking (~4 counts a WiFi round
            // trip) reads not confirmed and gets the send-only stop.
            const auto first = position();
            const bool finished = done(0x13, "MC_SLEW_DONE");
            return finished && count_distance(position(), first) <= kConfirmCounts;
        }
    }
}

std::uint32_t CelestronCgxProtocol::get_axis_position(CgxAxis axis, Timeout timeout) {
    return decode_position(
        tcp_.load(),
        exchange(AuxFrame{.source = 0x00, .destination = axis_address(axis), .command = 0x01, .payload = {}}, timeout));
}

void CelestronCgxProtocol::set_axis_position(CgxAxis axis, std::uint32_t position, Timeout timeout) {
    if (position >= kAuxPositionModulus) {
        throw AlpacaException("Celestron CGX encoder position must fit in 24 bits", AlpacaError::InvalidValue);
    }
    const AuxFrame request{.source = 0x00,
                           .destination = axis_address(axis),
                           .command = 0x04,
                           .payload = {static_cast<std::uint8_t>(position >> 16),
                                       static_cast<std::uint8_t>(position >> 8), static_cast<std::uint8_t>(position)}};
    require_empty_ack(tcp_.load(), exchange(request, timeout), "MC_SET_POSITION");
}

void CelestronCgxProtocol::goto_axis_fast(CgxAxis axis, std::uint32_t position, Timeout timeout) {
    goto_axis(axis, position, 0x02, "MC_GOTO_FAST", timeout);
}

void CelestronCgxProtocol::goto_axis_slow(CgxAxis axis, std::uint32_t position, Timeout timeout) {
    goto_axis(axis, position, 0x17, "MC_GOTO_SLOW", timeout);
}

void CelestronCgxProtocol::goto_axis(CgxAxis axis, std::uint32_t position, std::uint8_t command, const char* operation,
                                     Timeout timeout) {
    if (position >= kAuxPositionModulus) {
        throw AlpacaException("Celestron CGX GOTO position must fit in 24 bits", AlpacaError::InvalidValue);
    }
    const AuxFrame request{.source = 0x00,
                           .destination = axis_address(axis),
                           .command = command,
                           .payload = {static_cast<std::uint8_t>(position >> 16),
                                       static_cast<std::uint8_t>(position >> 8), static_cast<std::uint8_t>(position)}};
    require_empty_ack(tcp_.load(), exchange(request, timeout), operation);
}

bool CelestronCgxProtocol::is_axis_slew_done(CgxAxis axis, Timeout timeout) {
    return decode_axis_completion(
        tcp_.load(),
        exchange(AuxFrame{.source = 0x00, .destination = axis_address(axis), .command = 0x13, .payload = {}}, timeout),
        "MC_SLEW_DONE");
}

void CelestronCgxProtocol::start_axis_home(CgxAxis axis, Timeout timeout) {
    require_empty_ack(
        tcp_.load(),
        exchange(AuxFrame{.source = 0x00, .destination = axis_address(axis), .command = 0x0b, .payload = {}}, timeout),
        "MC_LEVEL_START");
}

bool CelestronCgxProtocol::is_axis_home_done(CgxAxis axis, Timeout timeout) {
    return decode_axis_completion(
        tcp_.load(),
        exchange(AuxFrame{.source = 0x00, .destination = axis_address(axis), .command = 0x12, .payload = {}}, timeout),
        "MC_LEVEL_DONE");
}

void CelestronCgxProtocol::pulse_guide_axis(CgxAxis axis, int velocity_percent, int duration_centiseconds,
                                            Timeout timeout) {
    if (velocity_percent < -100 || velocity_percent > 100 || duration_centiseconds < 1 || duration_centiseconds > 255) {
        throw AlpacaException("Celestron CGX pulse guide rate or duration is out of range", AlpacaError::InvalidValue);
    }
    const auto velocity = static_cast<std::uint8_t>(static_cast<std::int8_t>(velocity_percent));
    const AuxFrame request{.source = 0x00,
                           .destination = axis_address(axis),
                           .command = 0x26,
                           .payload = {velocity, static_cast<std::uint8_t>(duration_centiseconds)}};
    require_empty_ack(tcp_.load(), exchange(request, timeout), "MC_AUX_GUIDE");
}

bool CelestronCgxProtocol::is_aux_guide_active(CgxAxis axis, Timeout timeout) {
    return decode_guide_active(
        tcp_.load(),
        exchange(AuxFrame{.source = 0x00, .destination = axis_address(axis), .command = 0x27, .payload = {}}, timeout));
}

std::optional<bool> CelestronCgxProtocol::is_aux_guide_active_within(CgxAxis axis,
                                                                     std::chrono::milliseconds remaining) {
    const auto patience = checked_timeout(remaining);
    const auto timeout = std::max(patience, checked_timeout(std::nullopt));
    const AuxFrame request{.source = 0x00, .destination = axis_address(axis), .command = 0x27, .payload = {}};
    std::lock_guard<std::mutex> lock(mutex_);
    try {
        return decode_guide_active(tcp_.load(), exchange_locked(request, timeout, patience));
    } catch (const AuxReadCutShort&) {
        return std::nullopt;
    }
}

// A motor controller's unsolicited report to this client (0x20) or to every client (0x00), forwarded by the adapter:
// 0x50 with payload 0 is a low battery; any other 0x50, and 0x51, a motion limit or motor error. Each is acknowledged
// (addresses swapped, same command, empty payload). A fault is a session error (decision 0011 rule 2): the stream is
// desynchronized and the session bumped before the throw, so motion needs FindHome again. False for any other frame.
bool CelestronCgxProtocol::take_report_locked(const AuxFrame& frame, std::chrono::steady_clock::time_point deadline) {
    if ((frame.command != 0x50 && frame.command != 0x51) || (frame.source != 0x10 && frame.source != 0x11) ||
        (frame.destination != kTcpSource && frame.destination != 0x00)) {
        return false;
    }
    write_frame_locked(
        encode_aux_frame(AuxFrame{
            .source = frame.destination, .destination = frame.source, .command = frame.command, .payload = {}}),
        deadline);
    const std::string axis = frame.source == 0x10 ? "RA" : "Dec";
    if (frame.command == 0x50 && frame.payload == std::vector<std::uint8_t>{0x00}) {
        ALPACA_LOG_WARN("Celestron CGX", owner_ + ": the " + axis + " motor controller reports a low battery");
        return true;
    }
    desynchronized_ = true;
    ++session_generation_;
    healthy_.store(false);
    throw_link_error(true, "the " + axis + " motor controller reports a motion limit or motor error (command " +
                               std::to_string(frame.command) + "); run FindHome before moving the mount again");
}

void CelestronCgxProtocol::send_stop(CgxAxis axis) {
    const auto address = axis_address(axis);
    std::lock_guard<std::mutex> lock(mutex_);
    if (serial_fd_ < 0) {
        throw AlpacaException(tcp_.load() ? "Celestron CGX TCP is not connected" : "Celestron CGX USB is not connected",
                              AlpacaError::NotConnected);
    }
    // No reply is read, so desynchronized_ does not stop it. A late ACK never matches a query (another command), and
    // the pre-send drain drops one that arrived before the next request.
    const std::uint8_t source = tcp_.load() ? kTcpSource : 0x00;
    const auto deadline = std::chrono::steady_clock::now() + kTcpRetryAfter;
    write_frame_locked(
        encode_aux_frame(AuxFrame{.source = source, .destination = address, .command = 0x24, .payload = {0}}),
        deadline);
    write_frame_locked(
        encode_aux_frame(AuxFrame{.source = source, .destination = address, .command = 0x06, .payload = {0, 0, 0}}),
        deadline);
}

void CelestronCgxProtocol::disconnect_locked() {
    healthy_.store(false);
    if (serial_fd_ >= 0) {
        ++session_generation_;
        if (tcp_.load()) ::close(serial_fd_);  // a serial fd belongs to link_
        serial_fd_ = -1;
    }
    link_.close();  // releases TIOCEXCL and the registry claim
    if (!tcp_endpoint_.empty()) {
        auto& registry = tcp_endpoints();
        std::lock_guard<std::mutex> claim(registry.mutex);
        registry.holders.erase(tcp_endpoint_);
        tcp_endpoint_.clear();
    }
    receive_buffer_.clear();
    desynchronized_ = false;
}

// Decision 0009 rule 2a: the port is gone. Release it so a replugged device can be reopened, then latch link_lost_ for
// the driver (its Connected getter, its poll and its connect) and fail with NotConnected. Caller holds mutex_ inside an
// exchange; the drivers call the wrapper with their own mutex_ free, so no driver lock is taken under this one. The
// errno verdict that leads here is the link's (link_.note_error(), util::SerialLink, #2262); the wrapper keeps its own
// latch and text because a hangup on poll() and an end of file lose the link with no errno, the drivers read the
// owner's text, and the latch is published only after the port is released.
void CelestronCgxProtocol::lose_link_locked(const std::string& reason) {
    const bool tcp = tcp_.load();
    ALPACA_LOG_ERROR("Celestron CGX",
                     owner_ + " link lost: " + reason +
                         (tcp ? " (socket closed; reconnect to resume)" : " (port released; reconnect to resume)"));
    {
        std::lock_guard<std::mutex> loss(loss_mutex_);
        loss_reason_ = owner_ + (tcp ? " TCP link lost (" : " serial link lost (") + reason + ")";
    }
    disconnect_locked();
    link_lost_.store(true);  // after the release: a reader that sees the flag finds the port free
    throw AlpacaException(link_fault(), AlpacaError::NotConnected);
}

void CelestronCgxProtocol::wait_for_locked(short events, std::chrono::steady_clock::time_point deadline) {
    while (true) {
        if (std::chrono::steady_clock::now() >= deadline) {
            throw_timeout(tcp_.load());
        }
        struct pollfd descriptor {};
        descriptor.fd = serial_fd_;
        descriptor.events = events;
        const int result =
            io_.poll(&descriptor, 1, detail::cgx_poll_timeout_ms(deadline - std::chrono::steady_clock::now()));
        if (result > 0) {
            if (std::chrono::steady_clock::now() >= deadline) {
                throw_timeout(tcp_.load());
            }
            // A socket can hold a last reply beside its FIN or RST; recv() and send() judge the connection.
            if (tcp_.load() && (descriptor.revents & events) != 0) {
                return;
            }
            if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                lose_link_locked("hangup");
            }
            if ((descriptor.revents & events) != 0) {
                return;
            }
            continue;
        }
        if (result == 0) {
            if (std::chrono::steady_clock::now() >= deadline) {
                throw_timeout(tcp_.load());
            }
            continue;
        }
        if (errno != EINTR) {
            throw_link_error(tcp_.load(), std::string(tcp_.load() ? "socket" : "serial") +
                                              " poll failed: " + util::errno_string(errno));
        }
    }
}

void CelestronCgxProtocol::write_frame_locked(const std::vector<std::uint8_t>& bytes,
                                              std::chrono::steady_clock::time_point deadline) {
    if (tcp_.load()) {
        wait_for_locked(POLLOUT, deadline);
        // send_all() completes a short send; when it cannot, the adapter may hold half a frame, so the socket closes.
        if (!util::send_all(serial_fd_, reinterpret_cast<const char*>(bytes.data()), bytes.size(), MSG_NOSIGNAL)) {
            fail_socket_locked("send", errno);
        }
        return;
    }
    std::size_t written = 0;
    while (written < bytes.size()) {
        wait_for_locked(POLLOUT, deadline);
        const ssize_t count = io_.write(serial_fd_, bytes.data() + written, bytes.size() - written);
        if (count > 0) {
            written += static_cast<std::size_t>(count);
        } else if (count < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
            fail_serial_locked("write", errno);
        }
    }
}

// The next complete frame in the receive buffer, junk before it skipped; nullopt until one is there.
std::optional<std::vector<std::uint8_t>> CelestronCgxProtocol::buffered_frame_locked() {
    while (true) {
        const auto start = std::find(receive_buffer_.begin(), receive_buffer_.end(), kAuxStart);
        receive_buffer_.erase(receive_buffer_.begin(), start);
        if (receive_buffer_.size() >= 2) {
            const std::size_t length = receive_buffer_[1];
            if (length < 3 || length + 3 > kMaximumFrameSize) {
                receive_buffer_.erase(receive_buffer_.begin());
                continue;
            }
            const std::size_t frame_size = length + 3;
            if (receive_buffer_.size() >= frame_size && tcp_.load() && !checksum_valid(receive_buffer_, frame_size)) {
                // The adapter forwards collision debris (rig 2026-11-20): drop this start byte and resync on the
                // next one. A read-only query or rate write whose reply was lost this way is re-sent by exchange().
                receive_buffer_.erase(receive_buffer_.begin());
                continue;
            }
            if (receive_buffer_.size() >= frame_size) {
                std::vector<std::uint8_t> frame(receive_buffer_.begin(),
                                                receive_buffer_.begin() + static_cast<std::ptrdiff_t>(frame_size));
                receive_buffer_.erase(receive_buffer_.begin(),
                                      receive_buffer_.begin() + static_cast<std::ptrdiff_t>(frame_size));
                return frame;
            }
        }
        return std::nullopt;
    }
}

std::vector<std::uint8_t> CelestronCgxProtocol::read_frame_locked(std::chrono::steady_clock::time_point deadline) {
    while (true) {
        if (std::chrono::steady_clock::now() >= deadline) {
            throw_timeout(tcp_.load());
        }
        if (auto frame = buffered_frame_locked()) return std::move(*frame);

        wait_for_locked(POLLIN, deadline);
        std::array<std::uint8_t, 128> incoming{};
        const bool tcp = tcp_.load();
        ssize_t count = 0;
        // The owned fd (or socket) stays O_NONBLOCK; the lock serializes whole AUX exchanges.
        if (tcp) {
            // NOLINTNEXTLINE(clang-analyzer-unix.BlockInCriticalSection): the socket is O_NONBLOCK
            count = io_.receive(serial_fd_, incoming.data(), incoming.size(), 0);
        } else {
            // NOLINTNEXTLINE(clang-analyzer-unix.BlockInCriticalSection): the fd is O_NONBLOCK
            count = io_.read(serial_fd_, incoming.data(), incoming.size());
        }
        if (count > 0) {
            receive_buffer_.insert(receive_buffer_.end(), incoming.begin(),
                                   incoming.begin() + static_cast<std::ptrdiff_t>(count));
        } else if (count == 0) {
            lose_link_locked(tcp ? "the adapter closed the connection" : "end of file");
        } else if (tcp && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
            fail_socket_locked("recv", errno);
        } else if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
            fail_serial_locked("read", errno);
        }
    }
}

}  // namespace alpacacore::vendor::celestron
