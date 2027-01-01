// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// Socket-level tests for the Server request-read path (RequestCollector) and the
// keep-alive connection loop, which the Router-level test_routing cases cannot
// reach because they feed Router::route directly. Covers the header-size (431)
// boundary fixed in #128 (the cap must be enforced on the recv chunk that
// contains the \r\n\r\n terminator, not only on earlier chunks; see issue
// #129), HTTP/1.1 persistence and its bounds, the framing gate that decides
// whether a connection may stay open, and the graceful close path.

#include <alpacacore/device_registry.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/logging.h>
#include <alpacahttp/config.h>
#include <alpacahttp/server.h>
#include <alpacahttp/util/logging_adapter.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "http/thread_join.h"
#include "route_table_stubs.h"
#include "test_assert.h"

namespace {

// Must match kMaxHeaderBytes in AlpacaHTTP/src/http/server.cpp (not exported).
constexpr std::size_t kMaxHeaderBytes = 64 * 1024;

// Must match kMaxRequestsPerConnection in AlpacaHTTP/src/http/server.cpp (not exported).
constexpr std::uint64_t kMaxRequestsPerConnection = 1000;

// Aborts the process if not disarmed within `budget` -- turns a regression
// that HANGS (a join that never returns) into a failed test with a clear
// message instead of a test binary that never exits and just times out the
// CI job. Construct at the top of a scope that must complete within budget;
// destructor disarms it.
//
// It is a hang detector, not a timing check: the cases' own EXPECTs measure
// the bounds they pin. So every budget is stretched by kSlowRunnerFactor. On
// a loaded ASan + UBSan runner this program ran over 40 times slower than on
// an idle host: a one-worker send-limit case that takes 0.34 s idle took 15.6 s
// there, and the next one tripped its 20 s watchdog (#2854). The stretched
// budgets stay under the 900 s per-test ctest timeout.
constexpr int kSlowRunnerFactor = 6;

class Watchdog {
public:
    explicit Watchdog(std::chrono::milliseconds budget, std::string label)
        : label_(std::move(label)), thread_([this, budget] {
              std::unique_lock<std::mutex> lock(mutex_);
              if (!cv_.wait_for(lock, budget * kSlowRunnerFactor, [this] { return disarmed_; })) {
                  std::fprintf(stderr, "WATCHDOG TIMEOUT: %s did not complete within budget\n", label_.c_str());
                  std::abort();
              }
          }) {}

    ~Watchdog() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            disarmed_ = true;
        }
        cv_.notify_all();
        thread_.join();
    }

    Watchdog(const Watchdog&) = delete;
    Watchdog& operator=(const Watchdog&) = delete;

private:
    std::string label_;
    std::mutex mutex_;
    std::condition_variable cv_;
    bool disarmed_ = false;
    std::thread thread_;
};

// Send `data` to 127.0.0.1:port in two writes — the terminator-bearing tail
// goes in the second write so we exercise the fixed path (the chunk that finds
// \r\n\r\n must itself be size-checked). Returns the first line of the response,
// or "" if the connection produced nothing.
std::string send_split_request(std::uint16_t port, const std::string& data, std::size_t first_chunk) {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    EXPECT(fd >= 0);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return "";
    }

    first_chunk = std::min(first_chunk, data.size());
    ::send(fd, data.data(), first_chunk, 0);
    // Brief gap so the two writes tend to arrive as separate recvs on the server.
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ::send(fd, data.data() + first_chunk, data.size() - first_chunk, 0);

    std::string response;
    char buf[2048];
    for (;;) {
        ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) {
            break;
        }
        response.append(buf, static_cast<std::size_t>(n));
        if (response.find("\r\n") != std::string::npos) {
            break;  // have the status line
        }
    }
    ::close(fd);

    auto eol = response.find("\r\n");
    return eol == std::string::npos ? response : response.substr(0, eol);
}

// Build a request whose header block (bytes before the terminating \r\n\r\n) is
// exactly `header_bytes` long, padding a single X-Pad header to hit the target.
std::string make_request_with_header_size(std::size_t header_bytes) {
    const std::string prefix = "GET / HTTP/1.1\r\nX-Pad: ";
    EXPECT(header_bytes >= prefix.size());
    std::string req = prefix;
    req.append(header_bytes - prefix.size(), 'a');
    req.append("\r\n\r\n");  // ends X-Pad line + empty line => \r\n\r\n terminator
    return req;
}

// --- keep-alive helpers ------------------------------------------------------

// Read back the ephemeral port a just-started Server bound, retrying
// briefly: is_running() goes true before the listener is actually created,
// so bound_port() may answer 0
// for a few milliseconds after start_async() returns. Returns 0 if the port
// never showed up within the budget.
std::uint16_t wait_for_bound_port(alpacahttp::Server& server, int budget_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(budget_ms);
    std::uint16_t port = 0;
    while (port == 0 && std::chrono::steady_clock::now() < deadline) {
        port = server.bound_port();
        if (port == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    return port;
}

// Wait for a management restart's delayed thread to make its last write to
// the server. A new listener answering proves start_async() ran, not that the
// thread has finished: stop() racing its tail can read is_running() true, and
// the Server can leave scope while that thread still writes its members.
bool wait_for_restart_done(const alpacahttp::Server& server, int budget_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(budget_ms);
    while (server.restart_in_progress_for_test() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return !server.restart_in_progress_for_test();
}

int connect_local(std::uint16_t port, int receive_buffer = 0) {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    EXPECT(fd >= 0);
    if (receive_buffer > 0) {
        // Set before connect so the small receive window is negotiated in SYN.
        EXPECT(setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &receive_buffer, sizeof(receive_buffer)) == 0);
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}

// connect_local() from another address of the loopback network.
int connect_from(const char* source, std::uint16_t port) {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    EXPECT(fd >= 0);
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = inet_addr(source);
    EXPECT(::bind(fd, reinterpret_cast<sockaddr*>(&local), sizeof(local)) == 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}

// MSG_NOSIGNAL matters here: several cases below deliberately make the server
// close first (the request cap, the malformed request, stop() under load), so
// a send can land on an already-closed socket. Without it the test process
// takes SIGPIPE and dies instead of failing an EXPECT with a usable message.
void send_all(int fd, const std::string& data) {
    EXPECT(::send(fd, data.data(), data.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(data.size()));
}

// Read exactly one HTTP response (status line + headers + Content-Length body)
// from `fd`. `carry` holds bytes already received past the previous response
// (pipelined replies) and is updated for the next call. Returns "" if the
// peer closed before a full header block arrived.
std::string read_one_response(int fd, std::string& carry) {
    char tmp[4096];
    std::size_t header_end = carry.find("\r\n\r\n");
    while (header_end == std::string::npos) {
        ssize_t n = ::recv(fd, tmp, sizeof(tmp), 0);
        if (n <= 0) {
            return "";
        }
        carry.append(tmp, static_cast<std::size_t>(n));
        header_end = carry.find("\r\n\r\n");
    }
    std::string headers = carry.substr(0, header_end);
    std::transform(headers.begin(), headers.end(), headers.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    std::size_t content_length = 0;
    auto pos = headers.find("content-length:");
    if (pos != std::string::npos) {
        content_length = std::stoul(headers.substr(pos + std::strlen("content-length:")));
    }
    const std::size_t total = header_end + 4 + content_length;
    while (carry.size() < total) {
        ssize_t n = ::recv(fd, tmp, sizeof(tmp), 0);
        if (n <= 0) {
            break;
        }
        carry.append(tmp, static_cast<std::size_t>(n));
    }
    std::string response = carry.substr(0, total);
    carry.erase(0, total);
    return response;
}

// Report body bytes received with the headers so callers can count the full body.
std::string read_response_headers(int fd, std::size_t* body_bytes = nullptr) {
    std::string response;
    char buffer[1024];
    while (response.find("\r\n\r\n") == std::string::npos) {
        const ssize_t received = ::recv(fd, buffer, sizeof(buffer), 0);
        if (received <= 0) {
            return {};
        }
        response.append(buffer, static_cast<std::size_t>(received));
    }
    const auto header_size = response.find("\r\n\r\n") + 4;
    if (body_bytes) {
        *body_bytes = response.size() - header_size;
    }
    return response.substr(0, header_size);
}

// open-astro#547: minimal telescope stub for the end-to-end watchdog-timer
// wiring test below. Always connected and always "slewing" so a single
// routed request is enough to arm the watchdog; abort_slew() counts its own
// calls instead of touching any mount state.
class WatchdogStubTelescope final : public alpacacore::TelescopeDriver {
public:
    explicit WatchdogStubTelescope(int number) : number_(number) {}

    int get_device_number() const override { return number_; }
    std::string get_name() const override { return "Watchdog Stub"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::Telescope; }
    std::string fallback_unique_id() const override { return "watchdog-stub-" + std::to_string(number_); }
    std::string get_description() const override { return "fake telescope"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 4; }
    bool get_connected() const override { return true; }
    void set_connected(bool) override {}
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }
    std::chrono::system_clock::time_point get_utc_date() const override { return {}; }
    void set_utc_date(std::chrono::system_clock::time_point) override {}
    alpacacore::AlignmentMode get_alignment_mode() const override { return alpacacore::AlignmentMode::GermanPolar; }
    double get_altitude() const override { return 0.0; }
    double get_aperture_diameter() const override { return 0.0; }
    void set_aperture_diameter(double) override {}
    double get_aperture_area() const override { return 0.0; }
    bool get_at_home() const override { return false; }
    bool get_at_park() const override { return false; }
    double get_azimuth() const override { return 0.0; }
    bool get_can_find_home() const override { return false; }
    bool get_can_park() const override { return false; }
    bool get_can_pulse_guide() const override { return false; }
    bool get_is_pulse_guiding() const override { return false; }
    bool get_can_set_declination_rate() const override { return false; }
    bool get_can_set_guide_rates() const override { return false; }
    bool get_can_set_park() const override { return false; }
    bool get_can_set_pier_side() const override { return false; }
    bool get_can_set_right_ascension_rate() const override { return false; }
    bool get_can_set_tracking() const override { return false; }
    bool get_can_slew_alt_az() const override { return false; }
    bool get_can_slew_alt_az_async() const override { return false; }
    bool get_can_sync_alt_az() const override { return false; }
    bool get_can_slew() const override { return false; }
    bool get_can_slew_async() const override { return false; }
    bool get_can_sync() const override { return false; }
    bool get_can_unpark() const override { return false; }
    double get_declination() const override { return 0.0; }
    double get_declination_rate() const override { return 0.0; }
    void set_declination_rate(double) override {}
    bool get_tracking() const override { return true; }
    void set_tracking(bool) override {}
    double get_focal_length() const override { return 0.0; }
    void set_focal_length(double) override {}
    alpacacore::GuideRate get_guide_rate() const override { return alpacacore::GuideRate{}; }
    void set_guide_rate(const alpacacore::GuideRate&) override {}
    double get_right_ascension() const override { return 0.0; }
    double get_right_ascension_rate() const override { return 0.0; }
    void set_right_ascension_rate(double) override {}
    int get_side_of_pier() const override { return 0; }
    void set_side_of_pier(int) override {}
    int get_destination_side_of_pier(double, double) const override { return 0; }
    alpacacore::EquatorialSystem get_equatorial_system() const override {
        return alpacacore::EquatorialSystem::Topocentric;
    }
    bool get_does_refraction() const override { return false; }
    void set_does_refraction(bool) override {}
    int get_slew_settle_time() const override { return 0; }
    void set_slew_settle_time(int) override {}
    double get_sidereal_time() const override { return 0.0; }
    double get_site_elevation() const override { return 0.0; }
    void set_site_elevation(double) override {}
    double get_site_latitude() const override { return 0.0; }
    void set_site_latitude(double) override {}
    double get_site_longitude() const override { return 0.0; }
    void set_site_longitude(double) override {}
    // Always slewing: this stub's only job is to prove the timer thread
    // reaches stop_motion_if_client_silent() and that it can stop a
    // telescope, not to model a real motion state machine.
    bool get_slewing() const override { return true; }
    double get_target_declination() const override { return 0.0; }
    void set_target_declination(double) override {}
    double get_target_right_ascension() const override { return 0.0; }
    void set_target_right_ascension(double) override {}
    int get_tracking_rate() const override { return 0; }
    void set_tracking_rate(int) override {}
    std::vector<int> get_tracking_rates() const override { return {}; }
    void find_home() override {}
    void park() override {}
    void pulse_guide(int, int) override {}
    void set_park() override {}
    // open-astro#547 review finding: a slow SlewToCoordinatesAsync initiator can
    // block the HTTP worker for as long as the goto takes. slew_sleep_ms
    // lets a test hold this call in flight past the watchdog interval, to
    // prove the client's own request never gets aborted out from under it.
    std::atomic<int> slew_sleep_ms{0};
    // The thread inside the in-flight slew, for a test that must tell the busy
    // worker from the idle ones.
    std::atomic<std::thread::id> slew_thread{};
    // The router serves the synchronous forms through the async initiators
    // (#1660), so the stub holds the async initiator in flight; the guard
    // under test is the same.
    void slew_to_coordinates(double, double) override {}
    void slew_to_coordinates_async(double, double) override {
        const int ms = slew_sleep_ms.load();
        if (ms > 0) {
            slew_thread.store(std::this_thread::get_id());
            std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        }
    }
    void slew_to_target() override {}
    void slew_to_target_async() override {}
    void sync_to_coordinates(double, double) override {}
    void sync_to_target() override {}
    void unpark() override {}
    bool get_can_move_axis(int) const override { return false; }
    void move_axis(int, double) override {}
    std::pair<double, double> get_axis_rate_range(int) const override { return {0.0, 0.0}; }
    void abort_slew() override { ++aborts; }
    void slew_to_alt_az(double, double) override {}
    void slew_to_alt_az_async(double, double) override {}
    void sync_to_alt_az(double, double) override {}

    std::atomic<int> aborts{0};

private:
    int number_;
};

// True if the server has closed the connection (EOF within `ms`); false if it
// is still open (the peek times out).
//
// The previous receive timeout is saved and restored. Without that, every
// read_one_response() after a peer_closed() check inherits this function's
// short budget (a few hundred ms), and a response that merely arrives slowly
// on a loaded CI machine comes back as "" -- which the following EXPECT then
// reports as "server closed", sending the reader after a bug that isn't there.
bool peer_closed(int fd, int ms) {
    struct timeval previous {};
    socklen_t previous_len = sizeof(previous);
    const bool saved = ::getsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &previous, &previous_len) == 0;

    struct timeval tv {};
    tv.tv_sec = ms / 1000;
    tv.tv_usec = (ms % 1000) * 1000;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    char c = 0;
    const bool closed = ::recv(fd, &c, 1, MSG_PEEK) == 0;

    if (saved) {
        ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &previous, previous_len);
    }
    return closed;
}

// Captures every log line from construction to destruction and lets a case
// wait for one on a condition variable, so a case that waits for a delayed
// management callback or a listener never sleeps or polls.
class LogWaiter {
public:
    // `on_line`, when given, sees each line first, on the thread that logs it, and may block there. The log sink's lock
    // is held meanwhile, so every other thread that logs waits too.
    explicit LogWaiter(std::function<void(std::string_view)> on_line = {}) : on_line_(std::move(on_line)) {
        alpacahttp::Config logging_config;
        logging_config.set_log_level(alpacahttp::LogLevel::INFO);
        alpacahttp::util::init_logging(logging_config);
        alpacahttp::util::set_external_log_sink(
            [this](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
                if (on_line_) on_line_(message);
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    lines_.emplace_back(message);
                }
                cv_.notify_all();
            });
    }
    ~LogWaiter() { alpacahttp::util::set_external_log_sink(nullptr); }

    LogWaiter(const LogWaiter&) = delete;
    LogWaiter& operator=(const LogWaiter&) = delete;

    std::size_t count(std::string_view text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return count_locked(text);
    }

    // True once at least `n` lines containing `text` were logged.
    bool wait_for_count(std::string_view text, std::size_t n) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, std::chrono::seconds(10) * kSlowRunnerFactor,
                            [&] { return count_locked(text) >= n; });
    }

    // The port of the n-th "Server listening on port" line, 0 if it never came.
    std::uint16_t wait_listening_port(std::size_t n) {
        constexpr std::string_view kListening = "Server listening on port ";
        if (!wait_for_count(kListening, n)) {
            return 0;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        std::size_t seen = 0;
        for (const auto& line : lines_) {
            const std::size_t at = line.find(kListening);
            if (at != std::string::npos && ++seen == n) {
                return static_cast<std::uint16_t>(std::stoul(line.substr(at + kListening.size())));
            }
        }
        return 0;
    }

private:
    std::size_t count_locked(std::string_view text) const {
        return static_cast<std::size_t>(std::count_if(lines_.begin(), lines_.end(), [&](const std::string& line) {
            return line.find(text) != std::string::npos;
        }));
    }

    const std::function<void(std::string_view)> on_line_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<std::string> lines_;
};

// One request on a fresh connection; the response, or "" if none came.
std::string request_once(std::uint16_t port, const std::string& request) {
    const int fd = connect_local(port);
    if (fd < 0) {
        return "";
    }
    send_all(fd, request);
    std::string carry;
    std::string response = read_one_response(fd, carry);
    ::close(fd);
    return response;
}

alpacahttp::Config lifecycle_config(const char* name) {
    alpacahttp::Config config;
    config.set_http_port(0);
    config.set_discovery_enabled(false);
    config.set_server_name(name);
    return config;
}

constexpr const char* kShutdownRequest =
    "PUT /management/shutdown HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
constexpr const char* kRestartRequest =
    "PUT /management/restart HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
constexpr const char* kApiVersionsRequest =
    "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n";

bool is_ok(const std::string& response) { return response.rfind("HTTP/1.1 200 ", 0) == 0; }

// A clock a case moves forward by hand. A Server built with it reads time
// through SystemCalls::now, so a deadline passes without a real wait.
class ManualClock {
public:
    std::chrono::steady_clock::time_point now() const {
        return std::chrono::steady_clock::now() + std::chrono::nanoseconds(offset_ns_.load());
    }
    void advance(std::chrono::nanoseconds by) { offset_ns_ += by.count(); }

private:
    std::atomic<std::int64_t> offset_ns_{0};
};

// Records every wait the server asks SystemCalls::sleep_for for and returns
// at once, so a backoff costs a case nothing and the case can count it.
class SleepLog {
public:
    void record(std::chrono::milliseconds duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        sleeps_.push_back(duration);
    }
    std::size_t count(std::chrono::milliseconds duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<std::size_t>(std::count(sleeps_.begin(), sleeps_.end(), duration));
    }

private:
    std::mutex mutex_;
    std::vector<std::chrono::milliseconds> sleeps_;
};

// A one-shot gate: wait() blocks until open() is called, from any thread.
class Gate {
public:
    void open() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            open_ = true;
        }
        cv_.notify_all();
    }
    bool wait() {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, std::chrono::seconds(10) * kSlowRunnerFactor, [this] { return open_; });
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    bool open_ = false;
};

// Keeps a worker busy with every request that is answered 400, until release().
// kRefusedRequest is such a request.
class HeldRefusals {
public:
    void release() { gate_.open(); }
    // Waits until `count` workers are held.
    bool wait_held(int count) {
        for (int i = 0; i < 1000 * kSlowRunnerFactor && held_.load() < count; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return held_.load() == count;
    }

private:
    Gate gate_;
    std::atomic<int> held_{0};
    alpacahttp::detail::ScopedRoutedResponseHookForTest hook_{[this](alpacahttp::Response& response) {
        if (response.status_code() == 400) {
            ++held_;
            gate_.wait();
        }
    }};
};

constexpr const char* kRefusedRequest =
    "PUT /management/apiversions HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\n\r\n";

// Names every accepted connection as an IPv6 peer with an address of its own:
// 2001:db8:0:<network>::1, ::2, and so on. A test host has no such addresses.
class FakeIpv6Peers {
public:
    void use_network(std::uint8_t network) { network_ = network; }

    int accept(int fd, sockaddr* address, socklen_t* length) {
        const int client = ::accept(fd, address, length);
        if (client >= 0) {
            sockaddr_in6 peer{};
            peer.sin6_family = AF_INET6;
            peer.sin6_addr.s6_addr[0] = 0x20;
            peer.sin6_addr.s6_addr[1] = 0x01;
            peer.sin6_addr.s6_addr[2] = 0x0d;
            peer.sin6_addr.s6_addr[3] = 0xb8;
            peer.sin6_addr.s6_addr[7] = network_;
            peer.sin6_addr.s6_addr[15] = static_cast<std::uint8_t>(++accepted_);
            std::memcpy(address, &peer, sizeof(peer));
            *length = sizeof(peer);
        }
        return client;
    }

    void wait_accepted(int count) const {
        for (int i = 0; i < 1000 * kSlowRunnerFactor && accepted_ < count; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        EXPECT(accepted_ >= count);
    }

private:
    std::atomic<std::uint8_t> network_{0};
    std::atomic<int> accepted_{0};
};

// Bind fails with EADDRINUSE while `fail` is set; otherwise the real bind.
std::function<int(int, const sockaddr*, socklen_t)> bind_failing_while(const std::atomic<bool>& fail) {
    return [&fail](int fd, const sockaddr* address, socklen_t length) {
        if (fail.load()) {
            errno = EADDRINUSE;
            return -1;
        }
        return ::bind(fd, address, length);
    };
}

}  // namespace

int main() {
    std::cout << "Testing Server socket read path and keep-alive...\n";

    alpacahttp::Config config;
    config.set_http_port(0);  // ephemeral: let the OS pick, so parallel test runs never collide
    config.set_discovery_enabled(false);
    config.set_server_name("TestServer");

    alpacahttp::Server server(config);
    server.start_async();
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // is_running() can go true before the listener is actually bound (see
    // wait_for_bound_port()'s comment), so the port readiness check -- not
    // just is_running() -- decides whether the bind succeeded. Folding both
    // into one wait keeps a slow-but-eventually-successful bind on a loaded
    // runner from failing on is_running() alone.
    const std::uint16_t port = server.is_running() ? wait_for_bound_port(server, 2000) : 0;
    if (port == 0) {
        std::cerr << "Server socket test: unable to bind an ephemeral port.\n";
    }
    EXPECT(port != 0);  // a host that cannot listen fails the run, never exits 0 with nothing checked

    // Over the cap by one byte, terminator in the second write => 431.
    {
        std::string req = make_request_with_header_size(kMaxHeaderBytes + 1);
        std::string status = send_split_request(port, req, req.size() - 8);
        EXPECT(status.find(" 431") != std::string::npos);
    }

    // Exactly at the cap, same split => accepted (parsed and routed, NOT 431).
    {
        std::string req = make_request_with_header_size(kMaxHeaderBytes);
        std::string status = send_split_request(port, req, req.size() - 8);
        EXPECT(!status.empty());
        EXPECT(status.find(" 431") == std::string::npos);
    }

    // A normal small request still gets a well-formed response (sanity).
    {
        std::string req = "GET / HTTP/1.1\r\nHost: localhost\r\n\r\n";
        std::string status = send_split_request(port, req, req.size() - 4);
        EXPECT(status.rfind("HTTP/1.1 ", 0) == 0);
        EXPECT(status.find(" 431") == std::string::npos);
    }

    // --- Keep-alive ---------------------------------------------------------
    const std::string kGet11 = "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\n\r\n";

    // HTTP/1.1 is persistent by default: two requests on one connection, each
    // answered with "Connection: keep-alive", then "Connection: close" ends it.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, kGet11);
        std::string r1 = read_one_response(fd, carry);
        EXPECT(r1.rfind("HTTP/1.1 ", 0) == 0);
        EXPECT(r1.find("Connection: keep-alive\r\n") != std::string::npos);
        EXPECT(!peer_closed(fd, 200));
        send_all(fd, kGet11);
        std::string r2 = read_one_response(fd, carry);
        EXPECT(r2.rfind("HTTP/1.1 ", 0) == 0);
        EXPECT(r2.find("Connection: keep-alive\r\n") != std::string::npos);
        send_all(fd, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
        std::string r3 = read_one_response(fd, carry);
        EXPECT(r3.find("Connection: close\r\n") != std::string::npos);
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    // HTTP/1.0 closes by default...
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, "GET /management/apiversions HTTP/1.0\r\nHost: localhost\r\n\r\n");
        std::string r = read_one_response(fd, carry);
        EXPECT(r.find("Connection: close\r\n") != std::string::npos);
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    // ...unless the client asks for keep-alive.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        const std::string get10_ka =
            "GET /management/apiversions HTTP/1.0\r\nHost: localhost\r\nConnection: keep-alive\r\n\r\n";
        send_all(fd, get10_ka);
        std::string r1 = read_one_response(fd, carry);
        EXPECT(r1.find("Connection: keep-alive\r\n") != std::string::npos);
        EXPECT(!peer_closed(fd, 200));
        send_all(fd, get10_ka);
        std::string r2 = read_one_response(fd, carry);
        EXPECT(r2.find("Connection: keep-alive\r\n") != std::string::npos);
        ::close(fd);
    }

    // Pipelined: two requests in a single write are answered in order on the
    // same connection (the bytes past the first request are carried over).
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, kGet11 + kGet11);
        std::string r1 = read_one_response(fd, carry);
        std::string r2 = read_one_response(fd, carry);
        EXPECT(r1.rfind("HTTP/1.1 ", 0) == 0);
        EXPECT(r2.rfind("HTTP/1.1 ", 0) == 0);
        EXPECT(r2.find("Connection: keep-alive\r\n") != std::string::npos);
        EXPECT(!peer_closed(fd, 200));
        ::close(fd);
    }

    {
        // case: Large binary responses remain framed across vectored sends
        constexpr int kCameraNumber = 9898;
        constexpr int kImageWidth = 1024;
        constexpr int kImageHeight = 1024;
        const std::size_t pixel_count = static_cast<std::size_t>(kImageWidth) * kImageHeight;
        std::vector<std::int32_t> pixels(pixel_count);
        for (std::size_t i = 0; i < pixels.size(); ++i) {
            pixels[i] = static_cast<std::int32_t>(i);
        }
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        camera->set_image_array({std::move(pixels), kImageWidth, kImageHeight, 2});
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(camera));

        const std::string image_request = "GET /api/v1/camera/" + std::to_string(kCameraNumber) +
                                          "/imagearray HTTP/1.1\r\nHost: localhost\r\n"
                                          "Accept: application/imagebytes\r\n\r\n";
        const std::size_t payload_size = 44 + pixel_count * sizeof(std::int32_t);
        auto set_receive_timeout = [](int fd) {
            timeval timeout{};
            timeout.tv_sec = 30;
            EXPECT(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
        };

        // Read the full 4 MiB body, then issue another request on the same
        // keep-alive connection. The payload contains embedded NUL bytes.
        {
            int fd = connect_local(port);
            EXPECT(fd >= 0);
            set_receive_timeout(fd);
            std::string carry;
            send_all(fd, image_request);
            const std::string response = read_one_response(fd, carry);
            const auto headers_end = response.find("\r\n\r\n");
            EXPECT(headers_end != std::string::npos);
            EXPECT(response.find("Content-Type: application/imagebytes\r\n") != std::string::npos);
            EXPECT(response.find("Content-Length: " + std::to_string(payload_size) + "\r\n") != std::string::npos);
            EXPECT(response.size() == headers_end + 4 + payload_size);
            const std::size_t pixels_start = headers_end + 4 + 44;
            EXPECT(response[pixels_start] == '\0');
            const std::size_t second_x_pixel = pixels_start + kImageHeight * sizeof(std::int32_t);
            EXPECT(response[second_x_pixel] == '\1');
            EXPECT(response[second_x_pixel + 1] == '\0');
            EXPECT(response[second_x_pixel + 2] == '\0');
            EXPECT(response[second_x_pixel + 3] == '\0');
            EXPECT(response.find("Connection: keep-alive\r\n") != std::string::npos);

            send_all(fd, kGet11);
            const std::string next_response = read_one_response(fd, carry);
            EXPECT(next_response.rfind("HTTP/1.1 200 ", 0) == 0);
            EXPECT(next_response.find("Connection: keep-alive\r\n") != std::string::npos);
            send_all(fd,
                     "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\n"
                     "Connection: close\r\n\r\n");
            EXPECT(read_one_response(fd, carry).find("Connection: close\r\n") != std::string::npos);
            EXPECT(peer_closed(fd, 2000));
            ::close(fd);
        }

        // Closing after the headers while the server is blocked sending the
        // larger-than-send-buffer body must release a single worker, with no
        // sleep-based guess about when the send notices the peer reset.
        {
            alpacahttp::Config one_worker_config;
            one_worker_config.set_http_port(0);
            one_worker_config.set_discovery_enabled(false);
            one_worker_config.set_thread_pool_size(1);
            alpacahttp::Server one_worker_server(one_worker_config);
            one_worker_server.start_async();
            const auto one_worker_port = wait_for_bound_port(one_worker_server, 2000);
            EXPECT(one_worker_port != 0);

            int fd = connect_local(one_worker_port, 4096);
            EXPECT(fd >= 0);
            set_receive_timeout(fd);
            send_all(fd, image_request);
            const std::string headers = read_response_headers(fd);
            EXPECT(headers.find("Content-Length: " + std::to_string(payload_size) + "\r\n") != std::string::npos);
            ::close(fd);

            int next_fd = connect_local(one_worker_port);
            EXPECT(next_fd >= 0);
            set_receive_timeout(next_fd);
            std::string carry;
            send_all(next_fd, kGet11);
            EXPECT(read_one_response(next_fd, carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(next_fd);
            one_worker_server.stop();
        }

        // A peer that takes the headers and then never reads must lose its
        // connection once the send deadline passes, not hold the worker for
        // the 120 s production bound. The deadline is shortened to 200 ms and
        // the accepted socket's send buffer shrunk, so the 4 MiB body cannot
        // fit. The client reads nothing until well past the deadline, then
        // drains: a server that gave up has closed, so the drain ends at EOF
        // short of the full body; a server still waiting would have sent all
        // of it as the client read.
        {
            // case: send deadline closes a peer that never reads
            Watchdog watchdog(std::chrono::seconds(20), "send deadline on a peer that never reads");
            alpacahttp::Config deadline_config;
            deadline_config.set_http_port(0);
            deadline_config.set_discovery_enabled(false);
            deadline_config.set_thread_pool_size(1);
            alpacahttp::Server deadline_server(deadline_config);
            deadline_server.set_send_limits_for_test(std::chrono::milliseconds(200), 4096);
            deadline_server.start_async();
            const auto deadline_port = wait_for_bound_port(deadline_server, 2000);
            EXPECT(deadline_port != 0);

            int fd = connect_local(deadline_port, 4096);
            EXPECT(fd >= 0);
            set_receive_timeout(fd);
            send_all(fd, image_request);
            std::size_t drained = 0;
            EXPECT(read_response_headers(fd, &drained).find("Content-Length: ") != std::string::npos);
            std::this_thread::sleep_for(std::chrono::milliseconds(800));

            timeval drain_timeout{};
            drain_timeout.tv_sec = 2;
            EXPECT(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &drain_timeout, sizeof(drain_timeout)) == 0);
            ssize_t last = 0;
            std::vector<char> sink(65536);
            const auto drain_start = std::chrono::steady_clock::now();
            while ((last = ::recv(fd, sink.data(), sink.size(), 0)) > 0) {
                drained += static_cast<std::size_t>(last);
            }
            EXPECT(last == 0);  // EOF from the server, not our own receive timeout
            EXPECT(drained < payload_size);
            EXPECT(std::chrono::steady_clock::now() - drain_start < std::chrono::seconds(2));
            ::close(fd);

            // The only worker is free again.
            int next_fd = connect_local(deadline_port);
            EXPECT(next_fd >= 0);
            set_receive_timeout(next_fd);
            std::string carry;
            send_all(next_fd, kGet11);
            EXPECT(read_one_response(next_fd, carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(next_fd);
            deadline_server.stop();
        }

        // The send deadline is not the only bound: a peer that makes no
        // progress for the stall bound (kSocketTimeoutSeconds in production)
        // is cut off then, long before a distant deadline. Stall 200 ms,
        // deadline 10 s: the drain must end at EOF within 2 s.
        {
            // case: send stall closes a peer that never reads before the deadline
            Watchdog watchdog(std::chrono::seconds(20), "send stall on a peer that never reads");
            alpacahttp::Config stall_config;
            stall_config.set_http_port(0);
            stall_config.set_discovery_enabled(false);
            stall_config.set_thread_pool_size(1);
            alpacahttp::Server stall_server(stall_config);
            stall_server.set_send_limits_for_test(std::chrono::seconds(10), 4096, std::chrono::milliseconds(200));
            stall_server.start_async();
            const auto stall_port = wait_for_bound_port(stall_server, 2000);
            EXPECT(stall_port != 0);

            int fd = connect_local(stall_port, 4096);
            EXPECT(fd >= 0);
            set_receive_timeout(fd);
            send_all(fd, image_request);
            std::size_t drained = 0;
            EXPECT(read_response_headers(fd, &drained).find("Content-Length: ") != std::string::npos);
            std::this_thread::sleep_for(std::chrono::milliseconds(800));

            timeval drain_timeout{};
            drain_timeout.tv_sec = 2;
            EXPECT(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &drain_timeout, sizeof(drain_timeout)) == 0);
            ssize_t last = 0;
            std::vector<char> sink(65536);
            const auto drain_start = std::chrono::steady_clock::now();
            while ((last = ::recv(fd, sink.data(), sink.size(), 0)) > 0) {
                drained += static_cast<std::size_t>(last);
            }
            EXPECT(last == 0);  // EOF from the server, not our own receive timeout
            EXPECT(drained < payload_size);
            EXPECT(std::chrono::steady_clock::now() - drain_start < std::chrono::seconds(2));
            ::close(fd);
            stall_server.stop();
        }

        // A slow reader that keeps making progress (4 KiB every 50 ms, inside
        // the 500 ms stall bound) is cut off at the 1 s deadline, well short
        // of the 4 MiB body (about 50 s at that rate).
        {
            // case: send deadline cuts off a slow reader that keeps making progress
            Watchdog watchdog(std::chrono::seconds(20), "send deadline on a slow reader");
            alpacahttp::Config slow_config;
            slow_config.set_http_port(0);
            slow_config.set_discovery_enabled(false);
            slow_config.set_thread_pool_size(1);
            alpacahttp::Server slow_server(slow_config);
            slow_server.set_send_limits_for_test(std::chrono::seconds(1), 4096, std::chrono::milliseconds(500));
            slow_server.start_async();
            const auto slow_port = wait_for_bound_port(slow_server, 2000);
            EXPECT(slow_port != 0);

            int fd = connect_local(slow_port, 4096);
            EXPECT(fd >= 0);
            set_receive_timeout(fd);
            send_all(fd, image_request);
            std::size_t drained = 0;
            EXPECT(read_response_headers(fd, &drained).find("Content-Length: ") != std::string::npos);

            ssize_t last = 1;
            std::vector<char> chunk(4096);
            const auto read_start = std::chrono::steady_clock::now();
            while (last > 0 && std::chrono::steady_clock::now() - read_start < std::chrono::seconds(4)) {
                last = ::recv(fd, chunk.data(), chunk.size(), 0);
                if (last > 0) {
                    drained += static_cast<std::size_t>(last);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            EXPECT(last == 0);  // EOF from the server before our own 4 s cap
            EXPECT(drained < payload_size);
            EXPECT(std::chrono::steady_clock::now() - read_start < std::chrono::seconds(3));
            ::close(fd);
            slow_server.stop();
        }

        // The deadline is the greater of base 500 ms and the body at
        // 1 MiB/s (about 4 s for 4 MiB). A reader taking 64 KiB every 20 ms
        // has margin for short socket reads and gets the whole body past the
        // base; one taking 4 KiB every 50 ms is cut off at the deadline.
        for (const bool fast_reader : {true, false}) {
            // case: send deadline scales with body size for a reader above the minimum rate
            Watchdog watchdog(std::chrono::seconds(30), "send deadline scaled by body size");
            alpacahttp::Config scaled_config;
            scaled_config.set_http_port(0);
            scaled_config.set_discovery_enabled(false);
            scaled_config.set_thread_pool_size(1);
            alpacahttp::Server scaled_server(scaled_config);
            scaled_server.set_send_limits_for_test(std::chrono::milliseconds(500), 4096, std::chrono::seconds(5),
                                                   1024 * 1024);
            scaled_server.start_async();
            const auto scaled_port = wait_for_bound_port(scaled_server, 2000);
            EXPECT(scaled_port != 0);

            int fd = connect_local(scaled_port, fast_reader ? 0 : 4096);
            EXPECT(fd >= 0);
            set_receive_timeout(fd);
            send_all(fd, image_request);
            std::size_t drained = 0;
            const std::string headers = read_response_headers(fd, &drained);
            EXPECT(headers.find("Content-Length: " + std::to_string(payload_size) + "\r\n") != std::string::npos);

            ssize_t last = 1;
            std::vector<char> chunk(fast_reader ? 65536 : 4096);
            const auto read_start = std::chrono::steady_clock::now();
            while (last > 0 && drained < payload_size &&
                   std::chrono::steady_clock::now() - read_start < std::chrono::seconds(10)) {
                last = ::recv(fd, chunk.data(), chunk.size(), 0);
                if (last > 0) {
                    drained += static_cast<std::size_t>(last);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(fast_reader ? 20 : 50));
            }
            if (fast_reader) {
                EXPECT(std::chrono::steady_clock::now() - read_start > std::chrono::milliseconds(500));
                EXPECT(drained == payload_size);
            } else {
                EXPECT(last == 0);  // EOF from the server at the extended deadline
                EXPECT(drained < payload_size);
            }
            ::close(fd);
            scaled_server.stop();
        }

        // The deadline scales with the response size (util::send_budget): a
        // slow reader that keeps making progress gets the whole body even when
        // that takes far longer than the base deadline.
        // Base 200 ms, floor 256 KiB/s: the 4 MiB
        // body has a 16 s budget, and the client paces its reads to 4 MB/s,
        // so the body takes about a second. A fixed 200 ms deadline would
        // close mid-body.
        {
            // case: send deadline scales with the body so a slow reader gets all of it
            Watchdog watchdog(std::chrono::seconds(30), "send deadline scales with the body size");
            alpacahttp::Config scaled_config;
            scaled_config.set_http_port(0);
            scaled_config.set_discovery_enabled(false);
            scaled_config.set_thread_pool_size(1);
            alpacahttp::Server scaled_server(scaled_config);
            scaled_server.set_send_limits_for_test(std::chrono::milliseconds(200), 65536, std::chrono::seconds(5),
                                                   std::size_t{256} * 1024);
            scaled_server.start_async();
            const auto scaled_port = wait_for_bound_port(scaled_server, 2000);
            EXPECT(scaled_port != 0);

            int fd = connect_local(scaled_port, 65536);
            EXPECT(fd >= 0);
            set_receive_timeout(fd);
            send_all(fd, image_request);

            std::size_t drained = 0;
            const auto read_start = std::chrono::steady_clock::now();
            const std::string headers = read_response_headers(fd, &drained);
            EXPECT(headers.find("Content-Length: " + std::to_string(payload_size) + "\r\n") != std::string::npos);
            std::vector<char> chunk(65536);
            ssize_t last = 1;
            while (drained < payload_size && last > 0 &&
                   std::chrono::steady_clock::now() - read_start < std::chrono::seconds(20)) {
                last = ::recv(fd, chunk.data(), chunk.size(), 0);
                if (last > 0) {
                    drained += static_cast<std::size_t>(last);
                }
                // Pace to 4 MB/s (4000 bytes per millisecond) so the read
                // outlasts the 200 ms base deadline by a wide margin.
                while (static_cast<std::size_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                                    std::chrono::steady_clock::now() - read_start)
                                                    .count()) *
                           4000 <
                       drained) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
            EXPECT(std::chrono::steady_clock::now() - read_start > std::chrono::milliseconds(200));
            EXPECT(drained == payload_size);
            ::close(fd);
            scaled_server.stop();

            // util::send_budget itself: the base for a small body, the size at
            // the floor rate for a large one, and no scaling at a rate of 0.
            using std::chrono::milliseconds;
            EXPECT(alpacahttp::util::send_budget(1024, milliseconds(120000), 65536) == milliseconds(120000));
            // A 61 MP frame as UInt16 ImageBytes: about 122 MB, far past 120 s at 64 KiB/s.
            EXPECT(alpacahttp::util::send_budget(std::size_t{122} * 1000 * 1000, milliseconds(120000), 65536) ==
                   milliseconds((std::uint64_t{122} * 1000 * 1000 * 1000 + 65535) / 65536));
            EXPECT(alpacahttp::util::send_budget(std::size_t{122} * 1000 * 1000, milliseconds(120000), 65536) >
                   milliseconds(1800000));
            EXPECT(alpacahttp::util::send_budget(std::size_t{122} * 1000 * 1000, milliseconds(120000), 0) ==
                   milliseconds(120000));
        }

        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    {
        // case: parallel imagearray GETs that share one frame each get the whole frame on the wire (#1716)
        constexpr int kCameraNumber = 9899;
        constexpr int kWidth = 512;
        constexpr int kHeight = 512;
        constexpr int kClients = 3;
        std::vector<std::int32_t> pixels(static_cast<std::size_t>(kWidth) * kHeight);
        for (std::size_t i = 0; i < pixels.size(); ++i) {
            pixels[i] = static_cast<std::int32_t>(i * 7);
        }
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kCameraNumber);
        camera->set_image_array({std::move(pixels), kWidth, kHeight, 2});
        // The first GET's build sits in the getter this long; the others start once it is there, so they join it.
        camera->image_array_delay = std::chrono::milliseconds(2000);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(camera));
        const std::size_t payload_size = 44 + static_cast<std::size_t>(kWidth) * kHeight * sizeof(std::int32_t);

        std::vector<std::string> bodies(kClients);
        std::vector<std::thread> clients;
        for (int i = 0; i < kClients; ++i) {
            if (i == 1) {
                while (camera->image_getter_calls.load() == 0) std::this_thread::yield();
            }
            clients.emplace_back([&, i] {
                int fd = connect_local(port);
                EXPECT(fd >= 0);
                timeval timeout{};
                timeout.tv_sec = 10;
                EXPECT(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
                std::string carry;
                send_all(fd, "GET /api/v1/camera/" + std::to_string(kCameraNumber) +
                                 "/imagearray?ClientTransactionID=" + std::to_string(40 + i) +
                                 " HTTP/1.1\r\nHost: localhost\r\nAccept: application/imagebytes\r\n\r\n");
                const std::string response = read_one_response(fd, carry);
                const auto headers_end = response.find("\r\n\r\n");
                EXPECT(headers_end != std::string::npos);
                EXPECT(response.find("Content-Length: " + std::to_string(payload_size) + "\r\n") != std::string::npos);
                bodies[static_cast<std::size_t>(i)] = response.substr(headers_end + 4);
                ::close(fd);
            });
        }
        for (auto& client : clients) {
            client.join();
        }
        EXPECT(camera->image_getter_calls == 1);
        for (int i = 0; i < kClients; ++i) {
            const auto& body = bodies[static_cast<std::size_t>(i)];
            EXPECT(body.size() == payload_size);
            EXPECT(body.size() > 8 && static_cast<unsigned char>(body[8]) == 40 + i);  // its own ClientTransactionID
            EXPECT(body.compare(44, std::string::npos, bodies[0], 44, std::string::npos) == 0);
        }
        registry.unregister_device(alpacacore::DeviceType::Camera, kCameraNumber);
    }

    // Per-address connection cap: with max_connections_per_ip = 2, a third
    // connection from 127.0.0.1 is closed with no response while 127.0.0.2
    // is still served, and a slot frees when one of the two closes.
    {
        // case: per-address connection cap refuses the third and frees on close
        Watchdog watchdog(std::chrono::seconds(30), "per-address connection cap");
        alpacahttp::Config cap_config;
        cap_config.set_http_port(0);
        cap_config.set_discovery_enabled(false);
        cap_config.set_max_connections_per_ip(2);
        alpacahttp::Server cap_server(cap_config);
        cap_server.start_async();
        const auto cap_port = wait_for_bound_port(cap_server, 2000);
        EXPECT(cap_port != 0);

        const auto get_status = [&kGet11](int fd) {
            send_all(fd, kGet11);
            std::string carry;
            return read_one_response(fd, carry).substr(0, 12);
        };

        // Both held open and proven served, so the server has counted them.
        int first = connect_from("127.0.0.1", cap_port);
        int second = connect_from("127.0.0.1", cap_port);
        EXPECT(first >= 0 && second >= 0);
        EXPECT(get_status(first) == "HTTP/1.1 200");
        EXPECT(get_status(second) == "HTTP/1.1 200");

        int third = connect_from("127.0.0.1", cap_port);
        EXPECT(third >= 0);
        EXPECT(peer_closed(third, 2000));
        ::close(third);

        int other = connect_from("127.0.0.2", cap_port);
        EXPECT(other >= 0);
        EXPECT(get_status(other) == "HTTP/1.1 200");
        ::close(other);

        // Closing one frees its slot (the count falls in the close path).
        ::close(first);
        bool served_again = false;
        const auto retry_until = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!served_again && std::chrono::steady_clock::now() < retry_until) {
            int again = connect_from("127.0.0.1", cap_port);
            EXPECT(again >= 0);
            send_all(again, kGet11);
            std::string carry;
            served_again = read_one_response(again, carry).rfind("HTTP/1.1 200 ", 0) == 0;
            ::close(again);
            if (!served_again) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        }
        EXPECT(served_again);
        ::close(second);
        cap_server.stop();
    }

    // A client that trickles its request headers one byte at a time cannot hold
    // a worker past the header deadline (issue #1694), on a fresh connection or
    // on a keep-alive one's second request. Before the deadline each byte reset
    // the 30 s per-recv timeout, so the only worker stayed in recv until the
    // 120 s request deadline. The deadline is shortened to 500 ms; the trickle
    // (one byte every 50 ms) would take 20 s to finish the headers.
    {
        // case: header deadline answers 408 to a trickling client and frees the worker
        Watchdog watchdog(std::chrono::seconds(40), "header deadline on a trickling client");
        alpacahttp::Config trickle_config;
        trickle_config.set_http_port(0);
        trickle_config.set_discovery_enabled(false);
        trickle_config.set_thread_pool_size(1);
        alpacahttp::Server trickle_server(trickle_config);
        trickle_server.set_header_deadline_for_test(std::chrono::milliseconds(500));
        trickle_server.start_async();
        const auto trickle_port = wait_for_bound_port(trickle_server, 2000);
        EXPECT(trickle_port != 0);

        const std::string slow_head =
            "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\nX-Slow: " + std::string(400, 'a');
        timeval five_seconds{};
        five_seconds.tv_sec = 5;
        for (const bool after_a_request : {false, true}) {
            int fd = connect_local(trickle_port);
            EXPECT(fd >= 0);
            EXPECT(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            std::string carry;
            if (after_a_request) {
                send_all(fd, kGet11);
                EXPECT(read_one_response(fd, carry).find("Connection: keep-alive\r\n") != std::string::npos);
            }
            std::atomic<bool> stop_trickle{false};
            const auto started = std::chrono::steady_clock::now();
            std::thread trickler([&] {
                for (char c : slow_head) {
                    if (stop_trickle.load() || ::send(fd, &c, 1, MSG_NOSIGNAL) != 1) {
                        return;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            });
            const std::string answer = read_one_response(fd, carry);
            const auto waited = std::chrono::steady_clock::now() - started;
            stop_trickle = true;
            trickler.join();
            EXPECT(answer.rfind("HTTP/1.1 408 ", 0) == 0);
            EXPECT(answer.substr(answer.find("\r\n\r\n") + 4) == "Request headers took too long to arrive");
            EXPECT(waited >= std::chrono::milliseconds(400));
            EXPECT(waited < std::chrono::seconds(3));
            // Closed: EOF, or a reset when a trickled byte landed after the close.
            char byte = 0;
            const ssize_t after = ::recv(fd, &byte, 1, 0);
            EXPECT(after == 0 || (after < 0 && errno == ECONNRESET));
            ::close(fd);

            // The only worker is free again.
            int next_fd = connect_local(trickle_port);
            EXPECT(next_fd >= 0);
            EXPECT(setsockopt(next_fd, SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            std::string next_carry;
            send_all(next_fd, kGet11);
            EXPECT(read_one_response(next_fd, next_carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(next_fd);
        }
        trickle_server.stop();
    }

    // A client that trickles its request body, or sends none, cannot hold a
    // worker past the body deadline either. Before it, only a recv that timed
    // out after 30 s of silence or a check made after a recv returned ended the
    // body phase. The deadline is shortened to 500 ms; the trickle (one byte
    // every 50 ms) would take 20 s to finish the body.
    {
        // case: body deadline answers 408 to a trickling or silent client and frees the worker
        Watchdog watchdog(std::chrono::seconds(60), "body deadline on a trickling client");
        alpacahttp::Config body_config;
        body_config.set_http_port(0);
        body_config.set_discovery_enabled(false);
        body_config.set_thread_pool_size(1);
        alpacahttp::Server body_server(body_config);
        body_server.set_body_deadline_for_test(std::chrono::milliseconds(500));
        body_server.start_async();
        const auto body_port = wait_for_bound_port(body_server, 2000);
        EXPECT(body_port != 0);

        timeval five_seconds{};
        five_seconds.tv_sec = 5;
        for (const bool silent : {false, true}) {
            int fd = connect_local(body_port);
            EXPECT(fd >= 0);
            EXPECT(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            send_all(fd, "PUT /management/apiversions HTTP/1.1\r\nHost: localhost\r\nContent-Length: 400\r\n\r\n");
            std::atomic<bool> stop_trickle{silent};
            const auto started = std::chrono::steady_clock::now();
            std::thread trickler([&] {
                for (int i = 0; i < 400 && !stop_trickle.load(); ++i) {
                    if (::send(fd, "a", 1, MSG_NOSIGNAL) != 1) {
                        return;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            });
            std::string carry;
            const std::string answer = read_one_response(fd, carry);
            const auto waited = std::chrono::steady_clock::now() - started;
            stop_trickle = true;
            trickler.join();
            EXPECT(answer.rfind("HTTP/1.1 408 ", 0) == 0);
            EXPECT(answer.find("\r\n\r\nRequest body took too long to arrive") != std::string::npos);
            EXPECT(waited >= std::chrono::milliseconds(400));
            EXPECT(waited < std::chrono::seconds(3));
            ::close(fd);

            // The only worker is free again.
            int next_fd = connect_local(body_port);
            EXPECT(next_fd >= 0);
            EXPECT(setsockopt(next_fd, SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            std::string next_carry;
            send_all(next_fd, kGet11);
            EXPECT(read_one_response(next_fd, next_carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(next_fd);
        }
        body_server.stop();
    }

    // One address may hold half the workers (two of these four). Its other
    // connections wait in the queue, so another address is still answered, and
    // each waiting one gets its answer when a worker of its address is free.
    {
        // case: one address cannot hold every worker and its waiting requests are still answered
        Watchdog watchdog(std::chrono::seconds(40), "worker share per address");
        LogWaiter logs;
        HeldRefusals held;
        alpacahttp::Config share_config = lifecycle_config("TestServerWorkerShare");
        share_config.set_thread_pool_size(4);
        alpacahttp::Server share_server(share_config);
        share_server.start_async();
        const std::uint16_t share_port = logs.wait_listening_port(1);
        EXPECT(share_port != 0);

        timeval five_seconds{};
        five_seconds.tv_sec = 5;
        std::vector<int> slow;
        for (int i = 0; i < 6; ++i) {
            slow.push_back(connect_from("127.0.0.2", share_port));
            EXPECT(slow.back() >= 0);
            EXPECT(setsockopt(slow.back(), SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            send_all(slow.back(), kRefusedRequest);
        }
        // One answered request per slow connection proves the reactor has
        // handed over what it had: it takes connections in accept order.
        for (std::size_t i = 0; i < slow.size(); ++i) {
            const int other = connect_from("127.0.0.1", share_port);
            EXPECT(setsockopt(other, SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            send_all(other, kApiVersionsRequest);
            std::string carry;
            EXPECT(is_ok(read_one_response(other, carry)));
            ::close(other);
        }
        EXPECT(held.wait_held(2));
        held.release();
        for (const int fd : slow) {
            std::string carry;
            EXPECT(read_one_response(fd, carry).rfind("HTTP/1.1 400 ", 0) == 0);
            ::close(fd);
        }
        share_server.stop();
    }

    {
        // case: stop answers the requests that wait for a worker of their address
        Watchdog watchdog(std::chrono::seconds(40), "stop with requests held back by the worker share");
        LogWaiter logs;
        HeldRefusals held;
        alpacahttp::Config share_config = lifecycle_config("TestServerWorkerShareStop");
        share_config.set_thread_pool_size(4);
        alpacahttp::Server share_server(share_config);
        share_server.start_async();
        const std::uint16_t share_port = logs.wait_listening_port(1);
        EXPECT(share_port != 0);

        timeval five_seconds{};
        five_seconds.tv_sec = 5;
        const auto send_from_slow_address = [&](const char* request) {
            const int fd = connect_from("127.0.0.2", share_port);
            EXPECT(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            send_all(fd, request);
            return fd;
        };
        const std::vector<int> slow = {send_from_slow_address(kRefusedRequest),
                                       send_from_slow_address(kRefusedRequest)};
        EXPECT(held.wait_held(2));
        std::vector<int> waiting;
        for (int i = 0; i < 4; ++i) {
            waiting.push_back(send_from_slow_address(kApiVersionsRequest));
            // Answered by another address: the reactor has queued the one above.
            EXPECT(is_ok(request_once(share_port, kApiVersionsRequest)));
        }
        // No worker of 127.0.0.2 is free, so nothing has come back.
        pollfd unanswered{waiting.front(), POLLIN, 0};
        EXPECT(::poll(&unanswered, 1, 0) == 0);
        std::thread stopper([&share_server] { share_server.stop(); });
        for (const int fd : waiting) {
            std::string carry;
            EXPECT(is_ok(read_one_response(fd, carry)));
            ::close(fd);
        }
        held.release();
        for (const int fd : slow) {
            std::string carry;
            EXPECT(read_one_response(fd, carry).rfind("HTTP/1.1 400 ", 0) == 0);
            ::close(fd);
        }
        stopper.join();
    }

    // A connection is force-closed after kMaxRequestsPerConnection requests,
    // even though every one of them individually asked to keep the
    // connection alive -- the worker-pinning mitigation added in response to
    // the PR #2 review must actually fire, not just exist as an unused cap.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        for (std::uint64_t i = 1; i < kMaxRequestsPerConnection; ++i) {
            send_all(fd, kGet11);
            std::string r = read_one_response(fd, carry);
            EXPECT(r.find("Connection: keep-alive\r\n") != std::string::npos);
        }
        EXPECT(!peer_closed(fd, 200));
        send_all(fd, kGet11);
        std::string last = read_one_response(fd, carry);
        EXPECT(last.find("Connection: close\r\n") != std::string::npos);
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    // A malformed request on a persistent connection gets 400 and a close.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, kGet11);
        std::string r1 = read_one_response(fd, carry);
        EXPECT(r1.find("Connection: keep-alive\r\n") != std::string::npos);
        send_all(fd, "GARBAGE\r\n\r\n");
        std::string r2 = read_one_response(fd, carry);
        EXPECT(r2.find(" 400 ") != std::string::npos);
        EXPECT(r2.find("Connection: close\r\n") != std::string::npos);
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    // A slow-but-legitimate request body on a keep-alive connection's SECOND
    // request must not be held to the short idle-wait bound. Before the fix,
    // SO_RCVTIMEO was set to kKeepAliveIdleSeconds (15s) for the whole of
    // request 2+ and never restored once the peer started sending, so a body
    // arriving in two writes >15s apart -- fine on request 1, which gets the
    // full 30s kSocketTimeoutSeconds per recv -- would time out and drop the
    // connection purely because it happened to be request 2. The timeout is
    // now restored the moment the peer's first byte of the new request
    // arrives, so only the true gap BETWEEN requests is 15s-limited.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, kGet11);
        std::string r1 = read_one_response(fd, carry);
        EXPECT(r1.find("Connection: keep-alive\r\n") != std::string::npos);

        const std::string body = "{}";
        std::string headers =
            "POST /nonexistent HTTP/1.1\r\nHost: localhost\r\nContent-Length: " + std::to_string(body.size()) +
            "\r\n\r\n";
        send_all(fd, headers + body.substr(0, 1));
        // Longer than the 15s idle bound, shorter than the 30s per-request one.
        std::this_thread::sleep_for(std::chrono::seconds(16));
        send_all(fd, body.substr(1));
        std::string r2 = read_one_response(fd, carry);
        EXPECT(!r2.empty());
        ::close(fd);
    }

    // Pre-carried headers must not leave the body under the idle timeout. A
    // pipelining client can deliver request B's headers in the same write as
    // request A; the collector then finds B's terminator in the carried bytes
    // and does no recv in its header loop -- and the idle-timeout restore
    // used to run only on a recv, so it was skipped and B's first body recv
    // ran under the 15s idle bound instead of the 30s per-request one. Same
    // bug as the slow-body case above, reached through carry-over instead.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        const std::string body = "{}";
        std::string b_headers =
            "POST /nonexistent HTTP/1.1\r\nHost: localhost\r\nContent-Length: " + std::to_string(body.size()) +
            "\r\n\r\n";
        // A complete, plus B's headers only, in ONE write.
        send_all(fd, kGet11 + b_headers);
        std::string ra = read_one_response(fd, carry);
        EXPECT(ra.find("Connection: keep-alive\r\n") != std::string::npos);
        // Longer than the 15s idle bound, shorter than the 30s per-request one.
        std::this_thread::sleep_for(std::chrono::seconds(16));
        send_all(fd, body);
        std::string rb = read_one_response(fd, carry);
        EXPECT(!rb.empty());
        ::close(fd);
    }

    // A chunked request body must not be treated as a zero-length one. This
    // server frames bodies from Content-Length only, so before the 501 the
    // chunk framing stayed on the wire and -- now that the connection
    // survives a request -- was parsed as the NEXT request: the client got
    // its response followed by a spurious 400, and behind an intermediary
    // that does understand chunked this is a smuggling-shaped desync.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd,
                 "PUT /api/v1/telescope/0/connected HTTP/1.1\r\nHost: localhost\r\n"
                 "Transfer-Encoding: chunked\r\n\r\n5\r\nhello\r\n0\r\n\r\n");
        std::string r = read_one_response(fd, carry);
        EXPECT(r.rfind("HTTP/1.1 501 ", 0) == 0);
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    // Whitespace before the colon (#1692, RFC 7230 section 3.2.4). The server
    // used to miss "Content-Length : 31" and read no body while the parser
    // honoured it, so a body arriving in a later packet was left on the wire
    // and read as the next request; "Transfer-Encoding : chunked" slipped past
    // the 501 the same way. Both must now be a 400 and a close, as must a
    // bare LF or a header line that starts with whitespace (obs-fold), which
    // hide the header from the server's scan in the same way. The pause puts
    // the body in a later recv than the headers, as a real client can.
    {
        // case: whitespace before a header colon gets 400 and close
        const std::string body = "Connected=true&ClientID=1&x=123";
        EXPECT(body.size() == 31);
        const std::string cases[] = {
            "PUT /api/v1/telescope/0/connected HTTP/1.1\r\nHost: localhost\r\n"
            "Content-Type: application/x-www-form-urlencoded\r\nContent-Length : 31\r\n\r\n",
            "PUT /api/v1/telescope/0/connected HTTP/1.1\r\nHost: localhost\r\n"
            "Transfer-Encoding : chunked\r\n\r\n",
            // A bare LF hides the header from the server's CRLF split.
            "PUT /api/v1/telescope/0/connected HTTP/1.1\r\nHost: localhost\n"
            "Transfer-Encoding: chunked\r\n\r\n",
            // The same bare LF at the end of the request line.
            "PUT /api/v1/telescope/0/connected HTTP/1.1\n"
            "Transfer-Encoding: chunked\r\nHost: localhost\r\n\r\n",
            // A leading space: the parser trims it, the server's scan misses it.
            "PUT /api/v1/telescope/0/connected HTTP/1.1\r\nHost: localhost\r\n"
            " Transfer-Encoding: chunked\r\n\r\n",
        };
        const std::string chunked = "5\r\nhello\r\n0\r\n\r\n";
        const std::string trailers[] = {body, chunked, chunked, chunked, chunked};
        // The exact reason pins each case to the RequestCollector check that
        // refuses it: Request::parse refusing the same line, or the trailer
        // read as a second request, also ends in a 400 and a close.
        const std::string reasons[] = {"Invalid header name", "Invalid header name", "Invalid header name",
                                       "Invalid request line", "Invalid header name"};
        for (int i = 0; i < 5; ++i) {
            int fd = connect_local(port);
            EXPECT(fd >= 0);
            std::string carry;
            send_all(fd, cases[i]);
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            send_all(fd, trailers[i]);
            std::string r = read_one_response(fd, carry);
            EXPECT(r.rfind("HTTP/1.1 400 ", 0) == 0);
            EXPECT(r.substr(r.find("\r\n\r\n") + 4) == reasons[i]);
            EXPECT(peer_closed(fd, 2000));
            ::close(fd);
        }
    }

    // A Content-Length over the 64 KiB body cap (issue #741) is refused with
    // 413 from the headers alone: the client sends no body, so a server that
    // waited for one would never answer inside the receive timeout.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        timeval tv{};
        tv.tv_sec = 3;
        ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        std::string carry;
        send_all(fd,
                 "PUT /management/v1/configuredevice HTTP/1.1\r\nHost: localhost\r\n"
                 "Content-Length: 65537\r\n\r\n");
        std::string r = read_one_response(fd, carry);
        EXPECT(r.rfind("HTTP/1.1 413 ", 0) == 0);
        ::close(fd);
    }

    // HEAD is not in parse_method, so it routes as UNKNOWN and is answered
    // with a normal BODIED error. Sending a body to a HEAD client is already
    // wrong (RFC 7231 4.3.2), but on a persistent connection it desyncs: the
    // client discards headers, expects no body, and reads ours as the head of
    // its next response. Browsers, uptime monitors and reverse-proxy health
    // checks all send HEAD at the web UI, so the connection must close.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, "HEAD /management/apiversions HTTP/1.1\r\nHost: localhost\r\n\r\n");
        std::string r = read_one_response(fd, carry);
        EXPECT(!r.empty());
        EXPECT(r.find("Connection: close\r\n") != std::string::npos);
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    // A stray empty line before the request line must be skipped, not 400'd
    // (RFC 7230 3.5). Several client stacks leave one on the wire after a
    // body; before keep-alive those bytes died with the connection, now they
    // would drop a session the client believes is still good.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, kGet11);
        EXPECT(!read_one_response(fd, carry).empty());
        send_all(fd, "\r\n" + kGet11);
        std::string r = read_one_response(fd, carry);
        EXPECT(r.rfind("HTTP/1.1 200 ", 0) == 0);
        // Same thing pipelined: the CRLF arrives in the bytes carried over
        // from the previous request, so the collector must strip it before
        // its first terminator search, not only after a recv.
        send_all(fd, kGet11 + "\r\n" + kGet11);
        std::string r3 = read_one_response(fd, carry);
        std::string r4 = read_one_response(fd, carry);
        EXPECT(r3.rfind("HTTP/1.1 200 ", 0) == 0);
        EXPECT(r4.rfind("HTTP/1.1 200 ", 0) == 0);
        ::close(fd);
    }

    // Idle keep-alive connections cost no worker: they are parked on the
    // reactor's poll set, so thread_pool_size bounds concurrent REQUESTS
    // (what config.h documents) and not connections. Before the reactor a
    // parked connection held a worker in recv, and a stopgap reserve had to
    // force Connection: close as the pool filled. Own server on its own
    // port: the shared one above has the default pool of 32.
    {
        alpacahttp::Config small_config;
        small_config.set_http_port(0);
        small_config.set_discovery_enabled(false);
        small_config.set_server_name("TestServerSmallPool");
        small_config.set_thread_pool_size(2);
        alpacahttp::Server small_server(small_config);
        small_server.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        if (const std::uint16_t small_port = small_server.is_running() ? wait_for_bound_port(small_server, 2000) : 0;
            small_port != 0) {
            // Twice as many idle keep-alive connections as workers, every
            // one of them kept alive (no reserve forcing a close).
            constexpr int kParked = 4;
            int parked[kParked];
            std::string parked_carry[kParked];
            for (int i = 0; i < kParked; ++i) {
                parked[i] = connect_local(small_port);
                EXPECT(parked[i] >= 0);
                send_all(parked[i], kGet11);
                std::string r = read_one_response(parked[i], parked_carry[i]);
                EXPECT(r.find("Connection: keep-alive\r\n") != std::string::npos);
            }

            // Clients that connect and never send cost no worker either:
            // before the reactor, three of these would have held both
            // workers in recv for the 30 s slowloris bound.
            int silent[3];
            for (int& fd : silent) {
                fd = connect_local(small_port);
                EXPECT(fd >= 0);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));

            // A fresh client must still be served promptly. The recv timeout
            // makes a regression fail in seconds instead of hanging until
            // ctest's timeout.
            int late = connect_local(small_port);
            EXPECT(late >= 0);
            struct timeval tv {};
            tv.tv_sec = 5;
            ::setsockopt(late, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            std::string carry;
            send_all(late, kGet11);
            std::string r = read_one_response(late, carry);
            EXPECT(r.rfind("HTTP/1.1 200 ", 0) == 0);

            // And every parked connection is still live: its next request
            // is picked up off the poll set and served.
            for (int i = 0; i < kParked; ++i) {
                ::setsockopt(parked[i], SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                send_all(parked[i], kGet11);
                std::string again = read_one_response(parked[i], parked_carry[i]);
                EXPECT(again.find("Connection: keep-alive\r\n") != std::string::npos);
            }

            ::close(late);
            for (int fd : silent) {
                ::close(fd);
            }
            for (int fd : parked) {
                ::close(fd);
            }
            small_server.stop();
        } else {
            std::cerr << "reactor pool case: could not bind an ephemeral port\n";
            EXPECT(false);  // a host that cannot listen fails the run, never skips it
        }
    }

    // The connection lifetime cap, injectable through Config so it can be
    // exercised without waiting five minutes. The cap is enforced only on a
    // RESPONSE (Connection: close on the first one past it), never by the
    // reactor closing an idle socket at the cap: that would race a polling
    // client's next request, which would meet EOF instead of an answer. So
    // an active connection sees the close header, and an idle one is still
    // open past the cap and gets the header on its next request.
    {
        alpacahttp::Config cap_config;
        cap_config.set_http_port(0);
        cap_config.set_discovery_enabled(false);
        cap_config.set_server_name("TestServerLifetime");
        cap_config.set_keep_alive_lifetime_seconds(2);
        alpacahttp::Server cap_server(cap_config);
        cap_server.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        if (const std::uint16_t cap_port = cap_server.is_running() ? wait_for_bound_port(cap_server, 2000) : 0;
            cap_port != 0) {
            // Idle connection: one request, then silence.
            int idle_fd = connect_local(cap_port);
            EXPECT(idle_fd >= 0);
            std::string idle_carry;
            send_all(idle_fd, kGet11);
            EXPECT(read_one_response(idle_fd, idle_carry).find("Connection: keep-alive\r\n") != std::string::npos);

            // Active connection: a request every 250 ms until the cap fires.
            int active_fd = connect_local(cap_port);
            EXPECT(active_fd >= 0);
            std::string active_carry;
            bool got_close = false;
            int served = 0;
            const auto t0 = std::chrono::steady_clock::now();
            for (int i = 0; i < 20 && !got_close; ++i) {
                send_all(active_fd, kGet11);
                std::string r = read_one_response(active_fd, active_carry);
                EXPECT(!r.empty());
                ++served;
                got_close = r.find("Connection: close\r\n") != std::string::npos;
                if (!got_close) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(250));
                }
            }
            const auto elapsed_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
            EXPECT(got_close);
            EXPECT(served >= 4);         // kept alive through most of the 2 s
            EXPECT(elapsed_ms >= 1900);  // not closed early
            EXPECT(elapsed_ms < 4000);   // not the 15 s idle gap or the 300 s default
            EXPECT(peer_closed(active_fd, 2000));

            // The idle one is past the cap too but still open (only the idle
            // gap closes a parked socket); its next request gets the close.
            EXPECT(!peer_closed(idle_fd, 200));
            send_all(idle_fd, kGet11);
            std::string idle_r = read_one_response(idle_fd, idle_carry);
            EXPECT(idle_r.rfind("HTTP/1.1 200 ", 0) == 0);
            EXPECT(idle_r.find("Connection: close\r\n") != std::string::npos);
            EXPECT(peer_closed(idle_fd, 2000));

            ::close(active_fd);
            ::close(idle_fd);
            cap_server.stop();
        } else {
            std::cerr << "lifetime-cap case: could not bind an ephemeral port\n";
            EXPECT(false);  // a host that cannot listen fails the run, never skips it
        }
    }

    // The connection bound (Config::max_connections). Idle connections cost
    // no worker, so without a bound the only limit on parked clients would
    // be the process's descriptor limit. At the bound the accept loop
    // pauses: a new client's handshake completes in the listen backlog and
    // its request waits, unanswered, until a connection is released.
    {
        alpacahttp::Config bound_config;
        bound_config.set_http_port(0);
        bound_config.set_discovery_enabled(false);
        bound_config.set_server_name("TestServerBound");
        bound_config.set_max_connections(2);
        alpacahttp::Server bound_server(bound_config);
        bound_server.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        if (const std::uint16_t bound_port = bound_server.is_running() ? wait_for_bound_port(bound_server, 2000) : 0;
            bound_port != 0) {
            int held[2];
            for (int& fd : held) {
                fd = connect_local(bound_port);
                EXPECT(fd >= 0);
                std::string carry;
                send_all(fd, kGet11);
                EXPECT(read_one_response(fd, carry).find("Connection: keep-alive\r\n") != std::string::npos);
            }

            // Third client: connects (kernel backlog) but is not accepted.
            int third = connect_local(bound_port);
            EXPECT(third >= 0);
            struct timeval tv {};
            tv.tv_usec = 700 * 1000;
            ::setsockopt(third, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            std::string carry;
            send_all(third, kGet11);
            EXPECT(read_one_response(third, carry).empty());  // nothing within 700 ms

            // Release one held connection; the third is accepted and served.
            ::close(held[0]);
            tv.tv_sec = 5;
            tv.tv_usec = 0;
            ::setsockopt(third, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            std::string r = read_one_response(third, carry);
            EXPECT(r.rfind("HTTP/1.1 200 ", 0) == 0);

            ::close(third);
            ::close(held[1]);
            bound_server.stop();
        } else {
            std::cerr << "max-connections case: could not bind an ephemeral port\n";
            EXPECT(false);  // a host that cannot listen fails the run, never skips it
        }
    }

    // The management restart endpoint tears the server down and brings it
    // back on a delayed thread while the requesting client's connection is
    // still alive. Two restarts back to back, each followed by a fresh
    // client that must be served, a keep-alive bystander that stop() closes
    // rather than leaks, and the RTC probe thread coming back with each
    // generation. Stop() closes the bystander, so no connection straddles
    // the restart here; the counter accounting for one that does is pinned
    // by the straddling-connection case below.
    {
        // Counter declared before the Server, so the Router that owns the
        // capturing lambda is destroyed first (open-astro#314 review).
        std::atomic<int> restart_probes{0};
        alpacahttp::Config restart_config;
        restart_config.set_http_port(0);
        restart_config.set_discovery_enabled(false);
        restart_config.set_server_name("TestServerRestart");
        restart_config.set_max_connections(3);
        restart_config.set_rtc_probe_interval_seconds(1);
        alpacahttp::Server restart_server(restart_config);
        // open-astro#314: the probe thread must come back with the new
        // generation. run_server() clears rtc_probe_stop_ before respawning;
        // deleting that line leaves the thread dead after the first restart,
        // which every other assertion here would happily ignore.
        restart_server.router_for_test().set_host_clock_hooks(
            [] { return true; }, [](std::chrono::system_clock::time_point, std::string&) { return true; },
            [&restart_probes] {
                ++restart_probes;
                return false;
            });
        restart_server.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        if (std::uint16_t restart_port = restart_server.is_running() ? wait_for_bound_port(restart_server, 2000) : 0;
            restart_port != 0) {
            const std::string restart_request =
                "PUT /management/restart HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\n\r\n";
            struct timeval tv {};
            tv.tv_sec = 5;

            for (int round = 0; round < 2; ++round) {
                // A bystander parked on the reactor across the restart.
                int bystander = connect_local(restart_port);
                EXPECT(bystander >= 0);
                std::string bystander_carry;
                send_all(bystander, kGet11);
                EXPECT(read_one_response(bystander, bystander_carry).find("Connection: keep-alive\r\n") !=
                       std::string::npos);

                int fd = connect_local(restart_port);
                EXPECT(fd >= 0);
                ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                std::string carry;
                send_all(fd, restart_request);
                std::string r = read_one_response(fd, carry);
                EXPECT(r.rfind("HTTP/1.1 200 ", 0) == 0);
                ::close(fd);

                // The restart runs on the Router's delayed thread 100 ms after the
                // response, and is_running() stays true for the whole of it
                // (#713), so it cannot tell the old generation from the new
                // one: a client connecting too early lands in a listener
                // about to be closed and gets a reset. Wait for proof the
                // restart happened instead: stop() closes the parked
                // bystander.
                EXPECT(peer_closed(bystander, 5000));
                ::close(bystander);
                // Then for the new generation to be up: the restart thread
                // clears its flag only after stop() dropped the old listener
                // and start_async() returned, so bound_port() below cannot
                // answer the old one.
                EXPECT(wait_for_restart_done(restart_server, 5000));
                // The new generation's listener is a fresh ephemeral port
                // (config_.http_port() is still 0), not necessarily the one
                // from before this restart -- re-read it before using
                // restart_port again, here and on the next round.
                restart_port = wait_for_bound_port(restart_server, 2000);
                EXPECT(restart_port != 0);

                // New generation accepts and serves, as many times as the
                // bound allows: a drifted counter would refuse all of them.
                for (int i = 0; i < 3; ++i) {
                    int after = -1;
                    for (int attempt = 0; attempt < 50 && after < 0; ++attempt) {
                        after = connect_local(restart_port);
                        if (after < 0) {
                            std::this_thread::sleep_for(std::chrono::milliseconds(100));
                        }
                    }
                    EXPECT(after >= 0);
                    ::setsockopt(after, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                    std::string after_carry;
                    send_all(after, kGet11);
                    std::string ra = read_one_response(after, after_carry);
                    EXPECT(ra.rfind("HTTP/1.1 200 ", 0) == 0);
                    ::close(after);
                }

                // The probe timer survived this restart: wait for a pass on
                // the new generation rather than a fixed sleep.
                const int probes_before = restart_probes.load();
                const auto probe_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                while (restart_probes.load() == probes_before && std::chrono::steady_clock::now() < probe_deadline) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
                EXPECT(restart_probes.load() > probes_before);
                // Let this restart's thread finish before the next round's
                // request (a duplicate would be ignored) or stop().
                EXPECT(wait_for_restart_done(restart_server, 5000));
            }
            restart_server.stop();
        } else {
            std::cerr << "restart case: could not bind an ephemeral port\n";
            EXPECT(false);  // a host that cannot listen fails the run, never skips it
        }
    }

    // A connection that really outlives a restart: a worker still serving a
    // slow request when stop() runs. The join hook parks the worker thread
    // instead of joining it (the "detached across a restart" case that
    // reset_queues_for_start() documents), so the restart completes while the
    // request is in flight. The counter is never reset on start; a reset would
    // lose that connection, and its later close would wrap the count below
    // zero and block every accept.
    {
        // case: a connection straddling a restart keeps accounting exact
        constexpr int kStraddleDevice = 9549;
        auto slow = std::make_shared<WatchdogStubTelescope>(kStraddleDevice);
        slow->slew_sleep_ms.store(2500);
        EXPECT(alpacacore::management::DeviceRegistry::instance().register_device(slow));

        alpacahttp::Config straddle_config;
        straddle_config.set_http_port(0);
        straddle_config.set_discovery_enabled(false);
        straddle_config.set_server_name("TestServerRestartStraddle");
        straddle_config.set_max_connections(3);
        straddle_config.set_thread_pool_size(2);  // One slow request and one restart worker expose stolen wakeups.
        alpacahttp::Server straddle_server(straddle_config);

        std::mutex parked_mutex;
        std::vector<std::thread> parked;
        {
            Watchdog watchdog(std::chrono::seconds(60), "connection straddling a restart");
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    // Only the worker inside the slow request outlives stop(); the idle
                    // ones are joined as usual, as a real stop() leaves them.
                    if (std::strcmp(context, "stop (worker_threads_)") == 0 && t.get_id() == slow->slew_thread.load()) {
                        std::lock_guard<std::mutex> lock(parked_mutex);
                        parked.push_back(std::move(t));
                        return;
                    }
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });

            straddle_server.start_async();
            const std::uint16_t straddle_port =
                straddle_server.is_running() ? wait_for_bound_port(straddle_server, 2000) : 0;
            EXPECT(straddle_port != 0);

            struct timeval tv = {};
            tv.tv_sec = 10;
            const int slow_fd = connect_local(straddle_port);
            EXPECT(slow_fd >= 0);
            ::setsockopt(slow_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            send_all(slow_fd,
                     "PUT /api/v1/telescope/9549/slewtocoordinatesasync?RightAscension=5&Declination=10"
                     " HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
            // Wait until a worker is inside the slew.
            for (int i = 0; i < 500 && slow->slew_thread.load() == std::thread::id{}; ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            EXPECT(slow->slew_thread.load() != std::thread::id{});

            int restarter = connect_local(straddle_port);
            EXPECT(restarter >= 0);
            ::setsockopt(restarter, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            std::string restart_carry;
            send_all(restarter, "PUT /management/restart HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\n\r\n");
            EXPECT(read_one_response(restarter, restart_carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(restarter);
            EXPECT(wait_for_restart_done(straddle_server, 5000));

            // The slow request is still in flight across the restart.
            std::string slow_carry;
            EXPECT(read_one_response(slow_fd, slow_carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(slow_fd);
            // The accept loop re-checks the count at least once per 500 ms
            // select() timeout; give it a pass between the straddling close
            // and the fresh clients, so a drifted (wrapped) count refuses them
            // instead of being wrapped back by the first accept.
            std::this_thread::sleep_for(std::chrono::milliseconds(800));

            // The new generation must still accept. One client is enough: a
            // reset count wraps below zero and refuses the very first one.
            const std::uint16_t new_port = wait_for_bound_port(straddle_server, 2000);
            EXPECT(new_port != 0);
            {
                const int fresh = connect_local(new_port);
                EXPECT(fresh >= 0);
                ::setsockopt(fresh, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                std::string fresh_carry;
                send_all(fresh, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
                EXPECT(read_one_response(fresh, fresh_carry).rfind("HTTP/1.1 200 ", 0) == 0);
                ::close(fresh);
            }

            straddle_server.stop();
            std::vector<std::thread> to_join;
            {
                std::lock_guard<std::mutex> lock(parked_mutex);
                to_join.swap(parked);
            }
            for (auto& t : to_join) {
                t.join();
            }
        }
        alpacacore::management::DeviceRegistry::instance().unregister_device(alpacacore::DeviceType::Telescope,
                                                                             kStraddleDevice);
    }

    // Issue #3924: a request inside a remote camera's stalled download holds its worker, and stop() joins the workers.
    {
        // case: stop() ends a stalled image download and a new start allows downloads again
        constexpr int kStalledCamera = 9551;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto stalled = std::make_shared<route_table_stubs::StalledCameraStub>(kStalledCamera);
        // A camera without the override: the interface's default changes nothing.
        auto plain = std::make_shared<route_table_stubs::CameraStub>(kStalledCamera + 1);
        EXPECT(registry.register_device(stalled));
        EXPECT(registry.register_device(plain));
        {
            Watchdog watchdog(std::chrono::seconds(30), "stop during a stalled image download");
            alpacahttp::Config stall_config;
            stall_config.set_http_port(0);
            stall_config.set_discovery_enabled(false);
            stall_config.set_server_name("TestServerStalledImage");
            alpacahttp::Server stall_server(stall_config);
            stall_server.start_async();
            const std::uint16_t stall_port = stall_server.is_running() ? wait_for_bound_port(stall_server, 2000) : 0;
            EXPECT(stall_port != 0);
            const int fd = connect_local(stall_port);
            EXPECT(fd >= 0);
            struct timeval tv = {};
            tv.tv_sec = 10;
            ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            send_all(fd, "GET /api/v1/camera/9551/imagearray HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
            for (int i = 0; i < 500 && stalled->readers.load() == 0; ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            EXPECT(stalled->readers.load() == 1);
            const auto began = std::chrono::steady_clock::now();
            stall_server.stop();
            EXPECT(std::chrono::steady_clock::now() - began < std::chrono::seconds(4));
            std::string carry;
            EXPECT(read_one_response(fd, carry).find("\"ended\"") != std::string::npos);
            ::close(fd);
            EXPECT(!stalled->downloads_allowed());
            stall_server.start_async();
            EXPECT(stalled->downloads_allowed());
            stall_server.stop();
            EXPECT(!stalled->downloads_allowed());
            // start() serves on its caller's thread.
            std::thread runner([&] { stall_server.start(); });
            for (int i = 0; i < 500 && !stalled->downloads_allowed(); ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            EXPECT(stalled->downloads_allowed());
            EXPECT(wait_for_bound_port(stall_server, 2000) != 0);
            stall_server.stop();
            runner.join();
        }
        registry.unregister_device(alpacacore::DeviceType::Camera, kStalledCamera);
        registry.unregister_device(alpacacore::DeviceType::Camera, kStalledCamera + 1);
    }

    // The wake permit released at start for a worker that outlives a restart
    // is not reserved for it: while it is still busy, a new worker takes it,
    // finds the queue empty and waits again. When the old worker finishes, the
    // next permit it can take is a queued connection's. If it exits on the
    // generation check without passing that permit on, the connection waits in
    // the queue with no worker woken for it (nightly ASan run 40775992105).
    // Both new workers are kept busy so the old one is the only waiter when the
    // client arrives; the semaphore guarantees no wake order.
    {
        // case: a worker leaving after a restart passes on the permit it took
        constexpr int kOldDevice = 9550;
        constexpr int kBusyDeviceA = 9551;
        constexpr int kBusyDeviceB = 9552;
        auto old_slew = std::make_shared<WatchdogStubTelescope>(kOldDevice);
        auto busy_a = std::make_shared<WatchdogStubTelescope>(kBusyDeviceA);
        auto busy_b = std::make_shared<WatchdogStubTelescope>(kBusyDeviceB);
        old_slew->slew_sleep_ms.store(4000);
        busy_a->slew_sleep_ms.store(7000);
        busy_b->slew_sleep_ms.store(7000);
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        EXPECT(registry.register_device(old_slew));
        EXPECT(registry.register_device(busy_a));
        EXPECT(registry.register_device(busy_b));

        alpacahttp::Config permit_config;
        permit_config.set_http_port(0);
        permit_config.set_discovery_enabled(false);
        permit_config.set_server_name("TestServerRestartPermit");
        permit_config.set_thread_pool_size(2);
        permit_config.set_max_connections(8);
        alpacahttp::Server permit_server(permit_config);

        std::mutex parked_mutex;
        std::vector<std::thread> parked;
        {
            Watchdog watchdog(std::chrono::seconds(60), "worker permit across a restart");
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    if (std::strcmp(context, "stop (worker_threads_)") == 0 &&
                        t.get_id() == old_slew->slew_thread.load()) {
                        std::lock_guard<std::mutex> lock(parked_mutex);
                        parked.push_back(std::move(t));
                        return;
                    }
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });

            permit_server.start_async();
            const std::uint16_t old_port = permit_server.is_running() ? wait_for_bound_port(permit_server, 2000) : 0;
            EXPECT(old_port != 0);

            struct timeval tv = {};
            tv.tv_sec = 12;
            const auto slow_request = [](int device) {
                return "PUT /api/v1/telescope/" + std::to_string(device) +
                       "/slewtocoordinatesasync?RightAscension=5&Declination=10"
                       " HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";
            };
            const auto wait_in_slew = [](const WatchdogStubTelescope& stub) {
                for (int i = 0; i < 500 && stub.slew_thread.load() == std::thread::id{}; ++i) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                return stub.slew_thread.load() != std::thread::id{};
            };

            const int old_fd = connect_local(old_port);
            EXPECT(old_fd >= 0);
            ::setsockopt(old_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            send_all(old_fd, slow_request(kOldDevice));
            EXPECT(wait_in_slew(*old_slew));
            const auto old_slew_started = std::chrono::steady_clock::now();

            const int restarter = connect_local(old_port);
            EXPECT(restarter >= 0);
            ::setsockopt(restarter, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            std::string restart_carry;
            send_all(restarter, "PUT /management/restart HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\n\r\n");
            EXPECT(read_one_response(restarter, restart_carry).rfind("HTTP/1.1 200 ", 0) == 0);
            // Kept alive, so stop() closing it is the proof the restart ran;
            // until then the old generation would serve the busy requests.
            EXPECT(peer_closed(restarter, 5000));
            ::close(restarter);
            EXPECT(wait_for_restart_done(permit_server, 5000));
            const std::uint16_t new_port = wait_for_bound_port(permit_server, 2000);
            EXPECT(new_port != 0);

            // Occupy both new workers past the end of the old worker's request.
            int busy_fds[2] = {-1, -1};
            const int busy_devices[2] = {kBusyDeviceA, kBusyDeviceB};
            for (int i = 0; i < 2; ++i) {
                busy_fds[i] = connect_local(new_port);
                EXPECT(busy_fds[i] >= 0);
                ::setsockopt(busy_fds[i], SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                send_all(busy_fds[i], slow_request(busy_devices[i]));
            }
            EXPECT(wait_in_slew(*busy_a));
            EXPECT(wait_in_slew(*busy_b));
            // Otherwise the old worker finished first and the case proves nothing.
            EXPECT(std::chrono::steady_clock::now() - old_slew_started < std::chrono::milliseconds(3500));

            std::string old_carry;
            EXPECT(read_one_response(old_fd, old_carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(old_fd);
            // Real time: the old worker closing its connection and waiting on the semaphore again.
            std::this_thread::sleep_for(std::chrono::milliseconds(300));

            const int fresh = connect_local(new_port);
            EXPECT(fresh >= 0);
            ::setsockopt(fresh, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            std::string fresh_carry;
            send_all(fresh, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
            EXPECT(read_one_response(fresh, fresh_carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(fresh);

            for (const int fd : busy_fds) {
                std::string carry;
                EXPECT(read_one_response(fd, carry).rfind("HTTP/1.1 200 ", 0) == 0);
                ::close(fd);
            }

            permit_server.stop();
            std::vector<std::thread> to_join;
            {
                std::lock_guard<std::mutex> lock(parked_mutex);
                to_join.swap(parked);
            }
            for (auto& t : to_join) {
                t.join();
            }
        }
        for (const int device : {kOldDevice, kBusyDeviceA, kBusyDeviceB}) {
            registry.unregister_device(alpacacore::DeviceType::Telescope, device);
        }
    }

    // open-astro#713: is_running() stays true for the WHOLE of a restart.
    // handle_restart_request() runs stop() then start_async() on the
    // Router's delayed thread, and stop() clears running_ FIRST and only
    // then joins the reactor, the RTC probe, the workers and the server
    // thread -- a window of many milliseconds in which is_running() read
    // false. The example embedder's wait loop (`while (g_running &&
    // server.is_running())`) polls that flag every 100 ms, so a restart
    // could end the process with exit status 0, which Restart=on-failure
    // does not bring back: the web UI Restart button stopped AlpacaBridge
    // for good. A watcher sampling the flag in a tight loop across one
    // restart must never read false. It turns false only when the server is
    // stopped outside a restart, or when the restart's start_async() failed
    // to bring the server back.
    {
        alpacahttp::Config keep_config;
        keep_config.set_http_port(0);
        keep_config.set_discovery_enabled(false);
        keep_config.set_server_name("TestServerRestartKeepsRunning");
        alpacahttp::Server keep_server(keep_config);
        keep_server.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        if (const std::uint16_t keep_port = keep_server.is_running() ? wait_for_bound_port(keep_server, 2000) : 0;
            keep_port != 0) {
            struct timeval tv {};
            tv.tv_sec = 5;

            // A bystander parked on the reactor: stop() closing it is the
            // proof that the restart actually ran (as in the restart case
            // above), so the watcher's clean record cannot be vacuous.
            int bystander = connect_local(keep_port);
            EXPECT(bystander >= 0);
            std::string bystander_carry;
            send_all(bystander, kGet11);
            EXPECT(read_one_response(bystander, bystander_carry).find("Connection: keep-alive\r\n") !=
                   std::string::npos);

            // Tight loop, no sleep: the join window is tens of milliseconds
            // wide and a sleeping sampler could straddle it.
            std::atomic<bool> watch{true};
            std::atomic<bool> saw_false{false};
            std::atomic<long> samples{0};
            std::thread watcher([&keep_server, &watch, &saw_false, &samples]() {
                while (watch.load()) {
                    if (!keep_server.is_running()) {
                        saw_false = true;
                    }
                    samples.fetch_add(1);
                }
            });

            int fd = connect_local(keep_port);
            EXPECT(fd >= 0);
            ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            std::string carry;
            send_all(fd, "PUT /management/restart HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\n\r\n");
            EXPECT(read_one_response(fd, carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(fd);

            // The restart happened: stop() closed the parked bystander.
            EXPECT(peer_closed(bystander, 5000));
            ::close(bystander);

            // Then wait until the server answers a new connection again.
            // is_running() cannot be the readiness signal here (it must read
            // true throughout), and the old listener may still be bound for
            // a moment after the bystander closes, so re-read the port and
            // retry the whole connect + request until a 200 comes back.
            struct timeval short_tv {};
            short_tv.tv_sec = 1;
            bool answered = false;
            const auto back_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
            while (!answered && std::chrono::steady_clock::now() < back_deadline) {
                const std::uint16_t new_port = keep_server.bound_port();
                int after = new_port != 0 ? connect_local(new_port) : -1;
                if (after >= 0) {
                    ::setsockopt(after, SOL_SOCKET, SO_RCVTIMEO, &short_tv, sizeof(short_tv));
                    // Raw send: a connect that landed in the old listener is
                    // reset, which is a retry here, not a failed check.
                    if (::send(after, kGet11.data(), kGet11.size(), MSG_NOSIGNAL) ==
                        static_cast<ssize_t>(kGet11.size())) {
                        std::string after_carry;
                        answered = read_one_response(after, after_carry).rfind("HTTP/1.1 200 ", 0) == 0;
                    }
                    ::close(after);
                }
                if (!answered) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            }
            EXPECT(answered);

            watch = false;
            watcher.join();
            EXPECT(samples.load() > 0);
            EXPECT(!saw_false.load());

            EXPECT(wait_for_restart_done(keep_server, 5000));
            keep_server.stop();
            EXPECT(!keep_server.is_running());
        } else {
            std::cerr << "restart-keeps-running case: could not bind an ephemeral port\n";
            EXPECT(false);  // a host that cannot listen fails the run, never skips it
        }
    }

    // open-astro#713: with a shutdown callback installed, the shutdown
    // endpoint's handler runs the callback and nothing else. The embedder's
    // own stop() -- the example server's main loop calls it once the callback
    // has cleared its flag -- is the one stop, and it returns only after
    // every server thread is joined. Before this the handler called stop()
    // as well, straight after the callback returned: the embedder saw
    // is_running() drop before it had asked for anything, and two stop()
    // calls raced on one Server (the concurrent-stop case below is what
    // keeps that race from aborting). With no callback installed the handler
    // keeps calling stop() itself; that path is not under test here.
    {
        // Shared with the callback by value: the Router's delayed thread
        // may still be inside notify_all() when this block closes, so the
        // state must outlive the block.
        struct ShutdownCbState {
            std::mutex mutex;
            std::condition_variable cv;
            bool called = false;
        };
        const auto cb_state = std::make_shared<ShutdownCbState>();
        alpacahttp::Config cb_config;
        cb_config.set_http_port(0);
        cb_config.set_discovery_enabled(false);
        cb_config.set_server_name("TestServerShutdownCallbackOnly");
        alpacahttp::Server cb_server(cb_config);
        cb_server.set_shutdown_callback([cb_state]() {
            {
                std::lock_guard<std::mutex> lock(cb_state->mutex);
                cb_state->called = true;
            }
            cb_state->cv.notify_all();
        });
        cb_server.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        if (const std::uint16_t cb_port = cb_server.is_running() ? wait_for_bound_port(cb_server, 2000) : 0;
            cb_port != 0) {
            struct timeval tv {};
            tv.tv_sec = 5;

            // A bystander parked on the reactor: a stop() the handler must
            // not run would close it.
            int bystander = connect_local(cb_port);
            EXPECT(bystander >= 0);
            std::string bystander_carry;
            send_all(bystander, kGet11);
            EXPECT(read_one_response(bystander, bystander_carry).find("Connection: keep-alive\r\n") !=
                   std::string::npos);

            int fd = connect_local(cb_port);
            EXPECT(fd >= 0);
            ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            std::string carry;
            send_all(fd, "PUT /management/shutdown HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\n\r\n");
            const std::string r = read_one_response(fd, carry);
            EXPECT(r.rfind("HTTP/1.1 200 ", 0) == 0);
            EXPECT(r.find("Shutdown initiated") != std::string::npos);
            ::close(fd);

            // The callback runs on the Router's delayed thread 100 ms
            // after the response.
            {
                std::unique_lock<std::mutex> lock(cb_state->mutex);
                cb_state->cv.wait_for(lock, std::chrono::seconds(5), [&cb_state] { return cb_state->called; });
                EXPECT(cb_state->called);
            }

            // After the callback the server is still up: the bystander is
            // still open half a second later, is_running() still reads true,
            // and a fresh request is served.
            EXPECT(!peer_closed(bystander, 500));
            EXPECT(cb_server.is_running());
            int after = connect_local(cb_port);
            EXPECT(after >= 0);
            ::setsockopt(after, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            std::string after_carry;
            send_all(after, kGet11);
            EXPECT(read_one_response(after, after_carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(after);

            // The embedder's stop() is the one stop; when it returns, every
            // server thread is joined and the parked connection is gone.
            cb_server.stop();
            EXPECT(!cb_server.is_running());
            EXPECT(peer_closed(bystander, 5000));
            ::close(bystander);
        } else {
            std::cerr << "shutdown-callback-only case: could not bind an ephemeral port\n";
            EXPECT(false);  // a host that cannot listen fails the run, never skips it
        }
    }

    // stop() straight after start_async(), with no settle time, repeatedly.
    // The spawn phase and stop() are serialized by a lifecycle mutex and
    // workers are counted at spawn, so a stop() that lands before a new
    // worker has executed an instruction still releases its wake permit
    // and the join completes. Before that, stop() could undercount and hang
    // on the uncounted thread. Ends with a normal start and a served request
    // to prove the object is still usable.
    {
        alpacahttp::Config churn_config;
        churn_config.set_http_port(0);
        churn_config.set_discovery_enabled(false);
        churn_config.set_server_name("TestServerChurn");
        churn_config.set_thread_pool_size(4);
        alpacahttp::Server churn_server(churn_config);
        {
            // The window itself, held open: every new worker is parked before
            // its first instruction while stop() runs. stop() releases one
            // permit per COUNTED worker, so workers counted only once they
            // run would get none and the join would never complete.
            std::mutex gate_mutex;
            std::condition_variable gate_cv;
            bool release_workers = false;
            Watchdog watchdog(std::chrono::seconds(20), "stop() with workers parked before their first instruction");
            alpacahttp::detail::ScopedWorkerStartHookForTest hook([&] {
                std::unique_lock<std::mutex> lock(gate_mutex);
                gate_cv.wait(lock, [&] { return release_workers; });
            });
            churn_server.start_async();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            std::atomic<bool> stopped{false};
            std::thread stopper([&] {
                churn_server.stop();
                stopped.store(true);
            });
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            EXPECT(!stopped.load());  // still joining the parked workers
            {
                std::lock_guard<std::mutex> lock(gate_mutex);
                release_workers = true;
            }
            gate_cv.notify_all();
            stopper.join();
            EXPECT(stopped.load());
            EXPECT(!churn_server.is_running());
        }
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 20; ++i) {
            churn_server.start_async();
            churn_server.stop();
            EXPECT(!churn_server.is_running());
        }
        const auto churn_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        EXPECT(churn_ms < 10000);  // a hung join would sit here for good

        churn_server.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        if (const std::uint16_t churn_port = churn_server.is_running() ? wait_for_bound_port(churn_server, 2000) : 0;
            churn_port != 0) {
            int fd = connect_local(churn_port);
            EXPECT(fd >= 0);
            std::string carry;
            send_all(fd, kGet11);
            EXPECT(read_one_response(fd, carry).rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(fd);
            churn_server.stop();
        } else {
            std::cerr << "churn case's final request: could not bind an ephemeral port\n";
            EXPECT(false);  // a host that cannot listen fails the run, never skips it
        }
    }

    // Closing must not destroy a response the client has not read yet. On
    // Linux, close() on a socket with unread bytes in its receive queue sends
    // RST instead of FIN, and the peer's stack then discards its own receive
    // buffer -- including the response we just sent. With keep-alive that is
    // ordinary: at the caps and on the stop() path the client usually has its
    // next request already on the wire. The server now shuts down its write
    // side and drains before close(). Here the "next request" is 10 KB of
    // trailing bytes in the same write as a Connection: close request: the
    // server's 8 KB recv leaves the tail queued in the kernel when it decides
    // to close, and the client deliberately waits before reading so the close
    // (FIN or RST) has arrived before it looks at the response.
    {
        int fd = connect_local(port);
        EXPECT(fd >= 0);
        std::string carry;
        const std::string close_request =
            "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n";
        send_all(fd, close_request + std::string(10 * 1024, 'x'));
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        std::string r = read_one_response(fd, carry);
        EXPECT(r.rfind("HTTP/1.1 200 ", 0) == 0);
        EXPECT(r.find("Connection: close\r\n") != std::string::npos);
        // A clean EOF, not ECONNRESET: peer_closed() is true only on recv == 0.
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    // --- RTC probe thread (open-astro#314) ----------------------------------
    // The probe was moved off the request path, then off the reactor, onto its
    // own timer thread. Both #314 unit cases drive Router::refresh_rtc_probe()
    // directly, so deleting the thread's spawn left every one of them green --
    // and the bug the issue is about is precisely a host where nothing
    // re-probes: has_rtc() no longer probes, so with the thread gone the
    // startup answer is pinned for the life of the process.
    //
    // Drive it end to end instead: a real Server, a counting has_rtc hook, a
    // 1 s interval from Config (the default, one second past the probe's rate limit, is unwaitable), and an
    // assertion that the count rises on its own.
    {
        alpacahttp::Config rtc_config;
        rtc_config.set_http_port(0);
        rtc_config.set_discovery_enabled(false);
        rtc_config.set_server_name("TestServerRtcProbe");
        rtc_config.set_rtc_probe_interval_seconds(1);

        // Counter first, Server second: the Router owns the lambda that
        // captures &probes, so the Server must be destroyed first. The
        // explicit stop() below joins the thread anyway, but that is a
        // property of this case rather than of the declaration order.
        std::atomic<int> probes{0};
        alpacahttp::Server rtc_server(rtc_config);
        rtc_server.router_for_test().set_host_clock_hooks(
            [] { return true; }, [](std::chrono::system_clock::time_point, std::string&) { return true; },
            [&probes] {
                ++probes;
                return false;
            });
        // Installing the hooks primes the probe exactly once -- that is
        // #314's other half. Since open-astro#399 the single call comes from
        // the refresh_rtc() at the end of HostClock::set_hooks() rather than
        // from a fresh HostClock's constructor, because the seam no longer
        // builds a clock. The count is what matters either way: one probe at
        // install, and none on a request path.
        const int primed = probes.load();
        EXPECT(primed == 1);

        rtc_server.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        if (rtc_server.is_running()) {
            // No requests are sent: the whole point is that the refresh does
            // not depend on one arriving. Poll rather than sleeping one
            // interval and asserting: on a loaded runner thread start plus a
            // 1 s period can exceed any fixed margin, and waiting up to 5 s
            // for something that normally takes 1 s costs nothing when it
            // works.
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (probes.load() == primed && std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            EXPECT(probes.load() > primed);
        }
        rtc_server.stop();
        EXPECT(!rtc_server.is_running());
        // And the thread stops when the server does: no further passes after
        // the join returns.
        const int after_stop = probes.load();
        std::this_thread::sleep_for(std::chrono::milliseconds(1200));
        EXPECT(probes.load() == after_stop);
    }

    // --- Client-silence motion watchdog timer wiring (open-astro#547) ------
    // Mirrors the RTC probe case above end to end: a real Server, the same
    // rtc_probe_thread_ (retasked by #547 to also tick the watchdog every
    // second), and an assertion that a telescope left "slewing" with no
    // further client activity gets stopped on its own -- no request ever
    // asks it to.
    {
        alpacahttp::Config watchdog_config;
        watchdog_config.set_http_port(0);
        watchdog_config.set_discovery_enabled(false);
        watchdog_config.set_server_name("TestServerMotionWatchdog");
        watchdog_config.set_motion_watchdog_seconds(1);

        auto stub = std::make_shared<WatchdogStubTelescope>(9547);
        EXPECT(alpacacore::management::DeviceRegistry::instance().register_device(stub));

        alpacahttp::Server watchdog_server(watchdog_config);
        watchdog_server.start_async();
        const std::uint16_t port = watchdog_server.is_running() ? wait_for_bound_port(watchdog_server, 2000) : 0;
        EXPECT(port != 0);
        if (port != 0) {
            // One real routed request arms the watchdog (note_client_activity
            // at the router's device-dispatch choke point) -- after this, NO
            // further request is sent, so the only way `aborts` can rise is
            // the timer thread finding the device on its own.
            int fd = connect_local(port);
            EXPECT(fd >= 0);
            std::string carry;
            send_all(fd, "GET /api/v1/telescope/9547/connected HTTP/1.1\r\nHost: localhost\r\n\r\n");
            const std::string resp = read_one_response(fd, carry);
            EXPECT(resp.rfind("HTTP/1.1 200 ", 0) == 0);
            ::close(fd);

            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (stub->aborts.load() == 0 && std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            EXPECT(stub->aborts.load() > 0);
        }
        watchdog_server.stop();
        EXPECT(!watchdog_server.is_running());
        alpacacore::management::DeviceRegistry::instance().unregister_device(alpacacore::DeviceType::Telescope, 9547);
    }

    // --- Watchdog must not trip on the client's OWN in-flight synchronous
    // request (open-astro#547 review finding) -------------------------------
    // A slow SlewToCoordinatesAsync initiator blocks the HTTP worker for the length
    // of the goto. note_client_activity() only stamps once, at intake, so
    // without begin_client_request()/end_client_request() bracketing the
    // dispatch, the timer thread finds the interval elapsed while the
    // client is still on the wire waiting on its own response -- and aborts
    // the very slew that client just issued.
    {
        alpacahttp::Config watchdog_config;
        watchdog_config.set_http_port(0);
        watchdog_config.set_discovery_enabled(false);
        watchdog_config.set_server_name("TestServerMotionWatchdogInFlight");
        watchdog_config.set_motion_watchdog_seconds(1);

        auto stub = std::make_shared<WatchdogStubTelescope>(9548);
        stub->slew_sleep_ms.store(3000);  // 3 s in-flight, 3x the 1 s interval
        EXPECT(alpacacore::management::DeviceRegistry::instance().register_device(stub));

        alpacahttp::Server watchdog_server(watchdog_config);
        watchdog_server.start_async();
        const std::uint16_t port = watchdog_server.is_running() ? wait_for_bound_port(watchdog_server, 2000) : 0;
        EXPECT(port != 0);
        if (port != 0) {
            std::thread client([&] {
                int fd = connect_local(port);
                if (fd < 0) {
                    return;
                }
                std::string carry;
                send_all(fd,
                         "PUT /api/v1/telescope/9548/slewtocoordinatesasync?RightAscension=5&Declination=10"
                         " HTTP/1.1\r\nHost: localhost\r\nContent-Length: 0\r\n\r\n");
                const std::string resp = read_one_response(fd, carry);
                EXPECT(resp.rfind("HTTP/1.1 200 ", 0) == 0);
                ::close(fd);
            });

            // The request is now blocking inside slew_to_coordinates_async() for
            // 3 s. Give the 1 s-interval timer thread two full ticks to find
            // it "silent" if the in-flight guard is missing.
            std::this_thread::sleep_for(std::chrono::milliseconds(2200));
            EXPECT(stub->aborts.load() == 0);

            // No abort check after the join: once the request ends, the stub
            // still reports Slewing (it is a stub) and its timestamp is up to
            // one interval old, so a tick landing right here legitimately
            // aborts. The in-flight window above is what this case pins.
            client.join();
        }
        watchdog_server.stop();
        EXPECT(!watchdog_server.is_running());
        alpacacore::management::DeviceRegistry::instance().unregister_device(alpacacore::DeviceType::Telescope, 9548);
    }

    // stop() must not wait out an ACTIVE keep-alive client. Before the
    // running_ check a client that kept sending (NINA/PHD2 polling) held its
    // worker, and therefore stop(), until the 300s lifetime cap; systemd
    // would SIGKILL the service at its 90s TimeoutStopSec first. Measured
    // 26s of stop() latency behind a client sending every 2s. Now a request
    // in flight when stop() begins is answered with "Connection: close", and
    // a connection idle on the reactor at that moment gets FIN, a shared
    // 100 ms window and a drain (its next request meets EOF), so the client
    // sees one or the other and stop() never waits on it. This must be the
    // last test: it stops the server.
    //
    // Also: idle connections parked on the reactor are closed by stop()
    // immediately. Before the reactor each one held a worker in recv, and
    // stop() had to wait out the idle gap for every one of them.
    {
        int idle_parked[2];
        for (int& fd : idle_parked) {
            fd = connect_local(port);
            EXPECT(fd >= 0);
            std::string carry;
            send_all(fd, kGet11);
            EXPECT(read_one_response(fd, carry).find("Connection: keep-alive\r\n") != std::string::npos);
        }

        std::atomic<bool> got_close{false};
        std::atomic<bool> got_eof{false};
        std::atomic<int> served{0};
        std::thread client([&] {
            int fd = connect_local(port);
            EXPECT(fd >= 0);
            std::string carry;
            for (int i = 0; i < 40; ++i) {  // up to ~20s of activity, every 500 ms
                send_all(fd, kGet11);
                std::string r = read_one_response(fd, carry);
                if (r.empty()) {
                    got_eof = true;  // server closed the socket while idle
                    break;
                }
                ++served;
                if (r.find("Connection: close\r\n") != std::string::npos) {
                    got_close = true;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
            }
            ::close(fd);
        });
        // Let the client get a couple of keep-alive responses in first.
        std::this_thread::sleep_for(std::chrono::milliseconds(1200));
        const int served_before_stop = served.load();
        EXPECT(served_before_stop >= 2);

        const auto t0 = std::chrono::steady_clock::now();
        server.stop();
        const auto stop_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        client.join();

        EXPECT(!server.is_running());
        // One in-flight idle gap (<= 500 ms here) plus scheduling slack, not
        // the ~19 s the client was prepared to keep going.
        EXPECT(stop_ms < 5000);
        // Either a last answer marked close (request was in flight) or a
        // clean EOF (idle on the reactor); never a stall.
        EXPECT(got_close.load() || got_eof.load());
        // stop() answered at most one more request after being called.
        EXPECT(served.load() <= served_before_stop + 1);
        // The idle ones are gone too, and stop() did not wait on them.
        for (int fd : idle_parked) {
            EXPECT(peer_closed(fd, 2000));
            ::close(fd);
        }
    }

    // Issue #402: a run_server() that fails early must not leave a joinable
    // std::thread behind.
    {
        // bind() fails when the port is already in use. run_server() logs,
        // sets running_ = false and returns -- on the thread start_async()
        // already created and stored. stop() then early-returned on
        // `if (!running_)` without joining, and ~Server() destroyed a still
        // joinable std::thread, which calls std::terminate(). So a port
        // conflict became an abort at destruction rather than a clean failure
        // the caller could report, and the caller's own is_running() check
        // did not help: it correctly returned false and the crash came later.
        //
        // This case is the shape an embedder actually writes -- construct,
        // start_async(), see is_running() == false, destroy, try another port
        // -- so if the fix regresses, this binary aborts rather than failing
        // an assertion.
        alpacahttp::Config holder_config;
        holder_config.set_http_port(0);
        holder_config.set_discovery_enabled(false);
        holder_config.set_server_name("TestServerPortHolder");
        alpacahttp::Server holder(holder_config);
        holder.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        // The specific port doesn't matter here -- what matters is that
        // conflict_config and retry_config below target the SAME one holder
        // is already listening on, to force a genuine bind() collision
        // (#402). Reading it back keeps this test off a fixed literal
        // without weakening that collision. Gated on the port itself (not
        // just is_running(), which can go true before the listener is
        // actually bound) so a slow-but-eventually-successful bind on a
        // loaded runner fails the EXPECT below instead of a hard abort.
        const std::uint16_t holder_port = holder.is_running() ? wait_for_bound_port(holder, 2000) : 0;
        if (holder_port == 0) {
            std::cerr << "port-conflict cases: could not bind an ephemeral port\n";
        }
        // The whole #402 block hangs off this port: failing here keeps the
        // flagship regression case from turning into a green no-op.
        EXPECT(holder_port != 0);
        if (holder_port != 0) {
            {
                alpacahttp::Config conflict_config;
                conflict_config.set_http_port(holder_port);  // already held
                conflict_config.set_discovery_enabled(false);
                conflict_config.set_server_name("TestServerPortConflict");
                alpacahttp::Server conflicted(conflict_config);
                conflicted.start_async();
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
                EXPECT(!conflicted.is_running());
                // An explicit stop() before the destructor is the other order
                // an embedder writes; it must also be a no-crash no-op.
                conflicted.stop();
                EXPECT(!conflicted.is_running());
                // ...and the destructor runs here, on a Server whose thread
                // stop() has already reaped.
            }

            {
                // Retrying on the SAME Server after the failure. This is the
                // shape that exercises start_async()'s own join: the second
                // call assigns over server_thread_, and assigning over a
                // joinable std::thread is std::terminate(). It has to be one
                // object -- a fresh Server gets a fresh server_thread_ and
                // proves nothing about that path (which is exactly how this
                // test read before review: it built a second Server, so
                // deleting the join in start_async() left the suite green).
                alpacahttp::Config retry_config;
                retry_config.set_http_port(holder_port);
                retry_config.set_discovery_enabled(false);
                retry_config.set_server_name("TestServerPortRetry");
                alpacahttp::Server retried(retry_config);
                retried.start_async();
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
                EXPECT(!retried.is_running());

                // No stop() in between: the embedder sees is_running() false
                // and simply tries another port on the same object. Without
                // the join in start_async() this aborts the binary.
                retried.start_async();
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
                // Still the held port, so still not running -- the point is
                // that we got here at all.
                EXPECT(!retried.is_running());

                retry_config.set_http_port(0);  // any free port; does not need to collide
                alpacahttp::Server second(retry_config);
                second.start_async();
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
                // The retry really came up, so the first failure left nothing
                // broken behind it.
                EXPECT(second.is_running());
                second.stop();
                EXPECT(!second.is_running());
            }
        }

        holder.stop();
        EXPECT(!holder.is_running());
    }

    {
        // Two threads calling stop() on the SAME running Server, which a
        // shipped server can reach, not a contrived one: PUT
        // /management/v1/restart spawns the Router's delayed thread whose
        // handle_restart_request() stops and restarts the server, and an
        // embedder that also calls stop() from its own thread (its main loop
        // after SIGTERM, or the shutdown endpoint with no callback installed)
        // can land while that thread is inside stop(). The shutdown endpoint
        // no longer stops when a callback is installed (#713), but these
        // pairs still race. Both reach join_server_thread().
        //
        // Concurrent join() on one std::thread is UB; in practice the second
        // pthread_join throws std::system_error, which nothing catches, so the
        // process terminates. Like the port-conflict case above, a regression
        // here ABORTS this binary rather than failing an assertion.
        alpacahttp::Config concurrent_config;
        concurrent_config.set_http_port(0);
        concurrent_config.set_discovery_enabled(false);
        concurrent_config.set_server_name("TestServerConcurrentStop");
        alpacahttp::Server concurrent(concurrent_config);
        concurrent.start_async();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));

        EXPECT(concurrent.is_running());  // a host that cannot listen fails the run, never skips it
        {
            // Released together so both land in stop() at once, which is what
            // makes them race for the join rather than queueing behind it.
            std::atomic<bool> go{false};
            std::atomic<int> finished{0};
            std::vector<std::thread> stoppers;
            for (int i = 0; i < 2; ++i) {
                stoppers.emplace_back([&]() {
                    while (!go.load()) {
                        std::this_thread::yield();
                    }
                    concurrent.stop();
                    finished.fetch_add(1);
                });
            }
            go.store(true);
            for (auto& t : stoppers) {
                t.join();
            }
            EXPECT(finished.load() == 2);
            EXPECT(!concurrent.is_running());
            // A third stop() after the fact is still a no-op, not a second
            // join of an already-reaped thread.
            concurrent.stop();
            EXPECT(!concurrent.is_running());
        }
    }

    {
        // case: loser of the join ownership race stays parked
        // The loser of the ownership race must not return from stop() or
        // wait() early. ~Server() runs straight after either and destroys the
        // wake pipe, the config and the connection maps that run_server()
        // still reads, so a caller that returns while the accept loop is
        // unwinding is a use-after-free -- which is exactly what "return if
        // another caller took the thread" does. The winner is held inside
        // its join() through the join hook, so the loser provably reaches
        // join_server_thread() while a join is in flight; it must still be
        // parked when the winner is released, never have returned.
        for (const bool loser_waits : {false, true}) {
            alpacahttp::Config race_config;
            race_config.set_http_port(0);
            race_config.set_discovery_enabled(false);
            race_config.set_server_name("TestServerLoserParks");

            std::mutex gate_mutex;
            std::condition_variable gate_cv;
            bool winner_in_join = false;
            bool release_winner = false;
            alpacahttp::Server server(race_config);
            {
                Watchdog watchdog(std::chrono::seconds(20), "loser of the join_server_thread ownership race");
                alpacahttp::detail::ScopedJoinHooksForTest hooks(
                    [&](std::thread& t, const char* context) {
                        if (std::strcmp(context, "join_server_thread") == 0) {
                            std::unique_lock<std::mutex> lock(gate_mutex);
                            winner_in_join = true;
                            gate_cv.notify_all();
                            gate_cv.wait(lock, [&] { return release_winner; });
                        }
                        t.join();
                    },
                    [](std::thread& t, const char*) { t.detach(); });

                server.start_async();
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
                EXPECT(server.is_running());

                std::atomic<bool> winner_returned{false};
                std::atomic<bool> loser_returned{false};
                std::thread winner([&] {
                    server.stop();
                    winner_returned.store(true);
                });
                {
                    std::unique_lock<std::mutex> lock(gate_mutex);
                    EXPECT(gate_cv.wait_for(lock, std::chrono::seconds(10), [&] { return winner_in_join; }));
                }
                std::thread loser([&] {
                    if (loser_waits) {
                        server.wait();
                    } else {
                        server.stop();
                    }
                    loser_returned.store(true);
                });
                // Plenty for a loser that wrongly skips the wait to return.
                std::this_thread::sleep_for(std::chrono::milliseconds(300));
                EXPECT(!winner_returned.load());
                EXPECT(!loser_returned.load());

                {
                    std::lock_guard<std::mutex> lock(gate_mutex);
                    release_winner = true;
                }
                gate_cv.notify_all();
                winner.join();
                loser.join();
                EXPECT(winner_returned.load() && loser_returned.load());
                EXPECT(!server.is_running());
            }
        }
    }

    {
        // case: stop observing an idle server must not reap a later live listener
        Watchdog watchdog(std::chrono::seconds(20), "restart before stopped thread reap");
        alpacahttp::Server server(lifecycle_config("TestServerStoppedReap"));
        server.set_before_stopped_reap_for_test([&] { server.start_async(); });
        server.stop();
        server.set_before_stopped_reap_for_test({});
        const auto port = wait_for_bound_port(server, 2000);
        EXPECT(port != 0);
        EXPECT(is_ok(request_once(port, kApiVersionsRequest)));
        server.stop();
    }

    {
        // case: waiter parked across a restart does not adopt the next generation's thread
        // A wait() parked behind a join in flight wakes when that join ends.
        // If a restart installs the next server thread before the waiter
        // re-reads server_thread_, a waiter without the generation check
        // adopts that live thread and joins it, so wait() never returns while
        // the restarted server runs. The wake hook holds the woken waiter
        // until the restart is done, so the interleaving is forced, not hoped
        // for; the waiter must then return without touching the new thread.
        alpacahttp::Config race_config;
        race_config.set_http_port(0);
        race_config.set_discovery_enabled(false);
        race_config.set_server_name("TestServerGeneration");

        std::mutex gate_mutex;
        std::condition_variable gate_cv;
        bool winner_in_join = false;
        bool release_winner = false;
        bool waiter_woken = false;
        bool release_waiter = false;
        std::atomic<int> joins_seen{0};
        alpacahttp::Server server(race_config);
        {
            Watchdog watchdog(std::chrono::seconds(30), "waiter parked across a restart");
            alpacahttp::detail::ScopedJoinWakeHookForTest wake_hook([&] {
                std::unique_lock<std::mutex> lock(gate_mutex);
                waiter_woken = true;
                gate_cv.notify_all();
                gate_cv.wait(lock, [&] { return release_waiter; });
            });
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    // Hold only the first join (the winner's); a waiter that
                    // wrongly adopts the new thread joins it unheld.
                    if (std::strcmp(context, "join_server_thread") == 0 && joins_seen.fetch_add(1) == 0) {
                        std::unique_lock<std::mutex> lock(gate_mutex);
                        winner_in_join = true;
                        gate_cv.notify_all();
                        gate_cv.wait(lock, [&] { return release_winner; });
                    }
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });

            server.start_async();
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
            EXPECT(server.is_running());

            std::thread winner([&] { server.stop(); });
            {
                std::unique_lock<std::mutex> lock(gate_mutex);
                EXPECT(gate_cv.wait_for(lock, std::chrono::seconds(10), [&] { return winner_in_join; }));
            }
            std::atomic<bool> waiter_returned{false};
            std::thread waiter([&] {
                server.wait();
                waiter_returned.store(true);
            });
            // Plenty for the waiter to park on the in-flight join.
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            {
                std::lock_guard<std::mutex> lock(gate_mutex);
                release_winner = true;
            }
            gate_cv.notify_all();
            {
                std::unique_lock<std::mutex> lock(gate_mutex);
                EXPECT(gate_cv.wait_for(lock, std::chrono::seconds(10), [&] { return waiter_woken; }));
            }
            winner.join();
            server.start_async();  // the restart: installs the next generation's thread
            EXPECT(server.is_running());
            {
                std::lock_guard<std::mutex> lock(gate_mutex);
                release_waiter = true;
            }
            gate_cv.notify_all();
            // A correct waiter returns at once; one that adopted the new
            // thread is stuck joining a server that is still running.
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (!waiter_returned.load() && std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            EXPECT(waiter_returned.load());
            EXPECT(server.is_running());
            server.stop();
            waiter.join();
            EXPECT(!server.is_running());
        }
    }

    {
        // (#562) With http_port 0, the descriptor-loss recovery must come back
        // on the port it had, not a new ephemeral one: clients and discovery
        // already hold that port. Close the listener behind the server; its
        // next select() fails EBADF and run_server() rebinds.
        alpacahttp::Config config;
        config.set_http_port(0);
        config.set_discovery_enabled(false);
        config.set_server_name("TestServerRebind");

        alpacahttp::Server server(config);
        server.start_async();
        const std::uint16_t before = server.is_running() ? wait_for_bound_port(server, 2000) : 0;
        EXPECT(before != 0);  // a host that cannot listen fails the run, never skips it
        {
            const int listener = server.listener_fd_for_test();
            EXPECT(listener >= 0);
            ::close(listener);

            // bound_port() reads 0 while the closed number is not a listening
            // socket; the rebind (which may reuse the same number) lands within
            // one 500 ms select() timeout.
            const std::uint16_t after = wait_for_bound_port(server, 10000);
            if (after != before) {
                std::cerr << "rebind moved the listener: " << before << " -> " << after << "\n";
            }
            EXPECT(after == before);

            int fd = connect_local(after);
            EXPECT(fd >= 0);
            std::string carry;
            send_all(fd, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
            EXPECT(read_one_response(fd, carry).rfind("HTTP/1.1 200", 0) == 0);
            ::close(fd);
        }
        server.stop();
    }

    {
        // (issue #561, case a2) join_or_abandon()'s fallback is unreachable
        // from a real Server through ordinary testing -- nothing can make
        // join_server_thread()'s join() throw. ScopedJoinHooksForTest makes
        // the ONE production call site named "join_server_thread" throw,
        // while every other call site (worker/reactor/rtc-probe joins) still
        // really joins, so this proves the fallback fires end-to-end and
        // stop() still returns rather than propagating or hanging.
        std::mutex captured_mutex;
        std::vector<std::string> captured;
        // The abandoned server thread is moved here instead of detached, so
        // the test can join it before `server` and the sink state go away.
        std::thread abandoned_server_thread;
        alpacahttp::Config logging_config;
        logging_config.set_log_level(alpacahttp::LogLevel::INFO);
        alpacahttp::util::init_logging(logging_config);
        alpacahttp::util::set_external_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level != alpacacore::logging::LogLevel::Error) {
                    return;
                }
                std::lock_guard<std::mutex> lock(captured_mutex);
                captured.emplace_back(message);
            });

        alpacahttp::Config config;
        config.set_http_port(0);
        config.set_discovery_enabled(false);
        config.set_server_name("TestServerJoinFallback");

        // `server` is declared OUTSIDE the hooks/watchdog scope below so that
        // its destructor runs strictly AFTER ScopedJoinHooksForTest's, per
        // thread_join.h's documented contract ("must be destroyed before any
        // Server instance that may still be joining threads is torn down").
        // With hooks still installed during ~Server(), a failed bind's
        // own teardown (join_server_thread() reaping the early-returned
        // thread) would run under the injected throw too, masking a bind
        // failure as a spurious fallback-error match.
        alpacahttp::Server server(config);
        {
            Watchdog watchdog(std::chrono::seconds(10), "case a2 (join_server_thread fallback)");

            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [](std::thread& t, const char* context) {
                    if (std::strcmp(context, "join_server_thread") == 0) {
                        throw std::system_error(EDEADLK, std::generic_category());
                    }
                    t.join();
                },
                [&abandoned_server_thread](std::thread& t, const char*) { abandoned_server_thread = std::move(t); });

            server.start_async();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            EXPECT(server.is_running());  // a host that cannot listen fails the run, never skips it
            {
                server.stop();  // Must return despite the injected join() throw.
                server.wait();  // Must also return -- both funnel through join_server_thread().
                EXPECT(!server.is_running());
                server.stop();  // Second stop() is a no-op; must not re-throw or hang.

                // The injected join() throw makes join_or_abandon() abandon
                // the still-running server thread (here: park it in
                // abandoned_server_thread). stop()/wait() return as soon as
                // that happens, but the thread is still inside run_server(),
                // which keeps touching `this` and the log state. Join it
                // before `server` and the sink's captured state go away.
                if (abandoned_server_thread.joinable()) {
                    abandoned_server_thread.join();
                }
            }
            // hooks (and its process-wide override) ARE destroyed here, at
            // the end of this scope -- strictly before `server` goes out of
            // scope below.
        }

        alpacahttp::util::set_external_log_sink(nullptr);
        {
            std::lock_guard<std::mutex> lock(captured_mutex);
            bool saw_fallback_error = false;
            for (const auto& line : captured) {
                if (line.find("join_server_thread") != std::string::npos &&
                    line.find("pthread_join failed") != std::string::npos) {
                    saw_fallback_error = true;
                    break;
                }
            }
            EXPECT(saw_fallback_error);
        }
    }

    {
        // case: is_running reads true inside a restart's own stop
        // The restart's stop() has cleared running_ when it joins the RTC
        // probe thread, so the read there is the restart epoch's answer, every
        // run (#2942: a poll from outside hit it in some runs only).
        Watchdog watchdog(std::chrono::seconds(20), "is_running inside a restart");
        LogWaiter logs;
        alpacahttp::Server view_server(lifecycle_config("TestServerRestartView"));
        std::atomic<int> reads_inside_restart{0};
        std::atomic<int> false_reads{0};
        {
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    if (std::strcmp(context, "stop (rtc_probe_thread_)") == 0 &&
                        view_server.restart_in_progress_for_test()) {
                        ++reads_inside_restart;
                        if (!view_server.is_running()) {
                            ++false_reads;
                        }
                    }
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });
            view_server.start_async();
            const std::uint16_t view_port = logs.wait_listening_port(1);
            EXPECT(view_port != 0);
            if (view_port != 0) {
                EXPECT(is_ok(request_once(view_port, kRestartRequest)));
                // The next generation listening means the restart's stop() is done.
                EXPECT(logs.wait_for_count("Server listening on port", 2));
            }
        }
        EXPECT(reads_inside_restart.load() == 1);
        EXPECT(false_reads.load() == 0);
        // ~Server joins the restart thread before it stops the server.
    }

    {
        // case: stop hands a request that lands at the reactor's last look to a worker
        Watchdog watchdog(std::chrono::seconds(20), "request at the reactor's last look");
        LogWaiter logs;
        alpacahttp::Config look_config = lifecycle_config("TestServerLastLook");
        look_config.set_thread_pool_size(1);
        alpacahttp::Server look_server(look_config);
        look_server.start_async();
        const std::uint16_t look_port = logs.wait_listening_port(1);
        EXPECT(look_port != 0);
        if (look_port != 0) {
            const int parked = connect_local(look_port);
            EXPECT(parked >= 0);
            std::string parked_carry;
            send_all(parked, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\n\r\n");
            EXPECT(is_ok(read_one_response(parked, parked_carry)));
            // A second idle client that sends nothing at the last look: closed
            // unanswered, never handed to the worker, which would wait on it.
            const int quiet = connect_local(look_port);
            EXPECT(quiet >= 0);
            std::string quiet_carry;
            send_all(quiet, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\n\r\n");
            EXPECT(is_ok(read_one_response(quiet, quiet_carry)));
            // The one worker parks both before it takes the next request, so
            // once this one is answered they belong to the reactor.
            EXPECT(is_ok(request_once(look_port, kApiVersionsRequest)));
            std::size_t idle_at_last_look = 0;
            {
                alpacahttp::detail::ScopedReactorLastLookHookForTest hook([&](const std::vector<int>& idle_fds) {
                    idle_at_last_look = idle_fds.size();
                    send_all(parked, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\n\r\n");
                    std::vector<struct pollfd> pfds;
                    for (const int fd : idle_fds) {
                        pfds.push_back({fd, POLLIN, 0});
                    }
                    EXPECT(::poll(pfds.data(), pfds.size(), 10000 * kSlowRunnerFactor) == 1);  // only `parked`'s
                });
                look_server.stop();
            }
            EXPECT(idle_at_last_look == 2);
            std::string late = read_one_response(parked, parked_carry);
            EXPECT(is_ok(late));
            std::transform(late.begin(), late.end(), late.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            EXPECT(late.find("connection: close") != std::string::npos);
            ::close(parked);
            EXPECT(peer_closed(quiet, 2000));
            ::close(quiet);
        }
    }

    {
        // case: a shutdown request with no callback stops the server
        Watchdog watchdog(std::chrono::seconds(20), "shutdown with no callback");
        LogWaiter logs;
        alpacahttp::Server lone_server(lifecycle_config("TestServerShutdownLone"));
        lone_server.start_async();
        const std::uint16_t lone_port = logs.wait_listening_port(1);
        EXPECT(lone_port != 0);
        if (lone_port != 0) {
            EXPECT(is_ok(request_once(lone_port, kShutdownRequest)));
            EXPECT(logs.wait_for_count("HTTP server stopped", 1));
            EXPECT(!lone_server.is_running());
        }
    }

    {
        // case: a second shutdown request is ignored
        Watchdog watchdog(std::chrono::seconds(20), "second shutdown request");
        LogWaiter logs;
        alpacahttp::Server twice_server(lifecycle_config("TestServerShutdownTwice"));
        std::atomic<int> shutdown_calls{0};
        twice_server.set_shutdown_callback([&shutdown_calls] {
            ++shutdown_calls;
            alpacahttp::util::log_info("test shutdown callback ran");
        });
        twice_server.start_async();
        const std::uint16_t twice_port = logs.wait_listening_port(1);
        EXPECT(twice_port != 0);
        if (twice_port != 0) {
            EXPECT(is_ok(request_once(twice_port, kShutdownRequest)));
            EXPECT(logs.wait_for_count("test shutdown callback ran", 1));
            EXPECT(is_ok(request_once(twice_port, kShutdownRequest)));
            EXPECT(logs.wait_for_count("Shutdown request already in progress", 1));
            EXPECT(shutdown_calls.load() == 1);
            EXPECT(twice_server.is_running());
        }
        twice_server.stop();
    }

    {
        // case: a shutdown callback that throws leaves the server running
        Watchdog watchdog(std::chrono::seconds(20), "throwing shutdown callback");
        LogWaiter logs;
        alpacahttp::Server throw_server(lifecycle_config("TestServerShutdownThrow"));
        throw_server.set_shutdown_callback([] { throw std::runtime_error("shutdown callback boom"); });
        throw_server.start_async();
        const std::uint16_t throw_port = logs.wait_listening_port(1);
        EXPECT(throw_port != 0);
        if (throw_port != 0) {
            EXPECT(is_ok(request_once(throw_port, kShutdownRequest)));
            EXPECT(logs.wait_for_count("Shutdown callback threw exception: shutdown callback boom", 1));
            EXPECT(throw_server.is_running());
        }
        throw_server.stop();
    }

    {
        // case: a shutdown callback that throws a non-exception is contained
        Watchdog watchdog(std::chrono::seconds(20), "shutdown callback throwing a non-exception");
        LogWaiter logs;
        alpacahttp::Server odd_server(lifecycle_config("TestServerShutdownOdd"));
        odd_server.set_shutdown_callback([] { throw 7; });
        odd_server.start_async();
        const std::uint16_t odd_port = logs.wait_listening_port(1);
        EXPECT(odd_port != 0);
        if (odd_port != 0) {
            EXPECT(is_ok(request_once(odd_port, kShutdownRequest)));
            EXPECT(logs.wait_for_count("Shutdown callback threw unknown exception", 1));
            EXPECT(odd_server.is_running());
        }
        odd_server.stop();
    }

    {
        // case: a second restart request during a restart is ignored
        Watchdog watchdog(std::chrono::seconds(20), "second restart request");
        LogWaiter logs;
        alpacahttp::Server held_server(lifecycle_config("TestServerRestartTwice"));
        std::mutex held_mutex;
        std::condition_variable held_cv;
        bool released = false;
        int restart_calls = 0;
        // The first restart waits in its callback, so the second request lands
        // while the first is still in progress.
        held_server.set_restart_callback([&] {
            std::unique_lock<std::mutex> lock(held_mutex);
            const int call = ++restart_calls;
            alpacahttp::util::log_info("test restart callback " + std::to_string(call));
            if (call == 1) {
                held_cv.wait(lock, [&] { return released; });
            }
        });
        held_server.start_async();
        const std::uint16_t held_port = logs.wait_listening_port(1);
        EXPECT(held_port != 0);
        if (held_port != 0) {
            EXPECT(is_ok(request_once(held_port, kRestartRequest)));
            EXPECT(logs.wait_for_count("test restart callback 1", 1));
            EXPECT(is_ok(request_once(held_port, kRestartRequest)));
            EXPECT(logs.wait_for_count("Restart request already in progress", 1));
            {
                std::lock_guard<std::mutex> lock(held_mutex);
                EXPECT(restart_calls == 1);
                released = true;
            }
            held_cv.notify_all();
            EXPECT(logs.wait_for_count("Server listening on port", 2));
        }
        // ~Server joins the restart thread before it stops the server.
    }

    {
        // case: a restart callback that throws still restarts the server
        Watchdog watchdog(std::chrono::seconds(20), "throwing restart callback");
        LogWaiter logs;
        alpacahttp::Server boom_server(lifecycle_config("TestServerRestartThrow"));
        boom_server.set_restart_callback([] { throw std::runtime_error("restart callback boom"); });
        boom_server.start_async();
        const std::uint16_t boom_port = logs.wait_listening_port(1);
        EXPECT(boom_port != 0);
        if (boom_port != 0) {
            EXPECT(is_ok(request_once(boom_port, kRestartRequest)));
            EXPECT(logs.wait_for_count("Restart callback threw exception: restart callback boom", 1));
            EXPECT(logs.wait_for_count("Server listening on port", 2));
        }
    }

    {
        // case: a restart callback that throws a non-exception still restarts the server
        Watchdog watchdog(std::chrono::seconds(20), "restart callback throwing a non-exception");
        LogWaiter logs;
        alpacahttp::Server odd_restart_server(lifecycle_config("TestServerRestartOdd"));
        odd_restart_server.set_restart_callback([] { throw 7; });
        odd_restart_server.start_async();
        const std::uint16_t odd_restart_port = logs.wait_listening_port(1);
        EXPECT(odd_restart_port != 0);
        if (odd_restart_port != 0) {
            EXPECT(is_ok(request_once(odd_restart_port, kRestartRequest)));
            EXPECT(logs.wait_for_count("Restart callback threw unknown exception", 1));
            EXPECT(logs.wait_for_count("Server listening on port", 2));
        }
    }

    {
        // case: blocking start serves until stop
        Watchdog watchdog(std::chrono::seconds(20), "blocking start");
        LogWaiter logs;
        alpacahttp::Server blocking_server(lifecycle_config("TestServerBlockingStart"));
        std::thread runner([&blocking_server] { blocking_server.start(); });
        const std::uint16_t blocking_port = logs.wait_listening_port(1);
        EXPECT(blocking_port != 0);
        if (blocking_port != 0) {
            EXPECT(is_ok(request_once(blocking_port, kApiVersionsRequest)));
        }
        blocking_server.stop();
        runner.join();  // start() returns once stop() ends its accept loop
        EXPECT(!blocking_server.is_running());
    }

    {
        // case: blocking start on a running server returns at once
        Watchdog watchdog(std::chrono::seconds(20), "blocking start on a running server");
        LogWaiter logs;
        alpacahttp::Server busy_server(lifecycle_config("TestServerStartRunning"));
        busy_server.start_async();
        const std::uint16_t busy_port = logs.wait_listening_port(1);
        EXPECT(busy_port != 0);
        if (busy_port != 0) {
            busy_server.start();  // returns: the running server is left alone
            EXPECT(is_ok(request_once(busy_port, kApiVersionsRequest)));
            EXPECT(logs.count("Server listening on port") == 1);
        }
        busy_server.stop();
    }

    {
        // case: start_async on a running server keeps the running server
        Watchdog watchdog(std::chrono::seconds(20), "start_async on a running server");
        LogWaiter logs;
        alpacahttp::Server again_server(lifecycle_config("TestServerStartTwice"));
        again_server.start_async();
        const std::uint16_t again_port = logs.wait_listening_port(1);
        EXPECT(again_port != 0);
        if (again_port != 0) {
            again_server.start_async();
            EXPECT(is_ok(request_once(again_port, kApiVersionsRequest)));
            EXPECT(logs.count("Server listening on port") == 1);
        }
        again_server.stop();
    }

    {
        // case: an unexpected select error stops the server and is_running reads false
        // The accept loop ends on its own. With is_running() still true the
        // embedder's wait loop ran on with no listener, so the service never
        // exited 1 for systemd to restart it.
        Watchdog watchdog(std::chrono::seconds(20), "unexpected select error");
        LogWaiter logs;
        std::atomic<bool> fail_select{false};
        alpacahttp::Server::SystemCalls calls;
        calls.select = [&](int fd, fd_set* read_fds, fd_set* write_fds, fd_set* except_fds, timeval* timeout) {
            if (fail_select.exchange(false)) {
                errno = ENOMEM;
                return -1;
            }
            return alpacahttp::util::socket_select(fd, read_fds, write_fds, except_fds, timeout);
        };
        alpacahttp::Server select_server(lifecycle_config("TestServerSelectError"), calls);
        select_server.start_async();
        const std::uint16_t select_port = logs.wait_listening_port(1);
        EXPECT(select_port != 0);
        if (select_port != 0) {
            fail_select = true;
            EXPECT(logs.wait_for_count("Server select error: Cannot allocate memory", 1));
            EXPECT(logs.wait_for_count("Server stopped", 1));
            EXPECT(!select_server.is_running());
            EXPECT(request_once(select_port, kApiVersionsRequest).empty());
        }
    }

    {
        // case: a listener select reports lost and no rebind can replace stops the server
        Watchdog watchdog(std::chrono::seconds(20), "select-side rebind that gives up");
        LogWaiter logs;
        SleepLog sleeps;
        std::atomic<bool> lose_listener{false};
        std::atomic<bool> fail_bind{false};
        alpacahttp::Server::SystemCalls calls;
        calls.select = [&](int fd, fd_set* read_fds, fd_set* write_fds, fd_set* except_fds, timeval* timeout) {
            if (lose_listener.exchange(false)) {
                fail_bind = true;
                errno = EBADF;
                return -1;
            }
            return alpacahttp::util::socket_select(fd, read_fds, write_fds, except_fds, timeout);
        };
        calls.bind = bind_failing_while(fail_bind);
        calls.sleep_for = [&sleeps](std::chrono::milliseconds duration) { sleeps.record(duration); };
        alpacahttp::Server lost_server(lifecycle_config("TestServerSelectRebindFails"), calls);
        lost_server.start_async();
        EXPECT(logs.wait_listening_port(1) != 0);
        lose_listener = true;
        EXPECT(logs.wait_for_count("HTTP listener descriptor went bad in select(); rebinding", 1));
        EXPECT(logs.wait_for_count("Server stopped", 1));
        // Ten attempts, each followed by its 500 ms wait, then the loop ends.
        EXPECT(sleeps.count(std::chrono::milliseconds(500)) == 10);
        EXPECT(logs.count("HTTP listener recreated after descriptor loss") == 0);
        EXPECT(!lost_server.is_running());
    }

    {
        // case: accept descriptor loss rebinds the listener and serves a fresh connection
        Watchdog watchdog(std::chrono::seconds(20), "successful accept-side rebind");
        LogWaiter logs;
        std::atomic<bool> lose_listener{false};
        alpacahttp::Server::SystemCalls calls;
        calls.accept = [&](int fd, sockaddr* address, socklen_t* length) {
            if (lose_listener.exchange(false)) {
                errno = EBADF;
                return -1;
            }
            return ::accept(fd, address, length);
        };
        alpacahttp::Server rebind_server(lifecycle_config("TestServerAcceptRebind"), calls);
        rebind_server.start_async();
        const std::uint16_t port = logs.wait_listening_port(1);
        EXPECT(port != 0);

        lose_listener = true;
        // The first connection wakes accept. It belongs to the listener that rebind closes, and that close can reset it
        // before connect() returns, so only the log says that accept ran.
        const int client = connect_local(port);
        EXPECT(logs.wait_for_count("HTTP listener descriptor went bad in accept(); rebinding", 1));
        EXPECT(logs.wait_for_count("HTTP listener recreated after descriptor loss", 1));
        if (client >= 0) {
            ::close(client);
        }

        EXPECT(is_ok(request_once(port, kApiVersionsRequest)));
        EXPECT(rebind_server.is_running());
        EXPECT(rebind_server.bound_port() == port);
    }

    {
        // case: a listener accept reports lost and no rebind can replace stops the server
        Watchdog watchdog(std::chrono::seconds(20), "accept-side rebind that gives up");
        LogWaiter logs;
        SleepLog sleeps;
        std::atomic<bool> lose_listener{false};
        std::atomic<bool> fail_bind{false};
        alpacahttp::Server::SystemCalls calls;
        calls.accept = [&](int fd, sockaddr* address, socklen_t* length) {
            if (lose_listener.exchange(false)) {
                fail_bind = true;
                errno = EBADF;
                return -1;
            }
            return ::accept(fd, address, length);
        };
        calls.bind = bind_failing_while(fail_bind);
        calls.sleep_for = [&sleeps](std::chrono::milliseconds duration) { sleeps.record(duration); };
        alpacahttp::Server lost_server(lifecycle_config("TestServerAcceptRebindFails"), calls);
        lost_server.start_async();
        const std::uint16_t lost_port = logs.wait_listening_port(1);
        EXPECT(lost_port != 0);
        if (lost_port != 0) {
            lose_listener = true;
            // A client makes the listener readable, so the loop calls accept. The rebind's close can reset that client
            // before connect() returns, so only the log says that accept ran.
            const int client = connect_local(lost_port);
            EXPECT(logs.wait_for_count("HTTP listener descriptor went bad in accept(); rebinding", 1));
            EXPECT(logs.wait_for_count("Server stopped", 1));
            EXPECT(sleeps.count(std::chrono::milliseconds(500)) == 10);
            EXPECT(!lost_server.is_running());
            if (client >= 0) {
                ::close(client);
            }
        }
    }

    {
        // case: a select interrupted by a signal keeps the server accepting
        Watchdog watchdog(std::chrono::seconds(20), "interrupted select");
        LogWaiter logs;
        std::atomic<bool> interrupt{false};
        Gate interrupted;
        alpacahttp::Server::SystemCalls calls;
        calls.select = [&](int fd, fd_set* read_fds, fd_set* write_fds, fd_set* except_fds, timeval* timeout) {
            if (interrupt.exchange(false)) {
                interrupted.open();
                errno = EINTR;
                return -1;
            }
            return alpacahttp::util::socket_select(fd, read_fds, write_fds, except_fds, timeout);
        };
        alpacahttp::Server eintr_server(lifecycle_config("TestServerSelectEintr"), calls);
        eintr_server.start_async();
        const std::uint16_t eintr_port = logs.wait_listening_port(1);
        EXPECT(eintr_port != 0);
        if (eintr_port != 0) {
            interrupt = true;
            // The connection ends the running select, so the next one is interrupted. A worker can answer before that.
            EXPECT(is_ok(request_once(eintr_port, kApiVersionsRequest)));
            EXPECT(interrupted.wait());
            EXPECT(is_ok(request_once(eintr_port, kApiVersionsRequest)));
            EXPECT(logs.count("Server select error") == 0);
            EXPECT(eintr_server.is_running());
        }
    }

    {
        // case: a listener select reports lost twice is rebound on its port with a backoff
        Watchdog watchdog(std::chrono::seconds(20), "select-side rebind with backoff");
        LogWaiter logs;
        SleepLog sleeps;
        std::atomic<int> losses_left{0};
        alpacahttp::Server::SystemCalls calls;
        calls.select = [&](int fd, fd_set* read_fds, fd_set* write_fds, fd_set* except_fds, timeval* timeout) {
            int left = losses_left.load();
            while (left > 0 && !losses_left.compare_exchange_weak(left, left - 1)) {
            }
            if (left > 0) {
                errno = EBADF;
                return -1;
            }
            return alpacahttp::util::socket_select(fd, read_fds, write_fds, except_fds, timeout);
        };
        calls.sleep_for = [&sleeps](std::chrono::milliseconds duration) { sleeps.record(duration); };
        alpacahttp::Server rebind_server(lifecycle_config("TestServerSelectRebind"), calls);
        rebind_server.start_async();
        const std::uint16_t rebind_port = logs.wait_listening_port(1);
        EXPECT(rebind_port != 0);
        if (rebind_port != 0) {
            losses_left = 2;
            EXPECT(logs.wait_for_count("HTTP listener recreated after descriptor loss", 2));
            // The second loss came within 2 s of the first: one 1 s backoff.
            EXPECT(sleeps.count(std::chrono::seconds(1)) == 1);
            // Each rebind closed the listener it replaced, so the port was
            // free to bind again and still answers.
            EXPECT(is_ok(request_once(rebind_port, kApiVersionsRequest)));
            EXPECT(rebind_server.bound_port() == rebind_port);
        }
    }

    {
        // case: a select error after stop closed the listener ends the loop without a rebind
        Watchdog watchdog(std::chrono::seconds(20), "select error after stop");
        LogWaiter logs;
        std::atomic<bool> hold_select{false};
        Gate in_select;
        Gate release_select;
        alpacahttp::Server::SystemCalls calls;
        calls.select = [&](int fd, fd_set* read_fds, fd_set* write_fds, fd_set* except_fds, timeval* timeout) {
            if (hold_select.exchange(false)) {
                in_select.open();
                EXPECT(release_select.wait());
                errno = EBADF;
                return -1;
            }
            return alpacahttp::util::socket_select(fd, read_fds, write_fds, except_fds, timeout);
        };
        alpacahttp::Server closing_server(lifecycle_config("TestServerSelectAfterStop"), calls);
        closing_server.start_async();
        EXPECT(logs.wait_listening_port(1) != 0);
        hold_select = true;
        EXPECT(in_select.wait());
        {
            // stop() has closed the listener once it joins the server thread.
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    if (std::strcmp(context, "join_server_thread") == 0) {
                        release_select.open();
                    }
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });
            closing_server.stop();
        }
        EXPECT(logs.count("Server stopped") == 1);
        EXPECT(logs.count("rebinding") == 0);
    }

    {
        // case: a failed accept is logged and the server keeps accepting
        Watchdog watchdog(std::chrono::seconds(20), "failed accept");
        LogWaiter logs;
        std::atomic<bool> fail_accept{false};
        alpacahttp::Server::SystemCalls calls;
        calls.accept = [&](int fd, sockaddr* address, socklen_t* length) {
            if (fail_accept.exchange(false)) {
                errno = ECONNABORTED;
                return -1;
            }
            return ::accept(fd, address, length);
        };
        alpacahttp::Server abort_server(lifecycle_config("TestServerAcceptAborted"), calls);
        abort_server.start_async();
        const std::uint16_t abort_port = logs.wait_listening_port(1);
        EXPECT(abort_port != 0);
        if (abort_port != 0) {
            fail_accept = true;
            // The failed accept leaves the client in the backlog; the next
            // accept takes it.
            EXPECT(is_ok(request_once(abort_port, kApiVersionsRequest)));
            EXPECT(logs.count("Failed to accept connection: Software caused connection abort") == 1);
            EXPECT(abort_server.is_running());
        }
    }

    {
        // case: an accept that finds no free descriptor is waited out and logged once
        Watchdog watchdog(std::chrono::seconds(20), "accept without free descriptors");
        LogWaiter logs;
        SleepLog sleeps;
        std::atomic<int> shortages{0};
        alpacahttp::Server::SystemCalls calls;
        calls.sleep_for = [&sleeps](std::chrono::milliseconds duration) { sleeps.record(duration); };
        calls.accept = [&](int fd, sockaddr* address, socklen_t* length) {
            const int left = shortages.load();
            if (left > 0) {
                shortages = left - 1;
                constexpr int kErrors[] = {EMFILE, ENFILE, ENOBUFS, ENOMEM};
                errno = kErrors[left % 4];
                return -1;
            }
            return ::accept(fd, address, length);
        };
        alpacahttp::Server short_server(lifecycle_config("TestServerAcceptShortage"), calls);
        short_server.start_async();
        const std::uint16_t short_port = logs.wait_listening_port(1);
        EXPECT(short_port != 0);
        if (short_port != 0) {
            shortages = 20;
            EXPECT(is_ok(request_once(short_port, kApiVersionsRequest)));
            EXPECT(sleeps.count(std::chrono::milliseconds(100)) == 20);
            EXPECT(logs.count("new clients wait until descriptors or memory are free") == 1);
            EXPECT(logs.count("Failed to accept connection: ") == 1);
        }
    }

    {
        // case: a connection whose socket timeouts cannot be set is dropped unanswered
        Watchdog watchdog(std::chrono::seconds(20), "socket timeouts not set");
        LogWaiter logs;
        std::atomic<bool> fail_timeouts{false};
        alpacahttp::Server::SystemCalls calls;
        calls.set_timeouts = [&](int fd, int seconds) {
            if (fail_timeouts.exchange(false)) {
                errno = ENOPROTOOPT;
                return false;
            }
            return alpacahttp::util::socket_set_timeouts(fd, seconds);
        };
        alpacahttp::Server drop_server(lifecycle_config("TestServerTimeoutsFail"), calls);
        drop_server.start_async();
        const std::uint16_t drop_port = logs.wait_listening_port(1);
        EXPECT(drop_port != 0);
        if (drop_port != 0) {
            fail_timeouts = true;
            EXPECT(request_once(drop_port, kApiVersionsRequest).empty());
            EXPECT(logs.count("Dropping connection, failed to set socket timeouts: Protocol not available") == 1);
            EXPECT(is_ok(request_once(drop_port, kApiVersionsRequest)));
        }
    }

    {
        // case: a host that cannot clear IPV6_V6ONLY gets an IPv4 listener
        Watchdog watchdog(std::chrono::seconds(20), "IPv4 fallback listener");
        LogWaiter logs;
        alpacahttp::Server::SystemCalls calls;
        calls.setsockopt = [](int fd, int level, int name, const void* value, socklen_t length) {
            if (level == IPPROTO_IPV6 && name == IPV6_V6ONLY) {
                errno = ENOPROTOOPT;
                return -1;
            }
            return ::setsockopt(fd, level, name, value, length);
        };
        alpacahttp::Server v4_server(lifecycle_config("TestServerIpv4Only"), calls);
        v4_server.start_async();
        const std::uint16_t v4_port = logs.wait_listening_port(1);
        EXPECT(v4_port != 0);
        if (v4_port != 0) {
            EXPECT(logs.count("IPV6_V6ONLY could not be cleared") == 1);
            sockaddr_storage bound{};
            socklen_t bound_length = sizeof(bound);
            EXPECT(::getsockname(v4_server.listener_fd_for_test(), reinterpret_cast<sockaddr*>(&bound),
                                 &bound_length) == 0);
            EXPECT(bound.ss_family == AF_INET);
            EXPECT(v4_server.bound_port() == v4_port);
            EXPECT(is_ok(request_once(v4_port, kApiVersionsRequest)));
        }
    }

    {
        // case: a host with no sockets at all fails the start without touching descriptor -1
        Watchdog watchdog(std::chrono::seconds(20), "no sockets");
        LogWaiter logs;
        std::atomic<int> calls_on_bad_fd{0};
        alpacahttp::Server::SystemCalls calls;
        calls.socket = [](int, int, int) {
            errno = EMFILE;
            return -1;
        };
        calls.setsockopt = [&](int fd, int level, int name, const void* value, socklen_t length) {
            calls_on_bad_fd += fd < 0 ? 1 : 0;
            return ::setsockopt(fd, level, name, value, length);
        };
        calls.bind = [&](int fd, const sockaddr* address, socklen_t length) {
            calls_on_bad_fd += fd < 0 ? 1 : 0;
            return ::bind(fd, address, length);
        };
        alpacahttp::Server none_server(lifecycle_config("TestServerNoSockets"), calls);
        none_server.start_async();
        EXPECT(logs.wait_for_count("Failed to bind HTTP listener to port 0", 1));
        none_server.stop();  // reaps the thread that returned early
        EXPECT(!none_server.is_running());
        EXPECT(calls_on_bad_fd.load() == 0);
    }

    {
        // case: a listener whose port cannot be read back fails the start
        Watchdog watchdog(std::chrono::seconds(20), "port readback fails");
        LogWaiter logs;
        alpacahttp::Server::SystemCalls calls;
        // A failed call that still wrote an address: the port must come from
        // the return value, not from whatever is in the buffer.
        calls.getsockname = [](int, sockaddr* address, socklen_t* length) {
            sockaddr_in6 stale{};
            stale.sin6_family = AF_INET6;
            stale.sin6_port = htons(4242);
            std::memcpy(address, &stale, std::min<std::size_t>(*length, sizeof(stale)));
            errno = ENOBUFS;
            return -1;
        };
        alpacahttp::Server blind_server(lifecycle_config("TestServerPortUnread"), calls);
        blind_server.start_async();
        EXPECT(logs.wait_for_count("Failed to read back the ephemeral HTTP port the listener bound", 1));
        blind_server.stop();
        EXPECT(!blind_server.is_running());
        EXPECT(logs.count("Server listening on port") == 0);
    }

    {
        // case: a listener that reports an unknown address family fails the start
        Watchdog watchdog(std::chrono::seconds(20), "unknown listener family");
        LogWaiter logs;
        alpacahttp::Server::SystemCalls calls;
        calls.getsockname = [](int, sockaddr* address, socklen_t* length) {
            sockaddr_storage odd{};
            odd.ss_family = AF_UNIX;
            std::memcpy(address, &odd, std::min<std::size_t>(*length, sizeof(odd)));
            return 0;
        };
        alpacahttp::Server odd_server(lifecycle_config("TestServerOddFamily"), calls);
        odd_server.start_async();
        EXPECT(logs.wait_for_count("Failed to read back the ephemeral HTTP port the listener bound", 1));
        odd_server.stop();
        EXPECT(!odd_server.is_running());
        EXPECT(logs.count("Server listening on port") == 0);
    }

    {
        // case: an IPv6 client is named by its IPv6 address
        Watchdog watchdog(std::chrono::seconds(20), "IPv6 peer address");
        LogWaiter logs;
        alpacahttp::Config v6_config = lifecycle_config("TestServerIpv6Peer");
        v6_config.set_max_connections_per_ip(1);
        alpacahttp::Server v6_server(v6_config);
        v6_server.start_async();
        const std::uint16_t v6_port = logs.wait_listening_port(1);
        EXPECT(v6_port != 0);
        if (v6_port != 0) {
            auto connect_v6 = [v6_port] {
                const int fd = ::socket(AF_INET6, SOCK_STREAM, 0);
                EXPECT(fd >= 0);
                sockaddr_in6 address{};
                address.sin6_family = AF_INET6;
                address.sin6_port = htons(v6_port);
                address.sin6_addr = in6addr_loopback;
                EXPECT(::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
                return fd;
            };
            // The first holds the address's one slot; the second is refused,
            // and the refusal names the address.
            const int held = connect_v6();
            std::string carry;
            send_all(held, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\n\r\n");
            EXPECT(is_ok(read_one_response(held, carry)));
            const int refused = connect_v6();
            EXPECT(logs.wait_for_count(
                "open connections per address (http.max_connections_per_ip) or 4 per IPv6 /64 network, the latest "
                "from ::1",
                1));
            ::close(refused);
            ::close(held);
        }
    }

    {
        // case: one IPv6 network cannot pass the connection cap by changing its address
        Watchdog watchdog(std::chrono::seconds(20), "connection cap per IPv6 network");
        LogWaiter logs;
        FakeIpv6Peers peers;
        alpacahttp::Server::SystemCalls calls;
        calls.accept = [&peers](int fd, sockaddr* address, socklen_t* length) {
            return peers.accept(fd, address, length);
        };
        alpacahttp::Config v6_config = lifecycle_config("TestServerIpv6Network");
        v6_config.set_max_connections_per_ip(2);  // so 8 for one /64
        alpacahttp::Server v6_server(v6_config, calls);
        v6_server.start_async();
        const std::uint16_t v6_port = logs.wait_listening_port(1);
        EXPECT(v6_port != 0);
        const std::string keep_alive_get = "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\n\r\n";
        std::vector<int> held;
        for (int i = 0; i < 8; ++i) {
            held.push_back(connect_local(v6_port));
            std::string carry;
            send_all(held.back(), keep_alive_get);
            EXPECT(is_ok(read_one_response(held.back(), carry)));
        }
        const int refused = connect_local(v6_port);
        EXPECT(peer_closed(refused, 2000));
        ::close(refused);
        EXPECT(logs.wait_for_count("8 per IPv6 /64 network, the latest from 2001:db8::9", 1));
        // Another network is served, and closing one frees a place.
        peers.use_network(1);
        EXPECT(is_ok(request_once(v6_port, kApiVersionsRequest)));
        peers.use_network(0);
        ::close(held.back());
        held.pop_back();
        bool served_again = false;
        for (int i = 0; i < 100 && !served_again; ++i) {
            const int again = connect_local(v6_port);
            // A refused connection can reset this send, so it is not checked.
            (void)::send(again, kApiVersionsRequest, std::strlen(kApiVersionsRequest), MSG_NOSIGNAL);
            std::string carry;
            served_again = is_ok(read_one_response(again, carry));
            ::close(again);
            if (!served_again) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        }
        EXPECT(served_again);
        for (const int fd : held) {
            ::close(fd);
        }
    }

    {
        // case: one IPv6 network cannot hold every worker by changing its address
        Watchdog watchdog(std::chrono::seconds(20), "worker share per IPv6 network");
        LogWaiter logs;
        HeldRefusals held;
        FakeIpv6Peers peers;
        alpacahttp::Server::SystemCalls calls;
        calls.accept = [&peers](int fd, sockaddr* address, socklen_t* length) {
            return peers.accept(fd, address, length);
        };
        alpacahttp::Config v6_config = lifecycle_config("TestServerIpv6Share");
        v6_config.set_thread_pool_size(4);  // so 3 for one /64
        alpacahttp::Server v6_server(v6_config, calls);
        v6_server.start_async();
        const std::uint16_t v6_port = logs.wait_listening_port(1);
        EXPECT(v6_port != 0);
        timeval five_seconds{};
        five_seconds.tv_sec = 5;
        std::vector<int> slow;
        for (int i = 0; i < 5; ++i) {
            slow.push_back(connect_local(v6_port));
            EXPECT(setsockopt(slow.back(), SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            send_all(slow.back(), kRefusedRequest);
        }
        EXPECT(logs.wait_for_count("Started 4 worker threads", 1));
        peers.wait_accepted(5);
        peers.use_network(1);
        for (int i = 0; i < 5; ++i) {
            const int other = connect_local(v6_port);
            EXPECT(setsockopt(other, SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            send_all(other, kApiVersionsRequest);
            std::string carry;
            EXPECT(is_ok(read_one_response(other, carry)));
            ::close(other);
        }
        EXPECT(held.wait_held(3));
        held.release();
        for (const int fd : slow) {
            std::string carry;
            EXPECT(read_one_response(fd, carry).rfind("HTTP/1.1 400 ", 0) == 0);
            ::close(fd);
        }
    }

    {
        // case: a server without its wake pipe refuses to start and closes its listener
        Watchdog watchdog(std::chrono::seconds(20), "no wake pipe");
        LogWaiter logs;
        alpacahttp::Server::SystemCalls calls;
        calls.pipe = [](int*) {
            errno = EMFILE;
            return -1;
        };
        alpacahttp::Server pipeless_server(lifecycle_config("TestServerNoWakePipe"), calls);
        EXPECT(logs.count("Failed to create reactor wake pipe: Too many open files") == 1);
        pipeless_server.start_async();
        const std::uint16_t pipeless_port = logs.wait_listening_port(1);
        EXPECT(pipeless_port != 0);
        EXPECT(logs.wait_for_count("Reactor wake pipe unavailable; cannot start HTTP server", 1));
        pipeless_server.stop();
        EXPECT(!pipeless_server.is_running());
        EXPECT(connect_local(pipeless_port) < 0);  // the listener was closed, not left in the backlog
    }

    {
        // case: a stop that lands before the spawn phase closes the new listener and spawns nothing
        Watchdog watchdog(std::chrono::seconds(20), "stop before the spawn phase");
        LogWaiter logs;
        Gate in_listen;
        Gate release_listen;
        alpacahttp::Server::SystemCalls calls;
        calls.listen = [&](int fd, int backlog) {
            in_listen.open();
            EXPECT(release_listen.wait());
            return ::listen(fd, backlog);
        };
        alpacahttp::Server early_server(lifecycle_config("TestServerStopBeforeSpawn"), calls);
        early_server.start_async();
        EXPECT(in_listen.wait());
        {
            // The listener is made only once stop() has cleared running_ and
            // is joining the server thread.
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    if (std::strcmp(context, "join_server_thread") == 0) {
                        release_listen.open();
                    }
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });
            early_server.stop();
        }
        const std::uint16_t early_port = logs.wait_listening_port(1);
        EXPECT(early_port != 0);
        EXPECT(logs.count("worker threads for concurrent request handling") == 0);
        EXPECT(!early_server.is_running());
        EXPECT(connect_local(early_port) < 0);
    }

    for (const bool has_pipe : {true, false}) {
        // case: a start that ends after stop() has closed its listener closes no descriptor again (#3371)
        Watchdog watchdog(std::chrono::seconds(20), "stop closes the listener before the start ends");
        Gate in_listen;
        Gate release_listen;
        Gate stop_closed_listener;
        std::atomic<alpacahttp::Server*> starting{nullptr};
        std::atomic<int> listener{-1};
        LogWaiter logs([&](std::string_view line) {
            // stop() is past its running_ check: let the start publish its listener before stop() takes it.
            if (line.find("Stopping HTTP server...") != std::string_view::npos) {
                release_listen.open();
                EXPECT(wait_for_bound_port(*starting.load(), 10000) != 0);
            }
            // The start has published its listener, and goes on once stop() has closed it.
            if (line.find("Server listening on port ") != std::string_view::npos) EXPECT(stop_closed_listener.wait());
        });
        alpacahttp::Server::SystemCalls calls;
        if (!has_pipe) {
            calls.pipe = [](int*) {
                errno = EMFILE;
                return -1;
            };
        }
        calls.listen = [&](int fd, int backlog) {
            listener = fd;
            in_listen.open();
            EXPECT(release_listen.wait());
            return ::listen(fd, backlog);
        };
        alpacahttp::Server late_server(lifecycle_config("TestServerStopTakesListener"), calls);
        starting = &late_server;
        late_server.start_async();
        EXPECT(in_listen.wait());
        const int null_fd = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
        EXPECT(null_fd >= 0);
        {
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    if (std::strcmp(context, "join_server_thread") == 0) {
                        // Another part of the process gets the number that stop() has just closed.
                        EXPECT(::fcntl(listener.load(), F_GETFD) == -1);
                        EXPECT(::dup2(null_fd, listener.load()) == listener.load());
                        stop_closed_listener.open();
                    }
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });
            late_server.stop();
        }
        EXPECT(::fcntl(listener.load(), F_GETFD) != -1);  // the start did not close it
        EXPECT(logs.count("worker threads for concurrent request handling") == 0);
        EXPECT(!late_server.is_running());
        ::close(listener.load());
        ::close(null_fd);
    }

    {
        // case: a stop without a wake pipe never writes to descriptor -1
        Watchdog watchdog(std::chrono::seconds(20), "stop without a wake pipe");
        LogWaiter logs;
        Gate in_listen;
        Gate release_listen;
        std::atomic<int> bad_writes{0};
        alpacahttp::Server::SystemCalls calls;
        calls.pipe = [](int*) {
            errno = EMFILE;
            return -1;
        };
        calls.listen = [&](int fd, int backlog) {
            in_listen.open();
            EXPECT(release_listen.wait());
            return ::listen(fd, backlog);
        };
        calls.write = [&](int fd, const void* data, std::size_t size) {
            bad_writes += fd < 0 ? 1 : 0;
            return ::write(fd, data, size);
        };
        alpacahttp::Server pipeless_server(lifecycle_config("TestServerStopNoWakePipe"), calls);
        pipeless_server.start_async();
        EXPECT(in_listen.wait());
        {
            // running_ is still set when stop() wakes the reactor, so it takes
            // the full path, wake included, with no pipe to wake through.
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    if (std::strcmp(context, "join_server_thread") == 0) {
                        release_listen.open();
                    }
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });
            pipeless_server.stop();
        }
        EXPECT(logs.count("Stopping HTTP server...") == 1);
        EXPECT(logs.count("Reactor wake pipe unavailable; cannot start HTTP server") == 1);
        EXPECT(bad_writes.load() == 0);
    }

    {
        // case: a client accepted after stop() stopped the reactor is closed gracefully, never parked
        // stop() stops the reactor before it closes the listener, so the accept
        // loop can still take a client in between. Until this case the only
        // test that did was the restart-keeps-running block above, when its
        // retry connect happened to land in that window (CI run 48703108022).
        // The accept seam holds the accepted client until stop()'s reactor
        // wake, which comes after reactor_accepting_ is cleared.
        Watchdog watchdog(std::chrono::seconds(20), "accept after the reactor stopped");
        LogWaiter logs;
        Gate accepted;
        Gate reactor_stopped;
        std::atomic<bool> hold_accept{false};
        std::atomic<bool> stopping{false};
        alpacahttp::Server::SystemCalls calls;
        calls.accept = [&](int fd, sockaddr* address, socklen_t* length) {
            const int client = ::accept(fd, address, length);
            if (client >= 0 && hold_accept.exchange(false)) {
                accepted.open();
                EXPECT(reactor_stopped.wait());
            }
            return client;
        };
        calls.write = [&](int fd, const void* data, std::size_t size) {
            if (stopping.load()) {
                reactor_stopped.open();
            }
            return ::write(fd, data, size);
        };
        alpacahttp::Server late_server(lifecycle_config("TestServerAcceptAfterReactorStop"), calls);
        late_server.start_async();
        const std::uint16_t late_port = logs.wait_listening_port(1);
        EXPECT(late_port != 0);
        hold_accept = true;
        const int client = connect_local(late_port);
        EXPECT(client >= 0);
        // Unread request bytes: a plain close() would answer them with a reset.
        send_all(client, kGet11);
        EXPECT(accepted.wait());
        stopping = true;
        late_server.stop();
        EXPECT(!late_server.is_running());
        // EOF: no response, no reset, and not left parked with no reactor to close it.
        EXPECT(peer_closed(client, 5000));
        ::close(client);
    }

    {
        // case: a header block past the cap with no terminator yet is answered 431
        Watchdog watchdog(std::chrono::seconds(20), "431 before the terminator");
        LogWaiter logs;
        alpacahttp::Server frame_server(lifecycle_config("TestServerHeaderCap"));
        frame_server.start_async();
        const std::uint16_t frame_port = logs.wait_listening_port(1);
        EXPECT(frame_port != 0);
        std::string request = "GET / HTTP/1.1\r\nX-Pad: ";
        request.append(kMaxHeaderBytes + 1000, 'a');  // no \r\n\r\n: the server must not wait for one
        const int fd = connect_local(frame_port);
        EXPECT(fd >= 0);
        send_all(fd, request);
        std::string carry;
        const std::string response = read_one_response(fd, carry);
        EXPECT(response.rfind("HTTP/1.1 431 ", 0) == 0);
        ::close(fd);
    }

    {
        // case: header bytes that go on past the header deadline are answered 408
        Watchdog watchdog(std::chrono::seconds(20), "header bytes past the header deadline");
        LogWaiter logs;
        ManualClock clock;
        std::atomic<int> receives{0};
        Gate begun;
        alpacahttp::Server::SystemCalls calls;
        calls.now = [&clock] { return clock.now(); };
        calls.recv = [&](int fd, char* buffer, int length) {
            const int received = alpacahttp::util::socket_recv_nowait(fd, buffer, length);
            const int count = ++receives;
            if (count == 2) {
                clock.advance(std::chrono::seconds(11));  // past the 10 s header bound
            }
            return received;
        };
        calls.poll = [&](pollfd* fds, nfds_t count, int timeout) {
            if (receives.load() == 1) {
                begun.open();  // the first bytes are in and their deadline is set
            }
            return ::poll(fds, count, timeout);
        };
        alpacahttp::Server slow_server(lifecycle_config("TestServerLateHeaders"), calls);
        slow_server.start_async();
        const std::uint16_t slow_port = logs.wait_listening_port(1);
        EXPECT(slow_port != 0);
        if (slow_port != 0) {
            const int fd = connect_local(slow_port);
            EXPECT(fd >= 0);
            send_all(fd, "GET /management/apiversions HTTP/1.1\r\n");
            EXPECT(begun.wait());
            send_all(fd, "Host: localhost\r\n");
            std::string carry;
            const std::string response = read_one_response(fd, carry);
            EXPECT(response.rfind("HTTP/1.1 408 ", 0) == 0);
            EXPECT(response.find("\r\n\r\nRequest headers took too long to arrive") != std::string::npos);
            ::close(fd);
        }
    }

    {
        // case: body bytes that go on past the body deadline are answered 408
        Watchdog watchdog(std::chrono::seconds(20), "body bytes past the body deadline");
        LogWaiter logs;
        ManualClock clock;
        std::atomic<int> receives{0};
        Gate begun;
        alpacahttp::Server::SystemCalls calls;
        calls.now = [&clock] { return clock.now(); };
        calls.recv = [&](int fd, char* buffer, int length) {
            const int received = alpacahttp::util::socket_recv_nowait(fd, buffer, length);
            const int count = ++receives;
            if (count == 2) {
                clock.advance(std::chrono::seconds(31));  // past the 30 s body bound
            }
            return received;
        };
        calls.poll = [&](pollfd* fds, nfds_t count, int timeout) {
            if (receives.load() == 1) {
                begun.open();
            }
            return ::poll(fds, count, timeout);
        };
        alpacahttp::Server slow_server(lifecycle_config("TestServerLateBody"), calls);
        slow_server.start_async();
        const std::uint16_t slow_port = logs.wait_listening_port(1);
        EXPECT(slow_port != 0);
        if (slow_port != 0) {
            const int fd = connect_local(slow_port);
            EXPECT(fd >= 0);
            send_all(fd, "PUT /management/apiversions HTTP/1.1\r\nHost: localhost\r\nContent-Length: 5\r\n\r\n");
            EXPECT(begun.wait());
            send_all(fd, "hell");
            std::string carry;
            const std::string response = read_one_response(fd, carry);
            EXPECT(response.rfind("HTTP/1.1 408 ", 0) == 0);
            EXPECT(response.find("\r\n\r\nRequest body took too long to arrive") != std::string::npos);
            ::close(fd);
        }
    }

    // The acceptance check for slow clients: a connection reaches a worker only
    // once its whole request has arrived, so 300 that never finish one, from one
    // address or from ten, leave every worker free. The default pool, caps and
    // deadlines.
    for (const int hosts : {1, 10}) {
        for (const char* unfinished :
             {"GET /management/apiversions HTTP/1.1\r\nHost: x\r\n",
              "PUT /management/apiversions HTTP/1.1\r\nHost: x\r\nContent-Length: 10\r\n\r\nabc"}) {
            // case: 300 connections that never finish a request leave the workers to others
            Watchdog watchdog(std::chrono::seconds(60), "300 unfinished requests");
            LogWaiter logs;
            alpacahttp::Server crowd_server(lifecycle_config("TestServerUnfinishedCrowd"));
            crowd_server.start_async();
            const std::uint16_t crowd_port = logs.wait_listening_port(1);
            EXPECT(crowd_port != 0);
            std::vector<int> crowd;
            for (int i = 0; i < 300; ++i) {
                const std::string source = "127.0.0." + std::to_string(2 + i % hosts);
                crowd.push_back(connect_from(source.c_str(), crowd_port));
                EXPECT(crowd.back() >= 0);
                // Refused at the address cap: the send may fail.
                (void)::send(crowd.back(), unfinished, std::strlen(unfinished), MSG_NOSIGNAL);
            }
            // Well before the 10 s header deadline can free anything.
            const auto started = std::chrono::steady_clock::now();
            for (int i = 0; i < 5; ++i) {
                EXPECT(is_ok(request_once(crowd_port, kApiVersionsRequest)));
            }
            EXPECT(std::chrono::steady_clock::now() - started < std::chrono::seconds(5));
            // They still wait: each address holds its 32 connections, unanswered.
            int waiting = 0;
            for (const int fd : crowd) {
                pollfd quiet{fd, POLLIN, 0};
                waiting += ::poll(&quiet, 1, 0) == 0 ? 1 : 0;
                ::close(fd);
            }
            EXPECT(waiting == std::min(300, 32 * hosts));
        }
    }

    {
        // case: requests are served before the slow clients that expired together
        Watchdog watchdog(std::chrono::seconds(60), "expired crowd");
        LogWaiter logs;
        ManualClock clock;
        std::atomic<int> receives{0};
        alpacahttp::Server::SystemCalls calls;
        calls.now = [&clock] { return clock.now(); };
        calls.recv = [&](int fd, char* buffer, int length) {
            ++receives;
            return alpacahttp::util::socket_recv_nowait(fd, buffer, length);
        };
        alpacahttp::Config crowd_config = lifecycle_config("TestServerExpiredCrowd");
        crowd_config.set_thread_pool_size(1);
        alpacahttp::Server crowd_server(crowd_config, calls);
        crowd_server.start_async();
        const std::uint16_t crowd_port = logs.wait_listening_port(1);
        EXPECT(crowd_port != 0);
        std::vector<int> crowd;
        for (int i = 0; i < 30; ++i) {
            crowd.push_back(connect_from("127.0.0.2", crowd_port));
            EXPECT(crowd.back() >= 0);
            send_all(crowd.back(), "GET / HTTP/1.1\r\n");
        }
        for (int i = 0; i < 1000 && receives.load() < 30; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        EXPECT(receives.load() == 30);
        // All 30 expire at once. The one worker drains each for 100 ms, as no
        // peer closes, so the request below would wait 3 s for its turn.
        clock.advance(std::chrono::seconds(11));
        std::string carry;
        EXPECT(read_one_response(crowd.front(), carry).rfind("HTTP/1.1 408 ", 0) == 0);
        const auto started = std::chrono::steady_clock::now();
        EXPECT(is_ok(request_once(crowd_port, kApiVersionsRequest)));
        EXPECT(std::chrono::steady_clock::now() - started < std::chrono::milliseconds(1500));
        for (const int fd : crowd) {
            ::close(fd);
        }
    }

    {
        // case: large requests past the memory limit get 503 and small ones are still served
        Watchdog watchdog(std::chrono::seconds(60), "memory of collected requests");
        LogWaiter logs;
        alpacahttp::Server memory_server(lifecycle_config("TestServerCollectedLimit"));
        memory_server.set_collected_limit_for_test(std::size_t{150} * 1024);
        memory_server.start_async();
        const std::uint16_t memory_port = logs.wait_listening_port(1);
        EXPECT(memory_port != 0);
        const std::string large_head =
            "PUT /management/apiversions HTTP/1.1\r\nHost: localhost\r\nContent-Length: 65536\r\n\r\n";
        // One large request alone fits, and gives its memory back.
        for (int i = 0; i < 5; ++i) {
            EXPECT(request_once(memory_port, large_head + std::string(65536, 'a')).rfind("HTTP/1.1 400 ", 0) == 0);
        }
        timeval five_seconds{};
        five_seconds.tv_sec = 5;
        std::vector<int> large;
        for (int i = 0; i < 6; ++i) {
            large.push_back(connect_from("127.0.0.2", memory_port));
            EXPECT(setsockopt(large.back(), SOL_SOCKET, SO_RCVTIMEO, &five_seconds, sizeof(five_seconds)) == 0);
            send_all(large.back(), large_head + std::string(65535, 'a'));  // one byte short
        }
        EXPECT(is_ok(request_once(memory_port, kApiVersionsRequest)));
        int refused = 0;
        for (const int fd : large) {
            // A refused one is answered now, the others once they are complete.
            (void)::send(fd, "a", 1, MSG_NOSIGNAL);
            std::string carry;
            const std::string answer = read_one_response(fd, carry);
            if (answer.rfind("HTTP/1.1 503 ", 0) == 0) {
                ++refused;
            } else {
                EXPECT(answer.rfind("HTTP/1.1 400 ", 0) == 0);
            }
            ::close(fd);
        }
        EXPECT(refused >= 1);
        EXPECT(refused <= 5);
        // Everything given back: a large one fits again.
        EXPECT(request_once(memory_port, large_head + std::string(65536, 'a')).rfind("HTTP/1.1 400 ", 0) == 0);
    }

    {
        // case: a recv with nothing to read leaves the connection waiting
        Watchdog watchdog(std::chrono::seconds(20), "recv with nothing to read");
        LogWaiter logs;
        std::atomic<int> failures{0};
        alpacahttp::Server::SystemCalls calls;
        calls.recv = [&](int fd, char* buffer, int length) {
            const int failure = ++failures;
            if (failure <= 2) {
                errno = failure == 1 ? EAGAIN : EINTR;
                return -1;
            }
            return alpacahttp::util::socket_recv_nowait(fd, buffer, length);
        };
        alpacahttp::Server again_server(lifecycle_config("TestServerRecvAgain"), calls);
        again_server.start_async();
        const std::uint16_t again_port = logs.wait_listening_port(1);
        EXPECT(again_port != 0);
        EXPECT(is_ok(request_once(again_port, kApiVersionsRequest)));
        EXPECT(failures.load() >= 3);
    }

    {
        // case: a peer that closes mid-body gets no response
        Watchdog watchdog(std::chrono::seconds(20), "peer closes mid-body");
        LogWaiter logs;
        alpacahttp::Server frame_server(lifecycle_config("TestServerMidBodyClose"));
        frame_server.start_async();
        const std::uint16_t frame_port = logs.wait_listening_port(1);
        EXPECT(frame_port != 0);
        const int fd = connect_local(frame_port);
        EXPECT(fd >= 0);
        send_all(fd, "PUT /management/apiversions HTTP/1.1\r\nHost: localhost\r\nContent-Length: 10\r\n\r\nabc");
        EXPECT(::shutdown(fd, SHUT_WR) == 0);
        std::string carry;
        EXPECT(read_one_response(fd, carry).empty());
        ::close(fd);
    }

    {
        // case: two Content-Length headers are answered 400
        Watchdog watchdog(std::chrono::seconds(20), "duplicate Content-Length");
        LogWaiter logs;
        alpacahttp::Server frame_server(lifecycle_config("TestServerDuplicateLength"));
        frame_server.start_async();
        const std::uint16_t frame_port = logs.wait_listening_port(1);
        EXPECT(frame_port != 0);
        const std::string response = request_once(frame_port,
                                                  "PUT /management/apiversions HTTP/1.1\r\nHost: "
                                                  "localhost\r\nContent-Length: 2\r\nContent-Length: 2\r\n\r\nab");
        EXPECT(response.rfind("HTTP/1.1 400 ", 0) == 0);
        EXPECT(response.find("\r\n\r\nDuplicate Content-Length") != std::string::npos);
    }

    {
        // case: a Content-Length with trailing garbage is answered 400
        Watchdog watchdog(std::chrono::seconds(20), "Content-Length with trailing garbage");
        LogWaiter logs;
        alpacahttp::Server frame_server(lifecycle_config("TestServerLengthGarbage"));
        frame_server.start_async();
        const std::uint16_t frame_port = logs.wait_listening_port(1);
        EXPECT(frame_port != 0);
        const std::string response = request_once(
            frame_port, "PUT /management/apiversions HTTP/1.1\r\nHost: localhost\r\nContent-Length: 5x\r\n\r\nhello");
        EXPECT(response.rfind("HTTP/1.1 400 ", 0) == 0);
        EXPECT(response.find("\r\n\r\nInvalid Content-Length") != std::string::npos);
    }

    {
        // case: a close token after another Connection token closes the connection
        Watchdog watchdog(std::chrono::seconds(20), "Connection token list");
        LogWaiter logs;
        alpacahttp::Server frame_server(lifecycle_config("TestServerConnectionTokens"));
        frame_server.start_async();
        const std::uint16_t frame_port = logs.wait_listening_port(1);
        EXPECT(frame_port != 0);
        const int fd = connect_local(frame_port);
        EXPECT(fd >= 0);
        send_all(fd, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\nConnection: Upgrade, close\r\n\r\n");
        std::string carry;
        const std::string response = read_one_response(fd, carry);
        EXPECT(is_ok(response));
        EXPECT(response.find("Connection: close\r\n") != std::string::npos);
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    {
        // case: a handler's Keep-Alive header in another case keeps the connection open
        Watchdog watchdog(std::chrono::seconds(20), "handler Keep-Alive header");
        alpacahttp::detail::ScopedRoutedResponseHookForTest hook(
            [](alpacahttp::Response& response) { response.set_header("Connection", "Keep-Alive"); });
        LogWaiter logs;
        alpacahttp::Server frame_server(lifecycle_config("TestServerHandlerKeepAlive"));
        frame_server.start_async();
        const std::uint16_t frame_port = logs.wait_listening_port(1);
        EXPECT(frame_port != 0);
        const int fd = connect_local(frame_port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, kGet11);
        const std::string response = read_one_response(fd, carry);
        EXPECT(is_ok(response));
        EXPECT(response.find("Connection: keep-alive\r\n") != std::string::npos);
        EXPECT(!peer_closed(fd, 200));
        ::close(fd);
    }

    {
        // case: a handler's close header closes the connection
        Watchdog watchdog(std::chrono::seconds(20), "handler close header");
        alpacahttp::detail::ScopedRoutedResponseHookForTest hook(
            [](alpacahttp::Response& response) { response.set_header("Connection", "close"); });
        LogWaiter logs;
        alpacahttp::Server frame_server(lifecycle_config("TestServerHandlerClose"));
        frame_server.start_async();
        const std::uint16_t frame_port = logs.wait_listening_port(1);
        EXPECT(frame_port != 0);
        const int fd = connect_local(frame_port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, kGet11);
        const std::string response = read_one_response(fd, carry);
        EXPECT(is_ok(response));
        EXPECT(response.find("Connection: close\r\n") != std::string::npos);
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    {
        // case: a response with no Content-Length closes the connection
        Watchdog watchdog(std::chrono::seconds(20), "response with no Content-Length");
        alpacahttp::detail::ScopedRoutedResponseHookForTest hook([](alpacahttp::Response& response) {
            alpacahttp::Response bare;  // set_status only: no body, so no Content-Length header
            bare.set_status(204, "No Content");
            response = bare;
        });
        LogWaiter logs;
        alpacahttp::Server frame_server(lifecycle_config("TestServerNoContentLength"));
        frame_server.start_async();
        const std::uint16_t frame_port = logs.wait_listening_port(1);
        EXPECT(frame_port != 0);
        const int fd = connect_local(frame_port);
        EXPECT(fd >= 0);
        std::string carry;
        send_all(fd, kGet11);
        const std::string response = read_one_response(fd, carry);
        EXPECT(response.rfind("HTTP/1.1 204 ", 0) == 0);
        EXPECT(response.find("Connection: close\r\n") != std::string::npos);
        EXPECT(peer_closed(fd, 2000));
        ::close(fd);
    }

    {
        // case: a reactor poll interrupted by a signal is retried without a log
        Watchdog watchdog(std::chrono::seconds(20), "interrupted reactor poll");
        LogWaiter logs;
        std::atomic<std::thread::id> reactor{};
        std::atomic<bool> interrupt{false};
        Gate interrupted;
        alpacahttp::Server::SystemCalls calls;
        calls.poll = [&](pollfd* fds, nfds_t count, int timeout) {
            std::thread::id none{};
            reactor.compare_exchange_strong(none, std::this_thread::get_id());  // the first poll is the reactor's
            if (std::this_thread::get_id() == reactor.load() && interrupt.exchange(false)) {
                interrupted.open();
                errno = EINTR;
                return -1;
            }
            return ::poll(fds, count, timeout);
        };
        alpacahttp::Server eintr_server(lifecycle_config("TestServerReactorEintr"), calls);
        eintr_server.start_async();
        const std::uint16_t eintr_port = logs.wait_listening_port(1);
        EXPECT(eintr_port != 0);
        if (eintr_port != 0) {
            interrupt = true;
            // The connection wakes the reactor, so its next poll is the
            // interrupted one; the one after that finds the request.
            EXPECT(is_ok(request_once(eintr_port, kApiVersionsRequest)));
            EXPECT(interrupted.wait());
            EXPECT(logs.count("Reactor poll error") == 0);
        }
    }

    {
        // case: a reactor poll error is logged and waited out and the reactor keeps serving
        Watchdog watchdog(std::chrono::seconds(20), "reactor poll error");
        LogWaiter logs;
        SleepLog sleeps;
        std::atomic<std::thread::id> reactor{};
        std::atomic<bool> fail{false};
        alpacahttp::Server::SystemCalls calls;
        calls.poll = [&](pollfd* fds, nfds_t count, int timeout) {
            std::thread::id none{};
            reactor.compare_exchange_strong(none, std::this_thread::get_id());
            if (std::this_thread::get_id() == reactor.load() && fail.exchange(false)) {
                errno = EIO;
                return -1;
            }
            return ::poll(fds, count, timeout);
        };
        calls.sleep_for = [&sleeps](std::chrono::milliseconds duration) { sleeps.record(duration); };
        alpacahttp::Server eio_server(lifecycle_config("TestServerReactorEio"), calls);
        eio_server.start_async();
        const std::uint16_t eio_port = logs.wait_listening_port(1);
        EXPECT(eio_port != 0);
        if (eio_port != 0) {
            fail = true;
            EXPECT(is_ok(request_once(eio_port, kApiVersionsRequest)));
            EXPECT(logs.wait_for_count("Reactor poll error: Input/output error", 1));
            // One 50 ms pause so a persistent error cannot spin the reactor.
            EXPECT(sleeps.count(std::chrono::milliseconds(50)) == 1);
        }
    }

    {
        // case: a reactor poll that times out leaves an idle connection parked and the worker free
        Watchdog watchdog(std::chrono::seconds(20), "reactor poll timeout");
        LogWaiter logs;
        std::atomic<bool> time_out{false};
        Gate timed_out;
        alpacahttp::Server::SystemCalls calls;
        calls.poll = [&](pollfd* fds, nfds_t count, int timeout) {
            // Only the reactor polls a set of two: the wake pipe and the silent client.
            if (count > 1 && time_out.exchange(false)) {
                timed_out.open();
                return 0;
            }
            return ::poll(fds, count, timeout);
        };
        alpacahttp::Config timeout_config = lifecycle_config("TestServerReactorTimeout");
        timeout_config.set_thread_pool_size(1);
        alpacahttp::Server timeout_server(timeout_config, calls);
        timeout_server.start_async();
        const std::uint16_t timeout_port = logs.wait_listening_port(1);
        EXPECT(timeout_port != 0);
        if (timeout_port != 0) {
            time_out = true;
            const int silent = connect_local(timeout_port);
            EXPECT(silent >= 0);
            EXPECT(timed_out.wait());
            // The only worker is not waiting on the silent client.
            EXPECT(is_ok(request_once(timeout_port, kApiVersionsRequest)));
            std::string carry;
            send_all(silent, kApiVersionsRequest);
            EXPECT(is_ok(read_one_response(silent, carry)));
            ::close(silent);
        }
    }

    {
        // case: refusals over the per-address cap are logged once a minute with their count
        Watchdog watchdog(std::chrono::seconds(20), "refusal log interval");
        LogWaiter logs;
        ManualClock clock;
        clock.advance(std::chrono::minutes(1));  // the first refusal logs even on a host that has just booted
        std::atomic<std::thread::id> accept_thread{};
        std::atomic<int> passes{0};
        alpacahttp::Server::SystemCalls calls;
        calls.select = [&](alpacahttp::util::SocketHandle fd, fd_set* reads, fd_set* writes, fd_set* errors,
                           timeval* timeout) {
            accept_thread = std::this_thread::get_id();
            ++passes;
            return alpacahttp::util::socket_select(fd, reads, writes, errors, timeout);
        };
        // Only the accept loop's clock is moved: the held connection must not expire on the reactor.
        calls.now = [&] {
            return std::this_thread::get_id() == accept_thread.load() ? clock.now() : std::chrono::steady_clock::now();
        };
        alpacahttp::Config refusal_config = lifecycle_config("TestServerRefusalLog");
        refusal_config.set_max_connections_per_ip(1);
        alpacahttp::Server refusal_server(refusal_config, calls);
        refusal_server.start_async();
        const std::uint16_t refusal_port = logs.wait_listening_port(1);
        EXPECT(refusal_port != 0);
        if (refusal_port != 0) {
            const int held = connect_local(refusal_port);
            EXPECT(held >= 0);
            std::string carry;
            send_all(held, kGet11);
            EXPECT(is_ok(read_one_response(held, carry)));  // counted against the cap of 1
            const auto refused_once = [&] {
                const int refused = connect_local(refusal_port);
                EXPECT(refused >= 0);
                EXPECT(peer_closed(refused, 5000));
                ::close(refused);
                // The next select() follows this refusal's log check.
                for (const int seen = passes.load(); passes.load() == seen;) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            };
            refused_once();
            EXPECT(logs.count("Refused 1 connection(s)") == 1);
            refused_once();
            EXPECT(logs.count("Refused ") == 1);  // inside the minute: counted, not logged
            clock.advance(std::chrono::minutes(1));
            refused_once();
            EXPECT(logs.count("Refused 2 connection(s)") == 1);
            ::close(held);
        }
    }

    {
        // case: a connection idle past its deadline is closed without a response
        Watchdog watchdog(std::chrono::seconds(20), "idle connection expiry");
        LogWaiter logs;
        ManualClock clock;
        std::atomic<bool> watch_park{false};
        Gate parked;
        alpacahttp::Server::SystemCalls calls;
        calls.now = [&clock] { return clock.now(); };
        calls.write = [&](int fd, const void* data, std::size_t size) {
            const ssize_t written = ::write(fd, data, size);
            if (watch_park.exchange(false)) {
                parked.open();  // the wake after the accept loop parked the connection
            }
            return written;
        };
        alpacahttp::Server idle_server(lifecycle_config("TestServerIdleExpiry"), calls);
        idle_server.start_async();
        const std::uint16_t idle_port = logs.wait_listening_port(1);
        EXPECT(idle_port != 0);
        if (idle_port != 0) {
            watch_park = true;
            const int silent = connect_local(idle_port);
            EXPECT(silent >= 0);
            EXPECT(parked.wait());  // its 30 s first-request deadline is set
            clock.advance(std::chrono::seconds(31));
            // A fresh connection wakes the reactor, which finds the silent one
            // expired and the fresh one well inside its own deadline.
            const int fresh = connect_local(idle_port);
            EXPECT(fresh >= 0);
            EXPECT(peer_closed(silent, 5000));
            EXPECT(!peer_closed(fresh, 200));
            ::close(fresh);
            ::close(silent);
        }
    }

    {
        // case: stop then start then stop on the server thread keep it as an orphan the destructor joins
        // Nothing in the server calls stop() on its own threads today; the
        // orphan branches are kept so such a call can never self-join.
        Watchdog watchdog(std::chrono::seconds(30), "lifecycle calls on the server thread");
        LogWaiter logs;
        std::atomic<int> self_joins{0};
        std::atomic<int> orphan_joins{0};
        {
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    self_joins += t.get_id() == std::this_thread::get_id() ? 1 : 0;
                    orphan_joins += std::strcmp(context, "join_orphaned_threads") == 0 ? 1 : 0;
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });
            alpacahttp::Server* self = nullptr;
            std::atomic<bool> act{false};
            alpacahttp::Server::SystemCalls calls;
            calls.select = [&](int fd, fd_set* read_fds, fd_set* write_fds, fd_set* except_fds, timeval* timeout) {
                if (act.exchange(false)) {
                    self->stop();         // keeps this thread as an orphan
                    self->start_async();  // a new generation
                    self->stop();         // finds this thread among the orphans and leaves it
                    return 0;
                }
                return alpacahttp::util::socket_select(fd, read_fds, write_fds, except_fds, timeout);
            };
            alpacahttp::Server own_server(lifecycle_config("TestServerStopOnServerThread"), calls);
            self = &own_server;
            own_server.start_async();
            EXPECT(logs.wait_listening_port(1) != 0);
            act = true;
            EXPECT(logs.wait_for_count("HTTP server stopped", 2));
            EXPECT(!own_server.is_running());
        }
        EXPECT(self_joins.load() == 0);
        EXPECT(orphan_joins.load() == 1);  // the destructor joined the first server thread
    }

    {
        // case: stop then start then stop on the reactor keep it as an orphan and close what it had not taken in
        Watchdog watchdog(std::chrono::seconds(30), "lifecycle calls on the reactor");
        LogWaiter logs;
        std::atomic<int> self_joins{0};
        std::atomic<int> orphan_joins{0};
        int client = -1;
        {
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    self_joins += t.get_id() == std::this_thread::get_id() ? 1 : 0;
                    orphan_joins += std::strcmp(context, "join_orphaned_threads") == 0 ? 1 : 0;
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });
            alpacahttp::Server* self = nullptr;
            std::atomic<std::thread::id> reactor{};
            std::atomic<bool> hold{false};
            std::atomic<bool> watch_park{false};
            Gate in_poll;
            Gate parked;
            alpacahttp::Server::SystemCalls calls;
            calls.poll = [&](pollfd* fds, nfds_t count, int timeout) {
                std::thread::id none{};
                reactor.compare_exchange_strong(none, std::this_thread::get_id());
                if (std::this_thread::get_id() == reactor.load() && hold.exchange(false)) {
                    in_poll.open();
                    // A connection parked meanwhile waits in the reactor's
                    // incoming list, which this reactor will not drain again.
                    EXPECT(parked.wait());
                    self->stop();
                    self->start_async();  // must close that connection
                    self->stop();
                    return 0;
                }
                return ::poll(fds, count, timeout);
            };
            calls.write = [&](int fd, const void* data, std::size_t size) {
                const ssize_t written = ::write(fd, data, size);
                if (watch_park.exchange(false)) {
                    parked.open();
                }
                return written;
            };
            alpacahttp::Server reactor_server(lifecycle_config("TestServerStopOnReactor"), calls);
            self = &reactor_server;
            reactor_server.start_async();
            const std::uint16_t reactor_port = logs.wait_listening_port(1);
            EXPECT(reactor_port != 0);
            hold = true;
            EXPECT(in_poll.wait());
            watch_park = true;
            client = connect_local(reactor_port);
            EXPECT(client >= 0);
            EXPECT(logs.wait_for_count("HTTP server stopped", 2));
            EXPECT(peer_closed(client, 5000));
        }
        ::close(client);
        EXPECT(self_joins.load() == 0);
        EXPECT(orphan_joins.load() == 1);
    }

    {
        // case: stop then start then stop in a request handler keep the worker as an orphan and close what was queued
        Watchdog watchdog(std::chrono::seconds(30), "lifecycle calls on a worker");
        LogWaiter logs;
        std::atomic<int> self_joins{0};
        std::atomic<int> orphan_joins{0};
        int parked = -1;
        int caller = -1;
        {
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    self_joins += t.get_id() == std::this_thread::get_id() ? 1 : 0;
                    orphan_joins += std::strcmp(context, "join_orphaned_threads") == 0 ? 1 : 0;
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });
            // At the reactor's last look the parked connection sends a request,
            // so stop() leaves it in the ready queue, which no worker drains.
            std::atomic<bool> look_once{true};
            alpacahttp::detail::ScopedReactorLastLookHookForTest look([&](const std::vector<int>& idle_fds) {
                if (!look_once.exchange(false)) {
                    return;
                }
                send_all(parked, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\n\r\n");
                for (const int fd : idle_fds) {
                    struct pollfd pfd = {fd, POLLIN, 0};
                    EXPECT(::poll(&pfd, 1, 10000 * kSlowRunnerFactor) == 1);
                }
            });
            alpacahttp::Server* self = nullptr;
            std::atomic<bool> act{false};
            alpacahttp::detail::ScopedRoutedResponseHookForTest handler([&](alpacahttp::Response&) {
                if (act.exchange(false)) {
                    self->stop();
                    self->start_async();  // must close the queued connection
                    self->stop();
                }
            });
            alpacahttp::Config worker_config = lifecycle_config("TestServerStopOnWorker");
            worker_config.set_thread_pool_size(1);
            alpacahttp::Server worker_server(worker_config);
            self = &worker_server;
            worker_server.start_async();
            const std::uint16_t worker_port = logs.wait_listening_port(1);
            EXPECT(worker_port != 0);
            parked = connect_local(worker_port);
            EXPECT(parked >= 0);
            std::string parked_carry;
            send_all(parked, "GET /management/apiversions HTTP/1.1\r\nHost: localhost\r\n\r\n");
            EXPECT(is_ok(read_one_response(parked, parked_carry)));
            // The one worker parks `parked` before it takes the next request.
            EXPECT(is_ok(request_once(worker_port, kApiVersionsRequest)));
            act = true;
            caller = connect_local(worker_port);
            EXPECT(caller >= 0);
            send_all(caller, kApiVersionsRequest);
            std::string carry;
            const std::string answered = read_one_response(caller, carry);
            EXPECT(is_ok(answered));
            EXPECT(answered.find("Connection: close\r\n") != std::string::npos);
            EXPECT(peer_closed(parked, 5000));  // closed unanswered, not leaked
            EXPECT(!worker_server.is_running());
        }
        ::close(caller);
        ::close(parked);
        EXPECT(self_joins.load() == 0);
        EXPECT(orphan_joins.load() == 1);
    }

    {
        // case: stop on the RTC timer thread keeps it as an orphan the destructor joins
        Watchdog watchdog(std::chrono::seconds(30), "stop on the RTC timer thread");
        LogWaiter logs;
        std::atomic<int> self_joins{0};
        std::atomic<int> orphan_joins{0};
        {
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    self_joins += t.get_id() == std::this_thread::get_id() ? 1 : 0;
                    orphan_joins += std::strcmp(context, "join_orphaned_threads") == 0 ? 1 : 0;
                    t.join();
                },
                [](std::thread& t, const char*) { t.detach(); });
            alpacahttp::Server* self = nullptr;
            const std::thread::id main_thread = std::this_thread::get_id();
            std::atomic<bool> act{true};
            alpacahttp::Config rtc_config = lifecycle_config("TestServerStopOnRtcThread");
            rtc_config.set_rtc_probe_interval_seconds(1);
            alpacahttp::Server rtc_server(rtc_config);
            self = &rtc_server;
            rtc_server.router_for_test().set_host_clock_hooks(
                [] { return true; }, [](std::chrono::system_clock::time_point, std::string&) { return true; },
                [&] {
                    // Installing the hooks probes once on this thread; the
                    // timer's own probe is the one that stops the server.
                    if (std::this_thread::get_id() != main_thread && act.exchange(false)) {
                        self->stop();
                    }
                    return false;
                });
            rtc_server.start_async();
            EXPECT(logs.wait_listening_port(1) != 0);
            EXPECT(logs.wait_for_count("HTTP server stopped", 1));
            EXPECT(!rtc_server.is_running());
        }
        EXPECT(self_joins.load() == 0);
        EXPECT(orphan_joins.load() == 1);
    }

    // Issue #3918. A final stop against a restart from the web UI, in every order, with a worker busy in a driver call.
    // Afterwards nothing listens, no restart runs, and the server holds no driver, so the registry's clear destroys it.
    enum class FinalStop { BeforeRestart, DuringRestart, AfterRestart };
    for (const FinalStop when : {FinalStop::BeforeRestart, FinalStop::DuringRestart, FinalStop::AfterRestart}) {
        // case: a final stop ends a restart that is pending, running or done, and no later start serves
        Watchdog watchdog(std::chrono::seconds(30), "final stop against a restart");
        constexpr int kBusyDevice = 9560;
        LogWaiter logs;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto busy = std::make_shared<WatchdogStubTelescope>(kBusyDevice);
        busy->slew_sleep_ms.store(1500);
        EXPECT(registry.register_device(busy));
        const std::weak_ptr<WatchdogStubTelescope> driver = busy;
        alpacahttp::Server final_server(lifecycle_config("TestServerFinalStop"));
        final_server.start_async();
        std::uint16_t final_port = logs.wait_listening_port(1);
        EXPECT(final_port != 0);
        std::size_t listeners = 1;
        if (when == FinalStop::AfterRestart) {
            EXPECT(is_ok(request_once(final_port, kRestartRequest)));
            final_port = logs.wait_listening_port(++listeners);
            EXPECT(wait_for_restart_done(final_server, 10000));
        }
        const int slew = connect_local(final_port);
        send_all(slew,
                 "PUT /api/v1/telescope/9560/slewtocoordinatesasync HTTP/1.1\r\nHost: localhost\r\n"
                 "Content-Type: application/x-www-form-urlencoded\r\nContent-Length: 30\r\n\r\n"
                 "RightAscension=1&Declination=1");
        while (busy->slew_thread.load() == std::thread::id{}) {  // the Watchdog bounds it
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        if (when != FinalStop::AfterRestart) {
            EXPECT(is_ok(request_once(final_port, kRestartRequest)));
        }
        if (when == FinalStop::DuringRestart) {
            // The restart's own stop() waits for the busy worker.
            EXPECT(logs.wait_for_count("Stopping HTTP server...", 1));
        }
        final_server.shut_down();
        EXPECT(!final_server.is_running());
        EXPECT(!final_server.restart_in_progress_for_test());
        EXPECT(final_server.bound_port() == 0);
        // The driver call's reply still went out.
        std::string slew_carry;
        EXPECT(is_ok(read_one_response(slew, slew_carry)));
        ::close(slew);
        busy.reset();
        registry.unregister_device(alpacacore::DeviceType::Telescope, kBusyDevice);
        EXPECT(driver.expired());
        final_server.start_async();
        // Long enough for a listener that either this start or a restart left behind would open.
        std::this_thread::sleep_for(std::chrono::seconds(1));
        EXPECT(logs.count("Server listening on port") == listeners);
        final_server.start();  // returns at once; a start that serves would block here
        EXPECT(!final_server.is_running());
    }

    {
        // case: a stop cuts an image a slow client still takes and a request that never ends, not a short late reply
        Watchdog watchdog(std::chrono::seconds(30), "stop during a slow send");
        constexpr int kSlowImageCamera = 9561;
        constexpr int kSlowSlewDevice = 9562;
        LogWaiter logs;
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kSlowImageCamera);
        camera->set_image_array({std::vector<std::int32_t>(std::size_t{1024} * 1024, 7), 1024, 1024, 2});
        auto telescope = std::make_shared<WatchdogStubTelescope>(kSlowSlewDevice);
        telescope->slew_sleep_ms.store(4000);  // past the stop's grace of 2 s
        EXPECT(registry.register_device(camera));
        EXPECT(registry.register_device(telescope));
        alpacahttp::Server slow_server(lifecycle_config("TestServerSlowSend"));
        // The send's own limits are too long to end the stop.
        slow_server.set_send_limits_for_test(std::chrono::minutes(10), 4096, std::chrono::minutes(10));
        // Nor may the header limit end the half request first: a sanitizer build can take that long to send the image.
        slow_server.set_header_deadline_for_test(std::chrono::minutes(10));
        slow_server.start_async();
        const std::uint16_t slow_port = logs.wait_listening_port(1);
        EXPECT(slow_port != 0);
        const int slew = connect_local(slow_port);
        send_all(slew,
                 "PUT /api/v1/telescope/9562/slewtocoordinatesasync HTTP/1.1\r\nHost: localhost\r\n"
                 "Content-Type: application/x-www-form-urlencoded\r\nContent-Length: 30\r\n\r\n"
                 "RightAscension=1&Declination=1");
        const int half = connect_local(slow_port);
        send_all(half, "GET /management/apiversions HTTP/1.1\r\nHost: loc");
        const int image = connect_local(slow_port, 4096);
        send_all(image,
                 "GET /api/v1/camera/9561/imagearray HTTP/1.1\r\nHost: localhost\r\n"
                 "Accept: application/imagebytes\r\n\r\n");
        // The image is on its way; its client reads no further.
        EXPECT(read_response_headers(image).rfind("HTTP/1.1 200 ", 0) == 0);
        while (telescope->slew_thread.load() == std::thread::id{}) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        const auto began = std::chrono::steady_clock::now();
        slow_server.stop();
        EXPECT(std::chrono::steady_clock::now() - began < std::chrono::seconds(12) * kSlowRunnerFactor);
        EXPECT(logs.count("Stopping: ended 1 response(s)") == 1);
        std::string slew_carry;
        EXPECT(is_ok(read_one_response(slew, slew_carry)));
        EXPECT(peer_closed(half, 2000));
        for (const int fd : {slew, half, image}) {
            ::close(fd);
        }
        registry.unregister_device(alpacacore::DeviceType::Camera, kSlowImageCamera);
        registry.unregister_device(alpacacore::DeviceType::Telescope, kSlowSlewDevice);
    }

    {
        // case: a stop serves a queued AbortSlew, ends a queued slow image and half request, joins the timer last
        Watchdog watchdog(std::chrono::seconds(30), "timer thread during a stop");
        constexpr int kTimedDevice = 9563;
        constexpr int kQueuedCamera = 9564;
        LogWaiter logs;
        std::atomic<int> workers_joined{0};
        std::atomic<int> workers_joined_at_timer_join{-1};
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto telescope = std::make_shared<WatchdogStubTelescope>(kTimedDevice);
        telescope->slew_sleep_ms.store(4000);  // past the grace, so the AbortSlew is read after the cut
        EXPECT(registry.register_device(telescope));
        auto camera = std::make_shared<route_table_stubs::CameraStub>(kQueuedCamera);
        camera->set_image_array({std::vector<std::int32_t>(std::size_t{1024} * 1024, 7), 1024, 1024, 2});
        EXPECT(registry.register_device(camera));
        {
            alpacahttp::detail::ScopedJoinHooksForTest hooks(
                [&](std::thread& t, const char* context) {
                    if (std::strcmp(context, "stop (rtc_probe_thread_)") == 0) {
                        workers_joined_at_timer_join = workers_joined.load();
                    }
                    t.join();
                    if (std::strcmp(context, "stop (worker_threads_)") == 0) {
                        ++workers_joined;
                    }
                },
                [](std::thread& t, const char*) { t.detach(); });
            alpacahttp::Config timer_config = lifecycle_config("TestServerTimerLast");
            timer_config.set_thread_pool_size(1);
            alpacahttp::Server timer_server(timer_config);
            // Neither limit ends the stop: only its grace does.
            timer_server.set_send_limits_for_test(std::chrono::minutes(10), 4096, std::chrono::minutes(10));
            timer_server.set_header_deadline_for_test(std::chrono::minutes(10));
            timer_server.start_async();
            const std::uint16_t timer_port = logs.wait_listening_port(1);
            EXPECT(timer_port != 0);
            const int slew = connect_local(timer_port);
            send_all(slew,
                     "PUT /api/v1/telescope/9563/slewtocoordinatesasync HTTP/1.1\r\nHost: localhost\r\n"
                     "Content-Type: application/x-www-form-urlencoded\r\nContent-Length: 30\r\n\r\n"
                     "RightAscension=1&Declination=1");
            while (telescope->slew_thread.load() == std::thread::id{}) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            const int abort = connect_local(timer_port);
            send_all(abort,
                     "PUT /api/v1/telescope/9563/abortslew HTTP/1.1\r\nHost: localhost\r\n"
                     "Content-Length: 0\r\n\r\n");
            const int half = connect_local(timer_port);
            send_all(half, "GET /management/apiversions HTTP/1.1\r\nHost: loc");
            const int image = connect_local(timer_port, 4096);
            send_all(image,
                     "GET /api/v1/camera/9564/imagearray HTTP/1.1\r\nHost: localhost\r\n"
                     "Accept: application/imagebytes\r\n\r\n");
            // The accept loop polls its listener: the connections are parked, and their requests seen, well within
            // this.
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            const auto began = std::chrono::steady_clock::now();
            timer_server.stop();
            EXPECT(std::chrono::steady_clock::now() - began < std::chrono::seconds(12) * kSlowRunnerFactor);
            std::string slew_carry;
            std::string abort_carry;
            EXPECT(is_ok(read_one_response(slew, slew_carry)));
            EXPECT(is_ok(read_one_response(abort, abort_carry)));
            for (const int fd : {slew, abort, half, image}) {
                ::close(fd);
            }
        }
        EXPECT(telescope->aborts.load() >= 1);
        EXPECT(workers_joined_at_timer_join.load() == 1);
        registry.unregister_device(alpacacore::DeviceType::Camera, kQueuedCamera);
        registry.unregister_device(alpacacore::DeviceType::Telescope, kTimedDevice);
    }

    std::cout << "All server socket tests passed!\n";
    return 0;
}
