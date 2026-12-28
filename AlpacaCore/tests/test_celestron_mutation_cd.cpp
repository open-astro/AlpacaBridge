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

// Issue #3274: cases that kill Mull survivors in the Celestron SkyPortal beacon listener, the dew heater wire
// decoder and probe, the catalog factories and the schema. Each case names the mutation it falsifies.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/celestron/celestron_aux_beacon.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_scan.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_celestron_aux_tcp_adapter.h"
#include "fake_celestron_dew_heater.h"
#include "fake_celestron_handset.h"
#include "fake_mount_server.h"
#include "fake_pty_write.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace celestron = alpacacore::vendor::celestron;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::require_alpaca_error;
using std::chrono::milliseconds;

// --- SkyPortal beacon ---

// A UDP socket the case owns.
class UdpFd {
public:
    UdpFd() : fd_(::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)) {}
    ~UdpFd() {
        if (fd_ >= 0) ::close(fd_);
    }
    UdpFd(const UdpFd&) = delete;
    UdpFd& operator=(const UdpFd&) = delete;
    int fd() const { return fd_; }

private:
    int fd_;
};

bool bind_udp(int fd, const char* address, int port) {
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(static_cast<std::uint16_t>(port));
    ::inet_pton(AF_INET, address, &local.sin_addr);
    return ::bind(fd, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) == 0;
}

// A free UDP port held with SO_REUSEADDR for the case's life, so no other socket can take it before the listener.
struct BeaconPort {
    UdpFd holder;
    int port = [this] {
        const int on = 1;
        if (!bind_udp(holder.fd(), "0.0.0.0", 0)) return -1;
        // Reserve a distinct port before allowing our listener to share it.
        if (::setsockopt(holder.fd(), SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) != 0) return -1;
        sockaddr_in local{};
        socklen_t size = sizeof(local);
        if (::getsockname(holder.fd(), reinterpret_cast<sockaddr*>(&local), &size) != 0) return -1;
        return static_cast<int>(ntohs(local.sin_port));
    }();
};

// Broadcasts its datagrams from `source` (a 127/8 address) every 25 ms after `quiet_for`, until destroyed, so a
// datagram lands after the listener has bound whatever the scheduling. Real time: it paces a loopback sender.
class Beacons {
public:
    Beacons(std::string source, int port, std::vector<std::string> datagrams, milliseconds quiet_for = {})
        : port_(port), datagrams_(std::move(datagrams)), quiet_for_(quiet_for) {
        const int on = 1;
        ::setsockopt(socket_.fd(), SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
        ok_ = bind_udp(socket_.fd(), source.c_str(), 0);
        thread_ = std::thread([this] { run(); });
    }
    ~Beacons() {
        stop_.store(true);
        thread_.join();
    }
    Beacons(const Beacons&) = delete;
    Beacons& operator=(const Beacons&) = delete;
    bool ok() const { return ok_; }

private:
    void run() {
        sockaddr_in to{};
        to.sin_family = AF_INET;
        to.sin_port = htons(static_cast<std::uint16_t>(port_));
        ::inet_pton(AF_INET, "127.255.255.255", &to.sin_addr);
        for (const auto loud = std::chrono::steady_clock::now() + quiet_for_;
             !stop_.load() && std::chrono::steady_clock::now() < loud;)
            std::this_thread::sleep_for(milliseconds(5));
        while (!stop_.load()) {
            for (const auto& datagram : datagrams_) {
                (void)::sendto(socket_.fd(), datagram.data(), datagram.size(), 0,
                               reinterpret_cast<const sockaddr*>(&to), sizeof(to));
            }
            std::this_thread::sleep_for(milliseconds(25));
        }
    }

    UdpFd socket_;
    int port_;
    std::vector<std::string> datagrams_;
    milliseconds quiet_for_;
    bool ok_ = false;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

const std::string kBeacon = R"({ "manufacturer":"Celestron" , "ssid":"Celestron-AFFC" , "module":"Telit WE310G4" })";

// The "N other datagram(s) ignored" count of a listen summary line, or -1 when the line has none.
long long ignored_of(const std::string& line) {
    const auto end = line.find(" other datagram(s) ignored");
    if (end == std::string::npos) return -1;
    auto begin = line.rfind(' ', end - 1);
    if (begin == std::string::npos) return -1;
    try {
        return std::stoll(line.substr(begin + 1, end - begin - 1));
    } catch (const std::exception&) {
        return -1;
    }
}

std::atomic<int> g_listener_fd{-1};

int recording_socket(int domain, int type, int protocol) {
    const int fd = ::socket(domain, type, protocol);
    g_listener_fd.store(fd);
    return fd;
}

int failing_socket(int, int, int) {
    errno = EMFILE;
    return -1;
}

// A socket whose open leaves errno at EINTR, as a signal before the listen would: setsockopt, bind and a successful
// poll never clear it.
int socket_leaving_eintr(int domain, int type, int protocol) {
    const int fd = ::socket(domain, type, protocol);
    errno = EINTR;
    return fd;
}

void on_test_signal(int) {}

// A sender starved of CPU can miss a listening window on a busy host.
template <typename Listen>
auto hear_adapter(Listen listen) {
    auto found = listen();
    for (int attempt = 1; attempt < 10 && found.empty(); ++attempt) found = listen();
    return found;
}

}  // namespace

// Falsified by: celestron_aux_beacon.cpp:56 skip_spaces() reading !text.empty() as false, so no space is skipped, or
// as true, so front() reads an empty view (a key at the very end of the datagram); and :71 dropping rest.empty(),
// so front() reads past a colon that ends the datagram.
TEST_CASE("Celestron SkyPortal beacon - spaces around the colon are skipped and a key at the end is no beacon",
          "[celestron][beacon][unit][mutation]") {
    const auto spaced = celestron::detail::parse_aux_beacon(
        "{ \"manufacturer\" \t:\r\n \"Celestron\" , \"ssid\" : \"Celestron-0042\" , \"module\" :\"Telit\" }");
    REQUIRE(spaced.has_value());
    CHECK(spaced->ssid == "Celestron-0042");
    CHECK(spaced->module == "Telit");
    CHECK_FALSE(celestron::detail::parse_aux_beacon(R"({"manufacturer")").has_value());
    CHECK_FALSE(celestron::detail::parse_aux_beacon(R"({"manufacturer"   )").has_value());
    CHECK_FALSE(celestron::detail::parse_aux_beacon(R"({"manufacturer":)").has_value());
    CHECK_FALSE(celestron::detail::parse_aux_beacon(R"({"manufacturer":  )").has_value());
}

// Falsified by: celestron_aux_beacon.cpp:84 escaping a space (byte >= 0x20 to > 0x20) or printing DEL raw (byte < 0x7f
// to <= 0x7f), and :147 starting the ignored tally at 1.
TEST_CASE("Celestron SkyPortal beacon - the debug log keeps a space, escapes DEL and counts nothing ignored",
          "[celestron][beacon][mutation]") {
    alpacacore::test::CaseLog log("Celestron");
    const BeaconPort held;
    REQUIRE(held.port > 0);
    const std::string payload = "{\"manufacturer\":\"Celestron\",\"ssid\":\"Sky Portal\",\"x\":\"\x7f\"}";
    Beacons adapter("127.0.0.12", held.port, {payload});
    REQUIRE(adapter.ok());

    const auto found = hear_adapter([&] { return celestron::listen_for_aux_beacons(milliseconds(300), held.port); });

    REQUIRE(found.size() == 1);
    CHECK(found[0].ssid == "Sky Portal");
    CHECK(
        log.lines("SkyPortal beacon from 127.0.0.12:") ==
        std::vector<std::string>{R"(SkyPortal beacon from 127.0.0.12: {"manufacturer":"Celestron","ssid":"Sky Portal",)"
                                 R"("x":"\x7f"})"});
    const auto lines = log.lines("SkyPortal beacon listen on");
    REQUIRE_FALSE(lines.empty());
    CHECK(lines.back() == "SkyPortal beacon listen on UDP port " + std::to_string(held.port) +
                              ": 1 adapter(s), 0 other datagram(s) ignored");
}

// Falsified by: celestron_aux_beacon.cpp:165 treating a zero-length datagram as a drained socket, or :169 and :174
// decrementing the ignored tally (++ignored to --ignored), which wraps the count below zero.
TEST_CASE("Celestron SkyPortal beacon - ignored datagrams are counted up, never wrapped",
          "[celestron][beacon][mutation]") {
    alpacacore::test::CaseLog log("Celestron");
    const BeaconPort held;
    REQUIRE(held.port > 0);
    auto count_noise = [&](auto listen) {
        for (int attempt = 0; attempt < 10; ++attempt) {
            CHECK(listen().empty());
            const auto lines = log.lines("SkyPortal beacon listen on");
            REQUIRE_FALSE(lines.empty());
            if (ignored_of(lines.back()) != 0) break;
        }
    };
    SECTION("empty datagrams") {
        Beacons noise("127.0.0.13", held.port, {""});
        REQUIRE(noise.ok());
        count_noise([&] { return celestron::listen_for_aux_beacons(milliseconds(250), held.port); });
    }
    SECTION("beacons whose source address cannot be printed") {
        Beacons adapter("127.0.0.14", held.port, {kBeacon});
        REQUIRE(adapter.ok());
        const celestron::detail::BeaconSocketOps ops{
            .open_socket = ::socket,
            .format_address = [](int, const void*, char*, socklen_t) -> const char* { return nullptr; }};
        count_noise([&] { return celestron::detail::listen_for_aux_beacons(milliseconds(250), held.port, ops); });
    }
    const auto lines = log.lines("SkyPortal beacon listen on");
    REQUIRE_FALSE(lines.empty());
    const long long ignored = ignored_of(lines.back());
    INFO(lines.back());
    CHECK(ignored >= 1);
    CHECK(ignored < 100000);
}

// Falsified by: celestron_aux_beacon.cpp:180 decrementing the tally of adapters past the cap of 16 (++ignored to
// --ignored).
TEST_CASE("Celestron SkyPortal beacon - adapters past the cap are counted up in the summary",
          "[celestron][beacon][mutation]") {
    alpacacore::test::CaseLog log("Celestron");
    const BeaconPort held;
    REQUIRE(held.port > 0);
    std::vector<std::unique_ptr<Beacons>> adapters;
    for (int host = 1; host <= 17; ++host) {
        adapters.push_back(
            std::make_unique<Beacons>("127.0.2." + std::to_string(host), held.port, std::vector<std::string>{kBeacon}));
        REQUIRE(adapters.back()->ok());
    }
    // Listen again until the 17th adapter has been heard past the cap (a starved sender thread can miss a window).
    long long ignored = 0;
    for (int listen = 0; listen < 10 && ignored <= 0; ++listen) {
        const auto found = celestron::listen_for_aux_beacons(milliseconds(250), held.port);
        REQUIRE(found.size() <= 16);
        if (found.size() < 16) continue;
        const auto lines = log.lines("SkyPortal beacon listen on");
        REQUIRE_FALSE(lines.empty());
        ignored = ignored_of(lines.back());
    }
    CHECK(ignored >= 1);
    CHECK(ignored < 100000);
}

// Falsified by: celestron_aux_beacon.cpp:45 closing the listener's socket only when fd_ < 0, so every listen leaks it.
TEST_CASE("Celestron SkyPortal beacon - the listen closes its socket", "[celestron][beacon][unit][mutation]") {
    g_listener_fd.store(-1);
    const celestron::detail::BeaconSocketOps ops{.open_socket = recording_socket, .format_address = ::inet_ntop};
    const BeaconPort held;
    REQUIRE(held.port > 0);
    (void)celestron::detail::listen_for_aux_beacons(milliseconds(1), held.port, ops);
    const int fd = g_listener_fd.load();
    REQUIRE(fd >= 0);
    errno = 0;
    CHECK(::fcntl(fd, F_GETFD) == -1);
    CHECK(errno == EBADF);
}

// Falsified by: celestron_aux_beacon.cpp:121 refusing port 1 (port < 1 to <= 1) or port 65535 (port > 65535 to >=):
// both are valid ports, so the listen goes on to open its socket.
TEST_CASE("Celestron SkyPortal beacon - ports 1 and 65535 are valid", "[celestron][beacon][unit][mutation]") {
    const celestron::detail::BeaconSocketOps ops{.open_socket = failing_socket, .format_address = ::inet_ntop};
    for (const int port : {1, 65535}) {
        INFO("port " << port);
        const auto message =
            alpaca_error_message([&] { (void)celestron::detail::listen_for_aux_beacons(milliseconds(1), port, ops); },
                                 AlpacaError::DriverException);
        CHECK(message.find("cannot open a socket for UDP port " + std::to_string(port)) != std::string::npos);
    }
}

// Falsified by: celestron_aux_beacon.cpp:127 rejecting descriptor zero or :45 skipping its close.
TEST_CASE("Celestron SkyPortal beacon - descriptor 0 is an open socket, not a failed open",
          "[celestron][beacon][unit][mutation]") {
    alpacacore::test::ScopedTestFdAlias saved_input(STDIN_FILENO, STDERR_FILENO);
    const BeaconPort held;
    REQUIRE(held.port > 0);
    REQUIRE(::close(STDIN_FILENO) == 0);
    REQUIRE_NOTHROW(celestron::listen_for_aux_beacons(milliseconds(1), held.port));
    CHECK(::fcntl(STDIN_FILENO, F_GETFD) == -1);
}

// Falsified by: celestron_aux_beacon.cpp:153 polling descriptor 42 instead of the socket (an idle socket is put there
// when 42 is free), so the listen hears nothing.
TEST_CASE("Celestron SkyPortal beacon - the listen polls its own socket", "[celestron][beacon][mutation]") {
    UdpFd idle;
    REQUIRE(idle.fd() >= 0);
    std::optional<alpacacore::test::ScopedTestFdAlias> planted;
    if (::fcntl(42, F_GETFD) == -1 && errno == EBADF) planted.emplace(42, idle.fd());
    const BeaconPort held;
    REQUIRE(held.port > 0);
    std::vector<celestron::AuxBeacon> found;
    {
        Beacons adapter("127.0.0.15", held.port, {kBeacon});
        REQUIRE(adapter.ok());
        found = hear_adapter([&] { return celestron::listen_for_aux_beacons(milliseconds(250), held.port); });
    }
    REQUIRE(found.size() == 1);
    CHECK(found[0].ip == "127.0.0.15");
}

// Falsified by: celestron_aux_beacon.cpp:158 continuing on any poll result with a stale errno of EINTR (ready < 0 to
// ready >= 0), so a ready socket is never read.
TEST_CASE("Celestron SkyPortal beacon - a stale EINTR does not stop a ready socket being read",
          "[celestron][beacon][mutation]") {
    const BeaconPort held;
    REQUIRE(held.port > 0);
    Beacons adapter("127.0.0.16", held.port, {kBeacon});
    REQUIRE(adapter.ok());
    const celestron::detail::BeaconSocketOps ops{.open_socket = socket_leaving_eintr, .format_address = ::inet_ntop};

    const auto found =
        hear_adapter([&] { return celestron::detail::listen_for_aux_beacons(milliseconds(250), held.port, ops); });

    REQUIRE(found.size() == 1);
    CHECK(found[0].ip == "127.0.0.16");
}

// Falsified by: celestron_aux_beacon.cpp:158 ending the listen on a poll interrupted by a signal (errno == EINTR to
// !=), so an adapter heard after the signal is missed.
TEST_CASE("Celestron SkyPortal beacon - a signal during the listen does not end it", "[celestron][beacon][mutation]") {
    struct sigaction action {};
    action.sa_handler = on_test_signal;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;  // no SA_RESTART: poll() returns EINTR
    struct sigaction previous {};
    REQUIRE(::sigaction(SIGUSR2, &action, &previous) == 0);
    struct RestoreHandler {
        const struct sigaction& previous;
        ~RestoreHandler() { ::sigaction(SIGUSR2, &previous, nullptr); }
    } restore{previous};
    const BeaconPort held;
    REQUIRE(held.port > 0);
    auto interrupt = std::async(std::launch::async, [thread = pthread_self(), port = held.port] {
        // Real time: interrupt the listener in poll(), then start the sender.
        std::this_thread::sleep_for(milliseconds(150));
        ::pthread_kill(thread, SIGUSR2);
        return std::make_unique<Beacons>("127.0.0.17", port, std::vector<std::string>{kBeacon}, milliseconds(100));
    });
    const auto found = celestron::listen_for_aux_beacons(milliseconds(1500), held.port);
    REQUIRE(interrupt.get()->ok());
    REQUIRE(found.size() == 1);
    CHECK(found[0].ip == "127.0.0.17");
}

// --- Dew heater wire decoding ---

// Falsified by: celestron_dew_heater_protocol.cpp:60 reading the power port's centiwatts as 0 or multiplying by 100
// instead of dividing.
TEST_CASE("Celestron dew heater - the power port draw decodes in watts", "[celestron][dewheater][unit][mutation]") {
    const std::vector<std::uint8_t> port{0x11, 0x01, 0x00, 0x01, 0xF4, 0x2D, 0x95};
    const auto status = celestron::dew::decode_power_port(port);
    CHECK(status.watts == Catch::Approx(5.0));
    CHECK(status.volts == Catch::Approx(11.669));
}

// --- Dew heater probe ---

namespace {

// Restores the serial write seam when a case ends.
struct WriteSeamReset {
    ~WriteSeamReset() { alpacacore::util::tty_write_syscall_for_testing().store(nullptr); }
};

std::atomic<std::int64_t> g_write_blocked_until_ns{0};

// EAGAIN until the stored deadline, then the real write: a port whose output stays full for a while.
ssize_t write_blocked_for_a_while(int fd, const void* buf, std::size_t len) {
    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    std::int64_t until = g_write_blocked_until_ns.load();
    if (until == 0) {
        until = now + std::chrono::duration_cast<std::chrono::nanoseconds>(milliseconds(150)).count();
        g_write_blocked_until_ns.store(until);
    }
    if (now < until) {
        errno = EAGAIN;
        return -1;
    }
    return ::write(fd, buf, len);
}

std::vector<std::uint8_t> dew_reply(celestron::dew::Cmd command, std::vector<std::uint8_t> payload) {
    return celestron::encode_aux_frame(celestron::AuxFrame{.source = celestron::dew::kIdentity,
                                                           .destination = celestron::dew::kSource,
                                                           .command = static_cast<std::uint8_t>(command),
                                                           .payload = std::move(payload)});
}

// A bare pty the case answers itself: reads requests from the master and writes what the case scripts.
class ScriptedPort {
public:
    ScriptedPort() : pty_("ScriptedPort") {}
    std::string path() const { return pty_.slave_path(); }
    int master() const { return pty_.master_fd(); }
    int slave() const { return pty_.keepalive_fd(); }

    // The bytes the master has received, until `quiet` passes with none or `bound` ends.
    std::vector<std::uint8_t> read_all(milliseconds quiet, milliseconds bound) const {
        std::vector<std::uint8_t> bytes;
        const auto end = std::chrono::steady_clock::now() + bound;
        while (std::chrono::steady_clock::now() < end) {
            pollfd descriptor{.fd = master(), .events = POLLIN, .revents = 0};
            if (::poll(&descriptor, 1, static_cast<int>(quiet.count())) <= 0) break;
            std::uint8_t chunk[128];
            const ssize_t got = ::read(master(), chunk, sizeof(chunk));
            if (got <= 0) break;
            bytes.insert(bytes.end(), chunk, chunk + got);
        }
        return bytes;
    }
    // Waits for one whole request frame (6 bytes for a probe request).
    bool read_request(milliseconds bound) const {
        std::size_t total = 0;
        const auto end = std::chrono::steady_clock::now() + bound;
        while (total < 6 && std::chrono::steady_clock::now() < end) {
            pollfd descriptor{.fd = master(), .events = POLLIN, .revents = 0};
            if (::poll(&descriptor, 1, 10) <= 0) continue;
            std::uint8_t chunk[64];
            const ssize_t got = ::read(master(), chunk, sizeof(chunk));
            if (got > 0) total += static_cast<std::size_t>(got);
        }
        return total >= 6;
    }
    void write(const std::vector<std::uint8_t>& bytes) const {
        std::atomic<bool> stop{false};
        (void)alpacacore::test::pty_write_bounded(master(), reinterpret_cast<const char*>(bytes.data()), bytes.size(),
                                                  stop);
    }

private:
    alpacacore::test::PtyPair pty_;
};

const std::vector<std::uint8_t> kVersion{0x01, 0x01, 0x04, 0xF6};

}  // namespace

// Falsified by: celestron_dew_heater_scan.cpp:108 dropping the tcflush() before the probe, so a stale version reply
// queued on the port passes for an answer.
TEST_CASE("Celestron dew heater probe - input queued before the probe is flushed, not taken as a reply",
          "[celestron][dewheater][autodetect][fake][mutation]") {
    alpacacore::test::FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    REQUIRE(fake.send_bus_bytes(dew_reply(celestron::dew::Cmd::GetVersion, kVersion)));
    fake.drop_next_reply(0xFE);
    celestron::CelestronDewHeaterInfo info;
    CHECK_FALSE(celestron::probe_celestron_dew_heater_port(fake.slave_path(), info));
    CHECK(fake.count(0x05) == 0);  // no version, no model request
}

// Falsified by: celestron_dew_heater_scan.cpp:71 refusing a six-byte frame (size < kMinFrame to <=), the shortest a
// reply can be: an empty version payload still identifies the controller.
TEST_CASE("Celestron dew heater probe - a reply with an empty payload is a reply",
          "[celestron][dewheater][autodetect][fake][mutation]") {
    alpacacore::test::FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    fake.truncate_next_reply(0xFE, 0);
    celestron::CelestronDewHeaterInfo info;
    REQUIRE(celestron::probe_celestron_dew_heater_port(fake.slave_path(), info));
    CHECK(info.model == 1);
    CHECK(info.firmware.empty());
}

// Falsified by: celestron_dew_heater_scan.cpp:112 and :113 treating a missing model reply as present (!model, model)
// or an empty one as non-empty (model->empty()), which reads a model byte that is not there.
TEST_CASE("Celestron dew heater probe - a missing or empty model reply is no controller",
          "[celestron][dewheater][autodetect][fake][mutation]") {
    alpacacore::test::FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    SECTION("no model reply") { fake.drop_next_reply(0x05); }
    SECTION("an empty model reply") { fake.truncate_next_reply(0x05, 0); }
    celestron::CelestronDewHeaterInfo info;
    CHECK_FALSE(celestron::probe_celestron_dew_heater_port(fake.slave_path(), info));
    CHECK(info.port_path.empty());
}

// Falsified by: celestron_dew_heater_scan.cpp:60 writing 42 bytes instead of request.size() (the six-byte GET_VERSION
// frame) or :103 omitting the line setup, leaving the port at its old speed.
TEST_CASE("Celestron dew heater probe - the request on the wire is exactly the GET_VERSION frame",
          "[celestron][dewheater][autodetect][mutation]") {
    ScriptedPort port;
    struct termios tty {};
    REQUIRE(::tcgetattr(port.slave(), &tty) == 0);
    REQUIRE(::cfsetspeed(&tty, B9600) == 0);
    REQUIRE(::tcsetattr(port.slave(), TCSANOW, &tty) == 0);
    celestron::CelestronDewHeaterInfo info;
    CHECK_FALSE(celestron::probe_celestron_dew_heater_port(port.path(), info));  // nothing answers
    REQUIRE(::tcgetattr(port.slave(), &tty) == 0);
    CHECK(::cfgetispeed(&tty) == B115200);
    CHECK(::cfgetospeed(&tty) == B115200);
    const auto expected = celestron::encode_aux_frame(celestron::AuxFrame{
        .source = celestron::dew::kSource, .destination = celestron::dew::kIdentity, .command = 0xFE, .payload = {}});
    CHECK(port.read_all(milliseconds(50), milliseconds(2000)) == expected);
}

// Falsified by: celestron_dew_heater_scan.cpp:60 passing a write timeout of 0 or 42 ms instead of the 300 ms exchange
// timeout, so a port whose output stays full for 150 ms fails the probe.
TEST_CASE("Celestron dew heater probe - a write waits out a port that is briefly full",
          "[celestron][dewheater][autodetect][fake][mutation]") {
    alpacacore::test::FakeCelestronDewHeater fake;
    REQUIRE(fake.ok());
    WriteSeamReset reset;
    g_write_blocked_until_ns.store(0);
    alpacacore::util::tty_write_syscall_for_testing().store(write_blocked_for_a_while);
    celestron::CelestronDewHeaterInfo info;
    const bool found = celestron::probe_celestron_dew_heater_port(fake.slave_path(), info);
    alpacacore::util::tty_write_syscall_for_testing().store(nullptr);
    CHECK(found);
    CHECK(info.firmware == "1.1.1270");
}

// Falsified by: celestron_dew_heater_scan.cpp:75 treating a partial frame as whole (buffer.size() read as 42), so a
// reply that arrives in two pieces is lost.
TEST_CASE("Celestron dew heater probe - a reply split across two reads is joined",
          "[celestron][dewheater][autodetect][mutation]") {
    ScriptedPort port;
    auto controller = std::async(std::launch::async, [&] {
        if (!port.read_request(milliseconds(2000))) return false;
        const auto version = dew_reply(celestron::dew::Cmd::GetVersion, kVersion);
        port.write({version.begin(), version.begin() + 3});
        // Real time: the probe must read the first piece alone before the rest arrives.
        std::this_thread::sleep_for(milliseconds(40));
        port.write({version.begin() + 3, version.end()});
        if (!port.read_request(milliseconds(2000))) return false;
        port.write(dew_reply(celestron::dew::Cmd::GetModel, {0x01}));
        return true;
    });
    celestron::CelestronDewHeaterInfo info;
    const bool found = celestron::probe_celestron_dew_heater_port(port.path(), info);
    REQUIRE(controller.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    CHECK(controller.get());
    CHECK(found);
    CHECK(info.firmware == "1.1.1270");
}

// Falsified by: celestron_dew_heater_scan.cpp:89 restarting the 300 ms window for each read, so bus traffic for other
// devices keeps the probe waiting past its 300 ms deadline.
TEST_CASE("Celestron dew heater probe - other devices' traffic does not stretch the 300 ms deadline",
          "[celestron][dewheater][autodetect][mutation]") {
    ScriptedPort port;
    std::atomic<bool> stop{false};
    std::jthread bus([&] {
        // Frames from another device every 20 ms for 1.5 s (real time: this is the wire's pace).
        const auto noise = celestron::encode_aux_frame(
            celestron::AuxFrame{.source = 0x10, .destination = 0x20, .command = 0x01, .payload = {0x00}});
        const auto end = std::chrono::steady_clock::now() + milliseconds(1500);
        while (!stop.load() && std::chrono::steady_clock::now() < end) {
            port.write(noise);
            std::this_thread::sleep_for(milliseconds(20));
        }
    });
    const auto started = std::chrono::steady_clock::now();
    celestron::CelestronDewHeaterInfo info;
    const bool found = celestron::probe_celestron_dew_heater_port(port.path(), info);
    const auto elapsed = std::chrono::steady_clock::now() - started;
    stop.store(true);
    bus.join();
    CHECK_FALSE(found);
    CHECK(elapsed < milliseconds(1000));
}

// Falsified by: celestron_dew_heater_scan.cpp:92 reading with a 42 ms timeout instead of the time left, so a reply
// 100 ms after the request is missed.
TEST_CASE("Celestron dew heater probe - a reply within the 300 ms deadline is waited for",
          "[celestron][dewheater][autodetect][mutation]") {
    ScriptedPort port;
    auto controller = std::async(std::launch::async, [&] {
        if (!port.read_request(milliseconds(2000))) return false;
        // Real time: the reply is late on the wire, inside the probe's deadline.
        std::this_thread::sleep_for(milliseconds(100));
        port.write(dew_reply(celestron::dew::Cmd::GetVersion, kVersion));
        if (!port.read_request(milliseconds(2000))) return false;
        port.write(dew_reply(celestron::dew::Cmd::GetModel, {0x01}));
        return true;
    });
    celestron::CelestronDewHeaterInfo info;
    const bool found = celestron::probe_celestron_dew_heater_port(port.path(), info);
    REQUIRE(controller.wait_for(std::chrono::seconds(5)) == std::future_status::ready);
    CHECK(controller.get());
    CHECK(found);
}

// Falsified by: celestron_dew_heater_scan.cpp:153 reading a raw node's missing USB descriptor as present
// (descriptor read as true), which matches the tokens against a descriptor that is not there.
TEST_CASE("Celestron dew heater scan - a raw port without a USB descriptor is passed over",
          "[celestron][dewheater][autodetect][mutation]") {
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeCelestronDewHeater controller;
    REQUIRE(controller.ok());
    std::filesystem::create_symlink(controller.slave_path(), tree.dev() / "ttyUSB9");  // no sysfs entry
    CHECK(celestron::enumerate_celestron_dew_heater_ports(tree.roots()).empty());
    CHECK(controller.count(0xFE) == 0);
}

// --- Catalog factories ---

namespace {

using alpacacore::catalog::DeviceCatalog;
using alpacacore::catalog::DeviceConfig;
using alpacacore::catalog::DeviceKey;
using alpacacore::catalog::Source;

const DeviceKey kTelescope{"celestron", alpacacore::DeviceType::Telescope};
const DeviceKey kDewHeater{"celestron", alpacacore::DeviceType::Switch};

DeviceCatalog celestron_catalog() {
    DeviceCatalog catalog;
    alpacacore::catalog::register_builtin_schemas(catalog);
    alpacacore::catalog::register_builtin_factories(catalog);
    return catalog;
}

std::string config_string(const DeviceConfig& config, std::string_view key) {
    const auto* value = config.find_value(key);
    if (value == nullptr || !std::holds_alternative<std::string>(*value)) return "<absent>";
    return std::get<std::string>(*value);
}

// Clears the NexStar scan seam when a case ends.
struct NexStarScanReset {
    ~NexStarScanReset() { celestron::set_celestron_scan_for_testing(nullptr); }
};

// Clears the dew heater scan seam when a case ends.
struct DewScanSeamReset {
    ~DewScanSeamReset() { celestron::set_celestron_dew_heater_scan_hooks_for_testing({}); }
};

}  // namespace

// Falsified by: celestron_catalog.cpp:57 building the driver with alignment setting 3 instead of Equatorial, so a
// fork on a wedge reports AltAz.
TEST_CASE("Celestron catalog - an equatorial alignment puts a fork on its wedge",
          "[celestron][catalog][fake][mutation]") {
    auto handset = std::make_shared<alpacacore::test::FakeCelestronHandset>(
        alpacacore::util::default_task_clock(), alpacacore::test::CelestronTracking::EqNorth, "12AB0500,20000500#");
    handset->model_id.store(9);  // CPC fork
    alpacacore::test::FakeMountServer server(handset->responder());
    REQUIRE(server.ok());
    auto catalog = celestron_catalog();
    DeviceConfig config;
    config.set("connectionType", std::string{"network"});
    config.set("host", std::string{"127.0.0.1"});
    config.set("tcpPort", static_cast<std::int64_t>(server.port()));
    config.set("alignmentMode", std::string{"equatorial"});
    const auto normalized = catalog.normalize(kTelescope, config, Source::Api);
    REQUIRE_FALSE(normalized.rejection.has_value());
    auto device = catalog.create(kTelescope, normalized.config, 0);
    auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
    REQUIRE(telescope != nullptr);
    telescope->set_connected(true);
    CHECK(telescope->get_alignment_mode() == alpacacore::AlignmentMode::Polar);
    telescope->set_connected(false);
}

// Falsified by: celestron_catalog.cpp:68 connecting to TCP port 42 instead of the configured one, and :75 and :76
// building the CGX with an aperture or focal length of 42 m instead of the configured optics.
TEST_CASE("Celestron catalog - the CGX over WiFi gets its configured port and optics",
          "[celestron][catalog][cgx][tcp][mutation]") {
    alpacacore::test::FakeCelestronAuxTcpAdapter adapter;
    REQUIRE(adapter.ok());
    auto catalog = celestron_catalog();
    DeviceConfig config;
    config.set("protocol", std::string{"cgx-aux"});
    config.set("connectionType", std::string{"network"});
    config.set("host", std::string{"127.0.0.1"});
    config.set("tcpPort", static_cast<std::int64_t>(adapter.port()));
    config.set("siteLatitude", 45.0);
    config.set("siteLongitude", -75.0);
    config.set("apertureDiameter", 0.2);
    config.set("focalLength", 1.5);
    const auto normalized = catalog.normalize(kTelescope, config, Source::Api);
    REQUIRE_FALSE(normalized.rejection.has_value());
    auto device = catalog.create(kTelescope, normalized.config, 0);
    auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
    REQUIRE(telescope != nullptr);
    telescope->set_connected(true);
    CHECK(adapter.connections() == 1);
    CHECK(telescope->get_aperture_diameter() == 0.2);
    CHECK(telescope->get_focal_length() == 1.5);
    telescope->set_connected(false);
}

// Falsified by: celestron_catalog.cpp:78 reading an empty connection type as not empty, so the driver is built for
// serial with no port instead of auto-detecting at connect.
TEST_CASE("Celestron catalog - an empty connection type auto-detects at connect",
          "[celestron][catalog][autodetect][mutation]") {
    NexStarScanReset reset;
    std::atomic<int> scans{0};
    celestron::set_celestron_scan_for_testing([&] {
        ++scans;
        return std::vector<celestron::CelestronPortInfo>{};
    });
    auto catalog = celestron_catalog();
    DeviceConfig config;
    config.set("connectionType", std::string{""});
    auto device = catalog.create(kTelescope, config, 0);
    REQUIRE(device != nullptr);
    std::string message;
    (void)alpacacore::test::error_code_of([&] { device->set_connected(true); }, &message);
    CHECK(scans.load() == 1);
    CHECK(message.find("Celestron NexStar mount") != std::string::npos);
    CHECK_FALSE(device->get_connected());
}

// Falsified by: celestron_catalog.cpp:91 building a serial connection as a network one, so the connect looks for a
// host instead of opening the configured port.
TEST_CASE("Celestron catalog - a serial NexStar opens its configured port", "[celestron][catalog][mutation]") {
    auto catalog = celestron_catalog();
    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", std::string{"/dev/ttyUSB-celestron-cd-missing"});
    auto device = catalog.create(kTelescope, config, 0);
    REQUIRE(device != nullptr);
    std::string message;
    (void)alpacacore::test::error_code_of([&] { device->set_connected(true); }, &message);
    CHECK(message.find("/dev/ttyUSB-celestron-cd-missing") != std::string::npos);
    CHECK_FALSE(device->get_connected());
}

// Falsified by: celestron_catalog.cpp:93 building the serial link at 42 baud (read as 9600) instead of the configured
// 115200, and :95 waiting 42 ms for a reply instead of the configured response timeout.
TEST_CASE("Celestron catalog - a serial NexStar uses its configured baud rate and reply timeout",
          "[celestron][catalog][mutation]") {
    alpacacore::test::PtyPair pty("CelestronCatalogPort");
    auto catalog = celestron_catalog();
    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", pty.slave_path());
    config.set("baudRate", static_cast<std::int64_t>(115200));
    config.set("responseTimeoutMs", static_cast<std::int64_t>(400));
    auto device = catalog.create(kTelescope, config, 0);
    REQUIRE(device != nullptr);
    auto connect = std::async(std::launch::async,
                              [&] { return alpacacore::test::error_code_of([&] { device->set_connected(true); }); });
    // When each chunk of requests reaches the silent port: the first comes once the port is open and configured, the
    // next only after the first has waited out its reply timeout.
    std::vector<std::chrono::steady_clock::time_point> arrivals;
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    speed_t speed = 0;
    while (std::chrono::steady_clock::now() < end) {
        pollfd descriptor{.fd = pty.master_fd(), .events = POLLIN, .revents = 0};
        if (::poll(&descriptor, 1, 10) <= 0) continue;
        char chunk[256];
        if (::read(pty.master_fd(), chunk, sizeof(chunk)) <= 0) continue;
        const auto now = std::chrono::steady_clock::now();
        if (arrivals.empty()) {
            termios line{};
            REQUIRE(::tcgetattr(pty.keepalive_fd(), &line) == 0);
            speed = ::cfgetospeed(&line);
            arrivals.push_back(now);
        } else if (now - arrivals.back() >= milliseconds(20)) {
            arrivals.push_back(now);
            break;
        }
    }
    pty.sever();  // the cable goes: the connect ends instead of waiting out every silent request
    REQUIRE(connect.wait_for(std::chrono::seconds(30)) == std::future_status::ready);
    (void)connect.get();
    REQUIRE(arrivals.size() == 2);
    CHECK(speed == B115200);
    CHECK(arrivals[1] - arrivals[0] >= milliseconds(350));
    device->set_connected(false);
}

// Falsified by: celestron_catalog.cpp:131 building every dew heater as Manual (== "serial" read as true), so an
// auto-detect entry refuses its connect instead of scanning.
TEST_CASE("Celestron catalog - an auto-detect dew heater scans at connect",
          "[celestron][catalog][dewheater][mutation]") {
    DewScanSeamReset reset;
    std::atomic<int> scans{0};
    celestron::CelestronDewHeaterScanHooks hooks;
    hooks.enumerate = [&] {
        ++scans;
        return std::vector<std::string>{};
    };
    celestron::set_celestron_dew_heater_scan_hooks_for_testing(std::move(hooks));
    auto catalog = celestron_catalog();
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    auto device = catalog.create(kDewHeater, config, 0);
    REQUIRE(device != nullptr);
    const auto message = alpaca_error_message([&] { device->set_connected(true); }, AlpacaError::NotConnected);
    CHECK(scans.load() == 1);
    CHECK(message.find("Manual") == std::string::npos);
}

// Falsified by: celestron_catalog.cpp:142 and :144 dropping the telescope's or the dew heater's USB serial identity,
// so the attacheddevices listing never offers a Celestron port.
TEST_CASE("Celestron catalog - the telescope and the dew heater publish their USB identities",
          "[celestron][catalog][unit][mutation]") {
    const auto catalog = celestron_catalog();
    const auto tokens_of = [&](const DeviceKey& key) {
        for (const auto& identity : catalog.usb_serial_identities()) {
            if (identity.key == key) return identity.tokens;
        }
        return std::vector<std::string>{};
    };
    CHECK(tokens_of(kTelescope) == celestron::celestron_usb_tokens());
    CHECK(tokens_of(kDewHeater) == celestron::celestron_dew_heater_usb_tokens());
}

// --- Schema ---

// Falsified by: celestron_schema.cpp:64 dropping the warning and :66 leaving the saved type as it was, when a saved
// CGX entry has no USB or WiFi connection type.
TEST_CASE("Celestron schema - a saved CGX entry with no transport is read as USB, with a warning",
          "[celestron][catalog][unit][mutation]") {
    auto catalog = celestron_catalog();
    DeviceConfig config;
    config.set("protocol", std::string{"cgx-aux"});
    config.set("connectionType", std::string{"auto"});
    config.set("portPath", std::string{"/dev/ttyUSB3"});
    config.set("siteLatitude", 45.0);
    config.set("siteLongitude", -75.0);
    const auto saved = catalog.normalize(kTelescope, config, Source::Persisted);
    CHECK_FALSE(saved.rejection.has_value());
    CHECK(config_string(saved.config, "connectionType") == "serial");
    REQUIRE(saved.warnings.size() == 1);
    CHECK(saved.warnings[0] == "saved cgx-aux protocol has no USB or WiFi connection type; using serial (USB)");
}

// Falsified by: celestron_schema.cpp:69 reading a missing site longitude as present.
TEST_CASE("Celestron schema - a CGX entry needs the site longitude too", "[celestron][catalog][unit][mutation]") {
    auto catalog = celestron_catalog();
    DeviceConfig config;
    config.set("protocol", std::string{"cgx-aux"});
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", std::string{"/dev/ttyUSB3"});
    config.set("siteLatitude", 45.0);
    const auto api = catalog.normalize(kTelescope, config, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == "Direct Celestron CGX USB requires SiteLatitude and SiteLongitude");
}

// Falsified by: celestron_schema.cpp:83 dropping the warning and :87 keeping the unknown type, when a saved NexStar
// entry has a connection type this driver does not know.
TEST_CASE("Celestron schema - a saved unknown connection type is read as serial, with a warning",
          "[celestron][catalog][unit][mutation]") {
    auto catalog = celestron_catalog();
    DeviceConfig config;
    config.set("connectionType", std::string{"carrier-pigeon"});
    config.set("portPath", std::string{"/dev/ttyUSB3"});
    const auto saved = catalog.normalize(kTelescope, config, Source::Persisted);
    CHECK_FALSE(saved.rejection.has_value());
    CHECK(config_string(saved.config, "connectionType") == "serial");
    REQUIRE(saved.warnings.size() == 1);
    CHECK(saved.warnings[0].find("connectionType \"carrier-pigeon\"") != std::string::npos);
}

// Falsified by: celestron_schema.cpp:132 refusing a dew heater with no port whatever its connection (== "serial" read
// as true), or refusing a Manual one that names its port (portPath.empty() read as true).
TEST_CASE("Celestron schema - only a Manual dew heater without a port is refused",
          "[celestron][catalog][dewheater][unit][mutation]") {
    auto catalog = celestron_catalog();
    DeviceConfig automatic;
    automatic.set("connectionType", std::string{"auto"});
    CHECK_FALSE(catalog.normalize(kDewHeater, automatic, Source::Api).rejection.has_value());
    DeviceConfig manual;
    manual.set("connectionType", std::string{"serial"});
    manual.set("portPath", std::string{"/dev/ttyACM0"});
    CHECK_FALSE(catalog.normalize(kDewHeater, manual, Source::Api).rejection.has_value());
    DeviceConfig no_port;
    no_port.set("connectionType", std::string{"serial"});
    CHECK(catalog.normalize(kDewHeater, no_port, Source::Api).rejection.has_value());
}
