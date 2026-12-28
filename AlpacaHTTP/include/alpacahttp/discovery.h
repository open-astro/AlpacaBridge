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

#pragma once

#include <alpacahttp/util/socket_utils.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

#include "config.h"

namespace alpacahttp {

class Discovery {
public:
    // Per-listener socket calls allow tests to inject a failed syscall while
    // the rest of the responder uses real UDP.
    struct SocketCalls {
        std::function<int(int, int, int)> create = ::socket;
        std::function<int(int, int, int, const void*, util::SocketLen)> set_option = ::setsockopt;
        std::function<int(util::SocketHandle, fd_set*, fd_set*, fd_set*, timeval*)> select = util::socket_select;
        std::function<ssize_t(int, void*, std::size_t, int, sockaddr*, util::SocketLen*)> receive = ::recvfrom;
        std::function<ssize_t(int, const void*, std::size_t, int, const sockaddr*, util::SocketLen)> send = ::sendto;
    };

    explicit Discovery(const Config& config);
    Discovery(const Config& config, SocketCalls socket_calls);
    ~Discovery();

    // Start discovery service
    void start();

    // Stop discovery service
    void stop();

    // Check if discovery is running
    bool is_running() const { return running_; }

    // The HTTP port a probe reply advertises. Starts at config.http_port();
    // an embedder whose http_port is 0 sets the port the server actually
    // bound once it is known. While it is 0 the responder does not answer.
    // Safe to call from any thread, before or after start().
    void set_advertised_port(std::uint16_t port) { advertised_port_.store(port); }

    // Whether a received datagram is the discovery request. Public for the fuzz target.
    static bool is_discovery_probe(const std::string& datagram);

private:
    Config config_;
    const SocketCalls socket_calls_;
    std::atomic<bool> running_{false};
    std::atomic<std::uint16_t> advertised_port_;
    std::thread discovery_thread_;
    util::SocketHandle socket_fd_ = util::kInvalidSocket;

    void run_discovery();
    void handle_probe(const std::string& probe_data, const std::string& sender_address, std::uint16_t sender_port);

    static constexpr const char* ALPACA_DISCOVERY_MULTICAST_GROUP = "239.12.255.254";
};

} // namespace alpacahttp

