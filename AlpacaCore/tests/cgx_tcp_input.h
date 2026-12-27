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

#include <alpacacore/vendor/celestron/celestron_cgx_protocol_wrapper.h>
#include <sys/socket.h>

#include <cstdint>
#include <vector>

#include "driver_rig.h"
#include "fake_celestron_aux_tcp_adapter.h"

namespace alpacacore::test {

// A send by the adapter can finish before the bytes reach the client. Observe the client's receive
// queue without consuming the input that the next exchange or resync must drain.
class CgxTcpInput {
public:
    vendor::celestron::detail::CgxIoOps observe() {
        auto io = vendor::celestron::detail::cgx_posix_io();
        io.set_nonblocking = [this, configure = io.set_nonblocking](int fd) {
            client_ = fd;
            return configure(fd);
        };
        return io;
    }

    void inject(FakeCelestronAuxTcpAdapter& adapter, const std::vector<std::uint8_t>& bytes) const {
        REQUIRE(client_ >= 0);
        adapter.inject(bytes);
        std::vector<std::uint8_t> queued(bytes.size());
        REQUIRE(wait_until([&] {
            return ::recv(client_, queued.data(), queued.size(), MSG_PEEK | MSG_DONTWAIT) ==
                   static_cast<ssize_t>(bytes.size());
        }));
        REQUIRE(queued == bytes);
    }

private:
    int client_ = -1;  // borrowed from the protocol for this connection
};

}  // namespace alpacacore::test
