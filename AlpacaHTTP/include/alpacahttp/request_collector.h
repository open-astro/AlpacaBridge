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

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace alpacahttp {

// Collects the bytes of one connection until a whole HTTP request has arrived:
// the headers, then exactly Content-Length body bytes. It does no I/O and
// never waits, so the reactor can feed it and a worker gets only complete
// requests. Bytes past the end of a request (a pipelining client) stay and
// begin the next one.
class RequestCollector {
public:
    enum class State : std::uint8_t {
        Idle,      // no byte of a request yet
        Headers,   // the end of the headers has not arrived
        Body,      // the body has not arrived in full
        Complete,  // take() returns the request
        Refused,   // refusal() is the answer; the connection must close after it
    };

    // The answer to a request that is malformed, too large or too slow. The
    // texts are string literals.
    struct Refusal {
        int status{0};
        const char* reason{""};
        const char* body{""};
    };

    // Adds received bytes. Ignored once a request is refused.
    State append(std::string_view bytes);

    // Refuses the request in progress and frees what was collected of it.
    void refuse(int status, const char* reason, const char* body);

    // Moves the complete request out and starts on the bytes that follow it.
    // Call it only in State::Complete, then read state() again.
    std::string take();

    State state() const { return state_; }
    const Refusal& refusal() const { return refusal_; }

    // Memory the collected bytes take.
    std::size_t held_bytes() const { return bytes_.capacity(); }

private:
    void advance();
    // Reads the framing out of the header block that ends at `header_end`.
    void frame_body(std::size_t header_end);

    std::string bytes_;
    State state_{State::Idle};
    // Where the search for the end of the headers goes on, so a client that
    // sends one byte at a time does not make each byte cost a full scan.
    std::size_t scanned_{0};
    // Size of the whole request, known once its headers are in.
    std::size_t request_size_{0};
    Refusal refusal_;
};

}  // namespace alpacahttp
