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

// The request framing the reactor uses, without a socket.

#include <alpacahttp/request.h>
#include <alpacahttp/request_collector.h>

#include <cstdlib>
#include <iostream>
#include <string>

#define EXPECT(cond)                                                                      \
    do {                                                                                  \
        if (!(cond)) {                                                                    \
            std::cerr << "EXPECT failed: " #cond " at " __FILE__ ":" << __LINE__ << "\n"; \
            std::abort();                                                                 \
        }                                                                                 \
    } while (0)

using alpacahttp::RequestCollector;
using State = RequestCollector::State;

int main() {
    const std::string get = "GET / HTTP/1.1\r\nHost: x\r\n\r\n";
    const std::string put = "PUT / HTTP/1.1\r\nHost: x\r\ncontent-LENGTH: \t 5 \r\n\r\nhello";

    {
        // case: a request that arrives one byte at a time is complete at its last byte
        RequestCollector collector;
        for (std::size_t i = 0; i < put.size(); ++i) {
            const State state = collector.append(put.substr(i, 1));
            const std::size_t received = i + 1;
            const State wanted = received == put.size()       ? State::Complete
                                 : received >= put.size() - 5 ? State::Body
                                                              : State::Headers;
            EXPECT(state == wanted);
        }
        EXPECT(collector.take() == put);
        EXPECT(collector.state() == State::Idle);
        EXPECT(collector.held_bytes() < 64);
    }

    {
        // case: the bytes past one request begin the next one
        RequestCollector collector;
        EXPECT(collector.append(get + "\r\n" + put + get + "GET /b") == State::Complete);
        EXPECT(collector.take() == get);
        EXPECT(collector.state() == State::Complete);
        EXPECT(collector.take() == put);
        EXPECT(collector.take() == get);
        EXPECT(collector.state() == State::Headers);
        EXPECT(collector.append(" HTTP/1.1\r\n\r\n") == State::Complete);
        EXPECT(collector.take() == "GET /b HTTP/1.1\r\n\r\n");
    }

    {
        // case: empty lines alone are no request
        RequestCollector collector;
        EXPECT(collector.append("\r\n\r\n\r\n") == State::Idle);
        EXPECT(collector.append("\r") == State::Headers);
        EXPECT(collector.append("\n") == State::Idle);
        EXPECT(collector.append(get) == State::Complete);
        EXPECT(collector.take() == get);
    }

    {
        // case: a refusal frees the bytes and ignores later ones
        RequestCollector collector;
        EXPECT(collector.append("PUT / HTTP/1.1\r\nContent-Length: 60000\r\n\r\n" + std::string(50000, 'a')) ==
               State::Body);
        EXPECT(collector.held_bytes() >= 50000);
        collector.refuse(408, "Request Timeout", "late");
        EXPECT(collector.held_bytes() < 64);
        EXPECT(collector.append(std::string(50000, 'a')) == State::Refused);
        EXPECT(collector.held_bytes() < 64);
        EXPECT(collector.refusal().status == 408);
        EXPECT(std::string(collector.refusal().reason) == "Request Timeout");
        EXPECT(std::string(collector.refusal().body) == "late");
    }

    {
        // case: a request that cannot be framed is refused from its headers
        const struct {
            std::string request;
            int status;
            const char* body;
        } refused[] = {
            {"GET /\n HTTP/1.1\r\n\r\n", 400, "Invalid request line"},
            {"GET / HTTP/1.1\r\nHost : x\r\n\r\n", 400, "Invalid header name"},
            {"GET / HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\n", 501, "Transfer-Encoding is not supported"},
            {"GET / HTTP/1.1\r\nContent-Length: 1\r\nContent-Length: 1\r\n\r\n", 400, "Duplicate Content-Length"},
            {"GET / HTTP/1.1\r\nContent-Length: 1x\r\n\r\n", 400, "Invalid Content-Length"},
            {"GET / HTTP/1.1\r\nContent-Length:\r\n\r\n", 400, "Invalid Content-Length"},
            {"GET / HTTP/1.1\r\nContent-Length: " + std::to_string(alpacahttp::Request::kMaxBodyBytes + 1) + "\r\n\r\n",
             413, "Request body too large"},
            {"GET / HTTP/1.1\r\nX: " + std::string(65 * 1024, 'a'), 431, "Request headers too large"},
            {"GET / HTTP/1.1\r\nX: " + std::string(65 * 1024, 'a') + "\r\n\r\n", 431, "Request headers too large"},
        };
        for (const auto& bad : refused) {
            RequestCollector collector;
            EXPECT(collector.append(bad.request) == State::Refused);
            EXPECT(collector.refusal().status == bad.status);
            EXPECT(std::string(collector.refusal().body) == bad.body);
        }
    }

    std::cout << "All request collector tests passed\n";
    return 0;
}
