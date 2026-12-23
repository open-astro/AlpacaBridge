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

#include <alpacahttp/request.h>
#include <alpacahttp/request_collector.h>

#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <string>
#include <utility>

namespace alpacahttp {

namespace {

// Upper bound on the request line + headers; larger header blocks are
// rejected before any body is read.
constexpr std::size_t kMaxHeaderBytes = std::size_t{64} * 1024;

constexpr std::string_view kHeaderEnd = "\r\n\r\n";

}  // namespace

RequestCollector::State RequestCollector::append(std::string_view bytes) {
    if (state_ != State::Refused) {
        bytes_.append(bytes);
        advance();
    }
    return state_;
}

void RequestCollector::refuse(int status, const char* reason, const char* body) {
    refusal_ = {status, reason, body};
    state_ = State::Refused;
    std::string().swap(bytes_);
}

std::string RequestCollector::take() {
    std::string rest = bytes_.substr(request_size_);
    bytes_.resize(request_size_);
    std::string request = std::exchange(bytes_, std::move(rest));
    state_ = State::Idle;
    scanned_ = 0;
    advance();
    return request;
}

void RequestCollector::advance() {
    if (state_ == State::Idle || state_ == State::Headers) {
        // Skip any empty line(s) before the request line. RFC 7230 §3.5 says a
        // server SHOULD do this, and on a persistent connection it matters:
        // several client stacks leave a stray CRLF on the wire after a body,
        // and Request::parse rejects an empty request line. The padding is no
        // request, so a connection that sent nothing else is still idle.
        std::size_t skip = 0;
        while (bytes_.compare(skip, 2, "\r\n") == 0) {
            skip += 2;
        }
        if (skip > 0) {
            bytes_.erase(0, skip);
            scanned_ = 0;
        }
        if (bytes_.empty()) {
            // Freed, so an idle connection holds no buffer.
            std::string().swap(bytes_);
            state_ = State::Idle;
            return;
        }
        state_ = State::Headers;

        const std::size_t header_end = bytes_.find(kHeaderEnd, scanned_);
        // Without a terminator the whole buffer is header so far; with one,
        // only the bytes before it are.
        if (std::min(header_end, bytes_.size()) > kMaxHeaderBytes) {
            refuse(431, "Request Header Fields Too Large", "Request headers too large");
            return;
        }
        if (header_end == std::string::npos) {
            // The terminator may be cut in two by the end of what arrived.
            scanned_ = bytes_.size() - std::min(bytes_.size(), kHeaderEnd.size() - 1);
            return;
        }
        frame_body(header_end);
        if (state_ == State::Refused) {
            return;
        }
    }
    state_ = bytes_.size() < request_size_ ? State::Body : State::Complete;
}

void RequestCollector::frame_body(std::size_t header_end) {
    // Refuse lines Request::parse would read differently from the
    // exact-name scan below (whitespace before the colon, a leading
    // space, a bare CR or LF in the request line or a header line), so
    // the body framing cannot desync (#1692).
    const std::size_t request_line_end = bytes_.find("\r\n");
    if (std::string_view(bytes_).substr(0, request_line_end).find_first_of("\r\n") != std::string_view::npos) {
        refuse(400, "Bad Request", "Invalid request line");
        return;
    }
    for (std::size_t start = request_line_end; start < header_end;) {
        start += 2;
        const std::size_t eol = bytes_.find("\r\n", start);
        if (!Request::header_line_ok(std::string_view(bytes_).substr(start, eol - start))) {
            refuse(400, "Bad Request", "Invalid header name");
            return;
        }
        start = eol;
    }

    // Case-insensitive names.
    std::string headers = bytes_.substr(0, header_end + 2);
    std::transform(headers.begin(), headers.end(), headers.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    // Reject Transfer-Encoding outright: this server frames request
    // bodies from Content-Length only, so a chunked body would be read
    // as a zero-length body and its chunk framing left on the wire. That
    // was harmless while every connection closed after one request; on a
    // persistent connection those bytes are parsed as the NEXT request,
    // which desynchronizes the stream (the client gets its response plus
    // a spurious 400) and is request-smuggling-shaped behind any
    // intermediary that does understand chunked. 501 is the honest
    // answer for a transfer coding we do not implement (RFC 7230 §3.3.1);
    // the connection closes because we cannot know where the body ended.
    if (headers.find("\r\ntransfer-encoding:") != std::string::npos) {
        refuse(501, "Not Implemented", "Transfer-Encoding is not supported");
        return;
    }

    std::size_t content_length = 0;
    constexpr std::string_view kContentLength = "\r\ncontent-length:";
    auto pos = headers.find(kContentLength);
    if (pos != std::string::npos) {
        // Reject duplicate Content-Length headers outright (RFC 7230 §3.3.2)
        // instead of one layer using the first and another the last.
        if (headers.find(kContentLength, pos + 1) != std::string::npos) {
            refuse(400, "Bad Request", "Duplicate Content-Length");
            return;
        }
        pos += kContentLength.size();
        std::string value = headers.substr(pos, headers.find("\r\n", pos) - pos);
        // Trim surrounding whitespace
        value.erase(0, value.find_first_not_of(" \t"));
        value.erase(value.find_last_not_of(" \t") + 1);
        try {
            std::size_t consumed = 0;
            content_length = std::stoul(value, &consumed);
            if (consumed != value.size()) {
                throw std::invalid_argument("trailing garbage");
            }
        } catch (...) {
            refuse(400, "Bad Request", "Invalid Content-Length");
            return;
        }
        if (content_length > Request::kMaxBodyBytes) {
            refuse(413, "Payload Too Large", "Request body too large");
            return;
        }
    }
    request_size_ = header_end + kHeaderEnd.size() + content_length;
}

}  // namespace alpacahttp
