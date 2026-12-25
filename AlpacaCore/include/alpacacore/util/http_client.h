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

// The one outbound HTTP seam an AlpacaCore vendor uses (decision 0023, issue #1753). A vendor reaches
// HTTP only through this interface; no vendor file names libcurl. The production implementation is
// make_curl_http_client(); tests inject the scripted FakeHttpClient (AlpacaCore/tests/fake_http_client.h)
// and the [stress] runs wrap it in LockedHttpClient (AlpacaCore/tests/locked_http_client.h), per
// decision 0015.
//
// Every call is bounded the way decision 0007 asks of an outbound client: the response body is capped
// (at kHttpMaxResponseBytes, unless a get_with() call sets its own cap), only http and https are allowed
// on the request and on every redirect, and each call has its own timeout. A get_with() or head() call may
// also be conditional (If-None-Match, If-Modified-Since) and may be aborted from another thread (issue #3761).

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>

namespace alpacacore::util {

// The response body cap. A larger declared Content-Length is refused before the body arrives, and a body
// that grows past it without one is cut off and refused.
inline constexpr std::size_t kHttpMaxResponseBytes = std::size_t{1024} * 1024;

struct HttpResponse {
    long status = 0;           // the final HTTP status, after any redirect
    std::string body;          // at most the call's body cap (kHttpMaxResponseBytes unless get_with() sets one)
    std::string content_type;  // the reply's Content-Type header, empty when it sent none
    // The final reply's validators, empty when it sent none (a redirect's own are not kept). A later call sends
    // them back as HttpGetOptions::if_none_match and if_modified_since. The new members carry their own initialisers,
    // so a brace-initialised response that lists only the first three stays warning-free.
    std::string etag{};           // the ETag header, as sent (quotes and any W/ prefix kept)
    std::string last_modified{};  // the Last-Modified header, as sent
};

// Ends a get_with() or head() call in flight from another thread: abort() makes the call throw HttpAborted within
// about a second, and a call started while it is set throws at once without connecting. The caller owns it, keeps it
// alive for the call and clears it with reset() before reusing it. Safe to call from any thread.
//
// A caller whose own state says when a call must end passes it as `also`: the call then ends while abort() was called
// or `also` is true, and nothing has to be reset. It runs on the thread of the call, about once a second, so it takes
// no lock and does not throw.
class HttpAbort {
public:
    HttpAbort() = default;
    explicit HttpAbort(std::function<bool()> also) : also_(std::move(also)) {}
    HttpAbort(const HttpAbort&) = delete;
    HttpAbort& operator=(const HttpAbort&) = delete;
    ~HttpAbort() = default;

    void abort() { aborted_.store(true); }
    void reset() { aborted_.store(false); }
    bool aborted() const { return aborted_.load() || (also_ && also_()); }

private:
    std::atomic<bool> aborted_{false};
    const std::function<bool()> also_;
};

// What get_with() changes for one GET: an Accept header (empty sends the client's default) and the body cap, which
// replaces kHttpMaxResponseBytes for that call. The caller sizes the cap for the largest reply it expects (the
// remotealpaca camera's full-frame ImageBytes reply, issue #2703); every other bound stays as get() has it.
// head() takes the same options; it reads no body, so its cap does not matter.
struct HttpGetOptions {
    std::string accept;
    std::size_t max_body_bytes = kHttpMaxResponseBytes;
    // A conditional request (issue #3761): each is sent as its header when not empty, normally a previous reply's
    // HttpResponse::etag and last_modified. A server that still has that version answers 304 with no body. A value
    // with a control byte (CR, LF, NUL and the like) or over kHttpMaxValidatorBytes is refused before anything is sent.
    std::string if_none_match{};
    std::string if_modified_since{};
    // When set, the call can be aborted from another thread through it (HttpAbort). Not owned.
    const HttpAbort* abort = nullptr;
};

// The longest If-None-Match or If-Modified-Since value a call sends.
inline constexpr std::size_t kHttpMaxValidatorBytes = 1024;

// The connection to the server was not made (no address, no route, a refused connect), so the request was not sent. A
// connect that runs into the call's timeout is not this type: curl reports it as the timeout of any other call.
class HttpNotSent : public AlpacaException {
public:
    explicit HttpNotSent(const std::string& message) : AlpacaException(message, AlpacaError::DriverException) {}
};

// Nothing listens at the host and port: the connect was refused (ECONNREFUSED). A DriverException like any other
// call with no response, so a caller that does not care catches AlpacaException; a caller that treats a refused
// connection as positive evidence the server is gone (decision 0009 point 2(a), issue #1753) catches this type. An
// unreachable host or network, a timeout and a dropped connection are not this type.
class HttpConnectRefused : public HttpNotSent {
public:
    explicit HttpConnectRefused(const std::string& message) : HttpNotSent(message) {}
};

// The call was ended through its HttpAbort. A DriverException like any other call with no response; a caller that
// aborted on purpose (a Disconnect) catches this type to tell it from a failure.
class HttpAborted : public AlpacaException {
public:
    explicit HttpAborted(const std::string& message) : AlpacaException(message, AlpacaError::DriverException) {}
};

class HttpClient {
public:
    virtual ~HttpClient() = default;

    // GET `url`. Throws AlpacaException(DriverException) when no response arrives: a transport error, the
    // timeout, a body over the cap, or a scheme other than http and https on the request or a redirect; a
    // refused connection throws HttpConnectRefused, the same code. An HTTP error status is not thrown; the
    // caller reads HttpResponse::status.
    virtual HttpResponse get(const std::string& url, std::chrono::milliseconds timeout) = 0;

    // get() with `options`: the Accept header it sends, its own body cap, the conditional headers and the abort.
    // Same errors as get(), and HttpAborted when aborted.
    virtual HttpResponse get_with(const std::string& url, std::chrono::milliseconds timeout,
                                  const HttpGetOptions& options) = 0;

    // HEAD `url` with `options` (Accept, the conditional headers, the abort; not the body cap): the status, the
    // Content-Type and the validators of the reply, with an empty body. Redirects are followed as by get(). Same
    // errors as get(), and HttpAborted when aborted.
    virtual HttpResponse head(const std::string& url, std::chrono::milliseconds timeout,
                              const HttpGetOptions& options) = 0;

    // PUT `form_body` (application/x-www-form-urlencoded, already encoded) to `url`. Same bounds and
    // errors as get(), but a redirect is not followed: a PUT is a command, so the 3xx comes back as the
    // status rather than the command being sent again to another URL.
    virtual HttpResponse put_form(const std::string& url, const std::string& form_body,
                                  std::chrono::milliseconds timeout) = 0;

protected:
    HttpClient() = default;
    HttpClient(const HttpClient&) = default;
    HttpClient& operator=(const HttpClient&) = default;
};

// The libcurl client. Each call uses its own curl handle, so one client is safe to share between threads.
// `user_agent` is sent on every request.
std::shared_ptr<HttpClient> make_curl_http_client(std::string user_agent);

// Test seam (#2896): the next request of a make_curl_http_client() client fails as if libcurl ran out of memory
// building its handle (Handle) or its request headers (Headers), or as if copying a reply header ran out of memory
// (ReplyHeader, issue #3761). One-shot: it clears itself when it fires.
enum class CurlAllocFault : std::uint8_t { None, Handle, Headers, ReplyHeader };
void set_curl_alloc_fault_for_testing(CurlAllocFault fault);

}  // namespace alpacacore::util
