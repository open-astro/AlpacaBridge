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

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <curl/curl.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cstdint>
#include <exception>
#include <mutex>
#include <new>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// The libcurl implementation of util::HttpClient (decision 0023, issue #1753). The bounds came over
// unchanged from the WeeWX driver's own fetch (#1718): the body cap through CURLOPT_MAXFILESIZE_LARGE and
// the write callback, the http,https allow-list on the request and on every redirect, and the per-call
// timeout. Only GET became a choice of GET or a PUT with a form body, and get_with() a GET with its own Accept header
// and body cap (the remotealpaca camera's image, issue #2703). get_with() and head() may be conditional and aborted
// (the allsky image, issue #3761): the validators come from the header callback, the abort from the progress callback.

namespace alpacacore::util {
namespace {

// The body of one call, its cap and its handle (for the declared length).
struct CappedBody {
    std::string* body;
    std::size_t cap;
    CURL* curl;
};

std::atomic<CurlAllocFault> g_alloc_fault{CurlAllocFault::None};

// True once for an armed `fault`, which it clears.
bool take_alloc_fault(CurlAllocFault fault) {
    CurlAllocFault armed = fault;
    return g_alloc_fault.compare_exchange_strong(armed, CurlAllocFault::None);
}

// `userdata` is the CappedBody perform() sets as CURLOPT_WRITEDATA on every handle before the transfer.
std::size_t write_capped(char* ptr, std::size_t size, std::size_t nmemb, void* userdata) {
    auto* sink = static_cast<CappedBody*>(userdata);
    if (size * nmemb > sink->cap - sink->body->size()) {
        return 0;  // short count: curl aborts with CURLE_WRITE_ERROR
    }
    // No exception may leave this C callback: a full-frame body can outgrow the free memory (bad_alloc).
    try {
        if (sink->body->empty()) {
            // One allocation for a declared length (at most the cap, which MAXFILESIZE already held it to), so a
            // full-frame image body does not double its buffer as it grows.
            curl_off_t declared = -1;
            if (curl_easy_getinfo(sink->curl, CURLINFO_CONTENT_LENGTH_DOWNLOAD_T, &declared) == CURLE_OK &&
                declared > 0 && static_cast<std::size_t>(declared) <= sink->cap) {
                sink->body->reserve(static_cast<std::size_t>(declared));
            }
        }
        sink->body->append(ptr, size * nmemb);
    } catch (const std::exception&) {
        return 0;  // short count: curl aborts with CURLE_WRITE_ERROR
    }
    return size * nmemb;
}

// The final reply's validators, from the header callback. A status line starts a new reply (a redirect, or a 100
// Continue), so it clears what an earlier one sent.
struct ReplyHeaders {
    std::string* etag;
    std::string* last_modified;
};

// The value of `line` when it is the header `name` (case-insensitive), without the surrounding blanks and CRLF.
bool header_value(const char* line, std::size_t length, const std::string& name, std::string& value) {
    if (length <= name.size() || line[name.size()] != ':') return false;
    for (std::size_t i = 0; i < name.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(line[i])) != name[i]) return false;
    }
    std::size_t begin = name.size() + 1;
    std::size_t end = length;
    while (begin < end && (line[begin] == ' ' || line[begin] == '\t')) ++begin;
    while (end > begin &&
           (line[end - 1] == '\r' || line[end - 1] == '\n' || line[end - 1] == ' ' || line[end - 1] == '\t')) {
        --end;
    }
    value.assign(line + begin, end - begin);
    return true;
}

// `userdata` is the ReplyHeaders perform() sets as CURLOPT_HEADERDATA.
std::size_t read_header(char* line, std::size_t size, std::size_t nmemb, void* userdata) {
    auto* sink = static_cast<ReplyHeaders*>(userdata);
    const std::size_t length = size * nmemb;
    // No exception may leave this C callback.
    try {
        if (take_alloc_fault(CurlAllocFault::ReplyHeader)) throw std::bad_alloc();
        if (length >= 5 && std::string_view(line, 5) == "HTTP/") {
            sink->etag->clear();
            sink->last_modified->clear();
        } else if (std::string value; header_value(line, length, "etag", value)) {
            *sink->etag = std::move(value);
        } else if (header_value(line, length, "last-modified", value)) {
            *sink->last_modified = std::move(value);
        }
    } catch (const std::exception&) {
        return 0;  // short count: curl aborts with CURLE_WRITE_ERROR
    }
    return length;
}

// `clientp` is the call's HttpAbort. A non-zero return ends the transfer with CURLE_ABORTED_BY_CALLBACK; libcurl
// calls this about once a second while the transfer waits, and more often while data flows.
int check_abort(void* clientp, curl_off_t, curl_off_t, curl_off_t, curl_off_t) {
    return static_cast<const HttpAbort*>(clientp)->aborted() ? 1 : 0;
}

// A validator a call may send: no control byte (it would end the header line or the request) and not too long.
void check_validator(const std::string& value, const char* header) {
    const bool control = std::any_of(value.begin(), value.end(), [](char c) {
        const auto byte = static_cast<unsigned char>(c);
        return byte < 0x20 || byte == 0x7f;
    });
    if (control || value.size() > kHttpMaxValidatorBytes) {
        throw AlpacaException(std::string("Refusing to send an invalid ") + header + " value",
                              AlpacaError::DriverException);
    }
}

void ensure_curl_global_init() {
    static std::once_flag init_flag;
    std::call_once(init_flag, []() { curl_global_init(CURL_GLOBAL_DEFAULT); });
}

class CurlHttpClient final : public HttpClient {
public:
    explicit CurlHttpClient(std::string user_agent) : user_agent_(std::move(user_agent)) {}

    HttpResponse get(const std::string& url, std::chrono::milliseconds timeout) override {
        return perform(Method::Get, url, nullptr, timeout, HttpGetOptions{});
    }

    HttpResponse get_with(const std::string& url, std::chrono::milliseconds timeout,
                          const HttpGetOptions& options) override {
        return perform(Method::Get, url, nullptr, timeout, options);
    }

    HttpResponse head(const std::string& url, std::chrono::milliseconds timeout,
                      const HttpGetOptions& options) override {
        return perform(Method::Head, url, nullptr, timeout, options);
    }

    HttpResponse put_form(const std::string& url, const std::string& form_body,
                          std::chrono::milliseconds timeout) override {
        return perform(Method::Put, url, &form_body, timeout, HttpGetOptions{});
    }

private:
    enum class Method : std::uint8_t { Get, Head, Put };

    // One request on its own handle. A PUT sends `form_body`; a GET and a HEAD send none.
    HttpResponse perform(Method method, const std::string& url, const std::string* form_body,
                         std::chrono::milliseconds timeout, const HttpGetOptions& options) {
        check_validator(options.if_none_match, "If-None-Match");
        check_validator(options.if_modified_since, "If-Modified-Since");
        if (options.abort != nullptr && options.abort->aborted()) {
            throw HttpAborted("HTTP request aborted before it started");
        }
        ensure_curl_global_init();
        CURL* curl = take_alloc_fault(CurlAllocFault::Handle) ? nullptr : curl_easy_init();
        if (!curl) {
            throw AlpacaException("Unable to initialize HTTP client", AlpacaError::DriverException);
        }

        HttpResponse response;
        CappedBody sink{&response.body, options.max_body_bytes, curl};
        ReplyHeaders reply_headers{&response.etag, &response.last_modified};
        std::vector<std::string> lines;
        if (!options.accept.empty()) lines.push_back("Accept: " + options.accept);
        if (!options.if_none_match.empty()) lines.push_back("If-None-Match: " + options.if_none_match);
        if (!options.if_modified_since.empty()) lines.push_back("If-Modified-Since: " + options.if_modified_since);
        curl_slist* headers = nullptr;
        if (!lines.empty()) {
            const bool fault = take_alloc_fault(CurlAllocFault::Headers);
            for (const std::string& line : lines) {
                curl_slist* grown = fault ? nullptr : curl_slist_append(headers, line.c_str());
                if (!grown) {
                    curl_slist_free_all(headers);
                    curl_easy_cleanup(curl);
                    throw AlpacaException("Unable to build the HTTP request headers", AlpacaError::DriverException);
                }
                headers = grown;
            }
            curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
        }
        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
        // A GET and a HEAD follow redirects. A PUT does not: it is a command, and a redirect would send it again to
        // another URL; its 3xx comes back as the status instead.
        curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, method == Method::Put ? 0L : 1L);
        // The URL may be user-set: only http and https, also after a redirect, never file://, ldap:// etc.
        curl_easy_setopt(curl, CURLOPT_PROTOCOLS_STR, "http,https");
        curl_easy_setopt(curl, CURLOPT_REDIR_PROTOCOLS_STR, "http,https");
        curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, static_cast<long>(timeout.count()));
        // The name lookup counts too (#3918): curl runs getaddrinfo() on a thread of its own, and without this it joins
        // that thread before an expired or aborted call returns, however long the resolver stays silent. The thread
        // then ends by itself with the resolver's own timeout; it touches nothing of this call.
        curl_easy_setopt(curl, CURLOPT_QUICK_EXIT, 1L);
        // Refuses a declared Content-Length over the cap before the body arrives. A HEAD reads no body, and its
        // Content-Length is the size a GET would get: it is not held to the cap.
        if (method != Method::Head) {
            curl_easy_setopt(curl, CURLOPT_MAXFILESIZE_LARGE, static_cast<curl_off_t>(options.max_body_bytes));
        }
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_capped);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &sink);
        curl_easy_setopt(curl, CURLOPT_HEADERFUNCTION, read_header);
        curl_easy_setopt(curl, CURLOPT_HEADERDATA, &reply_headers);
        curl_easy_setopt(curl, CURLOPT_USERAGENT, user_agent_.c_str());
        if (options.abort != nullptr) {
            curl_easy_setopt(curl, CURLOPT_XFERINFOFUNCTION, check_abort);
            curl_easy_setopt(curl, CURLOPT_XFERINFODATA, const_cast<HttpAbort*>(options.abort));
            curl_easy_setopt(curl, CURLOPT_NOPROGRESS, 0L);
        }
        if (method == Method::Head) {
            curl_easy_setopt(curl, CURLOPT_NOBODY, 1L);
        }
        if (method == Method::Put && form_body != nullptr) {
            // POSTFIELDS sends the body with Content-Type application/x-www-form-urlencoded; the custom
            // request turns the POST into a PUT.
            curl_easy_setopt(curl, CURLOPT_CUSTOMREQUEST, "PUT");
            curl_easy_setopt(curl, CURLOPT_POSTFIELDSIZE_LARGE, static_cast<curl_off_t>(form_body->size()));
            curl_easy_setopt(curl, CURLOPT_POSTFIELDS, form_body->c_str());
        }

        const CURLcode result = curl_easy_perform(curl);
        if (result != CURLE_OK) {
            std::string message = "HTTP request failed: ";
            message += curl_easy_strerror(result);
            // CURLE_COULDNT_CONNECT also covers an unreachable host or network, which a Wi-Fi drop restores; only
            // the connect's own ECONNREFUSED says nothing listens there (decision 0009 point 2(a)).
            long os_errno = 0;
            curl_easy_getinfo(curl, CURLINFO_OS_ERRNO, &os_errno);
            curl_easy_cleanup(curl);
            curl_slist_free_all(headers);
            if (result == CURLE_ABORTED_BY_CALLBACK) {
                throw HttpAborted("HTTP request aborted");
            }
            if (result == CURLE_COULDNT_CONNECT && os_errno == ECONNREFUSED) {
                throw HttpConnectRefused(message + " (connection refused)");
            }
            if (result == CURLE_COULDNT_CONNECT || result == CURLE_COULDNT_RESOLVE_HOST) {
                throw HttpNotSent(message);
            }
            throw AlpacaException(message, AlpacaError::DriverException);
        }
        curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &response.status);
        const char* content_type = nullptr;
        if (curl_easy_getinfo(curl, CURLINFO_CONTENT_TYPE, &content_type) == CURLE_OK && content_type != nullptr) {
            response.content_type = content_type;
        }
        curl_easy_cleanup(curl);
        curl_slist_free_all(headers);
        return response;
    }

    std::string user_agent_;
};

}  // namespace

void set_curl_alloc_fault_for_testing(CurlAllocFault fault) { g_alloc_fault.store(fault); }

std::shared_ptr<HttpClient> make_curl_http_client(std::string user_agent) {
    return std::make_shared<CurlHttpClient>(std::move(user_agent));
}

}  // namespace alpacacore::util
