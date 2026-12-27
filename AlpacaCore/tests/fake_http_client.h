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

// Scripted util::HttpClient for tests (decision 0015; issue #1753). Every request answers with the scripted
// status and the body the body source returns at call time, unless a failure is scripted or a responder is set,
// which answers each request from its method, URL and form body. Thread-safe, because a
// driver calls it from its connect thread and its poll thread. It never blocks unless a test sets a delay, so a
// driver that joins its threads always gets them back (decision 0015 rule 5). The fake does not apply the libcurl
// bounds: those are tested against a loopback server in test_http_client.cpp; a get_with() or head() call's Accept
// header, body cap and conditional headers are recorded in its Request for a test to read. A call whose HttpAbort is
// set throws util::HttpAborted, before or after the scripted delay, as the libcurl client does. stall() holds the
// requests for one URL until their HttpAbort is set, release_stall(), or kStallLimit of real time, which fails the
// request as a timeout does: a driver that never ends its stalled call still gets its thread back.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "connect_hold_gate.h"

namespace alpacacore::test {

class FakeHttpClient final : public util::HttpClient {
public:
    struct Request {
        std::string method;  // "GET", "HEAD" or "PUT"
        std::string url;
        std::string form_body;
        std::chrono::milliseconds timeout{0};
        // A get_with() or head() call's options; get() and put_form() record the defaults.
        std::string accept;
        std::size_t max_body_bytes = util::kHttpMaxResponseBytes;
        std::string if_none_match;
        std::string if_modified_since;
    };

    FakeHttpClient() = default;
    explicit FakeHttpClient(std::function<std::string()> body_source) : body_source_(std::move(body_source)) {}

    util::HttpResponse get(const std::string& url, std::chrono::milliseconds timeout) override {
        return answer({"GET", url, {}, timeout, {}, util::kHttpMaxResponseBytes, {}, {}}, nullptr);
    }

    util::HttpResponse get_with(const std::string& url, std::chrono::milliseconds timeout,
                                const util::HttpGetOptions& options) override {
        return answer(with_options("GET", url, timeout, options), options.abort);
    }

    util::HttpResponse head(const std::string& url, std::chrono::milliseconds timeout,
                            const util::HttpGetOptions& options) override {
        return answer(with_options("HEAD", url, timeout, options), options.abort);
    }

    util::HttpResponse put_form(const std::string& url, const std::string& form_body,
                                std::chrono::milliseconds timeout) override {
        return answer({"PUT", url, form_body, timeout, {}, util::kHttpMaxResponseBytes, {}, {}}, nullptr);
    }

    // A non-owning handle for a factory that takes a shared_ptr: the fake must outlive every user.
    std::shared_ptr<util::HttpClient> client() {
        return std::shared_ptr<util::HttpClient>(std::shared_ptr<void>{}, this);
    }

    // The next `n` requests throw instead of answering, as a timed-out or dropped request does: an
    // AlpacaException(DriverException). A refusal is refuse_next().
    void fail_next(int n) { failures_.store(n); }

    // The next `n` requests throw util::HttpConnectRefused, as a connect to a port nothing listens on does.
    // Counted after the fail_next() failures.
    void refuse_next(int n) { refusals_.store(n); }

    // Every request sleeps this long before answering (an explicit hook; no delay by default).
    void set_delay(std::chrono::milliseconds delay) { delay_ms_.store(delay.count()); }

    // Requests whose URL holds `url_part` stall (the file comment); an empty string stalls none. A request that already
    // stalls keeps waiting.
    void stall(std::string url_part) {
        std::lock_guard<std::mutex> lock(mutex_);
        stall_url_part_ = std::move(url_part);
    }
    // Ends every stall: the stalled requests answer as scripted, and no later one stalls.
    void release_stall() {
        stall({});
        stall_releases_.fetch_add(1);
    }
    // Requests that are stalling now.
    int stalled() const { return stalled_.load(); }

    void set_status(long status) { status_.store(status); }

    void set_body_source(std::function<std::string()> body_source) {
        std::lock_guard<std::mutex> lock(mutex_);
        body_source_ = std::move(body_source);
    }

    // Answers every request from the request itself (the remotealpaca upstream, one reply per member). Replaces
    // the status and the body source; scripted failures and refusals still come first. Called outside the fake's
    // mutex, so it may call back into the fake; it must not block.
    using Responder = std::function<util::HttpResponse(const Request&)>;
    void set_responder(Responder responder) {
        std::lock_guard<std::mutex> lock(mutex_);
        responder_ = std::move(responder);
    }

    int calls() const { return calls_.load(); }

    // Requests executing now; zero once every caller has returned.
    int in_flight() const { return in_flight_.load(); }

    // The most requests that were executing at once.
    int max_in_flight() const { return max_in_flight_.load(); }

    std::vector<Request> requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requests_;
    }

private:
    static Request with_options(std::string method, const std::string& url, std::chrono::milliseconds timeout,
                                const util::HttpGetOptions& options) {
        Request request;
        request.method = std::move(method);
        request.url = url;
        request.timeout = timeout;
        request.accept = options.accept;
        request.max_body_bytes = options.max_body_bytes;
        request.if_none_match = options.if_none_match;
        request.if_modified_since = options.if_modified_since;
        return request;
    }

    static void throw_if_aborted(const util::HttpAbort* abort) {
        if (abort != nullptr && abort->aborted()) throw util::HttpAborted("scripted HTTP request aborted");
    }

    static constexpr std::chrono::seconds kStallLimit{10};

    void hold_while_stalled(const util::HttpAbort* abort) {
        const int releases = stall_releases_.load();
        const auto limit = std::chrono::steady_clock::now() + kStallLimit;
        stalled_.fetch_add(1);
        while (stall_releases_.load() == releases && (abort == nullptr || !abort->aborted()) &&
               std::chrono::steady_clock::now() < limit) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        stalled_.fetch_sub(1);
        if (std::chrono::steady_clock::now() >= limit) {
            throw AlpacaException("scripted HTTP request failure (timed out)", AlpacaError::DriverException);
        }
    }

    util::HttpResponse answer(Request request, const util::HttpAbort* abort) {
        calls_.fetch_add(1);
        InFlight guard(in_flight_, max_in_flight_);
        std::function<std::string()> source;
        Responder responder;
        const Request seen = request;
        bool stalls = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            requests_.push_back(std::move(request));
            source = body_source_;
            responder = responder_;
            stalls = !stall_url_part_.empty() && seen.url.find(stall_url_part_) != std::string::npos;
        }
        throw_if_aborted(abort);
        if (stalls) hold_while_stalled(abort);
        const auto delay = delay_ms_.load();
        if (delay > 0) {
            alpacacore::test::connect_hold(std::chrono::milliseconds(delay));  // connect_hold_gate.h
        }
        throw_if_aborted(abort);
        int pending = failures_.load();
        while (pending > 0) {
            if (failures_.compare_exchange_weak(pending, pending - 1)) {
                throw AlpacaException("scripted HTTP request failure", AlpacaError::DriverException);
            }
        }
        int refusing = refusals_.load();
        while (refusing > 0) {
            if (refusals_.compare_exchange_weak(refusing, refusing - 1)) {
                throw util::HttpConnectRefused("scripted HTTP request failure (connection refused)");
            }
        }
        if (responder) return responder(seen);
        return util::HttpResponse{status_.load(), source ? source() : std::string{}, {}};
    }

    struct InFlight {
        InFlight(std::atomic<int>& n, std::atomic<int>& peak) : n_(n) {
            const int now = n_.fetch_add(1) + 1;
            int seen = peak.load();
            while (now > seen && !peak.compare_exchange_weak(seen, now)) {
            }
        }
        ~InFlight() { n_.fetch_sub(1); }
        InFlight(const InFlight&) = delete;
        InFlight& operator=(const InFlight&) = delete;
        std::atomic<int>& n_;
    };

    mutable std::mutex mutex_;
    std::function<std::string()> body_source_;
    Responder responder_;
    std::vector<Request> requests_;
    std::string stall_url_part_;
    std::atomic<int> stall_releases_{0};
    std::atomic<int> stalled_{0};
    std::atomic<int> in_flight_{0};
    std::atomic<int> max_in_flight_{0};
    std::atomic<int> calls_{0};
    std::atomic<int> failures_{0};
    std::atomic<int> refusals_{0};
    std::atomic<long long> delay_ms_{0};
    std::atomic<long> status_{200};
};

}  // namespace alpacacore::test
