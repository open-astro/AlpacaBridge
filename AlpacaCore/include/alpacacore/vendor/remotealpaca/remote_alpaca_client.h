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

// The client for one device of an upstream Alpaca server (decision 0023, issue #1753 slice 2): the
// remotealpaca vendor's wire protocol, built on util::HttpClient. A later slice builds the proxied device
// drivers on it; this one has no driver, no catalog entry and no device type.
//
// Rules:
//   1. Every call sends this client's own ClientID and the next ClientTransactionID (1, 2, ...), never a
//      caller's. Parameter names are sent as the caller writes them, which is the canonical Alpaca casing
//      ("Brightness", "SensorName"); ClientID and ClientTransactionID are written that way here.
//   2. A reply whose ErrorNumber is not zero throws AlpacaException with that number unchanged and the
//      upstream's ErrorMessage prefixed with "<host>:<port>: " (decision 0023 rule 5).
//   3. No usable reply throws RemoteTransportError (DriverException): the HTTP call failed or timed out, the
//      status was not 200, the body is not an Alpaca JSON object, or Value is missing or of the wrong type.
//      The driver decides whether that is a lost link (NotConnected) or one failed call. A refused connection
//      (nothing listens at the host and port) is the subclass RemoteConnectRefused, which a driver takes as a lost
//      link at once (decision 0023).
//   4. One call at a time per client: calls are serialized on the client's own mutex.
//   5. The reply's JSON is parsed inside the wrapper; no JSON type appears in this header
//      (decision 0013 section 4).
//   6. get_image_array() (the remotealpaca camera, issue #2703) is the one call that does not hold the client's mutex
//      across its request: it takes its ClientTransactionID under the mutex and then runs beside the other calls. A
//      full frame can take a minute to arrive; holding the mutex that long would hold the driver's poll off until
//      its frame aged past the loss bound, a lost link from a download. It asks for ImageBytes, with its own body cap
//      and timeout, and decodes the reply here. It is also the one call a driver can end from another thread, through
//      an HttpAbort: an ended call throws RemoteCallAborted, which says nothing about the link.

#include <alpacacore/camera_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace alpacacore::vendor::remotealpaca {

// The per-call timeout. Fixed, not a config field (#1753 maintainer decision, 2026-11-16).
inline constexpr std::chrono::milliseconds kRemoteCallTimeout{5000};

// One device on an upstream Alpaca server.
struct UpstreamDevice {
    std::string host;         // a name, an IPv4 address or an IPv6 address, without brackets or a scheme
    int port = 0;             // 1 to 65535
    std::string device_type;  // the Alpaca path segment, lower case: "observingconditions"
    int device_number = 0;    // the upstream's own device number, 0 or more
};

// No usable Alpaca reply arrived (rule 3). Always DriverException.
class RemoteTransportError : public AlpacaException {
public:
    explicit RemoteTransportError(const std::string& message)
        : AlpacaException(message, AlpacaError::DriverException) {}
};

// The upstream refused the connection (util::HttpConnectRefused): nothing listens at its host and port. Positive
// evidence the upstream is gone (decision 0009 point 2(a)); still a DriverException.
class RemoteConnectRefused : public RemoteTransportError {
public:
    explicit RemoteConnectRefused(const std::string& message) : RemoteTransportError(message) {}
};

// The call went out and no usable reply came (no reply, or one that is not an Alpaca JSON object with an ErrorNumber),
// so the upstream may have run the command. Not for a call that was never sent, nor for an HTTP error status.
class RemoteReplyLost : public RemoteTransportError {
public:
    explicit RemoteReplyLost(const std::string& message) : RemoteTransportError(message) {}
};

// The caller ended the call through its HttpAbort (rule 6). Not a RemoteTransportError: the upstream did nothing wrong,
// so a driver never takes it as a failed call or a lost link.
class RemoteCallAborted : public AlpacaException {
public:
    explicit RemoteCallAborted(const std::string& message) : AlpacaException(message, AlpacaError::DriverException) {}
};

// Name and value pairs, in the order they are sent. Names in canonical Alpaca casing.
using RemoteParams = std::vector<std::pair<std::string, std::string>>;

class RemoteAlpacaClient {
public:
    // Throws AlpacaException(InvalidValue) for an empty or malformed host, a port outside 1 to 65535, a
    // device type that is not lower-case letters, or a negative device number. `timeout` is for tests;
    // the vendor passes kRemoteCallTimeout.
    RemoteAlpacaClient(std::shared_ptr<util::HttpClient> http, UpstreamDevice upstream, std::uint32_t client_id,
                       std::chrono::milliseconds timeout = kRemoteCallTimeout);

    RemoteAlpacaClient(const RemoteAlpacaClient&) = delete;
    RemoteAlpacaClient& operator=(const RemoteAlpacaClient&) = delete;

    // GET `member` (lower case, as in the URL) and return its Value as the named type. A JSON number with
    // a fraction, or outside int, is a transport error for get_int().
    bool get_bool(std::string_view member, const RemoteParams& params = {});
    int get_int(std::string_view member, const RemoteParams& params = {});
    double get_double(std::string_view member, const RemoteParams& params = {});
    std::string get_string(std::string_view member, const RemoteParams& params = {});
    std::vector<std::string> get_string_list(std::string_view member, const RemoteParams& params = {});
    // An array of whole numbers inside int, as get_int() reads each one.
    std::vector<int> get_int_list(std::string_view member, const RemoteParams& params = {});
    // An array of {"Minimum": x, "Maximum": y} objects of finite numbers, as (minimum, maximum) pairs (a Telescope's
    // AxisRates).
    std::vector<std::pair<double, double>> get_rate_list(std::string_view member, const RemoteParams& params = {});

    // A string Value that is a UTC time in the ASCOM form (CCYY-MM-DDThh:mm:ss, optional fractional seconds and Z);
    // any other string is a transport error.
    std::chrono::system_clock::time_point get_utc_time(std::string_view member, const RemoteParams& params = {});

    // GET imagearray with Accept: application/imagebytes (rule 6): the body capped at `max_body_bytes`, the call
    // timed out at `timeout`. An ImageBytes reply is decoded into this server's row-major ImageArray (the wire is
    // x-major); its ErrorNumber passes through as rule 2 says. A JSON reply (an upstream that does not serve
    // ImageBytes, or answers an error in JSON) of at most util::kHttpMaxResponseBytes is read for its ErrorNumber; a
    // JSON image is a transport error (a full frame as JSON text is far too large to parse here). Every other failure
    // is a RemoteTransportError, as rule 3. `abort`, when not null, ends the call within about a second of being set
    // (RemoteCallAborted); a call that starts while it is set sends nothing.
    ImageArray get_image_array(std::size_t max_body_bytes, std::chrono::milliseconds timeout,
                               const util::HttpAbort* abort = nullptr);

    // PUT `member` with a form body; a Value in the reply is ignored.
    void put(std::string_view member, const RemoteParams& params = {});
    // The same with its own timeout, for a call that is sent again (UpstreamProxy::put_stop()).
    void put(std::string_view member, const RemoteParams& params, std::chrono::milliseconds timeout);

    const UpstreamDevice& upstream() const { return upstream_; }
    std::uint32_t client_id() const { return client_id_; }

    // "http://<host>:<port>/api/v1/<type>/<number>/<member>", the host in brackets when it is IPv6.
    std::string member_url(std::string_view member) const;

private:
    enum class Verb : std::uint8_t { Get, Put };
    struct Reply;
    Reply call(Verb verb, std::string_view member, const RemoteParams& params);  // at timeout_
    Reply call(Verb verb, std::string_view member, const RemoteParams& params, std::chrono::milliseconds timeout);
    // The form body or query: `params`, then ClientID and the next ClientTransactionID. Under call_mutex_.
    std::string encoded_locked(const RemoteParams& params);
    // The reply's ErrorNumber (rule 2) and its JSON object (rule 3).
    Reply reply_of(const util::HttpResponse& response, const std::string& name) const;

    std::shared_ptr<util::HttpClient> http_;
    UpstreamDevice upstream_;
    std::uint32_t client_id_;
    std::chrono::milliseconds timeout_;
    std::string prefix_;  // "<host>:<port>: "
    std::mutex call_mutex_;
    std::uint32_t next_transaction_id_ = 1;  // under call_mutex_
};

}  // namespace alpacacore::vendor::remotealpaca
