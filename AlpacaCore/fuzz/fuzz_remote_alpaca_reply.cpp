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

// The HTTP replies of an upstream Alpaca server, through the HttpClient seam: the JSON reader and every typed Value
// read, or the ImageBytes decoder. The input's first byte picks which: 'I' an ImageBytes body, anything else JSON.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/vendor/remotealpaca/remote_alpaca_client.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <string>

namespace {

using alpacacore::vendor::remotealpaca::RemoteAlpacaClient;

class OneReply : public alpacacore::util::HttpClient {
public:
    alpacacore::util::HttpResponse reply;

    alpacacore::util::HttpResponse get(const std::string&, std::chrono::milliseconds) override { return reply; }
    alpacacore::util::HttpResponse get_with(const std::string&, std::chrono::milliseconds,
                                            const alpacacore::util::HttpGetOptions&) override {
        return reply;
    }
    alpacacore::util::HttpResponse head(const std::string&, std::chrono::milliseconds,
                                        const alpacacore::util::HttpGetOptions&) override {
        return reply;
    }
    alpacacore::util::HttpResponse put_form(const std::string&, const std::string&,
                                            std::chrono::milliseconds) override {
        return reply;
    }
};

// A refused reply is an AlpacaException; any other exception ends the run as a finding.
template <class Read>
void read(const Read& call) {
    try {
        call();
    } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): the documented refusal
    }
}

void require(bool ok) {
    if (!ok) std::abort();
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    if (size == 0) return 0;
    const bool image = data[0] == 'I';
    auto http = std::make_shared<OneReply>();
    http->reply.status = 200;
    http->reply.body.assign(reinterpret_cast<const char*>(data) + 1, size - 1);
    http->reply.content_type = image ? "application/imagebytes" : "application/json";
    RemoteAlpacaClient client(http, {"127.0.0.1", 11111, "camera", 0}, 1);

    read([&] { (void)client.get_image_array(alpacacore::util::kHttpMaxResponseBytes, std::chrono::seconds(1)); });
    if (image) return 0;
    read([&] { (void)client.get_bool("connected"); });
    read([&] { (void)client.get_int("state"); });
    read([&] { require(std::isfinite(client.get_double("temperature"))); });
    read([&] { (void)client.get_string("name"); });
    read([&] { (void)client.get_string_list("names"); });
    read([&] { (void)client.get_int_list("offsets"); });
    read([&] {
        for (const auto& [low, high] : client.get_rate_list("axisrates")) {
            require(std::isfinite(low) && std::isfinite(high));
        }
    });
    read([&] { (void)client.get_utc_time("utcdate"); });
    return 0;
}
