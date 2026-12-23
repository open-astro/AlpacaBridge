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
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>

#include "response.h"

namespace alpacahttp {

// Convert AlpacaResponse to JSON
nlohmann::json to_json(const AlpacaResponse& response);

// Parse JSON to AlpacaResponse
AlpacaResponse from_json(const nlohmann::json& j);

// The deepest nesting parse_json() accepts. No request needs more than a few levels.
inline constexpr std::size_t kMaxJsonDepth = 64;

// Parse the JSON of a request body. Empty for invalid JSON and for one nested
// deeper than kMaxJsonDepth; `error`, when given, then says why. Use this for
// every request body: copying and writing a json value recurse once per level,
// so 64 KiB of '[' would overflow the stack of a worker.
std::optional<nlohmann::json> parse_json(std::string_view json_str, std::string* error = nullptr);

// Extract transaction ID from JSON request
std::uint32_t extract_client_transaction_id(const nlohmann::json& j);

// Build error response
AlpacaResponse make_error_response(
    std::uint32_t client_tx_id,
    std::uint32_t server_tx_id,
    std::int32_t error_number,
    const std::string& error_message
);

// Build success response with value
template<typename T>
AlpacaResponse make_success_response(
    std::uint32_t client_tx_id,
    std::uint32_t server_tx_id,
    const T& value
) {
    return {
        .client_transaction_id = client_tx_id,
        .server_transaction_id = server_tx_id,
        .value = std::optional<nlohmann::json>{value},
    };
}

} // namespace alpacahttp

