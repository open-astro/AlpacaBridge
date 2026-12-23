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

#include <alpacahttp/json_utils.h>

#include <algorithm>
#include <cctype>
#include <utility>

namespace alpacahttp {

nlohmann::json to_json(const AlpacaResponse& response) {
    nlohmann::json::object_t fields{
        {"ClientTransactionID", response.client_transaction_id},
        {"ServerTransactionID", response.server_transaction_id},
        {"ErrorNumber", response.error_number},
        {"ErrorMessage", response.error_message},
    };
    if (response.value) {
        fields.emplace("Value", *response.value);
    }
    return fields;
}

AlpacaResponse from_json(const nlohmann::json& j) {
    if (!j.is_object()) {
        return {};
    }
    const auto client_transaction_id = j.value("ClientTransactionID", std::uint32_t{0});
    const auto server_transaction_id = j.value("ServerTransactionID", std::uint32_t{0});
    const auto error_number = j.value("ErrorNumber", std::int32_t{0});
    auto error_message = j.value("ErrorMessage", std::string{});
    auto value = j.contains("Value") ? std::optional{j.at("Value")} : std::nullopt;
    return {client_transaction_id, server_transaction_id, error_number, std::move(error_message), std::move(value)};
}

namespace {
// Whether `text` opens more than kMaxJsonDepth arrays and objects at once,
// brackets inside strings not counted. Text that is not JSON may get either
// answer; the parser refuses it.
bool nested_too_deep(std::string_view text) {
    std::size_t depth = 0;
    bool in_string = false;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const char c = text[i];
        if (in_string) {
            if (c == '\\') {
                ++i;
            } else if (c == '"') {
                in_string = false;
            }
        } else if (c == '"') {
            in_string = true;
        } else if (c == '[' || c == '{') {
            if (++depth > kMaxJsonDepth) return true;
        } else if ((c == ']' || c == '}') && depth > 0) {
            --depth;
        }
    }
    return false;
}
}  // namespace

std::optional<nlohmann::json> parse_json(std::string_view json_str, std::string* error) {
    if (nested_too_deep(json_str)) {
        if (error) *error = "nested deeper than " + std::to_string(kMaxJsonDepth) + " levels";
        return std::nullopt;
    }
    try {
        return nlohmann::json::parse(json_str);
    } catch (const nlohmann::json::exception& e) {
        if (error) *error = e.what();
        return std::nullopt;
    }
}

std::uint32_t extract_client_transaction_id(const nlohmann::json& j) {
    const nlohmann::json* candidate = nullptr;
    if (j.contains("ClientTransactionID")) {
        candidate = &j["ClientTransactionID"];
    }
    if (!candidate && j.is_object()) {
        for (auto it = j.begin(); it != j.end(); ++it) {
            std::string key = it.key();
            std::transform(key.begin(), key.end(), key.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (key == "clienttransactionid") {
                candidate = &it.value();
                break;
            }
        }
    }

    if (!candidate) {
        return 0;
    }
    if (candidate->is_number_unsigned()) {
        const auto value = candidate->get<std::uint64_t>();
        return std::in_range<std::uint32_t>(value) ? static_cast<std::uint32_t>(value) : 0;
    }
    if (candidate->is_number_integer()) {
        const auto value = candidate->get<std::int64_t>();
        return std::in_range<std::uint32_t>(value) ? static_cast<std::uint32_t>(value) : 0;
    }
    return 0;
}

AlpacaResponse make_error_response(
    std::uint32_t client_tx_id,
    std::uint32_t server_tx_id,
    std::int32_t error_number,
    const std::string& error_message
) {
    return {
        .client_transaction_id = client_tx_id,
        .server_transaction_id = server_tx_id,
        .error_number = error_number,
        .error_message = error_message,
    };
}

} // namespace alpacahttp
