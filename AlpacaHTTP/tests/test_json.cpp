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

#include <alpacacore/util/error_handling.h>
#include <alpacahttp/json_utils.h>
#include <alpacahttp/response.h>
#include <alpacahttp/util/error_mapping.h>

#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "test_assert.h"

using namespace alpacahttp;

int main() {
    std::cout << "Testing JSON utilities...\n";

    // Test creating error response
    auto error_response = make_error_response(123, 456, 1024, "Test error");
    EXPECT(error_response.client_transaction_id == 123);
    EXPECT(error_response.server_transaction_id == 456);
    EXPECT(error_response.error_number == 1024);
    EXPECT(error_response.error_message == "Test error");

    // Test JSON serialization
    auto json = to_json(error_response);
    EXPECT(json["ClientTransactionID"] == 123);
    EXPECT(json["ServerTransactionID"] == 456);
    EXPECT(json["ErrorNumber"] == 1024);
    EXPECT(json["ErrorMessage"] == "Test error");

    // Test success response with value
    auto success_response = make_success_response(789, 101112, true);
    EXPECT(success_response.client_transaction_id == 789);
    EXPECT(success_response.server_transaction_id == 101112);
    EXPECT(success_response.error_number == 0);
    EXPECT(success_response.value.has_value());
    EXPECT(success_response.value->is_boolean());
    EXPECT(success_response.value->get<bool>() == true);

    // Test JSON parsing
    auto parsed = from_json(json);
    EXPECT(parsed.client_transaction_id == 123);
    EXPECT(parsed.server_transaction_id == 456);
    EXPECT(parsed.error_number == 1024);

    // A string Value that happens to look like JSON must stay a string — the
    // old to_json re-parsed strings, which corrupted e.g. numeric-string
    // properties into numbers (wrong ASCOM type).
    auto numeric_string = make_success_response(1, 2, std::string("12345"));
    auto numeric_string_json = to_json(numeric_string);
    EXPECT(numeric_string_json["Value"].is_string());
    EXPECT(numeric_string_json["Value"] == "12345");

    auto bool_string = make_success_response(1, 2, std::string("true"));
    EXPECT(to_json(bool_string)["Value"].is_string());

    // A structured Value is emitted as real JSON, not an escaped string.
    nlohmann::json arr = nlohmann::json::array({"DeviceType", "Vendor"});
    auto array_response = make_success_response(1, 2, arr);
    auto array_json = to_json(array_response);
    EXPECT(array_json["Value"].is_array());
    EXPECT(array_json["Value"].size() == 2);

    {
        // case: Alpaca JSON envelopes keep structured and null values and default absent fields
        const auto document = parse_json(R"({"ClientTransactionID":17,"ErrorMessage":"example","Value":[1,true]})");
        EXPECT(document.has_value());
        const auto envelope = from_json(*document);
        EXPECT(envelope.client_transaction_id == 17);
        EXPECT(envelope.server_transaction_id == 0);
        EXPECT(envelope.error_number == 0);
        EXPECT(envelope.error_message == "example");
        EXPECT(envelope.value.has_value());
        EXPECT(*envelope.value == nlohmann::json::array({1, true}));

        const auto null_value = from_json({{"Value", nullptr}});
        EXPECT(null_value.value.has_value());
        EXPECT(null_value.value->is_null());
        const auto no_value = from_json(nlohmann::json::object());
        EXPECT(!no_value.value.has_value());
        EXPECT(!to_json(no_value).contains("Value"));
        EXPECT(!make_success_response(17, 18, std::nullopt).value.has_value());
        EXPECT(!from_json(nlohmann::json::array()).value.has_value());
        EXPECT(!parse_json("{"));
    }

    {
        // case: JSON transaction IDs match mixed-case keys and prefer the canonical spelling
        EXPECT(extract_client_transaction_id({{"cLiEnTtRaNsAcTiOnId", 37}}) == 37);
        EXPECT(extract_client_transaction_id({{"CLIENTTRANSACTIONID", 84}, {"ClientTransactionID", 12}}) == 12);
        EXPECT(extract_client_transaction_id({{"not_a_transaction_id", 15}}) == 0);
        EXPECT(extract_client_transaction_id(nlohmann::json::array({7})) == 0);
    }

    {
        // case: JSON transaction IDs enforce the uint32 bounds for signed and unsigned values
        constexpr auto maximum = std::numeric_limits<std::uint32_t>::max();
        const auto get_id = [](const nlohmann::json& value) {
            return extract_client_transaction_id({{"ClientTransactionID", value}});
        };
        EXPECT(get_id(std::int64_t{maximum}) == maximum);
        EXPECT(get_id(std::uint64_t{maximum}) == maximum);
        EXPECT(get_id(std::int64_t{maximum} + 1) == 0);
        EXPECT(get_id(std::uint64_t{maximum} + 1) == 0);
        EXPECT(get_id(std::numeric_limits<std::uint64_t>::max()) == 0);
        EXPECT(get_id(-1) == 0);
        EXPECT(get_id(12.0) == 0);
        EXPECT(get_id("12") == 0);
        EXPECT(get_id(true) == 0);
    }

    {
        // case: request JSON nested past 64 levels is refused and brackets in strings do not count
        const auto nested = [](std::size_t depth) { return std::string(depth, '[') + std::string(depth, ']'); };
        std::string error;
        EXPECT(parse_json(nested(kMaxJsonDepth), &error).has_value() && error.empty());
        EXPECT(!parse_json(nested(kMaxJsonDepth + 1), &error).has_value());
        EXPECT(error == "nested deeper than 64 levels");
        EXPECT(!parse_json(nested(30000)).has_value());
        // Many arrays side by side are not deep, nor are brackets inside a string.
        EXPECT(
            parse_json(R"({"a":[[],[],[]],"b":"\"[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[["})")
                .has_value());
        EXPECT(!parse_json("]{", &error).has_value() && error.find("parse error") != std::string::npos);
    }

    {
        // case: Alpaca errors retain their standard numbers and messages
        namespace AE = alpacacore::AlpacaError;
        using util::exception_to_error_code;
        using util::map_error_message;
        constexpr std::pair<std::int32_t, std::string_view> errors[]{
            {AE::InvalidValue, "Invalid value"},
            {AE::ValueNotSet, "Value not set"},
            {AE::NotConnected, "Not connected"},
            {AE::NotImplemented, "Not implemented"},
            {AE::InvalidWhileParked, "Invalid while parked"},
            {AE::InvalidWhileSlaved, "Invalid while slaved"},
            {AE::InvalidOperation, "Invalid operation"},
            {AE::ActionNotImplemented, "Action not implemented"},
            {AE::NotInCacheException, "Not in cache"},
            {AE::OperationCancelled, "Operation cancelled"},
            {AE::DriverException, "Driver error"},
        };
        for (const auto& [code, message] : errors) {
            EXPECT(exception_to_error_code(alpacacore::AlpacaException("device message", code)) == code);
            EXPECT(map_error_message(code) == message);
        }
        constexpr std::int32_t unknown_error = -1;
        EXPECT(map_error_message(AE::Success) == "Success");
        EXPECT(map_error_message(unknown_error) == "Unknown error");
        EXPECT(exception_to_error_code(alpacacore::AlpacaException("unknown", unknown_error)) == AE::DriverException);
        EXPECT(exception_to_error_code(std::runtime_error("Not connected")) == AE::DriverException);
    }

    std::cout << "All JSON tests passed!\n";
    return 0;
}

