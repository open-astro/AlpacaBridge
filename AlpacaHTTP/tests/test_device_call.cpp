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

// DeviceCall (the per-request parameter, envelope and error-policy module of
// the device dispatchers) on a parsed Request: no Router, no driver.
//
// Every case carries a "Falsified by:" line naming the mutation of
// device_call.cpp that turns it red.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/last_exposure.h>
#include <alpacacore/util/logging.h>
#include <alpacahttp/request.h>
#include <alpacahttp/response.h>
#include <alpacahttp/util/error_mapping.h>

#include <cstdint>
#include <iostream>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "../src/http/device_call.h"
#include "test_assert.h"

namespace {

using alpacahttp::DeviceCall;
using alpacahttp::Response;

constexpr std::uint32_t kServerTx = 77;
constexpr int kInvalidValue = 0x401;
constexpr int kDriverError = 0x500;

// `target` is the request target with its query string. A non-empty body is
// sent with the given content type.
std::unique_ptr<alpacahttp::Request> make(const std::string& verb, const std::string& target,
                                          const std::string& body = std::string(),
                                          const std::string& content_type = "application/x-www-form-urlencoded") {
    auto request = std::make_unique<alpacahttp::Request>();
    std::ostringstream raw;
    raw << verb << " " << target << " HTTP/1.1\r\nHost: localhost\r\n";
    if (!body.empty()) {
        raw << "Content-Type: " << content_type << "\r\nContent-Length: " << body.size() << "\r\n";
    }
    raw << "\r\n" << body;
    EXPECT(request->parse(raw.str()));
    return request;
}

std::unique_ptr<alpacahttp::Request> put_json(const std::string& body) {
    return make("PUT", "/api/v1/telescope/0/x", body, "application/json");
}

std::unique_ptr<alpacahttp::Request> put_form(const std::string& body) {
    return make("PUT", "/api/v1/telescope/0/x", body);
}

nlohmann::json envelope(const Response& response) {
    const auto json = nlohmann::json::parse(response.body(), nullptr, false);
    EXPECT(json.is_object());
    return json;
}

template <typename Fn>
bool throws_bad_request(Fn&& fn, const std::string& message) {
    try {
        fn();
    } catch (const alpacahttp::RequestNotInterpretable& e) {
        return message == e.what();
    }
    return false;
}

// Falsified by: reordering find_raw to try the JSON body before the query string.
void case_query_before_json() {
    auto request = make("PUT", "/x?Tracking=true", "{\"Tracking\":false}", "application/json");
    DeviceCall call(*request, kServerTx);
    EXPECT(call.get_bool("Tracking") == true);
    // A PUT query name matches in any case, unlike a body name, and wins over a form body too.
    auto miscased = make("PUT", "/x?tracking=true", "Tracking=false");
    EXPECT(DeviceCall(*miscased, kServerTx).get_bool("Tracking") == true);
}

// Issue #3922: "Value" is a parameter of its own (SetSwitchValue), never another name for a missing one.
// Falsified by: find_raw() taking the body's "Value" when the named parameter is missing.
void case_value_is_no_alias() {
    const auto missing = [](const DeviceCall& call) {
        EXPECT(throws_bad_request([&] { call.get_double("Rate"); }, "Missing parameter: Rate"));
        EXPECT(throws_bad_request([&] { call.get_int("Position"); }, "Missing parameter: Position"));
        EXPECT(throws_bad_request([&] { call.get_bool("Tracking"); }, "Missing parameter: Tracking"));
        EXPECT(throws_bad_request([&] { call.get_string("Name"); }, "Missing parameter: Name"));
        EXPECT(call.get_double("Value") == 1.0);
    };
    const auto json = put_json("{\"Value\":1}");
    missing(DeviceCall(*json, kServerTx));
    const auto form = put_form("Value=1");
    missing(DeviceCall(*form, kServerTx));
}

// Falsified by: trying the form body before the JSON body in find_raw (the body is JSON and holds a form pair).
void case_json_before_form() {
    auto request = put_json("{\"Position\":3,\"x\":\"&Position=4&\"}");
    DeviceCall call(*request, kServerTx);
    EXPECT(call.get_int("Position") == 3);
    EXPECT(call.form_field("Position") == std::optional<std::string>("4"));
}

// Falsified by: dropping url_decode of the name or of the value in find_form_pair.
void case_form_decoded() {
    auto request = put_form("Site%4Catitude=-33.856784&Name=a%20b+c");
    DeviceCall call(*request, kServerTx);
    EXPECT(call.get_double("SiteLatitude") == -33.856784);
    EXPECT(call.get_string("Name") == "a b c");
}

constexpr const char* kCaseHint = " (names in a PUT body are case sensitive)";

// Issue #3991, Alpaca API Reference s2.2.3 (PUT form) and s2.2.2 (GET query).
void case_form_name_is_case_sensitive() {
    auto request = put_form("sitelatitude=1&RAW=true&BinX=2&binx=3");
    DeviceCall call(*request, kServerTx);
    EXPECT(throws_bad_request([&] { call.get_double("SiteLatitude"); },
                              std::string("Missing parameter: SiteLatitude") + kCaseHint));
    // An optional parameter in another casing is refused too, never read as absent.
    EXPECT(throws_bad_request([&] { call.form_field("Raw"); }, std::string("Missing parameter: Raw") + kCaseHint));
    EXPECT(throws_bad_request([&] { call.find_bool("Raw"); }, std::string("Missing parameter: Raw") + kCaseHint));
    // The exact name wins over another casing beside it, whichever comes first.
    EXPECT(call.get_int("BinX") == 2);
    EXPECT(call.get_int("binx") == 3);
    EXPECT(!alpacahttp::get_form_value(request->body(), "SiteLatitude").has_value());

    auto query = make("GET", "/x?sitelatitude=1");
    EXPECT(DeviceCall(*query, kServerTx).get_double("SiteLatitude") == 1.0);
}

// Falsified by: find_*() returning a default instead of nullopt, or get_*() not throwing on nullopt.
void case_missing_parameter() {
    auto request = put_form("Other=1");
    DeviceCall call(*request, kServerTx);
    EXPECT(throws_bad_request([&] { call.get_double("Rate"); }, "Missing parameter: Rate"));
    EXPECT(throws_bad_request([&] { call.get_int("Rate"); }, "Missing parameter: Rate"));
    EXPECT(throws_bad_request([&] { call.get_bool("Rate"); }, "Missing parameter: Rate"));
    EXPECT(throws_bad_request([&] { call.get_string("Rate"); }, "Missing parameter: Rate"));
    EXPECT(!call.find_double("Rate").has_value());
    EXPECT(!call.find_int("Rate").has_value());
    EXPECT(!call.find_bool("Rate").has_value());
    EXPECT(!call.find_string("Rate").has_value());
    auto bare = make("GET", "/x");
    DeviceCall bare_call(*bare, kServerTx);
    EXPECT(throws_bad_request([&] { bare_call.get_int("Position"); }, "Missing parameter: Position"));
}

// Falsified by: letting parse_double_value accept "nan" or hex floats; changing the 400 texts.
void case_unparsable_parameter() {
    auto query = make("GET", "/x?Rate=nan&Position=0.5&Tracking=maybe");
    DeviceCall call(*query, kServerTx);
    EXPECT(throws_bad_request([&] { call.get_double("Rate"); }, "Invalid value for parameter: Rate"));
    EXPECT(throws_bad_request([&] { call.get_int("Position"); }, "Invalid value for parameter: Position"));
    EXPECT(throws_bad_request([&] { call.get_bool("Tracking"); }, "Invalid value for parameter: Tracking"));
    // A JSON value of the wrong type, and a fractional or out-of-int JSON integer.
    auto json = put_json("{\"Rate\":true,\"Position\":0.5,\"Big\":4294967296,\"Tracking\":3,\"Name\":4}");
    DeviceCall json_call(*json, kServerTx);
    EXPECT(throws_bad_request([&] { json_call.get_double("Rate"); }, "Invalid JSON value for parameter: Rate"));
    EXPECT(throws_bad_request([&] { json_call.get_int("Position"); }, "Invalid value for parameter: Position"));
    EXPECT(throws_bad_request([&] { json_call.get_int("Big"); }, "Invalid value for parameter: Big"));
    EXPECT(throws_bad_request([&] { json_call.get_bool("Tracking"); }, "Invalid JSON value for parameter: Tracking"));
    EXPECT(throws_bad_request([&] { json_call.get_string("Name"); }, "Invalid JSON value for parameter: Name"));
    // find_*() still throws for a present but unparsable value.
    EXPECT(throws_bad_request([&] { call.find_double("Rate"); }, "Invalid value for parameter: Rate"));
}

// run() answers a missing or unparsable parameter with HTTP 400 text/plain, the message as the body.
// Falsified by: answering RequestNotInterpretable with the 200 envelope in run().
void case_run_bad_request_is_400_text() {
    auto request = put_form("");
    DeviceCall call(*request, kServerTx);
    const auto response = call.run("test method", [&]() -> Response {
        call.get_int("Position");
        return call.ok_void();
    });
    EXPECT(response.status_code() == 400);
    EXPECT(response.get_header("Content-Type") == "text/plain");
    EXPECT(response.body() == "Missing parameter: Position");

    auto bad = make("GET", "/x?Position=abc");
    DeviceCall bad_call(*bad, kServerTx);
    const auto bad_response = bad_call.run("test method", [&]() -> Response {
        bad_call.get_int("Position");
        return bad_call.ok_void();
    });
    EXPECT(bad_response.status_code() == 400);
    EXPECT(bad_response.body() == "Invalid value for parameter: Position");
}

// A value that parses but the body refuses stays HTTP 200 with 0x401, never 400.
// Falsified by: catching AlpacaException(InvalidValue) as a bad request in run().
void case_run_invalid_value_stays_200() {
    auto request = make("PUT", "/x?ClientTransactionID=5", "Position=99");
    DeviceCall call(*request, kServerTx);
    const auto response = call.run("test method", [&]() -> Response {
        const int position = call.get_int("Position");
        throw alpacacore::AlpacaException("Position " + std::to_string(position) + " out of range",
                                          alpacacore::AlpacaError::InvalidValue);
    });
    EXPECT(response.status_code() == 200);
    const auto json = envelope(response);
    EXPECT(json["ErrorNumber"] == kInvalidValue);
    EXPECT(json["ErrorMessage"] == "Position 99 out of range");
}

// Falsified by: returning the raw AlpacaException code instead of map_error_code, or omitting a transaction id.
void case_run_alpaca_exception_mapped_with_both_ids() {
    auto request = make("GET", "/x?ClientTransactionID=42");
    DeviceCall call(*request, kServerTx);
    const auto response = call.run("test method", [&]() -> Response {
        throw alpacacore::AlpacaException("not connected", alpacacore::AlpacaError::NotConnected);
    });
    EXPECT(response.status_code() == 200);
    const auto json = envelope(response);
    EXPECT(json["ErrorNumber"] == 0x407);
    EXPECT(json["ErrorMessage"] == "not connected");
    EXPECT(json["ClientTransactionID"] == 42);
    EXPECT(json["ServerTransactionID"] == kServerTx);
    // A driver-specific number (0x500 to 0xFFF) goes out unchanged (issue #3922, decision 0023 rule 5).
    for (const int code : {0x501, 0x5AB, 0xFFF}) {
        const auto own = call.run("test method", [&]() -> Response { throw alpacacore::AlpacaException("own", code); });
        EXPECT(envelope(own)["ErrorNumber"] == code);
    }
    const auto past = call.run("test method", [&]() -> Response { throw alpacacore::AlpacaException("odd", 0x1000); });
    EXPECT(envelope(past)["ErrorNumber"] == kDriverError);
    // An unmapped number collapses to the driver error.
    const auto other = call.run("test method", [&]() -> Response { throw alpacacore::AlpacaException("odd", 0x4ff); });
    EXPECT(envelope(other)["ErrorNumber"] == kDriverError);
}

// A foreign exception is DriverError with its own text; the message is not guessed into another code.
// Falsified by: reinstating the substring guess (an invalid_argument whose text says "invalid value" mapping to 0x401).
void case_run_std_exception_is_driver_error() {
    auto request = make("GET", "/x");
    DeviceCall call(*request, kServerTx);
    const auto response =
        call.run("test method", [&]() -> Response { throw std::invalid_argument("invalid value: not connected"); });
    EXPECT(response.status_code() == 200);
    const auto json = envelope(response);
    EXPECT(json["ErrorNumber"] == kDriverError);
    EXPECT(json["ErrorMessage"] == "invalid value: not connected");
    EXPECT(json["ServerTransactionID"] == kServerTx);
}

// The outer handle_device catch and the management handlers map foreign exceptions with
// exception_to_error_code; its text-based guess is gone.
// Falsified by: reinstating the substring tail in exception_to_error_code (this text mapping to 0x401 or 0x407).
void case_exception_to_error_code_ignores_text() {
    EXPECT(alpacahttp::util::exception_to_error_code(std::invalid_argument("invalid value: not connected")) ==
           kDriverError);
    EXPECT(alpacahttp::util::exception_to_error_code(
               alpacacore::AlpacaException("x", alpacacore::AlpacaError::NotConnected)) == 0x407);
}

// ok() and ok_void() build the success envelope with both ids and no error.
// Falsified by: swapping the two ids in ok(); giving ok_void() a Value.
void case_ok_envelope() {
    auto request = make("GET", "/x?ClientTransactionID=9");
    DeviceCall call(*request, kServerTx);
    const auto number = envelope(call.ok(12.5));
    EXPECT(number["Value"] == 12.5);
    EXPECT(number["ErrorNumber"] == 0);
    EXPECT(number["ClientTransactionID"] == 9);
    EXPECT(number["ServerTransactionID"] == kServerTx);
    EXPECT(envelope(call.ok(std::string("abc")))["Value"] == "abc");
    const auto none = envelope(call.ok_void());
    EXPECT(!none.contains("Value"));
    EXPECT(none["ClientTransactionID"] == 9);
}

// case: success_head is the ok_void envelope without its closing brace
// success_head() is the ok_void() envelope without its closing brace, ids in the same order.
// Falsified by: swapping the two ids in success_head(); dropping ErrorMessage; closing the brace.
void case_success_head() {
    auto request = make("GET", "/x?ClientTransactionID=9");
    DeviceCall call(*request, kServerTx);
    EXPECT(call.success_head() ==
           "{\"ClientTransactionID\":9,\"ServerTransactionID\":77,\"ErrorNumber\":0,\"ErrorMessage\":\"\"");
    EXPECT(nlohmann::json::parse(call.success_head() + "}") == envelope(call.ok_void()));
}

// Falsified by: parsing the body per read (body_parse_count grows with each get_*) or re-parsing on a failed parse.
void case_body_parsed_once() {
    auto good = put_json("{\"A\":1,\"B\":2.5,\"C\":true,\"D\":\"x\"}");
    DeviceCall good_call(*good, kServerTx);
    EXPECT(good_call.get_int("A") == 1);
    EXPECT(good_call.get_double("B") == 2.5);
    EXPECT(good_call.get_bool("C") == true);
    EXPECT(good_call.get_string("D") == "x");
    EXPECT(good_call.json_field("A") != nullptr);
    EXPECT(good_call.body_parse_count() == 1);

    // A malformed JSON body fails exactly once, however many parameters are read.
    auto bad = put_form("A=1&B=2&C=true");
    DeviceCall bad_call(*bad, kServerTx);
    EXPECT(bad_call.get_int("A") == 1);
    EXPECT(bad_call.get_int("B") == 2);
    EXPECT(bad_call.get_bool("C") == true);
    EXPECT(!bad_call.find_int("Missing").has_value());
    EXPECT(bad_call.body_parse_count() == 1);

    // GET without a body never parses.
    auto get = make("GET", "/x?A=1");
    DeviceCall get_call(*get, kServerTx);
    EXPECT(get_call.get_int("A") == 1);
    EXPECT(get_call.body_parse_count() == 0);
}

// ClientTransactionID with today's precedence.
// Falsified by: reading the query on PUT, the body on GET, or dropping the form branch.
void case_client_transaction_id() {
    auto put_json_request = make("PUT", "/x?ClientTransactionID=1", "{\"ClientTransactionID\":11}", "application/json");
    EXPECT(DeviceCall(*put_json_request, kServerTx).client_tx_id() == 11);
    auto put_form_request = make("PUT", "/x?ClientTransactionID=1", "ClientTransactionID=22&A=1");
    EXPECT(DeviceCall(*put_form_request, kServerTx).client_tx_id() == 22);
    // In another casing a body ID is ignored, form or JSON (#3991); a GET query name matches in any.
    auto put_form_miscased = put_form("clienttransactionid=22&A=1");
    EXPECT(DeviceCall(*put_form_miscased, kServerTx).client_tx_id() == 0);
    auto put_json_miscased = put_json("{\"clientTransactionID\":11}");
    EXPECT(DeviceCall(*put_json_miscased, kServerTx).client_tx_id() == 0);
    auto get_miscased = make("GET", "/x?clienttransactionid=34");
    EXPECT(DeviceCall(*get_miscased, kServerTx).client_tx_id() == 34);
    auto get_request = make("GET", "/x?ClientTransactionID=33", "");
    EXPECT(DeviceCall(*get_request, kServerTx).client_tx_id() == 33);
    auto put_empty = make("PUT", "/x?ClientTransactionID=44");
    EXPECT(DeviceCall(*put_empty, kServerTx).client_tx_id() == 0);
    auto get_none = make("GET", "/x");
    EXPECT(DeviceCall(*get_none, kServerTx).client_tx_id() == 0);
    auto negative = make("GET", "/x?ClientTransactionID=-1");
    EXPECT(DeviceCall(*negative, kServerTx).client_tx_id() == 0);
    EXPECT(DeviceCall(*get_request, kServerTx).server_tx_id() == kServerTx);
}

// #1693: an escape without two hex digits stays literal in the GET query and the PUT form;
// a valid escape in the last two characters still decodes; '+' is still a space.
// Falsified by: decoding "%4G"/"%of" through strtol again in either url_decode copy, or
// tightening the "i + 2 < size" bound so "a%20" stops decoding.
void case_url_decode_invalid_and_trailing_escapes() {
    auto q1 = make("GET", "/x?Parameters=50%off");
    EXPECT(q1->get_query_param("Parameters") == "50%off");
    auto q2 = make("GET", "/x?P=%4G&Q=%&R=%4&S=a+b%2Bc");
    EXPECT(q2->get_query_param("P") == "%4G");
    EXPECT(q2->get_query_param("Q") == "%");
    EXPECT(q2->get_query_param("R") == "%4");
    EXPECT(q2->get_query_param("S") == "a b+c");
    auto q3 = make("GET", "/x?ClientID=1&%zz=2");
    EXPECT(q3->has_query_param("%zz"));
    auto q4 = make("GET", "/x?N=a%20");
    EXPECT(q4->get_query_param("N") == "a ");

    auto f1_req = put_form("Parameters=50%off&P=%4G&Q=%&S=a+b%2Bc");
    DeviceCall f1(*f1_req, kServerTx);
    EXPECT(f1.form_field("Parameters").value_or("<none>") == "50%off");
    EXPECT(f1.form_field("P").value_or("<none>") == "%4G");
    EXPECT(f1.form_field("Q").value_or("<none>") == "%");
    EXPECT(f1.form_field("S").value_or("<none>") == "a b+c");
    auto f3_req = put_form("%zz=2");
    DeviceCall f3(*f3_req, kServerTx);
    EXPECT(f3.form_field("%zz").value_or("<none>") == "2");
    auto f4_req = put_form("N=a%20");
    DeviceCall f4(*f4_req, kServerTx);
    EXPECT(f4.form_field("N").value_or("<none>") == "a ");
}

// A LastExposure getter read before any image is an ICameraV4 InvalidOperation the client asked for: HTTP 200, 0x40B,
// logged at DEBUG, never ERROR (issue #2182).
// Falsified by: util::LastExposure::require_valid() throwing a plain AlpacaException instead of asked_too_early().
void case_run_last_exposure_early_read_logs_debug() {
    // case: LastExposure early read is logged at DEBUG (#2182)
    namespace logging = alpacacore::logging;
    struct Restore {
        logging::LogLevel level = logging::get_log_level();
        logging::LogSink sink = logging::get_log_sink();
        ~Restore() {
            logging::set_log_sink(sink);
            logging::set_log_level(level);
        }
    } restore;
    std::vector<logging::LogLevel> levels;
    logging::set_log_level(logging::LogLevel::Debug);
    logging::set_log_sink([&](logging::LogLevel level, std::string_view, std::string_view message) {
        if (message.find("No image has been successfully acquired yet") != std::string_view::npos) {
            levels.push_back(level);
        }
    });
    const alpacacore::util::LastExposure fresh;
    auto request = make("GET", "/x?ClientTransactionID=5");
    DeviceCall call(*request, kServerTx);
    for (int getter = 0; getter < 2; ++getter) {
        levels.clear();
        const auto response = call.run("camera method", [&]() -> Response {
            if (getter == 0) {
                (void)fresh.duration();
            } else {
                (void)fresh.start_time();
            }
            return call.ok_void();
        });
        EXPECT(response.status_code() == 200);
        EXPECT(envelope(response).value("ErrorNumber", 0) == 0x40B);
        EXPECT(levels.size() == 1);
        EXPECT(levels.empty() || levels.front() == logging::LogLevel::Debug);
    }
}

}  // namespace

int main() {
    {
        // case: an empty ClientTransactionID or one with trailing text reads as 0 (#2897)
        for (const char* target : {"/x?ClientTransactionID=", "/x?ClientTransactionID=12abc"}) {
            auto request = make("GET", target);
            EXPECT(DeviceCall(*request, kServerTx).client_tx_id() == 0);
        }
        EXPECT(alpacahttp::parse_client_transaction_id("12abc") == 0);
        EXPECT(alpacahttp::parse_client_transaction_id("12") == 12);
    }
    {
        // case: a duplicated query parameter keeps its first value, as the form body does (#2292)
        auto q = make("GET", "/x?Position=1&position=2&Position=3");
        EXPECT(q->get_query_param("Position") == "1");
        auto f_req = put_form("Position=1&position=2&Position=3");
        DeviceCall f(*f_req, kServerTx);
        EXPECT(f.form_field("Position").value_or("<none>") == "1");
    }
    case_url_decode_invalid_and_trailing_escapes();
    case_query_before_json();
    case_value_is_no_alias();
    case_json_before_form();
    case_form_decoded();
    {
        // case: a PUT form name matches in its exact casing only and a GET query name in any (#3991)
        case_form_name_is_case_sensitive();
    }
    case_missing_parameter();
    case_unparsable_parameter();
    case_run_bad_request_is_400_text();
    case_run_invalid_value_stays_200();
    case_run_alpaca_exception_mapped_with_both_ids();
    case_run_std_exception_is_driver_error();
    case_run_last_exposure_early_read_logs_debug();
    case_exception_to_error_code_ignores_text();
    case_ok_envelope();
    case_success_head();
    case_body_parsed_once();
    case_client_transaction_id();
    std::cout << "test_device_call: all checks passed\n";
    return 0;
}
