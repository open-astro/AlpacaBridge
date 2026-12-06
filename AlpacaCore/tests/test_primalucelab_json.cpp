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

// The PrimaLuceLab wrapper's private JSON reader (primalucelab_json.h): what it accepts, what it refuses, the
// lookups the wrapper makes, and the string literals it writes into requests.

#include <optional>
#include <string>
#include <string_view>

#include "../src/vendors/primalucelab/primalucelab_json.h"
#include "catch2_compat.h"

namespace json = alpacacore::vendor::primalucelab::json;

namespace {
std::optional<std::string> text_of(std::string_view doc) {
    const auto v = json::parse(doc);
    return v ? v->as_text() : std::nullopt;
}
}  // namespace

TEST_CASE("PrimaLuceLab JSON - values parse as the firmware sends them", "[primalucelab][json][unit]") {
    SECTION("literals") {
        const auto doc = json::parse(R"( {"a": true, "b": false, "c": null} )");
        REQUIRE(doc);
        CHECK(doc->find("a")->type() == json::Value::Type::Bool);
        CHECK(doc->find("b")->type() == json::Value::Type::Bool);
        CHECK(doc->find("c")->type() == json::Value::Type::Null);
        CHECK_FALSE(doc->find("a")->as_text());  // not text
        CHECK_FALSE(doc->find("c")->as_number());
    }
    SECTION("numbers keep their text") {
        CHECK(json::parse("-12.5e1")->as_number() == Catch::Approx(-125.0));
        CHECK(json::parse("+7")->as_number() == Catch::Approx(7.0));
        CHECK(text_of("217418") == "217418");
        CHECK_FALSE(json::parse("-"));      // a sign alone
        CHECK_FALSE(json::parse("1e999"));  // not finite
    }
    SECTION("escapes") {
        CHECK(text_of(R"("q\"b\\s\/n\nr\rt\tb\bf\f")") == std::string("q\"b\\s/n\nr\rt\tb\bf\f"));
        CHECK(text_of(R"("\u0041\u004a\u006b\u00e9")") == "AJk?");  // ASCII kept, the rest replaced
        CHECK(text_of(R"("\u004A")") == "J");
    }
    SECTION("empty object and array, nested arrays") {
        const auto doc = json::parse(R"({"o": {}, "a": [], "l": [1, {"k": "v"}, ["deep"]]})");
        REQUIRE(doc);
        CHECK(doc->find("o")->is_object());
        CHECK(doc->find("a")->type() == json::Value::Type::Array);
        CHECK(doc->find("l")->type() == json::Value::Type::Array);
    }
}

TEST_CASE("PrimaLuceLab JSON - malformed text is refused", "[primalucelab][json][unit]") {
    const char* bad[] = {
        "",             // nothing
        "   ",          // whitespace only
        "{",            // open object
        "{\"a\"",       // key without colon
        "{\"a\" 1}",    // missing colon
        "{\"a\":}",     // missing value
        "{\"a\":1",     // unterminated
        "{\"a\":1 x}",  // junk after a member
        "{a:1}",        // bare key
        "{\"a",         // key never closed
        "[1",           // open array
        "[",            // open array, nothing in it
        "[1 2]",        // missing comma
        "[1,",          // trailing comma, nothing after
        "\"abc",        // string never closed
        "\"ab\\",       // escape at the end
        "\"\\x\"",      // unknown escape
        "\"\\u12\"",    // short \u
        "\"\\u12g4\"",  // bad hex digit
        "1 2",          // two documents
        "nope",         // not a literal
        "tru",          // literal cut short
        "{\"a\":1}}",   // trailing junk
    };
    for (const char* text : bad) {
        INFO(text);
        CHECK_FALSE(json::parse(text));
    }
    std::string deep(40, '[');  // deeper than the reader recurses
    deep += std::string(40, ']');
    CHECK_FALSE(json::parse(deep));
}

TEST_CASE("PrimaLuceLab JSON - lookups", "[primalucelab][json][unit]") {
    const auto doc =
        json::parse(R"({"res": {"get": {"MOT1": {"NTC_T": " 21.5 ", "MODE": "Run", "L": ["x", {"K": 3}]}}}})");
    REQUIRE(doc);
    const json::Value* mot1 = doc->find_deep("MOT1");
    REQUIRE(mot1);
    CHECK(mot1->find("NTC_T")->as_number() == Catch::Approx(21.5));  // a number sent as a padded string
    CHECK_FALSE(mot1->find("MODE")->as_number());                    // text that is no number
    CHECK_FALSE(mot1->find("NTC_T")->find("x"));                     // find on a non-object
    CHECK(doc->find_deep("K"));                                      // through an array
    CHECK_FALSE(doc->find_deep("absent"));
    CHECK(doc->contains_string("x"));  // a string inside an array
    CHECK(doc->contains_string("Run"));
    CHECK_FALSE(doc->contains_string("Stop"));
}

TEST_CASE("PrimaLuceLab JSON - quote escapes what a request must not carry raw", "[primalucelab][json][unit]") {
    CHECK(json::quote("plain") == "\"plain\"");
    CHECK(json::quote("a\"b\\c") == "\"a\\\"b\\\\c\"");
    CHECK(json::quote("\n\r\t") == "\"\\n\\r\\t\"");
    CHECK(json::quote(std::string("\x01", 1)) == "\"\\u0001\"");
    CHECK(text_of(json::quote("round \"trip\"\n\x02")) == "round \"trip\"\n\x02");
}
