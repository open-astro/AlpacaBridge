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

#include <alpacahttp/util/log_text.h>

#include <string>

#include "test_assert.h"

using alpacahttp::util::escape_for_log;

int main() {
    // Plain printable text and valid UTF-8 pass through.
    EXPECT(escape_for_log("/setup/v1/telescope/0/setup") == "/setup/v1/telescope/0/setup");
    EXPECT(escape_for_log("/caf\xC3\xA9") == "/caf\xC3\xA9");

    // Control bytes, DEL and NUL are escaped; a newline cannot forge a line.
    EXPECT(escape_for_log("a\x1b[31mb") == "a\\x1b[31mb");
    EXPECT(escape_for_log("a\nb\rc") == "a\\x0ab\\x0dc");
    EXPECT(escape_for_log("a\x7f"
                          "b\x08") == "a\\x7fb\\x08");
    EXPECT(escape_for_log(std::string("a\0b", 3)) == "a\\x00b");

    // Invalid UTF-8 is escaped byte by byte.
    EXPECT(escape_for_log("\xFF\xC3") == "\\xff\\xc3");
    EXPECT(escape_for_log("\x80") == "\\x80");
    EXPECT(escape_for_log("\xED\xA0\x80") == "\\xed\\xa0\\x80");  // surrogate

    // C1 controls and bidi controls are escaped byte by byte; range edges too.
    EXPECT(escape_for_log("a\xC2\x9B"
                          "b") == "a\\xc2\\x9bb");
    EXPECT(escape_for_log("\xE2\x80\xAE") == "\\xe2\\x80\\xae");
    EXPECT(escape_for_log("\xC2\x80\xC2\x9F") == "\\xc2\\x80\\xc2\\x9f");
    EXPECT(escape_for_log("\xE2\x80\xAA") == "\\xe2\\x80\\xaa");
    EXPECT(escape_for_log("\xE2\x81\xA6\xE2\x81\xA9") == "\\xe2\\x81\\xa6\\xe2\\x81\\xa9");
    // Neighbours pass through: U+00A0, U+202F, U+2065, U+206A.
    EXPECT(escape_for_log("\xC2\xA0") == "\xC2\xA0");
    EXPECT(escape_for_log("\xE2\x80\xAF") == "\xE2\x80\xAF");
    EXPECT(escape_for_log("\xE2\x81\xA5") == "\xE2\x81\xA5");
    EXPECT(escape_for_log("\xE2\x81\xAA") == "\xE2\x81\xAA");
    // Ordinary non-ASCII text is unchanged.
    EXPECT(escape_for_log("\xC3\xA9\xE4\xB8\xAD\xE6\x96\x87") == "\xC3\xA9\xE4\xB8\xAD\xE6\x96\x87");
    // The other invisible format controls (issue #2087): LRM U+200E, RLM
    // U+200F, ALM U+061C, U+FEFF and the separators U+2028 and U+2029 can
    // shift or break how a log line displays, so they are escaped too; their
    // neighbours (U+200D, which joins emoji, U+2010, U+2027, U+061B, U+061D,
    // U+FEFE, U+FF00) and the text around them pass through.
    {
        // case: escape_for_log escapes LRM, RLM, ALM, BOM and the line and paragraph separators
        EXPECT(escape_for_log("a\xE2\x80\x8E"
                              "b") == "a\\xe2\\x80\\x8eb");
        EXPECT(escape_for_log("\xE2\x80\x8F") == "\\xe2\\x80\\x8f");
        EXPECT(escape_for_log("x\xD8\x9Cy") == "x\\xd8\\x9cy");
        EXPECT(escape_for_log("\xEF\xBB\xBF"
                              "log") == "\\xef\\xbb\\xbflog");
        EXPECT(escape_for_log("\xE2\x80\xA8") == "\\xe2\\x80\\xa8");
        EXPECT(escape_for_log("\xE2\x80\xA9") == "\\xe2\\x80\\xa9");
        EXPECT(escape_for_log("\xE2\x80\x8D") == "\xE2\x80\x8D");
        EXPECT(escape_for_log("\xE2\x80\x90") == "\xE2\x80\x90");
        EXPECT(escape_for_log("\xE2\x80\xA7") == "\xE2\x80\xA7");
        EXPECT(escape_for_log("\xD8\x9B\xD8\x9D") == "\xD8\x9B\xD8\x9D");
        EXPECT(escape_for_log("\xEF\xBB\xBE") == "\xEF\xBB\xBE");
        EXPECT(escape_for_log("\xEF\xBC\x80") == "\xEF\xBC\x80");
    }
    // A cut never splits an escaped sequence: the 3-byte control would end at 257.
    {  // case: cut does not split an escaped bidi control
        const std::string in = std::string(255, 'a') + "\xE2\x80\xAE";
        EXPECT(escape_for_log(in) == std::string(255, 'a') + "... (258 bytes)");
    }

    // Cut on a code-point boundary: 255 ASCII bytes then a 2-byte character
    // that would end at byte 257.
    {
        const std::string in = std::string(255, 'a') + "\xC3\xA9" + "tail";
        const std::string out = escape_for_log(in);
        EXPECT(out == std::string(255, 'a') + "... (" + std::to_string(in.size()) + " bytes)");
    }
    // A character ending exactly at the limit is kept.
    {
        const std::string in = std::string(254, 'a') + "\xC3\xA9" + "x";
        EXPECT(escape_for_log(in) == std::string(254, 'a') + "\xC3\xA9... (257 bytes)");
    }
    // Exactly at the limit: no suffix.
    EXPECT(escape_for_log(std::string(256, 'a')) == std::string(256, 'a'));
    // Custom limit.
    EXPECT(escape_for_log("abcdef", 3) == "abc... (6 bytes)");
    {
        // case: escape_for_log takes the shortest form only, for 3- and 4-byte sequences too
        // E0 and F0 need a second byte from A0 and 90 (shorter forms are overlong); F4 stops at 8F (past U+10FFFF).
        EXPECT(escape_for_log("\xE0\xA0\x80") == "\xE0\xA0\x80");              // U+0800
        EXPECT(escape_for_log("\xE0\x9F\xBF") == "\\xe0\\x9f\\xbf");           // overlong U+07FF
        EXPECT(escape_for_log("\xF0\x90\x80\x80") == "\xF0\x90\x80\x80");      // U+10000
        EXPECT(escape_for_log("\xF0\x8F\xBF\xBF") == "\\xf0\\x8f\\xbf\\xbf");  // overlong U+FFFF
        EXPECT(escape_for_log("\xF1\x80\x80\x80") == "\xF1\x80\x80\x80");      // U+40000
        EXPECT(escape_for_log("\xF4\x8F\xBF\xBF") == "\xF4\x8F\xBF\xBF");      // U+10FFFF
        EXPECT(escape_for_log("\xF4\x90\x80\x80") == "\\xf4\\x90\\x80\\x80");  // past U+10FFFF
        EXPECT(escape_for_log("\xF5\x80\x80\x80") == "\\xf5\\x80\\x80\\x80");  // no such lead byte
    }
    {
        // case: escape_for_log escapes a long sequence whose later continuation byte is not one
        EXPECT(escape_for_log("\xE4\xB8"
                              "A") == "\\xe4\\xb8A");
        EXPECT(escape_for_log("\xF0\x9F\x98"
                              "A") == "\\xf0\\x9f\\x98A");
        EXPECT(escape_for_log("\xF0\x9F\x98\xC0") == "\\xf0\\x9f\\x98\\xc0");
        EXPECT(escape_for_log("\xF0\x9F\x98\x80") == "\xF0\x9F\x98\x80");  // U+1F600 passes
    }
    return 0;
}
