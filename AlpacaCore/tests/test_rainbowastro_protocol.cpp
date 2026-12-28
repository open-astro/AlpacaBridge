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

// The Rainbow Astro wire helpers (rainbowastro_protocol_wrapper.h, namespace detail): the frame assembler, the
// dispatch rules, every command builder and every reply parser. Table cases with no transport, no fake and no clock;
// the link cases cover the same helpers through the wire. Fake evidence only: the expected bytes are the protocol
// summary's (AlpacaCore/external/RainbowAstro/RST-protocol.md), not a hardware trace, except where it marks [H].

#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "catch2_compat.h"

namespace ra = alpacacore::vendor::rainbowastro;
namespace rd = alpacacore::vendor::rainbowastro::detail;

namespace {

// Every frame the assembler holds, in order.
std::vector<rd::RawFrame> drain(rd::FrameAssembler& a) {
    std::vector<rd::RawFrame> frames;
    while (auto f = a.next_frame()) frames.push_back(*f);
    return frames;
}

std::vector<rd::RawFrame> frames_of(std::string_view bytes) {
    rd::FrameAssembler a;
    a.feed(bytes);
    return drain(a);
}

bool near(std::optional<double> v, double expected, double tolerance = 1e-6) {
    return v.has_value() && std::fabs(*v - expected) <= tolerance;
}

}  // namespace

// ── Frame assembly ─────────────────────────────────────────────────────────────────────────────────────────────

// Falsified by: rainbowastro_protocol_wrapper.cpp FrameAssembler::feed_byte() restarting a frame on every inner ':',
// which splits ":GR21:12:12.7#" and ":GL04:32:42#" [H].
TEST_CASE("Rainbow Astro protocol - a GR or GL reply with colons in its payload is one frame",
          "[rainbowastro][telescope][unit]") {
    const auto frames = frames_of(":GR21:12:12.7#:GL04:32:42#:GD+12*34'56.7#");
    REQUIRE(frames.size() == 3);
    CHECK(frames[0].prefix == "GR");
    CHECK(frames[0].payload == "21:12:12.7");
    CHECK(frames[1].prefix == "GL");
    CHECK(frames[1].payload == "04:32:42");
    CHECK(frames[2].prefix == "GD");
    CHECK(frames[2].payload == "+12*34'56.7");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp FrameAssembler::feed_byte() treating every inner ':' as payload,
// so a frame whose '#' was lost swallows the next frame.
TEST_CASE("Rainbow Astro protocol - a torn frame followed by a known prefix resyncs",
          "[rainbowastro][telescope][unit]") {
    rd::FrameAssembler a;
    a.feed(":GR21:12:1:MME#");
    const auto frames = drain(a);
    REQUIRE(frames.size() == 1);
    CHECK(frames[0].prefix == "MM");
    CHECK(frames[0].payload == "E");
    CHECK(a.take_junk_count() >= 1);

    // An unknown two-letter word after an inner ':' is payload, not a restart.
    const auto kept = frames_of(":GRab:XY#");
    REQUIRE(kept.size() == 1);
    CHECK(kept[0].payload == "ab:XY");

    // A ':' right after the opening ':' (a frame cut before its prefix) restarts at once.
    const auto cut = frames_of(":G:AT1#");
    REQUIRE(cut.size() == 1);
    CHECK(cut[0].prefix == "AT");
    CHECK(cut[0].payload == "1");

    // A ':' as the last payload byte and a doubled inner ':' stay payload.
    const auto tail = frames_of(":GRab:#:GRab::12#");
    REQUIRE(tail.size() == 2);
    CHECK(tail[0].payload == "ab:");
    CHECK(tail[1].payload == "ab::12");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp FrameAssembler::feed_byte() deciding an inner ':' only after the
// whole frame, or a byte fed one at a time assembling differently from a block.
TEST_CASE("Rainbow Astro protocol - frames assemble the same fed byte by byte", "[rainbowastro][telescope][unit]") {
    const std::string stream = "xx:GR21:12:12.7#1:MM0#:CT1|2|3#:CH:CHO#";
    rd::FrameAssembler a;
    for (const char c : stream) a.feed(std::string_view(&c, 1));
    const auto one_by_one = drain(a);
    const auto block = frames_of(stream);
    REQUIRE(one_by_one.size() == block.size());
    for (std::size_t i = 0; i < block.size(); ++i) {
        CHECK(one_by_one[i].prefix == block[i].prefix);
        CHECK(one_by_one[i].payload == block[i].payload);
    }
    REQUIRE(block.size() == 4);
    CHECK(block[3].prefix == "CH");
    CHECK(block[3].payload == "O");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp FrameAssembler::append_payload() growing a frame past
// kMaxFrameLen, or not resyncing on the next ':' after the drop; FrameAssembler::feed_byte() appending the byte after
// a held inner ':' to a frame the flush just dropped.
TEST_CASE("Rainbow Astro protocol - an overlong frame is dropped and assembly resyncs on the next colon",
          "[rainbowastro][telescope][unit]") {
    rd::FrameAssembler a;
    a.feed(":GR" + std::string(ra::kMaxFrameLen, '1') + "#:AT1#");
    const auto frames = drain(a);
    REQUIRE(frames.size() == 1);
    CHECK(frames[0].prefix == "AT");
    CHECK(a.take_overflow());
    CHECK_FALSE(a.take_overflow());  // once per dropped frame

    // A frame of exactly kMaxFrameLen bytes between ':' and '#' is kept.
    const std::string longest = "GY" + std::string(ra::kMaxFrameLen - 2, 'O');
    const auto kept = frames_of(":" + longest + "#");
    REQUIRE(kept.size() == 1);
    CHECK(kept[0].prefix + kept[0].payload == longest);

    // An inner ':' that is the byte past kMaxFrameLen drops the frame when it is flushed as payload; the '#' after it
    // is then outside a frame (junk), and the next frame still assembles.
    rd::FrameAssembler held;
    held.feed(":" + longest + ":#:AT1#");
    const auto after = drain(held);
    REQUIRE(after.size() == 1);
    CHECK(after[0].prefix == "AT");
    CHECK(held.take_overflow());
    CHECK(held.take_junk_count() == 1);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp FrameAssembler::close_frame() yielding a frame without a
// two-letter prefix.
TEST_CASE("Rainbow Astro protocol - bytes outside a frame and short frames are junk",
          "[rainbowastro][telescope][unit]") {
    rd::FrameAssembler a;
    a.feed("abc#:#:A#:12#");
    CHECK(drain(a).empty());
    CHECK(a.take_junk_count() == 7);  // a, b, c, '#', and the frames ":#", ":A#", ":12#"
    CHECK(a.take_junk_count() == 0);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp FrameAssembler::feed_byte() crediting a '1' that no :Sr/:Sd owes,
// or dropping the frame an ack is glued to.
TEST_CASE("Rainbow Astro protocol - a 1 ack is credited only when owed, glued or loose",
          "[rainbowastro][telescope][unit]") {
    rd::FrameAssembler a;
    a.feed("1");
    CHECK_FALSE(a.take_ack());  // nothing owed: junk
    CHECK(a.take_junk_count() == 1);

    a.expect_ack();
    CHECK(a.owed_acks() == 1);
    a.feed("1:GR01:02:03.4#");  // glued to the next frame
    CHECK(a.owed_acks() == 0);
    CHECK(a.take_ack());
    CHECK_FALSE(a.take_ack());
    const auto frames = drain(a);
    REQUIRE(frames.size() == 1);
    CHECK(frames[0].payload == "01:02:03.4");

    // Two owed acks, one '1' each; a third '1' is junk.
    a.expect_ack();
    a.expect_ack();
    a.feed("111");
    CHECK(a.take_ack());
    CHECK(a.take_ack());
    CHECK_FALSE(a.take_ack());
    CHECK(a.take_junk_count() == 1);

    // A '1' inside a frame is payload, never an ack.
    a.expect_ack();
    a.feed(":AT1#");
    CHECK_FALSE(a.take_ack());
    CHECK(a.owed_acks() == 1);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp FrameAssembler::feed_byte() reading a lone '0' as junk while an
// ack is owed, or discard_acks() keeping a credit from an earlier command.
TEST_CASE("Rainbow Astro protocol - a lone 0 refuses, discard and expiry drop old acks",
          "[rainbowastro][telescope][unit]") {
    rd::FrameAssembler a;
    a.expect_ack();
    a.feed("0");
    CHECK(a.take_refusal());
    CHECK_FALSE(a.take_refusal());
    CHECK_FALSE(a.take_ack());

    a.feed("0");  // nothing owed now
    CHECK_FALSE(a.take_refusal());

    // A credit left from an earlier command never satisfies the next one.
    a.expect_ack();
    a.feed("1");
    a.discard_acks();
    CHECK_FALSE(a.take_ack());
    CHECK(a.owed_acks() == 0);

    // An owed ack past its bound: a later '1' is junk.
    a.expect_ack();
    a.expire_owed_acks();
    a.feed("1");
    CHECK_FALSE(a.take_ack());

    // reset() clears every count and the open frame.
    a.expect_ack();
    a.feed(":GR12");
    a.reset();
    CHECK(a.owed_acks() == 0);
    a.feed("34#:AT0#");
    const auto frames = drain(a);
    REQUIRE(frames.size() == 1);
    CHECK(frames[0].prefix == "AT");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp FrameAssembler throwing, or yielding a frame whose prefix is not
// two letters, whose payload holds a '#' or whose length passes kMaxFrameLen, on random input.
TEST_CASE("Rainbow Astro protocol - frame assembler fuzz never throws and never yields a malformed frame",
          "[rainbowastro][telescope][unit]") {
    std::mt19937 rng(20261212);
    const std::string alphabet = ":#10GRMCHTUVAOE<|+-.*'/ \r\nxyz";
    std::uniform_int_distribution<std::size_t> pick(0, alphabet.size() - 1);
    std::uniform_int_distribution<int> length(0, 300);
    std::uniform_int_distribution<int> coin(0, 3);
    for (int round = 0; round < 400; ++round) {
        rd::FrameAssembler a;
        std::string bytes;
        const int n = length(rng);
        for (int i = 0; i < n; ++i) bytes += alphabet[pick(rng)];
        if (coin(rng) == 0) a.expect_ack();
        REQUIRE_NOTHROW(a.feed(bytes));
        while (auto f = a.next_frame()) {
            REQUIRE(f->prefix.size() == 2);
            CHECK(std::isalpha(static_cast<unsigned char>(f->prefix[0])));
            CHECK(std::isalpha(static_cast<unsigned char>(f->prefix[1])));
            CHECK(f->payload.find('#') == std::string::npos);
            CHECK(f->prefix.size() + f->payload.size() <= ra::kMaxFrameLen);
        }
    }
}

// ── Dispatch ──

// Falsified by: rainbowastro_protocol_wrapper.cpp classify_frame() giving an MM/CH/CM frame to a waiter of another
// prefix (an :MME# arrived where the :GA# reply was expected on hardware).
TEST_CASE("Rainbow Astro protocol - MM, CH and CM frames are events whatever is pending",
          "[rainbowastro][telescope][unit]") {
    using rd::FrameClass;
    using rd::ReplyShape;
    CHECK(rd::classify_frame({"MM", "E"}, "GA", ReplyShape::Any) == FrameClass::Event);
    CHECK(rd::classify_frame({"MM", "0"}, "MM", ReplyShape::Any) == FrameClass::Event);
    CHECK(rd::classify_frame({"CH", "O"}, "", ReplyShape::Any) == FrameClass::Event);
    CHECK(rd::classify_frame({"CM", "12"}, "GR", ReplyShape::Any) == FrameClass::Event);
    CHECK(rd::classify_frame({"GA", "+10*00'00.0"}, "GA", ReplyShape::Any) == FrameClass::Reply);
    CHECK(rd::classify_frame({"GD", "+10*00'00.0"}, "GA", ReplyShape::Any) == FrameClass::Unexpected);
    CHECK(rd::classify_frame({"GA", "+10*00'00.0"}, "", ReplyShape::Any) == FrameClass::Unexpected);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp classify_frame() classifying a CT frame by its first digit
// (RST-protocol.md section 5: a 10-29.9 C board temperature read as solar or lunar tracking).
TEST_CASE("Rainbow Astro protocol - CT temperature and CT rate never cross", "[rainbowastro][telescope][unit]") {
    using rd::FrameClass;
    using rd::ReplyShape;
    CHECK(rd::classify_frame({"CT", "1"}, "CT", ReplyShape::TrackingRate) == FrameClass::Reply);
    CHECK(rd::classify_frame({"CT", "3"}, "CT", ReplyShape::TrackingRate) == FrameClass::Reply);
    CHECK(rd::classify_frame({"CT", "4"}, "CT", ReplyShape::TrackingRate) == FrameClass::Unexpected);
    CHECK(rd::classify_frame({"CT", "12.5|20.0|21.0"}, "CT", ReplyShape::TrackingRate) == FrameClass::Unexpected);
    CHECK(rd::classify_frame({"CT", "12.5|20.0|21.0"}, "CT", ReplyShape::Temperatures) == FrameClass::Reply);
    CHECK(rd::classify_frame({"CT", "1"}, "CT", ReplyShape::Temperatures) == FrameClass::Unexpected);
    CHECK(rd::classify_frame({"CT", "25"}, "CT", ReplyShape::Temperatures) == FrameClass::Unexpected);
    CHECK(rd::classify_frame({"CT", "0"}, "GR", ReplyShape::Any) == FrameClass::Unexpected);
    // Set echoes are dropped whatever waits.
    for (const char* echo : {"A", "L", "R", "S", "M", "U"}) {
        CHECK(rd::classify_frame({"CT", echo}, "CT", ReplyShape::TrackingRate) == FrameClass::Echo);
        CHECK(rd::classify_frame({"CT", echo}, "", ReplyShape::Any) == FrameClass::Echo);
    }
}

// Falsified by: rainbowastro_protocol_wrapper.cpp classify_frame() accepting a CU or CG frame for another slot digit.
TEST_CASE("Rainbow Astro protocol - a CU frame for another slot is not taken", "[rainbowastro][telescope][unit]") {
    using rd::FrameClass;
    using rd::ReplyShape;
    CHECK(rd::classify_frame({"CU", "2=0100"}, "CU", ReplyShape::Preset, 2) == FrameClass::Reply);
    CHECK(rd::classify_frame({"CU", "3=1500"}, "CU", ReplyShape::Preset, 2) == FrameClass::Unexpected);
    CHECK(rd::classify_frame({"CU", ""}, "CU", ReplyShape::Preset, 0) == FrameClass::Unexpected);
    CHECK(rd::classify_frame({"CU", "3=1500"}, "CU", ReplyShape::Preset) == FrameClass::Reply);  // any slot
    CHECK(rd::classify_frame({"CG", "3+001.2500"}, "CG", ReplyShape::Any, 3) == FrameClass::Reply);
    CHECK(rd::classify_frame({"CG", "2+001.2500"}, "CG", ReplyShape::Any, 3) == FrameClass::Unexpected);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp reply_identity() keying the owed-reply fence on the two-letter
// prefix, so an unanswered :CT# eats the :Ct?# reply, or frame_identity() disagreeing with it.
TEST_CASE("Rainbow Astro protocol - fence identities split CT by shape and CU, CG by digit",
          "[rainbowastro][telescope][unit]") {
    using rd::ReplyShape;
    CHECK(rd::reply_identity("CT", ReplyShape::TrackingRate) == "CT/rate");
    CHECK(rd::reply_identity("CT", ReplyShape::Temperatures) == "CT/temp");
    CHECK(rd::reply_identity("CU", ReplyShape::Preset, 2) == "CU2");
    CHECK(rd::reply_identity("CG", ReplyShape::Any, 3) == "CG3");
    CHECK(rd::reply_identity("GR", ReplyShape::Any) == "GR");
    CHECK(rd::frame_identity({"CT", "2"}) == rd::reply_identity("CT", ReplyShape::TrackingRate));
    CHECK(rd::frame_identity({"CT", "1|2|3"}) == rd::reply_identity("CT", ReplyShape::Temperatures));
    CHECK(rd::frame_identity({"CT", "A"}) == "CT");
    CHECK(rd::frame_identity({"CU", "2=0100"}) == rd::reply_identity("CU", ReplyShape::Preset, 2));
    CHECK(rd::frame_identity({"CG", "3-000.5000"}) == rd::reply_identity("CG", ReplyShape::Any, 3));
    CHECK(rd::frame_identity({"CU", "x"}) == "CU");
    CHECK(rd::frame_identity({"GR", "01:02:03.0"}) == "GR");
    CHECK(rd::is_reply_prefix("MM"));
    CHECK(rd::is_reply_prefix("Gt"));
    CHECK_FALSE(rd::is_reply_prefix("ZZ"));
    CHECK_FALSE(rd::is_reply_prefix("G"));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp to_event() mapping the digit 0 of :CH0# to a found home (the
// protocol PDF's letter O versus digit 0).
TEST_CASE("Rainbow Astro protocol - GH and CH read letter O versus digit 0", "[rainbowastro][telescope][unit]") {
    const auto at = std::chrono::steady_clock::now();
    const auto found = rd::to_event({"CH", "O"}, at);
    REQUIRE(found);
    CHECK(found->kind == ra::MountEvent::Kind::HomeEnded);
    CHECK(found->home_end == ra::HomeEnd::Found);
    CHECK(found->read_at == at);
    CHECK(rd::to_event({"CH", "0"}, at)->home_end == ra::HomeEnd::RaFailed);
    CHECK(rd::to_event({"CH", "<"}, at)->home_end == ra::HomeEnd::DecFailed);
    CHECK(rd::to_event({"CH", "o"}, at)->home_end == ra::HomeEnd::Unknown);
    CHECK(rd::parse_home_result("O") == ra::HomeEnd::Found);
    CHECK(rd::parse_home_result("0") == ra::HomeEnd::RaFailed);
    CHECK(rd::parse_home_result("<") == ra::HomeEnd::DecFailed);
    CHECK_FALSE(rd::parse_home_result("o"));
    CHECK_FALSE(rd::parse_home_result("OO"));
    CHECK_FALSE(rd::parse_home_result(""));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp to_event() swapping the MM codes or turning an unknown code into
// Done.
TEST_CASE("Rainbow Astro protocol - MM codes map to GOTO ends", "[rainbowastro][telescope][unit]") {
    const auto at = std::chrono::steady_clock::now();
    CHECK(rd::to_event({"MM", "0"}, at)->goto_end == ra::GotoEnd::Done);
    CHECK(rd::to_event({"MM", "L"}, at)->goto_end == ra::GotoEnd::BelowLimit);
    CHECK(rd::to_event({"MM", "U"}, at)->goto_end == ra::GotoEnd::AboveLimit);
    CHECK(rd::to_event({"MM", "E"}, at)->goto_end == ra::GotoEnd::Cancelled);
    const auto unknown = rd::to_event({"MM", "Q"}, at);
    REQUIRE(unknown);
    CHECK(unknown->kind == ra::MountEvent::Kind::GotoEnded);
    CHECK(unknown->goto_end == ra::GotoEnd::Unknown);
    CHECK(unknown->payload == "Q");
    CHECK(rd::to_event({"CM", "15"}, at)->kind == ra::MountEvent::Kind::Alignment);
    CHECK_FALSE(rd::to_event({"GR", "01:02:03.0"}, at));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp sanitize_for_log() passing control bytes or an unbounded reply
// into an error text.
TEST_CASE("Rainbow Astro protocol - a quoted reply is bounded and printable", "[rainbowastro][telescope][unit]") {
    CHECK(rd::sanitize_for_log("AV220406") == "AV220406");
    CHECK(rd::sanitize_for_log(std::string("a\nb\x01\x7f", 5)) == "a?b??");
    CHECK(rd::sanitize_for_log(std::string(100, 'x')).size() == 48);
}

// ── Command builders ──

// Falsified by: rainbowastro_protocol_wrapper.cpp format_target_ra() rounding the seconds alone (sending 60.0) or not
// folding 24h to 0.
TEST_CASE("Rainbow Astro protocol - RA carries rounding and folds 24h", "[rainbowastro][telescope][unit]") {
    CHECK(rd::format_target_ra(0.0) == ":Sr00:00:00.0#");
    CHECK(rd::format_target_ra(5.5) == ":Sr05:30:00.0#");
    CHECK(rd::format_target_ra(21.0 + 12.0 / 60 + 12.7 / 3600) == ":Sr21:12:12.7#");
    CHECK(rd::format_target_ra(1.0 + 59.0 / 60 + 59.96 / 3600) == ":Sr02:00:00.0#");
    CHECK(rd::format_target_ra(23.0 + 59.0 / 60 + 59.96 / 3600) == ":Sr00:00:00.0#");
    CHECK(rd::format_target_ra(24.0) == ":Sr00:00:00.0#");
    CHECK(rd::format_target_ra(-1.0) == ":Sr23:00:00.0#");
    CHECK(rd::format_target_ra(25.25) == ":Sr01:15:00.0#");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp format_dms_tenths() taking the sign from the raw value (sending
// "-00*00:00.0") or using '\'' before the seconds.
TEST_CASE("Rainbow Astro protocol - Dec sign from the value", "[rainbowastro][telescope][unit]") {
    CHECK(rd::format_target_dec(0.0) == ":Sd+00*00:00.0#");
    CHECK(rd::format_target_dec(-0.0) == ":Sd+00*00:00.0#");
    CHECK(rd::format_target_dec(-0.04 / 3600.0) == ":Sd+00*00:00.0#");
    CHECK(rd::format_target_dec(-0.5) == ":Sd-00*30:00.0#");
    CHECK(rd::format_target_dec(-20.25) == ":Sd-20*15:00.0#");
    CHECK(rd::format_target_dec(45.0 + 59.0 / 60 + 59.96 / 3600) == ":Sd+46*00:00.0#");
    CHECK(rd::format_target_dec(90.0) == ":Sd+90*00:00.0#");
    CHECK(rd::format_target_dec(-90.0) == ":Sd-90*00:00.0#");
    CHECK(rd::format_target_altitude(0.0) == ":Sa+00*00:00.0#");
    CHECK(rd::format_target_altitude(-5.5) == ":Sa-05*30:00.0#");
    CHECK(rd::format_target_altitude(89.99) == ":Sa+89*59:24.0#");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp format_target_azimuth() sending 360 or a negative azimuth.
TEST_CASE("Rainbow Astro protocol - azimuth folds to 0..360 with three digits", "[rainbowastro][telescope][unit]") {
    CHECK(rd::format_target_azimuth(270.0) == ":Sz270*00:00.0#");
    CHECK(rd::format_target_azimuth(5.25) == ":Sz005*15:00.0#");
    CHECK(rd::format_target_azimuth(359.0 + 59.0 / 60 + 59.96 / 3600) == ":Sz000*00:00.0#");
    CHECK(rd::format_target_azimuth(360.0) == ":Sz000*00:00.0#");
    CHECK(rd::format_target_azimuth(-90.0) == ":Sz270*00:00.0#");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp format_sync() sending RA in hours, or "360.000" for an RA that
// rounds to 24h, or "-00.000".
TEST_CASE("Rainbow Astro protocol - :Ck folds RA 359.9995", "[rainbowastro][telescope][unit]") {
    CHECK(rd::format_sync(5.5, -20.25) == ":Ck082.500-20.250#");
    CHECK(rd::format_sync(0.0, 0.0) == ":Ck000.000+00.000#");
    CHECK(rd::format_sync(359.9995 / 15.0, 10.0) == ":Ck000.000+10.000#");
    CHECK(rd::format_sync(359.9994 / 15.0, 10.0) == ":Ck359.999+10.000#");
    CHECK(rd::format_sync(12.0, -0.0004) == ":Ck180.000+00.000#");
    CHECK(rd::format_sync(12.0, 90.0) == ":Ck180.000+90.000#");
    CHECK(rd::format_sync(-6.0, -89.9999) == ":Ck270.000-90.000#");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp format_site_longitude() sending ASCOM's east-positive value (the
// wire is West positive).
TEST_CASE("Rainbow Astro protocol - longitude is West positive on the wire", "[rainbowastro][telescope][unit]") {
    CHECK(rd::format_site_longitude(-122.25) == ":Sg+122*15'00#");
    CHECK(rd::format_site_longitude(9.5) == ":Sg-009*30'00#");
    CHECK(rd::format_site_longitude(0.0) == ":Sg+000*00'00#");
    CHECK(rd::format_site_longitude(1.0 / 7200.0) == ":Sg-000*00'01#");  // half a second rounds up
    CHECK(rd::format_site_latitude(37.5) == ":St+37*30'00#");
    CHECK(rd::format_site_latitude(-33.8675) == ":St-33*52'03#");
    CHECK(rd::format_site_latitude(-0.0001) == ":St+00*00'00#");
    CHECK(rd::format_site_latitude(45.0 + 59.0 / 60 + 59.6 / 3600) == ":St+46*00'00#");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp format_utc_offset() sending the handset's sign (GMT+9 as +09).
TEST_CASE("Rainbow Astro protocol - :SG sign is inverted", "[rainbowastro][telescope][unit]") {
    CHECK(rd::format_utc_offset(9) == ":SG-09#");
    CHECK(rd::format_utc_offset(-5) == ":SG+05#");
    CHECK(rd::format_utc_offset(0) == ":SG+00#");
    CHECK(rd::format_utc_offset(12) == ":SG-12#");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp format_local_date() or format_local_time() using four-digit years
// or not wrapping the seconds of the day.
TEST_CASE("Rainbow Astro protocol - date and time setters", "[rainbowastro][telescope][unit]") {
    CHECK(rd::format_local_date(2026, 12, 31) == ":SC12/31/26#");
    CHECK(rd::format_local_date(2030, 1, 5) == ":SC01/05/30#");
    CHECK(rd::format_local_time(0) == ":SL00:00:00#");
    CHECK(rd::format_local_time(23 * 3600 + 30 * 60 + 5) == ":SL23:30:05#");
    CHECK(rd::format_local_time(86400) == ":SL00:00:00#");
    CHECK(rd::format_local_time(-1) == ":SL23:59:59#");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp format_guide_preset() or format_speed_preset() writing unpadded
// or truncated values.
TEST_CASE("Rainbow Astro protocol - preset writes", "[rainbowastro][telescope][unit]") {
    CHECK(rd::format_guide_preset(0.8) == ":Cu0=0.8#");
    CHECK(rd::format_guide_preset(1.0) == ":Cu0=1.0#");
    CHECK(rd::format_guide_preset(0.1) == ":Cu0=0.1#");
    CHECK(rd::format_guide_preset(0.55) == ":Cu0=0.6#");
    CHECK(rd::format_speed_preset(ra::RateSlot::Center, 20) == ":Cu1=0020#");
    CHECK(rd::format_speed_preset(ra::RateSlot::Find, 100) == ":Cu2=0100#");
    CHECK(rd::format_speed_preset(ra::RateSlot::Max, 1500) == ":Cu3=1500#");
    CHECK(rd::format_speed_preset(ra::RateSlot::Guide, 1).empty());
}

// Falsified by: rainbowastro_protocol_wrapper.cpp plan_move_rate() truncating (1.6x sent as 1x) or picking the slot
// by the rounded value's band.
TEST_CASE("Rainbow Astro protocol - :Cu1= bytes for 1.4x and 1.6x", "[rainbowastro][telescope][unit]") {
    const auto low = rd::plan_move_rate(1.4);
    CHECK(low.slot == ra::RateSlot::Center);
    CHECK(low.encoded_times_sidereal == 1.0);
    CHECK(rd::format_speed_preset(low.slot, static_cast<int>(low.encoded_times_sidereal)) == ":Cu1=0001#");
    const auto high = rd::plan_move_rate(1.6);
    CHECK(high.slot == ra::RateSlot::Center);
    CHECK(high.encoded_times_sidereal == 2.0);
    CHECK(rd::format_speed_preset(high.slot, static_cast<int>(high.encoded_times_sidereal)) == ":Cu1=0002#");
}

// Falsified by: rainbowastro_protocol_wrapper.cpp plan_move_rate() band thresholds (2.5 and 0.8333 deg/s) or the
// 0.1x / 9999x clamps.
TEST_CASE("Rainbow Astro protocol - MoveAxis rates encode to the nearest representable preset",
          "[rainbowastro][telescope][unit]") {
    CHECK(rd::plan_move_rate(0.5).slot == ra::RateSlot::Guide);
    CHECK(rd::plan_move_rate(0.5).encoded_times_sidereal == 0.5);
    CHECK(rd::plan_move_rate(0.04).encoded_times_sidereal == 0.1);
    CHECK(rd::plan_move_rate(1.0).slot == ra::RateSlot::Guide);
    CHECK(rd::plan_move_rate(1.0).encoded_times_sidereal == 1.0);
    CHECK(rd::plan_move_rate(-0.5).encoded_times_sidereal == 0.5);
    CHECK(rd::plan_move_rate(199.0).slot == ra::RateSlot::Center);  // 0.829 deg/s
    CHECK(rd::plan_move_rate(200.0).slot == ra::RateSlot::Find);    // 0.8333 deg/s
    CHECK(rd::plan_move_rate(599.0).slot == ra::RateSlot::Find);
    CHECK(rd::plan_move_rate(600.0).slot == ra::RateSlot::Max);  // 2.5 deg/s
    CHECK(rd::plan_move_rate(1500.0).encoded_times_sidereal == 1500.0);
    CHECK(rd::plan_move_rate(20000.0).encoded_times_sidereal == 9999.0);
}

// Falsified by: rainbowastro_protocol_wrapper.cpp move_command(), stop_commands(), select_rate_command() or
// tracking_rate_command() mapping a direction, an axis or a rate to the wrong letters (vendor mapping; the N/S
// sense is unconfirmed on hardware).
TEST_CASE("Rainbow Astro protocol - motion, stop, rate and tracking commands", "[rainbowastro][telescope][unit]") {
    CHECK(rd::move_command(ra::Axis::Primary, ra::Direction::Positive) == ":Me#");
    CHECK(rd::move_command(ra::Axis::Primary, ra::Direction::Negative) == ":Mw#");
    CHECK(rd::move_command(ra::Axis::Secondary, ra::Direction::Positive) == ":Ms#");
    CHECK(rd::move_command(ra::Axis::Secondary, ra::Direction::Negative) == ":Mn#");
    CHECK(rd::stop_commands(ra::Axis::Primary) == std::pair<std::string_view, std::string_view>{":Qe#", ":Qw#"});
    CHECK(rd::stop_commands(ra::Axis::Secondary) == std::pair<std::string_view, std::string_view>{":Qs#", ":Qn#"});
    CHECK(rd::select_rate_command(ra::RateSlot::Guide) == ":RG#");
    CHECK(rd::select_rate_command(ra::RateSlot::Center) == ":RC#");
    CHECK(rd::select_rate_command(ra::RateSlot::Find) == ":RM#");
    CHECK(rd::select_rate_command(ra::RateSlot::Max) == ":RS#");
    CHECK(rd::tracking_rate_command(ra::TrackingRateCode::Sidereal) == ":CtR#");
    CHECK(rd::tracking_rate_command(ra::TrackingRateCode::Solar) == ":CtS#");
    CHECK(rd::tracking_rate_command(ra::TrackingRateCode::Lunar) == ":CtM#");
    CHECK(rd::tracking_rate_command(ra::TrackingRateCode::User).empty());  // :CtU# is never built
}

// ── Reply parsers ──

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_firmware() accepting a short or non-digit version.
TEST_CASE("Rainbow Astro protocol - firmware is exactly six digits", "[rainbowastro][telescope][unit]") {
    CHECK(rd::parse_firmware("220406") == 220406);
    CHECK(rd::parse_firmware("200625") == 200625);
    CHECK_FALSE(rd::parse_firmware("22040"));
    CHECK_FALSE(rd::parse_firmware("2204061"));
    CHECK_FALSE(rd::parse_firmware("2204a6"));
    CHECK_FALSE(rd::parse_firmware(""));
    CHECK_FALSE(rd::parse_firmware("+20406"));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_ra() keeping 24.0 or accepting minutes or seconds of 60.
TEST_CASE("Rainbow Astro protocol - RA replies wrap into 0..24 and refuse bad fields",
          "[rainbowastro][telescope][unit]") {
    CHECK(near(rd::parse_ra("21:12:12.7"), 21.0 + 12.0 / 60 + 12.7 / 3600));
    CHECK(near(rd::parse_ra("05:30:00"), 5.5));
    CHECK(near(rd::parse_ra("24:00:00.0"), 0.0));
    CHECK(near(rd::parse_ra("25:00:00.0"), 1.0));
    CHECK_FALSE(rd::parse_ra("49:00:00.0"));
    CHECK_FALSE(rd::parse_ra("21:60:00.0"));
    CHECK_FALSE(rd::parse_ra("21:12:60.0"));
    CHECK_FALSE(rd::parse_ra("21:12"));
    CHECK_FALSE(rd::parse_ra("21:12:12."));
    CHECK_FALSE(rd::parse_ra("2a:12:12.7"));
    CHECK_FALSE(rd::parse_ra("21-12-12.7"));
    CHECK_FALSE(rd::parse_ra(""));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_signed_dms() taking the sign from the parsed degrees (so
// "-00*30" reads +0.5) or refusing an unsigned value.
TEST_CASE("Rainbow Astro protocol - DMS sign from the first character", "[rainbowastro][telescope][unit]") {
    CHECK(near(rd::parse_signed_dms("-00*30"), -0.5));
    CHECK(near(rd::parse_signed_dms("-00*30'36"), -(0.5 + 36.0 / 3600)));
    CHECK(near(rd::parse_signed_dms("+45*30'00.0"), 45.5));
    CHECK(near(rd::parse_signed_dms("45*30:00"), 45.5));
    CHECK(near(rd::parse_signed_dms("-123*45'36.5"), -(123.0 + 45.0 / 60 + 36.5 / 3600)));
    CHECK_FALSE(rd::parse_signed_dms("+12*60'00"));
    CHECK_FALSE(rd::parse_signed_dms("+12*30'60"));
    CHECK_FALSE(rd::parse_signed_dms("+12*30x00"));
    CHECK_FALSE(rd::parse_signed_dms("+*30'00"));
    CHECK_FALSE(rd::parse_signed_dms("+1234*30'00"));
    CHECK_FALSE(rd::parse_signed_dms("+12*3"));
    CHECK_FALSE(rd::parse_signed_dms("+12"));
    CHECK_FALSE(rd::parse_signed_dms(""));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_declination() serving a Dec beyond +-90 unmirrored.
TEST_CASE("Rainbow Astro protocol - Dec beyond 90 mirrors", "[rainbowastro][telescope][unit]") {
    CHECK(near(rd::parse_declination("+95*00'00.0"), 85.0));
    CHECK(near(rd::parse_declination("-95*00'00.0"), -85.0));
    CHECK(near(rd::parse_declination("+90*00'00.0"), 90.0));
    CHECK(near(rd::parse_declination("-12*34'56.7"), -(12.0 + 34.0 / 60 + 56.7 / 3600)));
    CHECK_FALSE(rd::parse_declination("+300*00'00.0"));
    CHECK_FALSE(rd::parse_declination("garbage"));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_azimuth() accepting a sign or serving 360.
TEST_CASE("Rainbow Astro protocol - azimuth is unsigned and folds 360", "[rainbowastro][telescope][unit]") {
    CHECK(near(rd::parse_azimuth("270*00'00.0"), 270.0));
    CHECK(near(rd::parse_azimuth("360*00'00.0"), 0.0));
    CHECK(near(rd::parse_azimuth("359*59'59.9"), 360.0 - 0.1 / 3600));
    CHECK_FALSE(rd::parse_azimuth("361*00'00.0"));
    CHECK_FALSE(rd::parse_azimuth("-10*00'00.0"));
    CHECK_FALSE(rd::parse_azimuth("+10*00'00.0"));
    CHECK_FALSE(rd::parse_azimuth(""));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_longitude_east() returning the West-positive wire value, or
// parse_latitude() accepting a latitude beyond 90.
TEST_CASE("Rainbow Astro protocol - site replies: latitude and East-positive longitude",
          "[rainbowastro][telescope][unit]") {
    CHECK(near(rd::parse_latitude("+37*30'00"), 37.5));
    CHECK(near(rd::parse_latitude("-33*52'03.0"), -(33.0 + 52.0 / 60 + 3.0 / 3600)));
    CHECK_FALSE(rd::parse_latitude("+91*00'00"));
    CHECK(near(rd::parse_longitude_east("+122*15'00"), -122.25));
    CHECK(near(rd::parse_longitude_east("-009*30'00"), 9.5));
    const auto zero = rd::parse_longitude_east("+000*00'00");
    REQUIRE(zero);
    CHECK_FALSE(std::signbit(*zero));
    CHECK_FALSE(rd::parse_longitude_east("+181*00'00"));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_flag01() matching "contains 0" (the vendor's AT rule) or
// trimming spaces.
TEST_CASE("Rainbow Astro protocol - flags are exactly 0 or 1", "[rainbowastro][telescope][unit]") {
    CHECK(rd::parse_flag01("0") == false);
    CHECK(rd::parse_flag01("1") == true);
    CHECK_FALSE(rd::parse_flag01("01"));
    CHECK_FALSE(rd::parse_flag01(" 1"));
    CHECK_FALSE(rd::parse_flag01("2"));
    CHECK_FALSE(rd::parse_flag01(""));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_tracking_rate_code() reading the first digit of a
// temperature reply as a rate.
TEST_CASE("Rainbow Astro protocol - tracking rate codes and temperatures", "[rainbowastro][telescope][unit]") {
    CHECK(rd::parse_tracking_rate_code("0") == ra::TrackingRateCode::Sidereal);
    CHECK(rd::parse_tracking_rate_code("1") == ra::TrackingRateCode::Solar);
    CHECK(rd::parse_tracking_rate_code("2") == ra::TrackingRateCode::Lunar);
    CHECK(rd::parse_tracking_rate_code("3") == ra::TrackingRateCode::User);
    CHECK_FALSE(rd::parse_tracking_rate_code("4"));
    CHECK_FALSE(rd::parse_tracking_rate_code("1|2"));
    CHECK_FALSE(rd::parse_tracking_rate_code("12"));
    const auto t = rd::parse_temperatures("25.5|-3.0|10");
    REQUIRE(t);
    CHECK(t->board == 25.5);
    CHECK(t->ra == -3.0);
    CHECK(t->dec == 10.0);
    CHECK_FALSE(rd::parse_temperatures("25.5|-3.0"));
    CHECK_FALSE(rd::parse_temperatures("25.5|-3.0|10|4"));
    CHECK_FALSE(rd::parse_temperatures("a|1|2"));
    CHECK_FALSE(rd::parse_temperatures("1||2"));
    CHECK_FALSE(rd::parse_temperatures("25"));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_axis_angles() swapping the Dec-axis and RA-axis fields, or
// parse_dec_axis_offset() accepting INDIGO's "=" form.
TEST_CASE("Rainbow Astro protocol - CY axis angles and the CG3 offset", "[rainbowastro][telescope][unit]") {
    const auto angles = rd::parse_axis_angles("+123.45/-045.67");
    REQUIRE(angles);
    CHECK(angles->dec_axis_degrees == 123.45);
    CHECK(angles->ra_axis_degrees == -45.67);
    CHECK_FALSE(rd::parse_axis_angles("+123.45-045.67"));
    CHECK_FALSE(rd::parse_axis_angles("+123.45/"));
    CHECK(near(rd::parse_dec_axis_offset("3+001.2500"), 1.25));
    CHECK(near(rd::parse_dec_axis_offset("3-000.5000"), -0.5));
    CHECK_FALSE(rd::parse_dec_axis_offset("3=1.25"));
    CHECK_FALSE(rd::parse_dec_axis_offset("4+001.2500"));
    CHECK_FALSE(rd::parse_dec_axis_offset("3"));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_rate_preset() accepting another slot's frame or a decimal in
// slots 1-3.
TEST_CASE("Rainbow Astro protocol - CU presets parse per slot", "[rainbowastro][telescope][unit]") {
    CHECK(near(rd::parse_rate_preset("0=0.8", ra::RateSlot::Guide), 0.8));
    CHECK(near(rd::parse_rate_preset("1=0020", ra::RateSlot::Center), 20.0));
    CHECK(near(rd::parse_rate_preset("2=0100", ra::RateSlot::Find), 100.0));
    CHECK(near(rd::parse_rate_preset("3=1500", ra::RateSlot::Max), 1500.0));
    CHECK_FALSE(rd::parse_rate_preset("3=1500", ra::RateSlot::Find));
    CHECK_FALSE(rd::parse_rate_preset("1=00a0", ra::RateSlot::Center));
    CHECK_FALSE(rd::parse_rate_preset("1=20.5", ra::RateSlot::Center));
    CHECK_FALSE(rd::parse_rate_preset("1=12345", ra::RateSlot::Center));
    CHECK_FALSE(rd::parse_rate_preset("0=", ra::RateSlot::Guide));
    CHECK_FALSE(rd::parse_rate_preset("00.8", ra::RateSlot::Guide));
    CHECK(near(rd::parse_voltage("12.3"), 12.3));
    CHECK_FALSE(rd::parse_voltage("-12.3"));
    CHECK_FALSE(rd::parse_voltage("12,3"));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_utc_offset() returning the wire sign, or
// parse_local_date()/parse_local_time() accepting impossible fields.
TEST_CASE("Rainbow Astro protocol - clock fields", "[rainbowastro][telescope][unit]") {
    const auto date = rd::parse_local_date("12/31/26");
    REQUIRE(date);
    CHECK(date->year == 2026);
    CHECK(date->month == 12);
    CHECK(date->day == 31);
    CHECK_FALSE(rd::parse_local_date("13/01/26"));
    CHECK_FALSE(rd::parse_local_date("02/30/26"));
    CHECK_FALSE(rd::parse_local_date("00/10/26"));
    CHECK_FALSE(rd::parse_local_date("12-31-26"));
    CHECK(rd::parse_local_time("04:32:42") == 4 * 3600 + 32 * 60 + 42);
    CHECK_FALSE(rd::parse_local_time("24:00:00"));
    CHECK_FALSE(rd::parse_local_time("12:60:00"));
    CHECK_FALSE(rd::parse_local_time("12:00"));
    CHECK(rd::parse_utc_offset("-09") == 9);
    CHECK(rd::parse_utc_offset("+07") == -7);
    CHECK(rd::parse_utc_offset("00") == 0);
    CHECK(rd::parse_utc_offset("+00") == 0);
    CHECK_FALSE(rd::parse_utc_offset("+15"));
    CHECK_FALSE(rd::parse_utc_offset("-9"));
    CHECK_FALSE(rd::parse_utc_offset(""));
}

// Falsified by: rainbowastro_protocol_wrapper.cpp parse_mount_clock() adding the east offset to local time instead
// of subtracting it (the :GG# sign is inverted on the wire).
TEST_CASE("Rainbow Astro protocol - mount clock to UTC uses the inverted offset", "[rainbowastro][telescope][unit]") {
    using namespace std::chrono;
    const auto clock = rd::parse_mount_clock("12/31/26", "23:30:00", "-09");
    REQUIRE(clock);
    CHECK(clock->utc_offset_east_hours == 9);
    CHECK(clock->seconds_of_day == 23 * 3600 + 30 * 60);
    const sys_seconds expected = sys_days{year{2026} / December / 31} + hours{14} + minutes{30};
    CHECK(time_point_cast<seconds>(clock->utc) == expected);

    // Across midnight and the year.
    const auto early = rd::parse_mount_clock("01/01/27", "02:00:00", "-09");
    REQUIRE(early);
    CHECK(time_point_cast<seconds>(early->utc) == sys_days{year{2026} / December / 31} + hours{17});

    // West of Greenwich: GMT-5 reads +05.
    const auto west = rd::parse_mount_clock("06/15/26", "20:00:00", "+05");
    REQUIRE(west);
    CHECK(time_point_cast<seconds>(west->utc) == sys_days{year{2026} / June / 16} + hours{1});

    CHECK_FALSE(rd::parse_mount_clock("12/31/26", "23:30:00", "x"));
    CHECK_FALSE(rd::parse_mount_clock("12/31/26", "bad", "-09"));
    CHECK_FALSE(rd::parse_mount_clock("bad", "23:30:00", "-09"));
}
