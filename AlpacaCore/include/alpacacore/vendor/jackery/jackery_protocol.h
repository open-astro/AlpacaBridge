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

// The Jackery Explorer Bluetooth LE codec (decision 0028): RC4, CRC-16/MODBUS, the advert decode, the session key,
// the ONE status-query encoder, notification decode, page reassembly, the flat JSON property reader, the push merge,
// the typed status and the SafetyMonitor's hysteresis verdict. Pure: no I/O, no clock, no lock, no sd-bus, no JSON
// type. Public so the unit tests reach it (gemini_pdh_protocol_wrapper.h shape).
//
// Read-only by construction (decision 0028 rule 7): encrypt_status_query() is the only function that builds bytes
// for the unit, and nothing here takes a message type, action id or body to frame. Never add a setter, reboot,
// power-off, Wi-Fi/MQTT/OTA, time-zone or schedule frame, or the FF01 heartbeat.
//
// Wire facts (Jackery Android app v2.5.0 and the 2026-12-08 rig captures, Explorer 1000 v2, model code 8):
//  - advert: ManufacturerData key high byte = serial[0], low byte = app type; its bytes = serial[1..14]. The 0xBDEE
//    ServiceData is 14 bytes: RC4(serial[0..3) + serial[10..15) + advert salt), CRC-16/MODBUS over [0,12) in [12,14)
//    LSB first, byte 11 a salt XORed into [0,11): model BE16, GUID 6, battery 1, reset mark BE16.
//  - session key: serial[9..15) + GUID + session salt (22 bytes), RC4 with a fresh schedule per frame, no drop-N.
//  - frame: DF EC + header + body, every byte XORed with a salt, then the salt, then CRC-16/MODBUS LSB first, all
//    RC4'd. A notification header is b0 (bit 7 paged, low 7 bits result code), action id, message type, body length,
//    then page BE16 and page count BE16 when paged. Replies are message type 3 (status pages of 160 bytes), pushes
//    are message type 4 and unpaged (rig: 00 00 04 0A {"sltb":2}).

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::vendor::jackery {

inline constexpr const char* kServiceDataUuid = "0000bdee-0000-1000-8000-00805f9b34fb";
inline constexpr const char* kWriteCharUuid = "0000ee01-0000-1000-8000-00805f9b34fb";
inline constexpr const char* kNotifyCharUuid = "0000ee02-0000-1000-8000-00805f9b34fb";

inline constexpr std::size_t kSerialLength = 15;
inline constexpr std::uint16_t kSupportedModelCode = 8;
inline constexpr const char* kModelName = "Explorer 1000 v2";

inline constexpr std::size_t kServiceDataLength = 14;
inline constexpr std::size_t kGuidLength = 6;
inline constexpr std::size_t kSessionKeyLength = 22;
inline constexpr std::size_t kStatusQueryLength = 9;

inline constexpr std::size_t kMaxNotificationBytes = 512;
inline constexpr std::size_t kMaxReplyBytes = 8192;
inline constexpr std::uint16_t kMaxReplyPages = 64;
inline constexpr int kMaxJsonDepth = 4;

inline constexpr std::uint8_t kMsgTypeReply = 3;
inline constexpr std::uint8_t kMsgTypePush = 4;

/// The status query in plain text (rig-proven): DF EC, header 00 (unpaged, code 0), action FC (a correlation tag
/// only), message type 03, body length 00.
inline constexpr std::array<std::uint8_t, 6> kStatusQueryPlain{0xDF, 0xEC, 0x00, 0xFC, 0x03, 0x00};

/// CRC-16/MODBUS: init 0xFFFF, reflected polynomial 0xA001, no final XOR. The wire carries it low byte first.
std::uint16_t crc16_modbus(std::span<const std::uint8_t> data) noexcept;

/// RC4 in place with a fresh key schedule (no drop-N). An empty key leaves `data` unchanged.
void rc4_apply(std::span<const std::uint8_t> key, std::span<std::uint8_t> data) noexcept;

/// The 15-character serial an advert carries: char(company_id >> 8) followed by the 14 manufacturer bytes. nullopt
/// unless there are exactly 14 bytes and all 15 characters are ASCII letters or digits. Case is kept.
std::optional<std::string> serial_from_advert(std::uint16_t company_id, std::span<const std::uint8_t> manufacturer);

/// The decrypted 0xBDEE service data. No stream operator: the GUID is key material.
struct AdvertInfo {
    std::uint8_t app_type = 0;  // low byte of the ManufacturerData key
    std::uint16_t model_code = 0;
    std::array<std::uint8_t, kGuidLength> guid{};
    std::uint8_t battery_percent = 0;
    std::uint16_t reset_mark = 0;
};

/// Decrypts and checks the service data of one advert. nullopt for a serial that is not 15 letters or digits, a
/// length other than 14 or a CRC mismatch.
std::optional<AdvertInfo> decode_service_data(std::string_view serial, std::uint16_t company_id,
                                              std::span<const std::uint8_t> service_data);

/// The 22-byte RC4 session key. No stream operator and no to_string: it never reaches a log or an error text.
/// The destructor zeroes the bytes.
class SessionKey {
public:
    /// serial[9..15) + guid + the session salt. `serial` must be 15 characters (jackery_serial_valid()); a shorter
    /// one is padded with zeros, which no unit would accept, rather than read out of bounds.
    static SessionKey derive(std::string_view serial, const std::array<std::uint8_t, kGuidLength>& guid);

    std::span<const std::uint8_t> bytes() const noexcept { return bytes_; }

    SessionKey(const SessionKey&) = default;
    SessionKey& operator=(const SessionKey&) = default;
    ~SessionKey();

private:
    SessionKey() = default;
    std::array<std::uint8_t, kSessionKeyLength> bytes_{};
};

/// The ONLY frame the vendor ever writes: the status query, salted and encrypted. `salt` 0 is sent as 1 (the link
/// passes 1 + (seq++ % 255)).
std::array<std::uint8_t, kStatusQueryLength> encrypt_status_query(const SessionKey& key, std::uint8_t salt);

/// One decrypted notification. Read frames share no struct with the (single) write frame.
struct ReplyFrame {
    std::uint8_t code = 0;  // b0 & 0x7F: 0 is success
    std::uint8_t action_id = 0;
    std::uint8_t msg_type = 0;  // 3 reply, 4 push
    bool paged = false;
    std::uint16_t page = 0;        // 1-based; 0 when unpaged
    std::uint16_t page_count = 0;  // 0 when unpaged
    std::vector<std::uint8_t> body;
};

/// Decrypts one EE02 notification. nullopt for more than kMaxNotificationBytes, too short a frame, a CRC mismatch, no
/// DF EC prefix, a body length that disagrees with the header, page 0, page > count or count > kMaxReplyPages.
std::optional<ReplyFrame> decode_notification(const SessionKey& key, std::span<const std::uint8_t> wire);

/// Reassembles one paged message. Use one per message type (replies, pushes).
class PageAssembler {
public:
    enum class Result : std::uint8_t { Incomplete, Complete, Rejected };

    /// An unpaged frame is Complete at once (any partial message is dropped). A duplicate page is ignored and pages
    /// may arrive in any order. A page count that changes mid-message, a page outside 1..count, a count over
    /// kMaxReplyPages or a total over kMaxReplyBytes is Rejected and clears. A frame after Complete starts a new
    /// message and drops a result nobody took.
    Result add(const ReplyFrame& frame);

    /// The assembled body of the last Complete message (pages in order), then clears. Empty when none is complete.
    std::string take();

    void clear() noexcept;

private:
    std::map<std::uint16_t, std::vector<std::uint8_t>> pages_;
    std::uint16_t page_count_ = 0;
    std::size_t total_ = 0;
    std::optional<std::string> complete_;
};

/// The unit's flat status properties: top-level integer members only.
using JackeryProperties = std::map<std::string, std::int64_t, std::less<>>;

/// Reads one JSON object of at most kMaxReplyBytes and nesting depth kMaxJsonDepth (the top-level object is depth 1).
/// Top-level integer members are kept (a later duplicate wins); strings, fractions, exponents, integers outside
/// int64, booleans, null, arrays and nested objects are parsed and skipped. Any syntax error, a top level that is
/// not an object, or trailing bytes other than whitespace returns nullopt.
std::optional<JackeryProperties> parse_properties(std::string_view json);

/// A push (message type 4) overwrites only the keys it carries; a reply (message type 3) replaces the whole map.
void merge_push(JackeryProperties& into, const JackeryProperties& push);

/// The properties the drivers read, as the raw integers the unit sends. Units and ranges are the drivers' business.
struct JackeryStatus {
    std::optional<std::int64_t> battery_percent;      // rb
    std::optional<std::int64_t> input_watts;          // ip
    std::optional<std::int64_t> output_watts;         // op
    std::optional<std::int64_t> battery_temp_decic;   // bt, tenths of a degree C
    std::optional<std::int64_t> time_to_full_decih;   // it, tenths of an hour; 999 = not charging
    std::optional<std::int64_t> time_to_empty_decih;  // ot, tenths of an hour; 999 = not discharging
    std::optional<std::int64_t> error_code;           // ec
};

JackeryStatus status_from(const JackeryProperties& properties);

/// The SafetyMonitor's verdict for one frame. With no previous verdict (the first frame after Connect) it fails
/// closed: safe only at or above unsafe_below + hysteresis. Previously safe: safe while percent >= unsafe_below.
/// Previously unsafe: safe again at unsafe_below + hysteresis.
bool next_is_safe(std::optional<bool> previous, std::int64_t percent, std::int64_t unsafe_below,
                  std::int64_t hysteresis) noexcept;

}  // namespace alpacacore::vendor::jackery
