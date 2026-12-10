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

// A scripted Jackery Explorer 1000 v2 (FakeJackeryUnit) and the JackeryBle seam over it (FakeJackeryBle), for the
// link, driver, stress, contract-sweep and fake ConformU cases (decision 0015; decision 0028).
//
// The unit speaks the real wire: its advert is the RC4/CRC-16 service data the codec decodes, a status query must
// decrypt to DF EC 00 FC 03 00 under the session key (serial[9..15) + GUID + salt), and its replies are RC4'd,
// salted, CRC'd notifications of 160-byte pages (page 1 of 2 and page 2 of 2 for the default status, as on the rig
// 2026-12-08), with unsolicited pushes (message type 4, unpaged) between them when scripted.
//
// Synthetic identity only (decision 0028 rule 11): serial "TESTJACKERY0001", GUID 11 22 33 44 55 66 (66 55 44 33 22
// 11 after a reset), address AA:BB:CC:DD:EE:FF. No real unit's serial, GUID, address or captured bytes are here.
//
// Rules:
//  - Shared (a std::shared_ptr) by every FakeJackeryBle a factory makes, thread-safe (one mutex; poll threads call it
//    in alpacacore_tests), and it never blocks: the one wait is hold_next_connect(), a connect_hold() a test asked
//    for (connect_hold_gate.h), taken outside the mutex.
//  - Harsher than BlueZ where they differ (decision 0015 rule 4): read() returns at once, empty when nothing is
//    queued (an instant timeout); next_advert() returns nullopt at once when no advert is left in this scan; a
//    connect needs a sighting in this ble's scan (after a device removal, a fresh one); a write before a connect, or
//    after a loss, throws Gone; a push with no session connected is dropped.
//  - The violation ledger records every write that does not decrypt to the status query under the unit's key, and
//    a second session connected at once: decision 0028 rule 7 and the registry's open-once rule.
//  - opens() counts the private buses opened (start_scan on a fresh ble), closes() the first disconnect() of each
//    opened ble: every case ends with opens() == closes().
//
// KNOWN PARITY GAPS:
//  - No radio timing: a connect, a write and a reply take no time; deadlines are never waited out.
//  - No MTU negotiation: connect() answers the scripted mtu() (0 = BlueZ reported none).
//  - No TemporaryTimeout: a removed device comes back at the next scan.
//  - Pushes arrive only when a test calls push() or push_mid_reply(); the rig unit pushed {"sltb":2} unprompted.
//  - One unit per FakeJackeryUnit; adverts of other units are scripted with add_advert().

#include <alpacacore/vendor/jackery/jackery_ble.h>
#include <alpacacore/vendor/jackery/jackery_protocol.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "connect_hold_gate.h"
#include "locked_jackery_ble.h"

namespace alpacacore::test {

class FakeJackeryBle;

class FakeJackeryUnit {
public:
    using Bytes = std::vector<std::uint8_t>;
    using Guid = std::array<std::uint8_t, vendor::jackery::kGuidLength>;

    static constexpr std::string_view kSerial = "TESTJACKERY0001";
    static constexpr Guid kGuid{0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    static constexpr Guid kGuidAfterReset{0x66, 0x55, 0x44, 0x33, 0x22, 0x11};
    static constexpr std::string_view kAddress = "AA:BB:CC:DD:EE:FF";
    static constexpr std::uint8_t kAppType = 0x01;
    static constexpr std::size_t kPageBody = 160;
    static constexpr std::uint16_t kDefaultMtu = 247;
    static constexpr std::uint8_t kReplyAction = 0xFC;

    /// How the first page of the next reply is spoiled.
    enum class Corrupt : std::uint8_t {
        Crc,       // one byte flipped after encryption: the CRC check fails
        Prefix,    // no DF EC prefix
        WrongKey,  // encrypted under another GUID's key
    };

    /// An idle unit's status shape (26 keys, 211 bytes: two pages, 160 + 51; the rig's was 160 + 57).
    static std::string default_status_json() {
        return R"({"oen":0,"ast":0,"pal":0,"rb":75,"bt":233,"bs":0,"ip":0,"op":12,"it":999,"ot":57,"acip":0,)"
               R"("cip":0,"acov":0,"acohz":0,"acps":0,"acpss":0,"ec":0,"wss":0,"ta":0,"pmb":0,"tt":0,"ss":0,)"
               R"("lm":0,"sfc":0,"ups":0,"tmt":0})";
    }

    /// The advert a unit with this identity broadcasts (the codec's inverse, test side).
    static vendor::jackery::BleAdvert advert_for(std::string_view serial, std::string_view address, std::uint16_t model,
                                                 const Guid& guid, std::uint8_t battery, std::uint16_t reset_mark) {
        vendor::jackery::BleAdvert advert;
        advert.address = std::string(address);
        advert.company_id = static_cast<std::uint16_t>((static_cast<std::uint8_t>(serial.at(0)) << 8) | kAppType);
        for (std::size_t i = 1; i < serial.size(); ++i) {
            advert.manufacturer.push_back(static_cast<std::uint8_t>(serial[i]));
        }
        // One list, not insert then push_back: GCC 13 at -O3 reports a false -Wstringop-overflow on that (nightly
        // 2026-12-09). Reserved for the salt and CRC appended below.
        Bytes p{static_cast<std::uint8_t>(model >> 8),
                static_cast<std::uint8_t>(model & 0xFF),
                guid[0],
                guid[1],
                guid[2],
                guid[3],
                guid[4],
                guid[5],
                battery,
                static_cast<std::uint8_t>(reset_mark >> 8),
                static_cast<std::uint8_t>(reset_mark & 0xFF)};
        p.reserve(p.size() + 3);
        constexpr std::uint8_t salt = 0x5A;
        for (auto& b : p) b ^= salt;
        p.push_back(salt);
        put_le16(p, vendor::jackery::crc16_modbus(p));
        std::string key(serial.substr(0, 3));
        key += serial.substr(10, 5);
        key += "LYx*G!6u9#";  // the app's advert salt (the codec keeps its own copy)
        const Bytes k(key.begin(), key.end());
        vendor::jackery::rc4_apply(k, p);
        advert.service_data = std::move(p);
        return advert;
    }

    FakeJackeryUnit() = default;
    /// Another synthetic unit (e.g. "TESTJACKERY0002" at "AA:BB:CC:DD:EE:F2") for the cases that need two.
    FakeJackeryUnit(std::string serial, std::string address)
        : serial_(std::move(serial)), address_(std::move(address)) {}
    FakeJackeryUnit(const FakeJackeryUnit&) = delete;
    FakeJackeryUnit& operator=(const FakeJackeryUnit&) = delete;

    // ---- knobs ----

    /// The JSON the next replies carry (any bytes: the link must refuse what it cannot parse).
    void set_status(std::string json) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_json_ = std::move(json);
    }

    /// An unsolicited push (message type 4, unpaged, at most 255 bytes) queued now on every connected session.
    void push(const std::string& json) {
        std::lock_guard<std::mutex> lock(mutex_);
        const Bytes frame = push_frame_locked(json);
        for (Session* s : connected_) s->queue.push_back(frame);
    }

    /// A status reply queued now on every connected session with no query waiting for it, as a reply that arrives
    /// after its query timed out does.
    void late_reply() {
        std::lock_guard<std::mutex> lock(mutex_);
        for (Session* sess : connected_) {
            for (auto& frame : reply_frames_locked()) sess->queue.push_back(std::move(frame));
        }
    }

    /// The next reply carries this push between its first and second frame.
    void push_mid_reply(std::string json) {
        std::lock_guard<std::mutex> lock(mutex_);
        mid_reply_push_ = std::move(json);
    }

    /// The next `n` connect attempts fail with le-connection-abort-by-local (BleFailure::ConnectAborted).
    void abort_connects(int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        aborts_ = n;
    }

    /// After `n` more connect attempts, the next one finds the device object removed (BleFailure::DeviceRemoved);
    /// the unit then resets: a new GUID (kGuidAfterReset) and reset mark, so only a fresh scan's key decrypts it.
    void remove_device_after(int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        remove_after_ = n;
    }

    /// No advert of this unit is seen (off, out of range or held by the phone app).
    void absent(bool is_absent = true) {
        std::lock_guard<std::mutex> lock(mutex_);
        absent_ = is_absent;
    }

    /// start_scan() fails with this failure and text until adapter_ok().
    void adapter(vendor::jackery::BleFailure failure,
                 std::string message =
                     "Bluetooth adapter hci0 is blocked (rfkill). Run once: sudo rfkill unblock "
                     "bluetooth, then Connect again") {
        std::lock_guard<std::mutex> lock(mutex_);
        adapter_failure_ = failure;
        adapter_message_ = std::move(message);
    }
    void adapter_ok() {
        std::lock_guard<std::mutex> lock(mutex_);
        adapter_failure_.reset();
    }

    /// The next connect attempt fails with this failure (after any scripted aborts).
    void fail_next_connect(vendor::jackery::BleFailure failure, std::string message) {
        std::lock_guard<std::mutex> lock(mutex_);
        connect_failure_ = std::make_pair(failure, std::move(message));
    }

    /// The next write fails with this failure, writing nothing.
    void fail_next_write(vendor::jackery::BleFailure failure, std::string message) {
        std::lock_guard<std::mutex> lock(mutex_);
        write_failure_ = std::make_pair(failure, std::move(message));
    }

    /// What connect() reports as EE02's MTU (0: BlueZ reported none).
    void mtu(std::uint16_t value) {
        std::lock_guard<std::mutex> lock(mutex_);
        mtu_ = value;
    }

    /// The model code the advert carries (8 is the Explorer 1000 v2).
    void model(std::uint16_t code) {
        std::lock_guard<std::mutex> lock(mutex_);
        model_ = code;
    }

    /// While on, a status query gets no reply.
    void silence(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        silent_ = on;
    }

    /// Spoils the first frame of the next reply.
    void corrupt_next(Corrupt kind) {
        std::lock_guard<std::mutex> lock(mutex_);
        corrupt_ = kind;
    }

    /// The result code of the next replies (0 = success; non-zero answers one unpaged frame with no body).
    void reply_code(std::uint8_t code) {
        std::lock_guard<std::mutex> lock(mutex_);
        reply_code_ = code;
    }

    /// BlueZ reports the link gone: every connected session's next read or write throws BleError{Gone, reason}.
    void drop_link(const std::string& reason) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (Session* s : connected_) {
            s->gone = true;
            s->gone_reason = reason;
            s->connected = false;
        }
        connected_.clear();
    }

    /// The next connect waits connect_hold(d) before it answers (a ConnectHoldGate holds it until released).
    void hold_next_connect(std::chrono::milliseconds d) {
        std::lock_guard<std::mutex> lock(mutex_);
        hold_ = d;
    }

    /// Another advert seen before this unit's own in every scan (a neighbour, or a malformed one).
    void add_advert(vendor::jackery::BleAdvert advert) {
        std::lock_guard<std::mutex> lock(mutex_);
        extra_adverts_.push_back(std::move(advert));
    }

    // ---- ledger ----

    std::vector<std::string> calls() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return calls_;
    }
    std::size_t call_count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return calls_.size();
    }
    int count(std::string_view member) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count(calls_.begin(), calls_.end(), member));
    }
    /// Status queries that decrypted correctly.
    int queries() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(query_salts_.size());
    }
    /// The salt of each good query, in order.
    std::vector<std::uint8_t> query_salts() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return query_salts_;
    }
    int opens() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return opens_;
    }
    int closes() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return closes_;
    }
    /// Connect attempts that reached the unit (a sighting was in hand), successful or not.
    int connect_attempts() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return connect_attempts_;
    }
    /// Sessions connected now.
    int sessions() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(connected_.size());
    }
    /// Seam calls executing now; zero once every caller has returned.
    int in_flight() const { return in_flight_.load(); }
    std::vector<std::string> violations() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return violations_;
    }

private:
    friend class FakeJackeryBle;

    struct Session {
        bool opened = false;  // start_scan() was called: the private bus is open
        bool closed = false;  // disconnect() counted
        bool scanning = false;
        bool sighted = false;  // this unit's advert was handed out since the last start_scan()
        bool own_advert_served = false;
        std::size_t extra_index = 0;
        bool connected = false;
        bool gone = false;
        std::string gone_reason;
        std::deque<Bytes> queue;
    };

    struct InFlight {
        explicit InFlight(std::atomic<int>& n) : n_(n) { n_.fetch_add(1); }
        ~InFlight() { n_.fetch_sub(1); }
        InFlight(const InFlight&) = delete;
        InFlight& operator=(const InFlight&) = delete;
        std::atomic<int>& n_;
    };

    static void put_le16(Bytes& out, std::uint16_t v) {
        out.push_back(static_cast<std::uint8_t>(v & 0xFF));
        out.push_back(static_cast<std::uint8_t>(v >> 8));
    }

    vendor::jackery::SessionKey key_locked() const { return vendor::jackery::SessionKey::derive(serial_, guid_); }

    // DF EC + content, XOR salt, salt, CRC LSB first, RC4 under `key`.
    Bytes seal_locked(const Bytes& content, const vendor::jackery::SessionKey& key, bool with_prefix = true) {
        Bytes p;
        if (with_prefix) {
            p.push_back(0xDF);
            p.push_back(0xEC);
        }
        p.insert(p.end(), content.begin(), content.end());
        frame_salt_ = static_cast<std::uint8_t>(frame_salt_ % 255 + 1);
        for (auto& b : p) b ^= frame_salt_;
        p.push_back(frame_salt_);
        put_le16(p, vendor::jackery::crc16_modbus(p));
        vendor::jackery::rc4_apply(key.bytes(), p);
        return p;
    }

    Bytes push_frame_locked(const std::string& json) {
        if (json.size() > 255) throw std::logic_error("FakeJackeryUnit: a push body is at most 255 bytes");
        Bytes content{0x00, 0x00, vendor::jackery::kMsgTypePush, static_cast<std::uint8_t>(json.size())};
        content.insert(content.end(), json.begin(), json.end());
        return seal_locked(content, key_locked());
    }

    std::vector<Bytes> reply_frames_locked() {
        std::vector<Bytes> frames;
        const auto key = key_locked();
        if (reply_code_ != 0) {
            frames.push_back(seal_locked(
                Bytes{static_cast<std::uint8_t>(reply_code_ & 0x7F), kReplyAction, vendor::jackery::kMsgTypeReply, 0},
                key));
        } else {
            const std::size_t count = std::max<std::size_t>(1, (status_json_.size() + kPageBody - 1) / kPageBody);
            for (std::size_t i = 0; i < count; ++i) {
                const std::string body = status_json_.substr(i * kPageBody, kPageBody);
                const auto page = static_cast<std::uint16_t>(i + 1);
                const auto pages = static_cast<std::uint16_t>(count);
                Bytes content{0x80,
                              kReplyAction,
                              vendor::jackery::kMsgTypeReply,
                              static_cast<std::uint8_t>(body.size()),
                              static_cast<std::uint8_t>(page >> 8),
                              static_cast<std::uint8_t>(page & 0xFF),
                              static_cast<std::uint8_t>(pages >> 8),
                              static_cast<std::uint8_t>(pages & 0xFF)};
                content.insert(content.end(), body.begin(), body.end());
                if (i == 0 && corrupt_) {
                    const Corrupt kind = *corrupt_;
                    corrupt_.reset();
                    if (kind == Corrupt::Crc) {
                        Bytes f = seal_locked(content, key);
                        f.back() ^= 0x01;
                        frames.push_back(std::move(f));
                    } else if (kind == Corrupt::Prefix) {
                        frames.push_back(seal_locked(content, key, false));
                    } else {
                        const Guid other{0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5};
                        frames.push_back(seal_locked(content, vendor::jackery::SessionKey::derive(serial_, other)));
                    }
                } else {
                    frames.push_back(seal_locked(content, key));
                }
            }
        }
        if (mid_reply_push_) {
            Bytes push = push_frame_locked(*mid_reply_push_);
            mid_reply_push_.reset();
            // The push goes after the first page (frames is never empty). Built by appending, not by
            // vector::insert: GCC 13 at -O3 reports a false -Warray-bounds inside insert here (nightly 2026-12-09).
            std::vector<Bytes> with_push;
            with_push.reserve(frames.size() + 1);
            with_push.push_back(std::move(frames.front()));
            with_push.push_back(std::move(push));
            std::move(frames.begin() + 1, frames.end(), std::back_inserter(with_push));
            return with_push;
        }
        return frames;
    }

    // True when `wire` decrypts to the status query under the unit's key; records its salt.
    bool accept_query_locked(std::span<const std::uint8_t> wire) {
        if (wire.size() != vendor::jackery::kStatusQueryLength) return false;
        Bytes p(wire.begin(), wire.end());
        vendor::jackery::rc4_apply(key_locked().bytes(), p);
        const std::uint16_t crc = vendor::jackery::crc16_modbus(std::span<const std::uint8_t>(p.data(), 7));
        if (p[7] != (crc & 0xFF) || p[8] != (crc >> 8)) return false;
        const std::uint8_t salt = p[6];
        for (std::size_t i = 0; i < vendor::jackery::kStatusQueryPlain.size(); ++i) {
            if (static_cast<std::uint8_t>(p[i] ^ salt) != vendor::jackery::kStatusQueryPlain[i]) return false;
        }
        query_salts_.push_back(salt);
        return true;
    }

    // ---- the seam's side (FakeJackeryBle forwards here) ----

    void start_scan(Session& s) {
        InFlight f(in_flight_);
        std::lock_guard<std::mutex> lock(mutex_);
        calls_.emplace_back("start_scan");
        if (!s.opened) {
            s.opened = true;
            ++opens_;
        }
        if (adapter_failure_) throw vendor::jackery::BleError(*adapter_failure_, adapter_message_);
        s.scanning = true;
        s.sighted = false;
        s.own_advert_served = false;
        s.extra_index = 0;
    }

    std::optional<vendor::jackery::BleAdvert> next_advert(Session& s, const std::atomic<bool>* cancel) {
        InFlight f(in_flight_);
        std::lock_guard<std::mutex> lock(mutex_);
        calls_.emplace_back("next_advert");
        if (cancel && cancel->load()) return std::nullopt;
        if (!s.scanning) return std::nullopt;
        if (s.extra_index < extra_adverts_.size()) return extra_adverts_[s.extra_index++];
        if (absent_ || s.own_advert_served) return std::nullopt;
        s.own_advert_served = true;
        s.sighted = true;
        return advert_for(serial_, address_, model_, guid_, 75, reset_mark_);
    }

    void stop_scan(Session& s) noexcept {
        InFlight f(in_flight_);
        std::lock_guard<std::mutex> lock(mutex_);
        calls_.emplace_back("stop_scan");
        s.scanning = false;
    }

    std::uint16_t connect(Session& s, const std::string& address, const std::atomic<bool>* cancel) {
        InFlight f(in_flight_);
        std::chrono::milliseconds hold{0};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            calls_.emplace_back("connect");
            if (!s.sighted || address != address_) {
                throw vendor::jackery::BleError(vendor::jackery::BleFailure::Bus,
                                                "org.freedesktop.DBus.Error.UnknownObject: no such device");
            }
            hold = hold_;
            hold_ = std::chrono::milliseconds{0};
        }
        connect_hold(hold);  // connect_hold_gate.h; outside the mutex
        std::lock_guard<std::mutex> lock(mutex_);
        if (cancel && cancel->load()) {
            throw vendor::jackery::BleError(vendor::jackery::BleFailure::Cancelled, "connect cancelled");
        }
        ++connect_attempts_;
        if (remove_after_ == 0) {
            remove_after_ = -1;
            guid_ = kGuidAfterReset;
            ++reset_mark_;
            s.sighted = false;
            throw vendor::jackery::BleError(vendor::jackery::BleFailure::DeviceRemoved, "device object removed");
        }
        if (remove_after_ > 0) --remove_after_;
        if (aborts_ > 0) {
            --aborts_;
            throw vendor::jackery::BleError(vendor::jackery::BleFailure::ConnectAborted,
                                            "org.bluez.Error.Failed: le-connection-abort-by-local");
        }
        if (connect_failure_) {
            const auto failure = std::move(*connect_failure_);
            connect_failure_.reset();
            throw vendor::jackery::BleError(failure.first, failure.second);
        }
        if (!connected_.empty()) violations_.emplace_back("a second Bluetooth session connected at once");
        s.connected = true;
        s.gone = false;
        s.queue.clear();
        connected_.insert(&s);
        return mtu_;
    }

    void write(Session& s, std::span<const std::uint8_t> bytes) {
        InFlight f(in_flight_);
        std::lock_guard<std::mutex> lock(mutex_);
        calls_.emplace_back("write");
        if (s.gone) throw vendor::jackery::BleError(vendor::jackery::BleFailure::Gone, s.gone_reason);
        if (!s.connected) {
            throw vendor::jackery::BleError(vendor::jackery::BleFailure::Gone, "org.bluez.Error.NotConnected");
        }
        if (write_failure_) {
            const auto failure = std::move(*write_failure_);
            write_failure_.reset();
            throw vendor::jackery::BleError(failure.first, failure.second);
        }
        if (!accept_query_locked(bytes)) {
            violations_.push_back("a " + std::to_string(bytes.size()) +
                                  "-byte write that does not decrypt to the status query");
            return;
        }
        if (silent_) return;
        for (auto& frame : reply_frames_locked()) s.queue.push_back(std::move(frame));
    }

    std::vector<Bytes> read(Session& s) {
        InFlight f(in_flight_);
        std::lock_guard<std::mutex> lock(mutex_);
        calls_.emplace_back("read");
        if (s.gone) throw vendor::jackery::BleError(vendor::jackery::BleFailure::Gone, s.gone_reason);
        std::vector<Bytes> out(std::make_move_iterator(s.queue.begin()), std::make_move_iterator(s.queue.end()));
        s.queue.clear();
        return out;
    }

    void disconnect(Session& s) noexcept {
        InFlight f(in_flight_);
        std::lock_guard<std::mutex> lock(mutex_);
        calls_.emplace_back("disconnect");
        connected_.erase(&s);
        s.connected = false;
        s.scanning = false;
        s.queue.clear();
        if (s.opened && !s.closed) {
            s.closed = true;
            ++closes_;
        }
    }

    void forget(Session& s) noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_.erase(&s);
    }

    const std::string serial_{kSerial};
    const std::string address_{kAddress};
    mutable std::mutex mutex_;
    std::string status_json_ = default_status_json();
    std::optional<std::string> mid_reply_push_;
    int aborts_ = 0;
    int remove_after_ = -1;
    bool absent_ = false;
    std::optional<vendor::jackery::BleFailure> adapter_failure_;
    std::string adapter_message_;
    std::optional<std::pair<vendor::jackery::BleFailure, std::string>> connect_failure_;
    std::optional<std::pair<vendor::jackery::BleFailure, std::string>> write_failure_;
    std::uint16_t mtu_ = kDefaultMtu;
    std::uint16_t model_ = vendor::jackery::kSupportedModelCode;
    bool silent_ = false;
    std::optional<Corrupt> corrupt_;
    std::uint8_t reply_code_ = 0;
    std::chrono::milliseconds hold_{0};
    std::vector<vendor::jackery::BleAdvert> extra_adverts_;
    Guid guid_ = kGuid;
    std::uint16_t reset_mark_ = 1;
    std::uint8_t frame_salt_ = 0;
    std::set<Session*> connected_;

    std::vector<std::string> calls_;
    std::vector<std::uint8_t> query_salts_;
    std::vector<std::string> violations_;
    int opens_ = 0;
    int closes_ = 0;
    int connect_attempts_ = 0;
    std::atomic<int> in_flight_{0};
};

/// The JackeryBle seam over a FakeJackeryUnit. One per JackeryLink (it owns it); the unit outlives it.
class FakeJackeryBle final : public vendor::jackery::JackeryBle {
public:
    explicit FakeJackeryBle(std::shared_ptr<FakeJackeryUnit> unit) : unit_(std::move(unit)) {}
    ~FakeJackeryBle() override { unit_->forget(session_); }
    FakeJackeryBle(const FakeJackeryBle&) = delete;
    FakeJackeryBle& operator=(const FakeJackeryBle&) = delete;

    // The fake answers at once, so it has no wait for a cancel to end.
    void start_scan(const std::atomic<bool>* /*cancel*/) override { unit_->start_scan(session_); }
    std::optional<vendor::jackery::BleAdvert> next_advert(std::chrono::steady_clock::time_point,
                                                          const std::atomic<bool>* cancel) override {
        return unit_->next_advert(session_, cancel);
    }
    void stop_scan() noexcept override { unit_->stop_scan(session_); }
    std::uint16_t connect(const std::string& address, std::chrono::steady_clock::time_point,
                          const std::atomic<bool>* cancel) override {
        return unit_->connect(session_, address, cancel);
    }
    void write(std::span<const std::uint8_t> bytes) override { unit_->write(session_, bytes); }
    std::vector<std::vector<std::uint8_t>> read(std::chrono::steady_clock::time_point) override {
        return unit_->read(session_);
    }
    void disconnect() noexcept override { unit_->disconnect(session_); }

private:
    std::shared_ptr<FakeJackeryUnit> unit_;
    FakeJackeryUnit::Session session_;
};

/// The production-shaped factory: each JackeryLink gets a LockedJackeryBle over a FakeJackeryBle on `unit`.
inline vendor::jackery::JackeryBleFactory fake_jackery_ble_factory(std::shared_ptr<FakeJackeryUnit> unit) {
    return [unit = std::move(unit)]() -> std::unique_ptr<vendor::jackery::JackeryBle> {
        return std::make_unique<LockedJackeryBle>(std::make_unique<FakeJackeryBle>(unit));
    };
}

/// The bare FakeJackeryBle, for gated hold cases (no decorator mutex held across the hold).
inline vendor::jackery::JackeryBleFactory bare_fake_jackery_ble_factory(std::shared_ptr<FakeJackeryUnit> unit) {
    return [unit = std::move(unit)]() -> std::unique_ptr<vendor::jackery::JackeryBle> {
        return std::make_unique<FakeJackeryBle>(unit);
    };
}

}  // namespace alpacacore::test
