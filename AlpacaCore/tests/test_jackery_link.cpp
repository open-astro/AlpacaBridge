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

// JackeryLink (jackery_protocol_wrapper.h, decision 0028) over FakeJackeryUnit / FakeJackeryBle: the registry's
// open-once with cancellable waiters, the connect retry loop and its refusals, the coalesced status exchange,
// pushes, failed exchanges, loss, and the close on the last detach.
//
// Every Rig checks at its end that the unit saw no write other than the status query and no second session
// (decision 0028 rule 7), that every bus it opened was closed, and that no thrown text, link fault or log line of
// the case carries the session key, the GUID or the full serial (decision 0028 rule 11).

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/jackery/jackery_protocol_wrapper.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_jackery_ble.h"

using namespace alpacacore;
using namespace alpacacore::vendor::jackery;
using alpacacore::test::ConnectHoldGate;
using alpacacore::test::FakeJackeryUnit;

namespace {

using namespace std::chrono_literals;
using TaskTime = util::TaskClock::clock::time_point;

const std::string kSerial(FakeJackeryUnit::kSerial);
const TaskTime kT0 = TaskTime{} + std::chrono::hours(1);

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string hex(std::span<const std::uint8_t> bytes, const char* separator) {
    std::string out;
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        char b[3];
        std::snprintf(b, sizeof(b), "%02x", bytes[i]);
        if (i > 0) out += separator;
        out += b;
    }
    return out;
}

// Every form in which a secret or a unit's Bluetooth address could leak into a text (lower-cased; haystacks are
// lower-cased too). The address prefix covers every synthetic AA:BB:CC:DD:EE:Fx unit (decision 0028 rule 11).
std::vector<std::string> secret_forms() {
    std::vector<std::string> forms{lower(kSerial), lower("6*SY1c5B9@"), "aa:bb:cc:dd:ee:f", "aa_bb_cc_dd_ee_f"};
    for (const auto& guid : {FakeJackeryUnit::kGuid, FakeJackeryUnit::kGuidAfterReset}) {
        for (const char* sep : {"", ":", " ", "-"}) forms.push_back(hex(guid, sep));
        const auto key = SessionKey::derive(kSerial, guid);
        forms.push_back(hex(key.bytes(), ""));
        forms.push_back(hex(key.bytes(), " "));
        forms.push_back(lower(std::string(key.bytes().begin(), key.bytes().end())));
        forms.push_back(lower(std::string(guid.begin(), guid.end())));
    }
    return forms;
}

// Forwards to an inner seam and calls `hook(member, after)` around each call (cancel points for the cases).
class HookedBle final : public JackeryBle {
public:
    using Hook = std::function<void(std::string_view member, bool after)>;
    HookedBle(std::unique_ptr<JackeryBle> inner, Hook hook) : inner_(std::move(inner)), hook_(std::move(hook)) {}

    void start_scan(const std::atomic<bool>* cancel) override {
        hook_("start_scan", false);
        inner_->start_scan(cancel);
    }
    std::optional<BleAdvert> next_advert(std::chrono::steady_clock::time_point deadline,
                                         const std::atomic<bool>* cancel) override {
        hook_("next_advert", false);
        return inner_->next_advert(deadline, cancel);
    }
    void stop_scan() noexcept override { inner_->stop_scan(); }
    std::uint16_t connect(const std::string& address, std::chrono::steady_clock::time_point deadline,
                          const std::atomic<bool>* cancel) override {
        hook_("connect", false);
        const auto mtu = inner_->connect(address, deadline, cancel);
        hook_("connect", true);
        return mtu;
    }
    void write(std::span<const std::uint8_t> bytes) override { inner_->write(bytes); }
    std::vector<std::vector<std::uint8_t>> read(std::chrono::steady_clock::time_point deadline) override {
        return inner_->read(deadline);
    }
    void disconnect() noexcept override { inner_->disconnect(); }

private:
    std::unique_ptr<JackeryBle> inner_;
    Hook hook_;
};

struct Rig {
    std::shared_ptr<FakeJackeryUnit> unit = std::make_shared<FakeJackeryUnit>();
    JackeryLinkTiming timing;
    std::mutex text_mutex;
    std::vector<std::string> texts;  // thrown texts, link faults and log lines of the case
    test::CaseLogSink sink{logging::LogLevel::Trace, [this](logging::LogLevel, std::string_view message) {
                               std::lock_guard<std::mutex> lock(text_mutex);
                               texts.emplace_back(message);
                           }};

    Rig() {
        reset_jackery_link_registry_for_testing();
        timing.retry_pause = 0ms;
    }

    ~Rig() {
        reset_jackery_link_registry_for_testing();
        if (std::uncaught_exceptions() > 0) return;
        CHECK(unit->violations().empty());
        CHECK(unit->opens() == unit->closes());
        CHECK(unit->in_flight() == 0);
        std::lock_guard<std::mutex> lock(text_mutex);
        for (const auto& text : texts) {
            const std::string haystack = lower(text);
            for (const auto& secret : secret_forms()) {
                INFO("text: " << text);
                CHECK(haystack.find(secret) == std::string::npos);
            }
        }
    }

    JackeryLinkConfig config(JackeryBleFactory make_ble = nullptr) const {
        return JackeryLinkConfig{kSerial, make_ble ? std::move(make_ble) : test::fake_jackery_ble_factory(unit),
                                 timing};
    }

    std::shared_ptr<JackeryLink> acquire(const std::atomic<bool>* cancel = nullptr) {
        return JackeryLink::acquire(config(), cancel);
    }

    void record(const std::string& text) {
        std::lock_guard<std::mutex> lock(text_mutex);
        texts.push_back(text);
    }

    // The Alpaca code fn throws (0 when it returns); its text joins the secret scan.
    int code_of(const std::function<void()>& fn, std::string* message = nullptr) {
        std::string text;
        const int code = test::error_code_of(fn, &text);
        record(text);
        if (message != nullptr) *message = text;
        return code;
    }

    std::string fault_of(const JackeryLink& link) {
        const std::string fault = link.link_fault();
        record(fault);
        return fault;
    }
};

bool contains(const std::string& text, std::string_view part) { return text.find(part) != std::string::npos; }

}  // namespace

// ---- open and identity ----

// Falsified by: jackery_protocol_wrapper.cpp finish_locked() putting info_.address back in its INFO line (the Rig's
// text scan finds aa:bb:cc:dd:ee:ff in the log).
TEST_CASE("Jackery link - acquire opens the unit and reports what the open learned", "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    REQUIRE(link);
    CHECK(link->info().serial == kSerial);
    CHECK(link->info().serial_tail() == "...0001");
    CHECK(link->info().address == "AA:BB:CC:DD:EE:FF");
    CHECK(link->info().model_code == 8);
    CHECK(link->info().model == "Explorer 1000 v2");
    CHECK(link->info().mtu == FakeJackeryUnit::kDefaultMtu);
    CHECK(link->link_alive());
    CHECK(rig.fault_of(*link).empty());
    CHECK(rig.unit->calls() == std::vector<std::string>{"start_scan", "next_advert", "stop_scan", "connect"});
    CHECK(rig.unit->opens() == 1);
    CHECK(rig.unit->closes() == 0);
    {
        // The INFO line names the unit by its serial tail only; the Rig's scan checks no line carries the address.
        std::lock_guard<std::mutex> lock(rig.text_mutex);
        const std::string connected = "Connected to the Jackery Explorer 1000 v2 ...0001 after 1 Bluetooth connect";
        CHECK(std::any_of(rig.texts.begin(), rig.texts.end(),
                          [&](const std::string& text) { return text.starts_with(connected); }));
    }
    link->detach();
    CHECK(rig.unit->closes() == 1);
    CHECK(rig.unit->calls().back() == "disconnect");
}

TEST_CASE("Jackery link - a lower-case serial keys the same unit", "[jackery][link][unit]") {
    Rig rig;
    auto config = rig.config();
    config.serial = lower(kSerial);
    auto first = JackeryLink::acquire(config, nullptr);
    auto second = rig.acquire();
    CHECK(first == second);
    CHECK(first->info().serial == kSerial);
    CHECK(rig.unit->opens() == 1);
    first->detach();
    second->detach();
}

TEST_CASE("Jackery link - a serial that is not 15 letters and digits is refused before any Bluetooth call",
          "[jackery][link][unit]") {
    Rig rig;
    auto config = rig.config();
    config.serial = "TESTJACKERY";
    std::string message;
    CHECK(rig.code_of([&] { JackeryLink::acquire(config, nullptr); }, &message) == AlpacaError::InvalidValue);
    CHECK(contains(message, "serialNumber must be the 15 letters and digits"));
    CHECK(rig.unit->call_count() == 0);
}

TEST_CASE("Jackery link - two acquires share one open; a different serial opens its own", "[jackery][link][unit]") {
    Rig rig;
    auto other = std::make_shared<FakeJackeryUnit>("TESTJACKERY0002", "AA:BB:CC:DD:EE:F2");
    auto a = rig.acquire();
    auto b = rig.acquire();
    CHECK(a == b);
    CHECK(rig.unit->opens() == 1);
    CHECK(rig.unit->count("connect") == 1);

    auto other_config = rig.config(test::fake_jackery_ble_factory(other));
    other_config.serial = "TESTJACKERY0002";
    auto c = JackeryLink::acquire(other_config, nullptr);
    CHECK(c != a);
    CHECK(c->info().serial_tail() == "...0002");
    CHECK(other->opens() == 1);

    a->detach();
    CHECK(rig.unit->closes() == 0);  // b still holds it
    b->detach();
    CHECK(rig.unit->closes() == 1);  // the last detach closes, on this thread
    b->detach();                     // a detach past zero is a no-op
    CHECK(rig.unit->closes() == 1);
    c->detach();
    CHECK(other->opens() == other->closes());
    CHECK(other->violations().empty());
}

TEST_CASE("Jackery link - a getter thread releasing the last copy does no Bluetooth I/O", "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    auto getter_copy = link;
    link->detach();  // the holder's close: the radio closes here
    CHECK(rig.unit->closes() == 1);
    const auto calls = rig.unit->call_count();
    link.reset();
    std::thread getter([copy = std::move(getter_copy)]() mutable { copy.reset(); });
    getter.join();
    CHECK(rig.unit->call_count() == calls);
}

TEST_CASE("Jackery link - a link closed by its last detach reopens for the next acquire", "[jackery][link][unit]") {
    Rig rig;
    auto first = rig.acquire();
    auto lingering = first;  // a getter's copy keeps the closed link in the registry
    first->detach();
    std::string message;
    CHECK(rig.code_of([&] { lingering->status(kT0); }, &message) == AlpacaError::NotConnected);
    CHECK(contains(message, "closed"));
    auto second = rig.acquire();
    CHECK(second != lingering);
    CHECK(rig.unit->opens() == 2);
    CHECK(second->status(kT0).battery_percent == 75);
    second->detach();
}

TEST_CASE("Jackery link - 28 connect aborts then a hold opens the link", "[jackery][link][unit]") {
    Rig rig;
    rig.timing.retry_pause = 1ms;
    rig.unit->abort_connects(28);
    auto link = rig.acquire();
    CHECK(link->link_alive());
    CHECK(rig.unit->connect_attempts() == 29);
    CHECK(rig.unit->count("start_scan") == 1);  // an abort retries on the same address, no rescan
    link->detach();
}

TEST_CASE("Jackery link - connect aborts past the attempt budget refuse with the count", "[jackery][link][unit]") {
    Rig rig;
    rig.unit->abort_connects(1000);
    std::string message;
    CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message ==
          "Could not hold a Bluetooth connection to the Jackery ...0001 after 128 attempts in 60 s "
          "(org.bluez.Error.Failed: le-connection-abort-by-local)");
    CHECK(rig.unit->connect_attempts() == 128);
    CHECK(rig.unit->closes() == 1);
}

TEST_CASE("Jackery link - a spent open budget refuses before any connect", "[jackery][link][unit]") {
    Rig rig;
    rig.timing.open_budget = 0ms;
    std::string message;
    CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Could not hold a Bluetooth connection to the Jackery ...0001 after 0 attempts in 0 s");
    CHECK(rig.unit->count("connect") == 0);
}

TEST_CASE("Jackery link - a removed device object rescans and derives the key from the fresh advert",
          "[jackery][link][unit]") {
    Rig rig;
    rig.unit->abort_connects(1);
    rig.unit->remove_device_after(1);  // attempt 1 aborts, attempt 2 finds the device removed and the unit reset
    auto link = rig.acquire();
    CHECK(rig.unit->count("start_scan") == 2);
    CHECK(rig.unit->connect_attempts() == 3);
    // Only the key from the second scan's GUID decrypts the reset unit: a stale key is a violation and a timeout.
    CHECK(link->status(kT0).battery_percent == 75);
    CHECK(rig.unit->queries() == 1);
    link->detach();
}

TEST_CASE("Jackery link - a unit not seen in the scan window is refused with the operator text",
          "[jackery][link][unit]") {
    Rig rig;
    rig.unit->absent();
    std::string message;
    CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message ==
          "No Jackery with serial ...0001 answered a 30 s Bluetooth scan; check it is on, the Wi-Fi/Bluetooth "
          "icon shows on its screen, it is in range and not connected to the phone app");
    CHECK(rig.unit->count("connect") == 0);
    CHECK(rig.unit->count("stop_scan") == 1);

    // The failed entry does not block the next Connect.
    rig.unit->absent(false);
    auto link = rig.acquire();
    CHECK(link->link_alive());
    link->detach();
}

TEST_CASE("Jackery link - a blocked or missing adapter refuses with the adapter's text", "[jackery][link][unit]") {
    Rig rig;
    rig.unit->adapter(BleFailure::AdapterUnavailable);
    std::string message;
    CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message ==
          "Bluetooth adapter hci0 is blocked (rfkill). Run once: sudo rfkill unblock bluetooth, then Connect again");
    rig.unit->adapter(BleFailure::Timeout, "org.freedesktop.DBus.Error.NoReply: GetManagedObjects timed out");
    CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(contains(message, "NoReply"));
    CHECK(rig.unit->opens() == 2);
}

TEST_CASE("Jackery link - a model other than the Explorer 1000 v2 is refused", "[jackery][link][unit]") {
    Rig rig;
    rig.unit->model(9);
    std::string message;
    CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Jackery model code 9 is not supported; this driver serves the Explorer 1000 v2");
    CHECK(rig.unit->count("connect") == 0);
}

TEST_CASE("Jackery link - any reported MTU is accepted and kept for the log", "[jackery][link][unit]") {
    Rig rig;
    for (const std::uint16_t mtu : {std::uint16_t{0}, std::uint16_t{23}, std::uint16_t{517}}) {
        rig.unit->mtu(mtu);
        auto link = rig.acquire();
        CHECK(link->info().mtu == mtu);
        CHECK(link->status(kT0).battery_percent == 75);
        link->detach();
    }
}

TEST_CASE("Jackery link - connect failures other than an abort end the open", "[jackery][link][unit]") {
    Rig rig;
    std::string message;
    rig.unit->fail_next_connect(BleFailure::Protocol, "EE02 does not notify");
    CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Unexpected Jackery Bluetooth layout (EE01/EE02): EE02 does not notify");
    rig.unit->fail_next_connect(BleFailure::Bus, "org.bluez.Error.AuthenticationFailed");
    CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "org.bluez.Error.AuthenticationFailed");
    CHECK(rig.unit->connect_attempts() == 2);
    CHECK(rig.unit->opens() == 2);
}

TEST_CASE("Jackery link - no Bluetooth session to create refuses the Connect", "[jackery][link][unit]") {
    Rig rig;
    std::string message;
    auto config = rig.config();
    config.make_ble = [] { return std::unique_ptr<JackeryBle>(); };
    CHECK(rig.code_of([&] { JackeryLink::acquire(config, nullptr); }, &message) == AlpacaError::NotConnected);
    CHECK(contains(message, "Bluetooth is unavailable"));
    config.make_ble = nullptr;
    CHECK(rig.code_of([&] { JackeryLink::acquire(config, nullptr); }, &message) == AlpacaError::NotConnected);
}

TEST_CASE("Jackery link - other units' and malformed adverts are skipped", "[jackery][link][unit]") {
    Rig rig;
    // A neighbour, a manufacturer field one byte short, and this unit's serial with a failed checksum.
    rig.unit->add_advert(
        FakeJackeryUnit::advert_for("TESTJACKERY0002", "AA:BB:CC:DD:EE:F2", 8, FakeJackeryUnit::kGuid, 50, 1));
    auto short_advert = FakeJackeryUnit::advert_for(kSerial, "AA:BB:CC:DD:EE:F3", 8, FakeJackeryUnit::kGuid, 50, 1);
    short_advert.manufacturer.pop_back();
    rig.unit->add_advert(short_advert);
    auto bad_crc = FakeJackeryUnit::advert_for(kSerial, "AA:BB:CC:DD:EE:F4", 8, FakeJackeryUnit::kGuid, 50, 1);
    bad_crc.service_data[3] ^= 0x01;
    rig.unit->add_advert(bad_crc);
    auto link = rig.acquire();
    CHECK(link->info().address == "AA:BB:CC:DD:EE:FF");
    CHECK(rig.unit->count("next_advert") == 4);
    link->detach();
}

// Adverts that keep arriving do not extend the scan: a spent window or open budget ends it at the next advert that is
// not this unit's, although this unit's own advert waits behind it.
TEST_CASE("Jackery link - adverts of other units do not keep a scan running past its window or the open budget",
          "[jackery][link][unit]") {
    Rig rig;
    for (const char* address : {"AA:BB:CC:DD:EE:F1", "AA:BB:CC:DD:EE:F2", "AA:BB:CC:DD:EE:F3"}) {
        rig.unit->add_advert(FakeJackeryUnit::advert_for("TESTJACKERY0002", address, 8, FakeJackeryUnit::kGuid, 50, 1));
    }
    std::string message;
    SECTION("scan window") {
        rig.timing.scan_window = 0ms;
        CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
        CHECK(message.starts_with("No Jackery with serial ...0001 answered a 0 s Bluetooth scan"));
    }
    SECTION("open budget") {
        rig.timing.open_budget = 0ms;
        CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
        CHECK(message.starts_with("No Jackery with serial ...0001 answered a 30 s Bluetooth scan"));
    }
    CHECK(rig.unit->count("next_advert") == 1);
    CHECK(rig.unit->count("stop_scan") == 1);
    CHECK(rig.unit->count("connect") == 0);
}

TEST_CASE("Jackery link - a unit heard without service data is refused with the wireless-icon text",
          "[jackery][link][unit]") {
    // Rig 2026-12-10: with its wireless asleep the unit sent its serial but no 0xBDEE service data, so no key.
    Rig rig;
    rig.unit->absent();
    auto partial = FakeJackeryUnit::advert_for(kSerial, "AA:BB:CC:DD:EE:F1", 8, FakeJackeryUnit::kGuid, 50, 1);
    partial.service_data.clear();
    rig.unit->add_advert(partial);
    std::string message;
    CHECK(rig.code_of([&] { rig.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message ==
          "The Jackery with serial ...0001 is in range but its Bluetooth sent only its serial, not the data a "
          "connection needs; make sure the Wi-Fi/Bluetooth icon shows on its screen, then Connect again");
    CHECK(rig.unit->count("connect") == 0);
    CHECK(rig.unit->count("stop_scan") == 1);

    // An advert of this serial that failed its checksum in the same scan does not change the text.
    Rig mixed;
    mixed.unit->absent();
    auto bad_crc = FakeJackeryUnit::advert_for(kSerial, "AA:BB:CC:DD:EE:F3", 8, FakeJackeryUnit::kGuid, 50, 1);
    bad_crc.service_data[3] ^= 0x01;
    mixed.unit->add_advert(bad_crc);
    mixed.unit->add_advert(partial);
    CHECK(mixed.code_of([&] { mixed.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message.starts_with("The Jackery with serial ...0001 is in range but its Bluetooth sent only its serial"));

    // Another unit heard without service data is not this unit: the plain not-found text.
    Rig other;
    other.unit->absent();
    auto neighbour =
        FakeJackeryUnit::advert_for("TESTJACKERY0002", "AA:BB:CC:DD:EE:F2", 8, FakeJackeryUnit::kGuid, 50, 1);
    neighbour.service_data.clear();
    other.unit->add_advert(neighbour);
    CHECK(other.code_of([&] { other.acquire(); }, &message) == AlpacaError::NotConnected);
    CHECK(message.starts_with("No Jackery with serial ...0001 answered a 30 s Bluetooth scan"));
}

TEST_CASE("Jackery link - an advert without service data is skipped and the full advert connects",
          "[jackery][link][unit]") {
    Rig rig;
    auto partial = FakeJackeryUnit::advert_for(kSerial, "AA:BB:CC:DD:EE:F1", 8, FakeJackeryUnit::kGuid, 50, 1);
    partial.service_data.clear();
    rig.unit->add_advert(partial);
    auto link = rig.acquire();
    CHECK(link->info().address == "AA:BB:CC:DD:EE:FF");
    CHECK(rig.unit->count("next_advert") == 2);
    CHECK(link->status(kT0).battery_percent == 75);
    link->detach();
}

// ---- cancel ----

TEST_CASE("Jackery link - a cancel set before acquire touches no Bluetooth", "[jackery][link][unit]") {
    Rig rig;
    std::atomic<bool> cancel{true};
    std::string message;
    CHECK(rig.code_of([&] { rig.acquire(&cancel); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Jackery connection cancelled by Disconnect");
    CHECK(rig.unit->call_count() == 0);
}

TEST_CASE("Jackery link - a cancel during the scan or the connect ends the open and closes the bus",
          "[jackery][link][unit]") {
    for (const char* point : {"next_advert", "connect", "connect-after"}) {
        INFO("cancel at " << point);
        Rig rig;
        std::atomic<bool> cancel{false};
        const std::string at(point);
        auto make = [&] {
            return std::make_unique<HookedBle>(std::make_unique<test::FakeJackeryBle>(rig.unit),
                                               [&](std::string_view member, bool after) {
                                                   if (std::string(member) + (after ? "-after" : "") == at) {
                                                       cancel.store(true);
                                                   }
                                               });
        };
        std::string message;
        CHECK(rig.code_of([&] { JackeryLink::acquire(rig.config(make), &cancel); }, &message) ==
              AlpacaError::NotConnected);
        CHECK(message == "Jackery connection cancelled by Disconnect");
        CHECK(rig.unit->calls().back() == "disconnect");
        CHECK(rig.unit->closes() == 1);
    }
}

TEST_CASE("Jackery link - a cancel during the retry pause ends the open within a slice", "[jackery][link][unit]") {
    Rig rig;
    rig.timing.retry_pause = 10s;
    rig.unit->abort_connects(5);
    std::atomic<bool> cancel{false};
    int code = 0;
    std::thread opener([&] { code = test::worker_code_of([&] { rig.acquire(&cancel); }); });
    REQUIRE(test::wait_until([&] { return rig.unit->connect_attempts() >= 1; }));
    const auto cancelled_at = std::chrono::steady_clock::now();
    cancel.store(true);
    opener.join();
    CHECK(std::chrono::steady_clock::now() - cancelled_at < 2s);
    CHECK(code == AlpacaError::NotConnected);
    CHECK(rig.unit->connect_attempts() == 1);
}

TEST_CASE("Jackery link - a waiter on an opening link is cancelled within a slice without attaching",
          "[jackery][link][unit]") {
    Rig rig;
    ConnectHoldGate gate;
    rig.unit->hold_next_connect(5s);
    std::shared_ptr<JackeryLink> opened;
    std::thread opener([&] { opened = rig.acquire(); });
    REQUIRE(gate.wait_entered(5s));

    std::atomic<bool> cancel{false};
    std::atomic<bool> started{false};
    int code = 0;
    std::thread waiter([&] {
        started.store(true);
        code = test::worker_code_of([&] { rig.acquire(&cancel); });
    });
    REQUIRE(test::wait_until([&] { return started.load(); }));
    // Real time: lets the waiter reach its 50 ms open_cv_ wait; a cancel seen earlier ends it the same way.
    std::this_thread::sleep_for(100ms);
    const auto cancelled_at = std::chrono::steady_clock::now();
    cancel.store(true);
    waiter.join();
    CHECK(std::chrono::steady_clock::now() - cancelled_at < 1s);
    CHECK(code == AlpacaError::NotConnected);

    gate.release();
    opener.join();
    REQUIRE(opened);
    opened->detach();  // the only holder: the waiter never attached
    CHECK(rig.unit->closes() == 1);
    CHECK(rig.unit->opens() == 1);
}

TEST_CASE("Jackery link - a waiter whose opener was cancelled opens the link itself", "[jackery][link][unit]") {
    Rig rig;
    ConnectHoldGate gate;
    rig.unit->hold_next_connect(5s);
    std::atomic<bool> opener_cancel{false};
    int opener_code = 0;
    std::thread opener([&] { opener_code = test::worker_code_of([&] { rig.acquire(&opener_cancel); }); });
    REQUIRE(gate.wait_entered(5s));

    std::shared_ptr<JackeryLink> waited;
    std::atomic<bool> started{false};
    std::thread waiter([&] {
        started.store(true);
        waited = rig.acquire();
    });
    REQUIRE(test::wait_until([&] { return started.load(); }));
    std::this_thread::sleep_for(100ms);  // real time: lets the waiter reach its wait on the opening link
    opener_cancel.store(true);
    gate.release();
    opener.join();
    waiter.join();
    CHECK(opener_code == AlpacaError::NotConnected);
    REQUIRE(waited);
    CHECK(waited->link_alive());
    CHECK(rig.unit->opens() == 2);
    CHECK(waited->status(kT0).battery_percent == 75);
    waited->detach();
}

TEST_CASE("Jackery link - a waiter whose opener failed gets the same refusal", "[jackery][link][unit]") {
    Rig rig;
    ConnectHoldGate gate;
    rig.unit->hold_next_connect(5s);
    rig.unit->fail_next_connect(BleFailure::Protocol, "EE01 does not write without response");
    int opener_code = 0;
    std::thread opener([&] { opener_code = test::worker_code_of([&] { rig.acquire(); }); });
    REQUIRE(gate.wait_entered(5s));
    rig.unit->absent();  // the scan is done: a fresh open from here is refused as not seen

    std::string waiter_message;
    int waiter_code = 0;
    std::atomic<bool> started{false};
    std::thread waiter([&] {
        started.store(true);
        try {
            rig.acquire();
        } catch (const AlpacaException& e) {
            waiter_code = e.error_code();
            waiter_message = e.what();
        }
    });
    REQUIRE(test::wait_until([&] { return started.load(); }));
    std::this_thread::sleep_for(100ms);  // real time: lets the waiter reach its wait on the opening link
    gate.release();
    opener.join();
    waiter.join();
    rig.record(waiter_message);
    CHECK(opener_code == AlpacaError::NotConnected);
    // The waiter either waited out the failed open (the same text) or, arriving after it, opened afresh and was
    // refused by the scan.
    CHECK(waiter_code == AlpacaError::NotConnected);
    CHECK(contains(waiter_message, "EE01 does not write without response") == (rig.unit->opens() == 1));
}

// #3371: the link the waiter waited for is closed again before the waiter attaches, so it opens its own.
// Falsified by: jackery_protocol_wrapper.cpp attach() dropping `closed_ ||` (the waiter gets a link whose radio is
// closed, and its first status query fails).
TEST_CASE("Jackery link - a waiter whose link closes before it attaches opens the link itself",
          "[jackery][link][unit]") {
    Rig rig;
    ConnectHoldGate gate;
    rig.unit->hold_next_connect(5s);
    std::shared_ptr<JackeryLink> opened;
    std::thread opener([&] { opened = rig.acquire(); });
    const bool opening = gate.wait_entered(5s);
    std::atomic<int> waits{0};
    set_jackery_waiter_hook_for_testing([&] {
        if (waits++ != 0) return;
        gate.release();
        opener.join();
        opened->detach();
    });
    std::shared_ptr<JackeryLink> waited;
    const int code = test::worker_code_of([&] { waited = rig.acquire(); });
    set_jackery_waiter_hook_for_testing({});
    gate.release();
    if (opener.joinable()) opener.join();
    REQUIRE(opening);
    REQUIRE(code == 0);
    REQUIRE(waits == 1);
    REQUIRE(waited);
    CHECK(waited != opened);
    CHECK(rig.unit->opens() == 2);
    CHECK(waited->status(kT0).battery_percent == 75);
    waited->detach();
}

// #3371: a waiter whose opener succeeds holds the same link, so the opener's detach leaves the radio open.
// Falsified by: jackery_protocol_wrapper.cpp acquire() returning the waited link without `&& link->impl_->attach()`
// (the opener's detach closes the radio under the waiter).
TEST_CASE("Jackery link - a waiter whose opener succeeds shares the link and keeps it open", "[jackery][link][unit]") {
    Rig rig;
    ConnectHoldGate gate;
    rig.unit->hold_next_connect(5s);
    std::shared_ptr<JackeryLink> opened;
    std::thread opener([&] { opened = rig.acquire(); });
    const bool opening = gate.wait_entered(5s);
    std::atomic<int> waits{0};
    set_jackery_waiter_hook_for_testing([&] {
        ++waits;
        gate.release();
    });
    std::shared_ptr<JackeryLink> waited;
    const int code = test::worker_code_of([&] { waited = rig.acquire(); });
    set_jackery_waiter_hook_for_testing({});
    gate.release();
    opener.join();
    REQUIRE(opening);
    REQUIRE(code == 0);
    REQUIRE(waits == 1);
    REQUIRE(opened);
    CHECK(waited == opened);
    CHECK(rig.unit->opens() == 1);
    opened->detach();
    CHECK(waited->link_alive());
    CHECK(waited->status(kT0).battery_percent == 75);
    waited->detach();
}

TEST_CASE("Jackery link - a waiter racing the last detach always ends with a live attached link",
          "[jackery][link][unit]") {
    for (int round = 0; round < 20; ++round) {
        Rig rig;
        ConnectHoldGate gate;
        rig.unit->hold_next_connect(5s);
        std::thread opener([&] {
            auto link = rig.acquire();
            link->detach();  // races the waiter's attach
        });
        REQUIRE(gate.wait_entered(5s));
        std::shared_ptr<JackeryLink> waited;
        std::thread waiter([&] { waited = rig.acquire(); });
        gate.release();
        opener.join();
        waiter.join();
        REQUIRE(waited);
        CHECK(waited->link_alive());
        CHECK(waited->status(kT0 + std::chrono::seconds(10 * round)).battery_percent == 75);
        waited->detach();
        CHECK(rig.unit->sessions() == 0);
    }
}

// ---- status ----

TEST_CASE("Jackery link - status writes one query and returns the reassembled reply", "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    const auto s = link->status(kT0);
    CHECK(s.battery_percent == 75);
    CHECK(s.input_watts == 0);
    CHECK(s.output_watts == 12);
    CHECK(s.battery_temp_decic == 233);
    CHECK(s.time_to_full_decih == 999);
    CHECK(s.time_to_empty_decih == 57);
    CHECK(s.error_code == 0);
    CHECK(rig.unit->queries() == 1);
    CHECK(rig.unit->count("write") == 1);
    link->detach();
}

TEST_CASE("Jackery link - a sibling's reply younger than the coalesce window is reused", "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    link->status(kT0);
    link->status(kT0 + 1999ms);
    CHECK(rig.unit->queries() == 1);
    link->status(kT0 + 2s);
    CHECK(rig.unit->queries() == 2);
    // A time before the last reply (another device's clock) never reuses it.
    link->status(kT0);
    CHECK(rig.unit->queries() == 3);
    link->detach();
}

TEST_CASE("Jackery link - pushes merge into the status, between pages included", "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    link->status(kT0);
    rig.unit->push(R"({"ip":120})");
    rig.unit->push("not json");       // dropped
    auto s = link->status(kT0 + 1s);  // coalesced: the drained push is merged without a query
    CHECK(rig.unit->queries() == 1);
    CHECK(s.input_watts == 120);
    CHECK(s.battery_percent == 75);

    rig.unit->push_mid_reply(R"({"op":40})");
    s = link->status(kT0 + 5s);
    CHECK(rig.unit->queries() == 2);
    CHECK(s.output_watts == 40);  // the push between pages is kept on top of the reply
    CHECK(s.input_watts == 0);    // the reply replaced the earlier push
    CHECK(s.battery_percent == 75);
    link->detach();
}

TEST_CASE("Jackery link - a reply arriving after its query is ignored", "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    link->status(kT0);
    rig.unit->set_status(R"({"rb":10})");
    rig.unit->late_reply();
    // The late reply is drained and ignored; the coalesced status is still the last good one.
    CHECK(link->status(kT0 + 1s).battery_percent == 75);
    CHECK(link->status(kT0 + 3s).battery_percent == 10);
    link->detach();
}

TEST_CASE("Jackery link - a spoiled reply page times out the exchange and keeps the link", "[jackery][link][unit]") {
    for (const auto kind :
         {FakeJackeryUnit::Corrupt::Crc, FakeJackeryUnit::Corrupt::Prefix, FakeJackeryUnit::Corrupt::WrongKey}) {
        Rig rig;
        auto link = rig.acquire();
        rig.unit->corrupt_next(kind);
        std::string message;
        CHECK(rig.code_of([&] { link->status(kT0); }, &message) == AlpacaError::DriverException);
        CHECK(message == "Jackery did not answer the status query within 5 s");
        CHECK(link->link_alive());
        CHECK(rig.fault_of(*link) == message);
        CHECK(link->status(kT0 + 5s).battery_percent == 75);
        CHECK(rig.fault_of(*link).empty());  // a good reply clears the fault
        link->detach();
    }
}

TEST_CASE("Jackery link - silence times out with the configured reply timeout", "[jackery][link][unit]") {
    Rig rig;
    rig.timing.reply_timeout = 250ms;
    auto link = rig.acquire();
    rig.unit->silence(true);
    std::string message;
    CHECK(rig.code_of([&] { link->status(kT0); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Jackery did not answer the status query within 250 ms");
    CHECK(link->link_alive());
    link->detach();
}

TEST_CASE("Jackery link - a failed exchange is a DriverException with the link still alive", "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    std::string message;

    rig.unit->reply_code(1);
    CHECK(rig.code_of([&] { link->status(kT0); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Jackery answered the status query with result code 1");
    rig.unit->reply_code(0);

    rig.unit->set_status("not json");
    CHECK(rig.code_of([&] { link->status(kT0); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Jackery status reply is not a JSON object");

    rig.unit->set_status(R"({"ip":1})");
    CHECK(rig.code_of([&] { link->status(kT0); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Jackery status reply carried no battery charge");

    // 9000 bytes in 57 pages: over the 8192-byte reassembly bound, so dropped, then a timeout.
    rig.unit->set_status(R"({"rb":75,"pad":")" + std::string(8970, 'x') + R"("})");
    CHECK(rig.code_of([&] { link->status(kT0); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Jackery did not answer the status query within 5 s");

    rig.unit->set_status(FakeJackeryUnit::default_status_json());
    rig.unit->fail_next_write(BleFailure::Timeout, "WriteValue timed out");
    CHECK(rig.code_of([&] { link->status(kT0); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Jackery status query failed: WriteValue timed out");
    rig.unit->fail_next_write(BleFailure::Bus, "org.bluez.Error.InProgress");
    CHECK(rig.code_of([&] { link->status(kT0); }, &message) == AlpacaError::DriverException);

    CHECK(link->link_alive());
    CHECK(link->status(kT0).battery_percent == 75);
    link->detach();
}

TEST_CASE("Jackery link - BlueZ loss evidence loses the link, closes the radio and freezes the ledger",
          "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    link->status(kT0);
    rig.unit->drop_link("org.bluez.Device1 Connected=false");
    std::string message;
    CHECK(rig.code_of([&] { link->status(kT0 + 5s); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Jackery Bluetooth link lost: org.bluez.Device1 Connected=false");
    CHECK_FALSE(link->link_alive());
    CHECK(rig.fault_of(*link) == message);
    CHECK(rig.unit->closes() == 1);

    // Nothing reaches BlueZ after a loss: no reconnect, no query (decision 0028 rule 6).
    const auto calls = rig.unit->call_count();
    CHECK(rig.code_of([&] { link->status(kT0 + 10s); }) == AlpacaError::NotConnected);
    link->declare_link_lost("later");
    link->detach();
    CHECK(rig.unit->call_count() == calls);
    CHECK(rig.fault_of(*link) == message);

    // The next Connect opens a fresh session with a new scan.
    auto relinked = rig.acquire();
    CHECK(relinked != link);
    CHECK(rig.unit->opens() == 2);
    CHECK(relinked->status(kT0 + 15s).battery_percent == 75);
    relinked->detach();
}

TEST_CASE("Jackery link - a loss while the other holder still attaches is seen by both", "[jackery][link][unit]") {
    Rig rig;
    auto a = rig.acquire();
    auto b = rig.acquire();
    rig.unit->drop_link("org.bluez.Error.NotConnected");
    CHECK(rig.code_of([&] { a->status(kT0); }) == AlpacaError::NotConnected);
    CHECK_FALSE(b->link_alive());
    // A third device's Connect does not attach to the lost link.
    auto c = rig.acquire();
    CHECK(c != a);
    CHECK(c->link_alive());
    a->detach();
    b->detach();
    c->detach();
}

TEST_CASE("Jackery link - declare_link_lost is idempotent and keeps the first reason", "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    link->declare_link_lost("Jackery status queries have had no valid reply for 30 s");
    link->declare_link_lost("second");
    CHECK_FALSE(link->link_alive());
    CHECK(rig.fault_of(*link) == "Jackery status queries have had no valid reply for 30 s");
    CHECK(rig.unit->count("disconnect") == 1);
    std::string message;
    CHECK(rig.code_of([&] { link->status(kT0); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "Jackery status queries have had no valid reply for 30 s");
    link->detach();
    CHECK(rig.unit->count("disconnect") == 1);
}

TEST_CASE("Jackery link - the query salt runs 1 to 255 and wraps to 1", "[jackery][link][unit]") {
    Rig rig;
    auto link = rig.acquire();
    for (int i = 0; i < 256; ++i) link->status(kT0 + std::chrono::seconds(3 * i));
    const auto salts = rig.unit->query_salts();
    REQUIRE(salts.size() == 256);
    CHECK(salts[0] == 1);
    CHECK(salts[254] == 255);
    CHECK(salts[255] == 1);
    link->detach();
}

TEST_CASE("Jackery link - no text, fault or log line carries the key, the GUID or the full serial",
          "[jackery][link][unit]") {
    // Every Rig scans its case's texts at its end; this case drives each refusal and failure once more under one
    // rig, so the scan sees them side by side.
    Rig rig;
    rig.unit->absent();
    rig.code_of([&] { rig.acquire(); });
    rig.unit->absent(false);
    rig.unit->model(7);
    rig.code_of([&] { rig.acquire(); });
    rig.unit->model(8);
    rig.unit->abort_connects(3);
    rig.timing.max_connect_attempts = 2;
    rig.code_of([&] { rig.acquire(); });
    rig.timing.max_connect_attempts = 128;
    auto link = rig.acquire();
    rig.unit->corrupt_next(FakeJackeryUnit::Corrupt::WrongKey);
    rig.code_of([&] { link->status(kT0); });
    rig.fault_of(*link);
    rig.unit->drop_link("gone");
    rig.code_of([&] { link->status(kT0 + 5s); });
    rig.fault_of(*link);
    link->detach();
    std::lock_guard<std::mutex> lock(rig.text_mutex);
    CHECK(rig.texts.size() > 10);
}

TEST_CASE("Jackery link - FakeJackeryBle is harsher than BlueZ where they differ", "[jackery][link][unit]") {
    auto unit = std::make_shared<FakeJackeryUnit>();
    test::FakeJackeryBle ble(unit);
    const std::string address(FakeJackeryUnit::kAddress);
    const std::array<std::uint8_t, kStatusQueryLength> junk{};
    ble.start_scan(nullptr);
    // A connect needs a sighting in this scan, and a write needs a connect.
    CHECK(test::error_code_of([&] { ble.connect(address, {}, nullptr); }) == AlpacaError::DriverException);
    CHECK(test::error_code_of([&] { ble.write(junk); }) == AlpacaError::NotConnected);
    REQUIRE(ble.next_advert({}, nullptr));
    CHECK_FALSE(ble.next_advert({}, nullptr));  // one sighting per scan, then an instant timeout
    ble.stop_scan();
    CHECK(ble.connect(address, {}, nullptr) == FakeJackeryUnit::kDefaultMtu);
    // A write other than the status query is a violation and gets no reply; the query gets two pages.
    ble.write(junk);
    CHECK(unit->violations().size() == 1);
    CHECK(ble.read({}).empty());
    ble.write(encrypt_status_query(SessionKey::derive(kSerial, FakeJackeryUnit::kGuid), 7));
    CHECK(ble.read({}).size() == 2);
    CHECK(unit->query_salts() == std::vector<std::uint8_t>{7});
    CHECK_THROWS_AS(unit->push(std::string(256, 'x')), std::logic_error);
    ble.disconnect();
    ble.disconnect();
    CHECK(unit->opens() == 1);
    CHECK(unit->closes() == 1);
    CHECK(unit->sessions() == 0);
}
