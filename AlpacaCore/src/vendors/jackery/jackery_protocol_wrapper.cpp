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

// JackeryLink (jackery_protocol_wrapper.h): the registry, the open with its retry loop, the coalesced status
// exchange and loss handling (decision 0028).
//
// Threads. The opener runs the whole open on its connect thread under io_mutex_, with no registry lock held; a
// second device asking for the same unit waits on open_cv_ in 50 ms slices that honour its cancel flag. After the
// open, the seam is reached only under io_mutex_ (status, declare_link_lost, the last detach), so one thread at a
// time uses the unit's one sd-bus connection (decision 0028 rule 3). Nothing here starts a thread.
//
// Lock order: the registry mutex (acquire() only, never across a wait or I/O) -> io_mutex_ -> leaves
// (open_state_mutex_, holds_mutex_, fault_mutex_: each guards its own fields, takes no other lock and runs no I/O).
//
// Read-only (decision 0028 rule 7): the only bytes written are encrypt_status_query() output.
// Secrets (decision 0028 rule 11): no text here carries the session key, the GUID or the full serial; a serial
// appears only as JackeryUnitInfo::serial_tail().

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/jackery/jackery_protocol_wrapper.h>

#include <algorithm>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "jackery_serial.h"

namespace alpacacore::vendor::jackery {

namespace {

using SteadyClock = std::chrono::steady_clock;

constexpr const char* kLog = "Jackery";
// The longest a connect wait goes without looking at the cancel flag (decision 0028 rule 4).
constexpr std::chrono::milliseconds kCancelSlice{50};
// The same text as AsyncConnectable::connect_cancel_message("Jackery").
constexpr const char* kCancelText = "Jackery connection cancelled by Disconnect";

[[noreturn]] void throw_not_connected(const std::string& text) {
    throw AlpacaException(text, AlpacaError::NotConnected);
}

void check_cancel(const std::atomic<bool>* cancel) {
    if (cancel != nullptr && cancel->load()) throw_not_connected(kCancelText);
}

bool cancelled(const std::atomic<bool>* cancel) { return cancel != nullptr && cancel->load(); }

// "5 s" for whole seconds, else "250 ms".
std::string duration_text(std::chrono::milliseconds d) {
    if (d.count() % 1000 == 0) return std::to_string(d.count() / 1000) + " s";
    return std::to_string(d.count()) + " ms";
}

std::string tail_of(const std::string& serial) {
    JackeryUnitInfo info;
    info.serial = serial;
    return info.serial_tail();
}

// The operator text for a seam failure that ends an open (every refusal is NotConnected).
std::string open_refusal(const BleError& e) {
    switch (e.failure()) {
        case BleFailure::Cancelled:
            return kCancelText;
        case BleFailure::Protocol:
            return std::string("Unexpected Jackery Bluetooth layout (EE01/EE02): ") + e.what();
        default:
            return e.what();
    }
}

enum class OpenState : std::uint8_t { Opening, Open, Failed };

// What one scan found for the configured serial.
struct Sighting {
    std::string address;
    std::string serial;  // as broadcast: the session key is derived from these characters
    AdvertInfo advert;
};

}  // namespace

class JackeryLink::Impl {
public:
    explicit Impl(JackeryLinkConfig config) : config_(std::move(config)) {}

    // ---- registry side: leaf locks only ----

    OpenState state() const {
        std::lock_guard<std::mutex> lock(open_state_mutex_);
        return state_;
    }

    /// One more holder, unless the radio already closed (a racing last detach) or the link was lost.
    bool attach() {
        std::lock_guard<std::mutex> lock(holds_mutex_);
        if (closed_ || lost_.load()) return false;
        ++holds_;
        return true;
    }

    /// A waiter's side of open-once: returns true once the link is Open, false when the opener's client cancelled
    /// (the caller then tries to open it itself); throws the cancel text when *cancel is set (not attached), and the
    /// opener's refusal when the open failed for any other reason.
    bool wait_open(const std::atomic<bool>* cancel) {
        std::unique_lock<std::mutex> lock(open_state_mutex_);
        for (;;) {
            check_cancel(cancel);
            if (state_ != OpenState::Opening) break;
            open_cv_.wait_for(lock, kCancelSlice);
        }
        if (state_ == OpenState::Open) return true;
        if (failed_cancelled_) return false;
        throw_not_connected(failure_);
    }

    // ---- the open (the opener's connect thread) ----

    void open(const std::atomic<bool>* cancel) {
        std::lock_guard<std::mutex> io(io_mutex_);
        try {
            open_locked(cancel);
        } catch (const BleError& e) {
            const std::string text = open_refusal(e);
            fail_open_locked(text, cancel);
            throw_not_connected(text);
        } catch (const std::exception& e) {
            fail_open_locked(e.what(), cancel);
            throw;
        }
        {
            std::lock_guard<std::mutex> lock(holds_mutex_);
            holds_ = 1;
        }
        {
            std::lock_guard<std::mutex> lock(open_state_mutex_);
            state_ = OpenState::Open;
        }
        open_cv_.notify_all();
    }

    // ---- after the open ----

    void detach() noexcept {
        {
            std::lock_guard<std::mutex> lock(holds_mutex_);
            if (holds_ == 0) return;
            if (--holds_ > 0) return;
            closed_ = true;
        }
        std::lock_guard<std::mutex> io(io_mutex_);
        close_radio_locked();
    }

    const JackeryUnitInfo& info() const noexcept { return info_; }

    /// Before a replacement opens: the radio of a lost or fully detached link is closed (a racing lose_locked() or
    /// last detach() may have published its state before it took io_mutex_ to close).
    void close_radio() noexcept {
        std::lock_guard<std::mutex> io(io_mutex_);
        close_radio_locked();
    }

    bool link_alive() const noexcept { return !lost_.load(); }

    std::string link_fault() const {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return fault_;
    }

    JackeryStatus status(util::TaskClock::clock::time_point now) {
        std::lock_guard<std::mutex> io(io_mutex_);
        if (lost_.load()) throw_not_connected(link_fault());
        if (radio_closed_) throw_not_connected("Jackery Bluetooth link is closed");
        try {
            for (const auto& wire : ble_->read(SteadyClock::time_point{})) route_locked(wire, nullptr);
            if (have_reply_ && now >= last_reply_at_ && now - last_reply_at_ < config_.timing.coalesce) {
                return checked_status_locked();
            }
            exchange_locked();
        } catch (const BleError& e) {
            if (e.failure() == BleFailure::Gone) {
                // The seam's Gone text is the bare evidence; the prefix is added here only.
                const std::string reason = std::string("Jackery Bluetooth link lost: ") + e.what();
                lose_locked(reason);
                throw_not_connected(reason);
            }
            fail_exchange_locked(std::string("Jackery status query failed: ") + e.what());
        }
        JackeryStatus status = checked_status_locked();
        have_reply_ = true;
        last_reply_at_ = now;
        set_fault({});
        return status;
    }

    void declare_link_lost(const std::string& reason) {
        std::lock_guard<std::mutex> io(io_mutex_);
        if (lost_.load()) return;
        lose_locked(reason);
    }

private:
    void open_locked(const std::atomic<bool>* cancel) {
        ble_ = config_.make_ble ? config_.make_ble() : nullptr;
        if (!ble_) throw_not_connected("Bluetooth is unavailable: no Bluetooth session could be created");
        const auto deadline = SteadyClock::now() + config_.timing.open_budget;
        int attempts = 0;
        std::string last_abort;
        for (;;) {
            const Sighting sighting = scan_locked(deadline, cancel);
            for (;;) {
                check_cancel(cancel);
                if (attempts >= config_.timing.max_connect_attempts || SteadyClock::now() >= deadline) {
                    throw_not_connected("Could not hold a Bluetooth connection to the Jackery " +
                                        tail_of(config_.serial) + " after " + std::to_string(attempts) +
                                        " attempts in " + duration_text(config_.timing.open_budget) +
                                        (last_abort.empty() ? std::string() : " (" + last_abort + ")"));
                }
                ++attempts;
                std::uint16_t mtu = 0;
                try {
                    mtu = ble_->connect(sighting.address, deadline, cancel);
                } catch (const BleError& e) {
                    if (e.failure() == BleFailure::ConnectAborted) {
                        last_abort = e.what();
                        ALPACA_LOG_DEBUG(
                            kLog, "Bluetooth connect attempt " + std::to_string(attempts) + " aborted: " + last_abort);
                        pause_locked(deadline, cancel);
                        continue;
                    }
                    if (e.failure() != BleFailure::DeviceRemoved) throw;
                    last_abort = e.what();
                    ALPACA_LOG_DEBUG(kLog, "BlueZ removed the Jackery's device object; scanning again");
                    break;
                }
                check_cancel(cancel);
                finish_locked(sighting, mtu, attempts);
                return;
            }
        }
    }

    // The scan for the configured serial, within scan_window (and the open's deadline). A unit whose wireless is
    // asleep still sends its serial but no 0xBDEE service data, so no key can be derived; the refusal then says it was
    // heard, and names the screen's wireless icon (rig 2026-12-10: the full advert came back once the icon blinked).
    Sighting scan_locked(SteadyClock::time_point deadline, const std::atomic<bool>* cancel) {
        check_cancel(cancel);
        ble_->start_scan(cancel);
        const auto scan_deadline = std::min(SteadyClock::now() + config_.timing.scan_window, deadline);
        bool heard_without_service_data = false;
        // next_advert() hands out an advert that already waits even past its deadline, so the time is checked here too,
        // after each skipped advert.
        for (bool time_spent = false;; time_spent = SteadyClock::now() >= scan_deadline) {
            auto advert = time_spent ? std::nullopt : ble_->next_advert(scan_deadline, cancel);
            if (!advert) {
                ble_->stop_scan();
                check_cancel(cancel);
                if (heard_without_service_data) {
                    throw_not_connected("The Jackery with serial " + tail_of(config_.serial) +
                                        " is in range but its Bluetooth sent only its serial, not the data a "
                                        "connection needs; make sure the Wi-Fi/Bluetooth icon shows on its screen, "
                                        "then Connect again");
                }
                throw_not_connected("No Jackery with serial " + tail_of(config_.serial) + " answered a " +
                                    duration_text(config_.timing.scan_window) +
                                    " Bluetooth scan; check it is on, the Wi-Fi/Bluetooth icon shows on its screen, "
                                    "it is in range and not connected to the phone app");
            }
            const auto serial = serial_from_advert(advert->company_id, advert->manufacturer);
            if (!serial || jackery_serial_upper(*serial) != config_.serial) continue;
            if (advert->service_data.empty()) {
                heard_without_service_data = true;
                ALPACA_LOG_DEBUG(kLog, "A Jackery advert carried no service data; waiting for the next one");
                continue;
            }
            const auto decoded = decode_service_data(*serial, advert->company_id, advert->service_data);
            if (!decoded) {
                ALPACA_LOG_DEBUG(kLog, "A Jackery advert failed its checksum; waiting for the next one");
                continue;
            }
            ble_->stop_scan();
            if (decoded->model_code != kSupportedModelCode) {
                throw_not_connected("Jackery model code " + std::to_string(decoded->model_code) +
                                    " is not supported; this driver serves the " + kModelName);
            }
            return Sighting{advert->address, *serial, *decoded};
        }
    }

    // retry_pause, in slices that look at the cancel flag, never past the open's deadline.
    void pause_locked(SteadyClock::time_point deadline, const std::atomic<bool>* cancel) {
        const auto until = std::min(SteadyClock::now() + config_.timing.retry_pause, deadline);
        for (auto now = SteadyClock::now(); now < until; now = SteadyClock::now()) {
            check_cancel(cancel);
            std::this_thread::sleep_for(std::min<SteadyClock::duration>(kCancelSlice, until - now));
        }
    }

    void finish_locked(const Sighting& sighting, std::uint16_t mtu, int attempts) {
        key_.emplace(SessionKey::derive(sighting.serial, sighting.advert.guid));
        info_.serial = config_.serial;
        info_.address = sighting.address;
        info_.model_code = sighting.advert.model_code;
        info_.model = kModelName;
        info_.mtu = mtu;
        // The MTU is informational: BlueZ may report 23 before the exchange completes while full pages still arrive.
        ALPACA_LOG_DEBUG(kLog, "Bluetooth MTU " + (mtu == 0 ? std::string("not reported") : std::to_string(mtu)));
        // No address: a log line never carries the unit's Bluetooth address (decision 0028 rule 11).
        ALPACA_LOG_INFO(kLog, std::string("Connected to the Jackery ") + kModelName + " " + info_.serial_tail() +
                                  " after " + std::to_string(attempts) + " Bluetooth connect attempt(s)");
    }

    void fail_open_locked(const std::string& text, const std::atomic<bool>* cancel) {
        close_radio_locked();
        ALPACA_LOG_DEBUG(kLog, "Jackery connect refused: " + text);
        {
            std::lock_guard<std::mutex> lock(open_state_mutex_);
            state_ = OpenState::Failed;
            failure_ = text;
            failed_cancelled_ = cancelled(cancel);
        }
        open_cv_.notify_all();
    }

    // One status query and its reply (io_mutex_ held). Pushes that arrive during it are kept on top of the reply.
    void exchange_locked() {
        reply_.clear();
        const auto salt = static_cast<std::uint8_t>(1 + seq_++ % 255);
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): set by finish_locked() before Open is published
        const auto query = encrypt_status_query(*key_, salt);
        ble_->write(query);
        const auto deadline = SteadyClock::now() + config_.timing.reply_timeout;
        std::vector<JackeryProperties> pushes;
        bool done = false;
        while (!done) {
            const auto frames = ble_->read(deadline);
            if (frames.empty()) {
                fail_exchange_locked("Jackery did not answer the status query within " +
                                     duration_text(config_.timing.reply_timeout));
            }
            for (const auto& wire : frames) {
                if (route_locked(wire, &pushes)) done = true;
            }
        }
    }

    // Decodes one notification: a push merges (and is remembered in *pushes during an exchange); a reply page goes
    // to the reply assembler during an exchange only. Returns true when it completed the reply.
    bool route_locked(const std::vector<std::uint8_t>& wire, std::vector<JackeryProperties>* pushes) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): set by finish_locked() before Open is published
        const auto frame = decode_notification(*key_, wire);
        if (!frame) {
            ALPACA_LOG_DEBUG(kLog, "Dropped a Jackery notification that failed its checks");
            return false;
        }
        if (frame->msg_type == kMsgTypePush) {
            if (push_.add(*frame) != PageAssembler::Result::Complete) return false;
            const auto parsed = parse_properties(push_.take());
            if (!parsed) {
                ALPACA_LOG_DEBUG(kLog, "Dropped a Jackery push that is not a JSON object");
                return false;
            }
            merge_push(properties_, *parsed);
            if (pushes != nullptr) pushes->push_back(*parsed);
            return false;
        }
        if (frame->msg_type != kMsgTypeReply || pushes == nullptr) {
            ALPACA_LOG_DEBUG(kLog, "Ignored a Jackery notification of message type " + std::to_string(frame->msg_type) +
                                       " (not a reply to a waiting query)");
            return false;
        }
        if (frame->code != 0) {
            fail_exchange_locked("Jackery answered the status query with result code " + std::to_string(frame->code));
        }
        const auto result = reply_.add(*frame);
        if (result == PageAssembler::Result::Rejected) {
            ALPACA_LOG_DEBUG(kLog, "Dropped a Jackery reply whose pages do not fit together");
        }
        if (result != PageAssembler::Result::Complete) return false;
        auto parsed = parse_properties(reply_.take());
        if (!parsed) fail_exchange_locked("Jackery status reply is not a JSON object");
        if (parsed->find("rb") == parsed->end()) fail_exchange_locked("Jackery status reply carried no battery charge");
        properties_ = std::move(*parsed);
        for (const auto& push : *pushes) merge_push(properties_, push);
        return true;
    }

    // The status of the reply with later pushes merged. A battery charge outside 0-100 (a sentinel or a garbled value,
    // from the reply or a push) is a failed exchange, so no driver ever serves it: the SafetyMonitor fails closed.
    JackeryStatus checked_status_locked() {
        JackeryStatus status = status_from(properties_);
        const std::int64_t percent = status.battery_percent.value_or(-1);
        if (percent < 0 || percent > 100) {
            fail_exchange_locked("Jackery reported a battery charge outside 0-100% (" + std::to_string(percent) + ")");
        }
        return status;
    }

    [[noreturn]] void fail_exchange_locked(const std::string& text) {
        reply_.clear();
        push_.clear();
        set_fault(text);
        ALPACA_LOG_DEBUG(kLog, text);
        throw AlpacaException(text, AlpacaError::DriverException);
    }

    void lose_locked(const std::string& reason) {
        lost_.store(true);
        set_fault(reason);
        reply_.clear();
        push_.clear();
        ALPACA_LOG_WARN(kLog, reason);
        close_radio_locked();
    }

    void close_radio_locked() noexcept {
        if (!ble_ || radio_closed_) return;
        radio_closed_ = true;
        ble_->disconnect();
    }

    void set_fault(std::string text) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_ = std::move(text);
    }

    const JackeryLinkConfig config_;

    // The per-link wire lock of decision 0016: the open, every exchange and the close.
    std::mutex io_mutex_;
    std::unique_ptr<JackeryBle> ble_;                     // io_mutex_ (the opener before the link is shared)
    bool radio_closed_ = false;                           // io_mutex_
    std::optional<SessionKey> key_;                       // io_mutex_
    JackeryProperties properties_;                        // io_mutex_: the reply's map with later pushes merged
    PageAssembler reply_;                                 // io_mutex_
    PageAssembler push_;                                  // io_mutex_
    std::uint32_t seq_ = 0;                               // io_mutex_: salt = 1 + seq % 255
    bool have_reply_ = false;                             // io_mutex_
    util::TaskClock::clock::time_point last_reply_at_{};  // io_mutex_: the caller's task clock
    JackeryUnitInfo info_;                                // written by the opener before Open is published, then fixed

    std::atomic<bool> lost_{false};

    mutable std::mutex open_state_mutex_;  // leaf
    std::condition_variable open_cv_;
    OpenState state_ = OpenState::Opening;
    std::string failure_;
    bool failed_cancelled_ = false;

    std::mutex holds_mutex_;  // leaf
    int holds_ = 0;
    bool closed_ = false;

    mutable std::mutex fault_mutex_;  // leaf
    std::string fault_;
};

namespace {

// One entry per serial. The map holds weak pointers: the drivers' holders own the links.
std::mutex& registry_mutex() {
    static std::mutex m;
    return m;
}

std::map<std::string, std::weak_ptr<JackeryLink>>& registry() {
    static std::map<std::string, std::weak_ptr<JackeryLink>> links;
    return links;
}

// Test seam, see set_jackery_waiter_hook_for_testing(); under registry_mutex().
std::function<void()>& waiter_hook() {
    static std::function<void()> hook;
    return hook;
}

void run_waiter_hook() {
    std::function<void()> hook;
    {
        std::lock_guard<std::mutex> lock(registry_mutex());
        hook = waiter_hook();
    }
    if (hook) hook();
}

}  // namespace

std::shared_ptr<JackeryLink> JackeryLink::acquire(const JackeryLinkConfig& config, const std::atomic<bool>* cancel) {
    if (!jackery_serial_valid(config.serial)) throw AlpacaException(kSerialRefusal, AlpacaError::InvalidValue);
    JackeryLinkConfig keyed = config;
    keyed.serial = jackery_serial_upper(config.serial);
    for (;;) {
        check_cancel(cancel);
        std::shared_ptr<JackeryLink> link;
        std::shared_ptr<JackeryLink> replaced;
        bool opener = false;
        {
            std::lock_guard<std::mutex> lock(registry_mutex());
            std::erase_if(registry(), [](const auto& entry) { return entry.second.expired(); });
            auto& slot = registry()[keyed.serial];
            link = slot.lock();
            if (link) {
                const OpenState state = link->impl_->state();
                if (state == OpenState::Open && link->impl_->attach()) return link;
                if (state != OpenState::Opening) replaced.swap(link);  // failed, lost or closed: open afresh
            }
            if (!link) {
                link = std::make_shared<JackeryLink>(OpenTag{}, keyed);
                slot = link;
                opener = true;
            }
        }
        if (opener) {
            if (replaced) replaced->impl_->close_radio();  // one session per unit: the old radio is down first
            link->impl_->open(cancel);
            return link;
        }
        // A waiter: never holds the registry lock, so another unit's Connect, or this unit's Disconnect, is never
        // stuck behind this open.
        run_waiter_hook();
        if (link->impl_->wait_open(cancel) && link->impl_->attach()) return link;
        // The opener's client cancelled, or the link closed before this caller attached: try again.
    }
}

JackeryLink::JackeryLink(OpenTag, JackeryLinkConfig config) : impl_(std::make_unique<Impl>(std::move(config))) {}

// No I/O: the radio closes at the last detach() or a loss, on a connect-capable thread.
JackeryLink::~JackeryLink() = default;

void JackeryLink::detach() noexcept { impl_->detach(); }

const JackeryUnitInfo& JackeryLink::info() const noexcept { return impl_->info(); }

bool JackeryLink::link_alive() const noexcept { return impl_->link_alive(); }

std::string JackeryLink::link_fault() const { return impl_->link_fault(); }

JackeryStatus JackeryLink::status(util::TaskClock::clock::time_point now) { return impl_->status(now); }

void JackeryLink::declare_link_lost(const std::string& reason) { impl_->declare_link_lost(reason); }

void reset_jackery_link_registry_for_testing() {
    std::lock_guard<std::mutex> lock(registry_mutex());
    registry().clear();
}

void set_jackery_waiter_hook_for_testing(std::function<void()> hook) {
    std::lock_guard<std::mutex> lock(registry_mutex());
    waiter_hook() = std::move(hook);
}

}  // namespace alpacacore::vendor::jackery
