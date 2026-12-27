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

// BluezJackeryBle: the BlueZ implementation of the JackeryBle seam (decision 0028), the only file in AlpacaCore that
// includes <systemd/sd-bus.h>. Published as the target's ALPACACORE_SDK_WRAPPER_SOURCES, so it also compiles into
// alpacacore_jackery_c_api_tests over the fake libsystemd (tests/fake_jackery_bluez_bus.cpp).
//
// Shape (decision 0028 rules 3, 4 and 9):
// - One private sd_bus_open_system connection per session, opened by start_scan() and closed by disconnect(). The
//   adapter starts no thread and runs no event loop of its own: bus messages are processed only inside its own calls
//   (pump()), on the calling thread.
// - Every method call is sent with sd_bus_call_async and an explicit timeout between 1 us and 20 s, then waited for in
//   wait_slice slices of sd_bus_wait (never an unbounded wait). Every wait of the open (start_scan, next_advert and its
//   GetAll, connect) checks the cancel flag between slices. The cleanup calls (StopDiscovery, StopNotify,
//   Device1.Disconnect) ignore it, so a cancel never skips them; their own short timeouts bound them. Dropping the
//   call's slot cancels the call, so a reply never reaches a finished wait.
// - Signal matches are installed with sd_bus_add_match_async and never waited for: the synchronous sd_bus_add_match
//   would wait for the bus daemon with libsystemd's default 25 s timeout, which rule 4 forbids.
// - Signal handlers only record: an advert candidate, a notification, a ServicesResolved edge or loss evidence. The
//   evidence is acted on by the next connect step, read() or write() (rule 9).
// - The adapter never writes Adapter1.Powered, never calls RemoveDevice, Pair or any Register* method (rules 6, 8).
//   The only bytes it writes are what JackeryLink passes to write() (rule 7).
// - Close uses sd_bus_close_unref, not the flush variant: sd_bus_flush waits with no timeout, and every call this
//   adapter sends has been answered or cancelled before the close.

#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/jackery/jackery_ble.h>
#include <alpacacore/vendor/jackery/jackery_protocol.h>
#include <systemd/sd-bus.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <deque>
#include <functional>
#include <string_view>
#include <system_error>
#include <utility>

namespace alpacacore::vendor::jackery {

namespace {

using Clock = std::chrono::steady_clock;

constexpr const char* kBluez = "org.bluez";
constexpr const char* kObjectManager = "org.freedesktop.DBus.ObjectManager";
constexpr const char* kPropertiesIface = "org.freedesktop.DBus.Properties";
constexpr const char* kAdapterIface = "org.bluez.Adapter1";
constexpr const char* kDeviceIface = "org.bluez.Device1";
constexpr const char* kCharIface = "org.bluez.GattCharacteristic1";
constexpr std::size_t kMaxQueuedNotifications = 256;            // decision 0028 rule 5
constexpr std::chrono::microseconds kMaxCallTimeout{20000000};  // decision 0028 rule 4

constexpr const char* kNoBusText =
    "Bluetooth is unavailable: the system D-Bus could not be opened (is the bluez package installed?)";
constexpr const char* kNoBluezText =
    "Bluetooth is unavailable: the bluez service is not running (is the bluez package installed?)";
constexpr const char* kNoAdapterText = "No Bluetooth adapter found";
constexpr const char* kLayoutText = "Unexpected Jackery Bluetooth layout (EE01/EE02)";
constexpr const char* kCancelledText = "Jackery Bluetooth connect cancelled";
constexpr const char* kClosedText = "Jackery Bluetooth session is not connected";

/// The usec of a D-Bus call or wait: never 0 (libsystemd's "use the default") and never above 20 s.
std::uint64_t usec_of(Clock::duration d) {
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(d);
    return static_cast<std::uint64_t>(std::clamp(us, std::chrono::microseconds{1}, kMaxCallTimeout).count());
}

std::string text_of(const char* s) { return s ? std::string(s) : std::string(); }

std::string errno_text(int r) { return std::generic_category().message(-r); }

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

bool cancelled(const std::atomic<bool>* cancel) { return cancel && cancel->load(); }

// ---- reading messages ----------------------------------------------------------------------------------------------

/// One D-Bus value as read, with variants unwrapped. Basic types this adapter does not use are skipped and keep only
/// their signature.
struct Value {
    std::string sig;                  // "s", "o", "b", "q", "ay", "as", "a{sv}", "{sv}", ...
    std::int64_t number = 0;          // b, q
    std::string text;                 // s, o
    std::vector<std::uint8_t> bytes;  // ay
    std::vector<Value> items;         // arrays other than ay: the elements; dict entries: key, value
};

int read_value(sd_bus_message* m, Value& out);

int read_container(sd_bus_message* m, char type, const char* contents, Value& out) {
    int r = sd_bus_message_enter_container(m, type, contents);
    if (type == SD_BUS_TYPE_VARIANT) {
        r = r < 0 ? r : read_value(m, out);  // the variant's one value stands for it
    } else {
        out.sig = type == SD_BUS_TYPE_ARRAY ? "a" + text_of(contents) : "{" + text_of(contents) + "}";
        for (Value item; r > 0 && (r = read_value(m, item)) > 0; item = Value{}) out.items.push_back(std::move(item));
    }
    return r < 0 ? r : sd_bus_message_exit_container(m);
}

/// Reads the next complete value of the current container: 1 when read, 0 at its end, negative on a read error.
int read_value(sd_bus_message* m, Value& out) {
    char type = 0;
    const char* contents = nullptr;
    const int r = sd_bus_message_peek_type(m, &type, &contents);
    if (r <= 0) return r;
    if (type == SD_BUS_TYPE_ARRAY && text_of(contents) == "y") {
        const void* data = nullptr;
        std::size_t size = 0;
        out.sig = "ay";
        const int got = sd_bus_message_read_array(m, SD_BUS_TYPE_BYTE, &data, &size);
        const auto* bytes = static_cast<const std::uint8_t*>(data);
        if (got > 0 && size > 0) out.bytes.assign(bytes, bytes + size);  // an empty ay leaves the pointer unset
        return got;
    }
    if (type == SD_BUS_TYPE_ARRAY || type == SD_BUS_TYPE_VARIANT || type == SD_BUS_TYPE_DICT_ENTRY) {
        return read_container(m, type, contents, out);
    }
    out.sig = std::string(1, type);
    if (type == SD_BUS_TYPE_STRING || type == SD_BUS_TYPE_OBJECT_PATH) {
        const char* s = nullptr;
        // sd-bus writes a `const char*` through the void* out-param for a string or object path,
        // so a const char** here is required, not a mistake.
        // NOLINTNEXTLINE(bugprone-multi-level-implicit-pointer-conversion): the out-param needs a const char**
        const int got = sd_bus_message_read_basic(m, type, &s);
        out.text = text_of(s);
        return got;
    }
    if (type == SD_BUS_TYPE_BOOLEAN) {
        int b = 0;
        const int got = sd_bus_message_read_basic(m, type, &b);
        out.number = b;
        return got;
    }
    if (type == SD_BUS_TYPE_UINT16) {
        std::uint16_t q = 0;
        const int got = sd_bus_message_read_basic(m, type, &q);
        out.number = q;
        return got;
    }
    return sd_bus_message_skip(m, nullptr);  // RSSI, TxPower, Class, structs, ...: not used here
}

/// Every value of a message body, in order, as `out.items`. False on a read error.
bool read_body(sd_bus_message* m, Value& out) {
    int r = 0;
    for (Value item; (r = read_value(m, item)) > 0; item = Value{}) out.items.push_back(std::move(item));
    return r == 0;
}

/// The items of `v`, or none for a missing value.
const std::vector<Value>& items_of(const Value* v) {
    static const std::vector<Value> kNone;
    return v ? v->items : kNone;
}

/// The value of `key` in an a{sv} (or a{ov}, a{sa{sv}}, ...) dictionary, or nullptr.
const Value* dict_get(const Value* dict, std::string_view key) {
    for (const Value& entry : items_of(dict)) {
        if (entry.items.size() == 2 && entry.items[0].text == key) return &entry.items[1];
    }
    return nullptr;
}

bool is_bool(const Value* v, bool expected) { return v && v->sig == "b" && (v->number != 0) == expected; }

bool has_string(const Value* list, std::string_view wanted) {
    return list &&
           std::any_of(list->items.begin(), list->items.end(), [&](const Value& v) { return v.text == wanted; });
}

/// The advert in a Device1 property dictionary: Address, the first ManufacturerData entry holding bytes and the
/// 0xBDEE ServiceData bytes. nullopt when the address or the manufacturer data is missing or holds another type. No
/// 0xBDEE entry leaves service_data empty: a unit with its wireless asleep sends only its serial (rig 2026-12-10), and
/// JackeryLink names that in its refusal.
std::optional<BleAdvert> advert_from(const Value* props) {
    const Value* address = dict_get(props, "Address");
    const Value* manufacturer = dict_get(props, "ManufacturerData");
    const Value* service = dict_get(props, "ServiceData");
    const Value* company = nullptr;
    const Value* maker_bytes = nullptr;
    const Value* service_bytes = nullptr;
    for (const Value& entry : items_of(manufacturer)) {
        if (!maker_bytes && entry.items.size() == 2 && entry.items[1].sig == "ay") {
            company = &entry.items[0];
            maker_bytes = &entry.items[1];
        }
    }
    for (const Value& entry : items_of(service)) {
        const bool usable = entry.items.size() == 2 && lower(entry.items[0].text) == kServiceDataUuid;
        if (usable && entry.items[1].sig == "ay") service_bytes = &entry.items[1];
    }
    if (!address || address->sig != "s" || !maker_bytes) return std::nullopt;
    return BleAdvert{address->text, static_cast<std::uint16_t>(company->number), maker_bytes->bytes,
                     service_bytes ? service_bytes->bytes : std::vector<std::uint8_t>{}};
}

/// The operator text for an adapter whose power state refuses a connect, or nullopt when it is on.
std::optional<std::string> power_refusal(const Value* props, const std::string& name) {
    const Value* state = dict_get(props, "PowerState");
    const std::string power =
        state && state->sig == "s" ? state->text : (is_bool(dict_get(props, "Powered"), true) ? "on" : "off");
    if (power == "on") return std::nullopt;
    if (power == "off-blocked") {
        return "Bluetooth adapter " + name + " is blocked (rfkill). Run once: sudo rfkill unblock bluetooth, then " +
               "Connect again";
    }
    if (power == "off-enabling") return "Bluetooth adapter " + name + " is still turning on; Connect again shortly";
    return "Bluetooth adapter " + name + " is powered off; turn it on (sudo bluetoothctl power on), then Connect again";
}

// ---- writing messages ----------------------------------------------------------------------------------------------

using Build = std::function<int(sd_bus_message*)>;

int append_entry(sd_bus_message* m, const char* key, char type, const void* value) {
    const char sig[2] = {type, '\0'};
    int r = sd_bus_message_open_container(m, SD_BUS_TYPE_DICT_ENTRY, "sv");
    r = r < 0 ? r : sd_bus_message_append_basic(m, SD_BUS_TYPE_STRING, key);
    r = r < 0 ? r : sd_bus_message_open_container(m, SD_BUS_TYPE_VARIANT, sig);
    r = r < 0 ? r : sd_bus_message_append_basic(m, type, value);
    r = r < 0 ? r : sd_bus_message_close_container(m);
    return r < 0 ? r : sd_bus_message_close_container(m);
}

/// An a{sv} of one string entry and, when `flag_key` is set, one boolean entry that is true.
int append_options(sd_bus_message* m, const char* key, const char* text, const char* flag_key = nullptr) {
    const int yes = 1;
    int r = sd_bus_message_open_container(m, SD_BUS_TYPE_ARRAY, "{sv}");
    r = r < 0 ? r : append_entry(m, key, SD_BUS_TYPE_STRING, text);
    r = r < 0 || !flag_key ? r : append_entry(m, flag_key, SD_BUS_TYPE_BOOLEAN, &yes);
    return r < 0 ? r : sd_bus_message_close_container(m);
}

/// SetDiscoveryFilter's argument: LE only, and every advert reported (DuplicateData), so a refreshed advert signals.
int append_discovery_filter(sd_bus_message* m) { return append_options(m, "Transport", "le", "DuplicateData"); }

Build strings(std::vector<std::string> values) {
    return [values = std::move(values)](sd_bus_message* m) {
        int r = 0;
        for (const auto& v : values) r = r < 0 ? r : sd_bus_message_append_basic(m, SD_BUS_TYPE_STRING, v.c_str());
        return r;
    };
}

// ---- RAII over libsystemd references -------------------------------------------------------------------------------

struct MessageRef {
    sd_bus_message* m = nullptr;
    MessageRef() = default;
    MessageRef(const MessageRef&) = delete;
    MessageRef& operator=(const MessageRef&) = delete;
    ~MessageRef() { sd_bus_message_unref(m); }
};

class SlotRef {
public:
    SlotRef() = default;
    SlotRef(SlotRef&& other) noexcept : s_(std::exchange(other.s_, nullptr)) {}
    SlotRef& operator=(SlotRef&& other) noexcept {
        std::swap(s_, other.s_);  // the old slot is released by `other`'s destructor
        return *this;
    }
    SlotRef(const SlotRef&) = delete;
    SlotRef& operator=(const SlotRef&) = delete;
    ~SlotRef() { sd_bus_slot_unref(s_); }
    sd_bus_slot** out() { return &s_; }

private:
    sd_bus_slot* s_ = nullptr;
};

struct BusRef {
    sd_bus* bus = nullptr;
    BusRef() = default;
    BusRef(const BusRef&) = delete;
    BusRef& operator=(const BusRef&) = delete;
    ~BusRef() { sd_bus_close_unref(bus); }
};

// ---- call results --------------------------------------------------------------------------------------------------

struct Reply {
    int r = 0;
    std::string name;     // the D-Bus error name; empty without one
    std::string message;  // its message
    Value body;           // the reply's values, as body.items
};

Reply failed(int r) {
    Reply reply;
    reply.r = r;
    return reply;
}

std::string describe(const Reply& reply) {
    return reply.name.empty() ? errno_text(reply.r) : reply.name + ": " + reply.message;
}

bool timed_out(const Reply& reply) {
    return reply.r == -ETIMEDOUT || reply.name == "org.freedesktop.DBus.Error.Timeout" ||
           reply.name == "org.freedesktop.DBus.Error.NoReply";
}

/// BlueZ's answers that mean the device, its characteristic or BlueZ itself is gone.
bool gone(const Reply& reply) {
    return reply.name == "org.bluez.Error.NotConnected" ||
           (reply.name == "org.bluez.Error.Failed" && reply.message == "Not connected") ||
           reply.name == "org.freedesktop.DBus.Error.UnknownObject" ||
           reply.name == "org.freedesktop.DBus.Error.ServiceUnknown";
}

/// The failure of a call made while connecting; `otherwise` for an error this table does not name.
BleFailure connect_failure(const Reply& reply, BleFailure otherwise) {
    if (reply.name == "org.freedesktop.DBus.Error.UnknownObject" || reply.name == "org.bluez.Error.DoesNotExist") {
        return BleFailure::DeviceRemoved;
    }
    if (reply.name == "org.freedesktop.DBus.Error.ServiceUnknown") return BleFailure::AdapterUnavailable;
    const bool retryable = timed_out(reply) || gone(reply) || reply.name == "org.bluez.Error.Failed" ||
                           reply.name == "org.bluez.Error.InProgress" || reply.name == "org.bluez.Error.NotReady";
    return retryable ? BleFailure::ConnectAborted : otherwise;
}

/// A call made outside a connect: ServiceUnknown means BlueZ is not running, a timeout is Timeout, a cancel (a call
/// waited for with the connect's cancel flag) is Cancelled, the rest Bus.
[[noreturn]] void throw_call_failure(const Reply& reply, const std::string& what) {
    if (reply.r == -ECANCELED) throw BleError(BleFailure::Cancelled, kCancelledText);
    if (reply.name == "org.freedesktop.DBus.Error.ServiceUnknown") {
        throw BleError(BleFailure::AdapterUnavailable, kNoBluezText);
    }
    throw BleError(timed_out(reply) ? BleFailure::Timeout : BleFailure::Bus, what + " failed: " + describe(reply));
}

// ---- the adapter ---------------------------------------------------------------------------------------------------

class BluezJackeryBle final : public JackeryBle {
public:
    explicit BluezJackeryBle(BluezTiming timing) : timing_(timing) {}
    ~BluezJackeryBle() override { disconnect(); }

    BluezJackeryBle(const BluezJackeryBle&) = delete;
    BluezJackeryBle& operator=(const BluezJackeryBle&) = delete;

    void start_scan(const std::atomic<bool>* cancel) override {
        disconnect();  // a rescan starts from a fresh connection
        auto session = std::make_unique<Session>();
        if (sd_bus_open_system(&session->bus.bus) < 0) throw BleError(BleFailure::AdapterUnavailable, kNoBusText);
        s_ = std::move(session);
        const Reply objects = request("/", kObjectManager, "GetManagedObjects", timing_.local_call, cancel);
        if (objects.r < 0) throw_call_failure(objects, "Bluetooth adapter lookup");
        const Value* adapter = find_adapter(objects);
        if (!adapter) throw BleError(BleFailure::AdapterUnavailable, kNoAdapterText);
        s_->adapter_path = adapter->items[0].text;
        s_->adapter_name = s_->adapter_path.substr(s_->adapter_path.rfind('/') + 1);
        const auto refusal = power_refusal(dict_get(&adapter->items[1], kAdapterIface), s_->adapter_name);
        if (refusal) throw BleError(BleFailure::AdapterUnavailable, *refusal);
        offer_connected(objects);
        s_->props_match = add_match(properties_rule("path_namespace", s_->adapter_path), &on_properties);
        s_->objects_match = add_match(
            "type='signal',sender='org.bluez',interface='org.freedesktop.DBus.ObjectManager',"
            "path='/'",
            &on_objects);
        s_->owner_match = add_match(
            "type='signal',sender='org.freedesktop.DBus',interface='org.freedesktop.DBus',"
            "member='NameOwnerChanged',arg0='org.bluez'",
            &on_owner);
        const Reply filter = request(s_->adapter_path, kAdapterIface, "SetDiscoveryFilter", timing_.local_call, cancel,
                                     &append_discovery_filter);
        if (filter.r < 0) throw_call_failure(filter, "Bluetooth discovery filter");
        const Reply started = request(s_->adapter_path, kAdapterIface, "StartDiscovery", timing_.local_call, cancel);
        if (started.r < 0 && started.name != "org.bluez.Error.InProgress") {
            throw_call_failure(started, "Bluetooth discovery");
        }
        s_->discovering = true;
        s_->scanning = true;
    }

    std::optional<BleAdvert> next_advert(Clock::time_point deadline, const std::atomic<bool>* cancel) override {
        require_bus();
        for (;;) {
            const auto ready = [this] { return !s_->candidates.empty() || s_->evidence == Evidence::Unavailable; };
            const Waited waited = wait_until(ready, deadline, cancel);
            if (s_->evidence == Evidence::Unavailable)
                throw BleError(BleFailure::AdapterUnavailable, s_->evidence_text);
            if (waited != Waited::Ready || cancelled(cancel)) return std::nullopt;  // a cancel beats a queued advert
            Candidate candidate = std::move(s_->candidates.front());
            s_->candidates.pop_front();
            auto advert = candidate.advert ? std::move(candidate.advert) : refresh(candidate.path, cancel);
            if (advert) return advert;
            if (Clock::now() >= deadline) return std::nullopt;  // candidates may arrive faster than they are asked
        }
    }

    void stop_scan() noexcept override {
        if (!s_ || !s_->discovering) return;
        (void)request(s_->adapter_path, kAdapterIface, "StopDiscovery", timing_.local_call, nullptr);
        s_->discovering = false;
        s_->scanning = false;
        s_->candidates.clear();
    }

    std::uint16_t connect(const std::string& address, Clock::time_point deadline,
                          const std::atomic<bool>* cancel) override {
        require_bus();
        s_->scanning = false;
        s_->candidates.clear();
        s_->device_path = s_->adapter_path + "/dev_" + address;
        std::replace(s_->device_path.begin(), s_->device_path.end(), ':', '_');
        s_->write_path.clear();
        s_->notify_path.clear();
        s_->services_resolved = false;
        pump();
        if (s_->evidence == Evidence::LinkDown) s_->evidence = Evidence::None;  // left over from an earlier attempt
        if (s_->evidence != Evidence::None) throw BleError(failure_for(s_->evidence), s_->evidence_text);
        watch_device();
        if (cancelled(cancel)) throw BleError(BleFailure::Cancelled, kCancelledText);

        s_->connect_sent = true;
        const auto attempt = std::min<Clock::duration>(timing_.connect_attempt, deadline - Clock::now());
        const Reply linked = request(s_->device_path, kDeviceIface, "Connect", attempt, cancel);
        if (linked.r < 0 && linked.name != "org.bluez.Error.AlreadyConnected") {
            abort_connect(linked, BleFailure::Bus, "Bluetooth connect");
        }
        if (s_->evidence == Evidence::LinkDown) s_->evidence = Evidence::None;  // signalled before this success

        const Reply resolved = request(s_->device_path, kPropertiesIface, "Get", timing_.local_call, cancel,
                                       strings({std::string(kDeviceIface), "ServicesResolved"}));
        if (resolved.r < 0) abort_connect(resolved, BleFailure::Bus, "Bluetooth service discovery");
        s_->services_resolved =
            s_->services_resolved || (!resolved.body.items.empty() && is_bool(&resolved.body.items[0], true));
        const auto resolve_until = std::min(deadline, Clock::now() + timing_.services_resolved);
        const Waited waited = wait_until([this] { return s_->services_resolved || s_->evidence != Evidence::None; },
                                         resolve_until, cancel);
        if (s_->evidence != Evidence::None) abort_connect(failure_for(s_->evidence), s_->evidence_text);
        if (waited == Waited::TimedOut) abort_connect(BleFailure::ConnectAborted, "Bluetooth services did not resolve");
        if (waited == Waited::Cancelled) abort_connect(BleFailure::Cancelled, kCancelledText);

        const Reply objects = request("/", kObjectManager, "GetManagedObjects", timing_.local_call, cancel);
        if (objects.r < 0) abort_connect(objects, BleFailure::Bus, "Bluetooth characteristic lookup");
        const std::uint16_t mtu = find_characteristics(objects);
        if (s_->write_path.empty() || s_->notify_path.empty()) abort_connect(BleFailure::Protocol, kLayoutText);

        const auto notify_for = std::min<Clock::duration>(timing_.start_notify, deadline - Clock::now());
        const Reply notifying = request(s_->notify_path, kCharIface, "StartNotify", notify_for, cancel);
        if (notifying.r < 0) abort_connect(notifying, BleFailure::Protocol, "Bluetooth StartNotify");
        s_->notifying = true;
        s_->session = true;
        return mtu;
    }

    void write(std::span<const std::uint8_t> bytes) override {
        require_session();
        pump();
        throw_if_lost();
        const Reply reply =
            request(s_->write_path, kCharIface, "WriteValue", timing_.write, nullptr, [bytes](sd_bus_message* m) {
                const int r = sd_bus_message_append_array(m, SD_BUS_TYPE_BYTE, bytes.data(), bytes.size());
                return r < 0 ? r : append_options(m, "type", "command");
            });
        if (reply.r >= 0) return;
        if (gone(reply)) note(Evidence::LinkDown, "BlueZ refused a write: " + describe(reply));
        throw_if_lost();
        throw BleError(timed_out(reply) ? BleFailure::Timeout : BleFailure::Bus,
                       "Bluetooth write failed: " + describe(reply));
    }

    std::vector<std::vector<std::uint8_t>> read(Clock::time_point deadline) override {
        require_session();
        wait_until([this] { return !s_->notifications.empty() || s_->evidence != Evidence::None; }, deadline, nullptr);
        throw_if_lost();
        if (s_->overflow > 0) {
            ALPACA_LOG_DEBUG("Jackery", "Dropped " + std::to_string(s_->overflow) +
                                            " older Bluetooth notifications (more than 256 between reads)");
            s_->overflow = 0;
        }
        std::vector<std::vector<std::uint8_t>> out(std::make_move_iterator(s_->notifications.begin()),
                                                   std::make_move_iterator(s_->notifications.end()));
        s_->notifications.clear();
        return out;
    }

    void disconnect() noexcept override {
        if (!s_) return;
        if (s_->notifying) (void)request(s_->notify_path, kCharIface, "StopNotify", timing_.close_call, nullptr);
        if (s_->connect_sent) {
            (void)request(s_->device_path, kDeviceIface, "Disconnect", timing_.close_call, nullptr);
        }
        stop_scan();
        s_.reset();  // the match slots, then the connection (Session member order)
    }

private:
    enum class Evidence : std::uint8_t { None, LinkDown, DeviceRemoved, Unavailable };  // weakest first
    enum class Waited : std::uint8_t { Ready, Cancelled, TimedOut };

    struct Candidate {
        std::string path;
        std::optional<BleAdvert> advert;  // nullopt: a Device1 change, to be read with GetAll
    };

    /// One connection's state. Declaration order is teardown order reversed: the slots go before the bus.
    struct Session {
        BusRef bus;
        SlotRef props_match;    // PropertiesChanged: the adapter subtree while scanning, then the device subtree
        SlotRef adapter_match;  // PropertiesChanged on the adapter itself, once connecting
        SlotRef objects_match;  // InterfacesAdded / InterfacesRemoved
        SlotRef owner_match;    // org.bluez losing its owner
        std::string adapter_path, adapter_name, device_path, watched_path, write_path, notify_path;
        bool scanning = false;      // adverts are collected
        bool discovering = false;   // StopDiscovery is owed
        bool connect_sent = false;  // Device1.Disconnect is owed
        bool notifying = false;     // StopNotify is owed
        bool session = false;       // the GATT session is up: read() and write() may run
        bool services_resolved = false;
        Evidence evidence = Evidence::None;
        std::string evidence_text;
        std::deque<Candidate> candidates;
        std::deque<std::vector<std::uint8_t>> notifications;
        std::size_t overflow = 0;
    };

    struct Pending {
        bool done = false;
        Reply reply;
    };

    static BleFailure failure_for(Evidence evidence) {
        if (evidence == Evidence::Unavailable) return BleFailure::AdapterUnavailable;
        return evidence == Evidence::DeviceRemoved ? BleFailure::DeviceRemoved : BleFailure::ConnectAborted;
    }

    static std::string properties_rule(const char* key, const std::string& path) {
        return "type='signal',sender='org.bluez',interface='org.freedesktop.DBus.Properties',member='PropertiesChanged'"
               "," +
               std::string(key) + "='" + path + "'";
    }

    void require_bus() const {
        if (!s_) throw BleError(BleFailure::Gone, kClosedText);
    }

    void require_session() const {
        if (!s_ || !s_->session) throw BleError(BleFailure::Gone, kClosedText);
    }

    void throw_if_lost() const {
        if (s_->evidence != Evidence::None) {
            throw BleError(BleFailure::Gone, s_->evidence_text);  // JackeryLink adds "Jackery Bluetooth link lost: "
        }
    }

    /// Keeps the strongest evidence seen and its text.
    void note(Evidence evidence, const std::string& text) {
        if (evidence > s_->evidence) {
            s_->evidence = evidence;
            s_->evidence_text = text;
        }
    }

    /// Processes every queued bus message (signal handlers and call replies run here).
    void pump() {
        int r = 0;
        while ((r = sd_bus_process(s_->bus.bus, nullptr)) > 0) {
        }
        if (r < 0) note(Evidence::Unavailable, "the system D-Bus connection failed: " + errno_text(r));
    }

    template <class Ready>
    Waited wait_until(const Ready& ready, Clock::time_point until, const std::atomic<bool>* cancel) {
        for (;;) {
            pump();
            if (ready()) return Waited::Ready;
            if (cancelled(cancel)) return Waited::Cancelled;
            const auto now = Clock::now();
            if (now >= until) return Waited::TimedOut;
            const int r = sd_bus_wait(s_->bus.bus, usec_of(std::min<Clock::duration>(timing_.wait_slice, until - now)));
            const bool broken = r < 0 && r != -EINTR;  // a signal interrupting the poll is not a bus failure
            if (broken) note(Evidence::Unavailable, "the system D-Bus connection failed: " + errno_text(r));
        }
    }

    static int on_reply(sd_bus_message* m, void* userdata, sd_bus_error* /*ret_error*/) noexcept {
        auto* pending = static_cast<Pending*>(userdata);
        const sd_bus_error* error = sd_bus_message_get_error(m);
        if (error) {
            pending->reply = failed(-EIO);
            pending->reply.name = text_of(error->name);
            pending->reply.message = text_of(error->message);
        } else if (!read_body(m, pending->reply.body)) {
            pending->reply.r = -EBADMSG;
        }
        pending->done = true;
        return 0;
    }

    /// One method call to org.bluez, answered, timed out, cancelled or failed. Dropping the slot on return cancels a
    /// call still in flight, so its reply never runs on_reply after this frame is gone.
    Reply request(const std::string& path, const char* iface, const char* member, Clock::duration timeout,
                  const std::atomic<bool>* cancel, const Build& build = nullptr) {
        Pending pending;
        SlotRef slot;
        MessageRef message;
        const auto until = Clock::now() + timeout;
        int r = sd_bus_message_new_method_call(s_->bus.bus, &message.m, kBluez, path.c_str(), iface, member);
        if (r >= 0 && build) r = build(message.m);
        if (r >= 0) r = sd_bus_call_async(s_->bus.bus, slot.out(), message.m, &on_reply, &pending, usec_of(timeout));
        if (r < 0) return failed(r);
        const auto ready = [&] { return pending.done || s_->evidence == Evidence::Unavailable; };
        const Waited waited = wait_until(ready, until, cancel);
        if (waited != Waited::Ready) return failed(waited == Waited::Cancelled ? -ECANCELED : -ETIMEDOUT);
        return pending.done ? std::move(pending.reply) : failed(-ENOTCONN);
    }

    SlotRef add_match(const std::string& rule, sd_bus_message_handler_t handler) {
        SlotRef slot;
        const int r = sd_bus_add_match_async(s_->bus.bus, slot.out(), rule.c_str(), handler, nullptr, this);
        if (r < 0) throw BleError(BleFailure::Bus, "Bluetooth signal subscription failed: " + errno_text(r));
        return slot;
    }

    /// The session's PropertiesChanged matches: the device subtree replaces the adapter subtree (installed first, so
    /// no signal falls between the two), plus the adapter itself.
    void watch_device() {
        if (s_->watched_path == s_->device_path) return;
        s_->props_match = add_match(properties_rule("path_namespace", s_->device_path), &on_properties);
        s_->adapter_match = add_match(properties_rule("path", s_->adapter_path), &on_properties);
        s_->watched_path = s_->device_path;
    }

    /// Ends a failed connect attempt: the pending Connect is already cancelled (its slot is gone), Device1.Disconnect
    /// aborts the LE create-connection or drops the half-made link.
    [[noreturn]] void abort_connect(BleFailure failure, const std::string& text) {
        (void)request(s_->device_path, kDeviceIface, "Disconnect", timing_.close_call, nullptr);
        s_->connect_sent = false;
        throw BleError(failure, text);
    }

    [[noreturn]] void abort_connect(const Reply& reply, BleFailure otherwise, const std::string& what) {
        if (s_->evidence == Evidence::Unavailable) abort_connect(BleFailure::AdapterUnavailable, s_->evidence_text);
        const BleFailure failure = reply.r == -ECANCELED ? BleFailure::Cancelled : connect_failure(reply, otherwise);
        abort_connect(failure,
                      failure == BleFailure::Cancelled ? kCancelledText : what + " failed: " + describe(reply));
    }

    /// The first object implementing Adapter1 in a GetManagedObjects reply: its {path, interfaces} entry.
    static const Value* find_adapter(const Reply& objects) {
        for (const Value& entry : items_of(objects.body.items.empty() ? nullptr : &objects.body.items[0])) {
            if (entry.items.size() == 2 && dict_get(&entry.items[1], kAdapterIface)) return &entry;
        }
        return nullptr;
    }

    /// Finds EE01 (write-without-response) and EE02 (notify) under the device; returns EE02's MTU, or 0.
    std::uint16_t find_characteristics(const Reply& objects) {
        const std::string prefix = s_->device_path + "/";
        std::uint16_t mtu = 0;
        for (const Value& entry : items_of(objects.body.items.empty() ? nullptr : &objects.body.items[0])) {
            const Value* props = entry.items.size() == 2 ? dict_get(&entry.items[1], kCharIface) : nullptr;
            if (!props || !entry.items[0].text.starts_with(prefix)) continue;
            const std::string& path = entry.items[0].text;
            const Value* uuid = dict_get(props, "UUID");
            const std::string id = uuid ? lower(uuid->text) : std::string();
            const Value* flags = dict_get(props, "Flags");
            if (id == kWriteCharUuid && has_string(flags, "write-without-response")) s_->write_path = path;
            if (id != kNotifyCharUuid || !has_string(flags, "notify")) continue;
            s_->notify_path = path;
            const Value* reported = dict_get(props, "MTU");
            mtu = reported && reported->sig == "q" ? static_cast<std::uint16_t>(reported->number) : 0;
        }
        return mtu;
    }

    /// The advert of a Device1 that changed during the scan, read whole with GetAll; nullopt when it is not one, or
    /// when a cancel ended the call (next_advert() then sees the cancel).
    std::optional<BleAdvert> refresh(const std::string& path, const std::atomic<bool>* cancel) {
        const Reply all =
            request(path, kPropertiesIface, "GetAll", timing_.local_call, cancel, strings({std::string(kDeviceIface)}));
        return all.r < 0 || all.body.items.empty() ? std::nullopt : advert_from(&all.body.items[0]);
    }

    /// A unit BlueZ already holds a link to (left by a crashed bridge, a dead bus connection or another client) no
    /// longer advertises, so no signal would ever offer it. Its last advert, as BlueZ cached it on Device1, is offered
    /// first; JackeryLink's serial filter decides, and connect() then finds it AlreadyConnected. A device that is not
    /// connected waits for a fresh advert, as its cached one may be stale.
    void offer_connected(const Reply& objects) {
        const std::string prefix = s_->adapter_path + "/";
        for (const Value& entry : items_of(objects.body.items.empty() ? nullptr : &objects.body.items[0])) {
            const Value* device = entry.items.size() == 2 ? dict_get(&entry.items[1], kDeviceIface) : nullptr;
            if (!device || !entry.items[0].text.starts_with(prefix)) continue;
            if (!is_bool(dict_get(device, "Connected"), true)) continue;
            auto advert = advert_from(device);
            // A cached advert without 0xBDEE service data cannot give a key, and a connected unit sends no fresh one,
            // so offering it would turn the refusal into "heard without service data" for a unit that is not asleep.
            if (advert && !advert->service_data.empty())
                s_->candidates.push_back(Candidate{entry.items[0].text, std::move(advert)});
        }
    }

    void push_notification(const std::vector<std::uint8_t>& bytes) {
        if (bytes.size() > kMaxNotificationBytes) {
            ALPACA_LOG_DEBUG("Jackery", "Dropped a " + std::to_string(bytes.size()) +
                                            "-byte Bluetooth notification (over 512 bytes)");
            return;
        }
        if (s_->notifications.size() == kMaxQueuedNotifications) {
            s_->notifications.pop_front();
            ++s_->overflow;
        }
        s_->notifications.push_back(bytes);
    }

    void properties_changed(const std::string& path, const Value& body) {
        if (body.items.size() < 2) return;
        const std::string& iface = body.items[0].text;
        const Value* changed = &body.items[1];
        if (iface == kDeviceIface && path == s_->device_path) {
            if (is_bool(dict_get(changed, "Connected"), false))
                note(Evidence::LinkDown, "BlueZ reported it disconnected");
            if (is_bool(dict_get(changed, "ServicesResolved"), true)) s_->services_resolved = true;
        } else if (iface == kDeviceIface && s_->scanning) {
            const bool queued = std::any_of(s_->candidates.begin(), s_->candidates.end(),
                                            [&](const Candidate& c) { return c.path == path && !c.advert; });
            if (!queued) s_->candidates.push_back(Candidate{path, std::nullopt});
        } else if (iface == kAdapterIface && path == s_->adapter_path) {
            const Value* state = dict_get(changed, "PowerState");
            const bool off = (state && state->text != "on") || is_bool(dict_get(changed, "Powered"), false);
            if (off) note(Evidence::Unavailable, "Bluetooth adapter " + s_->adapter_name + " was powered off");
        } else if (iface == kCharIface && path == s_->notify_path) {
            const Value* value = dict_get(changed, "Value");
            if (value && value->sig == "ay") push_notification(value->bytes);
            const bool stopped = s_->notifying && is_bool(dict_get(changed, "Notifying"), false);
            if (stopped) note(Evidence::LinkDown, "BlueZ stopped its notifications");
        }
    }

    void objects_changed(const std::string& member, const Value& body) {
        if (body.items.size() < 2) return;
        const std::string& path = body.items[0].text;
        if (member == "InterfacesAdded" && s_->scanning) {
            auto advert = advert_from(dict_get(&body.items[1], kDeviceIface));
            if (advert) s_->candidates.push_back(Candidate{path, std::move(advert)});
        } else if (member == "InterfacesRemoved") {
            // InterfacesRemoved names the interfaces that went, not the object: BlueZ drops profile interfaces (such
            // as Battery1) from a device on disconnect, and that is no loss of the device.
            const Value* removed = &body.items[1];
            if (path == s_->adapter_path && has_string(removed, kAdapterIface)) {
                note(Evidence::Unavailable, "Bluetooth adapter " + s_->adapter_name + " was removed");
            } else if (path == s_->device_path && has_string(removed, kDeviceIface)) {
                note(Evidence::DeviceRemoved, "BlueZ removed the device");
            } else if ((path == s_->write_path || path == s_->notify_path) && has_string(removed, kCharIface)) {
                note(Evidence::LinkDown, "BlueZ removed a characteristic");
            }
        }
    }

    static int on_properties(sd_bus_message* m, void* userdata, sd_bus_error* /*ret_error*/) noexcept {
        Value body;
        (void)read_body(m, body);  // a malformed signal reads short and is ignored
        static_cast<BluezJackeryBle*>(userdata)->properties_changed(text_of(sd_bus_message_get_path(m)), body);
        return 0;
    }

    static int on_objects(sd_bus_message* m, void* userdata, sd_bus_error* /*ret_error*/) noexcept {
        Value body;
        (void)read_body(m, body);
        static_cast<BluezJackeryBle*>(userdata)->objects_changed(text_of(sd_bus_message_get_member(m)), body);
        return 0;
    }

    static int on_owner(sd_bus_message* m, void* userdata, sd_bus_error* /*ret_error*/) noexcept {
        Value body;
        (void)read_body(m, body);  // NameOwnerChanged(name, old owner, new owner); arg0 is org.bluez
        auto* self = static_cast<BluezJackeryBle*>(userdata);
        if (body.items.size() == 3 && body.items[2].text.empty())
            self->note(Evidence::Unavailable, "bluetoothd stopped");
        return 0;
    }

    BluezTiming timing_;
    std::unique_ptr<Session> s_;  // null until start_scan() and after disconnect()
};

}  // namespace

std::unique_ptr<JackeryBle> make_bluez_jackery_ble(BluezTiming timing) {
    return std::make_unique<BluezJackeryBle>(timing);
}

}  // namespace alpacacore::vendor::jackery
