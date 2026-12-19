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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "primalucelab_json.h"
#include "primalucelab_scan.h"
#include "primalucelab_transport.h"

namespace alpacacore::vendor::primalucelab {

namespace {

using detail::get_inner;
using detail::kHandshakeReadTimeoutMs;
using detail::request;

constexpr int kHandshakeRetries = 3;

// One owner name for the probe and the link (decision 0017 rule 4): the focuser and the rotator are one kind of
// device to the registry, so the second driver's scan counts the first one's port as its sibling's.
constexpr const char* kSerialOwner = "PrimaLuceLab";
// The focuser link's names; the request handling (detail::Transport) is shared with the ALTO's link.
constexpr detail::TransportNames kFocuserNames{kSerialOwner, "PrimaLuceLab focuser", "focuser"};
constexpr const char* kLog = "PrimaLuceLab";

// The vendor driver's floors (ASCOM.ArcoEsatto.exe 3.7): ESATTO 3.05.21, SESTO SENSO 3 1.00.00.
constexpr std::int32_t kEsattoFirmwareFloor = 30521;
constexpr std::int32_t kSestoSenso3FirmwareFloor = 10000;
// Packed versions the vendor driver accepts whatever the floor: prototypes.
constexpr std::int32_t kPrototypeLow = 10901;
constexpr std::int32_t kPrototypeHigh = 10998;

std::string upper(std::string_view s) {
    std::string out(s);
    for (auto& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

// @p out by value: a parameter is the caller's to destroy, so this function has no cleanup path of its own (#2878).
std::string without_spaces(std::string_view s, std::string out = {}) {
    for (const char c : s) {
        if (c != ' ' && c != '_' && c != '-') out.push_back(c);
    }
    return out;
}

// Trimmed in the buffer, so no string is built until the return (no cleanup path of its own, #2878).
std::string number_text(double v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.4f", v);
    std::size_t n = std::strlen(buf);
    while (n > 1 && buf[n - 1] == '0') --n;
    if (buf[n - 1] == '.') --n;
    buf[n] = '\0';
    return std::strcmp(buf, "-0") == 0 ? std::string("0") : std::string(buf);
}

}  // namespace

std::optional<PrimaLuceModel> primalucelab_model_for(std::string_view modname) {
    const std::string m = without_spaces(upper(modname));
    if (m.find("ESATTO") != std::string::npos)
        return PrimaLuceModel{PrimaLuceFamily::Esatto, "ESATTO", kEsattoFirmwareFloor};
    // The vendor driver lists the family as "...SENSO3"; INDI reads the SESTO SENSO 3's sub-model separately.
    // TODO(primalucelab): confirm the SESTO SENSO 3's exact MODNAME on the rig.
    if (m.find("SENSO3") != std::string::npos) {
        return PrimaLuceModel{PrimaLuceFamily::SestoSenso3, "SESTO SENSO 3", kSestoSenso3FirmwareFloor};
    }
    return std::nullopt;
}

std::optional<double> primalucelab_step_size_microns(std::string_view modname) {
    // The vendor driver's table; any other model, the 2" LP and the SESTO SENSO 3 included, has none.
    const std::string m = without_spaces(upper(modname));
    if (m == "ESATTO2" || m == "ESATTO3" || m == "ESATTO4") return 0.03417;
    if (m == "ESATTO35LP") return 0.010547;
    return std::nullopt;
}

std::optional<std::int32_t> primalucelab_pack_firmware(std::string_view version) {
    int a = 0, b = 0, c = 0;
    char extra = 0;
    const std::string v(version);
    if (std::sscanf(v.c_str(), "%d.%d.%d%c", &a, &b, &c, &extra) != 3) return std::nullopt;
    if (a < 0 || b < 0 || b > 99 || c < 0 || c > 99) return std::nullopt;
    return a * 10000 + b * 100 + c;
}

bool primalucelab_firmware_accepted(const PrimaLuceModel& model, std::int32_t packed) {
    if (packed >= kPrototypeLow && packed <= kPrototypeHigh) return true;
    return packed >= model.firmware_floor;
}

const std::vector<std::string>& primalucelab_usb_tokens() {
    // The ESATTO's USB-UART bridge is a Silicon Labs CP210x (the vendor package ships its VCP driver); the brand
    // tokens cover a unit whose descriptor names PrimaLuceLab. A CP210x is common, so MODNAME decides.
    // TODO(primalucelab): confirm the descriptor of the ESATTO and the SESTO SENSO 3 on the rig.
    static const std::vector<std::string> tokens{"10c4",      "CP210",     "Silicon_Labs", "Silicon Labs",
                                                 "PrimaLuce", "Primaluca", "ESATTO",       "SESTO"};
    return tokens;
}

bool probe_primalucelab_port(const std::string& port_path, std::string& modname) {
    const auto name = detail::probe_modname(port_path, kSerialOwner);
    // Silent, or a PrimaLuceLab unit this vendor does not drive.
    if (!name || !primalucelab_model_for(*name)) return false;
    modname = *name;
    return true;
}

namespace {

// A named function, not a lambda: gcov counts a multi-line lambda's header as a line of its own.
bool focuser_raw_node_matches(const util::UsbTtyDescriptor& descriptor) {
    return util::usb_tty_descriptor_matches(descriptor, primalucelab_usb_tokens());
}

}  // namespace

std::vector<PrimaLucePortInfo> enumerate_primalucelab_ports(const catalog::AttachedDeviceRoots& roots) {
    return detail::scan_primaluce_ports<PrimaLucePortInfo>(roots, kSerialOwner, primalucelab_usb_tokens(),
                                                           focuser_raw_node_matches, "a PrimaLuceLab focuser",
                                                           probe_primalucelab_port);
}

// The focuser's connect checks on top of the shared request handling (detail::Transport).
class PrimaLuceLink::Impl {
public:
    detail::Transport io{kFocuserNames};

    // Open, identify and run the vendor driver's connect checks. Any throw leaves the port closed (the transport's
    // destructor runs as the half-built link unwinds, and its close is idempotent).
    PrimaLuceDeviceInfo open(const std::string& port) {
        io.open(port);
        PrimaLuceDeviceInfo info;
        bool answered = false;
        for (int attempt = 0; attempt < kHandshakeRetries && !answered; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 500));
            try {
                const json::Value name = io.get("", "MODNAME", kHandshakeReadTimeoutMs);
                if (const auto text = name.as_text()) {
                    info.modname = *text;
                    answered = true;
                }
            } catch (const AlpacaException& e) {
                if (!io.port_open()) throw;  // the port went away during the handshake
                ALPACA_LOG_WARN(
                    kLog, "Handshake attempt " + std::to_string(attempt + 1) + " on " + port + " failed: " + e.what());
            }
        }
        if (!answered) {
            throw AlpacaException("No PrimaLuceLab focuser answered on " + port + " (no MODNAME reply after " +
                                      std::to_string(kHandshakeRetries) +
                                      " attempts). Check the USB cable and that the focuser has 12 V power.",
                                  AlpacaError::NotConnected);
        }
        const auto model = primalucelab_model_for(info.modname);
        if (!model) {
            throw AlpacaException("The device on " + port + " reports model \"" + info.modname +
                                      "\", which this driver does not drive (ESATTO and SESTO SENSO 3 only).",
                                  AlpacaError::NotConnected);
        }
        info.model = *model;
        if (info.model.family == PrimaLuceFamily::SestoSenso3) info.submodel = read_submodel();
        check_firmware(info);
        check_calibration(info);
        try {
            if (const auto sn = io.get("", "SN").as_text()) info.serial = *sn;
        } catch (const AlpacaException& e) {
            if (!io.port_open()) throw;
            ALPACA_LOG_WARN(kLog, std::string("Serial number read failed: ") + e.what());
        }
        io.mark_opened();
        ALPACA_LOG_INFO(kLog, "Link open on " + port + ": " + info.modname + ", firmware " + info.firmware +
                                  (info.serial.empty() ? std::string() : ", SN " + info.serial));
        return info;
    }

private:
    void check_firmware(PrimaLuceDeviceInfo& info) {
        std::optional<std::int32_t> packed;
        try {
            const json::Value versions = io.get("", "SWVERS");
            const json::Value* app = versions.find("SWAPP");
            if (const std::optional<std::string> text = app ? app->as_text() : std::nullopt) {
                info.firmware = *text;
                packed = primalucelab_pack_firmware(info.firmware);
            }
        } catch (const AlpacaException& e) {
            if (!io.port_open()) throw;
            ALPACA_LOG_WARN(kLog, std::string("Firmware read failed: ") + e.what());
        }
        if (!packed) {
            // TODO(primalucelab): the vendor driver reads SWVERS.SWAPP on every unit; a unit that does not answer it
            // is connected with a warning until a rig shows such a unit.
            ALPACA_LOG_WARN(kLog, info.modname + " did not report a firmware version (\"" + info.firmware +
                                      "\"); the vendor's minimum could not be checked");
            return;
        }
        if (!primalucelab_firmware_accepted(info.model, *packed)) {
            const std::int32_t floor = info.model.firmware_floor;
            char floor_text[16];
            std::snprintf(floor_text, sizeof(floor_text), "%d.%02d.%02d", floor / 10000, (floor / 100) % 100,
                          floor % 100);
            throw AlpacaException(std::string("The ") + info.model.label + " on " + io.port() + " runs firmware " +
                                      info.firmware + "; PrimaLuceLab's own driver needs " + floor_text +
                                      " or newer. Update it with PrimaLuceLab's software, then Connect again.",
                                  AlpacaError::NotConnected);
        }
    }

    // {"req":{"srv":{"GET_MODEL_SUBMODEL":""}}} answers "... SubModel = SESTOSENSO3SC, ..." (INDI getSubModel()):
    // the SC and LS variants. For the Name only, so a unit that does not answer it still connects.
    std::string read_submodel() {
        try {
            const std::string reply = io.exchange(request("srv", "", get_inner("GET_MODEL_SUBMODEL")));
            const auto doc = json::parse(reply);
            const json::Value* res = doc ? doc->find("res") : nullptr;
            const json::Value* srv = res ? res->find("srv") : nullptr;
            const json::Value* v = srv ? srv->find("GET_MODEL_SUBMODEL") : nullptr;
            const auto text = v ? v->as_text() : std::nullopt;
            if (!text) return {};
            const auto at = text->find("SubModel = ");
            if (at == std::string::npos) return {};
            const auto start = at + 11;
            const auto comma = text->find(',', start);
            std::string sub = text->substr(start, comma == std::string::npos ? std::string::npos : comma - start);
            while (!sub.empty() && sub.back() == ' ') sub.pop_back();
            return sub;
        } catch (const AlpacaException& e) {
            if (!io.port_open()) throw;
            ALPACA_LOG_DEBUG(kLog, std::string("SESTO SENSO 3 submodel not read: ") + e.what());
            return {};
        }
    }

    // The vendor driver refuses to connect while LEDBLINKSTATUS reports calrestart_ ("Focuser need calibration!").
    // A unit that does not answer the key connects: the check is the vendor's, not a protocol requirement.
    void check_calibration(const PrimaLuceDeviceInfo& info) {
        std::string status;
        try {
            const json::Value v = io.get("", "LEDBLINKSTATUS");
            if (const auto text = v.as_text()) status = *text;
        } catch (const AlpacaException& e) {
            if (!io.port_open()) throw;
            ALPACA_LOG_WARN(kLog, std::string("Calibration status read failed: ") + e.what());
            return;
        }
        std::string lower = status;
        for (auto& c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (lower.find("calrestart_") != std::string::npos) {
            throw AlpacaException(std::string("The ") + info.model.label + " on " + io.port() +
                                      " needs calibration. Calibrate it in PrimaLuceLab's software (or the "
                                      "focuser's web interface), then Connect again.",
                                  AlpacaError::NotConnected);
        }
    }
};

namespace {

// One live session per canonical port path. The map holds weak pointers: the drivers own the sessions, and a
// session closes its port when the last of them lets go. Each port has its own open lock, so a unit still in its
// handshake never holds up a Connect on another port.
struct RegistrySlot {
    std::shared_ptr<std::mutex> open_mutex = std::make_shared<std::mutex>();
    std::weak_ptr<PrimaLuceLink> session;
};

std::mutex& registry_mutex() {  // leaf: the map only, never held across an open
    static std::mutex m;
    return m;
}

std::map<std::string, RegistrySlot>& registry() {
    static std::map<std::string, RegistrySlot> sessions;
    return sessions;
}

// The live session on @p key, or none. Takes registry_mutex() for the lookup only: link_alive() may release a lost
// port (issue #3481), so it runs outside that leaf lock.
std::shared_ptr<PrimaLuceLink> live_session(const std::string& key) {
    std::shared_ptr<PrimaLuceLink> existing;
    {
        std::lock_guard<std::mutex> lock(registry_mutex());
        const auto it = registry().find(key);
        if (it == registry().end()) return nullptr;
        existing = it->second.session.lock();
    }
    return existing && existing->link_alive() ? existing : nullptr;
}

PrimaLuceFocuserStatus parse_motor_status(const json::Value& position, const json::Value& status) {
    const auto steps = position.as_number();
    if (!steps || std::fabs(*steps) > 2147483647.0) {
        throw AlpacaException("PrimaLuceLab focuser reported no usable position", AlpacaError::DriverException);
    }
    PrimaLuceFocuserStatus s;
    s.position = static_cast<std::int32_t>(std::lround(*steps));
    s.moving = detail::motor_status_moving(status);
    return s;
}

}  // namespace

std::shared_ptr<PrimaLuceLink> PrimaLuceLink::acquire(const PrimaLuceConnectionConfig& config) {
    if (config.serial_port.empty()) {
        throw AlpacaException("PrimaLuceLab: no serial port to open. Set portPath, or use connectionType 'auto'.",
                              AlpacaError::NotConnected);
    }
    std::error_code ec;
    std::string key = std::filesystem::canonical(config.serial_port, ec).string();
    if (ec) key = config.serial_port;  // a missing node: the open below reports it

    // The port's open lock is held across the open, so a focuser and a rotator connecting at the same moment open
    // the port once and the second joins. registry_mutex() is taken only briefly, never across the open: a unit
    // in its handshake (up to seconds on a mute one) never holds up another port. Order: the open lock, then
    // registry_mutex(); the open takes the serial-port registry's own lock inside, never under registry_mutex().
    // link_alive() runs outside registry_mutex() too: it may release a lost port the same way (issue #3481).
    std::shared_ptr<std::mutex> open_mutex;
    std::shared_ptr<PrimaLuceLink> existing;
    {
        std::lock_guard<std::mutex> lock(registry_mutex());
        auto& slot = registry()[key];
        existing = slot.session.lock();
        open_mutex = slot.open_mutex;
    }
    if (existing && existing->link_alive()) return existing;
    existing.reset();
    std::lock_guard<std::mutex> open_lock(*open_mutex);
    if (auto joined = live_session(key)) return joined;  // opened while this call waited
    PrimaLuceConnectionConfig resolved = config;
    resolved.serial_port = key;
    auto session = std::make_shared<PrimaLuceLink>(OpenTag{}, resolved);
    std::lock_guard<std::mutex> lock(registry_mutex());
    registry()[key].session = session;
    return session;
}

PrimaLuceLink::PrimaLuceLink(OpenTag, const PrimaLuceConnectionConfig& config)
    : impl_(std::make_unique<Impl>()), port_(config.serial_port), info_(impl_->open(config.serial_port)) {}

PrimaLuceLink::~PrimaLuceLink() = default;

// The unit has no poll, so a pull with no command under way fails nothing; the node check finds it here, so
// Connected reads false at once for the focuser and the ARCO alike (issue #3481, decision 0009 point 2a).
bool PrimaLuceLink::link_alive() const noexcept {
    impl_->io.note_unplugged();
    return impl_->io.link_alive();
}

std::string PrimaLuceLink::link_fault() const { return impl_->io.link_fault(); }

bool PrimaLuceLink::lose_link_if(const std::function<bool()>& stale, const std::string& reason) {
    return impl_->io.lose_link_if(stale, reason);
}

// POSITION_STEP, not ABS_POS_STEP: after MOT_STOP an ESATTO (firmware 3.05.28) keeps ABS_POS_STEP on a stale value,
// off the real stop by one or two times its CAL_BKLASH (2" LP: -534..+534, ESATTO 2: up to -6713), and after a short
// move it never leaves the start value; POSITION_STEP read the real stop in all 12 halted ESATTO runs and agrees with
// ABS_POS_STEP on the SESTO SENSO 3 and the SC (fork rig 2026-12-19, #3599).
PrimaLuceFocuserStatus PrimaLuceLink::focuser_status() {
    auto [position, status] = impl_->io.get_pair("MOT1", "POSITION_STEP", "STATUS");
    return parse_motor_status(position, status);
}

std::int32_t PrimaLuceLink::focuser_max_position() {
    const auto v = impl_->io.get("MOT1", "CAL_MAXPOS").as_number();
    if (!v || *v < 0 || *v > 2147483647.0) return 0;
    return static_cast<std::int32_t>(std::lround(*v));
}

std::optional<double> PrimaLuceLink::focuser_temperature() {
    // The external probe when one is plugged in: the vendor driver treats NC, or below -120, as none. With none
    // plugged in, EXT_T is looked at again only every tenth reading, so a reading costs one exchange, not two.
    if (external_probe_skips_.load() > 0) {
        external_probe_skips_.fetch_sub(1);
    } else {
        try {
            if (const auto ext = impl_->io.get("", "EXT_T").as_number(); ext && *ext > -120.0) return ext;
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected) throw;
        }
        external_probe_skips_.store(9);
    }
    try {
        if (const auto motor = impl_->io.get("MOT1", "NTC_T").as_number(); motor && *motor > -120.0) return motor;
    } catch (const AlpacaException& e) {
        if (e.error_code() == AlpacaError::NotConnected) throw;
    }
    return std::nullopt;
}

PrimaLuceAck PrimaLuceLink::focuser_goto(std::int32_t position) {
    const std::string step = std::to_string(position < 0 ? 0 : position);
    const std::string move_abs = "{\"MOVE_ABS\":{\"STEP\":" + step + "}}";
    if (move_abs_.load()) return impl_->io.command("cmd", "MOT1", move_abs);
    const PrimaLuceAck ack = impl_->io.command("cmd", "MOT1", "{\"GOTO\":" + step + "}");
    if (ack != PrimaLuceAck::Refused) return ack;
    // The vendor driver 3.7 moves every model with GOTO; INDI moves the ESATTO with MOVE_ABS. A unit that refuses
    // GOTO gets MOVE_ABS once, and for the rest of the session when it takes it.
    // TODO(primalucelab): drop the fallback once the rig shows which command each firmware takes.
    const PrimaLuceAck fallback = impl_->io.command("cmd", "MOT1", move_abs);
    if (fallback == PrimaLuceAck::Accepted && !move_abs_.exchange(true)) {
        ALPACA_LOG_WARN(kLog, info_.modname + " refused GOTO and took MOVE_ABS; using MOVE_ABS from now on");
    }
    return fallback;
}

PrimaLuceAck PrimaLuceLink::focuser_stop() { return impl_->io.command("cmd", "MOT1", "{\"MOT_STOP\":\"\"}"); }

bool PrimaLuceLink::arco_enabled() {
    const auto v = impl_->io.get("", "ARCO").as_number();
    return v && *v == 1.0;
}

std::string PrimaLuceLink::arco_serial() {
    try {
        if (const auto sn = impl_->io.get("", "ARCO_SN").as_text()) return *sn;
    } catch (const AlpacaException& e) {
        if (e.error_code() == AlpacaError::NotConnected) throw;
    }
    return {};
}

PrimaLuceRotatorStatus PrimaLuceLink::rotator_status() {
    auto [position, status] = impl_->io.get_pair("MOT2", "POSITION_DEG", "STATUS");
    const auto deg = position.as_number();
    if (!deg || std::fabs(*deg) > 720.0) {
        throw AlpacaException("ARCO reported no usable position", AlpacaError::DriverException);
    }
    PrimaLuceRotatorStatus s;
    s.device_degrees = *deg;
    s.moving = detail::motor_status_moving(status);
    return s;
}

PrimaLuceAck PrimaLuceLink::rotator_move(double device_degrees) {
    const double d = std::clamp(device_degrees, -180.0, 180.0);
    return impl_->io.command("cmd", "MOT2", "{\"MOVE_ABS\":{\"DEG\":" + number_text(d) + "}}");
}

PrimaLuceAck PrimaLuceLink::rotator_stop() { return impl_->io.command("cmd", "MOT2", "{\"MOT_STOP\":\"\"}"); }

void reset_primalucelab_link_registry_for_testing() {
    std::lock_guard<std::mutex> lock(registry_mutex());
    registry().clear();
}

}  // namespace alpacacore::vendor::primalucelab
