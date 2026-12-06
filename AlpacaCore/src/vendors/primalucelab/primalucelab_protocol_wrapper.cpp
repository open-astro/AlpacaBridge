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
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "primalucelab_json.h"

#ifndef _WIN32
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <errno.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace alpacacore::vendor::primalucelab {

namespace {

// A reply line; the vendor driver's replies are well under this.
constexpr std::size_t kMaxReplyLen = 4096;
constexpr int kHandshakeRetries = 3;
constexpr int kHandshakeReadTimeoutMs = 1500;
// The vendor driver reads with a 500 ms timeout; a little more here, for a reply behind an ERR: warning line.
constexpr int kReplyTimeoutMs = 1000;
// A get's first wait: replies take 26-47 ms (ESATTO 2" LP and ESATTO 2, fork rig), so a get unanswered this long was
// lost on the wire and is asked again rather than waited out (ESATTO 2, 2026-12-06: one status get during a move was
// never answered; the gets either side came back in under 50 ms).
constexpr int kGetFirstTryMs = 400;

// One owner name for the probe and the link (decision 0017 rule 4): the focuser and the rotator are one kind of
// device to the registry, so the second driver's scan counts the first one's port as its sibling's.
constexpr const char* kSerialOwner = "PrimaLuceLab";
constexpr const char* kLog = "PrimaLuceLab";

// The vendor driver's floors (ASCOM.ArcoEsatto.exe 3.7): ESATTO 3.05.21, SESTO SENSO 3 1.00.00.
constexpr std::int32_t kEsattoFirmwareFloor = 30521;
constexpr std::int32_t kSestoSenso3FirmwareFloor = 10000;
// Packed versions the vendor driver accepts whatever the floor: prototypes.
constexpr std::int32_t kPrototypeLow = 10901;
constexpr std::int32_t kPrototypeHigh = 10998;

#ifndef _WIN32
void configure_line(struct termios& tty) { util::make_raw_8n1(tty, B115200); }
#endif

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

// The vendor driver removes these markers wherever they appear in a reply line, before it parses the JSON.
std::string strip_markers(std::string line) {
    for (const char* marker : {"#GS!", "#GR!", "#GW!"}) {
        const std::string m(marker);
        for (std::size_t at = line.find(m); at != std::string::npos; at = line.find(m, at)) line.erase(at, m.size());
    }
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n' || line.back() == ' ')) line.pop_back();
    std::size_t start = 0;
    while (start < line.size() && (line[start] == '\r' || line[start] == '\n' || line[start] == ' ')) ++start;
    return line.substr(start);
}

// {"req":{"<verb>":<body>}} with body {"<node>":<inner>} or, for a unit-wide key, <inner> itself.
std::string request(std::string_view verb, std::string_view node, const std::string& inner) {
    std::string body = node.empty() ? inner : "{" + json::quote(node) + ":" + inner + "}";
    return "{\"req\":{" + json::quote(verb) + ":" + body + "}}";
}

std::string get_inner(std::string_view key) { return "{" + json::quote(key) + ":\"\"}"; }

// Some member @p asked names is in @p got, under the same path while both sides are objects ({"MOT1":{"GOTO":5}}
// answered by {"MOT1":{"GOTO":"done"}}; {"MOVE_ABS":{"STEP":5}} by {"MOVE_ABS":"done"}). One key of a two-key get
// counts: a unit that answers only the first is answering this request (get_pair() falls back on it).
bool names_match(const json::Value& asked, const json::Value& got) {
    for (const auto& [key, value] : asked.members()) {
        const json::Value* g = got.find(key);
        if (!g) continue;
        if (!value.is_object() || !g->is_object() || value.members().empty() || names_match(value, *g)) return true;
    }
    return false;
}

// A reply that answers another request: the late answer to a request already asked again (a SESTO SENSO 3 SC
// answered SWVERS twice and the second answer was read as CAL_MAXPOS's, fork rig 2026-12-06). A reply that names
// what @p req asked for, or carries an error, is an answer; one that is not a "res" at all is left to the caller.
bool answers_another_request(const std::string& req, const json::Value& reply) {
    const auto asked_doc = json::parse(req);
    const json::Value* rq = asked_doc ? asked_doc->find("req") : nullptr;
    const json::Value* rs = reply.find("res");
    if (!rq || !rs || rq->members().size() != 1) return false;
    const auto& [verb, asked] = rq->members().front();
    if (reply.find_deep("ERROR") || reply.contains_string("Error")) return false;
    const json::Value* got = rs->find(verb);
    return !got || !names_match(asked, *got);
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

// MST is the motor state; anything but "stop" is a moving (or braking) motor. INDI: the ESATTO (firmware 3.05.28)
// reads BUSY 0 while MST is still "dec", and the SESTO SENSO 3 the same during encoder-feedback transitions.
bool status_moving(const json::Value& status) {
    if (!status.is_object()) return false;
    if (const auto* busy = status.find("BUSY")) {
        if (const auto v = busy->as_number(); v && *v == 1.0) return true;
    }
    if (const auto* mst = status.find("MST")) {
        if (const auto text = mst->as_text(); text && !text->empty() && upper(*text) != "STOP") return true;
    }
    return false;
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

namespace {

// One request and its reply line on an open fd, with no link bookkeeping: the probe's exchange. The connected
// session has its own (Impl::exchange_locked), which also judges a lost link.
std::optional<std::string> probe_exchange(int fd, const std::string& req, int timeout_ms) {
    tcflush(fd, TCIOFLUSH);
    const std::string line = req + "\r\n";
    if (!util::tty_write_all(fd, line.data(), line.size())) return std::nullopt;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    for (;;) {  // read_until() ends at the deadline with Timeout
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Terminator;
        spec.terminators = "\r\n";
        spec.skip.clear();
        spec.max_len = kMaxReplyLen;
        const auto r = util::read_until(fd, spec, deadline);
        if (r.outcome != util::ReadOutcome::Terminator) return std::nullopt;
        std::string text = strip_markers(r.bytes);
        if (text.empty() || text.rfind("ERR:", 0) == 0) continue;
        return text;
    }
}

std::optional<std::string> modname_of(const std::string& reply) {
    const auto doc = json::parse(reply);
    if (!doc) return std::nullopt;
    const json::Value* res = doc->find("res");
    const json::Value* get = res ? res->find("get") : nullptr;
    const json::Value* name = get ? get->find("MODNAME") : nullptr;
    if (!name) return std::nullopt;
    return name->as_text();
}

bool raw_port_looks_like_candidate(const std::string& port_path, const std::filesystem::path& tty_class) {
    auto descriptor = util::read_raw_tty_usb_descriptor(port_path, tty_class);
    if (!descriptor) return false;
    return util::usb_tty_descriptor_matches(*descriptor, primalucelab_usb_tokens());
}

}  // namespace

bool probe_primalucelab_port(const std::string& port_path, std::string& modname) {
    std::string error;
    util::SerialLink link =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_line, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kLog, "Probe skipped " + port_path + ": " + error);
        return false;
    }
    for (int attempt = 0; attempt < 2; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 500));
        const auto reply = probe_exchange(link.fd(), request("get", "", get_inner("MODNAME")), kHandshakeReadTimeoutMs);
        if (!reply) continue;
        const auto name = modname_of(*reply);
        if (!name) continue;
        if (!primalucelab_model_for(*name)) return false;  // a PrimaLuceLab unit this vendor does not drive
        modname = *name;
        return true;
    }
    return false;
}

std::vector<PrimaLucePortInfo> enumerate_primalucelab_ports(const catalog::AttachedDeviceRoots& roots) {
    std::vector<PrimaLucePortInfo> results;
    std::set<std::string> seen;
    struct Candidate {
        std::string path;
        std::string name;
        bool sibling = false;  // a connected PrimaLuceLab session holds it: count it, never open it
    };
    std::vector<Candidate> candidates;
    auto add_candidate = [&candidates](const std::string& path, const std::string& name) {
        switch (util::serial_candidate_use(path, kSerialOwner)) {
            case util::SerialCandidateUse::HeldByOther:
                ALPACA_LOG_DEBUG(kLog, "Scan skipped " + path + ": another connected device holds it");
                return;
            case util::SerialCandidateUse::HeldBySibling:
                candidates.push_back({path, name, true});
                return;
            case util::SerialCandidateUse::Free:
                candidates.push_back({path, name, false});
                return;
        }
    };
    const auto& tokens = primalucelab_usb_tokens();
    if (util::path_exists(roots.serial_by_id)) {
        for (const auto& sym : util::list_serial_by_id(roots.serial_by_id)) {
            const bool is_candidate = std::any_of(tokens.begin(), tokens.end(), [&sym](const std::string& t) {
                return sym.name.find(t) != std::string::npos;
            });
            if (!is_candidate) continue;
            std::error_code ec;
            const std::string resolved = std::filesystem::canonical(sym.path, ec).string();
            if (ec || !seen.insert(resolved).second) continue;
            add_candidate(resolved, sym.name);
        }
    }
    for (const char* prefix : {"ttyUSB", "ttyACM"}) {
        for (int i = 0; i < 10; ++i) {
            const std::filesystem::path port = roots.dev / (prefix + std::to_string(i));
            if (!util::path_exists(port)) continue;
            std::error_code ec;
            const std::string resolved = std::filesystem::canonical(port, ec).string();
            if (ec || seen.count(resolved) != 0) continue;
            if (!raw_port_looks_like_candidate(resolved, roots.tty_class)) continue;
            seen.insert(resolved);
            add_candidate(resolved, "");
        }
    }

    // Probe concurrently (issue #218): a port that is not a PrimaLuceLab focuser costs the whole handshake wait.
    std::vector<std::string> names(candidates.size());
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].sibling) continue;
        ALPACA_LOG_INFO(kLog, "Probing " + candidates[i].path + " for a PrimaLuceLab focuser...");
        workers.emplace_back([&, i] { found[i] = probe_primalucelab_port(candidates[i].path, names[i]) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) {
            ALPACA_LOG_INFO(kLog, "Counted " + c.path + " without probing: a connected PrimaLuceLab link holds it");
            results.push_back({c.path, c.name, ""});
            continue;
        }
        if (!found[i]) continue;
        ALPACA_LOG_INFO(kLog, "Found " + names[i] + " on " + c.path);
        results.push_back({c.path, c.name, names[i]});
    }
    return results;
}

class PrimaLuceLink::Impl {
public:
    ~Impl() {
        std::lock_guard<std::mutex> lock(io_mutex_);
        close_locked();
    }

    // Open, identify and run the vendor driver's connect checks. Any throw leaves the port closed (the Impl
    // destructor runs as the half-built link unwinds, and close_locked() is idempotent).
    PrimaLuceDeviceInfo open(const std::string& port) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        port_ = port;
#ifndef _WIN32
        std::string error;
        link_ = util::SerialLink::open(port, util::SerialClaimKind::Link, kSerialOwner, configure_line, &error);
        if (!link_) throw AlpacaException(error, AlpacaError::NotConnected);
        tcflush(link_.fd(), TCIOFLUSH);
#else
        throw AlpacaException("The PrimaLuceLab driver is Linux-only", AlpacaError::DriverException);
#endif
        PrimaLuceDeviceInfo info;
        bool answered = false;
        for (int attempt = 0; attempt < kHandshakeRetries && !answered; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 500));
            try {
                const json::Value name = get_locked("", "MODNAME", kHandshakeReadTimeoutMs);
                if (const auto text = name.as_text()) {
                    info.modname = *text;
                    answered = true;
                }
            } catch (const AlpacaException& e) {
                if (!link_open_locked()) throw;  // the port went away during the handshake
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
        if (info.model.family == PrimaLuceFamily::SestoSenso3) info.submodel = read_submodel_locked();
        check_firmware_locked(info);
        check_calibration_locked(info);
        try {
            if (const auto sn = get_locked("", "SN", kReplyTimeoutMs).as_text()) info.serial = *sn;
        } catch (const AlpacaException& e) {
            if (!link_open_locked()) throw;
            ALPACA_LOG_WARN(kLog, std::string("Serial number read failed: ") + e.what());
        }
#ifndef _WIN32
        link_.clear_loss();  // a hangup the handshake retries absorbed is not a loss
#endif
        opened_ = true;
        ALPACA_LOG_INFO(kLog, "Link open on " + port + ": " + info.modname + ", firmware " + info.firmware +
                                  (info.serial.empty() ? std::string() : ", SN " + info.serial));
        return info;
    }

    bool link_alive() const noexcept { return !lost_.load(); }

    std::string link_fault() const {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return fault_;
    }

    bool lose_link_if(const std::function<bool()>& stale, const std::string& reason) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (lost_.load()) return true;
        if (!opened_ || !stale()) return false;
        ALPACA_LOG_ERROR(kLog, "Link lost on " + port_ + ": " + reason + " (port released)");
        set_fault(reason);
        lost_.store(true);
        close_locked();
        return true;
    }

    // One get under the I/O lock: the value at res.get.<node>.<key>.
    json::Value get(std::string_view node, std::string_view key) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_open_locked();
        return get_locked(node, key, kReplyTimeoutMs);
    }

    // Two values of one node under one hold of the I/O lock, so a status frame is never split by another device's
    // exchange. One request with both keys where the unit answers it (one exchange instead of two: a status frame
    // costs ~30 ms an exchange, and DeviceState must answer inside ConformU's 0.1 s), else one request a key. The
    // first frame of each node finds out which, and the answer holds for the session.
    std::pair<json::Value, json::Value> get_pair(std::string_view node, std::string_view a, std::string_view b) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_open_locked();
        std::atomic<int>& mode = node == "MOT2" ? mot2_combined_ : mot1_combined_;  // -1 unknown, 0 no, 1 yes
        if (mode.load() != 0) {
            const std::string inner = "{" + json::quote(a) + ":\"\"," + json::quote(b) + ":\"\"}";
            const std::string req = request("get", node, inner);
            std::optional<std::string> reply;
            try {
                reply = exchange_get_locked(req, kReplyTimeoutMs);
            } catch (const AlpacaException& e) {
                if (e.error_code() == AlpacaError::NotConnected || mode.load() == 1) throw;
                reply.reset();  // a unit that ignores a two-key get: ask one key at a time from now on
            }
            if (reply) {
                const auto doc = json::parse(*reply);
                const json::Value* res = doc ? doc->find("res") : nullptr;
                const json::Value* get = res ? res->find("get") : nullptr;
                const json::Value* scope = get ? get->find(node) : nullptr;
                const json::Value* va = scope ? scope->find(a) : nullptr;
                const json::Value* vb = scope ? scope->find(b) : nullptr;
                if (va && vb) {
                    if (mode.exchange(1) != 1)
                        ALPACA_LOG_INFO(kLog, std::string(node) + " status reads one request a frame");
                    return {*va, *vb};
                }
                if (mode.load() == 1) {
                    throw AlpacaException("PrimaLuceLab focuser did not report " + std::string(a) + " and " +
                                              std::string(b) + ": unexpected reply " + *reply,
                                          AlpacaError::DriverException);
                }
            }
            mode.store(0);
            ALPACA_LOG_INFO(kLog, std::string(node) + " status reads one request a key");
        }
        json::Value first = get_locked(node, a, kReplyTimeoutMs);
        json::Value second = get_locked(node, b, kReplyTimeoutMs);
        return {std::move(first), std::move(second)};
    }

    // A set or cmd: "done" anywhere under res.<verb>.<node> is Accepted, an ERROR or "Error:" is Refused, no reply
    // within the wait is Silent. A hangup is a lost link (NotConnected).
    PrimaLuceAck command(std::string_view verb, std::string_view node, const std::string& inner) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_open_locked();
        const std::string req = request(verb, node, inner);
        std::optional<std::string> reply;
        try {
            reply = exchange_locked(req, kReplyTimeoutMs);
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected) throw;
            ALPACA_LOG_DEBUG(kLog, std::string("No answer to ") + req + ": " + e.what());
            return PrimaLuceAck::Silent;
        }
        if (reply->find("Error:") != std::string::npos) {
            ALPACA_LOG_WARN(kLog, "Refused " + req + ": " + *reply);
            return PrimaLuceAck::Refused;
        }
        const auto doc = json::parse(*reply);
        const json::Value* res = doc ? doc->find("res") : nullptr;
        const json::Value* verb_v = res ? res->find(verb) : nullptr;
        const json::Value* scope = verb_v && !node.empty() ? verb_v->find(node) : verb_v;
        if (!scope) {
            ALPACA_LOG_WARN(kLog, "Unexpected answer to " + req + ": " + *reply);
            return PrimaLuceAck::Silent;
        }
        if (scope->find_deep("ERROR")) {
            ALPACA_LOG_WARN(kLog, "Refused " + req + ": " + *reply);
            return PrimaLuceAck::Refused;
        }
        if (scope->contains_string("done")) return PrimaLuceAck::Accepted;
        ALPACA_LOG_WARN(kLog, "No \"done\" in the answer to " + req + ": " + *reply);
        return PrimaLuceAck::Silent;
    }

private:
    bool link_open_locked() const {
#ifndef _WIN32
        return static_cast<bool>(link_);
#else
        return false;
#endif
    }

    void ensure_open_locked() const {
        if (lost_.load() || !link_open_locked()) {
            throw AlpacaException("PrimaLuceLab link lost; Connect again once the focuser is back",
                                  AlpacaError::NotConnected);
        }
    }

    void close_locked() {
#ifndef _WIN32
        link_.close();  // releases TIOCEXCL and the registry claim; a no-op once closed
#endif
    }

    void set_fault(const std::string& text) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_ = text;
    }

    // The port is gone: decision 0009 rule 2 loses the link at once, for both devices. During open() nothing is
    // latched: the session is never published and its port closes as it unwinds.
    [[noreturn]] void fail_link_locked(const std::string& reason) {
        if (opened_ && !lost_.load()) {
            ALPACA_LOG_ERROR(kLog, "Link lost on " + port_ + ": " + reason + " (port released)");
            set_fault(reason);
            lost_.store(true);
        }
        close_locked();
        throw AlpacaException(reason, AlpacaError::NotConnected);
    }

    // Flush stale input, send the request and CRLF, and read reply lines until one is not a firmware warning
    // (ERR:) and not empty. Markers the vendor driver strips are stripped. Throws DriverException on silence.
    std::string exchange_locked(const std::string& req, int timeout_ms) {
        if (auto reply = exchange_or_silence_locked(req, timeout_ms)) return std::move(*reply);
        throw AlpacaException("PrimaLuceLab focuser did not answer " + req, AlpacaError::DriverException);
    }

    // One exchange; no reply by the deadline is std::nullopt, every other failure throws as exchange_locked() does.
    std::optional<std::string> exchange_or_silence_locked(const std::string& req, int timeout_ms) {
        ALPACA_LOG_TRACE(kLog, "Request: " + req);
#ifndef _WIN32
        tcflush(link_.fd(), TCIFLUSH);
        const std::string line = req + "\r\n";
        if (!link_.write_all(line)) {  // the util::SerialLink verdict judges the errno (#2262)
            const int err = errno;
            if (link_.lost()) fail_link_locked("PrimaLuceLab serial link lost (errno " + std::to_string(err) + ")");
            throw AlpacaException("PrimaLuceLab write failed: " + util::errno_string(err),
                                  AlpacaError::DriverException);
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        for (;;) {
            util::ReadSpec spec;
            spec.stop = util::ReadSpec::Stop::Terminator;
            spec.terminators = "\r\n";
            spec.skip.clear();
            spec.max_len = kMaxReplyLen;
            const auto r = util::read_until(link_, spec, deadline);
            switch (r.outcome) {
                case util::ReadOutcome::Terminator: {
                    std::string text = strip_markers(r.bytes);
                    if (text.empty()) continue;  // the LF of a CRLF, or a marker-only line
                    if (text.rfind("ERR:", 0) == 0) {
                        ALPACA_LOG_WARN(kLog, "Firmware warning before the reply: " + text);
                        continue;
                    }
                    ALPACA_LOG_TRACE(kLog, "Reply: " + text);
                    if (const auto doc = json::parse(text); doc && answers_another_request(req, *doc)) {
                        ALPACA_LOG_DEBUG(kLog, "Skipped a late reply to an earlier request: " + text);
                        continue;
                    }
                    return text;
                }
                case util::ReadOutcome::Overflow:
                    throw AlpacaException("PrimaLuceLab reply too long to " + req, AlpacaError::DriverException);
                case util::ReadOutcome::LinkDead:
                    fail_link_locked("PrimaLuceLab serial link lost (errno " + std::to_string(r.err) + ")");
                default:
                    return std::nullopt;
            }
        }
#else
        (void)req;
        (void)timeout_ms;
        return std::nullopt;
#endif
    }

    // A get answered with a line that is not JSON is asked once more: an ESATTO 2 answered a status get with the
    // line's first 65 bytes missing (fork rig, 2026-12-06), and the same get 3 ms later came back whole. A get
    // changes nothing on the unit, so asking it again is safe; a refusal ("Error:") is an answer, not a garble.
    // A get left unanswered for kGetFirstTryMs is asked again the same way (the next request flushes a late reply).
    std::string exchange_get_locked(const std::string& req, int timeout_ms) {
        std::optional<std::string> reply = exchange_or_silence_locked(req, std::min(timeout_ms, kGetFirstTryMs));
        if (!reply) {
            ALPACA_LOG_WARN(kLog,
                            "No reply to " + req + " within " + std::to_string(kGetFirstTryMs) + " ms; asking again");
            return exchange_locked(req, timeout_ms);
        }
        if (reply->find("Error:") == std::string::npos && !json::parse(*reply)) {
            ALPACA_LOG_WARN(kLog, "Garbled reply to " + req + ": " + *reply + "; asking again");
            return exchange_locked(req, timeout_ms);
        }
        return std::move(*reply);
    }

    json::Value get_locked(std::string_view node, std::string_view key, int timeout_ms) {
        const std::string req = request("get", node, get_inner(key));
        const std::string reply = exchange_get_locked(req, timeout_ms);
        if (reply.find("Error:") != std::string::npos) {
            throw AlpacaException("PrimaLuceLab focuser refused " + req + ": " + reply, AlpacaError::DriverException);
        }
        const auto doc = json::parse(reply);
        const json::Value* res = doc ? doc->find("res") : nullptr;
        const json::Value* get = res ? res->find("get") : nullptr;
        const json::Value* scope = get && !node.empty() ? get->find(node) : get;
        const json::Value* value = scope ? scope->find(key) : nullptr;
        if (!value) {
            const json::Value* err = scope ? scope->find("ERROR") : nullptr;
            const std::optional<std::string> err_text = err ? err->as_text() : std::nullopt;
            std::string why = err_text.value_or("unexpected reply " + reply);
            if (why.find("12V") != std::string::npos) {
                why = "the unit reports no 12 V power (" + why + "); plug in its 12 V supply, then Connect again";
            }
            throw AlpacaException("PrimaLuceLab focuser did not report " + std::string(key) + ": " + why,
                                  AlpacaError::DriverException);
        }
        return *value;
    }

    void check_firmware_locked(PrimaLuceDeviceInfo& info) {
        std::optional<std::int32_t> packed;
        try {
            const json::Value versions = get_locked("", "SWVERS", kReplyTimeoutMs);
            const json::Value* app = versions.find("SWAPP");
            if (const std::optional<std::string> text = app ? app->as_text() : std::nullopt) {
                info.firmware = *text;
                packed = primalucelab_pack_firmware(info.firmware);
            }
        } catch (const AlpacaException& e) {
            if (!link_open_locked()) throw;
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
            throw AlpacaException(std::string("The ") + info.model.label + " on " + port_ + " runs firmware " +
                                      info.firmware + "; PrimaLuceLab's own driver needs " + floor_text +
                                      " or newer. Update it with PrimaLuceLab's software, then Connect again.",
                                  AlpacaError::NotConnected);
        }
    }

    // {"req":{"srv":{"GET_MODEL_SUBMODEL":""}}} answers "... SubModel = SESTOSENSO3SC, ..." (INDI getSubModel()):
    // the SC and LS variants. For the Name only, so a unit that does not answer it still connects.
    std::string read_submodel_locked() {
        try {
            const std::string reply =
                exchange_locked(request("srv", "", get_inner("GET_MODEL_SUBMODEL")), kReplyTimeoutMs);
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
            if (!link_open_locked()) throw;
            ALPACA_LOG_DEBUG(kLog, std::string("SESTO SENSO 3 submodel not read: ") + e.what());
            return {};
        }
    }

    // The vendor driver refuses to connect while LEDBLINKSTATUS reports calrestart_ ("Focuser need calibration!").
    // A unit that does not answer the key connects: the check is the vendor's, not a protocol requirement.
    void check_calibration_locked(const PrimaLuceDeviceInfo& info) {
        std::string status;
        try {
            const json::Value v = get_locked("", "LEDBLINKSTATUS", kReplyTimeoutMs);
            if (const auto text = v.as_text()) status = *text;
        } catch (const AlpacaException& e) {
            if (!link_open_locked()) throw;
            ALPACA_LOG_WARN(kLog, std::string("Calibration status read failed: ") + e.what());
            return;
        }
        std::string lower = status;
        for (auto& c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (lower.find("calrestart_") != std::string::npos) {
            throw AlpacaException(std::string("The ") + info.model.label + " on " + port_ +
                                      " needs calibration. Calibrate it in PrimaLuceLab's software (or the "
                                      "focuser's web interface), then Connect again.",
                                  AlpacaError::NotConnected);
        }
    }

    // The per-link I/O lock: every exchange, the open and the close run under it.
    std::mutex io_mutex_;
    std::string port_;
    bool opened_ = false;  // guarded by io_mutex_; true once open() has succeeded
    std::atomic<bool> lost_{false};
    std::atomic<int> mot1_combined_{-1};  // get_pair(): -1 not yet tried, 0 one key a request, 1 both in one
    std::atomic<int> mot2_combined_{-1};
    mutable std::mutex fault_mutex_;  // leaf: the loss reason only, never held across an exchange
    std::string fault_;
#ifndef _WIN32
    util::SerialLink link_;
#endif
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

// The live session on @p key, or none. Takes registry_mutex().
std::shared_ptr<PrimaLuceLink> live_session(const std::string& key) {
    std::lock_guard<std::mutex> lock(registry_mutex());
    const auto it = registry().find(key);
    if (it == registry().end()) return nullptr;
    auto existing = it->second.session.lock();
    return existing && existing->link_alive() ? existing : nullptr;
}

PrimaLuceFocuserStatus parse_motor_status(const json::Value& position, const json::Value& status) {
    const auto steps = position.as_number();
    if (!steps || std::fabs(*steps) > 2147483647.0) {
        throw AlpacaException("PrimaLuceLab focuser reported no usable position", AlpacaError::DriverException);
    }
    PrimaLuceFocuserStatus s;
    s.position = static_cast<std::int32_t>(std::lround(*steps));
    s.moving = status_moving(status);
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
    // registry_mutex(); the open takes the serial-port registry's own lock inside, under neither of these.
    std::shared_ptr<std::mutex> open_mutex;
    {
        std::lock_guard<std::mutex> lock(registry_mutex());
        auto& slot = registry()[key];
        if (auto existing = slot.session.lock(); existing && existing->link_alive()) return existing;
        open_mutex = slot.open_mutex;
    }
    std::lock_guard<std::mutex> open_lock(*open_mutex);
    if (auto existing = live_session(key)) return existing;  // opened while this call waited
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

bool PrimaLuceLink::link_alive() const noexcept { return impl_->link_alive(); }

std::string PrimaLuceLink::link_fault() const { return impl_->link_fault(); }

bool PrimaLuceLink::lose_link_if(const std::function<bool()>& stale, const std::string& reason) {
    return impl_->lose_link_if(stale, reason);
}

PrimaLuceFocuserStatus PrimaLuceLink::focuser_status() {
    auto [position, status] = impl_->get_pair("MOT1", "ABS_POS_STEP", "STATUS");
    return parse_motor_status(position, status);
}

std::int32_t PrimaLuceLink::focuser_max_position() {
    const auto v = impl_->get("MOT1", "CAL_MAXPOS").as_number();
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
            if (const auto ext = impl_->get("", "EXT_T").as_number(); ext && *ext > -120.0) return ext;
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected) throw;
        }
        external_probe_skips_.store(9);
    }
    try {
        if (const auto motor = impl_->get("MOT1", "NTC_T").as_number(); motor && *motor > -120.0) return motor;
    } catch (const AlpacaException& e) {
        if (e.error_code() == AlpacaError::NotConnected) throw;
    }
    return std::nullopt;
}

PrimaLuceAck PrimaLuceLink::focuser_goto(std::int32_t position) {
    const std::string step = std::to_string(position < 0 ? 0 : position);
    const std::string move_abs = "{\"MOVE_ABS\":{\"STEP\":" + step + "}}";
    if (move_abs_.load()) return impl_->command("cmd", "MOT1", move_abs);
    const PrimaLuceAck ack = impl_->command("cmd", "MOT1", "{\"GOTO\":" + step + "}");
    if (ack != PrimaLuceAck::Refused) return ack;
    // The vendor driver 3.7 moves every model with GOTO; INDI moves the ESATTO with MOVE_ABS. A unit that refuses
    // GOTO gets MOVE_ABS once, and for the rest of the session when it takes it.
    // TODO(primalucelab): drop the fallback once the rig shows which command each firmware takes.
    const PrimaLuceAck fallback = impl_->command("cmd", "MOT1", move_abs);
    if (fallback == PrimaLuceAck::Accepted && !move_abs_.exchange(true)) {
        ALPACA_LOG_WARN(kLog, info_.modname + " refused GOTO and took MOVE_ABS; using MOVE_ABS from now on");
    }
    return fallback;
}

PrimaLuceAck PrimaLuceLink::focuser_stop() { return impl_->command("cmd", "MOT1", "{\"MOT_STOP\":\"\"}"); }

bool PrimaLuceLink::arco_enabled() {
    const auto v = impl_->get("", "ARCO").as_number();
    return v && *v == 1.0;
}

std::string PrimaLuceLink::arco_serial() {
    try {
        if (const auto sn = impl_->get("", "ARCO_SN").as_text()) return *sn;
    } catch (const AlpacaException& e) {
        if (e.error_code() == AlpacaError::NotConnected) throw;
    }
    return {};
}

PrimaLuceRotatorStatus PrimaLuceLink::rotator_status() {
    auto [position, status] = impl_->get_pair("MOT2", "POSITION_DEG", "STATUS");
    const auto deg = position.as_number();
    if (!deg || std::fabs(*deg) > 720.0) {
        throw AlpacaException("ARCO reported no usable position", AlpacaError::DriverException);
    }
    PrimaLuceRotatorStatus s;
    s.device_degrees = *deg;
    s.moving = status_moving(status);
    return s;
}

PrimaLuceAck PrimaLuceLink::rotator_move(double device_degrees) {
    const double d = std::clamp(device_degrees, -180.0, 180.0);
    return impl_->command("cmd", "MOT2", "{\"MOVE_ABS\":{\"DEG\":" + number_text(d) + "}}");
}

PrimaLuceAck PrimaLuceLink::rotator_stop() { return impl_->command("cmd", "MOT2", "{\"MOT_STOP\":\"\"}"); }

void reset_primalucelab_link_registry_for_testing() {
    std::lock_guard<std::mutex> lock(registry_mutex());
    registry().clear();
}

}  // namespace alpacacore::vendor::primalucelab
