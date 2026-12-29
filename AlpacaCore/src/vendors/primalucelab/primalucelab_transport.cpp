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

#include "primalucelab_transport.h"

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <errno.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace alpacacore::vendor::primalucelab::detail {

namespace {

// A reply line; the vendor driver's replies are well under this.
constexpr std::size_t kMaxReplyLen = 4096;
// A get's first wait: replies take 26-47 ms (ESATTO 2" LP and ESATTO 2, fork rig), so a get unanswered this long was
// lost on the wire and is asked again rather than waited out (ESATTO 2, 2026-12-06: one status get during a move was
// never answered; the gets either side came back in under 50 ms).
constexpr int kGetFirstTryMs = 400;

constexpr const char* kLog = "PrimaLuceLab";

#ifndef _WIN32
void configure_line(struct termios& tty) { util::make_raw_8n1(tty, B115200); }
#endif

std::string upper(std::string_view s) {
    std::string out(s);
    for (auto& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

// Some member @p asked names is in @p got, under the same path while both sides are objects ({"MOT1":{"GOTO":5}}
// answered by {"MOT1":{"GOTO":"done"}}; {"MOVE_ABS":{"STEP":5}} by {"MOVE_ABS":"done"}). One key of a two-key get
// counts: a unit that answers only the first is answering this request (get_pair() falls back on it). A reply may
// also leave out a level the request has: the ARCO answers {"MOT2":{"MOVE_ABS":{"DEG":5}}} with {"MOT2":{"DEG":
// "done"}} (fork rig 2026-12-12, #3598), so a key named only inside an asked object still counts.
bool names_match(const json::Value& asked, const json::Value& got) {
    for (const auto& [key, value] : asked.members()) {
        const json::Value* g = got.find(key);
        if (!g) {
            if (value.is_object() && !value.members().empty() && names_match(value, got)) return true;
            continue;
        }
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

#ifndef _WIN32
// One request and its reply line on an open fd, with no link bookkeeping: the probe's exchange. The connected
// transport has its own (Io::exchange_or_silence_locked), which also judges a lost link.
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
#endif

std::optional<std::string> modname_of(const std::string& reply) {
    const auto doc = json::parse(reply);
    if (!doc) return std::nullopt;
    const json::Value* res = doc->find("res");
    const json::Value* get = res ? res->find("get") : nullptr;
    const json::Value* name = get ? get->find("MODNAME") : nullptr;
    if (!name) return std::nullopt;
    return name->as_text();
}

bool raw_port_looks_like_candidate(const std::string& port_path, const std::filesystem::path& tty_class,
                                   const std::function<bool(const util::UsbTtyDescriptor&)>& matches) {
    auto descriptor = util::read_raw_tty_usb_descriptor(port_path, tty_class);
    if (!descriptor) return false;
    return matches(*descriptor);
}

}  // namespace

std::string request(std::string_view verb, std::string_view node, const std::string& inner) {
    std::string body = node.empty() ? inner : "{" + json::quote(node) + ":" + inner + "}";
    return "{\"req\":{" + json::quote(verb) + ":" + body + "}}";
}

// MST is the motor state; anything but "stop" is a moving (or braking) motor. INDI: the ESATTO (firmware 3.05.28)
// reads BUSY 0 while MST is still "dec", and the SESTO SENSO 3 the same during encoder-feedback transitions.
bool motor_status_moving(const json::Value& status) {
    if (!status.is_object()) return false;
    if (const auto* busy = status.find("BUSY")) {
        if (const auto v = busy->as_number(); v && *v == 1.0) return true;
    }
    if (const auto* mst = status.find("MST")) {
        if (const auto text = mst->as_text(); text && !text->empty() && upper(*text) != "STOP") return true;
    }
    return false;
}

std::string get_inner(std::string_view key) { return "{" + json::quote(key) + ":\"\"}"; }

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

std::optional<std::string> probe_modname(const std::string& port_path, const char* owner) {
#ifndef _WIN32
    std::string error;
    util::SerialLink link =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, owner, configure_line, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kLog, "Probe skipped " + port_path + ": " + error);
        return std::nullopt;
    }
    for (int attempt = 0; attempt < 2; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 500));
        const auto reply = probe_exchange(link.fd(), request("get", "", get_inner("MODNAME")), kHandshakeReadTimeoutMs);
        if (!reply) continue;
        if (auto name = modname_of(*reply)) return name;
    }
#else
    (void)port_path;
    (void)owner;
#endif
    return std::nullopt;
}

std::vector<PrimaLucePortInfo> scan_ports(const catalog::AttachedDeviceRoots& roots, const ScanSpec& spec) {
    std::vector<PrimaLucePortInfo> results;
    std::set<std::string> seen;
    struct Candidate {
        std::string path;
        std::string name;
        bool sibling = false;  // a connected link of this owner holds it: count it, never open it
    };
    std::vector<Candidate> candidates;
    auto add_candidate = [&candidates, &spec](const std::string& path, const std::string& name) {
        switch (util::serial_candidate_use(path, spec.owner)) {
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
    const auto& tokens = *spec.tokens;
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
            if (!raw_port_looks_like_candidate(resolved, roots.tty_class, spec.raw_node_matches)) continue;
            seen.insert(resolved);
            add_candidate(resolved, "");
        }
    }

    // Probe concurrently (issue #218): a port that is not the product looked for costs the whole handshake wait.
    std::vector<std::string> names(candidates.size());
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].sibling) continue;
        ALPACA_LOG_INFO(kLog, "Probing " + candidates[i].path + " for " + spec.what + "...");
        workers.emplace_back([&, i] { found[i] = spec.probe(candidates[i].path, names[i]) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) {
            ALPACA_LOG_INFO(kLog,
                            "Counted " + c.path + " without probing: a connected " + spec.owner + " link holds it");
            results.push_back({c.path, c.name, ""});
            continue;
        }
        if (!found[i]) continue;
        ALPACA_LOG_INFO(kLog, "Found " + names[i] + " on " + c.path);
        results.push_back({c.path, c.name, names[i]});
    }
    return results;
}

class Transport::Io {
public:
    explicit Io(const TransportNames& names) : names_(names) {}

    ~Io() {
        std::lock_guard<std::mutex> lock(io_mutex_);
        close_locked();
    }

    void open(const std::string& port) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        port_ = port;
#ifndef _WIN32
        std::string error;
        link_ = util::SerialLink::open(port, util::SerialClaimKind::Link, names_.owner, configure_line, &error);
        if (!link_) throw AlpacaException(error, AlpacaError::NotConnected);
        tcflush(link_.fd(), TCIOFLUSH);
#else
        throw AlpacaException("The PrimaLuceLab driver is Linux-only", AlpacaError::DriverException);
#endif
    }

    void mark_opened() {
        std::lock_guard<std::mutex> lock(io_mutex_);
#ifndef _WIN32
        link_.clear_loss();  // a hangup the handshake retries absorbed is not a loss
        // The text note_unplugged() latches, allocated here so that latch allocates nothing.
        unplugged_fault_ = util::serial_link_unplugged_text();
#endif
        opened_.store(true);
    }

    bool port_open() {
        std::lock_guard<std::mutex> lock(io_mutex_);
        return link_open_locked();
    }

    bool link_alive() const noexcept { return !lost_.load(); }

    // Decision 0009 point 2a (issue #3481): a request/response unit with no exchange under way fails nothing when its
    // cable is pulled, so link_alive() stayed true until the next command. util::SerialLink stat()s the node it
    // opened, with no I/O on the fd; for the one call that latched, the link is lost here as an exchange's hangup
    // loses it. Never waits on the I/O lock (decision 0016): when an exchange holds it, the next call that finds the
    // lock free releases the port, so an exchange that ended without touching the dead fd leaves no port held.
    void note_unplugged() noexcept {
#ifndef _WIN32
        if (release_pending_.load()) (void)release_lost_port();
        if (!opened_.load() || lost_.load()) return;
        if (!link_.note_unplugged()) return;
        try {
            // The SerialLink latch reports a node once, so this runs once: the text mark_opened() set aside moves in,
            // and the latch allocates nothing. SerialLink keeps an errno text that note_error() stored just before
            // its lost() flag, so when an exchange's hangup and this check race, this text can win over the errno one.
            if (!latch_loss(std::move(unplugged_fault_))) return;  // an exchange's loss got there first and logged it
            release_pending_.store(true);
            if (!release_lost_port()) {
                ALPACA_LOG_ERROR(kLog,
                                 "Link lost: " + util::serial_link_unplugged_text() + " (port released when free)");
                return;
            }
            ALPACA_LOG_ERROR(kLog,
                             "Link lost on " + port_ + ": " + util::serial_link_unplugged_text() + " (port released)");
        } catch (...) {
            // A log line that threw finds the loss latched and the release done or pending already, so these stores
            // repeat it. They matter for a throw before the latch (a fault_mutex_ lock that failed, which no test can
            // cause): link_alive() must read false, and the next call that finds the I/O lock free releases the port.
            lost_.store(true);
            release_pending_.store(true);
        }
#endif
    }

    std::string link_fault() const {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return fault_;
    }

    bool lose_link_if(const std::function<bool()>& stale, const std::string& reason) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (lost_.load()) return true;
        if (!opened_.load() || !stale()) return false;
        if (latch_loss(reason)) ALPACA_LOG_ERROR(kLog, "Link lost on " + port_ + ": " + reason + " (port released)");
        close_locked();
        return true;
    }

    json::Value get(std::string_view node, std::string_view key, int timeout_ms) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_open_locked();
        return get_locked(node, key, timeout_ms);
    }

    std::pair<json::Value, json::Value> get_pair(std::string_view node, std::string_view a, std::string_view b) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_open_locked();
        int& mode = combined_.try_emplace(std::string(node), -1).first->second;  // -1 unknown, 0 no, 1 yes
        if (mode != 0) {
            const std::string inner = "{" + json::quote(a) + ":\"\"," + json::quote(b) + ":\"\"}";
            const std::string req = request("get", node, inner);
            std::optional<std::string> reply;
            try {
                reply = exchange_get_locked(req, kReplyTimeoutMs);
            } catch (const AlpacaException& e) {
                if (e.error_code() == AlpacaError::NotConnected || mode == 1) throw;
                reply.reset();  // a unit that ignores a two-key get: ask one key at a time from now on
            }
            if (reply) {
                const auto doc = json::parse(*reply);
                const json::Value* res = doc ? doc->find("res") : nullptr;
                const json::Value* get = res ? res->find("get") : nullptr;
                const json::Value* scope = get && !node.empty() ? get->find(node) : get;  // as get_locked()
                const json::Value* va = scope ? scope->find(a) : nullptr;
                const json::Value* vb = scope ? scope->find(b) : nullptr;
                if (va && vb) {
                    if (mode != 1) {
                        mode = 1;
                        ALPACA_LOG_INFO(kLog, scope_name(node) + " status reads one request a frame");
                    }
                    return {*va, *vb};
                }
                if (mode == 1) {
                    throw AlpacaException(std::string(names_.device) + " did not report " + std::string(a) + " and " +
                                              std::string(b) + ": unexpected reply " + *reply,
                                          AlpacaError::DriverException);
                }
            }
            mode = 0;
            ALPACA_LOG_INFO(kLog, scope_name(node) + " status reads one request a key");
        }
        json::Value first = get_locked(node, a, kReplyTimeoutMs);
        json::Value second = get_locked(node, b, kReplyTimeoutMs);
        return {std::move(first), std::move(second)};
    }

    PrimaLuceAck command(std::string_view verb, std::string_view node, const std::string& inner,
                         const std::function<void()>& before_send) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_open_locked();
        if (before_send) before_send();
        const std::string req = request(verb, node, inner);
        std::optional<std::string> reply;
        try {
            reply = exchange_locked(req, kReplyTimeoutMs);
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected) throw;
            ALPACA_LOG_DEBUG(kLog, std::string("No answer to ") + req + ": " + e.what());
            // The only answer to this verb named another key, so it was skipped as late: it may be this command's own.
            const bool unclear = skipped_.find(json::quote(verb)) != std::string::npos;
            return unclear ? PrimaLuceAck::Unclear : PrimaLuceAck::Silent;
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
            // An ERROR above the node, or in a line that is not a "res", is a refusal as well. One under another verb
            // is a late answer to an earlier request.
            const json::Value* above = verb_v ? verb_v : res;
            const bool refused = above ? above->find("ERROR") != nullptr : reply->find("ERROR") != std::string::npos;
            return refused ? PrimaLuceAck::Refused : PrimaLuceAck::Unclear;
        }
        if (scope->find_deep("ERROR")) {
            ALPACA_LOG_WARN(kLog, "Refused " + req + ": " + *reply);
            return PrimaLuceAck::Refused;
        }
        if (scope->contains_string("done")) return PrimaLuceAck::Accepted;
        ALPACA_LOG_WARN(kLog, "No \"done\" in the answer to " + req + ": " + *reply);
        return PrimaLuceAck::Unclear;
    }

    std::string exchange(const std::string& req, int timeout_ms) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        ensure_open_locked();
        return exchange_locked(req, timeout_ms);
    }

private:
    bool link_open_locked() const {
#ifndef _WIN32
        return static_cast<bool>(link_);
#else
        return false;
#endif
    }

    // A link note_unplugged() lost while an exchange held the I/O lock is released here too, should the next exchange
    // come before a getter finds the lock free (issue #3481). close_locked() is a no-op on a closed port.
    void ensure_open_locked() {
        if (lost_.load() || !link_open_locked()) {
            close_locked();
            throw AlpacaException(
                std::string("PrimaLuceLab link lost; Connect again once the ") + names_.noun + " is back",
                AlpacaError::NotConnected);
        }
    }

    void close_locked() {
#ifndef _WIN32
        link_.close();  // releases TIOCEXCL and the registry claim; a no-op once closed
#endif
    }

    // A loss note_unplugged() latched is released by the first call that finds the I/O lock free (issue #3481). Only
    // try-locks it: never called with it held. True once the port is released (a no-op if an exchange already did).
    bool release_lost_port() noexcept {
        std::unique_lock<std::mutex> lock(io_mutex_, std::try_to_lock);
        if (!lock.owns_lock()) return false;
        if (lost_.load()) close_locked();
        release_pending_.store(false);
        return true;
    }

    // Latch the loss with @p reason; true only for the call that set it. The check and the set are one step under
    // fault_mutex_, so a getter's node check and an exchange's hangup never both latch and log (issue #3481).
    bool latch_loss(std::string reason) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (lost_.load()) return false;
        fault_ = std::move(reason);
        lost_.store(true);
        return true;
    }

    // The port is gone: decision 0009 rule 2 loses the link at once (for every device on it). During the handshake
    // nothing is latched: the link is never published and its port closes as it unwinds.
    [[noreturn]] void fail_link_locked(const std::string& reason) {
        if (opened_.load() && latch_loss(reason)) {
            ALPACA_LOG_ERROR(kLog, "Link lost on " + port_ + ": " + reason + " (port released)");
        }
        close_locked();
        throw AlpacaException(reason, AlpacaError::NotConnected);
    }

    // Flush stale input, send the request and CRLF, and read reply lines until one is not a firmware warning
    // (ERR:) and not empty. Markers the vendor driver strips are stripped. Throws DriverException on silence.
    std::string exchange_locked(const std::string& req, int timeout_ms) {
        if (auto reply = exchange_or_silence_locked(req, timeout_ms)) return std::move(*reply);
        throw NoReply(std::string(names_.device) + " did not answer " + req, AlpacaError::DriverException);
    }

    // One exchange; no reply by the deadline is std::nullopt, every other failure throws as exchange_locked() does.
    std::optional<std::string> exchange_or_silence_locked(const std::string& req, int timeout_ms) {
        ALPACA_LOG_TRACE(kLog, "Request: " + req);
        skipped_.clear();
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
                        skipped_ += text;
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

    // A node's name, or the device's noun for unit-wide keys (the GIOTTO's).
    std::string scope_name(std::string_view node) const { return node.empty() ? names_.noun : std::string(node); }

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
            throw AlpacaException(std::string(names_.device) + " refused " + req + ": " + reply,
                                  AlpacaError::DriverException);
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
            throw AlpacaException(std::string(names_.device) + " did not report " + std::string(key) + ": " + why,
                                  AlpacaError::DriverException);
        }
        return *value;
    }

    TransportNames names_;
    // The per-link I/O lock: every exchange, the open and the close run under it.
    std::mutex io_mutex_;
    std::string port_;
    // Set under io_mutex_ once mark_opened() has run; atomic so note_unplugged() reads it without that lock (#3481).
    std::atomic<bool> opened_{false};
    std::atomic<bool> lost_{false};
    // note_unplugged() latched a loss but found the I/O lock busy: the next call that finds it free releases (#3481).
    std::atomic<bool> release_pending_{false};
    std::string skipped_;                  // guarded by io_mutex_: the lines the last exchange skipped as late
    std::map<std::string, int> combined_;  // get_pair() per node, guarded by io_mutex_: -1 untried, 0 no, 1 yes
    mutable std::mutex fault_mutex_;       // leaf: the loss reason and its latch, never held across an exchange
    std::string fault_;
#ifndef _WIN32
    // util::serial_link_unplugged_text(), set by mark_opened() under io_mutex_ before opened_; note_unplugged() moves
    // it into fault_ after reading opened_, on the one call the SerialLink latch lets through (#3481).
    std::string unplugged_fault_;
    util::SerialLink link_;
#endif
};

Transport::Transport(TransportNames names) : names_(names), io_(std::make_unique<Io>(names_)) {}

Transport::~Transport() = default;

void Transport::open(const std::string& port) {
    port_ = port;
    io_->open(port);
}

void Transport::mark_opened() { io_->mark_opened(); }

bool Transport::port_open() const { return io_->port_open(); }

bool Transport::link_alive() const noexcept { return io_->link_alive(); }

void Transport::note_unplugged() noexcept { io_->note_unplugged(); }

std::string Transport::link_fault() const { return io_->link_fault(); }

bool Transport::lose_link_if(const std::function<bool()>& stale, const std::string& reason) {
    return io_->lose_link_if(stale, reason);
}

json::Value Transport::get(std::string_view node, std::string_view key, int timeout_ms) {
    return io_->get(node, key, timeout_ms);
}

std::pair<json::Value, json::Value> Transport::get_pair(std::string_view node, std::string_view a, std::string_view b) {
    return io_->get_pair(node, a, b);
}

PrimaLuceAck Transport::command(std::string_view verb, std::string_view node, const std::string& inner,
                                const std::function<void()>& before_send) {
    return io_->command(verb, node, inner, before_send);
}

std::string Transport::exchange(const std::string& req, int timeout_ms) { return io_->exchange(req, timeout_ms); }

}  // namespace alpacacore::vendor::primalucelab::detail
