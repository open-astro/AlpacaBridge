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

#include <alpacacore/vendor/primalucelab/primalucelab_ecco_protocol_wrapper.h>

#include <cctype>
#include <chrono>
#include <filesystem>
#include <map>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#ifndef _WIN32
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_read.h>
#include <errno.h>
#include <termios.h>
#endif

namespace alpacacore::vendor::primalucelab {

namespace {

constexpr const char* kReadAll = "#GW!\r";
// The vendor driver's read timeout is 1000 ms.
constexpr int kReplyTimeoutMs = 1000;
constexpr std::size_t kMaxReplyLen = 512;

// The last #GW! sent on each port, by any ECCO link or probe in the process, on the steady clock.
std::mutex g_last_read_mutex;
std::map<std::string, std::chrono::steady_clock::time_point> g_last_read;

std::string port_key(const std::string& port_path) {
    std::error_code ec;
    const auto resolved = std::filesystem::canonical(port_path, ec);
    return ec ? port_path : resolved.string();
}

#ifndef _WIN32
void note_wire_read(const std::string& port_path) {
    std::lock_guard<std::mutex> lock(g_last_read_mutex);
    g_last_read[port_key(port_path)] = std::chrono::steady_clock::now();
}

void configure_line(struct termios& tty) { util::make_raw_8n1(tty, B9600); }

std::string trim(std::string_view s) {
    std::size_t a = 0;
    std::size_t b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return std::string(s.substr(a, b - a));
}
#endif

}  // namespace

#ifndef _WIN32
util::SerialLink open_ecco_link(const std::string& port_path, util::SerialClaimKind kind, std::string* error) {
    util::SerialLink link = util::SerialLink::open(port_path, kind, kEccoSerialOwner, configure_line, error);
    if (link) tcflush(link.fd(), TCIOFLUSH);
    return link;
}

// Each exit returns a temporary: a named result at function scope gives gcc 13's coverage an exception-cleanup line
// on the closing brace that no test runs (the coverage ratchet counts it).
EccoExchange ecco_read_all(util::SerialLink& link, const std::string& port_path) {
    tcflush(link.fd(), TCIFLUSH);
    note_wire_read(port_path);
    if (!link.write_all(std::string(kReadAll))) {
        const int err = errno;
        return EccoExchange{std::nullopt, link.lost(), err};
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(kReplyTimeoutMs);
    for (;;) {  // read_until() ends at the deadline with Timeout
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Terminator;
        spec.terminators = "\r\n";
        spec.skip.clear();
        spec.max_len = kMaxReplyLen;
        const auto r = util::read_until(link, spec, deadline);
        if (r.outcome == util::ReadOutcome::LinkDead) return EccoExchange{std::nullopt, true, r.err};
        if (r.outcome != util::ReadOutcome::Terminator) return EccoExchange{};
        std::string text = trim(r.bytes);
        if (text.empty()) continue;  // the LF of a CRLF
        return EccoExchange{std::move(text), false, 0};
    }
}
#endif

void ecco_wait_read_spacing(const std::string& port_path) {
    std::chrono::steady_clock::time_point ready;
    {
        std::lock_guard<std::mutex> lock(g_last_read_mutex);
        const auto it = g_last_read.find(port_key(port_path));
        if (it == g_last_read.end()) return;
        ready = it->second + kEccoMinReadSpacing;
    }
    const auto now = std::chrono::steady_clock::now();
    if (ready > now) std::this_thread::sleep_for(ready - now);
}

}  // namespace alpacacore::vendor::primalucelab
