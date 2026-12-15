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

#include "primalucelab_unit.h"

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "primalucelab_json.h"

namespace alpacacore::vendor::primalucelab::detail {

namespace {

constexpr const char* kLog = "PrimaLuceLab";
constexpr int kHandshakeRetries = 3;

bool is_name_separator(char c) { return c == ' ' || c == '_' || c == '-'; }

// Takes its result by value: a local string's cleanup on the closing brace is a line only an exception runs
// (testing.instructions.md, SDK seams).
std::string compact_upper(std::string s) {
    s.erase(std::remove_if(s.begin(), s.end(), is_name_separator), s.end());
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

}  // namespace

bool modname_contains(std::string_view modname, std::string_view token) {
    return compact_upper(std::string(modname)).find(token) != std::string::npos;
}

bool probe_unit_port(const std::string& port_path, const char* owner, bool (*is_model)(std::string_view),
                     std::string& modname) {
    const auto name = probe_modname(port_path, owner);
    if (!name || !is_model(*name)) return false;
    modname = *name;
    return true;
}

PrimaLuceConnectionConfig unit_port_by_index(const TransportNames& names, const std::vector<PrimaLucePortInfo>& ports,
                                             int index) {
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message(names.device), AlpacaError::NotConnected);
    }
    if (index < 0 || index >= static_cast<int>(ports.size())) {
        throw AlpacaException(std::string(names.noun) + " index " + std::to_string(index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::InvalidValue);
    }
    PrimaLuceConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(index)].port_path;
    ALPACA_LOG_INFO(kLog, std::string("Auto-detected ") + names.noun + " at " + config.serial_port);
    return config;
}

std::shared_ptr<Transport> UnitLink::require() const {
    auto t = transport_.load();
    if (!t) throw AlpacaException(std::string(names_.device) + " not connected", AlpacaError::NotConnected);
    return t;
}

PrimaLuceUnitInfo UnitLink::connect(const PrimaLuceConnectionConfig& config,
                                    const std::function<void(Transport&)>& read_mandatory) {
    disconnect();
    const std::string device = names_.device;
    const std::string noun = names_.noun;
    const std::string& port = config.serial_port;
    if (port.empty()) {
        throw AlpacaException(device + ": no serial port to open. Set portPath, or use connectionType 'auto'.",
                              AlpacaError::NotConnected);
    }
    auto t = std::make_shared<Transport>(names_);
    t->open(port);
    PrimaLuceUnitInfo info;
    bool answered = false;
    for (int attempt = 0; attempt < kHandshakeRetries && !answered; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 500));
        try {
            if (const auto text = t->get("", "MODNAME", kHandshakeReadTimeoutMs).as_text()) {
                info.modname = *text;
                answered = true;
            }
        } catch (const AlpacaException& e) {
            if (!t->port_open()) throw;  // the port went away during the handshake
            std::string message = noun + " handshake attempt ";
            message += std::to_string(attempt + 1);
            message += " on ";
            message += port;
            message += " failed: ";
            message += e.what();
            ALPACA_LOG_WARN(kLog, message);
        }
    }
    if (!answered) {
        throw AlpacaException("No " + device + " answered on " + port + " (no MODNAME reply after " +
                                  std::to_string(kHandshakeRetries) + " attempts). Check the USB cable and that the " +
                                  noun + " has 12 V power.",
                              AlpacaError::NotConnected);
    }
    if (!is_model_(info.modname)) {
        throw AlpacaException("The device on " + port + " reports model \"" + info.modname +
                                  "\", which this driver does not drive (" + noun + " only).",
                              AlpacaError::NotConnected);
    }
    if (read_mandatory) read_mandatory(*t);
    // Identity only: no firmware floor is known for the ALTO or the GIOTTO (PrimaLuceLab's own driver for them was
    // not read, so any floor it holds is unknown), so neither read refuses a unit.
    info.firmware = optional_text(*t, "SWVERS", "SWAPP");
    info.serial = optional_text(*t, "SN", nullptr);
    t->mark_opened();
    transport_.store(t);
    ALPACA_LOG_INFO(kLog, noun + " link open on " + port + ": " + info.modname +
                              (info.firmware.empty() ? std::string() : ", firmware " + info.firmware) +
                              (info.serial.empty() ? std::string() : ", SN " + info.serial));
    return info;
}

// The text at @p key, or at its @p member when one is named: a read for the Name and the web UI only, so a unit that
// refuses or ignores it still connects.
std::string UnitLink::optional_text(Transport& t, const char* key, const char* member) const {
    try {
        const json::Value value = t.get("", key);
        const json::Value* v = member ? value.find(member) : &value;
        if (const auto text = v ? v->as_text() : std::nullopt) return *text;
    } catch (const AlpacaException& e) {
        if (!t.port_open()) throw;
        ALPACA_LOG_DEBUG(kLog, std::string(names_.noun) + " " + key + " not read: " + e.what());
    }
    return {};
}

}  // namespace alpacacore::vendor::primalucelab::detail
