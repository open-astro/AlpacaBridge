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
#include <alpacacore/vendor/primalucelab/primalucelab_alto_link.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "primalucelab_json.h"
#include "primalucelab_transport.h"

namespace alpacacore::vendor::primalucelab {

namespace {

// Its own owner name (decision 0017 rule 4): the ALTO is another kind of device to the serial-port registry than the
// focuser, so the focuser's scan skips a connected ALTO's port instead of counting it as its ARCO's sibling.
constexpr const char* kAltoOwner = "PrimaLuceLab ALTO";
constexpr detail::TransportNames kAltoNames{kAltoOwner, "PrimaLuceLab ALTO", "ALTO"};
constexpr const char* kLog = "PrimaLuceLab";
constexpr int kHandshakeRetries = 3;

std::string compact_upper(std::string_view s) {
    std::string out;
    for (const char c : s) {
        if (c == ' ' || c == '_' || c == '-') continue;
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return out;
}

std::shared_ptr<detail::Transport> require(const std::shared_ptr<detail::Transport>& t) {
    if (!t) throw AlpacaException("PrimaLuceLab ALTO not connected", AlpacaError::NotConnected);
    return t;
}

}  // namespace

bool primalucelab_is_alto(std::string_view modname) {
    // INDI's ALTO driver reads MODNAME only to log it; the models are ALTO-1, ALTO-2, ALTO-3 and ALTO-3L (manual).
    // TODO(primalucelab): confirm the ALTO's exact MODNAME on the rig.
    return compact_upper(modname).find("ALTO") != std::string::npos;
}

const std::vector<std::string>& primalucelab_alto_usb_tokens() {
    // TODO(primalucelab): confirm the ALTO's USB descriptor on the rig (the manual names a "Silicon Labs CP210x USB to
    // UART Bridge", a CP2102N).
    static const std::vector<std::string> tokens{"10c4",      "CP210",     "Silicon_Labs", "Silicon Labs",
                                                 "PrimaLuce", "Primaluca", "ALTO"};
    return tokens;
}

bool probe_primalucelab_alto_port(const std::string& port_path, std::string& modname) {
    const auto name = detail::probe_modname(port_path, kAltoOwner);
    if (!name || !primalucelab_is_alto(*name)) return false;
    modname = *name;
    return true;
}

std::vector<PrimaLucePortInfo> enumerate_primalucelab_alto_ports(const catalog::AttachedDeviceRoots& roots) {
    return detail::scan_ports(roots, {kAltoOwner, &primalucelab_alto_usb_tokens(),
                                      [](const util::UsbTtyDescriptor& descriptor) {
                                          return util::usb_tty_descriptor_matches(descriptor,
                                                                                  primalucelab_alto_usb_tokens());
                                      },
                                      "a PrimaLuceLab ALTO",
                                      [](const std::string& port, std::string& modname) {
                                          return probe_primalucelab_alto_port(port, modname);
                                      }});
}

class AltoLink::Impl {
public:
    AltoInfo connect(const PrimaLuceConnectionConfig& config) {
        disconnect();
        if (config.serial_port.empty()) {
            throw AlpacaException("PrimaLuceLab ALTO: no serial port to open. Set portPath, or use connectionType "
                                  "'auto'.",
                                  AlpacaError::NotConnected);
        }
        auto t = std::make_shared<detail::Transport>(kAltoNames);
        const std::string& port = config.serial_port;
        t->open(port);
        AltoInfo info;
        bool answered = false;
        for (int attempt = 0; attempt < kHandshakeRetries && !answered; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 500));
            try {
                if (const auto text = t->get("", "MODNAME", detail::kHandshakeReadTimeoutMs).as_text()) {
                    info.modname = *text;
                    answered = true;
                }
            } catch (const AlpacaException& e) {
                if (!t->port_open()) throw;  // the port went away during the handshake
                ALPACA_LOG_WARN(kLog, "ALTO handshake attempt " + std::to_string(attempt + 1) + " on " + port +
                                          " failed: " + e.what());
            }
        }
        if (!answered) {
            throw AlpacaException("No PrimaLuceLab ALTO answered on " + port + " (no MODNAME reply after " +
                                      std::to_string(kHandshakeRetries) +
                                      " attempts). Check the USB cable and that the ALTO has 12 V power.",
                                  AlpacaError::NotConnected);
        }
        if (!primalucelab_is_alto(info.modname)) {
            throw AlpacaException("The device on " + port + " reports model \"" + info.modname +
                                      "\", which this driver does not drive (ALTO only).",
                                  AlpacaError::NotConnected);
        }
        // Identity only: no firmware floor is known for the ALTO, so neither read refuses a unit.
        // TODO(primalucelab): PrimaLuceLab's CoverCalibrator driver may hold an ALTO firmware floor; none is applied.
        info.firmware = optional_text(*t, [](const json::Value& v) {
            const json::Value* app = v.find("SWAPP");
            return app ? app->as_text() : std::nullopt;
        }, "SWVERS");
        info.serial = optional_text(*t, [](const json::Value& v) { return v.as_text(); }, "SN");
        t->mark_opened();
        transport_.store(t);
        ALPACA_LOG_INFO(kLog, "ALTO link open on " + port + ": " + info.modname +
                                  (info.firmware.empty() ? std::string() : ", firmware " + info.firmware) +
                                  (info.serial.empty() ? std::string() : ", SN " + info.serial));
        return info;
    }

    void disconnect() { transport_.store(nullptr); }  // the port closes when the last exchange in flight lets go

    bool link_alive() const noexcept {
        const auto t = transport_.load();
        return !t || t->link_alive();
    }

    std::string link_fault() const {
        const auto t = transport_.load();
        return t ? t->link_fault() : std::string();
    }

    bool lose_link_if(const std::function<bool()>& stale, const std::string& reason) {
        const auto t = transport_.load();
        return t && t->lose_link_if(stale, reason);
    }

    AltoStatus status() {
        const auto t = require(transport_.load());
        auto [position, status] = t->get_pair("MOT1", "POSITION", "STATUS");
        const auto p = position.as_number();
        // INDI reads POSITION as 0..100; a value far outside that is not a position.
        if (!p || *p < -1000.0 || *p > 1000.0) {
            throw AlpacaException("PrimaLuceLab ALTO reported no usable position", AlpacaError::DriverException);
        }
        AltoStatus s;
        s.position = static_cast<int>(std::lround(*p));
        s.moving = detail::motor_status_moving(status);
        return s;
    }

    PrimaLuceAck move_to(int position) {
        const auto t = require(transport_.load());
        const int p = std::clamp(position, kAltoClosedPosition, kAltoOpenPosition);
        return t->command("set", "MOT1", "{\"POSITION\":" + std::to_string(p) + "}");
    }

    PrimaLuceAck stop() {
        const auto t = require(transport_.load());
        return t->command("cmd", "MOT1", "{\"MOT_STOP\":\"\"}");
    }

private:
    // A read for the Name and the web UI only: a unit that refuses or ignores it still connects.
    template <typename Pick>
    static std::string optional_text(detail::Transport& t, Pick pick, const char* key) {
        try {
            if (const auto text = pick(t.get("", key))) return *text;
        } catch (const AlpacaException& e) {
            if (!t.port_open()) throw;
            ALPACA_LOG_DEBUG(kLog, std::string("ALTO ") + key + " not read: " + e.what());
        }
        return {};
    }

    std::atomic<std::shared_ptr<detail::Transport>> transport_;
};

AltoLink::AltoLink() : impl_(std::make_unique<Impl>()) {}

AltoLink::~AltoLink() = default;

AltoInfo AltoLink::connect(const PrimaLuceConnectionConfig& config) { return impl_->connect(config); }

void AltoLink::disconnect() { impl_->disconnect(); }

bool AltoLink::link_alive() const noexcept { return impl_->link_alive(); }

std::string AltoLink::link_fault() const { return impl_->link_fault(); }

bool AltoLink::lose_link_if(const std::function<bool()>& stale, const std::string& reason) {
    return impl_->lose_link_if(stale, reason);
}

AltoStatus AltoLink::status() { return impl_->status(); }

PrimaLuceAck AltoLink::move_to(int position) { return impl_->move_to(position); }

PrimaLuceAck AltoLink::stop() { return impl_->stop(); }

}  // namespace alpacacore::vendor::primalucelab
