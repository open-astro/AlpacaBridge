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
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_link.h>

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
#include "primalucelab_scan.h"
#include "primalucelab_transport.h"

namespace alpacacore::vendor::primalucelab {

namespace {

// Its own owner name (decision 0017 rule 4): the GIOTTO is another kind of device to the serial-port registry than
// the focuser and the ALTO, so neither of their scans counts a connected GIOTTO's port as one of theirs.
constexpr const char* kGiottoOwner = "PrimaLuceLab GIOTTO";
constexpr detail::TransportNames kGiottoNames{kGiottoOwner, "PrimaLuceLab GIOTTO", "GIOTTO"};
constexpr const char* kLog = "PrimaLuceLab";
constexpr int kHandshakeRetries = 3;
// A level far above any panel's MAX_BRIGHTNESS is not a reading. INDI keeps the range in a uint16_t.
constexpr double kLargestLevel = 65535.0;
// First frames whose LIGHT_STATUS get has no reply before the unit counts as one that does not report it. One lost
// reply is asked again; a unit that never answers costs at most this many timeouts (about 1.4 s each).
constexpr int kLightStatusSilentFrames = 3;

bool is_name_separator(char c) { return c == ' ' || c == '_' || c == '-'; }

// Takes its result by value: a local string's cleanup on the closing brace is a line only an exception runs
// (testing.instructions.md, SDK seams).
std::string compact_upper(std::string s) {
    s.erase(std::remove_if(s.begin(), s.end(), is_name_separator), s.end());
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

std::shared_ptr<detail::Transport> require(const std::shared_ptr<detail::Transport>& t) {
    if (!t) throw AlpacaException("PrimaLuceLab GIOTTO not connected", AlpacaError::NotConnected);
    return t;
}

// A whole level in 0..kLargestLevel, or nullopt.
std::optional<int> level_of(const json::Value& v) {
    const auto n = v.as_number();
    if (!n || *n < 0.0 || *n > kLargestLevel) return std::nullopt;
    return static_cast<int>(std::lround(*n));
}

}  // namespace

bool primalucelab_is_giotto(std::string_view modname) {
    // INDI's GIOTTO driver reads no MODNAME at its handshake (MAX_BRIGHTNESS alone); the rig's unit behind the ALTO-1
    // answers "GIOTTO". An ALTO, whose MODNAME the ALTO driver takes, is refused here.
    return compact_upper(std::string(modname)).find("GIOTTO") != std::string::npos;
}

bool probe_primalucelab_giotto_port(const std::string& port_path, std::string& modname) {
    const auto name = detail::probe_modname(port_path, kGiottoOwner);
    if (!name || !primalucelab_is_giotto(*name)) return false;
    modname = *name;
    return true;
}

namespace {

// A named function, not a lambda: gcov counts a multi-line lambda's header as a line of its own. The GIOTTO's bridge
// is the ALTO's (a Silicon Labs CP2102N, 10c4:ea60, whose descriptor names no PrimaLuceLab product), so it filters on
// the ALTO's token list: the one list the catalog's CoverCalibrator USB identity reads. MODNAME decides.
bool giotto_raw_node_matches(const util::UsbTtyDescriptor& descriptor) {
    return util::usb_tty_descriptor_matches(descriptor, primalucelab_alto_usb_tokens());
}

}  // namespace

std::vector<PrimaLucePortInfo> enumerate_primalucelab_giotto_ports(const catalog::AttachedDeviceRoots& roots) {
    return detail::scan_primaluce_ports<PrimaLucePortInfo>(roots, kGiottoOwner, primalucelab_alto_usb_tokens(),
                                                           giotto_raw_node_matches, "a PrimaLuceLab GIOTTO",
                                                           probe_primalucelab_giotto_port);
}

class GiottoLink::Impl {
public:
    GiottoInfo connect(const PrimaLuceConnectionConfig& config) {
        disconnect();
        if (config.serial_port.empty()) {
            throw AlpacaException(
                "PrimaLuceLab GIOTTO: no serial port to open. Set portPath, or use connectionType "
                "'auto'.",
                AlpacaError::NotConnected);
        }
        auto t = std::make_shared<detail::Transport>(kGiottoNames);
        light_status_.store(-1);  // a new unit: its first frame finds out whether it reports LIGHT_STATUS
        light_status_silent_.store(0);
        const std::string& port = config.serial_port;
        t->open(port);
        GiottoInfo info;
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
                ALPACA_LOG_WARN(kLog, "GIOTTO handshake attempt " + std::to_string(attempt + 1) + " on " + port +
                                          " failed: " + e.what());
            }
        }
        if (!answered) {
            throw AlpacaException("No PrimaLuceLab GIOTTO answered on " + port + " (no MODNAME reply after " +
                                      std::to_string(kHandshakeRetries) +
                                      " attempts). Check the USB cable and that the GIOTTO has 12 V power.",
                                  AlpacaError::NotConnected);
        }
        if (!primalucelab_is_giotto(info.modname)) {
            throw AlpacaException("The device on " + port + " reports model \"" + info.modname +
                                      "\", which this driver does not drive (GIOTTO only).",
                                  AlpacaError::NotConnected);
        }
        info.max_brightness = read_max_brightness(*t, port);
        // Identity only: no firmware floor is known for the GIOTTO, so neither read refuses a unit.
        info.firmware = optional_text(
            *t,
            [](const json::Value& v) {
                const json::Value* app = v.find("SWAPP");
                return app ? app->as_text() : std::nullopt;
            },
            "SWVERS");
        info.serial = optional_text(*t, [](const json::Value& v) { return v.as_text(); }, "SN");
        t->mark_opened();
        transport_.store(t);
        ALPACA_LOG_INFO(kLog, "GIOTTO link open on " + port + ": " + info.modname +
                                  (info.firmware.empty() ? std::string() : ", firmware " + info.firmware) +
                                  (info.serial.empty() ? std::string() : ", SN " + info.serial) + ", brightness 0.." +
                                  std::to_string(info.max_brightness));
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

    GiottoStatus status() {
        const auto t = require(transport_.load());
        const auto [light_value, level_value] = t->get_pair("", "LIGHT", "BRIGHTNESS");
        const auto light = light_value.as_number();
        const auto level = level_of(level_value);
        if (!light || !level) {
            throw AlpacaException("PrimaLuceLab GIOTTO reported no usable LIGHT or BRIGHTNESS",
                                  AlpacaError::DriverException);
        }
        GiottoStatus s;
        s.light = *light == 1.0;  // INDI: LIGHT == 1 is on
        s.brightness = *level;
        s.fading = read_fading(*t);
        return s;
    }

    bool reports_fading() const noexcept { return light_status_.load() == 1; }

    PrimaLuceAck set_brightness(int brightness) {
        const auto t = require(transport_.load());
        return t->command("set", "", "{\"BRIGHTNESS\":" + std::to_string(brightness) + "}");
    }

    PrimaLuceAck set_light(bool on) {
        const auto t = require(transport_.load());
        return t->command("set", "", std::string("{\"LIGHT\":") + (on ? "1" : "0") + "}");
    }

private:
    // LIGHT_STATUS reads "off", "fading" or "lighting" on the rig's GIOTTO (firmware 1.03.09): "fading" for about
    // half a second after a light-on or a level change, never after a light-off. INDI reads no LIGHT_STATUS, so a
    // unit without it is driven as before, with no fade reported. Only an answer decides that: a refusal, a reply
    // without the key or one that is no text. Silence before the first answer (a lost line) is no fade this frame,
    // and the next frame asks again, up to kLightStatusSilentFrames frames: a unit that never answers is then driven
    // without it too.
    bool read_fading(detail::Transport& t) {
        const int mode = light_status_.load();  // -1 untried, 0 not reported, 1 reported
        if (mode == 0) return false;
        try {
            const auto text = t.get("", "LIGHT_STATUS").as_text();
            if (!text) {
                throw AlpacaException("PrimaLuceLab GIOTTO reported no usable LIGHT_STATUS",
                                      AlpacaError::DriverException);
            }
            if (mode != 1) {
                light_status_.store(1);
                ALPACA_LOG_INFO(kLog, "GIOTTO reports LIGHT_STATUS: fades are reported");
            }
            return *text == "fading";
        } catch (const detail::NoReply& e) {
            if (mode == 1) throw;
            if (light_status_silent_.fetch_add(1) + 1 < kLightStatusSilentFrames) {
                ALPACA_LOG_DEBUG(kLog, std::string("GIOTTO LIGHT_STATUS not answered (") + e.what() + "): asked again");
                return false;
            }
            light_status_.store(0);
            ALPACA_LOG_INFO(kLog, "GIOTTO did not answer LIGHT_STATUS in " + std::to_string(kLightStatusSilentFrames) +
                                      " frames: fades are not reported");
            return false;
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected || mode == 1) throw;
            light_status_.store(0);
            ALPACA_LOG_INFO(
                kLog, std::string("GIOTTO does not report LIGHT_STATUS (") + e.what() + "): fades are not reported");
            return false;
        }
    }

    // MAX_BRIGHTNESS is the range ASCOM's MaxBrightness reports: a unit without one is not driven (INDI's handshake
    // fails on it too).
    static int read_max_brightness(detail::Transport& t, const std::string& port) {
        std::optional<int> max;
        try {
            max = level_of(t.get("", "MAX_BRIGHTNESS"));
        } catch (const AlpacaException& e) {
            if (!t.port_open()) throw;
            throw AlpacaException(
                "The PrimaLuceLab GIOTTO on " + port + " did not report its MAX_BRIGHTNESS: " + e.what(),
                AlpacaError::NotConnected);
        }
        if (!max || *max < 1) {
            throw AlpacaException("The PrimaLuceLab GIOTTO on " + port + " reported no usable MAX_BRIGHTNESS",
                                  AlpacaError::NotConnected);
        }
        return *max;
    }

    // A read for the Name and the web UI only: a unit that refuses or ignores it still connects.
    template <typename Pick>
    static std::string optional_text(detail::Transport& t, Pick pick, const char* key) {
        try {
            if (const auto text = pick(t.get("", key))) return *text;
        } catch (const AlpacaException& e) {
            if (!t.port_open()) throw;
            ALPACA_LOG_DEBUG(kLog, std::string("GIOTTO ") + key + " not read: " + e.what());
        }
        return {};
    }

    std::atomic<std::shared_ptr<detail::Transport>> transport_;
    std::atomic<int> light_status_{-1};  // read_fading(): -1 untried, 0 not reported, 1 reported
    std::atomic<int> light_status_silent_{0};  // read_fading(): first frames with no LIGHT_STATUS reply
};

GiottoLink::GiottoLink() : impl_(std::make_unique<Impl>()) {}

GiottoLink::~GiottoLink() = default;

GiottoInfo GiottoLink::connect(const PrimaLuceConnectionConfig& config) { return impl_->connect(config); }

void GiottoLink::disconnect() { impl_->disconnect(); }

bool GiottoLink::link_alive() const noexcept { return impl_->link_alive(); }

std::string GiottoLink::link_fault() const { return impl_->link_fault(); }

GiottoStatus GiottoLink::status() { return impl_->status(); }

bool GiottoLink::reports_fading() const noexcept { return impl_->reports_fading(); }

PrimaLuceAck GiottoLink::set_brightness(int brightness) { return impl_->set_brightness(brightness); }

PrimaLuceAck GiottoLink::set_light(bool on) { return impl_->set_light(on); }

}  // namespace alpacacore::vendor::primalucelab
