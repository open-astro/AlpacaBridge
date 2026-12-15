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

#include <atomic>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "primalucelab_json.h"
#include "primalucelab_scan.h"
#include "primalucelab_unit.h"

namespace alpacacore::vendor::primalucelab {

namespace {

constexpr const char* kLog = "PrimaLuceLab";
// A level far above any panel's MAX_BRIGHTNESS is not a reading. INDI keeps the range in a uint16_t.
constexpr double kLargestLevel = 65535.0;
// First frames whose LIGHT_STATUS get has no reply before the unit counts as one that does not report it. One lost
// reply is asked again; a unit that never answers costs at most this many timeouts (about 1.4 s each).
constexpr int kLightStatusSilentFrames = 3;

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
    return detail::modname_contains(modname, "GIOTTO");
}

bool probe_primalucelab_giotto_port(const std::string& port_path, std::string& modname) {
    return detail::probe_unit_port(port_path, detail::kGiottoNames.owner, primalucelab_is_giotto, modname);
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
    return detail::scan_primaluce_ports<PrimaLucePortInfo>(roots, detail::kGiottoNames.owner,
                                                           primalucelab_alto_usb_tokens(), giotto_raw_node_matches,
                                                           "a PrimaLuceLab GIOTTO", probe_primalucelab_giotto_port);
}

class GiottoLink::Impl {
public:
    GiottoInfo connect(const PrimaLuceConnectionConfig& config) {
        light_status_.store(-1);  // a new unit: its first frame finds out whether it reports LIGHT_STATUS
        light_status_silent_.store(0);
        int max = 0;
        // The braces run left to right: connect() sets max before it is copied.
        return {unit_.connect(config, [&max, &config](
                                          detail::Transport& t) { max = read_max_brightness(t, config.serial_port); }),
                max};
    }

    void disconnect() { unit_.disconnect(); }
    bool link_alive() const noexcept { return unit_.link_alive(); }
    std::string link_fault() const { return unit_.link_fault(); }

    GiottoStatus status() {
        const auto t = unit_.require();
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
        const auto t = unit_.require();
        return t->command("set", "", "{\"BRIGHTNESS\":" + std::to_string(brightness) + "}");
    }

    PrimaLuceAck set_light(bool on) {
        const auto t = unit_.require();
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
        ALPACA_LOG_INFO(kLog, "GIOTTO brightness range 0.." + std::to_string(*max));
        return *max;
    }

    detail::UnitLink unit_{detail::kGiottoNames, primalucelab_is_giotto};
    std::atomic<int> light_status_{-1};        // read_fading(): -1 untried, 0 not reported, 1 reported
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
