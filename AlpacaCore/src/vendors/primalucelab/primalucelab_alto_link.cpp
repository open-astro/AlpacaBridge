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
#include <alpacacore/vendor/primalucelab/primalucelab_alto_link.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "primalucelab_scan.h"
#include "primalucelab_unit.h"

namespace alpacacore::vendor::primalucelab {

bool primalucelab_is_alto(std::string_view modname) {
    // INDI's ALTO driver reads MODNAME only to log it; the models are ALTO-1, ALTO-2, ALTO-3 and ALTO-3L (manual). The
    // rig's units answer "ALTO1" and "ALTO2"; the GIOTTO behind an ALTO answers "GIOTTO" and is refused here.
    return detail::modname_contains(modname, "ALTO");
}

const std::vector<std::string>& primalucelab_alto_usb_tokens() {
    // The rig's ALTO-1 and ALTO-2 are Silicon Labs CP2102N bridges (10c4:ea60) whose descriptor names no PrimaLuceLab
    // product, so the vendor tokens only widen the net; MODNAME decides.
    static const std::vector<std::string> tokens{"10c4",      "CP210",     "Silicon_Labs", "Silicon Labs",
                                                 "PrimaLuce", "Primaluca", "ALTO"};
    return tokens;
}

bool probe_primalucelab_alto_port(const std::string& port_path, std::string& modname) {
    return detail::probe_unit_port(port_path, detail::kAltoNames.owner, primalucelab_is_alto, modname);
}

namespace {

// A named function, not a lambda: gcov counts a multi-line lambda's header as a line of its own.
bool alto_raw_node_matches(const util::UsbTtyDescriptor& descriptor) {
    return util::usb_tty_descriptor_matches(descriptor, primalucelab_alto_usb_tokens());
}

}  // namespace

std::vector<PrimaLucePortInfo> enumerate_primalucelab_alto_ports(const catalog::AttachedDeviceRoots& roots) {
    return detail::scan_primaluce_ports<PrimaLucePortInfo>(roots, detail::kAltoNames.owner,
                                                           primalucelab_alto_usb_tokens(), alto_raw_node_matches,
                                                           "a PrimaLuceLab ALTO", probe_primalucelab_alto_port);
}

class AltoLink::Impl {
public:
    AltoInfo connect(const PrimaLuceConnectionConfig& config) { return unit_.connect(config); }
    void disconnect() { unit_.disconnect(); }
    bool link_alive() const noexcept { return unit_.link_alive(); }
    std::string link_fault() const { return unit_.link_fault(); }

    AltoStatus status() {
        const auto t = unit_.require();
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
        const auto t = unit_.require();
        const int p = std::clamp(position, kAltoClosedPosition, kAltoOpenPosition);
        return t->command("set", "MOT1", "{\"POSITION\":" + std::to_string(p) + "}");
    }

    PrimaLuceAck stop() {
        const auto t = unit_.require();
        return t->command("cmd", "MOT1", "{\"MOT_STOP\":\"\"}");
    }

private:
    detail::UnitLink unit_{detail::kAltoNames, primalucelab_is_alto};
};

AltoLink::AltoLink() : impl_(std::make_unique<Impl>()) {}

AltoLink::~AltoLink() = default;

AltoInfo AltoLink::connect(const PrimaLuceConnectionConfig& config) { return impl_->connect(config); }

void AltoLink::disconnect() { impl_->disconnect(); }

bool AltoLink::link_alive() const noexcept { return impl_->link_alive(); }

std::string AltoLink::link_fault() const { return impl_->link_fault(); }

AltoStatus AltoLink::status() { return impl_->status(); }

PrimaLuceAck AltoLink::move_to(int position) { return impl_->move_to(position); }

PrimaLuceAck AltoLink::stop() { return impl_->stop(); }

}  // namespace alpacacore::vendor::primalucelab
