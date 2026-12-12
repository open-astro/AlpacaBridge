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

// The WandererAstro factories (cover calibrator, rotator, filter wheel,
// WandererBox switch), doing what the router arms they replace did. Every
// auto-detect path goes through a create_*_by_index factory, which is
// hardware-free (the scan runs at connect, #659) -- never a resolve_* scan
// function, which would move the scan here, onto the registration path. Compiled
// only under ALPACACORE_ENABLE_WANDERERASTRO (unlike wandererastro_schema.cpp),
// so the vendor headers are fine here.

#include <alpacacore/vendor/wandererastro/wandererastro_box_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_switch_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_covercalibrator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_protocol_wrapper.h>

#include "../../catalog/builtin_descriptors.h"
#include "wandererastro_fields.h"

namespace alpacacore::catalog {

namespace {

void refuse_if_invalid(const DeviceConfig& config, const Field<std::int64_t>& index_field, bool is_switch = false) {
    // A saved serial entry with no port is built anyway (#508 item 1): normalize warned, and the
    // connect refuses with the same text rather than auto-detecting.
    if (const auto refusal = wandererastro_refusal(config, index_field, is_switch);
        refusal && *refusal != kWandererSerialPortRequired) {
        throw AlpacaException(*refusal, AlpacaError::InvalidValue);
    }
}

bool is_serial(const DeviceConfig& config) { return config.get(kWandererConnectionType) == "serial"; }

int baud_of(const DeviceConfig& config) { return static_cast<int>(config.get(kWandererBaudRate)); }

}  // namespace

void register_wandererastro_factory(DeviceCatalog& catalog, const AttachedDeviceRoots& roots) {
    Factory cover;
    cover.key = DeviceKey{"wandererastro", DeviceType::CoverCalibrator};
    cover.create = [roots](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        refuse_if_invalid(config, kWandererCoverIndex);
        if (is_serial(config)) {
            return vendor::wandererastro::create_wandererastro_covercalibrator(
                device_number, config.get(kWandererPortPath), baud_of(config));
        }
        return vendor::wandererastro::create_wandererastro_covercalibrator_by_index(
            device_number, static_cast<int>(config.get(kWandererCoverIndex)), roots);
    };
    catalog.add(std::move(cover));

    Factory rotator;
    rotator.key = DeviceKey{"wandererastro", DeviceType::Rotator};
    rotator.create = [roots](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        refuse_if_invalid(config, kWandererRotatorIndex);
        if (is_serial(config)) {
            return vendor::wandererastro::create_wandererastro_rotator(device_number, config.get(kWandererPortPath),
                                                                       baud_of(config));
        }
        return vendor::wandererastro::create_wandererastro_rotator_by_index(
            device_number, static_cast<int>(config.get(kWandererRotatorIndex)), roots);
    };
    catalog.add(std::move(rotator));

    Factory wheel;
    wheel.key = DeviceKey{"wandererastro", DeviceType::FilterWheel};
    wheel.create = [roots](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        refuse_if_invalid(config, kWandererFilterwheelIndex);
        std::unique_ptr<FilterWheelDriver> driver =
            is_serial(config) ? vendor::wandererastro::create_wandererastro_filterwheel(
                                    device_number, config.get(kWandererPortPath), baud_of(config))
                              : vendor::wandererastro::create_wandererastro_filterwheel_by_index(
                                    device_number, static_cast<int>(config.get(kWandererFilterwheelIndex)), roots);
        if (auto names = config.find(kWandererFilterNames)) driver->set_names(*names);
        return driver;
    };
    catalog.add(std::move(wheel));

    Factory box;
    box.key = DeviceKey{"wandererastro", DeviceType::Switch};
    box.create = [roots](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        refuse_if_invalid(config, kWandererBoxIndex, true);
        if (is_serial(config)) {
            return vendor::wandererastro::create_wandererastro_box_switch(device_number, config.get(kWandererPortPath),
                                                                          baud_of(config));
        }
        return vendor::wandererastro::create_wandererastro_box_switch_by_index(
            device_number, static_cast<int>(config.get(kWandererBoxIndex)), roots);
    };
    catalog.add(std::move(box));

    // The attacheddevices listing (#2312): each serial device's USB identity is the
    // token list its raw-node scan filter matches, read from the wrapper.
    catalog.add_usb_serial_identity({DeviceKey{"wandererastro", DeviceType::CoverCalibrator},
                                     vendor::wandererastro::wanderer_cover_usb_tokens(),
                                     {}});
    catalog.add_usb_serial_identity({DeviceKey{"wandererastro", DeviceType::FilterWheel},
                                     vendor::wandererastro::wanderer_filterwheel_usb_tokens(),
                                     {}});
    catalog.add_usb_serial_identity(
        {DeviceKey{"wandererastro", DeviceType::Rotator}, vendor::wandererastro::wanderer_rotator_usb_tokens(), {}});
    catalog.add_usb_serial_identity(
        {DeviceKey{"wandererastro", DeviceType::Switch}, vendor::wandererastro::wandererbox_usb_tokens(), {}});
}

}  // namespace alpacacore::catalog
