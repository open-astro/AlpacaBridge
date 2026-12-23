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

#pragma once

// A driver of each device type that belongs to no vendor: every member answers a default and nothing touches a
// device. A vendor's free test seam that casts its driver argument to its own class, as in
// `dynamic_cast<VendorDriver&>(driver).set_connection_spawn(...)`, documents std::bad_cast for any other driver; a case
// passes one of these to pin that. Mull's cxx_remove_void_call on such a line removes the `__cxa_bad_cast()` call of
// the reference cast (the call itself has no void call of its own at that column), so only a foreign driver tells the
// mutant apart (Mull run 50470332417).

#include <alpacacore/covercalibrator_driver.h>
#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/rotator_driver.h>
#include <alpacacore/switch_driver.h>

#include <string>
#include <vector>

namespace alpacacore::test {

// The AlpacaDriver members every stub shares.
#define ALPACACORE_FOREIGN_DRIVER_COMMON(DEVICE_TYPE)                                   \
    int get_device_number() const override { return 0; }                                \
    std::string get_name() const override { return "Foreign " #DEVICE_TYPE; }           \
    DeviceType get_device_type() const override { return DeviceType::DEVICE_TYPE; }     \
    std::string fallback_unique_id() const override { return "foreign-" #DEVICE_TYPE; } \
    std::string get_description() const override { return "a driver of no vendor"; }    \
    std::string get_driver_info() const override { return "foreign"; }                  \
    std::string get_driver_version() const override { return "0"; }                     \
    int get_interface_version() const override { return 1; }                            \
    bool get_connected() const override { return false; }                               \
    void set_connected(bool) override {}

class ForeignFocuser final : public FocuserDriver {
public:
    ALPACACORE_FOREIGN_DRIVER_COMMON(Focuser)
    bool get_absolute() const override { return true; }
    bool get_is_moving() const override { return false; }
    int get_max_step() const override { return 0; }
    int get_max_increment() const override { return 0; }
    int get_position() const override { return 0; }
    double get_step_size() const override { return 0.0; }
    bool get_temp_comp_available() const override { return false; }
    bool get_temp_comp() const override { return false; }
    void set_temp_comp(bool) override {}
    double get_temperature() const override { return 0.0; }
    void halt() override {}
    void move(int) override {}
};

class ForeignCoverCalibrator final : public CoverCalibratorDriver {
public:
    ALPACACORE_FOREIGN_DRIVER_COMMON(CoverCalibrator)
    int get_brightness() const override { return 0; }
    void set_brightness(int) override {}
    CalibratorState get_calibrator_state() const override { return CalibratorState{}; }
    bool get_calibrator_changing() const override { return false; }
    int get_max_brightness() const override { return 0; }
    CoverState get_cover_state() const override { return CoverState{}; }
    bool get_cover_moving() const override { return false; }
    void close_cover() override {}
    void halt_cover() override {}
    void open_cover() override {}
    void calibrator_off() override {}
    void calibrator_on(int) override {}
};

class ForeignFilterWheel final : public FilterWheelDriver {
public:
    ALPACACORE_FOREIGN_DRIVER_COMMON(FilterWheel)
    int get_position() const override { return 0; }
    void set_position(int) override {}
    std::vector<int> get_focus_offsets() const override { return {}; }
    void set_focus_offsets(const std::vector<int>&) override {}
    std::vector<std::string> get_names() const override { return {}; }
    void set_names(const std::vector<std::string>&) override {}
};

class ForeignRotator final : public RotatorDriver {
public:
    ALPACACORE_FOREIGN_DRIVER_COMMON(Rotator)
    bool get_can_reverse() const override { return false; }
    bool get_reverse() const override { return false; }
    void set_reverse(bool) override {}
    bool get_is_moving() const override { return false; }
    double get_mechanical_position() const override { return 0.0; }
    double get_position() const override { return 0.0; }
    double get_step_size() const override { return 0.0; }
    double get_target_position() const override { return 0.0; }
    void set_target_position(double) override {}
    void halt() override {}
    void move(double) override {}
    void move_absolute(double) override {}
    void move_mechanical(double) override {}
    void sync(double) override {}
};

class ForeignSwitch final : public SwitchDriver {
public:
    ALPACACORE_FOREIGN_DRIVER_COMMON(Switch)
    int get_max_switch() const override { return 0; }
    bool get_can_write(int) const override { return false; }
    bool get_can_async(int) const override { return false; }
    bool get_switch(int) const override { return false; }
    void set_switch(int, bool) override {}
    void set_async(int, bool) override {}
    double get_switch_value(int) const override { return 0.0; }
    void set_switch_value(int, double) override {}
    void set_async_value(int, double) override {}
    bool get_state_change_complete(int) const override { return true; }
    std::string get_switch_name(int) const override { return {}; }
    void set_switch_name(int, const std::string&) override {}
    std::string get_switch_description(int) const override { return {}; }
    double get_min_switch_value(int) const override { return 0.0; }
    double get_max_switch_value(int) const override { return 0.0; }
    double get_switch_step(int) const override { return 0.0; }
};

#undef ALPACACORE_FOREIGN_DRIVER_COMMON

}  // namespace alpacacore::test
