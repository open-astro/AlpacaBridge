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

// The PrimaLuceLab session (PrimaLuceLink) on its own: the handshake's fallbacks, the exchange's reply handling, and
// the status, temperature and command reads with a unit that refuses, garbles, stays silent or answers late.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <cstdint>
#include <memory>
#include <string>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_primalucelab.h"
#include "fake_pty_write.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakePrimaLuceLab;
using alpacacore::test::require_alpaca_error;
namespace pll = alpacacore::vendor::primalucelab;
using pll::PrimaLuceAck;

std::shared_ptr<pll::PrimaLuceLink> open_link(FakePrimaLuceLab& fake) {
    auto link = pll::PrimaLuceLink::acquire({fake.slave_path()});
    REQUIRE(link);
    return link;
}

struct RegistryReset {
    ~RegistryReset() { pll::reset_primalucelab_link_registry_for_testing(); }
};

}  // namespace

// Falsified by: primalucelab_protocol_wrapper.cpp open() failing on a unit that refuses SN, SWVERS, LEDBLINKSTATUS
// or GET_MODEL_SUBMODEL (each is read for the Name, the firmware check or the calibration check only), connecting a
// unit that never answers MODNAME, giving up after one garbled MODNAME, or acquire() opening an empty port path.
TEST_CASE("PrimaLuceLab link - the handshake connects past optional reads and refuses a mute unit",
          "[primalucelab][link][unit]") {
    RegistryReset reset;
    SECTION("optional reads refused") {
        FakePrimaLuceLab fake;
        fake.refuse_key("SN");
        fake.refuse_key("SWVERS");
        fake.refuse_key("LEDBLINKSTATUS");
        auto link = open_link(fake);
        CHECK(link->info().serial.empty());
        CHECK(link->info().firmware.empty());
    }
    SECTION("a SESTO SENSO 3 that does not answer its submodel") {
        FakePrimaLuceLab fake;
        fake.set_modname("SESTOSENSO3");
        fake.drop_key("GET_MODEL_SUBMODEL");
        auto link = open_link(fake);
        CHECK(link->info().submodel.empty());
    }
    SECTION("a garbled MODNAME is asked again") {
        FakePrimaLuceLab fake;
        fake.garble_next_reply(8);
        fake.drop_next_reply();  // the first MODNAME is lost, the retry inside the exchange comes back garbled
        auto link = open_link(fake);
        CHECK(link->info().modname == "ESATTO2");
    }
    SECTION("a mute unit") {
        FakePrimaLuceLab fake;
        fake.set_silent(true);
        require_alpaca_error([&] { (void)pll::PrimaLuceLink::acquire({fake.slave_path()}); },
                             AlpacaError::NotConnected);
    }
    SECTION("no port") {
        require_alpaca_error([] { (void)pll::PrimaLuceLink::acquire({""}); }, AlpacaError::NotConnected);
    }
}

// Falsified by: primalucelab_protocol_wrapper.cpp get_locked() accepting a reply without the key asked for, losing
// the 12 V hint, or reading an "Error:" line as a value; exchange_or_silence_locked() reading a late reply to an
// earlier request as this one's, or accepting an over-long line.
TEST_CASE("PrimaLuceLab link - a get takes only its own answer", "[primalucelab][link][unit]") {
    RegistryReset reset;
    FakePrimaLuceLab fake;
    auto link = open_link(fake);
    const std::int32_t max = link->focuser_max_position();
    REQUIRE(max > 0);

    fake.prepend_next_reply(R"({"res":{"get":{"SWVERS":{"SWAPP":"1.0"}}}})");  // a late answer to another get
    CHECK(link->focuser_max_position() == max);

    fake.prepend_next_reply(std::string(5000, 'x'));
    require_alpaca_error([&] { (void)link->focuser_max_position(); }, AlpacaError::DriverException);

    fake.refuse_key("CAL_MAXPOS", "12V_PowerSupply_Error");
    try {
        (void)link->focuser_max_position();
        FAIL("a refused get read as a value");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()).find("12 V supply") != std::string::npos);
    }
    fake.set_text_errors(true);
    require_alpaca_error([&] { (void)link->focuser_max_position(); }, AlpacaError::DriverException);
    CHECK(link->link_alive());
}

// Falsified by: primalucelab_protocol_wrapper.cpp get_pair() keeping the one-request mode after a reply without
// both keys, or not falling back to one key a request when the first two-key get goes unanswered;
// parse_motor_status() or rotator_status() reading a non-number as a position.
TEST_CASE("PrimaLuceLab link - status frames in one request or one a key", "[primalucelab][link][unit]") {
    RegistryReset reset;
    SECTION("combined, then a reply without the position") {
        FakePrimaLuceLab fake;
        fake.set_two_key_gets(true);
        auto link = open_link(fake);
        REQUIRE_NOTHROW(link->focuser_status());
        fake.refuse_key("ABS_POS_STEP");
        require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::DriverException);
    }
    SECTION("the first two-key get unanswered") {
        FakePrimaLuceLab fake;
        auto link = open_link(fake);
        fake.drop_next_reply(2);
        REQUIRE_NOTHROW(link->focuser_status());
        CHECK(fake.count("\"ABS_POS_STEP\":\"\",\"STATUS\"") == 2);
        REQUIRE_NOTHROW(link->focuser_status());
        CHECK(fake.count("\"ABS_POS_STEP\":\"\",\"STATUS\"") == 2);  // one key a request from now on
    }
    SECTION("positions that are not numbers") {
        FakePrimaLuceLab fake;
        fake.set_arco_enabled(true);
        auto link = open_link(fake);
        fake.override_value("ABS_POS_STEP", "\"x\"");
        fake.override_value("POSITION_DEG", "\"x\"");
        require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::DriverException);
        require_alpaca_error([&] { (void)link->rotator_status(); }, AlpacaError::DriverException);
    }
}

// Falsified by: primalucelab_protocol_wrapper.cpp focuser_temperature() or arco_serial() failing on a refused read
// instead of reporting none, or command() reading an "Error:" line or an answer without "done" as accepted.
TEST_CASE("PrimaLuceLab link - refused reads report none, commands report how they were answered",
          "[primalucelab][link][unit]") {
    RegistryReset reset;
    FakePrimaLuceLab fake;
    fake.set_arco_enabled(true);
    auto link = open_link(fake);
    fake.refuse_key("NTC_T");
    fake.refuse_key("ARCO_SN");
    CHECK_FALSE(link->focuser_temperature().has_value());
    CHECK(link->arco_serial().empty());

    fake.next_command_not_done();
    CHECK(link->focuser_stop() == PrimaLuceAck::Silent);
    fake.refuse_key("MOT_STOP");
    fake.set_text_errors(true);
    CHECK(link->focuser_stop() == PrimaLuceAck::Refused);
}

// Falsified by: primalucelab_protocol_wrapper.cpp exchange_or_silence_locked() treating a write the port refused
// with a non-loss errno as a lost link, or ensure_open_locked() letting a call through after the link was lost.
TEST_CASE("PrimaLuceLab link - a failed write, and every call after a loss", "[primalucelab][link][unit]") {
    RegistryReset reset;
    FakePrimaLuceLab fake;
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    auto link = open_link(fake);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));  // a short write is EINVAL, not a loss errno
    require_alpaca_error([&] { (void)link->focuser_max_position(); }, AlpacaError::DriverException);
    CHECK(link->link_alive());

    CHECK(link->lose_link_if([] { return true; }, "test"));
    CHECK(link->lose_link_if([] { return false; }, "again"));  // already lost
    CHECK_FALSE(link->link_alive());
    require_alpaca_error([&] { (void)link->focuser_status(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)link->focuser_stop(); }, AlpacaError::NotConnected);
}

// Falsified by: primalucelab_protocol_wrapper.cpp exchange_or_silence_locked() reading a hangup after the request
// went out as silence instead of a lost link.
TEST_CASE("PrimaLuceLab link - a hangup while the reply is awaited loses the link", "[primalucelab][link][unit]") {
    RegistryReset reset;
    FakePrimaLuceLab fake;
    auto link = open_link(fake);
    fake.hang_up_on_next_request();
    require_alpaca_error([&] { (void)link->focuser_max_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(link->link_alive());
    CHECK_FALSE(link->link_fault().empty());
}

// Falsified by: primalucelab_catalog.cpp building the by-index driver for a configured serial port (or the reverse),
// or accepting a negative primaluceIndex.
TEST_CASE("PrimaLuceLab catalog - a serial port or an index builds each device", "[primalucelab][catalog][unit]") {
    using namespace alpacacore::catalog;
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    for (const auto type : {alpacacore::DeviceType::Focuser, alpacacore::DeviceType::Rotator}) {
        DeviceConfig serial;
        serial.set("connectionType", std::string{"serial"});
        serial.set("portPath", std::string{"/dev/ttyUSB_primalucelab_test"});
        auto by_port = catalog.create({"primalucelab", type}, serial, 0);
        REQUIRE(by_port);
        try {
            by_port->set_connected(true);  // the configured port, not a scan: the error names it
            FAIL("connected to a port that does not exist");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(std::string(e.what()).find("ttyUSB_primalucelab_test") != std::string::npos);
        }

        DeviceConfig indexed;
        indexed.set("primaluceIndex", static_cast<std::int64_t>(1));
        auto by_index = catalog.create({"primalucelab", type}, indexed, 0);
        REQUIRE(by_index);
        CHECK_FALSE(by_index->get_connected());

        DeviceConfig negative;
        negative.set("primaluceIndex", static_cast<std::int64_t>(-1));
        require_alpaca_error([&] { (void)catalog.create({"primalucelab", type}, negative, 0); },
                             AlpacaError::InvalidValue);
    }
}
