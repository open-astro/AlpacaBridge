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
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/qhy/qhy_focuser_driver.h>
#include <alpacacore/vendor/qhy/qhy_qfocuser_protocol_wrapper.h>
#include <alpacacore/version.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "connect_hold_gate.h"
#include "driver_rig.h"
#include "fake_qhy_qfocuser.h"
#include "qhy_mutex_watch.h"
#include "stalled_outq_probe.h"

namespace {
thread_local int* qfocuser_first_read_wait = nullptr;

// Every thread's read waits on the port at `path`; `longest` is the longest of them.
struct QFocuserPortWaits {
    std::string path;
    std::atomic<int> longest{0};
    std::atomic<int> seen{0};
};
std::atomic<QFocuserPortWaits*> qfocuser_port_waits{nullptr};

struct QFocuserReadWaitWatch {
    explicit QFocuserReadWaitWatch(int& wait) : previous(std::exchange(qfocuser_first_read_wait, &wait)) {}
    ~QFocuserReadWaitWatch() { qfocuser_first_read_wait = previous; }
    int* previous;
};
}  // namespace

extern "C" int __real_poll(pollfd*, nfds_t, int);
extern "C" int __wrap_poll(pollfd* descriptors, nfds_t count, int timeout) {
    if (qfocuser_first_read_wait && count == 1 && (descriptors[0].events & POLLIN) != 0) {
        *std::exchange(qfocuser_first_read_wait, nullptr) = timeout;
    }
    if (auto* watch = qfocuser_port_waits.load(); watch && count == 1 && (descriptors[0].events & POLLIN) != 0) {
        std::error_code ignored;
        const auto link = "/proc/self/fd/" + std::to_string(descriptors[0].fd);
        if (std::filesystem::read_symlink(link, ignored) == watch->path) {
            int longest = watch->longest.load();
            while (timeout > longest && !watch->longest.compare_exchange_weak(longest, timeout)) {
            }
            ++watch->seen;
        }
    }
    return __real_poll(descriptors, count, timeout);
}

namespace {

using alpacacore::test::require_alpaca_error;

// The getters are served from the state snapshot (open-astro#1310), so a dead
// port is seen by the next poll (250 ms period), not by the getter itself: wait
// for the getter to say NotConnected, and return how long that took.
std::chrono::milliseconds wait_not_connected(const std::function<void()>& fn,
                                             std::chrono::milliseconds budget = std::chrono::seconds(3)) {
    const auto start = std::chrono::steady_clock::now();
    for (;;) {
        try {
            fn();
        } catch (const alpacacore::AlpacaException& ex) {
            REQUIRE(ex.error_code() == static_cast<int>(alpacacore::AlpacaError::NotConnected));
            return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
        }
        if (std::chrono::steady_clock::now() - start > budget) FAIL("the getter never reported the dead link");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

// Never a real device path: a plausible /dev/ttyACM0 could be the actual focuser.
constexpr const char* kAbsentPort = "/dev/qhy-qfocuser-absent";

class ScopedReplyReadError {
public:
    ScopedReplyReadError(int error, int count)
        : previous_(alpacacore::util::tty_read_syscall_for_testing().exchange(read)) {
        error_ = error;
        remaining_ = count;
    }
    ~ScopedReplyReadError() { alpacacore::util::tty_read_syscall_for_testing().store(previous_); }
    ScopedReplyReadError(const ScopedReplyReadError&) = delete;
    ScopedReplyReadError& operator=(const ScopedReplyReadError&) = delete;

    int remaining() const { return remaining_; }

private:
    static ssize_t read(int fd, void* data, std::size_t len) {
        if (remaining_ > 0) {
            --remaining_;
            errno = error_;
            return -1;
        }
        return ::read(fd, data, len);
    }

    const alpacacore::util::TtyReadFn previous_;
    static inline thread_local int error_ = 0;
    static inline thread_local int remaining_ = 0;
};

// A by-id style symlink to the fake's pty, for cases that unplug the focuser
// and then expect a reconnect to fail. sever() empties the fake's own path,
// but the driver keeps the /dev/pts/N it was built with, and once that index
// is free devpts hands it to the next pty opened on the box: under ctest -j
// that is often a neighbouring case's fake, which answers the handshake and
// turns the expected NotConnected into a connect. A removed link is never
// reissued, so the driver is given this path and unplug() removes it.
struct UnpluggablePort {
    alpacacore::test::FakeQhyQFocuser& fake;
    std::filesystem::path path;
    explicit UnpluggablePort(alpacacore::test::FakeQhyQFocuser& f) : fake(f) {
        path = std::filesystem::temp_directory_path() /
               ("alpacacore-qfocuser-" + std::to_string(::getpid()) + "-" +
                std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_symlink(fake.slave_path(), path);
    }
    void unplug() {
        fake.sever();
        std::filesystem::remove(path);
    }
    ~UnpluggablePort() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
    UnpluggablePort(const UnpluggablePort&) = delete;
    UnpluggablePort& operator=(const UnpluggablePort&) = delete;
};

// The wrapper's connection to @p fake, with a short reply deadline for the cases that wait one out.
alpacacore::vendor::qhy::QFocuserConnectionConfig wrapper_config(const alpacacore::test::FakeQhyQFocuser& fake,
                                                                 int serial_timeout_ms = 3000) {
    alpacacore::vendor::qhy::QFocuserConnectionConfig config;
    config.serial_port = fake.slave_path();
    config.serial_timeout_ms = serial_timeout_ms;
    return config;
}

}  // namespace

TEST_CASE("QHY Q-Focuser Driver - Defaults", "[qhy][focuser][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, kAbsentPort);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "QHY Q-Focuser");
    CHECK(driver->get_absolute() == true);
    // MaxStep and MaxIncrement are properties: a disconnected read refuses (issue #1478).
    require_alpaca_error([&]() { driver->get_max_step(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_increment(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_device_firmware().has_value() == false);
}

TEST_CASE("QHY Q-Focuser Driver - Device metadata", "[qhy][focuser][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(3, kAbsentPort);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "QHY Q-Focuser Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore QHY Q-Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "QHY_QFOCUSER_3");
    auto other = alpacacore::vendor::qhy::create_qhy_focuser(0, kAbsentPort);
    CHECK(other->get_unique_id() != driver->get_unique_id());
}

TEST_CASE("QHY Q-Focuser Driver - Not connected throws", "[qhy][focuser][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, kAbsentPort);

    require_alpaca_error([&]() { driver->get_is_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_step_size(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temp_comp_available(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temp_comp(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_temp_comp(false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(1000); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("QHY Q-Focuser Driver - Unsupported actions", "[qhy][focuser][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, kAbsentPort);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("QHY Q-Focuser Driver - Reply parser", "[qhy][focuser][unit]") {
    using alpacacore::vendor::qhy::parse_qfocuser_reply;

    auto f = parse_qfocuser_reply("{\"idx\":1,\"id\":\"\\u001f@SL3KG\\u0018TH2C\",\"version\":20231207,\"bv\":208}");
    REQUIRE(f.size() == 4);
    CHECK(f["idx"] == "1");
    CHECK(f["version"] == "20231207");
    CHECK(f["bv"] == "208");
    CHECK(f["id"] == ".@SL3KG.TH2C");

    auto t = parse_qfocuser_reply("{\"idx\":4,\"temp\":120683,\"c_t\":18727,\"c_r\":125,\"o_t\":-5250,\"sg\":0}");
    CHECK(t["o_t"] == "-5250");
    CHECK(t["c_r"] == "125");

    const auto spaced = parse_qfocuser_reply(" \t{\n\"idx\" : 5 ,\t\"pos\" : 42 }\r\n");
    REQUIRE(spaced.size() == 2);
    CHECK(spaced.at("idx") == "5");
    CHECK(spaced.at("pos") == "42");

    CHECK(parse_qfocuser_reply("{\"idx\":-1}")["idx"] == "-1");
    CHECK(parse_qfocuser_reply("garbage").empty());
    CHECK(parse_qfocuser_reply("{\"idx\":5,\"pos\":").empty());
    CHECK(parse_qfocuser_reply("{}").empty());
}

TEST_CASE("QHY Q-Focuser reply parser preserves quoted fields after padding and rejects missing values",
          "[qhy][focuser][unit]") {
    using alpacacore::vendor::qhy::parse_qfocuser_reply;

    const auto padded = std::string(48, ' ') + R"({"idx":1, "id":" QF \u001f ", "version":20231207})";
    const auto fields = parse_qfocuser_reply(padded);
    REQUIRE(fields.size() == 3);
    CHECK(fields.at("idx") == "1");
    CHECK(fields.at("id") == " QF . ");
    CHECK(fields.at("version") == "20231207");

    CHECK(parse_qfocuser_reply(R"({"idx":1,"pos":})").empty());
    CHECK(parse_qfocuser_reply(R"({"idx":1,"id":,"version":20231207})").empty());
    CHECK(parse_qfocuser_reply(R"({"idx":1,"id":"unterminated)").empty());
}

TEST_CASE("QHY Q-Focuser reply parser stays within truncated serial frames", "[qhy][focuser][unit]") {
    const long page_bytes = ::sysconf(_SC_PAGESIZE);
    REQUIRE(page_bytes > 0);
    const auto page_size = static_cast<std::size_t>(page_bytes);
    void* const memory = ::mmap(nullptr, page_size * 2, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    REQUIRE(memory != MAP_FAILED);
    struct MappedPages {
        void* memory;
        std::size_t bytes;
        ~MappedPages() { (void)::munmap(memory, bytes); }
    } pages{memory, page_size * 2};
    char* const boundary = static_cast<char*>(pages.memory) + page_size;
    REQUIRE(::mprotect(boundary, page_size, PROT_NONE) == 0);

    for (const std::string_view frame : {"", "{", "{\"x", "{\"\\", "{\"x\"", "{\"x\":", "{\"x\":1", "{\"x\":1, "}) {
        CAPTURE(frame);
        // A serial frame is a byte range. A reader may hit an unmapped page if it assumes a trailing byte exists.
        char* const start = boundary - frame.size();
        std::copy(frame.begin(), frame.end(), start);
        CHECK(alpacacore::vendor::qhy::parse_qfocuser_reply(std::string_view(start, frame.size())).empty());
    }
}

// ConformU moves below 0 and above MaxStep and expects the focuser at that limit (issue #2028).
TEST_CASE("QHY Q-Focuser Driver - A move outside 0..MaxStep goes to that limit", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserSettings settings;
    settings.max_step = 5000;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), settings);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    CHECK(driver->get_max_step() == 5000);
    driver->move(-1);
    CHECK(fake.count("\"cmd_id\":6,\"tar\":0}") == 1);  // the limit, not the request
    driver->move(5001);
    CHECK(fake.count("\"cmd_id\":6,\"tar\":5000}") == 1);
    CHECK(fake.count("\"cmd_id\":6") == 2);

    driver->set_connected(false);
}

TEST_CASE("QHY Q-Focuser Driver - State machine", "[qhy][focuser][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, kAbsentPort);

    REQUIRE(driver->get_connecting() == false);
    REQUIRE(driver->get_connected() == false);

    // Platform 7 DeviceState: while disconnected the operational getters throw
    // and are omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") has_timestamp = true;
    }
    REQUIRE_FALSE(has_timestamp);
    // The disconnected list is empty, so the loop above never iterates: the
    // "no Connected entry" claim is only live on a connected driver.
    CHECK(state.empty());

    alpacacore::test::FakeQhyQFocuser fake;
    auto connected = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*connected, true, std::chrono::seconds(10)));
    const auto live = connected->get_device_state();
    REQUIRE_FALSE(live.empty());
    for (const auto& entry : live) CHECK(entry.name != "Connected");
    connected->set_connected(false);
}

TEST_CASE("QHY Q-Focuser Driver - Connect applies settings and reports motion", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_position(1000);
    fake.set_steps_per_poll(400);

    alpacacore::vendor::qhy::QFocuserSettings settings;
    settings.reverse = true;
    settings.speed = 3;
    settings.hold_force = true;
    settings.hold_ihold = 6;
    settings.hold_irun = 10;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), settings);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    CHECK(fake.connects() == 1);
    CHECK(fake.count("\"cmd_id\":7,\"rev\":1}") == 1);
    CHECK(fake.count("\"cmd_id\":13,\"speed\":3}") == 1);
    CHECK(fake.count("\"cmd_id\":16,\"ihold\":6,\"irun\":10}") == 1);
    CHECK(fake.count("\"cmd_id\":12,\"force\":1}") == 1);
    CHECK(driver->get_device_firmware().value_or("") == "20231207 (board 208)");

    CHECK(driver->get_position() == 1000);
    CHECK(driver->get_is_moving() == false);
    CHECK(driver->get_temperature() == Catch::Approx(23.881));
    CHECK(driver->get_temp_comp_available() == false);
    require_alpaca_error([&]() { driver->get_step_size(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { driver->set_temp_comp(true); }, alpacacore::AlpacaError::NotImplemented);

    driver->move(2000);
    // 400 steps/poll from 1000 never reaches 2000 on the first poll, so this is
    // deterministic. The exact intermediate position is not asserted: reads
    // follow the 250 ms poll, so on a loaded or ASan runner the fake could
    // have advanced — the settle loop below
    // proves arrival instead.
    CHECK(driver->get_is_moving() == true);
    for (int i = 0; i < 20 && driver->get_is_moving(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(120));
    }
    CHECK(driver->get_is_moving() == false);
    CHECK(driver->get_position() == 2000);

    // Halt: the fake stops mid-move and the driver drops its target.
    fake.set_steps_per_poll(1);
    driver->move(3000);
    CHECK(driver->get_is_moving() == true);
    driver->halt();
    CHECK(fake.count("\"cmd_id\":3}") == 1);
    CHECK(driver->get_is_moving() == false);

    // Platform 7 DeviceState carries the operational trio while connected.
    bool has_moving = false, has_position = false, has_temperature = false;
    for (const auto& entry : driver->get_device_state()) {
        if (entry.name == "IsMoving") has_moving = true;
        if (entry.name == "Position") has_position = true;
        if (entry.name == "Temperature") has_temperature = true;
    }
    CHECK(has_moving);
    CHECK(has_position);
    CHECK(has_temperature);

    driver->set_connected(false);
    CHECK(driver->get_connected() == false);
    CHECK(driver->get_device_firmware().has_value() == false);
}

TEST_CASE("QHY Q-Focuser Driver - Hold settings skipped on USB power", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_voltage_tenths(50);  // 5.0 V: USB-powered
    alpacacore::vendor::qhy::QFocuserSettings settings;
    settings.hold_force = true;
    settings.temperature_source = "chip";
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), settings);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    CHECK(fake.count("\"cmd_id\":16") == 0);
    CHECK(fake.count("\"cmd_id\":12") == 0);
    CHECK(driver->get_temperature() == Catch::Approx(18.727));

    driver->set_connected(false);
}

TEST_CASE("QHY Q-Focuser Driver - Hold settings require voltage above 11.5 V", "[qhy][focuser][unit]") {
    const int voltage_tenths = GENERATE(115, 116);
    CAPTURE(voltage_tenths);
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_voltage_tenths(voltage_tenths);
    alpacacore::vendor::qhy::QFocuserSettings settings;
    settings.hold_force = true;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), settings);
    driver->set_connected(true);

    const int expected_writes = voltage_tenths == 115 ? 0 : 1;
    CHECK(fake.count("\"cmd_id\":16") == expected_writes);
    CHECK(fake.count("\"cmd_id\":12") == expected_writes);
}

TEST_CASE("QHY Q-Focuser Driver - A repeated Connect keeps the firmware from a healthy session",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_reply(1, R"({"idx":1,"id":"test-focuser","version":20231207})");
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());
    driver->set_connected(true);

    REQUIRE(driver->get_connected());
    CHECK(driver->get_device_firmware() == "20231207");
    REQUIRE(fake.connects() == 1);

    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_device_firmware() == "20231207");
    CHECK(fake.connects() == 1);
}

// #2032: with nothing in the probe socket the firmware reports about -87 to -111 C, a sentinel, not a reading.
TEST_CASE(
    "QHY Q-Focuser Driver - No external probe: Temperature is PropertyNotImplemented and the board sensor still "
    "answers",
    "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_external_probe(false);
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), {});
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    require_alpaca_error([&]() { driver->get_temperature(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    // DeviceState omits what its getter refuses; the rest is still there.
    bool has_position = false, has_temperature = false;
    for (const auto& entry : driver->get_device_state()) {
        if (entry.name == "Position") has_position = true;
        if (entry.name == "Temperature") has_temperature = true;
    }
    CHECK(has_position);
    CHECK_FALSE(has_temperature);
    driver->set_connected(false);

    alpacacore::vendor::qhy::QFocuserSettings settings;
    settings.temperature_source = "chip";
    auto chip = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), settings);
    REQUIRE(alpacacore::test::settle_connected(*chip, true, std::chrono::seconds(10)));
    CHECK(chip->get_temperature() == Catch::Approx(18.727));
    chip->set_connected(false);
}

// #2032 rig check, 2026-12-05: with the socket empty the firmware's o_t floats from -86957 to -111311,
// so a -100 C floor read -98024 as a probe and ConformU flagged "Temperature < -50.0". Every value seen is a sentinel;
// a cold real reading above the -60 C floor still answers.
TEST_CASE("QHY Q-Focuser Driver - Every no-probe sentinel seen on the rig is not a temperature",
          "[qhy][focuser][unit]") {
    const int sentinel = GENERATE(-86957, -92604, -94962, -96378, -98024, -99996, -102473, -105846, -111311, -60000);
    CAPTURE(sentinel);
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_external_temperature_milli(sentinel);
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), {});
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    require_alpaca_error([&]() { driver->get_temperature(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

TEST_CASE("QHY Q-Focuser Driver - A cold probe reading above the no-probe floor is a temperature",
          "[qhy][focuser][unit]") {
    const int milli_c = GENERATE(-59999, -40000);
    CAPTURE(milli_c);
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_external_temperature_milli(milli_c);
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), {});
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(driver->get_temperature() == Catch::Approx(milli_c / 1000.0));
    driver->set_connected(false);
}

// The refusal a client reads carries the last attempt's reason (a stalled unit says "not taking data ...; unplug and
// replug it" on the rig, which a pty cannot reproduce; a reply without "version" is the hardware-free shape).
TEST_CASE("QHY Q-Focuser Driver - A refused handshake names the last attempt's reason", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_handshake_without_version(true);
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());
    std::string message;
    try {
        driver->set_connected(true);
        FAIL("the connect was not refused");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        message = e.what();
    }
    CHECK(message.find("handshake failed after 3 attempts on " + fake.slave_path() +
                       ": the reply carried no version") != std::string::npos);
    CHECK(driver->get_connected() == false);
}

TEST_CASE("QHY Q-Focuser protocol - probe and connect stop after their handshake attempt limit",
          "[qhy][focuser][unit]") {
    const bool probing = GENERATE(true, false);
    const int attempts = probing ? 2 : 3;
    CAPTURE(probing, attempts);
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_handshake_without_version(true);
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    auto result = std::async(std::launch::async, [&] {
        if (probing) {
            alpacacore::vendor::qhy::QFocuserDeviceInfo info;
            return !alpacacore::vendor::qhy::probe_qfocuser_port(fake.slave_path(), info);
        }
        return alpacacore::test::error_code_of([&] { (void)wrapper.connect(wrapper_config(fake)); }) ==
               alpacacore::AlpacaError::NotConnected;
    });

    const bool sent_all_invalid_replies = alpacacore::test::wait_until(
        [&] { return fake.connects() >= attempts && fake.quiescent(); }, std::chrono::seconds(3));
    // Answer a forbidden additional attempt normally so an unbounded retry can
    // return a wrong result instead of hanging the test.
    fake.set_handshake_without_version(false);
    CHECK(sent_all_invalid_replies);
    CHECK(result.get());
    CHECK(fake.connects() == attempts);
}

TEST_CASE("QHY Q-Focuser Driver - Absent port fails connect with NotConnected", "[qhy][focuser][unit]") {
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, kAbsentPort);
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_connected() == false);
}

// Regression guard for the one-reply-behind firmware behaviour (PR #526
// review). With the fake in one-behind mode, each reply is held until a later
// inbound OUT, so a driver that writes a command and reads without ever
// sending a kick gets nothing and times out — this case fails if the kick is
// removed from transact_locked() entirely.
//
// Scope, stated honestly: a pty has no USB OUT-packet boundary, so this cannot
// reproduce the coalescing that makes tcdrain matter, nor distinguish the fast
// proactive kick from the 200 ms fallback kick. tcdrain's role (keeping the
// command and the kick in separate USB packets on real hardware) and the
// per-read latency that the proactive kick protects are validated on the Pi
// via ConformU's FAST timing gate, not here. What this pins is that the kick
// mechanism and read-until-idx loop are required to talk to one-behind
// firmware at all.
TEST_CASE("QHY Q-Focuser Driver - one-behind firmware requires the kick", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_one_behind(true);
    fake.set_position(1500);
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());

    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(fake.connects() >= 1);
    // Reads must reach the awaited reply despite every reply arriving one OUT
    // late; the kick is what clocks each one out.
    CHECK(driver->get_position() == 1500);
    CHECK(driver->get_is_moving() == false);
    CHECK(driver->get_temperature() == Catch::Approx(23.881));

    driver->set_connected(false);
    CHECK(driver->get_connected() == false);
}

// A mid-session link loss (USB unplug / CDC-ACM re-enumeration) must fail a
// transaction promptly, not spin a core until the serial timeout. Severing the
// pty makes the driver's next read see POLLHUP/EOF; transact_locked() maps that
// to NotConnected at once. The timing bound is the regression guard: a busy-spin
// would take the full ~3 s serial timeout.
TEST_CASE("QHY Q-Focuser Driver - dead link fails fast, no busy-spin", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    fake.sever();

    const auto elapsed = wait_not_connected([&]() { driver->get_position(); }).count();
    CHECK(elapsed < 1500);  // one 250 ms poll tick plus a fast failure, « the 3 s serial timeout a busy-spin would burn

    driver->set_connected(false);
}

// #3244: a state-poll read looks for a waiting command every 10 ms, so it never waits on the port longer than that.
TEST_CASE("QHY Q-Focuser Driver - a state-poll read waits on the port in 10 ms steps", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    QFocuserPortWaits waits;
    waits.path = fake.slave_path();
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    fake.set_state_muted(true);  // the poll's position read has nothing to read
    qfocuser_port_waits = &waits;
    const bool watched = alpacacore::test::wait_until([&] { return waits.seen.load() > 20; }, std::chrono::seconds(5));
    qfocuser_port_waits = nullptr;
    REQUIRE(watched);
    CHECK(waits.longest.load() <= 10);
    fake.set_state_muted(false);
    driver->set_connected(false);
}

// Issue #527: once the link is gone, Connected must read false without a
// reconnect (the #445 shape), every operation must throw NotConnected, and
// Connected=true must reconnect rather than take the idempotency early return.
TEST_CASE("QHY Q-Focuser Driver - lost link drops Connected and reconnects", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    UnpluggablePort port(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, port.path.string());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(fake.connects() == 1);

    port.unplug();
    wait_not_connected([&]() { driver->get_position(); });
    CHECK(driver->get_connected() == false);
    require_alpaca_error([&]() { driver->get_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(1200); }, alpacacore::AlpacaError::NotConnected);
    // A lost link refuses MaxStep and MaxIncrement too (ADR 0009: every member throws NotConnected).
    require_alpaca_error([&]() { driver->get_max_step(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_increment(); }, alpacacore::AlpacaError::NotConnected);

    // Connected=true against the dead link is a reconnect attempt, not a
    // no-op: the unplugged port's link is gone, so the open fails and throws.
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_connected() == false);
    CHECK_FALSE(driver->get_device_firmware().has_value());  // the reconnect dropped the old session first

    // Connected=false still tears down cleanly.
    driver->set_connected(false);
    CHECK(driver->get_connected() == false);
}

// Issue #527: a present tty that answers with brace-less garbage makes the
// reader return early on every slice. Without a pause between fallback kicks
// that path re-kicked in a tight loop (thousands of kicks per second) until
// the 3 s deadline; the kick count bounds the rate.
TEST_CASE("QHY Q-Focuser Driver - garbage replies do not busy-spin the kick loop", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // The state poll (250 ms period) now drives the wire: let the first garbage
    // poll start, then watch it through its 3 s deadline plus the next poll.
    fake.set_garbage(true);
    const int before = fake.kicks();
    const auto start = std::chrono::steady_clock::now();
    while (fake.kicks() == before && std::chrono::steady_clock::now() - start < std::chrono::seconds(3)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const int first = fake.kicks();
    std::this_thread::sleep_for(std::chrono::milliseconds(3200));
    const int kicks = fake.kicks() - before;
    INFO("kicks=" << kicks << " first=" << first - before);
    // 3 s deadline / 50 ms floor = 60 kicks at most per poll, plus the proactive
    // one; the window holds at most two polls. A busy-spin is thousands.
    CHECK(kicks <= 140);
    CHECK(kicks >= 1);

    // Garbage is no valid reply: the polls fail, three in a row latch the
    // fault, and the getter reports it (as get_position() did before the
    // snapshot, when the read itself hit the wire). Three 3 s polls.
    const auto fault_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    for (;;) {
        try {
            (void)driver->get_position();
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == static_cast<int>(alpacacore::AlpacaError::DriverException));
            break;
        }
        if (std::chrono::steady_clock::now() > fault_deadline) FAIL("garbage polls never latched the fault");
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    fake.set_garbage(false);
    driver->set_connected(false);
}

// Issue #528: a synchronous disconnect that lands while a synchronous connect
// is inside the wrapper's handshake (the gate holds its first reply) must not
// be dropped. Without transition_mutex_ thread B saw "not connected" twice and
// returned as a no-op while A stored true.
TEST_CASE("QHY Q-Focuser Driver - sync disconnect during sync connect is not dropped", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());

    alpacacore::test::ConnectHoldGate gate;
    fake.hold_next_reply(std::chrono::milliseconds(1));  // held until the gate opens, not for this time
    int connect_code = -1;
    std::thread a([&] { connect_code = alpacacore::test::worker_code_of([&] { driver->set_connected(true); }); });
    const bool held = gate.wait_entered(std::chrono::seconds(4));
    std::atomic<bool> b_returned{false};
    int disconnect_code = 0;
    std::thread b([&] {
        disconnect_code = alpacacore::test::worker_code_of([&] { driver->set_connected(false); });
        b_returned.store(true);
    });
    // Only a dropped disconnect returns while the connect is held: give it the time to do so. The wrapper reads in
    // 200 ms slices and drops a frame that a slice end cuts, so the hold ends in the middle of a slice.
    const bool dropped =
        alpacacore::test::wait_until([&] { return b_returned.load(); }, std::chrono::milliseconds(300));
    gate.release();
    a.join();
    b.join();

    CHECK(held);
    CHECK_FALSE(dropped);
    CHECK(connect_code == 0);  // not connects() == 1: a cut frame makes a correct driver send the handshake again
    CHECK(disconnect_code == 0);
    CHECK(driver->get_connected() == false);
    driver->set_connected(false);
}

// Issue #527 review (PR #531): an explicit Connected=false straight after the
// link loss, with no reconnect attempt in between, must still run the full
// teardown. The link-aware idempotency check saw false == false and returned
// early, leaving connected_ true and the firmware cache populated, which the
// management endpoint renders without a Connected check.
TEST_CASE("QHY Q-Focuser Driver - explicit disconnect after lost link clears state", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    UnpluggablePort port(fake);
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, port.path.string());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_device_firmware().has_value());

    port.unplug();
    wait_not_connected([&]() { driver->get_position(); });
    CHECK(driver->get_connected() == false);

    int disconnect_events = 0;
    alpacacore::test::CaseLogSink log_disconnect(alpacacore::logging::LogLevel::Info, [&](auto, auto message) {
        if (message == "Q-Focuser disconnected") ++disconnect_events;
    });
    driver->set_connected(false);
    CHECK(driver->get_connected() == false);
    CHECK(driver->get_device_firmware().has_value() == false);
    CHECK(disconnect_events == 1);
    // Only the first PUT has state left to tear down after the link loss.
    driver->set_connected(false);
    CHECK(disconnect_events == 1);
    // And a later Connected=true is a plain connect, not a stale-link reconnect.
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
}

// Issue #2262: the Q-Focuser's latch is now the shared util::SerialLink verdict. EBADF on its own fd stays a lost
// link (this wrapper already counted it), and an explicit disconnect() now clears the verdict as decision 0009
// rule 5 asks; before #2262 only the next connect() did, so link_alive() read false on a wrapper the client had
// already disconnected.
// Falsified by: qhy_qfocuser_protocol_wrapper.cpp disconnect() without link_.clear_loss() (the last CHECK fails), or
// transact_locked() writing through util::tty_write_all(serial_fd_, ...) instead of link_.write_all() (no latch).
TEST_CASE("QHY Q-Focuser wrapper - EBADF is a lost link and a disconnect clears the verdict",
          "[qhy][focuser][unit][link-lost][issue2262]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    alpacacore::vendor::qhy::QFocuserConnectionConfig config;
    config.serial_port = fake.slave_path();
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    (void)wrapper.connect(config);
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(wrapper.link_alive());
    REQUIRE(alpacacore::test::make_fd_unwritable(fd));

    require_alpaca_error([&]() { (void)wrapper.get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.is_connected());
    CHECK(alpacacore::test::fds_open_on(fake.slave_path()) == before);  // the port was released at the loss
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));

    wrapper.disconnect();
    CHECK(wrapper.link_alive());
}

// #2030, pinned hardware-free by #2040: the auto-detect probe treats a port that is not taking data as "not this
// device" within its bounded drains, even though the fake behind it would answer the handshake.
TEST_CASE("QHY Q-Focuser Driver - the probe skips a port that is not taking data", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserDeviceInfo info;
    REQUIRE(alpacacore::vendor::qhy::probe_qfocuser_port(fake.slave_path(), info));  // the fake answers
    REQUIRE(info.firmware == 20231207);

    alpacacore::test::StalledOutqGuard stalled;
    const auto started = std::chrono::steady_clock::now();
    alpacacore::vendor::qhy::QFocuserDeviceInfo stalled_info;
    CHECK_FALSE(alpacacore::vendor::qhy::probe_qfocuser_port(fake.slave_path(), stalled_info));
    // Two attempts, each one settle sleep and one 500 ms drain bound: well under the two 1.5 s reply windows
    // a probe that ignored the drain would spend, and the fake's handshake reply never counted.
    CHECK(std::chrono::steady_clock::now() - started < std::chrono::milliseconds(2500));
    CHECK(stalled_info.firmware == 0);
}

TEST_CASE("FakeQhyQFocuser - quiescent() holds only once every byte written is handled, kicks included",
          "[qhy][focuser][unit][fake]") {
    alpacacore::test::FakeQhyQFocuser fake;
    const int fd = ::open(fake.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    REQUIRE(fd >= 0);
    struct termios tty {};
    REQUIRE(::tcgetattr(fd, &tty) == 0);
    ::cfmakeraw(&tty);  // no echo of the fake's reply back to it
    REQUIRE(::tcsetattr(fd, TCSANOW, &tty) == 0);
    REQUIRE(alpacacore::test::wait_until([&] { return fake.quiescent(); }));
    alpacacore::test::ConnectHoldGate gate;
    fake.hold_next_reply(std::chrono::seconds(1));  // the next command is held inside its batch until release()

    const std::string bytes = "{\"cmd_id\":5}\n";
    REQUIRE(::write(fd, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size()));
    REQUIRE(gate.wait_entered(std::chrono::seconds(5)));
    CHECK_FALSE(fake.quiescent());  // the command is in hand and its kick not yet counted
    CHECK(fake.kicks() == 0);
    gate.release();
    REQUIRE(alpacacore::test::wait_until([&] { return fake.quiescent(); }));
    CHECK(fake.kicks() == 1);
    CHECK(fake.count("\"cmd_id\":5}") == 1);
    ::close(fd);
}

TEST_CASE("FakeQhyQFocuser - set_reply answers a command with the given text, or leaves it unanswered",
          "[qhy][focuser][unit][fake]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake, 300));

    fake.set_reply(5, "{\"idx\":5,\"pos\":42}");
    CHECK(wrapper.get_position() == 42);
    CHECK(wrapper.get_telemetry(300).voltage_v == Catch::Approx(12.5));  // only the command it names changes
    fake.set_reply(5, "");
    require_alpaca_error([&]() { (void)wrapper.get_position(); }, alpacacore::AlpacaError::DriverException);
    CHECK(fake.count("\"cmd_id\":5}") == 2);  // recorded, unanswered
}

TEST_CASE("QHY Q-Focuser Driver - Reply parser refuses junk after a value and a trailing comma",
          "[qhy][focuser][unit]") {
    using alpacacore::vendor::qhy::parse_qfocuser_reply;
    CHECK(parse_qfocuser_reply("{\"idx\":5 \"pos\":7}").empty());
    CHECK(parse_qfocuser_reply("{\"idx\":5,").empty());
}

TEST_CASE("QHY Q-Focuser wrapper - wire read skips a banner before the JSON reply", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake, 300));
    fake.set_reply(5, "boot notice\r\n{\"idx\":5,\"pos\":42}");

    CHECK(wrapper.get_position() == 42);
}

TEST_CASE("QHY Q-Focuser wrapper - a queried position discards an older buffered response", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_reply(1, R"({"idx":1,"id":"QF-test","version":20231207}{"idx":5,"pos":900})");
    fake.set_position(1200);
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));
    REQUIRE(alpacacore::test::wait_until([&] {
        int pending = 0;
        return ::ioctl(fake.keepalive_fd(), FIONREAD, &pending) == 0 && pending > 0;
    }));

    CHECK(wrapper.get_position() == 1200);
    CHECK(fake.count("\"cmd_id\":5}") == 1);
}

TEST_CASE("QHY Q-Focuser probe - publishes a printable device ID", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    // The firmware's opaque ID can carry raw control bytes rather than escaped JSON.
    fake.set_reply(1, R"({"idx":1,"id":"raw)"
                      "\x01"
                      R"(id","version":20231207})");
    alpacacore::vendor::qhy::QFocuserDeviceInfo info;

    REQUIRE(alpacacore::vendor::qhy::probe_qfocuser_port(fake.slave_path(), info));
    CHECK(info.id == "raw.id");
    CHECK(info.firmware == 20231207);
}

TEST_CASE("QHY Q-Focuser probe - requires a device ID in the version reply", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_reply(1, R"({"idx":1,"version":20231207})");
    alpacacore::vendor::qhy::QFocuserDeviceInfo info;

    CHECK_FALSE(alpacacore::vendor::qhy::probe_qfocuser_port(fake.slave_path(), info));
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("QHY Q-Focuser probe - discards a buffered version report from the previous session",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_reply(1, R"({"idx":1,"id":"previous","version":20231207}{"idx":1,"id":"stale","version":20230101})");
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(wrapper_config(fake)).id == "previous");
    wrapper.disconnect();
    REQUIRE(alpacacore::test::wait_until([&] {
        int pending = 0;
        return ::ioctl(fake.keepalive_fd(), FIONREAD, &pending) == 0 && pending > 0;
    }));
    fake.set_reply(1, R"({"idx":1,"id":"current","version":20241123})");

    alpacacore::vendor::qhy::QFocuserDeviceInfo info;
    REQUIRE(alpacacore::vendor::qhy::probe_qfocuser_port(fake.slave_path(), info));
    CHECK(info.id == "current");
    CHECK(info.firmware == 20241123);
}

TEST_CASE("QHY Q-Focuser probe - accepts a complete reply at the size limit and rejects a longer reply",
          "[qhy][focuser][unit]") {
    const std::size_t reply_size = GENERATE(256U, 257U);
    const std::string prefix = R"({"idx":1,"version":20231207,"id":")";
    const std::string suffix = R"("})";
    const std::string id(reply_size - prefix.size() - suffix.size(), 'Q');
    CAPTURE(reply_size);
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_reply(1, prefix + id + suffix);
    alpacacore::vendor::qhy::QFocuserDeviceInfo info;

    const bool found = alpacacore::vendor::qhy::probe_qfocuser_port(fake.slave_path(), info);
    CHECK(found == (reply_size == 256));
    CHECK(info.id == (found ? id : std::string()));
}

TEST_CASE("QHY Q-Focuser Driver - the probe refuses a node that is not a tty", "[qhy][focuser][unit]") {
    const auto path =
        std::filesystem::temp_directory_path() / ("alpacacore-qfocuser-not-a-tty-" + std::to_string(::getpid()));
    std::ofstream(path).put('\0');
    alpacacore::vendor::qhy::QFocuserDeviceInfo info;
    CHECK_FALSE(alpacacore::vendor::qhy::probe_qfocuser_port(path.string(), info));
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(path.string()));  // the probe claim went with the refusal
    std::filesystem::remove(path);
}

TEST_CASE("QHY Q-Focuser wrapper - a second connect while connected is InvalidOperation", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));

    require_alpaca_error([&]() { (void)wrapper.connect(wrapper_config(fake)); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(wrapper.is_connected());
    CHECK(fake.connects() == 1);
}

TEST_CASE("QHY Q-Focuser wrapper - a handshake that fails every attempt refuses with the last attempt's reason",
          "[qhy][focuser][unit]") {
    // Each attempt's exchange throws (a port that takes no data, #2030); the attempt is retried, then the connect
    // fails naming the reason, with the port released.
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    std::string message;
    {
        alpacacore::test::StalledOutqGuard stalled;
        CHECK(alpacacore::test::error_code_of([&]() { (void)wrapper.connect(wrapper_config(fake)); }, &message) ==
              alpacacore::AlpacaError::NotConnected);
    }
    CHECK(message.find("handshake failed after 3 attempts") != std::string::npos);
    CHECK(message.find("not taking data") != std::string::npos);
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("QHY Q-Focuser wrapper - handshake read loss is cleared between attempts and at refusal",
          "[qhy][focuser][unit][link-lost]") {
    const bool persistent = GENERATE(false, true);
    CAPTURE(persistent);
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    const auto config = wrapper_config(fake);
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    ScopedReplyReadError read_errors(EBADF, persistent ? 3 : 1);

    if (persistent) {
        require_alpaca_error([&] { (void)wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected);
        CHECK_FALSE(wrapper.is_connected());
        CHECK(alpacacore::test::fds_open_on(fake.slave_path()) == before);
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    } else {
        CHECK(wrapper.connect(config).firmware == 20231207);
        CHECK(wrapper.is_connected());
        CHECK(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    }
    CHECK(wrapper.link_alive());
    CHECK(fake.connects() == (persistent ? 3 : 2));
    CHECK(read_errors.remaining() == 0);
}

TEST_CASE("QHY Q-Focuser wrapper - a non-loss read error preserves the live reply", "[qhy][focuser][unit][link-lost]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));
    fake.set_position(1200);
    ScopedReplyReadError read_error(EINVAL, 1);

    CHECK(wrapper.get_position() == 1200);
    CHECK(read_error.remaining() == 0);
    CHECK(wrapper.is_connected());
    CHECK(wrapper.link_alive());
}

TEST_CASE("QHY Q-Focuser wrapper - a position or telemetry reply missing its fields is a DriverException",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));

    fake.set_reply(5, "{\"idx\":5}");
    std::string message;
    CHECK(alpacacore::test::error_code_of([&]() { (void)wrapper.get_position(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "Q-Focuser position reply missing \"pos\"");

    fake.set_reply(5, "{\"idx\":5,\"pos\":\"\"}");
    CHECK(alpacacore::test::error_code_of([&]() { (void)wrapper.get_position(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "Q-Focuser position reply missing \"pos\"");

    fake.set_reply(4, "{\"idx\":4,\"o_t\":23881,\"c_t\":18727}");
    CHECK(alpacacore::test::error_code_of([&]() { (void)wrapper.get_telemetry(500); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "Q-Focuser telemetry reply missing o_t/c_t/c_r");
    CHECK(wrapper.link_alive());
}

TEST_CASE("QHY Q-Focuser wrapper - the no-probe temperature boundary is excluded", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));

    const auto [temperature_milli_c, probe_present] =
        GENERATE(table<int, bool>({{-60001, false}, {-60000, false}, {-59999, true}}));
    CAPTURE(temperature_milli_c);
    fake.set_external_temperature_milli(temperature_milli_c);
    CHECK(wrapper.get_telemetry(500).external_probe_present == probe_present);
}

TEST_CASE("QHY Q-Focuser wrapper - a reply without idx is skipped for the one that follows it",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));

    fake.set_reply(5, "{\"debug\":8}{\"idx\":5,\"pos\":7}");
    CHECK(wrapper.get_position() == 7);
}

TEST_CASE("QHY Q-Focuser wrapper - a write that fails without a loss is a DriverException and keeps the link",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    (void)wrapper.connect(wrapper_config(fake));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_full(fd));  // the command write meets ENOSPC

    std::string message;
    CHECK(alpacacore::test::error_code_of([&]() { (void)wrapper.get_position(); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("Q-Focuser write failed") != std::string::npos);
    CHECK(wrapper.link_alive());
    CHECK(wrapper.is_connected());
}

TEST_CASE("QHY Q-Focuser wrapper - a reply read that fails is a lost link at once, with no second kick",
          "[qhy][focuser][unit][link-lost]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    const auto before = alpacacore::test::fds_open_on(fake.slave_path());
    (void)wrapper.connect(wrapper_config(fake));
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(fake.slave_path()));
    REQUIRE(fd >= 0);
    // The connect's reply goes out before the fake counts the kick that followed its command: count only once the
    // fake has handled every byte the connect wrote.
    REQUIRE(alpacacore::test::wait_until([&] { return fake.quiescent(); }));
    const int kicks_before = fake.kicks();
    // Writes still reach the fake; the reply read meets EBADF.
    REQUIRE(alpacacore::test::replace_fd_on_tty(fd, fake.slave_path(), O_WRONLY));

    require_alpaca_error([&]() { (void)wrapper.get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK(alpacacore::test::wait_until([&] { return fake.kicks() == kicks_before + 1; }));
    // A read failure that did not end the exchange would re-kick before the loss was seen.
    CHECK_FALSE(
        alpacacore::test::wait_until([&] { return fake.kicks() > kicks_before + 1; }, std::chrono::milliseconds(300)));
}

TEST_CASE("QHY Q-Focuser wrapper - a link lost during either kick reports NotConnected",
          "[qhy][focuser][unit][link-lost]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    auto config = wrapper_config(fake);
    config.serial_timeout_ms = 600;
    (void)wrapper.connect(config);
    int failing_kick = 1;
    SECTION("the first kick fails while the normal reply is available") {}
    SECTION("the fallback kick fails after an empty read") {
        fake.set_reply(5, "");
        failing_kick = 2;
    }

    // Latch a write-side loss while the fake tty remains open and readable.
    struct FailKick {
        using WriteFn = alpacacore::util::TtyWriteFn;
        WriteFn previous;

        explicit FailKick(int index) {
            kicks() = 0;
            failure_index() = index;
            previous = alpacacore::util::tty_write_syscall_for_testing().exchange(write);
        }
        ~FailKick() { alpacacore::util::tty_write_syscall_for_testing().store(previous); }
        static int& kicks() {
            static thread_local int count = 0;
            return count;
        }
        static int& failure_index() {
            static thread_local int index = 0;
            return index;
        }
        static ssize_t write(int fd, const void* data, std::size_t size) {
            if (size == 1 && *static_cast<const char*>(data) == '\n' && ++kicks() == failure_index()) {
                errno = EBADF;
                return -1;
            }
            return ::write(fd, data, size);
        }
    } fail_kick(failing_kick);

    require_alpaca_error([&] { (void)wrapper.get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(wrapper.link_alive());
}

TEST_CASE("QHY Q-Focuser wrapper - a repeated idx with no fresh reply returns the first match when the window ends",
          "[qhy][focuser][unit]") {
    // #2042: the second position exchange in a row keeps its first match and waits kFreshReplyWaitMs (50 ms) for
    // a fresh one. The pty fake is not one behind and answers once, so no fresh reply ever comes: the window ends
    // and the first match stands, whenever the reply arrives inside the 3 s reply deadline.
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));

    CHECK(wrapper.get_position() == 1000);
    REQUIRE(alpacacore::test::wait_until([&] { return fake.quiescent(); }));
    const int kicks_before_fallback = fake.kicks();
    fake.set_position(1200);
    CHECK(wrapper.get_position() == 1200);
    CHECK(fake.count("\"cmd_id\":5}") == 2);
    // Its own kick and no other: the window's end sends none.
    CHECK(alpacacore::test::wait_until([&] { return fake.kicks() == kicks_before_fallback + 1; }));
    CHECK_FALSE(alpacacore::test::wait_until([&] { return fake.kicks() > kicks_before_fallback + 1; },
                                             std::chrono::milliseconds(300)));

    // The fallback's idx still counts as the last reply. Another position
    // query must wait for the fresh match after the previous position.
    fake.set_reply(5, R"({"idx":5,"pos":1200}{"idx":5,"pos":1300})");
    CHECK(wrapper.get_position() == 1300);
}

TEST_CASE("QHY Q-Focuser wrapper - only a repeated position query skips the first matching reply",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));

    fake.set_reply(5, R"({"idx":5,"pos":1000}{"idx":5,"pos":1100})");
    CHECK(wrapper.get_position() == 1000);

    // The same query now reads one stale position before the fresh one. Any
    // response after that belongs outside this exchange.
    fake.set_reply(5, R"({"idx":5,"pos":1000}{"idx":5,"pos":1200}{"idx":5,"pos":1300})");
    CHECK(wrapper.get_position() == 1200);
}

TEST_CASE("QHY Q-Focuser wrapper - a successful first handshake uses the short settle delay", "[qhy][focuser][unit]") {
    using namespace std::chrono_literals;
    const bool discovery = GENERATE(false, true);
    CAPTURE(discovery);
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    alpacacore::vendor::qhy::QFocuserDeviceInfo info;

    // A device that answers at once needs only the 100 ms first settle.
    // Save the 500 ms delay for retrying a failed handshake.
    const auto started = std::chrono::steady_clock::now();
    if (discovery) {
        REQUIRE(alpacacore::vendor::qhy::probe_qfocuser_port(fake.slave_path(), info));
    } else {
        info = wrapper.connect(wrapper_config(fake));
    }
    CHECK(std::chrono::steady_clock::now() - started < 350ms);
    CHECK(info.firmware == 20231207);
    CHECK(fake.connects() == 1);
}

TEST_CASE("QHY Q-Focuser probe - sends only the version request bytes and its kick", "[qhy][focuser][unit]") {
    struct CheckWriteLength {
        CheckWriteLength() : previous(alpacacore::util::tty_write_syscall_for_testing().exchange(write)) {}
        ~CheckWriteLength() { alpacacore::util::tty_write_syscall_for_testing().store(previous); }

        static ssize_t write(int fd, const void* bytes, std::size_t size) {
            constexpr auto request_size = std::string_view(R"({"cmd_id":1})").size();
            if (size != request_size && size != 1) {
                errno = EINVAL;
                return -1;
            }
            return ::write(fd, bytes, size);
        }

        alpacacore::util::TtyWriteFn previous;
    } check_write_length;
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserDeviceInfo info;

    REQUIRE(alpacacore::vendor::qhy::probe_qfocuser_port(fake.slave_path(), info));
    CHECK(info.firmware == 20231207);
    CHECK(fake.connects() == 1);
}

TEST_CASE("QHY Q-Focuser wrapper - an unanswered position request does not spin on the tty", "[qhy][focuser][unit]") {
    using namespace std::chrono_literals;
    const auto thread_cpu_time = [] {
        timespec sample{};
        REQUIRE(::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &sample) == 0);
        return std::chrono::seconds(sample.tv_sec) + std::chrono::nanoseconds(sample.tv_nsec);
    };
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    auto config = wrapper_config(fake);
    config.serial_timeout_ms = 300;
    (void)wrapper.connect(config);
    fake.set_reply(5, "");

    const auto started = thread_cpu_time();
    require_alpaca_error([&] { (void)wrapper.get_position(); }, alpacacore::AlpacaError::DriverException);
    const auto consumed = thread_cpu_time() - started;
    CHECK(consumed < 60ms);
    CHECK(wrapper.link_alive());
}

// A command's read, not a position read: since #3244 a state-poll read (position, telemetry) waits at most
// kGiveWayCheckMs per poll() so it can give way to a waiting command.
TEST_CASE("QHY Q-Focuser wrapper - the first command read uses the ordinary kick slice", "[qhy][focuser][unit]") {
    const int transaction_timeout = GENERATE(70, 600);
    CAPTURE(transaction_timeout);
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    auto config = wrapper_config(fake);
    config.serial_timeout_ms = transaction_timeout;
    (void)wrapper.connect(config);

    int first_wait_ms = -1;
    {
        QFocuserReadWaitWatch watch(first_wait_ms);
        wrapper.set_reverse(false);
    }
    // This is the budget passed to poll(), not the response's elapsed time.
    // The ordinary 200 ms slice loses its initial fractional millisecond
    // when the reader converts the time remaining to whole milliseconds.
    CHECK(first_wait_ms >= 100);
    CHECK(first_wait_ms <= 199);
}

TEST_CASE("QHY Q-Focuser wrapper - a reply fragment cannot finish after its read slice", "[qhy][focuser][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    auto config = wrapper_config(fake);
    config.serial_timeout_ms = 2000;
    (void)wrapper.connect(config);
    fake.set_reply(5, "");
    // The fake counts the proactive kick and then the fallback kick that the wrapper writes when its 200 ms
    // slice ends with no complete object. That second kick is the slice boundary: no sleep stands in for it.
    REQUIRE(alpacacore::test::wait_until([&] { return fake.quiescent(); }));
    const int kicks_before = fake.kicks();

    auto sender = std::async(std::launch::async, [&] {
        if (!alpacacore::test::wait_until([&] { return fake.count("\"cmd_id\":5}") == 1; }, 5s)) return false;
        fake.send_raw(R"({"idx":5,"pos":1200)");
        if (!alpacacore::test::wait_until([&] { return fake.kicks() >= kicks_before + 2; }, 5s)) return false;
        fake.send_raw("}");
        fake.send_raw(R"({"idx":5,"pos":1300})");
        return true;
    });

    // The first object's terminator misses the 200 ms read slice. Only the
    // complete object on the next slice can answer the request.
    CHECK(wrapper.get_position() == 1300);
    CHECK(sender.get());
}

TEST_CASE("QHY Q-Focuser wrapper - a fresh position past the reply window does not replace the first match",
          "[qhy][focuser][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    (void)wrapper.connect(wrapper_config(fake));
    REQUIRE(wrapper.get_position() == 1000);
    fake.set_reply(5, R"({"idx":5,"pos":1200})");

    std::promise<void> first_match;
    auto first_match_seen = first_match.get_future();
    alpacacore::test::CaseLogSink observe(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view message) {
        if (message == R"(Q-Focuser reply: {"idx":5,"pos":1200})") first_match.set_value();
    });
    auto delayed = std::async(std::launch::async, [&] {
        if (first_match_seen.wait_for(2s) != std::future_status::ready) return false;
        std::this_thread::sleep_for(67ms);
        fake.send_raw(R"({"idx":5,"pos":1300})");
        return true;
    });

    // In the 50 ms fresh-reply window an otherwise valid reply replaces the first match.
    // This reply comes later, even though it is well within the ordinary serial read slice.
    CHECK(wrapper.get_position() == 1200);
    CHECK(delayed.get());
}

TEST_CASE("QHY Q-Focuser Driver - a MaxStep below 1 reads 1", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserSettings settings;
    settings.max_step = 0;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path(), settings);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    CHECK(driver->get_max_step() == 1);
    driver->set_connected(false);
}

TEST_CASE("QHY Q-Focuser Driver - TempComp reads false while connected", "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    CHECK_FALSE(driver->get_temp_comp_available());
    CHECK_FALSE(driver->get_temp_comp());
    driver->set_connected(false);
}

TEST_CASE("QHY Q-Focuser Driver - a setting the unit leaves unanswered refuses the connect and releases the port",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    fake.set_reply(7, "");  // the reverse setting goes unanswered
    auto driver =
        alpacacore::vendor::qhy::create_qhy_focuser_deferred(0, [&fake] { return wrapper_config(fake, 200); }, {});

    std::string message;
    CHECK(alpacacore::test::error_code_of([&]() { driver->set_connected(true); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("timed out waiting for reply to {\"cmd_id\":7") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("QHY Q-Focuser Driver - destruction joins a completed Connect and releases the serial port",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    const auto port = fake.slave_path();
    {
        auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, port);
        driver->connect();
        REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
        REQUIRE(driver->get_connected());
        REQUIRE(alpacacore::util::is_serial_port_in_use(port));
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

TEST_CASE("QHY Q-Focuser Driver - destruction skips Disconnect after the connection is already closed",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());
    driver->set_connected(true);
    driver->set_connected(false);
    REQUIRE_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));

    pthread_mutex_t* transition_lock = nullptr;
    {
        alpacacore::test::QhyMutexWatch capture;
        driver->set_connected(false);
        transition_lock = capture.state_lock;
    }
    REQUIRE(transition_lock != nullptr);

    alpacacore::test::QhyMutexWatch watch(transition_lock);
    driver.reset();
    CHECK(watch.state_lock_entries == 0);
}

TEST_CASE("QHY Q-Focuser Driver - destroying a connected driver whose disconnect throws does not throw",
          "[qhy][focuser][unit]") {
    // The teardown runs no wire exchange that can throw; the log line it ends with can, through the sink.
    struct SinkGuard {
        alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
        alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
        ~SinkGuard() {
            alpacacore::logging::set_log_sink(previous);
            alpacacore::logging::set_log_level(level);
        }
    } sink_guard;
    alpacacore::test::FakeQhyQFocuser fake;
    auto driver = alpacacore::vendor::qhy::create_qhy_focuser(0, fake.slave_path());
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    std::vector<std::string> warnings;
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (message == "Q-Focuser disconnected") throw std::runtime_error("the sink refused the line");
            if (level == alpacacore::logging::LogLevel::Warn) warnings.emplace_back(message);
        });
    REQUIRE_NOTHROW(driver.reset());
    CHECK(std::find(warnings.begin(), warnings.end(),
                    "Error during Q-Focuser destruction: the sink refused the line") != warnings.end());
}

TEST_CASE("QHY Q-Focuser wrapper - every exchange before a connect is NotConnected and sends nothing",
          "[qhy][focuser][unit]") {
    alpacacore::test::FakeQhyQFocuser fake;
    alpacacore::vendor::qhy::QFocuserProtocolWrapper wrapper;
    require_alpaca_error([&]() { (void)wrapper.get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)wrapper.get_telemetry(100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.halt(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(fake.commands().empty());
}
