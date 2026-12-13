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

// Serial-port ownership for the iOptron serial wrappers (issue #1202): the
// mount (serial path), the iEAF / iAFS focuser and the iEFW filter wheel open
// their ports through util::SerialLink. A port another connected device holds
// is refused with its name, a connected wrapper holds its port until it
// disconnects, a port retuned to a blocking read cannot hang a command or
// Disconnect, and the three auto-detect probes (all matching the same
// Prolific chip class) wait for each other instead of sharing a port.

#include <alpacacore/util/device_location_store.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/ioptron/ioptron_filterwheel_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ieaf_focuser_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ieaf_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_iefw_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_ifr_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <future>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "device_location_test_dir.h"
#include "driver_rig.h"
#include "fake_ioptron_ieaf.h"
#include "fake_ioptron_ifr.h"
#include "fake_ioptron_mount.h"
#include "fake_pty_write.h"
#include "fake_usb_serial_tree.h"

namespace {

namespace ioptron = alpacacore::vendor::ioptron;
using alpacacore::util::is_serial_port_in_use;
using alpacacore::util::SerialClaimKind;
using alpacacore::util::SerialPortClaim;

// One iOptron serial device behind a pty: answers :MountInfo# as a mount when
// given a model code, :DeviceInfo# as an iEFW / iEAF when given a model code,
// and the iEFW's :WP# / :FW1# / :WF / :WM. A mount answers any other query
// with "0#"; a wheel or focuser stays silent. set_silent() stops every reply,
// which is what leaves a reader waiting on a retuned port.
class FakeIoptronSerial {
public:
    FakeIoptronSerial(std::string mount_code, int device_model)
        : pty_("FakeIoptronSerial"), mount_code_(std::move(mount_code)), device_model_(device_model) {
        th_ = std::thread([this] { run(); });
    }
    ~FakeIoptronSerial() {
        stop_.store(true);
        th_.join();
    }
    FakeIoptronSerial(const FakeIoptronSerial&) = delete;
    FakeIoptronSerial& operator=(const FakeIoptronSerial&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }
    int master_fd() const { return pty_.master_fd(); }
    int keepalive_fd() const { return pty_.keepalive_fd(); }
    void set_silent(bool silent) { silent_.store(silent); }

private:
    void run() {
        std::string pending;
        char buf[64];
        while (!stop_.load()) {
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            if (::poll(&pfd, 1, 20) <= 0) continue;
            const ssize_t n = ::read(pty_.master_fd(), buf, sizeof(buf));
            for (ssize_t i = 0; i < n; ++i) {
                if (pending.empty() && buf[i] != ':') continue;
                pending += buf[i];
                if (buf[i] == '#') {
                    handle(pending);
                    pending.clear();
                }
            }
        }
    }

    void handle(const std::string& cmd) {
        if (silent_.load()) return;
        std::string reply;
        char b[40] = {};
        if (cmd == ":MountInfo#") {
            reply = mount_code_;  // 4 digits, no '#', as the firmware sends
        } else if (cmd == ":DeviceInfo#" && device_model_ != 0) {
            std::snprintf(b, sizeof(b), "%+06d%02d%04d#", 0, device_model_, 100);
            reply = b;
        } else if (device_model_ != 0 && cmd == ":WP#") {
            reply = "00#";
        } else if (device_model_ != 0 && cmd == ":FW1#") {
            reply = "210101210101#";
        } else if (device_model_ != 0 && cmd.rfind(":WF", 0) == 0) {
            reply = "+00000#";
        } else if (device_model_ != 0 && cmd.rfind(":WM", 0) == 0) {
            reply = "1";
        } else if (!mount_code_.empty()) {
            reply = "0#";
        }
        if (!reply.empty()) alpacacore::test::pty_write_bounded(pty_.master_fd(), reply, stop_);
    }

    alpacacore::test::PtyPair pty_;
    std::string mount_code_;
    int device_model_;
    std::thread th_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> silent_{false};
};

speed_t line_speed(int fd) {
    struct termios tty {};
    REQUIRE(tcgetattr(fd, &tty) == 0);
    return cfgetospeed(&tty);
}

void set_line_speed(int fd, speed_t speed) {
    struct termios tty {};
    REQUIRE(tcgetattr(fd, &tty) == 0);
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);
    REQUIRE(tcsetattr(fd, TCSANOW, &tty) == 0);
}

// What the #1202 GPS scanner did to a live port: another baud, and a read
// that blocks until a byte arrives.
void retune_to_blocking_read(int fd) {
    struct termios tty {};
    REQUIRE(tcgetattr(fd, &tty) == 0);
    cfsetispeed(&tty, B9600);
    cfsetospeed(&tty, B9600);
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;
    REQUIRE(tcsetattr(fd, TCSANOW, &tty) == 0);
}

// The exception text of fn(), or "" when it did not throw.
std::string thrown_message(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

// Runs fn on a thread and reports whether it finished within budget. On a
// miss, feeds the pty bytes until it does, so a parked read() (the bug this
// file guards against) cannot hang the test binary.
bool finishes_within(const std::function<void()>& fn, std::chrono::milliseconds budget, int master_fd) {
    std::promise<void> done;
    auto finished = done.get_future();
    std::thread worker([&] {
        try {
            fn();
        } catch (...) {
        }
        done.set_value();
    });
    const bool on_time = finished.wait_for(budget) == std::future_status::ready;
    while (finished.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
        const char release[] = "0#";
        (void)!::write(master_fd, release, 2);
    }
    worker.join();
    return on_time;
}

ioptron::ConnectionInfo mount_serial(const std::string& path) {
    ioptron::ConnectionInfo info;
    info.type = ioptron::ConnectionType::Serial;
    info.port_path = path;
    info.baud_rate = 115200;
    return info;
}

}  // namespace

// --- Mount (serial path of the shared protocol wrapper) ---

TEST_CASE("iOptron serial discovery releases the probe claim when the model request cannot be written",
          "[ioptron][telescope][serial][probe-write]") {
    alpacacore::test::PtyIoptronMount mount("0025");
    {
        auto& syscall = alpacacore::util::tty_write_syscall_for_testing();
        const auto previous = syscall.exchange([](int, const void*, std::size_t) -> ssize_t {
            errno = EIO;
            return -1;
        });
        struct Restore {
            alpacacore::util::TtyWriteFn previous;
            ~Restore() { alpacacore::util::tty_write_syscall_for_testing().store(previous); }
        } restore{previous};
        CHECK(ioptron::probe_ioptron_serial_port(mount.slave_path()).empty());
    }
    CHECK(mount.model().count(":MountInfo#") == 0);
    CHECK_FALSE(is_serial_port_in_use(mount.slave_path()));
    CHECK(ioptron::probe_ioptron_serial_port(mount.slave_path()) == "0025");
    CHECK(mount.model().count(":MountInfo#") == 1);
}

TEST_CASE("iOptron serial discovery discards stale model bytes before probing", "[ioptron][telescope][serial]") {
    FakeIoptronSerial mount("0025", 0);
    constexpr char stale_model[] = "0036";
    constexpr int stale_length = sizeof(stale_model) - 1;
    REQUIRE(::write(mount.master_fd(), stale_model, stale_length) == stale_length);
    REQUIRE(alpacacore::test::wait_until([&] {
        int queued = 0;
        return ::ioctl(mount.keepalive_fd(), FIONREAD, &queued) == 0 && queued == stale_length;
    }));

    CHECK(ioptron::probe_ioptron_serial_port(mount.slave_path()) == "0025");
}

// Falsified by: skipping the iEAF probe's receive flush and accepting an earlier identity.
TEST_CASE("iOptron iEAF discovery discards an old identity already queued on the serial port",
          "[ioptron][focuser][serial]") {
    FakeIoptronSerial mount("", 2);
    constexpr char stale_identity[] = "+01234020999#";
    constexpr int stale_length = sizeof(stale_identity) - 1;
    REQUIRE(::write(mount.master_fd(), stale_identity, stale_length) == stale_length);
    REQUIRE(alpacacore::test::wait_until([&] {
        int queued = 0;
        return ::ioctl(mount.keepalive_fd(), FIONREAD, &queued) == 0 && queued == stale_length;
    }));

    ioptron::IeafDeviceInfo info;
    REQUIRE(ioptron::probe_ieaf_port(mount.slave_path(), info));
    CHECK(info.position == 0);
    CHECK(info.model == 2);
    CHECK(info.firmware == 100);
}

namespace {

std::chrono::steady_clock::duration probe_retry_delay(const std::function<void()>& probe, bool fail_first) {
    static std::atomic<int> write_attempts{0};
    static std::chrono::steady_clock::time_point first_write;
    static std::chrono::steady_clock::time_point retry_write;
    static bool fail_first_write;
    fail_first_write = fail_first;
    write_attempts.store(0);
    auto& syscall = alpacacore::util::tty_write_syscall_for_testing();
    const auto previous = syscall.exchange([](int fd, const void* data, std::size_t size) -> ssize_t {
        if (write_attempts.fetch_add(1) == 0) {
            first_write = std::chrono::steady_clock::now();
            if (fail_first_write) {
                errno = EIO;
                return -1;
            }
        } else {
            retry_write = std::chrono::steady_clock::now();
        }
        return ::write(fd, data, size);
    });
    struct Restore {
        alpacacore::util::TtyWriteFn previous;
        ~Restore() { alpacacore::util::tty_write_syscall_for_testing().store(previous); }
    } restore{previous};

    probe();
    REQUIRE(write_attempts.load() == 2);
    return retry_write - first_write;
}

}  // namespace

// Falsified by: dropping the discovery write or reversing the first and retry delays.
TEST_CASE("iOptron iEAF discovery retries after its first identity request cannot be written",
          "[ioptron][focuser][serial][probe-write]") {
    alpacacore::test::FakeIoptronIeaf fake;
    ioptron::IeafDeviceInfo info;
    const auto delay = probe_retry_delay([&] { REQUIRE(ioptron::probe_ieaf_port(fake.slave_path(), info)); }, true);
    CHECK(delay >= std::chrono::milliseconds(750));
    CHECK(fake.connects() == 1);
    CHECK(info.model == 2);
    CHECK_FALSE(is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: dropping the write, reversing retry delays, or waiting for byte 33 of a discovery reply.
TEST_CASE("iOptron iFR discovery retries a failed write or a full unterminated reply",
          "[ioptron][ifr][serial][probe-write]") {
    const bool fail_first = GENERATE(false, true);
    CAPTURE(fail_first);
    alpacacore::test::FakeIoptronIfr fake;
    if (!fail_first) fake.override_reply(":DeviceInfo#", std::string(32, '0'));
    ioptron::IfrDeviceInfo info;
    const auto delay =
        probe_retry_delay([&] { REQUIRE(ioptron::probe_ifr_port(fake.slave_path(), info)); }, fail_first);
    CHECK(delay >= std::chrono::milliseconds(750));
    CHECK(delay < std::chrono::milliseconds(2500));  // the 32-byte cap ends the read before its 2-second timeout
    CHECK(fake.handshakes() == (fail_first ? 1 : 2));
    CHECK(info.model == 5);
    CHECK_FALSE(is_serial_port_in_use(fake.slave_path()));
}

namespace {

void check_preserves_input_on_other_tty(int fd, const std::function<void()>& connect) {
    alpacacore::test::PtyPair unrelated("unrelated tty");
    const int original_flags = fcntl(fd, F_GETFD);
    const int saved_fd = original_flags >= 0 ? fcntl(fd, F_DUPFD_CLOEXEC, 43) : -1;
    REQUIRE((original_flags >= 0 ? saved_fd >= 0 : errno == EBADF));
    struct RestoreFd {
        int target;
        int backup;
        int flags;

        ~RestoreFd() {
            if (backup >= 0) {
                (void)dup2(backup, target);
                (void)fcntl(target, F_SETFD, flags);
                close(backup);
            } else {
                close(target);
            }
        }
    } restore{fd, saved_fd, original_flags};
    REQUIRE(dup2(unrelated.keepalive_fd(), fd) == fd);

    constexpr std::string_view queued = "unrelated reply";
    const int queued_size = static_cast<int>(queued.size());
    const int master = unrelated.master_fd() == fd ? saved_fd : unrelated.master_fd();
    const std::atomic<bool> stop{false};
    REQUIRE(alpacacore::test::pty_write_bounded(master, queued.data(), queued.size(), stop) == queued.size());
    int ready = 0;
    REQUIRE(alpacacore::test::wait_until([&] { return ioctl(fd, FIONREAD, &ready) == 0 && ready == queued_size; }));

    connect();
    REQUIRE(ioctl(fd, FIONREAD, &ready) == 0);
    CHECK(ready == queued_size);
}

}  // namespace

// Falsified by: flushing a different descriptor when the iEAF serial link is opened.
TEST_CASE("iOptron iEAF serial connect preserves queued input on another tty", "[ioptron][focuser][serial][fake]") {
    const int fd = GENERATE(0, 42);
    CAPTURE(fd);
    alpacacore::test::FakeIoptronIeaf fake;
    check_preserves_input_on_other_tty(fd, [&] {
        ioptron::IeafProtocolWrapper wrapper;
        ioptron::IeafConnectionConfig config;
        config.serial_port = fake.slave_path();
        REQUIRE(wrapper.connect(config).model == 2);
    });
    CHECK_FALSE(is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: leaving the port at its previous baud or flushing a descriptor other than the iFR link.
TEST_CASE("iOptron iFR serial connect configures its port and preserves input on another tty",
          "[ioptron][ifr][serial][fake]") {
    const int fd = GENERATE(0, 42);
    CAPTURE(fd);
    FakeIoptronSerial fake("", 5);
    set_line_speed(fake.keepalive_fd(), B9600);
    check_preserves_input_on_other_tty(fd, [&] {
        const auto link = ioptron::IfrLink::acquire({fake.slave_path()});
        REQUIRE(link->info().model == 5);
        CHECK(line_speed(fake.keepalive_fd()) == B115200);
        CHECK(is_serial_port_in_use(fake.slave_path()));
    });
    CHECK_FALSE(is_serial_port_in_use(fake.slave_path()));
}

// Falsified by: skipping the receive flush before a regular serial status request.
TEST_CASE("iOptron mount serial discards a queued reply before the next query",
          "[ioptron][telescope][serial][late-reply]") {
    alpacacore::test::PtyIoptronMount mount("0036");
    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    REQUIRE(wrapper.connect(mount_serial(mount.slave_path())));

    const std::string position_reply = "+0000000000000000001#";
    mount.model().set_position_reply(position_reply + position_reply);
    CHECK_NOTHROW((void)wrapper.get_position());
    CHECK(alpacacore::test::wait_until([&] {
        int queued = 0;
        return ::ioctl(mount.keepalive_fd(), FIONREAD, &queued) == 0 &&
               queued == static_cast<int>(position_reply.size());
    }));

    CHECK(wrapper.get_status().is_tracking);
    CHECK(mount.model().count(":GLS#") == 1);
    wrapper.disconnect();
}

// Falsified by: treating '#' as the end of the serial blind-command drain.
TEST_CASE("iOptron mount serial drains a blind reply past a hash until the line is idle",
          "[ioptron][telescope][serial][late-reply]") {
    alpacacore::test::PtyIoptronMount mount("0036");
    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    REQUIRE(wrapper.connect(mount_serial(mount.slave_path())));

    // Use a harmless read command to simulate a terminated reply followed by a stray
    // acknowledgment. Inspect the queue before a later query can flush it.
    mount.model().set_position_reply("1#1");
    CHECK_NOTHROW(wrapper.send_command_blind(":GEP"));
    CHECK(mount.model().count(":GEP#") == 1);
    int queued = -1;
    CHECK(::ioctl(mount.keepalive_fd(), FIONREAD, &queued) == 0);
    CHECK(queued == 0);
    wrapper.disconnect();
}

TEST_CASE("iOptron mount serial - a port another connected device holds is refused with its name",
          "[ioptron][serial][issue1202]") {
    alpacacore::test::PtyPair pty("ioptron-mount-refuse");
    set_line_speed(pty.keepalive_fd(), B9600);
    auto other = SerialPortClaim::acquire(pty.slave_path(), SerialClaimKind::Link, "Other device");
    REQUIRE(other);

    auto driver = ioptron::create_ioptron_telescope(0, mount_serial(pty.slave_path()));
    const std::string error = thrown_message([&] { driver->set_connected(true); });
    INFO(error);
    CHECK(error.find("Other device") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(line_speed(pty.keepalive_fd()) == B9600);  // never opened, never retuned
}

TEST_CASE("iOptron mount serial - holds its port while connected and releases it on disconnect",
          "[ioptron][serial][issue1202]") {
    alpacacore::test::PtyPair pty("ioptron-mount-hold");
    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    REQUIRE(wrapper.connect(mount_serial(pty.slave_path())));
    CHECK(is_serial_port_in_use(pty.slave_path()));
    wrapper.disconnect();
    CHECK_FALSE(is_serial_port_in_use(pty.slave_path()));
    // TIOCNXCL went with the close: the port opens again.
    CHECK(wrapper.connect(mount_serial(pty.slave_path())));
    wrapper.disconnect();
}

TEST_CASE("iOptron mount serial - a command on a port retuned to VMIN=1 times out and the settings come back",
          "[ioptron][serial][issue1202]") {
    alpacacore::test::PtyPair pty("ioptron-mount-retune");  // a mount that never answers
    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    REQUIRE(wrapper.connect(mount_serial(pty.slave_path())));
    retune_to_blocking_read(pty.keepalive_fd());

    std::string error;
    CHECK(finishes_within([&] { error = thrown_message([&] { (void)wrapper.send_command(":GLS", true, 500); }); },
                          std::chrono::seconds(3), pty.master_fd()));
    CHECK_FALSE(error.empty());
    CHECK(line_speed(pty.keepalive_fd()) == B115200);  // the timed-out read put the line back
    CHECK(finishes_within([&] { wrapper.disconnect(); }, std::chrono::seconds(3), pty.master_fd()));
    CHECK_FALSE(is_serial_port_in_use(pty.slave_path()));
}

// --- iEAF / iAFS focuser ---

TEST_CASE("iOptron iEAF serial - a port another connected device holds is refused with its name",
          "[ioptron][serial][issue1202]") {
    alpacacore::test::PtyPair pty("ioptron-ieaf-refuse");
    set_line_speed(pty.keepalive_fd(), B9600);
    auto other = SerialPortClaim::acquire(pty.slave_path(), SerialClaimKind::Link, "Other device");
    REQUIRE(other);

    auto driver = ioptron::create_ieaf_focuser(0, pty.slave_path());
    const std::string error = thrown_message([&] { driver->set_connected(true); });
    INFO(error);
    CHECK(error.find("Other device") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(line_speed(pty.keepalive_fd()) == B9600);
}

TEST_CASE("iOptron iEAF serial - holds its port while connected and releases it on disconnect",
          "[ioptron][serial][issue1202]") {
    alpacacore::test::FakeIoptronIeaf fake;
    auto driver = ioptron::create_ieaf_focuser(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(is_serial_port_in_use(fake.slave_path()));
    driver->set_connected(false);
    CHECK_FALSE(is_serial_port_in_use(fake.slave_path()));
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("iOptron iEAF serial - a status read on a port retuned to VMIN=1 times out and the settings come back",
          "[ioptron][serial][issue1202]") {
    FakeIoptronSerial fake("", 2);
    ioptron::IeafProtocolWrapper wrapper;
    ioptron::IeafConnectionConfig cfg;
    cfg.serial_port = fake.slave_path();
    cfg.serial_timeout_s = 1;
    REQUIRE(wrapper.connect(cfg).model == 2);
    fake.set_silent(true);
    retune_to_blocking_read(fake.keepalive_fd());

    std::string error;
    CHECK(finishes_within([&] { error = thrown_message([&] { (void)wrapper.get_status(); }); }, std::chrono::seconds(4),
                          fake.master_fd()));
    CHECK_FALSE(error.empty());
    CHECK(line_speed(fake.keepalive_fd()) == B115200);
    CHECK(finishes_within([&] { wrapper.disconnect(); }, std::chrono::seconds(3), fake.master_fd()));
    CHECK_FALSE(is_serial_port_in_use(fake.slave_path()));
}

// --- iEFW filter wheel ---

TEST_CASE("iOptron iEFW serial - a port another connected device holds is refused with its name",
          "[ioptron][serial][issue1202]") {
    alpacacore::test::PtyPair pty("ioptron-iefw-refuse");
    set_line_speed(pty.keepalive_fd(), B9600);
    auto other = SerialPortClaim::acquire(pty.slave_path(), SerialClaimKind::Link, "Other device");
    REQUIRE(other);

    auto driver = ioptron::create_iefw_filterwheel(0, pty.slave_path());
    const std::string error = thrown_message([&] { driver->set_connected(true); });
    INFO(error);
    CHECK(error.find("Other device") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(line_speed(pty.keepalive_fd()) == B9600);
}

TEST_CASE("iOptron iEFW serial - holds its port while connected and releases it on disconnect",
          "[ioptron][serial][issue1202]") {
    FakeIoptronSerial fake("", 99);
    auto driver = ioptron::create_iefw_filterwheel(0, fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(is_serial_port_in_use(fake.slave_path()));
    driver->set_connected(false);
    CHECK_FALSE(is_serial_port_in_use(fake.slave_path()));
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("iOptron iEFW serial - a position read on a port retuned to VMIN=1 times out and the settings come back",
          "[ioptron][serial][issue1202]") {
    FakeIoptronSerial fake("", 99);
    ioptron::IefwProtocolWrapper wrapper;
    ioptron::IefwConnectionConfig cfg;
    cfg.serial_port = fake.slave_path();
    cfg.serial_timeout_s = 1;
    REQUIRE(wrapper.connect(cfg).model == 99);
    fake.set_silent(true);
    retune_to_blocking_read(fake.keepalive_fd());

    std::string error;
    CHECK(finishes_within([&] { error = thrown_message([&] { (void)wrapper.get_position(); }); },
                          std::chrono::seconds(4), fake.master_fd()));
    CHECK_FALSE(error.empty());
    CHECK(line_speed(fake.keepalive_fd()) == B115200);
    CHECK(finishes_within([&] { wrapper.disconnect(); }, std::chrono::seconds(3), fake.master_fd()));
    CHECK_FALSE(is_serial_port_in_use(fake.slave_path()));
}

TEST_CASE("iOptron accessory probes release the port when the USB cable is pulled before a retry",
          "[ioptron][serial][fake]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeIoptronIeaf fake;
    const std::string path = fake.slave_path();
    fake.set_silent(true);
    const bool wheel = GENERATE(false, true);
    auto probe = std::async(std::launch::async, [&] {
        if (wheel) {
            ioptron::IefwDeviceInfo info;
            return ioptron::probe_iefw_port(path, info);
        }
        ioptron::IeafDeviceInfo info;
        return ioptron::probe_ieaf_port(path, info);
    });
    const bool handshake_on_wire = alpacacore::test::wait_until([&] { return fake.connects() == 1; });
    fake.unplug();  // the first read hangs up, and the retry cannot write another handshake
    CHECK_FALSE(probe.get());
    REQUIRE(handshake_on_wire);
    CHECK(fake.connects() == 1);
    CHECK_FALSE(is_serial_port_in_use(path));
}

// --- The three probes share the Prolific chip class ---

TEST_CASE("iOptron serial probes - a mount scan and an iEFW scan probing the same ports at once each find their own",
          "[ioptron][serial][issue1202]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    FakeIoptronSerial mount("0036", 0);
    FakeIoptronSerial wheel("", 99);

    // The mount probe takes the wheel's port first and waits ~4 s for a
    // :MountInfo# reply that never comes; the iEFW probe of that port starts
    // while it does and must wait its turn, not skip the port.
    using clock = std::chrono::steady_clock;
    clock::time_point mount_on_wheel_done;
    clock::time_point wheel_on_wheel_done;
    std::string mount_on_wheel = "unset";
    auto a = std::async(std::launch::async, [&] {
        mount_on_wheel = ioptron::probe_ioptron_serial_port(wheel.slave_path());
        mount_on_wheel_done = clock::now();
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    REQUIRE(is_serial_port_in_use(wheel.slave_path()));

    ioptron::IefwDeviceInfo wheel_info;
    bool wheel_found = false;
    auto b = std::async(std::launch::async, [&] {
        wheel_found = ioptron::probe_iefw_port(wheel.slave_path(), wheel_info);
        wheel_on_wheel_done = clock::now();
    });
    std::string mount_on_mount;
    auto c = std::async(std::launch::async,
                        [&] { mount_on_mount = ioptron::probe_ioptron_serial_port(mount.slave_path()); });
    ioptron::IefwDeviceInfo stray;
    bool wheel_on_mount = true;
    auto d =
        std::async(std::launch::async, [&] { wheel_on_mount = ioptron::probe_iefw_port(mount.slave_path(), stray); });
    a.get();
    b.get();
    c.get();
    d.get();

    CHECK(mount_on_wheel.empty());
    CHECK(wheel_found);
    CHECK(wheel_info.model == 99);
    CHECK(wheel_on_wheel_done >= mount_on_wheel_done);  // it waited for the mount probe
    CHECK(mount_on_mount == "0036");
    CHECK_FALSE(wheel_on_mount);
    CHECK_FALSE(is_serial_port_in_use(wheel.slave_path()));
    CHECK_FALSE(is_serial_port_in_use(mount.slave_path()));
}

// --- Remembered port (issue #1452): the auto path tries the port that worked before it scans ---

namespace {

struct SerialScanCounts {
    std::atomic<int> probes{0};
    std::atomic<int> scans{0};
};

// Stubs the serial scan to find @p port and counts probes and scans; clears the stubs on exit.
class SerialScanStub {
public:
    SerialScanStub(SerialScanCounts& counts, std::string port, std::string second = {}) {
        ioptron::iOptronScanHooks hooks;
        hooks.on_probe = [&counts](const std::string&) { ++counts.probes; };
        hooks.enumerate_ports = [&counts, port = std::move(port), second = std::move(second)] {
            ++counts.scans;
            std::vector<ioptron::iOptronPortInfo> found{{port, "", "0036"}};
            if (!second.empty()) found.push_back({second, "", "0036"});
            return found;
        };
        ioptron::set_ioptron_scan_hooks_for_testing(std::move(hooks));
    }
    ~SerialScanStub() { ioptron::set_ioptron_scan_hooks_for_testing({}); }
    SerialScanStub(const SerialScanStub&) = delete;
    SerialScanStub& operator=(const SerialScanStub&) = delete;
};

const std::string kMountId = alpacacore::util::location_key("3a9d6f10-82c4-4b57-b0e3-61f7c5a2d948", 0);

}  // namespace

TEST_CASE("iOptron serial auto-detect - a remembered port that answers costs one probe and no scan",
          "[ioptron][serial][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    FakeIoptronSerial mount("0036", 0);
    SerialScanCounts counts;
    SerialScanStub stub(counts, "/dev/should-not-be-scanned");
    REQUIRE(alpacacore::util::DeviceLocationStore::save(kMountId, mount.slave_path()));

    const auto info = ioptron::resolve_ioptron_serial_auto(0, kMountId);
    CHECK(info.port_path == mount.slave_path());
    CHECK(info.baud_rate == 115200);
    CHECK(counts.probes == 1);
    CHECK(counts.scans == 0);
}

TEST_CASE("iOptron serial auto-detect - a remembered port that fails the handshake falls back to the scan",
          "[ioptron][serial][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    FakeIoptronSerial wheel("", 99);  // a wheel now sits on the remembered port: it never answers :MountInfo#
    FakeIoptronSerial mount("0036", 0);
    SerialScanCounts counts;
    SerialScanStub stub(counts, mount.slave_path());
    REQUIRE(alpacacore::util::DeviceLocationStore::save(kMountId, wheel.slave_path()));

    const auto info = ioptron::resolve_ioptron_serial_auto(0, kMountId);
    CHECK(info.port_path == mount.slave_path());
    CHECK(counts.probes == 1);
    CHECK(counts.scans == 1);
    CHECK_FALSE(is_serial_port_in_use(wheel.slave_path()));
}

TEST_CASE("iOptron serial auto-detect - a remembered port another connected driver holds is never probed",
          "[ioptron][serial][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    FakeIoptronSerial held("0036", 0);
    FakeIoptronSerial mount("0036", 0);
    SerialScanCounts counts;
    SerialScanStub stub(counts, mount.slave_path());
    auto other = SerialPortClaim::acquire(held.slave_path(), SerialClaimKind::Link, "Other device");
    REQUIRE(other);
    REQUIRE(alpacacore::util::DeviceLocationStore::save(kMountId, held.slave_path()));

    const auto info = ioptron::resolve_ioptron_serial_auto(0, kMountId);
    CHECK(info.port_path == mount.slave_path());
    CHECK(counts.probes == 0);
    CHECK(counts.scans == 1);
}

TEST_CASE("iOptron serial auto-detect - without a location key the scan runs and the store is not read",
          "[ioptron][serial][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    FakeIoptronSerial mount("0036", 0);
    SerialScanCounts counts;
    SerialScanStub stub(counts, mount.slave_path());
    REQUIRE(alpacacore::util::DeviceLocationStore::save(kMountId, "/dev/nonexistent-remembered-port"));

    const auto info = ioptron::resolve_ioptron_serial_auto(0);
    CHECK(info.port_path == mount.slave_path());
    CHECK(counts.probes == 0);
    CHECK(counts.scans == 1);
}

TEST_CASE("iOptron serial auto-detect - a changed mount index ignores the port remembered for the old index",
          "[ioptron][serial][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    FakeIoptronSerial old_mount("0036", 0);
    FakeIoptronSerial mount("0036", 0);
    SerialScanCounts counts;
    SerialScanStub stub(counts, old_mount.slave_path(), mount.slave_path());
    REQUIRE(alpacacore::util::DeviceLocationStore::save(kMountId, old_mount.slave_path()));

    // Through the factory, so the key the driver builds from its mount index is what is tested.
    auto driver = ioptron::create_ioptron_telescope_auto(0, 1, -33.856784, 151.215297, 42.0);
    driver->assign_unique_id("3a9d6f10-82c4-4b57-b0e3-61f7c5a2d948");
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(counts.probes == 0);
    CHECK(counts.scans == 1);
    CHECK(alpacacore::util::DeviceLocationStore::load(
              alpacacore::util::location_key("3a9d6f10-82c4-4b57-b0e3-61f7c5a2d948", 1)) == mount.slave_path());
    driver->set_connected(false);

    // A fresh driver at index 1 now finds its own remembered port.
    auto again = ioptron::create_ioptron_telescope_auto(0, 1, -33.856784, 151.215297, 42.0);
    again->assign_unique_id("3a9d6f10-82c4-4b57-b0e3-61f7c5a2d948");
    again->set_connected(true);
    REQUIRE(again->get_connected());
    CHECK(counts.probes == 1);
    CHECK(counts.scans == 1);
    again->set_connected(false);
}

TEST_CASE("iOptron serial scans log each discovery once under the vendor tag", "[ioptron][serial][unit]") {
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    const auto check_scan = [](auto scan, const std::string& port) {
        alpacacore::test::FakeUsbSerialTree tree;
        tree.add_linked_port("ttyUSB0", port, "067b", "Prolific", "USB-Serial");
        std::atomic<int> found{0};
        std::atomic<bool> wrong_tag{false};
        const alpacacore::test::CaseLogSink sink(
            alpacacore::logging::LogLevel::Info, [&](auto, std::string_view tag, std::string_view message) {
                if (message.starts_with("Found ")) ++found;
                if ((message.starts_with("Probing ") || message.starts_with("Found ")) && tag != "iOptron") {
                    wrong_tag = true;
                }
            });
        REQUIRE(scan(tree.roots()).size() == 1);
        CHECK(found.load() == 1);
        CHECK_FALSE(wrong_tag.load());
    };
    check_scan(ioptron::enumerate_ieaf_ports, FakeIoptronSerial("", 2).slave_path());
    check_scan(ioptron::enumerate_iefw_ports, FakeIoptronSerial("", 99).slave_path());
    check_scan(ioptron::enumerate_ifr_ports, alpacacore::test::FakeIoptronIfr().slave_path());
    check_scan(ioptron::enumerate_ioptron_ports, FakeIoptronSerial("0036", 0).slave_path());
}

TEST_CASE("iOptron mount serial scan - finds mounts by by-id name and raw node and counts the connected mount's port",
          "[ioptron][serial][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeUsbSerialTree tree;
    FakeIoptronSerial by_id_mount("0036", 0);
    FakeIoptronSerial raw_mount("0012", 0);
    alpacacore::test::PtyPair connected_port("ioptron-mount-scan-sibling");  // the connected mount: counted
    alpacacore::test::PtyPair held_port("ioptron-mount-scan-held");          // another device's link: skipped
    const char* by_id = "usb-FTDI_FT232R_USB_UART_A10K-if00-port0";
    tree.add_linked_port("ttyUSB4", by_id_mount.slave_path(), "0403", "FTDI", "FT232R USB UART", by_id);
    tree.add_linked_port("ttyUSB1", raw_mount.slave_path(), "067b", "Prolific Technology Inc.",
                         "USB-Serial Controller");
    tree.add_linked_port("ttyUSB2", connected_port.slave_path(), "067b", "Prolific Technology Inc.",
                         "USB-Serial Controller");
    tree.add_linked_port("ttyUSB3", held_port.slave_path(), "10c4", "Silicon_Labs", "CP2102 USB to UART");
    tree.add_port("ttyUSB0", "1a86", "", "USB2.0-Ser!");  // a CH340: not a mount adapter, never opened
    tree.add_port("ttyUSB6", "067b", "Prolific Technology Inc.", "USB-Serial Controller",
                  "usb-Prolific_Technology_Inc._USB-Serial_Controller_F-if00-port0");  // a plain file: open fails
    tree.add_by_id_link("usb-Prolific_Technology_Inc._USB-Serial_Controller_gone-if00-port0",
                        (tree.dev() / "ttyUSB9").string());                             // unplugged mid-scan
    tree.add_by_id_link("usb-Arduino_Mega_2560_75-if00", connected_port.slave_path());  // not a mount adapter

    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    REQUIRE(wrapper.connect(mount_serial(connected_port.slave_path())));
    auto other = SerialPortClaim::acquire(held_port.slave_path(), SerialClaimKind::Link, "Other device");
    REQUIRE(other);

    const auto ports = ioptron::enumerate_ioptron_ports(tree.roots());
    wrapper.disconnect();

    const auto canonical = [](const std::string& path) { return std::filesystem::canonical(path).string(); };
    REQUIRE(ports.size() == 3);
    CHECK(ports[0].port_path == canonical(by_id_mount.slave_path()));
    CHECK(ports[0].device_id == by_id);
    CHECK(ports[0].model_code == "0036");
    CHECK(ports[1].port_path == canonical(raw_mount.slave_path()));
    CHECK(ports[1].device_id.empty());
    CHECK(ports[1].model_code == "0012");
    CHECK(ports[2].port_path == canonical(connected_port.slave_path()));
    CHECK(ports[2].model_code.empty());  // counted without a probe
}

TEST_CASE("iOptron mount wrapper rejects an unterminated 64 KiB reply without losing its TCP link",
          "[ioptron][telescope][unit][fake][reply-limit]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    REQUIRE(mount.ok());
    ioptron::ConnectionInfo info;
    info.type = ioptron::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = mount.port();
    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    REQUIRE(wrapper.connect(info));
    mount.set_position_reply(std::string(65536, '0'));
    CHECK(thrown_message([&] { (void)wrapper.send_command(":GEP", true, 15000); }) ==
          "iOptron mount response too long");
    CHECK(wrapper.is_connected());
    mount.set_position_reply("");
    CHECK_FALSE(wrapper.send_command(":GEP").empty());
    wrapper.disconnect();
}

TEST_CASE("iOptron mount wrapper - out-of-range arguments are refused before the wire and in-range ones are sent",
          "[ioptron][telescope][unit]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    ioptron::ConnectionInfo info;
    info.type = ioptron::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = mount.port();
    info.response_timeout_ms = 0;  // unset: a command waits the 5 s default
    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    REQUIRE(wrapper.connect(info));
    const int before = static_cast<int>(mount.commands().size());

    CHECK_THROWS_AS(wrapper.pulse_guide(0, -1), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.pulse_guide(0, 100000), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.pulse_guide(4, 100), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.set_timezone_offset(-721), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.set_timezone_offset(781), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.set_tracking_rate(5), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.set_custom_tracking_rate(0.05), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.set_custom_tracking_rate(1.95), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.set_guide_rates(0.005, 0.5), alpacacore::AlpacaException);
    CHECK_THROWS_AS(wrapper.set_guide_rates(0.5, 0.05), alpacacore::AlpacaException);
    CHECK(static_cast<int>(mount.commands().size()) == before);  // nothing reached the mount

    wrapper.set_target_ra(-1.0);  // clamped to 0
    wrapper.set_target_ra(25.0);  // clamped to 24 h
    wrapper.set_target_dec(-95.0);
    wrapper.set_target_dec(95.0);
    wrapper.pulse_guide(1, 250);
    wrapper.pulse_guide(2, 250);
    wrapper.pulse_guide(3, 250);
    wrapper.set_timezone_offset(-300);
    wrapper.set_dst_observed(true);
    wrapper.set_dst_observed(false);
    wrapper.set_tracking_rate(2);
    wrapper.set_custom_tracking_rate(1.2);
    wrapper.stop_tracking();
    wrapper.sync_to_coordinates();
    wrapper.send_command_blind(":RT0");  // the wrapper adds the terminator
    wrapper.disconnect();

    CHECK(mount.count(":SRA000000000#") == 1);
    CHECK(mount.count(":SRA129600000#") == 1);
    CHECK(mount.count(":Sd-32400000#") == 1);
    CHECK(mount.count(":Sd+32400000#") == 1);
    CHECK(mount.count(":ZC00250#") == 1);
    CHECK(mount.count(":ZS00250#") == 1);
    CHECK(mount.count(":ZQ00250#") == 1);
    CHECK(mount.count(":SG-300#") == 1);
    CHECK(mount.count(":SDS1#") == 1);
    CHECK(mount.count(":SDS0#") == 1);
    CHECK(mount.count(":RT2#") == 1);
    CHECK(mount.count(":RR12000#") == 1);
    CHECK(mount.count(":ST0#") == 1);
    CHECK(mount.count(":CM#") == 1);
    CHECK(mount.count(":RT0#") == 1);
}

TEST_CASE("iOptron mount protocol - custom tracking accepts and encodes both endpoint rates",
          "[ioptron][telescope][unit]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    ioptron::ConnectionInfo info;
    info.type = ioptron::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = mount.port();
    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    REQUIRE(wrapper.connect(info));

    CHECK_NOTHROW(wrapper.set_custom_tracking_rate(0.1000));
    CHECK_NOTHROW(wrapper.set_custom_tracking_rate(1.9000));
    wrapper.disconnect();

    CHECK(mount.count(":RR01000#") == 1);
    CHECK(mount.count(":RR19000#") == 1);
}

TEST_CASE("iOptron mount protocol - Park finalizes only a confirmed zero-distance park", "[ioptron][telescope][unit]") {
    struct ParkCase {
        const char* name;
        double altitude;
        double azimuth;
        const char* park_reply;
        bool workaround;
        bool finalize;
    };
    constexpr auto park_at_10_20 =
        "03600000"
        "007200000"
        "#";
    constexpr auto park_at_10_0 =
        "03600000"
        "000000000"
        "#";
    constexpr auto park_at_0_0 =
        "00000000"
        "000000000"
        "#";
    const ParkCase cases[] = {
        {"same nonzero position", 10.0, 20.0, park_at_10_20, true, true},
        {"azimuth wraps through north", 10.0, 359.995, park_at_10_0, true, true},
        {"altitude differs", 10.1, 20.0, park_at_10_20, true, false},
        {"azimuth differs", 10.0, 20.1, park_at_10_20, true, false},
        {"altitude at the tolerance limit", 0.01, 0.0, park_at_0_0, true, false},
        {"azimuth at the tolerance limit", 0.0, 0.01, park_at_0_0, true, false},
        {"park position unavailable", 10.0, 20.0, "0#", true, false},
        {"workaround disabled", 10.0, 20.0, park_at_10_20, false, false},
    };
    for (const auto& scenario : cases) {
        CAPTURE(scenario.name);
        alpacacore::test::FakeIoptronMount mount("0036", 0.0);
        mount.set_alt_az(scenario.altitude, scenario.azimuth);
        mount.set_park_position_reply(scenario.park_reply);

        ioptron::ConnectionInfo info;
        info.type = ioptron::ConnectionType::Network;
        info.host = "127.0.0.1";
        info.tcp_port = mount.port();
        auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
        REQUIRE(wrapper.connect(info));
        CHECK(wrapper.park(scenario.workaround));
        wrapper.disconnect();

        CHECK(mount.count(":MP1#") == 1);
        CHECK(mount.count(":ST0#") == (scenario.finalize ? 1 : 0));
        if (scenario.finalize) {
            const auto commands = mount.commands();
            CHECK(std::find(commands.begin(), commands.end(), ":MP1#") <
                  std::find(commands.begin(), commands.end(), ":ST0#"));
        }
    }
}

TEST_CASE("iOptron mount protocol - site coordinates preserve sign and hundredths of arcseconds",
          "[ioptron][telescope][unit]") {
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    ioptron::ConnectionInfo info;
    info.type = ioptron::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = mount.port();
    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    REQUIRE(wrapper.connect(info));

    wrapper.set_longitude(-73.25);
    wrapper.set_latitude(1.25001);
    wrapper.set_longitude(0.0);
    wrapper.set_latitude(0.0);
    wrapper.disconnect();

    CHECK(mount.count(":SLO-26370000#") == 1);
    CHECK(mount.count(":SLA+00450004#") == 1);
    CHECK(mount.count(":SLO+00000000#") == 1);
    CHECK(mount.count(":SLA+00000000#") == 1);
}

TEST_CASE("iOptron mount serial - each configured baud rate sets its line speed and an unknown one falls back to 9600",
          "[ioptron][serial][unit]") {
    const std::pair<int, speed_t> rates[] = {{9600, B9600},   {19200, B19200},   {38400, B38400},
                                             {57600, B57600}, {115200, B115200}, {4800, B9600}};
    auto& wrapper = ioptron::iOptronProtocolWrapper::instance();
    for (const auto& [baud, speed] : rates) {
        alpacacore::test::PtyPair pty("ioptron-mount-baud");
        auto info = mount_serial(pty.slave_path());
        info.baud_rate = baud;
        REQUIRE(wrapper.connect(info));
        CHECK(line_speed(pty.keepalive_fd()) == speed);
        wrapper.disconnect();
    }
}
