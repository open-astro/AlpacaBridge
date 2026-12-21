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

// Remembered device location for the iOptron mount (issue #1452): an
// auto-detected mount is remembered once it answered, and the next connect (a
// fresh driver, as after a service restart) tries that address with one
// handshake before the full sweep. A configured address is used as given and
// never stored.

#include <alpacacore/util/device_location_store.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "device_location_test_dir.h"
#include "driver_rig.h"
#include "fake_ioptron_mount.h"

namespace {

namespace ioptron = alpacacore::vendor::ioptron;
using alpacacore::util::DeviceLocationStore;

constexpr const char* kUnitId = "7e41c0b2-5d3a-4f68-a1b9-0c2d8e6f3a47";
const std::string kKey = alpacacore::util::location_key(kUnitId, 0);

struct Counts {
    std::atomic<int> probes{0};
    std::atomic<int> sweeps{0};
};

// Stubs the sweep to find @p port on loopback and counts probes and sweeps; clears them on exit.
class ScanStub {
public:
    ScanStub(Counts& counts, int port, int second_port = 0) {
        ioptron::iOptronScanHooks hooks;
        hooks.on_probe = [&counts](const std::string&) { ++counts.probes; };
        hooks.enumerate_hosts = [&counts, port, second_port] {
            ++counts.sweeps;
            std::vector<ioptron::iOptronNetworkHostInfo> found{{"127.0.0.1", port, "0012"}};
            if (second_port != 0) found.push_back({"127.0.0.1", second_port, "0012"});
            return found;
        };
        ioptron::set_ioptron_scan_hooks_for_testing(std::move(hooks));
    }
    ~ScanStub() { ioptron::set_ioptron_scan_hooks_for_testing({}); }
    ScanStub(const ScanStub&) = delete;
    ScanStub& operator=(const ScanStub&) = delete;
};

std::unique_ptr<alpacacore::TelescopeDriver> make_auto(const std::string& id, int index = 0) {
    auto driver = ioptron::create_ioptron_telescope_auto_network(0, index, -33.856784, 151.215297, 42.0);
    driver->assign_unique_id(id);
    return driver;
}

}  // namespace

TEST_CASE("iOptron network auto-detect - a fresh driver probes the remembered address once and skips the sweep",
          "[ioptron][telescope][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeIoptronMount fake("0012", 0.0);
    REQUIRE(fake.ok());
    Counts counts;
    ScanStub stub(counts, fake.port());
    const std::string where = "127.0.0.1:" + std::to_string(fake.port());

    {
        auto first = make_auto(kUnitId);
        first->set_connected(true);
        REQUIRE(first->get_connected());
        CHECK(counts.sweeps == 1);
        CHECK(counts.probes == 0);  // the stub sweep stands in for the probes of a real sweep
        CHECK(DeviceLocationStore::load(kKey) == where);
        first->set_connected(false);
    }

    auto second = make_auto(kUnitId);
    second->set_connected(true);
    REQUIRE(second->get_connected());
    CHECK(counts.probes == 1);
    CHECK(counts.sweeps == 1);  // no second sweep
    CHECK(DeviceLocationStore::load(kKey) == where);
    second->set_connected(false);
}

TEST_CASE("iOptron network auto-detect - a remembered address that no longer answers falls back to the sweep",
          "[ioptron][telescope][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeIoptronMount fake("0012", 0.0);
    REQUIRE(fake.ok());
    Counts counts;
    ScanStub stub(counts, fake.port());
    REQUIRE(DeviceLocationStore::save(kKey, "127.0.0.1:1"));  // nothing listens on port 1

    auto driver = make_auto(kUnitId);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(counts.probes == 1);
    CHECK(counts.sweeps == 1);
    CHECK(DeviceLocationStore::load(kKey) == "127.0.0.1:" + std::to_string(fake.port()));
    driver->set_connected(false);
}

TEST_CASE("iOptron network auto-detect - a location the store holds for a serial mount is not probed",
          "[ioptron][telescope][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeIoptronMount fake("0012", 0.0);
    REQUIRE(fake.ok());
    Counts counts;
    ScanStub stub(counts, fake.port());
    REQUIRE(DeviceLocationStore::save(kKey, "/dev/serial/by-id/usb-Example_Adapter-if00-port0"));

    auto driver = make_auto(kUnitId);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(counts.probes == 0);
    CHECK(counts.sweeps == 1);
    CHECK(DeviceLocationStore::load(kKey) == "127.0.0.1:" + std::to_string(fake.port()));
    driver->set_connected(false);
}

TEST_CASE("iOptron network auto-detect - a changed mount index ignores the address remembered for the old index",
          "[ioptron][telescope][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeIoptronMount first("0012", 0.0);
    alpacacore::test::FakeIoptronMount second("0012", 0.0);
    REQUIRE(first.ok());
    REQUIRE(second.ok());
    Counts counts;
    ScanStub stub(counts, first.port(), second.port());
    REQUIRE(DeviceLocationStore::save(kKey, "127.0.0.1:" + std::to_string(first.port())));

    auto driver = make_auto(kUnitId, 1);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(counts.probes == 0);
    CHECK(counts.sweeps == 1);
    CHECK(DeviceLocationStore::load(alpacacore::util::location_key(kUnitId, 1)) ==
          "127.0.0.1:" + std::to_string(second.port()));
    driver->set_connected(false);
}

TEST_CASE("iOptron - a configured address never reads or writes the location store",
          "[ioptron][telescope][location][issue1452]") {
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeIoptronMount fake("0012", 0.0);
    REQUIRE(fake.ok());
    Counts counts;
    ScanStub stub(counts, 1);
    REQUIRE(DeviceLocationStore::save(kKey, "127.0.0.1:1"));

    ioptron::ConnectionInfo info;
    info.type = ioptron::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = fake.port();
    auto driver = ioptron::create_ioptron_telescope_with_site(0, info, -33.856784, 151.215297, 42.0, std::nullopt);
    driver->assign_unique_id(kUnitId);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(counts.probes == 0);
    CHECK(counts.sweeps == 0);
    CHECK(DeviceLocationStore::load(kKey) == "127.0.0.1:1");  // unchanged
    driver->set_connected(false);
}

// --- The real network sweep over loopback (iOptronScanHooks' environment members) ---

namespace {

// A loopback port nothing listens on: bound, then closed, so a connect is refused at once.
int closed_loopback_port() {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    socklen_t len = sizeof(addr);
    ::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len);
    ::close(fd);
    return ntohs(addr.sin_port);
}

std::uint32_t ipv4(const char* text) {
    in_addr a{};
    inet_pton(AF_INET, text, &a);
    return ntohl(a.s_addr);
}

// Clears the hooks when the case ends.
struct SweepEnvironment {
    explicit SweepEnvironment(ioptron::iOptronScanHooks hooks) {
        ioptron::set_ioptron_scan_hooks_for_testing(std::move(hooks));
    }
    ~SweepEnvironment() { ioptron::set_ioptron_scan_hooks_for_testing({}); }
    SweepEnvironment(const SweepEnvironment&) = delete;
    SweepEnvironment& operator=(const SweepEnvironment&) = delete;
};

}  // namespace

TEST_CASE("iOptron auto-detection distinguishes an empty scan from an invalid mount index",
          "[ioptron][telescope][location]") {
    std::vector<ioptron::iOptronPortInfo> ports;
    std::vector<ioptron::iOptronNetworkHostInfo> hosts;
    ioptron::iOptronScanHooks hooks;
    hooks.enumerate_ports = [&] { return ports; };
    hooks.enumerate_hosts = [&] { return hosts; };
    SweepEnvironment env(std::move(hooks));

    alpacacore::test::require_alpaca_error([] { (void)ioptron::create_ioptron_telescope_deferred(0, {}); },
                                           alpacacore::AlpacaError::InvalidValue);
    std::string message;
    const int failure = alpacacore::AlpacaError::DriverException;
    CHECK(alpacacore::test::error_code_of([] { (void)ioptron::resolve_ioptron_serial_auto(0); }, &message) == failure);
    CHECK(message == "No iOptron mount found on any serial port.");
    CHECK(alpacacore::test::error_code_of([] { (void)ioptron::resolve_ioptron_network_auto(0); }, &message) == failure);
    CHECK(message.starts_with("No iOptron mount found on the local network."));

    ports.push_back({"/dev/fake-ioptron", "mount", "0012"});
    hosts.push_back({"127.0.0.1", 8899, "0012"});
    for (const int index : {-1, 1}) {
        CAPTURE(index);
        const std::string prefix = "Mount index " + std::to_string(index) + " out of range (found 1 mount(s)";
        CHECK(alpacacore::test::error_code_of([&] { (void)ioptron::resolve_ioptron_serial_auto(index); }, &message) ==
              failure);
        CHECK(message == prefix + ")");
        CHECK(alpacacore::test::error_code_of([&] { (void)ioptron::resolve_ioptron_network_auto(index); }, &message) ==
              failure);
        CHECK(message == prefix + " on network)");
    }
    CHECK(ioptron::resolve_ioptron_serial_auto(0).port_path == ports.front().port_path);
    CHECK(ioptron::resolve_ioptron_network_auto(0).tcp_port == hosts.front().tcp_port);
}

TEST_CASE("iOptron network sweep - known addresses then gateway then subnet find a loopback mount once",
          "[ioptron][telescope][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    alpacacore::test::FakeIoptronMount mount("0012", 0.0);
    const int closed = closed_loopback_port();
    const auto route = std::filesystem::temp_directory_path() / ("2884-route-" + std::to_string(::getpid()));
    {
        std::ofstream table(route);
        table << "Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\tMTU\tWindow\tIRTT\n";
        table << "fake0\t00000000\t0100007F\t0003\t0\t0\t0\t00000000\t0\t0\t0\n";  // default via 127.0.0.1
        table << "fake0\t0000007F\t00000000\t0001\t0\t0\t0\t00FFFFFF\t0\t0\t0\n";  // on-link, no gateway
    }
    ioptron::iOptronScanHooks hooks;
    hooks.probe_ports = std::vector<int>{mount.port(), closed};
    hooks.route_table = route.string();
    SECTION("Known address, gateway and subnet results are deduplicated") {
        hooks.known_addresses =
            std::vector<std::pair<std::string, int>>{{"127.0.0.1", mount.port()}, {"127.0.0.1", closed}};
        hooks.local_subnets = [] {
            return std::vector<ioptron::iOptronScanSubnet>{
                {ipv4("127.0.0.0"), ipv4("255.255.255.252"), ipv4("127.0.0.2"), "fake0"},  // scans 127.0.0.1
                {ipv4("127.0.0.9"), ipv4("255.255.255.255"), ipv4("127.0.0.9"), "fake1"},  // a /32: nothing to scan
                {ipv4("10.0.0.0"), ipv4("255.255.0.0"), ipv4("10.0.0.5"), "fake2"},        // too large: skipped
            };
        };
    }
    SECTION("The default gateway is probed when the subnet has no other hosts") {
        hooks.known_addresses = std::vector<std::pair<std::string, int>>{{"127.0.0.1", closed}};
        hooks.local_subnets = [] {
            return std::vector<ioptron::iOptronScanSubnet>{
                {ipv4("127.0.0.9"), ipv4("255.255.255.255"), ipv4("127.0.0.9"), "fake0"},
            };
        };
    }
    SECTION("A missing route table still searches the directly connected subnet") {
        std::filesystem::remove(route);
        hooks.known_addresses.emplace();
        hooks.local_subnets = [] {
            return std::vector<ioptron::iOptronScanSubnet>{
                {ipv4("127.0.0.0"), ipv4("255.255.255.252"), ipv4("127.0.0.2"), "fake0"}};
        };
    }
    SECTION("An empty route table still searches the directly connected subnet") {
        std::ofstream{route, std::ios::trunc};
        hooks.known_addresses.emplace();
        hooks.local_subnets = [] {
            return std::vector<ioptron::iOptronScanSubnet>{
                {ipv4("127.0.0.0"), ipv4("255.255.255.252"), ipv4("127.0.0.2"), "fake0"}};
        };
    }
    SweepEnvironment environment(std::move(hooks));

    const auto hosts = ioptron::enumerate_ioptron_network_hosts();
    std::filesystem::remove(route);

    REQUIRE(hosts.size() == 1);
    CHECK(hosts[0].host == "127.0.0.1");
    CHECK(hosts[0].tcp_port == mount.port());
    CHECK(hosts[0].model_code == "0012");
}

TEST_CASE("iOptron network sweep - no interface ends the sweep after the known addresses",
          "[ioptron][telescope][unit]") {
    const int closed = closed_loopback_port();
    ioptron::iOptronScanHooks hooks;
    hooks.known_addresses = std::vector<std::pair<std::string, int>>{{"127.0.0.1", closed}};
    hooks.local_subnets = [] { return std::vector<ioptron::iOptronScanSubnet>{}; };
    hooks.route_table = "/nonexistent/2884-route";
    SweepEnvironment environment(std::move(hooks));
    CHECK(ioptron::enumerate_ioptron_network_hosts().empty());
}

TEST_CASE("iOptron network sweep returns no mounts with no probe ports or no sockets available",
          "[ioptron][telescope][unit][scan-resources]") {
    ioptron::iOptronScanHooks hooks;
    SECTION("system interfaces are enumerated with no probe port") {
        hooks.known_addresses.emplace();
        hooks.probe_ports.emplace();
        SweepEnvironment environment(std::move(hooks));
        CHECK(ioptron::enumerate_ioptron_network_hosts().empty());
    }
    SECTION("a synchronous refusal on the loopback broadcast address closes its socket") {
        hooks.known_addresses = std::vector<std::pair<std::string, int>>{{"127.255.255.255", 8899}};
        hooks.local_subnets = [] { return std::vector<ioptron::iOptronScanSubnet>{}; };
        SweepEnvironment environment(std::move(hooks));
        const auto open_descriptors = [] {
            return std::distance(std::filesystem::directory_iterator("/proc/self/fd"),
                                 std::filesystem::directory_iterator{});
        };
        const auto before = open_descriptors();
        CHECK(ioptron::enumerate_ioptron_network_hosts().empty());
        CHECK(open_descriptors() == before);
    }
    SECTION("descriptor exhaustion skips addresses, including when interfaces cannot be listed") {
        const bool loopback_subnet = GENERATE(false, true);
        if (loopback_subnet) {
            hooks.local_subnets = [] {
                return std::vector<ioptron::iOptronScanSubnet>{
                    {ipv4("127.0.0.0"), ipv4("255.255.255.252"), ipv4("127.0.0.2"), "fake0"}};
            };
        }
        SweepEnvironment environment(std::move(hooks));
        rlimit saved{};
        REQUIRE(::getrlimit(RLIMIT_NOFILE, &saved) == 0);
        bool limited = false;
        std::vector<ioptron::iOptronNetworkHostInfo> hosts;
        {
            struct RestoreLimit {
                rlimit previous;
                ~RestoreLimit() { ::setrlimit(RLIMIT_NOFILE, &previous); }
            } restore{saved};
            rlimit none = saved;
            none.rlim_cur = 0;
            limited = ::setrlimit(RLIMIT_NOFILE, &none) == 0;
            if (limited) hosts = ioptron::enumerate_ioptron_network_hosts();
        }
        REQUIRE(limited);
        CHECK(hosts.empty());
    }
}

TEST_CASE("iOptron network sweep - subnets come from up IPv4 interfaces with a netmask once per subnet",
          "[ioptron][telescope][unit]") {
    // A getifaddrs() list built by hand, in the order the kernel could give it.
    auto inet = [](const char* text) {
        sockaddr_in a{};
        a.sin_family = AF_INET;
        inet_pton(AF_INET, text, &a.sin_addr);
        return a;
    };
    sockaddr_in eth_addr = inet("192.168.7.20"), eth_mask = inet("255.255.255.0");
    sockaddr_in twin_addr = inet("192.168.7.30");  // a second address on the same /24
    sockaddr_in wlan_addr = inet("10.10.100.5");
    sockaddr_in lo_addr = inet("127.0.0.1"), lo_mask = inet("255.0.0.0");
    sockaddr_in6 v6{};
    v6.sin6_family = AF_INET6;
    char eth[] = "eth0", twin[] = "eth1", down[] = "eth2", lo[] = "lo", v6name[] = "eth0", nomask[] = "usb0";
    auto entry = [](char* name, sockaddr* addr, sockaddr* mask, unsigned flags) {
        ifaddrs e{};
        e.ifa_name = name;
        e.ifa_addr = addr;
        e.ifa_netmask = mask;
        e.ifa_flags = flags;
        return e;
    };
    std::vector<ifaddrs> list{
        entry(eth, nullptr, nullptr, IFF_UP),  // no address
        entry(v6name, reinterpret_cast<sockaddr*>(&v6), nullptr, IFF_UP),
        entry(lo, reinterpret_cast<sockaddr*>(&lo_addr), reinterpret_cast<sockaddr*>(&lo_mask), IFF_UP | IFF_LOOPBACK),
        entry(down, reinterpret_cast<sockaddr*>(&eth_addr), reinterpret_cast<sockaddr*>(&eth_mask), 0),
        entry(nomask, reinterpret_cast<sockaddr*>(&eth_addr), nullptr, IFF_UP),
        entry(eth, reinterpret_cast<sockaddr*>(&eth_addr), reinterpret_cast<sockaddr*>(&eth_mask), IFF_UP),
        entry(twin, reinterpret_cast<sockaddr*>(&twin_addr), reinterpret_cast<sockaddr*>(&eth_mask), IFF_UP),
        entry(nullptr, reinterpret_cast<sockaddr*>(&wlan_addr), reinterpret_cast<sockaddr*>(&eth_mask), IFF_UP),
    };
    for (std::size_t i = 0; i + 1 < list.size(); ++i) list[i].ifa_next = &list[i + 1];

    std::vector<ioptron::iOptronScanSubnet> subnets;
    ioptron::ioptron_subnets_from_interfaces(list.data(), subnets);

    REQUIRE(subnets.size() == 2);
    CHECK(subnets[0].base == ipv4("192.168.7.0"));
    CHECK(subnets[0].mask == ipv4("255.255.255.0"));
    CHECK(subnets[0].self == ipv4("192.168.7.20"));
    CHECK(subnets[0].iface_name == "eth0");
    CHECK(subnets[1].base == ipv4("10.10.100.0"));
    CHECK(subnets[1].iface_name.empty());
}

TEST_CASE("iOptron network probe - a reply that is not four digits or arrives short is no mount",
          "[ioptron][telescope][unit]") {
    alpacacore::test::FakeMountServer letters([](const std::string&) { return std::string("ab12"); });
    alpacacore::test::FakeMountServer short_reply([](const std::string&) { return std::string("12"); });
    REQUIRE(letters.ok());
    REQUIRE(short_reply.ok());
    CHECK(ioptron::probe_ioptron_network_host("127.0.0.1", letters.port()).empty());
    CHECK(ioptron::probe_ioptron_network_host("127.0.0.1", short_reply.port()).empty());  // waits out the 2.5 s probe
    alpacacore::test::FakeMountServer interrupted([](const std::string&) { return std::string("0036"); });
    REQUIRE(interrupted.ok());
    interrupted.hang_up_on(":MountInfo#");
    CHECK(ioptron::probe_ioptron_network_host("127.0.0.1", interrupted.port()).empty());
    CHECK(ioptron::probe_ioptron_network_host("127.0.0.1", interrupted.port()) == "0036");
    CHECK(ioptron::probe_ioptron_network_host("127.0.0.1", closed_loopback_port()).empty());
}
