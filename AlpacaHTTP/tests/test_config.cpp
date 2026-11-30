// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#include <alpacacore/util/host_clock.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacahttp/config.h>
#include <alpacahttp/software_update.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "test_assert.h"

int main() {
    std::cout << "Testing configuration...\n";

    alpacahttp::Config config;

    // Test default values
    EXPECT(config.http_port() == 6800);
    EXPECT(config.discovery_enabled() == true);
    EXPECT(config.log_level() == alpacahttp::LogLevel::WARNING);

    // Test setters
    config.set_http_port(8080);
    EXPECT(config.http_port() == 8080);

    config.set_discovery_enabled(false);
    EXPECT(config.discovery_enabled() == false);

    config.set_log_level(alpacahttp::LogLevel::DEBUG);
    EXPECT(config.log_level() == alpacahttp::LogLevel::DEBUG);

    config.set_server_name("MyServer");
    EXPECT(config.server_name() == "MyServer");

    config.set_manufacturer("MyManufacturer");
    EXPECT(config.manufacturer() == "MyManufacturer");

    config.set_location("MyLocation");
    EXPECT(config.location() == "MyLocation");

    // Test device enable/disable (default should be enabled)
    EXPECT(config.is_device_enabled("camera", 0) == true);

    {
        // case: thread_pool_size clamps file and environment values and preserves fallback
        char path_template[] = "/tmp/alpacahttp_test_thread_pool_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string path = path_template;
        const auto loaded_workers = [&path](const char* value) {
            std::ofstream out(path);
            out << "http:\n";
            if (*value != '\0') {
                out << "  thread_pool_size: " << value << "\n";
            }
            out.close();
            alpacahttp::Config from_file;
            EXPECT(from_file.load(path));
            return from_file.thread_pool_size();
        };
        ::unsetenv("ALPACAHTTP_THREAD_POOL_SIZE");
        EXPECT(loaded_workers("0") == 1);
        EXPECT(loaded_workers("") == 32);
        EXPECT(loaded_workers("1") == 1);
        EXPECT(loaded_workers("32") == 32);
        EXPECT(loaded_workers("256") == 256);
        EXPECT(loaded_workers("257") == 256);
        EXPECT(loaded_workers("-1") == 256);
        EXPECT(loaded_workers("18446744073709551616") == 32);
        EXPECT(loaded_workers("banana") == 32);

        // A failed parse also preserves a value already loaded on this object.
        alpacahttp::Config previous;
        previous.set_thread_pool_size(7);
        EXPECT(previous.load(path));
        EXPECT(previous.thread_pool_size() == 7);

        ::setenv("ALPACAHTTP_THREAD_POOL_SIZE", "9", 1);
        EXPECT(loaded_workers("7") == 9);
        ::setenv("ALPACAHTTP_THREAD_POOL_SIZE", "1", 1);
        EXPECT(loaded_workers("7") == 1);
        ::setenv("ALPACAHTTP_THREAD_POOL_SIZE", "256", 1);
        EXPECT(loaded_workers("7") == 256);
        ::setenv("ALPACAHTTP_THREAD_POOL_SIZE", "0", 1);
        EXPECT(loaded_workers("7") == 1);
        for (const char* large : {"257", "-1"}) {
            ::setenv("ALPACAHTTP_THREAD_POOL_SIZE", large, 1);
            EXPECT(loaded_workers("7") == 256);
        }
        for (const char* invalid : {"banana", "18446744073709551616", ""}) {
            ::setenv("ALPACAHTTP_THREAD_POOL_SIZE", invalid, 1);
            EXPECT(loaded_workers("7") == 7);
        }
        ::unsetenv("ALPACAHTTP_THREAD_POOL_SIZE");
        ::unlink(path.c_str());
    }

    // Connection bound and keep-alive lifetime cap: defaults, clamping
    // setters, config-file keys under [http], and environment overrides
    // (which take precedence over the file, like the other overrides).
    {
        alpacahttp::Config fresh;
        EXPECT(fresh.max_connections() == 512);
        EXPECT(fresh.keep_alive_lifetime_seconds() == 300);

        fresh.set_max_connections(0);
        EXPECT(fresh.max_connections() == 1);
        fresh.set_max_connections(100000);
        EXPECT(fresh.max_connections() == 4096);
        EXPECT(fresh.max_connections_per_ip() == 32);
        fresh.set_max_connections_per_ip(0);
        EXPECT(fresh.max_connections_per_ip() == 0);  // 0 = off, not clamped up
        fresh.set_max_connections_per_ip(100000);
        EXPECT(fresh.max_connections_per_ip() == 4096);
        fresh.set_keep_alive_lifetime_seconds(0);
        EXPECT(fresh.keep_alive_lifetime_seconds() == 1);
        fresh.set_keep_alive_lifetime_seconds(42);
        EXPECT(fresh.keep_alive_lifetime_seconds() == 42);
        // open-astro#314: same shape for the RTC probe period. The default
        // is deliberately above the probe's own rate limit. The relation is
        // what matters (#406): a default at or below the limiter has passes
        // swallowed with nothing failing, so it is asserted against the
        // limiter itself, not against a literal (and not against the
        // definition's `+ 1`, which would only restate config.h).
        EXPECT(fresh.rtc_probe_interval_seconds() > alpacacore::util::HostClock::kRtcProbeRateLimit.count());
        fresh.set_rtc_probe_interval_seconds(0);
        EXPECT(fresh.rtc_probe_interval_seconds() == 1);
        fresh.set_rtc_probe_interval_seconds(7);
        EXPECT(fresh.rtc_probe_interval_seconds() == 7);

        char path_template[] = "/tmp/alpacahttp_test_config_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        const std::string path = path_template;
        {
            std::ofstream out(path);
            out << "http:\n"
                   "  port: 6810\n"
                   "  max_connections: 7\n"
                   "  max_connections_per_ip: 5\n"
                   "  keep_alive_lifetime_seconds: 45\n";
        }
        ::close(fd);

        ::unsetenv("ALPACAHTTP_MAX_CONNECTIONS");
        ::unsetenv("ALPACAHTTP_MAX_CONNECTIONS_PER_IP");
        ::unsetenv("ALPACAHTTP_KEEP_ALIVE_LIFETIME_SECONDS");
        alpacahttp::Config from_file;
        EXPECT(from_file.load(path));
        EXPECT(from_file.http_port() == 6810);
        EXPECT(from_file.max_connections() == 7);
        EXPECT(from_file.max_connections_per_ip() == 5);
        EXPECT(from_file.keep_alive_lifetime_seconds() == 45);

        ::setenv("ALPACAHTTP_MAX_CONNECTIONS", "9", 1);
        ::setenv("ALPACAHTTP_MAX_CONNECTIONS_PER_IP", "0", 1);
        ::setenv("ALPACAHTTP_KEEP_ALIVE_LIFETIME_SECONDS", "0", 1);  // clamps to 1
        alpacahttp::Config from_env;
        EXPECT(from_env.load(path));
        EXPECT(from_env.max_connections() == 9);
        EXPECT(from_env.max_connections_per_ip() == 0);
        EXPECT(from_env.keep_alive_lifetime_seconds() == 1);
        ::unsetenv("ALPACAHTTP_MAX_CONNECTIONS");
        ::unsetenv("ALPACAHTTP_MAX_CONNECTIONS_PER_IP");
        ::unsetenv("ALPACAHTTP_KEEP_ALIVE_LIFETIME_SECONDS");
        ::unlink(path.c_str());
    }

    // open-astro#289: sync_system_clock_from_clients under [server]. Default
    // on; the file can turn it off; unparseable values keep the default.
    {
        alpacahttp::Config fresh;
        EXPECT(fresh.sync_system_clock_from_clients() == true);
        fresh.set_sync_system_clock_from_clients(false);
        EXPECT(fresh.sync_system_clock_from_clients() == false);

        char path_template[] = "/tmp/alpacahttp_test_clock_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        const std::string path = path_template;
        {
            std::ofstream out(path);
            out << "server:\n"
                   "  profile_name: \"Field Rig\"\n"
                   "  sync_system_clock_from_clients: \"false\"\n";
        }
        ::close(fd);
        alpacahttp::Config from_file;
        EXPECT(from_file.load(path));
        EXPECT(from_file.profile_name() == "Field Rig");
        EXPECT(from_file.sync_system_clock_from_clients() == false);
        {
            std::ofstream out(path);
            out << "server:\n"
                   "  sync_system_clock_from_clients: maybe\n";
        }
        alpacahttp::Config bad_value;
        EXPECT(bad_value.load(path));
        EXPECT(bad_value.sync_system_clock_from_clients() == true);
        ::unlink(path.c_str());
    }

    // Software update (docs/software-update.md): update_packages_url under
    // [server]. The default is the arm64 Trixie index; the file and the
    // environment both override it, and an explicit empty value (which
    // disables the check) is kept rather than replaced by the default.
    {
        alpacahttp::Config fresh;
        EXPECT(fresh.update_packages_url() == std::string(alpacahttp::util::kDefaultPackagesUrl));
        EXPECT(fresh.update_packages_url().find("apt.openastro.net") != std::string::npos);
        fresh.set_update_packages_url("https://mirror.example/Packages");
        EXPECT(fresh.update_packages_url() == "https://mirror.example/Packages");

        char path_template[] = "/tmp/alpacahttp_test_update_url_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        const std::string path = path_template;
        {
            std::ofstream out(path);
            // The value carries a colon of its own; the parser must split on
            // the first one only.
            out << "server:\n"
                   "  update_packages_url: https://mirror.example/dists/trixie/main/binary-arm64/Packages  # note\n";
        }
        ::close(fd);

        ::unsetenv("ALPACAHTTP_UPDATE_PACKAGES_URL");
        alpacahttp::Config from_file;
        EXPECT(from_file.load(path));
        EXPECT(from_file.update_packages_url() == "https://mirror.example/dists/trixie/main/binary-arm64/Packages");

        {
            std::ofstream out(path);
            out << "server:\n"
                   "  update_packages_url: \"\"\n";
        }
        alpacahttp::Config from_file_empty;
        EXPECT(from_file_empty.load(path));
        EXPECT(from_file_empty.update_packages_url().empty());

        ::setenv("ALPACAHTTP_UPDATE_PACKAGES_URL", "https://env.example/Packages", 1);
        alpacahttp::Config from_env;
        EXPECT(from_env.load(path));
        EXPECT(from_env.update_packages_url() == "https://env.example/Packages");
        ::setenv("ALPACAHTTP_UPDATE_PACKAGES_URL", "", 1);
        alpacahttp::Config from_env_empty;
        EXPECT(from_env_empty.load(path));
        EXPECT(from_env_empty.update_packages_url().empty());
        ::unsetenv("ALPACAHTTP_UPDATE_PACKAGES_URL");

        // The release-notes and release-page templates follow the same rules.
        EXPECT(fresh.update_release_notes_url() == std::string(alpacahttp::util::kDefaultReleaseNotesUrl));
        EXPECT(fresh.update_release_url() == std::string(alpacahttp::util::kDefaultReleaseUrl));
        EXPECT(fresh.update_release_notes_url().find("{version}") != std::string::npos);
        {
            std::ofstream out(path);
            out << "server:\n"
                   "  update_release_notes_url: https://notes.example/{version}.md\n"
                   "  update_release_url: \"\"\n";
        }
        ::unsetenv("ALPACAHTTP_UPDATE_RELEASE_NOTES_URL");
        ::unsetenv("ALPACAHTTP_UPDATE_RELEASE_URL");
        alpacahttp::Config templates_from_file;
        EXPECT(templates_from_file.load(path));
        EXPECT(templates_from_file.update_release_notes_url() == "https://notes.example/{version}.md");
        EXPECT(templates_from_file.update_release_url().empty());
        ::setenv("ALPACAHTTP_UPDATE_RELEASE_NOTES_URL", "", 1);
        ::setenv("ALPACAHTTP_UPDATE_RELEASE_URL", "https://rel.example/v{version}", 1);
        alpacahttp::Config templates_from_env;
        EXPECT(templates_from_env.load(path));
        EXPECT(templates_from_env.update_release_notes_url().empty());
        EXPECT(templates_from_env.update_release_url() == "https://rel.example/v{version}");
        ::unsetenv("ALPACAHTTP_UPDATE_RELEASE_NOTES_URL");
        ::unsetenv("ALPACAHTTP_UPDATE_RELEASE_URL");

        ::unlink(path.c_str());
    }

    // open-astro#547: motion_watchdog_seconds under [server], next to
    // sync_system_clock_from_clients. Default matches AlpacaCore's
    // kClientSilenceStopInterval (util/motion_policy.h), which is the two
    // constants' shared home with open-astro#521's relink window. 0 = the
    // watchdog is disabled outright (no upper clamp: an operator with a very
    // slow polling client may want longer than 30 s).
    {
        alpacahttp::Config fresh;
        EXPECT(fresh.motion_watchdog_seconds() ==
               static_cast<int>(alpacacore::util::kClientSilenceStopInterval.count()));

        fresh.set_motion_watchdog_seconds(-3);
        EXPECT(fresh.motion_watchdog_seconds() == 0);
        fresh.set_motion_watchdog_seconds(0);
        EXPECT(fresh.motion_watchdog_seconds() == 0);
        fresh.set_motion_watchdog_seconds(45);
        EXPECT(fresh.motion_watchdog_seconds() == 45);

        char path_template[] = "/tmp/alpacahttp_test_watchdog_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        const std::string path = path_template;
        {
            std::ofstream out(path);
            out << "server:\n"
                   "  motion_watchdog_seconds: 5\n";
        }
        ::close(fd);

        ::unsetenv("ALPACAHTTP_MOTION_WATCHDOG_SECONDS");
        alpacahttp::Config from_file;
        EXPECT(from_file.load(path));
        EXPECT(from_file.motion_watchdog_seconds() == 5);

        {
            std::ofstream out(path);
            out << "server:\n"
                   "  motion_watchdog_seconds: 0\n";
        }
        alpacahttp::Config from_file_disabled;
        EXPECT(from_file_disabled.load(path));
        EXPECT(from_file_disabled.motion_watchdog_seconds() == 0);

        {
            std::ofstream out(path);
            out << "server:\n"
                   "  motion_watchdog_seconds: -7\n";
        }
        alpacahttp::Config from_file_negative;
        EXPECT(from_file_negative.load(path));
        EXPECT(from_file_negative.motion_watchdog_seconds() == 0);

        ::setenv("ALPACAHTTP_MOTION_WATCHDOG_SECONDS", "12", 1);
        alpacahttp::Config from_env;
        EXPECT(from_env.load(path));
        EXPECT(from_env.motion_watchdog_seconds() == 12);
        ::unsetenv("ALPACAHTTP_MOTION_WATCHDOG_SECONDS");

        {
            std::ofstream out(path);
            out << "server:\n"
                   "  motion_watchdog_seconds: banana\n";
        }
        alpacahttp::Config from_file_garbage;
        EXPECT(from_file_garbage.load(path));
        EXPECT(from_file_garbage.motion_watchdog_seconds() ==
               static_cast<int>(alpacacore::util::kClientSilenceStopInterval.count()));

        ::unlink(path.c_str());
    }

    // open-astro#392: http.allowed_hosts, one comma-separated string. Entries
    // are trimmed and empty ones dropped; the router normalizes them.
    {
        alpacahttp::Config fresh;
        EXPECT(fresh.allowed_hosts().empty());

        char path_template[] = "/tmp/alpacahttp_test_allowed_hosts_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        const std::string path = path_template;
        {
            std::ofstream out(path);
            out << "http:\n"
                   "  port: 6800\n"
                   "  allowed_hosts: \".lan, astropi.home\"  # a comment\n"
                   "server:\n"
                   "  allowed_hosts: wrong.section\n";
        }
        ::close(fd);

        alpacahttp::Config from_file;
        EXPECT(from_file.load(path));
        EXPECT((from_file.allowed_hosts() == std::vector<std::string>{".lan", "astropi.home"}));

        {
            std::ofstream out(path);
            out << "http:\n"
                   "  allowed_hosts: a, ,b,\n";
        }
        alpacahttp::Config from_file_empty_entries;
        EXPECT(from_file_empty_entries.load(path));
        EXPECT((from_file_empty_entries.allowed_hosts() == std::vector<std::string>{"a", "b"}));

        // open-astro#787: the web UI owns the list, so the file is its only
        // source; the old ALPACAHTTP_ALLOWED_HOSTS variable is ignored.
        ::setenv("ALPACAHTTP_ALLOWED_HOSTS", " .fritz.box ,, pi.lan ", 1);
        alpacahttp::Config env_ignored;
        EXPECT(env_ignored.load(path));
        EXPECT((env_ignored.allowed_hosts() == std::vector<std::string>{"a", "b"}));
        ::unsetenv("ALPACAHTTP_ALLOWED_HOSTS");

        ::unlink(path.c_str());
    }

    // http.host_check_enabled: off unless set.
    {
        alpacahttp::Config fresh;
        EXPECT(!fresh.host_check_enabled());

        char path_template[] = "/tmp/alpacahttp_test_host_check_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        const std::string path = path_template;
        ::close(fd);
        const auto write_file = [&path](const char* value) {
            std::ofstream out(path);
            out << "http:\n  port: 6800\n";
            if (*value != '\0') {
                out << "  host_check_enabled: " << value << "  # a comment\n";
            }
        };

        write_file("");
        alpacahttp::Config absent;
        EXPECT(absent.load(path));
        EXPECT(!absent.host_check_enabled());

        write_file("true");
        alpacahttp::Config file_on;
        EXPECT(file_on.load(path));
        EXPECT(file_on.host_check_enabled());

        // open-astro#787: the old ALPACAHTTP_HOST_CHECK variable is ignored;
        // the file's value stands either way.
        write_file("false");
        ::setenv("ALPACAHTTP_HOST_CHECK", "true", 1);
        alpacahttp::Config env_on_ignored;
        EXPECT(env_on_ignored.load(path));
        EXPECT(!env_on_ignored.host_check_enabled());

        write_file("true");
        ::setenv("ALPACAHTTP_HOST_CHECK", "false", 1);
        alpacahttp::Config env_off_ignored;
        EXPECT(env_off_ignored.load(path));
        EXPECT(env_off_ignored.host_check_enabled());
        ::unsetenv("ALPACAHTTP_HOST_CHECK");

        ::unlink(path.c_str());
    }

    // #1741: http.port in the file takes the same 1-65535 check as ALPACAHTTP_PORT and discovery.port. A value
    // outside it (0 binds a random port no client can find) keeps the default, with a warning.
    {
        // case: http.port in the file rejects 0 and other out-of-range values
        char path_template[] = "/tmp/alpacahttp_test_http_port_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        const std::string path = path_template;
        ::close(fd);
        const auto loaded_port = [&path](const char* value) {
            {
                std::ofstream out(path);
                out << "http:\n  port: " << value << "  # a comment\n";
            }
            alpacahttp::Config config;
            EXPECT(config.load(path));
            return config.http_port();
        };
        ::unsetenv("ALPACAHTTP_PORT");
        EXPECT(loaded_port("6810") == 6810);
        EXPECT(loaded_port("1") == 1);
        EXPECT(loaded_port("65535") == 65535);
        for (const char* bad : {"0", "65536", "-5", "abc", "99999999999", "68 00"}) {
            EXPECT(loaded_port(bad) == alpacahttp::Config().http_port());
        }
        ::unlink(path.c_str());
    }

    // #1509: discovery.port defaults to 32227 (Alpaca API Reference s5.8.1),
    // is read from the file and ALPACAHTTP_DISCOVERY_PORT, and a value outside
    // 1-65535 keeps the default.
    {
        // case: discovery.port defaults to 32227, reads file and env, rejects out-of-range
        alpacahttp::Config fresh;
        EXPECT(fresh.discovery_port() == 32227);
        EXPECT(alpacahttp::Config::kDefaultDiscoveryPort == 32227);

        char path_template[] = "/tmp/alpacahttp_test_discovery_port_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        const std::string path = path_template;
        ::close(fd);
        const auto write_file = [&path](const char* value) {
            std::ofstream out(path);
            out << "discovery:\n  enabled: true\n";
            if (*value != '\0') {
                out << "  port: " << value << "  # a comment\n";
            }
        };
        const auto loaded_port = [&path]() {
            alpacahttp::Config config;
            EXPECT(config.load(path));
            return config.discovery_port();
        };
        ::unsetenv("ALPACAHTTP_DISCOVERY_PORT");

        write_file("");
        EXPECT(loaded_port() == 32227);
        write_file("40000");
        EXPECT(loaded_port() == 40000);
        write_file("1");
        EXPECT(loaded_port() == 1);
        write_file("65535");
        EXPECT(loaded_port() == 65535);
        for (const char* bad : {"0", "65536", "-5", "abc", "99999999999"}) {
            write_file(bad);
            EXPECT(loaded_port() == 32227);
        }

        // The environment overrides the file; an invalid value is ignored.
        write_file("40000");
        ::setenv("ALPACAHTTP_DISCOVERY_PORT", "41000", 1);
        EXPECT(loaded_port() == 41000);
        for (const char* bad : {"0", "65536", "-5", "abc", ""}) {
            ::setenv("ALPACAHTTP_DISCOVERY_PORT", bad, 1);
            EXPECT(loaded_port() == 40000);
        }
        ::unsetenv("ALPACAHTTP_DISCOVERY_PORT");

        alpacahttp::Config setter;
        setter.set_discovery_port(33000);
        EXPECT(setter.discovery_port() == 33000);
        setter.set_discovery_port(0);
        EXPECT(setter.discovery_port() == 33000);

        ::unlink(path.c_str());
    }

    // open-astro#392: a '#' inside a double-quoted value is data; one outside
    // starts a comment.
    {
        char path_template[] = "/tmp/alpacahttp_test_hash_quoted_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string path = path_template;
        {
            std::ofstream out(path);
            out << "http:\n"
                   "  allowed_hosts: \"a#b, .lan\" # trailing comment\n";
        }
        alpacahttp::Config quoted;
        EXPECT(quoted.load(path));
        EXPECT((quoted.allowed_hosts() == std::vector<std::string>{"a#b", ".lan"}));
        ::unlink(path.c_str());
    }

    // A double quote opens a quoted value only as its first non-space
    // character; a later one in a plain value is a literal.
    {
        char path_template[] = "/tmp/alpacahttp_test_lone_quote_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string path = path_template;
        const auto location_of = [&path](const std::string& line) {
            {
                std::ofstream out(path);
                out << "server:\n" << line << "\n";
            }
            alpacahttp::Config cfg;
            EXPECT(cfg.load(path));
            return cfg.location();
        };
        EXPECT(location_of("  location: 8\" Dob  # note") == "8\" Dob");
        EXPECT(location_of("  location: \"Obs #2\"  # c") == "Obs #2");
        EXPECT(location_of("  location: \"a\\\"#b\"  # c") == "a\"#b");
        EXPECT(location_of("  location: 'Obs'  # c") == "Obs");
        EXPECT(location_of("  location: 'Obs #2'") == "Obs #2");
        EXPECT(location_of("  location: 'Obs' # comment") == "Obs");
        EXPECT(location_of("  location: Bob's #2") == "Bob's");
        EXPECT(location_of("  location: Plain Site") == "Plain Site");

        // case: quoted site metadata restores escaped whitespace
        EXPECT(location_of(R"(  location: "north\nrow\rsouth\tpad")") == "north\nrow\rsouth\tpad");
        ::unlink(path.c_str());
    }

    {
        // case: environment values override all four server identity fields
        char path_template[] = "/tmp/alpacahttp_test_identity_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        {
            std::ofstream out(path_template);
            out << "server:\n"
                   "  name: File Name\n"
                   "  manufacturer: File Maker\n"
                   "  location: File Site\n"
                   "  profile_name: File Profile\n";
        }

        EXPECT(::setenv("ALPACAHTTP_SERVER_NAME", "Environment Name", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_MANUFACTURER", "Environment Maker", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_LOCATION", "Environment Site", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_PROFILE_NAME", "Environment Profile", 1) == 0);
        alpacahttp::Config configured;
        EXPECT(configured.load(path_template));
        EXPECT(configured.server_name() == "Environment Name");
        EXPECT(configured.manufacturer() == "Environment Maker");
        EXPECT(configured.location() == "Environment Site");
        EXPECT(configured.profile_name() == "Environment Profile");
        ::unsetenv("ALPACAHTTP_SERVER_NAME");
        ::unsetenv("ALPACAHTTP_MANUFACTURER");
        ::unsetenv("ALPACAHTTP_LOCATION");
        ::unsetenv("ALPACAHTTP_PROFILE_NAME");
        ::unlink(path_template);
    }

    {
        // case: default config lookup prefers the working directory and falls back to the source layout
        namespace fs = std::filesystem;
        char directory_template[] = "/tmp/alpacahttp_test_config_lookup_XXXXXX";
        const char* directory_name = ::mkdtemp(directory_template);
        EXPECT(directory_name != nullptr);
        const fs::path directory(directory_name);
        const fs::path original = fs::current_path();
        fs::current_path(directory);

        const fs::path primary = "config/default.yaml";
        const fs::path fallback = "AlpacaHTTP/config/default.yaml";
        fs::create_directories(primary.parent_path());
        fs::create_directories(fallback.parent_path());
        std::ofstream(primary) << "server:\n  name: Working directory\n";
        std::ofstream(fallback) << "server:\n  name: Source directory\n";
        ::unsetenv("ALPACAHTTP_SERVER_NAME");
        alpacahttp::Config local;
        EXPECT(local.load_default());
        EXPECT(local.server_name() == "Working directory");
        EXPECT(fs::remove(primary));
        alpacahttp::Config from_source;
        EXPECT(from_source.load_default());
        EXPECT(from_source.server_name() == "Source directory");
        EXPECT(fs::remove(fallback));
        alpacahttp::Config absent;
        EXPECT(absent.load_default());
        EXPECT(absent.server_name() == alpacahttp::Config().server_name());

        fs::current_path(original);
        fs::remove_all(directory);
    }

    {
        // case: logging overrides keep prior settings when a number is malformed or a cap is negative
        char path_template[] = "/tmp/alpacahttp_test_logging_XXXXXX";
        const int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        std::ofstream(path_template) << "logging:\n"
                                        "  directory: /file/logs\n"
                                        "  retention_days: 12\n"
                                        "  retention_days: invalid\n"
                                        "  max_file_size_mb: 18\n"
                                        "  max_total_size_mb: 90\n"
                                        "  max_file_size_mb: -2\n"
                                        "  max_total_size_mb: invalid\n";
        EXPECT(::setenv("ALPACAHTTP_LOG_DIRECTORY", "/environment/logs", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_LOG_RETENTION_DAYS", "invalid", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_LOG_MAX_FILE_SIZE_MB", "-10", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_LOG_MAX_TOTAL_SIZE_MB", "invalid", 1) == 0);
        alpacahttp::Config configured;
        EXPECT(configured.load(path_template));
        EXPECT(configured.log_directory() == "/environment/logs");
        EXPECT(configured.log_retention_days() == 12);
        EXPECT(configured.log_max_file_size_mb() == 18);
        EXPECT(configured.log_max_total_size_mb() == 90);

        EXPECT(::setenv("ALPACAHTTP_LOG_RETENTION_DAYS", "-2", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_LOG_MAX_FILE_SIZE_MB", "0", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_LOG_MAX_TOTAL_SIZE_MB", "121", 1) == 0);
        EXPECT(configured.load(path_template));
        EXPECT(configured.log_retention_days() == 0);
        EXPECT(configured.log_max_file_size_mb() == 0);
        EXPECT(configured.log_max_total_size_mb() == 121);
        ::unsetenv("ALPACAHTTP_LOG_DIRECTORY");
        ::unsetenv("ALPACAHTTP_LOG_RETENTION_DAYS");
        ::unsetenv("ALPACAHTTP_LOG_MAX_FILE_SIZE_MB");
        ::unsetenv("ALPACAHTTP_LOG_MAX_TOTAL_SIZE_MB");
        ::unlink(path_template);
    }

    {
        // case: a top-level scalar ends the previous section and a malformed setting leaves it intact
        char path_template[] = "/tmp/alpacahttp_test_sections_XXXXXX";
        const int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        std::ofstream(path_template) << "server:\n"
                                        "  name: Telescope Site\n"
                                        "  malformed line\n"
                                        "  manufacturer: Local Observatory\n"
                                        "metadata: ignored\n"
                                        "  name: This is outside server\n";
        alpacahttp::Config configured;
        EXPECT(configured.load(path_template));
        EXPECT(configured.server_name() == "Telescope Site");
        EXPECT(configured.manufacturer() == "Local Observatory");
        ::unlink(path_template);
    }

    {
        // case: invalid environment values preserve file settings and log levels are mapped consistently
        char path_template[] = "/tmp/alpacahttp_test_env_fallbacks_XXXXXX";
        const int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        std::ofstream(path_template) << "http:\n"
                                        "  port: 6811\n"
                                        "server:\n"
                                        "  motion_watchdog_seconds: 42\n"
                                        "discovery:\n"
                                        "  enabled: true\n"
                                        "logging:\n"
                                        "  level: trace\n"
                                        "  file_enabled: false\n";
        EXPECT(::setenv("ALPACAHTTP_PORT", "invalid", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_DISCOVERY", "FALSE", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_MOTION_WATCHDOG_SECONDS", "invalid", 1) == 0);
        EXPECT(::setenv("ALPACAHTTP_FILE_LOGGING", "invalid", 1) == 0);
        ::unsetenv("ALPACAHTTP_LOG_LEVEL");
        alpacahttp::Config configured;
        EXPECT(configured.load(path_template));
        EXPECT(configured.http_port() == 6811);
        EXPECT(!configured.discovery_enabled());
        EXPECT(configured.motion_watchdog_seconds() == 42);
        EXPECT(!configured.file_logging_enabled());
        EXPECT(configured.log_level() == alpacahttp::LogLevel::DEBUG);

        const auto log_level_for = [&](const char* name) {
            EXPECT(::setenv("ALPACAHTTP_LOG_LEVEL", name, 1) == 0);
            EXPECT(configured.load(path_template));
            return configured.log_level();
        };
        EXPECT(log_level_for("TRACE") == alpacahttp::LogLevel::DEBUG);
        EXPECT(log_level_for("debug") == alpacahttp::LogLevel::DEBUG);
        EXPECT(log_level_for("warn") == alpacahttp::LogLevel::WARNING);
        EXPECT(log_level_for("error") == alpacahttp::LogLevel::ERROR);
        EXPECT(log_level_for("critical") == alpacahttp::LogLevel::ERROR);
        EXPECT(log_level_for("info") == alpacahttp::LogLevel::INFO);
        EXPECT(log_level_for("unknown") == alpacahttp::LogLevel::INFO);

        EXPECT(::setenv("ALPACAHTTP_FILE_LOGGING", "true", 1) == 0);
        EXPECT(configured.load(path_template));
        EXPECT(configured.file_logging_enabled());
        ::unsetenv("ALPACAHTTP_PORT");
        ::unsetenv("ALPACAHTTP_DISCOVERY");
        ::unsetenv("ALPACAHTTP_MOTION_WATCHDOG_SECONDS");
        ::unsetenv("ALPACAHTTP_FILE_LOGGING");
        ::unsetenv("ALPACAHTTP_LOG_LEVEL");
        ::unlink(path_template);
    }

    std::cout << "All configuration tests passed!\n";
    return 0;
}
