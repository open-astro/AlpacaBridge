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

#include <alpacahttp/config.h>
#include <alpacahttp/util/logging_adapter.h>
#include <alpacahttp/util/yaml_comment.h>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <string_view>

namespace alpacahttp {

namespace {

// A tab counts as indentation, as the config writer (update_config_values()
// in router.cpp) reads it: a key a hand edit indented with a tab stays in its
// section instead of ending it (#2087).
int count_leading_indent(const std::string& line) {
    int count = 0;
    for (char ch : line) {
        if (ch != ' ' && ch != '\t') {
            break;
        }
        ++count;
    }
    return count;
}

std::string trim_copy(std::string_view input) { return std::string(util::trim_view(input)); }

std::string unquote_string(const std::string& value) {
    if (value.size() < 2) {
        return value;
    }
    char first = value.front();
    char last = value.back();
    if (first == '\'' && last == '\'') {
        return value.substr(1, value.size() - 2);
    }
    if (first == '"' && last == '"') {
        // Double-quoted values are written by the config rewriter with
        // backslash escapes (see escape_yaml_string in router.cpp); reverse
        // them so a value containing " \ or whitespace escapes round-trips.
        std::string inner = value.substr(1, value.size() - 2);
        std::string result;
        result.reserve(inner.size());
        for (std::size_t i = 0; i < inner.size(); ++i) {
            if (inner[i] == '\\' && i + 1 < inner.size()) {
                char next = inner[++i];
                switch (next) {
                    case 'n':
                        result.push_back('\n');
                        break;
                    case 'r':
                        result.push_back('\r');
                        break;
                    case 't':
                        result.push_back('\t');
                        break;
                    default:
                        result.push_back(next);
                        break;
                }
            } else {
                result.push_back(inner[i]);
            }
        }
        return result;
    }
    return value;
}

bool parse_bool_value(const std::string& value, bool& result) {
    std::string lower = value;
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (lower == "true" || lower == "1" || lower == "yes") {
        result = true;
        return true;
    }
    if (lower == "false" || lower == "0" || lower == "no") {
        result = false;
        return true;
    }
    return false;
}

// A UDP/TCP port, 1-65535 (0 would bind a random port no client can find). Digits only:
// stoul would take "-5" as a huge unsigned value.
bool parse_port_value(const std::string& value, std::uint16_t& result) {
    if (value.empty() || !std::all_of(value.begin(), value.end(), [](unsigned char c) { return std::isdigit(c); }) ||
        value.size() > 5) {
        return false;
    }
    const unsigned long parsed = std::stoul(value);
    if (parsed < 1 || parsed > std::numeric_limits<std::uint16_t>::max()) {
        return false;
    }
    result = static_cast<std::uint16_t>(parsed);
    return true;
}

bool parse_size_value(const std::string& value, std::size_t& result) {
    try {
        auto parsed = std::stoull(value);
        result = static_cast<std::size_t>(parsed);
        return true;
    } catch (...) {
        return false;
    }
}

// logging.max_file_size_mb and logging.max_total_size_mb: a negative or
// unparsable value is rejected so the caller keeps its current value; it never
// turns the cap off (0 does).
bool parse_log_size_mb(const std::string& value, int& result) {
    try {
        const int parsed = std::stoi(value);
        if (parsed < 0) {
            return false;
        }
        result = parsed;
        return true;
    } catch (...) {
        return false;
    }
}

}  // namespace

namespace {

// `hosts` comes in empty, by value: a local returned by name would leave its
// exception cleanup on the closing brace, a line no input reaches (#2897).
std::vector<std::string> split_host_list_into(std::vector<std::string> hosts, std::string_view value) {
    std::size_t start = 0;
    while (start <= value.size()) {
        auto end = value.find(',', start);
        if (end == std::string_view::npos) {
            end = value.size();
        }
        std::string entry = trim_copy(value.substr(start, end - start));
        if (!entry.empty()) {
            hosts.push_back(std::move(entry));
        }
        start = end + 1;
    }
    return hosts;
}

}  // namespace

std::vector<std::string> split_host_list(std::string_view value) { return split_host_list_into({}, value); }

void Config::load_config_from_yaml(const std::string& config_path) {
    std::ifstream file(config_path);
    if (!file.is_open()) {
        return;
    }

    std::string current_section;
    std::string line;
    while (std::getline(file, line)) {
        std::string no_comment = alpacahttp::util::strip_yaml_comment(line);
        std::string trimmed = trim_copy(no_comment);
        if (trimmed.empty()) {
            continue;
        }

        int indent = count_leading_indent(line);
        if (indent == 0) {
            if (!trimmed.empty() && trimmed.back() == ':') {
                current_section = trimmed.substr(0, trimmed.size() - 1);
            } else {
                current_section.clear();
            }
            continue;
        }

        auto delimiter = trimmed.find(':');
        if (delimiter == std::string::npos) {
            continue;
        }

        std::string key = trim_copy(trimmed.substr(0, delimiter));
        std::string value = trim_copy(trimmed.substr(delimiter + 1));
        value = unquote_string(value);

        if (current_section == "http") {
            if (key == "port") {
                // Same rule as ALPACAHTTP_PORT and discovery.port (#1741): 0 would bind a random port no client can
                // find, and a malformed value used to be dropped without a word.
                if (!parse_port_value(value, http_port_)) {
                    util::log_warning("Ignoring http.port '" + value + "': expected 1-65535; keeping " +
                                      std::to_string(http_port_));
                }
            } else if (key == "thread_pool_size") {
                std::size_t parsed = 0;
                if (parse_size_value(value, parsed)) {
                    set_thread_pool_size(parsed);
                }
            } else if (key == "max_connections") {
                // Through the setter so the file and the environment clamp
                // the same way.
                std::size_t parsed = 0;
                if (parse_size_value(value, parsed)) {
                    set_max_connections(parsed);
                }
            } else if (key == "max_connections_per_ip") {
                std::size_t parsed = 0;
                if (parse_size_value(value, parsed)) {
                    set_max_connections_per_ip(parsed);
                }
            } else if (key == "keep_alive_lifetime_seconds") {
                std::size_t parsed = 0;
                if (parse_size_value(value, parsed) &&
                    parsed <= static_cast<std::size_t>(std::numeric_limits<int>::max())) {
                    set_keep_alive_lifetime_seconds(static_cast<int>(parsed));
                }
            } else if (key == "allowed_hosts") {
                allowed_hosts_ = split_host_list(value);
            } else if (key == "host_check_enabled") {
                bool enabled = host_check_enabled_;
                if (parse_bool_value(value, enabled)) {
                    host_check_enabled_ = enabled;
                }
            }
        } else if (current_section == "discovery") {
            if (key == "enabled") {
                bool enabled = discovery_enabled_;
                if (parse_bool_value(value, enabled)) {
                    discovery_enabled_ = enabled;
                }
            } else if (key == "port") {
                if (!parse_port_value(value, discovery_port_)) {
                    util::log_warning("Ignoring discovery.port '" + value + "': expected 1-65535; keeping " +
                                      std::to_string(discovery_port_));
                }
            }
        } else if (current_section == "logging") {
            if (key == "level") {
                log_level_ = parse_log_level(value);
            } else if (key == "directory") {
                if (!value.empty()) {
                    log_directory_ = value;
                }
            } else if (key == "file_enabled") {
                bool enabled = file_logging_enabled_;
                if (parse_bool_value(value, enabled)) {
                    file_logging_enabled_ = enabled;
                }
            } else if (key == "retention_days") {
                try {
                    int parsed = std::stoi(value);
                    if (parsed < 0) parsed = 0;
                    log_retention_days_ = parsed;
                } catch (...) {
                    // Keep default
                }
            } else if (key == "max_file_size_mb") {
                int parsed = 0;
                if (parse_log_size_mb(value, parsed)) {
                    log_max_file_size_mb_ = parsed;
                }
            } else if (key == "max_total_size_mb") {
                int parsed = 0;
                if (parse_log_size_mb(value, parsed)) {
                    log_max_total_size_mb_ = parsed;
                }
            }
        } else if (current_section == "server") {
            if (key == "name") {
                server_name_ = value;
            } else if (key == "manufacturer") {
                manufacturer_ = value;
            } else if (key == "location") {
                location_ = value;
            } else if (key == "profile_name") {
                profile_name_ = value;
            } else if (key == "sync_system_clock_from_clients") {
                bool enabled = sync_system_clock_from_clients_;
                if (parse_bool_value(value, enabled)) {
                    sync_system_clock_from_clients_ = enabled;
                }
            } else if (key == "motion_watchdog_seconds") {
                // open-astro#547. Through the setter so the file and the
                // environment clamp alike (negative -> 0, disabled). A
                // signed std::stoi, not parse_size_value: 0 is a legitimate
                // value here (unlike the unsigned http: keys above).
                try {
                    set_motion_watchdog_seconds(std::stoi(value));
                } catch (...) {  // NOLINT(bugprone-empty-catch): unparseable keeps the default
                    // Unparseable: keep the default.
                }
            } else if (key == "update_packages_url") {
                // Software update check (docs/software-update.md). An
                // explicit empty string disables the check.
                update_packages_url_ = value;
            } else if (key == "update_release_notes_url") {
                update_release_notes_url_ = value;
            } else if (key == "update_release_url") {
                update_release_url_ = value;
            }
        }
    }
}

bool Config::load(const std::string& config_path) {
    config_path_ = config_path;
    load_config_from_yaml(config_path_);
    apply_environment_overrides();
    return true;
}

bool Config::load_default() {
    // Try to load from default location
    const std::string primary = "config/default.yaml";
    {
        std::ifstream file(primary);
        if (file.is_open()) {
            return load(primary);
        }
    }

    const std::string fallback = "AlpacaHTTP/config/default.yaml";
    {
        std::ifstream file(fallback);
        if (file.is_open()) {
            return load(fallback);
        }
    }

    return load(primary);
}

LogLevel Config::parse_log_level(const std::string& level_str) {
    using alpacacore::logging::LogLevel;
    switch (util::parse_log_level_name(level_str).value_or(LogLevel::Info)) {
        case LogLevel::Trace:
        case LogLevel::Debug:
            return alpacahttp::LogLevel::DEBUG;
        case LogLevel::Warn:
            return alpacahttp::LogLevel::WARNING;
        case LogLevel::Error:
        case LogLevel::Critical:
            return alpacahttp::LogLevel::ERROR;
        case LogLevel::Info:
            break;
    }
    return alpacahttp::LogLevel::INFO;
}

bool Config::is_device_enabled(const std::string&, std::uint32_t) const { return true; }

void Config::apply_environment_overrides() {
    const char* port_env = std::getenv("ALPACAHTTP_PORT");
    if (port_env) {
        if (!parse_port_value(port_env, http_port_)) {
            util::log_warning("Ignoring ALPACAHTTP_PORT: expected 1-65535; keeping " + std::to_string(http_port_));
        }
    }

    const char* discovery_env = std::getenv("ALPACAHTTP_DISCOVERY");
    if (discovery_env) {
        std::string discovery_str = discovery_env;
        std::transform(discovery_str.begin(), discovery_str.end(), discovery_str.begin(), ::tolower);
        discovery_enabled_ = (discovery_str == "true" || discovery_str == "1");
    }

    const char* discovery_port_env = std::getenv("ALPACAHTTP_DISCOVERY_PORT");
    if (discovery_port_env) {
        if (!parse_port_value(discovery_port_env, discovery_port_)) {
            util::log_warning("Ignoring ALPACAHTTP_DISCOVERY_PORT: expected 1-65535; keeping " +
                              std::to_string(discovery_port_));
        }
    }

    const char* log_level_env = std::getenv("ALPACAHTTP_LOG_LEVEL");
    if (log_level_env) {
        log_level_ = parse_log_level(log_level_env);
    }

    const char* server_name_env = std::getenv("ALPACAHTTP_SERVER_NAME");
    if (server_name_env) {
        server_name_ = server_name_env;
    }

    const char* manufacturer_env = std::getenv("ALPACAHTTP_MANUFACTURER");
    if (manufacturer_env) {
        manufacturer_ = manufacturer_env;
    }

    const char* location_env = std::getenv("ALPACAHTTP_LOCATION");
    if (location_env) {
        location_ = location_env;
    }

    const char* profile_name_env = std::getenv("ALPACAHTTP_PROFILE_NAME");
    if (profile_name_env) {
        profile_name_ = profile_name_env;
    }

    const char* thread_pool_env = std::getenv("ALPACAHTTP_THREAD_POOL_SIZE");
    if (thread_pool_env) {
        try {
            set_thread_pool_size(static_cast<std::size_t>(std::stoul(thread_pool_env)));
        } catch (...) {
            // Invalid value, use default
        }
    }

    // An unparseable value leaves the default in place (parse_size_value
    // reports failure instead of throwing).
    const char* max_connections_env = std::getenv("ALPACAHTTP_MAX_CONNECTIONS");
    if (max_connections_env) {
        std::size_t parsed = 0;
        if (parse_size_value(max_connections_env, parsed)) {
            set_max_connections(parsed);
        }
    }

    const char* per_ip_env = std::getenv("ALPACAHTTP_MAX_CONNECTIONS_PER_IP");
    if (per_ip_env) {
        std::size_t parsed = 0;
        if (parse_size_value(per_ip_env, parsed)) {
            set_max_connections_per_ip(parsed);
        }
    }

    const char* lifetime_env = std::getenv("ALPACAHTTP_KEEP_ALIVE_LIFETIME_SECONDS");
    if (lifetime_env) {
        std::size_t parsed = 0;
        if (parse_size_value(lifetime_env, parsed) &&
            parsed <= static_cast<std::size_t>(std::numeric_limits<int>::max())) {
            set_keep_alive_lifetime_seconds(static_cast<int>(parsed));
        }
    }

    const char* watchdog_env = std::getenv("ALPACAHTTP_MOTION_WATCHDOG_SECONDS");
    if (watchdog_env) {
        try {
            set_motion_watchdog_seconds(std::stoi(watchdog_env));
        } catch (...) {  // NOLINT(bugprone-empty-catch): unparseable keeps the file value
            // Unparseable: keep whatever the file (or the default) set.
        }
    }

    // open-astro#787: http.allowed_hosts and http.host_check_enabled have no
    // environment override. The web UI edits them and writes the file, so
    // the file is their only source; a variable would hide the UI's value.

    const char* packages_url_env = std::getenv("ALPACAHTTP_UPDATE_PACKAGES_URL");
    if (packages_url_env) {
        // Empty disables the check, so an explicitly empty variable counts.
        update_packages_url_ = packages_url_env;
    }
    if (const char* v = std::getenv("ALPACAHTTP_UPDATE_RELEASE_NOTES_URL")) {
        update_release_notes_url_ = v;
    }
    if (const char* v = std::getenv("ALPACAHTTP_UPDATE_RELEASE_URL")) {
        update_release_url_ = v;
    }

    const char* log_dir_env = std::getenv("ALPACAHTTP_LOG_DIRECTORY");
    if (log_dir_env && *log_dir_env) {
        log_directory_ = log_dir_env;
    }

    const char* file_log_env = std::getenv("ALPACAHTTP_FILE_LOGGING");
    if (file_log_env) {
        bool enabled = file_logging_enabled_;
        if (parse_bool_value(file_log_env, enabled)) {
            file_logging_enabled_ = enabled;
        }
    }

    const char* retention_env = std::getenv("ALPACAHTTP_LOG_RETENTION_DAYS");
    if (retention_env) {
        try {
            int parsed = std::stoi(retention_env);
            if (parsed < 0) parsed = 0;
            log_retention_days_ = parsed;
        } catch (...) {
            // Keep value from yaml/default
        }
    }

    const char* max_size_env = std::getenv("ALPACAHTTP_LOG_MAX_FILE_SIZE_MB");
    if (max_size_env) {
        int parsed = 0;
        if (parse_log_size_mb(max_size_env, parsed)) {
            log_max_file_size_mb_ = parsed;
        }
    }

    const char* max_total_env = std::getenv("ALPACAHTTP_LOG_MAX_TOTAL_SIZE_MB");
    if (max_total_env) {
        int parsed = 0;
        if (parse_log_size_mb(max_total_env, parsed)) {
            log_max_total_size_mb_ = parsed;
        }
    }
}

} // namespace alpacahttp
