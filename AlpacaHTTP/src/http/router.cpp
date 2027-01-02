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

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/camera_driver.h>
#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/device_registry.h>
#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/action_name.h>
#include <alpacacore/util/alignment_mode.h>
#include <alpacacore/util/atomic_file.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/hardware_config_refusal.h>
#include <alpacacore/util/image_validation.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/move_axis_lease.h>
#include <alpacacore/util/power_port_state_store.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/unique_id.h>
#include <alpacahttp/config.h>
#include <alpacahttp/json_utils.h>
#include <alpacahttp/router.h>
#include <alpacahttp/util/error_mapping.h>
#include <alpacahttp/util/host_timezone.h>
#include <alpacahttp/util/log_text.h>
#include <alpacahttp/util/logging_adapter.h>
#include <alpacahttp/util/url_password.h>
#include <alpacahttp/util/yaml_comment.h>
#include <alpacahttp/version.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <zlib.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iomanip>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include "../core/catalog_json.h"
#include "client_connection_ledger.h"
#include "device_call.h"
#include "image_payload.h"
#include "management_call.h"
#include "persisted_config_store.h"
#include "rig_busy.h"
#include "router_helpers.h"
#include "secret_store.h"
#include "thread_join.h"

namespace {

using alpacacore::logging::LogLevel;
using alpacahttp::find_json_value;
using alpacahttp::get_form_value;
using alpacahttp::to_lower_copy;

// An exception's text, made safe for a log line (issue #2087). Every log call
// in this file passes `what()` through here: a message that quotes a decoded
// client value would otherwise put its raw control bytes in the log and could
// forge a line (#847). The 4096-byte cap matches the device-call path.
std::string log_what(const std::exception& e) { return alpacahttp::util::escape_for_log(e.what(), 4096); }

// Indexed by LogLevel, Trace through Critical.
constexpr std::array<const char*, 6> kLogLevelNames = {"TRACE", "DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"};
static_assert(static_cast<std::size_t>(LogLevel::Critical) + 1 == kLogLevelNames.size());

std::string log_level_to_string(LogLevel level) { return kLogLevelNames.at(static_cast<std::size_t>(level)); }

// Gzip-compress a buffer (RFC 1952 framing via zlib windowBits 15+16).
// Throws std::runtime_error on any zlib failure.
// zlib's avail_in/avail_out are 32-bit: the one caller, the log archive, caps
// its input far below uInt (the static_assert beside kMaxArchiveBytes).
std::string gzip_compress(const std::string& input) {
    z_stream stream{};
    if (deflateInit2(&stream, Z_DEFAULT_COMPRESSION, Z_DEFLATED, 15 + 16, 8, Z_DEFAULT_STRATEGY) != Z_OK) {
        throw std::runtime_error("deflateInit2 failed");
    }
    struct ZStreamGuard {
        z_stream* stream;
        ~ZStreamGuard() { deflateEnd(stream); }
    } guard{&stream};

    std::string output;
    // The archive cap keeps deflateBound's result (slightly larger than the
    // input) within uInt range, so both avail casts below are safe.
    output.resize(deflateBound(&stream, static_cast<uLong>(input.size())));
    stream.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(input.data()));
    stream.avail_in = static_cast<uInt>(input.size());
    stream.next_out = reinterpret_cast<Bytef*>(output.data());
    stream.avail_out = static_cast<uInt>(output.size());

    const int rc = deflate(&stream, Z_FINISH);
    if (rc != Z_STREAM_END) {
        throw std::runtime_error("deflate failed (rc=" + std::to_string(rc) + ")");
    }
    output.resize(stream.total_out);
    return output;
}

// Escape a value for a double-quoted scalar in the hand-rolled config
// writer. Config::unquote_string() reverses these escapes on load, so the
// two must stay symmetric. Newlines and other control characters must never
// reach the file verbatim - the line-based reader would misparse them as
// new config entries.
// The result comes in by value and goes back out (#2897): a local returned by
// name would leave its exception cleanup on the closing brace, a line no input
// reaches.
std::string escape_yaml_into(std::string escaped, const std::string& value) {
    escaped.reserve(value.size());
    for (char ch : value) {
        switch (ch) {
            case '\\':
                escaped += "\\\\";
                break;
            case '"':
                escaped += "\\\"";
                break;
            case '\n':
                escaped += "\\n";
                break;
            case '\r':
                escaped += "\\r";
                break;
            case '\t':
                escaped += "\\t";
                break;
            default:
                if (static_cast<unsigned char>(ch) >= 0x20) {
                    escaped.push_back(ch);
                }
                // Other control characters are dropped - they have no
                // meaning in a friendly name or location string.
                break;
        }
    }
    return escaped;
}

std::string escape_yaml_string(const std::string& value) { return escape_yaml_into({}, value); }

using ConfigKeyValues = std::vector<std::pair<std::string, std::string>>;
// One top-level section and the keys to set under it, e.g. {"http", {...}}.
using ConfigSectionValues = std::pair<std::string, ConfigKeyValues>;

// Replaces config.yaml in one atomic step; a failed write leaves the old file as it was (#1689).
bool write_config_file(const std::string& config_path, const std::string& text, std::string& error_message) {
    try {
        alpacacore::util::write_file_atomic(config_path, text);
        return true;
    } catch (const std::exception& e) {
        error_message = std::string("Unable to write config file: ") + e.what();
        return false;
    }
}

// Update keys under one or more top-level sections of the config file (the
// `server:`, `http:` and `discovery:` ones) in a single read/rewrite pass, so a request that
// sets several values can never leave the file with only some of them
// applied. An existing key is replaced in place, a missing key is appended to
// its section, and a missing section is appended to the file.
// The one caller, the description write, passes a set path and at least one value.
bool update_config_values(const std::string& config_path, const std::vector<ConfigSectionValues>& sections,
                          std::string& error_message) {
    std::ifstream input(config_path);
    if (!input.is_open()) {
        std::ostringstream output;
        for (const auto& [section, values] : sections) {
            if (values.empty()) {
                continue;
            }
            output << section << ":\n";
            for (const auto& [key, value] : values) {
                output << "  " << key << ": \"" << escape_yaml_string(value) << "\"\n";
            }
        }
        return write_config_file(config_path, output.str(), error_message);
    }

    std::vector<std::string> lines;
    std::string line;
    while (std::getline(input, line)) {
        lines.push_back(line);
    }

    // A tab counts as indentation, as Config::load_config_from_yaml() reads
    // it: a hand-edited key indented with a tab sits inside its section, so
    // it neither ends the section nor is shadowed by a duplicate (#2087).
    auto leading_spaces = [](const std::string& text) {
        std::size_t count = 0;
        while (count < text.size() && (text[count] == ' ' || text[count] == '\t')) {
            ++count;
        }
        return count;
    };

    auto trim_copy = [](std::string_view value) {
        std::size_t start = 0;
        std::size_t end = value.size();
        while (start < end && std::isspace(static_cast<unsigned char>(value[start]))) {
            ++start;
        }
        while (end > start && std::isspace(static_cast<unsigned char>(value[end - 1]))) {
            --end;
        }
        return std::string(value.substr(start, end - start));
    };

    // Index into `sections` of the section the current line sits in, or
    // sections.size() outside every section we edit.
    std::size_t current = sections.size();
    std::vector<bool> section_found(sections.size(), false);
    std::vector<std::vector<bool>> written;
    written.reserve(sections.size());
    for (const auto& section : sections) {
        written.emplace_back(section.second.size(), false);
    }
    std::vector<std::string> output;
    output.reserve(lines.size() + 8);

    // Output index just past the last content line of the current section, so
    // keys added at the section's end land before its trailing blank and
    // comment lines.
    std::size_t section_end = 0;

    auto append_unwritten = [&](std::size_t section_index, std::size_t indent) {
        const auto& values = sections[section_index].second;
        std::vector<std::string> added;
        for (std::size_t i = 0; i < values.size(); ++i) {
            if (!written[section_index][i]) {
                added.push_back(std::string(indent, ' ') + values[i].first + ": \"" +
                                escape_yaml_string(values[i].second) + "\"");
                written[section_index][i] = true;
            }
        }
        if (added.empty()) {
            return;
        }
        output.insert(output.begin() + static_cast<std::ptrdiff_t>(std::min(section_end, output.size())), added.begin(),
                      added.end());
    };

    for (const auto& current_line : lines) {
        std::string stripped_comment = alpacahttp::util::strip_yaml_comment(current_line);
        std::string trimmed = trim_copy(stripped_comment);
        std::size_t indent = leading_spaces(current_line);

        // Only a top-level key ends a section; blank and comment lines at
        // column 0 sit inside it (a hand-edited file may leave a gap).
        if (indent == 0 && !(current < sections.size() && trimmed.empty())) {
            if (current < sections.size()) {
                append_unwritten(current, 2);
            }
            current = sections.size();
            for (std::size_t i = 0; i < sections.size(); ++i) {
                if (trimmed == sections[i].first + ":") {
                    current = i;
                    section_found[i] = true;
                    break;
                }
            }
            output.push_back(current_line);
            section_end = output.size();
            continue;
        }

        bool replaced = false;
        if (current < sections.size() && !trimmed.empty()) {
            auto delimiter = trimmed.find(':');
            if (delimiter != std::string::npos) {
                std::string key = trim_copy(trimmed.substr(0, delimiter));
                const auto& values = sections[current].second;
                for (std::size_t i = 0; i < values.size() && !replaced; ++i) {
                    if (values[i].first == key) {
                        // Keep the old line's trailing comment, with the
                        // whitespace that sat before the '#'.
                        std::string replacement = current_line.substr(0, indent);
                        replacement += key;
                        replacement += ": \"";
                        replacement += escape_yaml_string(values[i].second);
                        replacement += '"';
                        if (stripped_comment.size() < current_line.size()) {
                            std::size_t gap = stripped_comment.size();
                            while (gap > 0 && std::isspace(static_cast<unsigned char>(stripped_comment[gap - 1]))) {
                                --gap;
                            }
                            replacement.append(stripped_comment, gap, std::string::npos);
                            replacement.append(current_line, stripped_comment.size(), std::string::npos);
                        }
                        output.push_back(std::move(replacement));
                        written[current][i] = true;
                        replaced = true;
                    }
                }
            }
        }

        if (!replaced) {
            output.push_back(current_line);
        }
        if (!trimmed.empty()) {
            section_end = output.size();
        }
    }

    if (current < sections.size()) {
        append_unwritten(current, 2);
    }

    for (std::size_t i = 0; i < sections.size(); ++i) {
        if (section_found[i] || sections[i].second.empty()) {
            continue;
        }
        if (!output.empty() && !output.back().empty()) {
            output.push_back("");
        }
        output.push_back(sections[i].first + ":");
        section_end = output.size();
        append_unwritten(i, 2);
    }

    std::string text;
    for (const auto& output_line : output) {
        text += output_line;
        text += '\n';
    }
    return write_config_file(config_path, text, error_message);
}

// Throw a parameter-validation failure with an explicit ASCOM error code, so
// the ErrorNumber on the wire is deterministic rather than inferred from the
// message text. For a value that parsed but is out of range (InvalidValue,
// 0x401, HTTP 200); a missing or unparseable parameter is throw_bad_request().
[[noreturn]] void throw_invalid_value(const std::string& message) {
    throw alpacacore::AlpacaException(message, alpacacore::AlpacaError::InvalidValue);
}

bool is_lowercase_ascii(const std::string& value) {
    for (unsigned char c : value) {
        if (c >= 'A' && c <= 'Z') {
            return false;
        }
    }
    return true;
}

// The verb masks below mirror the GET/PUT branches of each dispatch_*_method,
// not AlpacaDeviceAPI_v1.yaml. They include this repo's extensions: PUT on
// filter wheel names/focusoffsets and rotator targetposition (GET-only in the
// spec), and GET on switch cancelasync (PUT-only in the spec; the GET cancels
// nothing and answers NotImplemented, #576). Narrowing a mask to
// match the spec would turn a call that works today into a 400.
enum : std::uint8_t {
    kVerbGet = 1,
    kVerbPut = 2,
};

const std::unordered_map<std::string, unsigned> kCommonMethods = {
    {"action", kVerbPut},           {"commandblind", kVerbPut}, {"commandbool", kVerbPut},
    {"commandstring", kVerbPut},    {"connect", kVerbPut},      {"connected", kVerbGet | kVerbPut},
    {"connecting", kVerbGet},       {"description", kVerbGet},  {"devicestate", kVerbGet},
    {"disconnect", kVerbPut},       {"driverinfo", kVerbGet},   {"driverversion", kVerbGet},
    {"interfaceversion", kVerbGet}, {"name", kVerbGet},         {"supportedactions", kVerbGet},
};

const std::unordered_map<std::string, unsigned> kTelescopeMethods = {
    {"abortslew", kVerbPut},
    {"alignmentmode", kVerbGet},
    {"altitude", kVerbGet},
    {"aperturearea", kVerbGet},
    {"aperturediameter", kVerbGet},
    {"athome", kVerbGet},
    {"atpark", kVerbGet},
    {"axisrates", kVerbGet},
    {"azimuth", kVerbGet},
    {"canfindhome", kVerbGet},
    {"canmoveaxis", kVerbGet},
    {"canpark", kVerbGet},
    {"canpulseguide", kVerbGet},
    {"cansetdeclinationrate", kVerbGet},
    {"cansetguiderates", kVerbGet},
    {"cansetpark", kVerbGet},
    {"cansetpierside", kVerbGet},
    {"cansetrightascensionrate", kVerbGet},
    {"cansettracking", kVerbGet},
    {"canslew", kVerbGet},
    {"canslewaltaz", kVerbGet},
    {"canslewaltazasync", kVerbGet},
    {"canslewasync", kVerbGet},
    {"cansync", kVerbGet},
    {"cansyncaltaz", kVerbGet},
    {"canunpark", kVerbGet},
    {"declination", kVerbGet},
    {"declinationrate", kVerbGet | kVerbPut},
    {"destinationsideofpier", kVerbGet},
    {"doesrefraction", kVerbGet | kVerbPut},
    {"equatorialsystem", kVerbGet},
    {"findhome", kVerbPut},
    {"focallength", kVerbGet},
    {"guideratedeclination", kVerbGet | kVerbPut},
    {"guideraterightascension", kVerbGet | kVerbPut},
    {"ispulseguiding", kVerbGet},
    {"moveaxis", kVerbPut},
    {"park", kVerbPut},
    {"pulseguide", kVerbPut},
    {"rightascension", kVerbGet},
    {"rightascensionrate", kVerbGet | kVerbPut},
    {"setpark", kVerbPut},
    {"sideofpier", kVerbGet | kVerbPut},
    {"siderealtime", kVerbGet},
    {"siteelevation", kVerbGet | kVerbPut},
    {"sitelatitude", kVerbGet | kVerbPut},
    {"sitelongitude", kVerbGet | kVerbPut},
    {"slewing", kVerbGet},
    {"slewsettletime", kVerbGet | kVerbPut},
    {"slewtoaltaz", kVerbPut},
    {"slewtoaltazasync", kVerbPut},
    {"slewtocoordinates", kVerbPut},
    {"slewtocoordinatesasync", kVerbPut},
    {"slewtotarget", kVerbPut},
    {"slewtotargetasync", kVerbPut},
    {"synctoaltaz", kVerbPut},
    {"synctocoordinates", kVerbPut},
    {"synctotarget", kVerbPut},
    {"targetdeclination", kVerbGet | kVerbPut},
    {"targetrightascension", kVerbGet | kVerbPut},
    {"tracking", kVerbGet | kVerbPut},
    {"trackingrate", kVerbGet | kVerbPut},
    {"trackingrates", kVerbGet},
    {"unpark", kVerbPut},
    {"utcdate", kVerbGet | kVerbPut},
};

const std::unordered_map<std::string, unsigned> kCameraMethods = {
    {"abortexposure", kVerbPut},
    {"bayeroffsetx", kVerbGet},
    {"bayeroffsety", kVerbGet},
    {"binx", kVerbGet | kVerbPut},
    {"biny", kVerbGet | kVerbPut},
    {"camerastate", kVerbGet},
    {"cameraxsize", kVerbGet},
    {"cameraysize", kVerbGet},
    {"canabortexposure", kVerbGet},
    {"canasymmetricbin", kVerbGet},
    {"canfastreadout", kVerbGet},
    {"cangetcoolerpower", kVerbGet},
    {"canpulseguide", kVerbGet},
    {"cansetccdtemperature", kVerbGet},
    {"canstopexposure", kVerbGet},
    {"ccdtemperature", kVerbGet},
    {"cooleron", kVerbGet | kVerbPut},
    {"coolerpower", kVerbGet},
    {"electronsperadu", kVerbGet},
    {"exposuremax", kVerbGet},
    {"exposuremin", kVerbGet},
    {"exposureresolution", kVerbGet},
    {"fastreadout", kVerbGet | kVerbPut},
    {"fullwellcapacity", kVerbGet},
    {"gain", kVerbGet | kVerbPut},
    {"gainmax", kVerbGet},
    {"gainmin", kVerbGet},
    {"gains", kVerbGet},
    {"hasshutter", kVerbGet},
    {"heatsinktemperature", kVerbGet},
    {"imagearray", kVerbGet},
    {"imagearrayvariant", kVerbGet},
    {"imageready", kVerbGet},
    {"ispulseguiding", kVerbGet},
    {"lastexposureduration", kVerbGet},
    {"lastexposurestarttime", kVerbGet},
    {"maxadu", kVerbGet},
    {"maxbinx", kVerbGet},
    {"maxbiny", kVerbGet},
    {"numx", kVerbGet | kVerbPut},
    {"numy", kVerbGet | kVerbPut},
    {"offset", kVerbGet | kVerbPut},
    {"offsetmax", kVerbGet},
    {"offsetmin", kVerbGet},
    {"offsets", kVerbGet},
    {"percentcompleted", kVerbGet},
    {"pixelsizex", kVerbGet},
    {"pixelsizey", kVerbGet},
    {"pulseguide", kVerbPut},
    {"readoutmode", kVerbGet | kVerbPut},
    {"readoutmodes", kVerbGet},
    {"sensorname", kVerbGet},
    {"sensortype", kVerbGet},
    {"setccdtemperature", kVerbGet | kVerbPut},
    {"startexposure", kVerbPut},
    {"startx", kVerbGet | kVerbPut},
    {"starty", kVerbGet | kVerbPut},
    {"stopexposure", kVerbPut},
    {"subexposureduration", kVerbGet | kVerbPut},
};

const std::unordered_map<std::string, unsigned> kFilterWheelMethods = {
    {"focusoffsets", kVerbGet | kVerbPut},
    {"names", kVerbGet | kVerbPut},
    {"position", kVerbGet | kVerbPut},
};

const std::unordered_map<std::string, unsigned> kFocuserMethods = {
    {"absolute", kVerbGet},          {"halt", kVerbPut},        {"ismoving", kVerbGet},
    {"maxincrement", kVerbGet},      {"maxstep", kVerbGet},     {"move", kVerbPut},
    {"position", kVerbGet},          {"stepsize", kVerbGet},    {"tempcomp", kVerbGet | kVerbPut},
    {"tempcompavailable", kVerbGet}, {"temperature", kVerbGet},
};

const std::unordered_map<std::string, unsigned> kRotatorMethods = {
    {"canreverse", kVerbGet},         {"halt", kVerbPut},     {"ismoving", kVerbGet},
    {"mechanicalposition", kVerbGet}, {"move", kVerbPut},     {"moveabsolute", kVerbPut},
    {"movemechanical", kVerbPut},     {"position", kVerbGet}, {"reverse", kVerbGet | kVerbPut},
    {"stepsize", kVerbGet},           {"sync", kVerbPut},     {"targetposition", kVerbGet | kVerbPut},
};

const std::unordered_map<std::string, unsigned> kDomeMethods = {
    {"abortslew", kVerbPut},      {"altitude", kVerbGet},
    {"athome", kVerbGet},         {"atpark", kVerbGet},
    {"azimuth", kVerbGet},        {"canfindhome", kVerbGet},
    {"canpark", kVerbGet},        {"cansetaltitude", kVerbGet},
    {"cansetazimuth", kVerbGet},  {"cansetpark", kVerbGet},
    {"cansetshutter", kVerbGet},  {"canslave", kVerbGet},
    {"cansyncazimuth", kVerbGet}, {"closeshutter", kVerbPut},
    {"findhome", kVerbPut},       {"openshutter", kVerbPut},
    {"park", kVerbPut},           {"setpark", kVerbPut},
    {"shutterstatus", kVerbGet},  {"slaved", kVerbGet | kVerbPut},
    {"slewing", kVerbGet},        {"slewtoaltitude", kVerbPut},
    {"slewtoazimuth", kVerbPut},  {"synctoazimuth", kVerbPut},
};

const std::unordered_map<std::string, unsigned> kSwitchMethods = {
    {"canasync", kVerbGet},
    {"cancelasync", kVerbGet | kVerbPut},
    {"canwrite", kVerbGet},
    {"getswitch", kVerbGet},
    {"getswitchdescription", kVerbGet},
    {"getswitchname", kVerbGet},
    {"getswitchvalue", kVerbGet},
    {"maxswitch", kVerbGet},
    {"maxswitchvalue", kVerbGet},
    {"minswitchvalue", kVerbGet},
    {"setasync", kVerbPut},
    {"setasyncvalue", kVerbPut},
    {"setswitch", kVerbPut},
    {"setswitchname", kVerbPut},
    {"setswitchvalue", kVerbPut},
    {"statechangecomplete", kVerbGet},
    {"switchstep", kVerbGet},
};

const std::unordered_map<std::string, unsigned> kCoverCalibratorMethods = {
    {"brightness", kVerbGet},    {"calibratorchanging", kVerbGet}, {"calibratoroff", kVerbPut},
    {"calibratoron", kVerbPut},  {"calibratorstate", kVerbGet},    {"closecover", kVerbPut},
    {"covermoving", kVerbGet},   {"coverstate", kVerbGet},         {"haltcover", kVerbPut},
    {"maxbrightness", kVerbGet}, {"opencover", kVerbPut},
};

const std::unordered_map<std::string, unsigned> kObservingConditionsMethods = {
    {"averageperiod", kVerbGet | kVerbPut},
    {"cloudcover", kVerbGet},
    {"dewpoint", kVerbGet},
    {"humidity", kVerbGet},
    {"pressure", kVerbGet},
    {"rainrate", kVerbGet},
    {"refresh", kVerbPut},
    {"sensordescription", kVerbGet},
    {"skybrightness", kVerbGet},
    {"skyquality", kVerbGet},
    {"skytemperature", kVerbGet},
    {"starfwhm", kVerbGet},
    {"temperature", kVerbGet},
    {"timesincelastupdate", kVerbGet},
    {"winddirection", kVerbGet},
    {"windgust", kVerbGet},
    {"windspeed", kVerbGet},
};

const std::unordered_map<std::string, unsigned> kSafetyMonitorMethods = {
    {"issafe", kVerbGet},
};

bool is_known_device_type_name(const std::string& type_name) {
    static const std::unordered_set<std::string> kDeviceTypes = {
        "camera", "telescope",       "filterwheel",         "focuser",       "rotator", "dome",
        "switch", "covercalibrator", "observingconditions", "safetymonitor",
    };
    return kDeviceTypes.count(type_name) > 0;
}

unsigned lookup_verbs(const std::unordered_map<std::string, unsigned>& table, const std::string& method_name) {
    auto it = table.find(method_name);
    return it != table.end() ? it->second : 0;
}

// Each device type's table, in DeviceType order.
const std::array<const std::unordered_map<std::string, unsigned>*, 10> kDeviceTypeTables = {
    &kCameraMethods,       &kTelescopeMethods,       &kFilterWheelMethods,
    &kFocuserMethods,      &kRotatorMethods,         &kDomeMethods,
    &kSwitchMethods,       &kCoverCalibratorMethods, &kObservingConditionsMethods,
    &kSafetyMonitorMethods};
static_assert(static_cast<std::size_t>(alpacacore::DeviceType::Camera) == 0 &&
              static_cast<std::size_t>(alpacacore::DeviceType::SafetyMonitor) + 1 == kDeviceTypeTables.size());

// Returns the bitmask (kVerbGet | kVerbPut) of HTTP verbs `method_name`
// accepts for `type`, or 0 if the name is unknown for that device type.
// #574: this used to be is_valid_method(), a bool with no verb information,
// so a known name on the wrong verb (or POST/DELETE) fell through to one of
// the "not yet implemented" fallbacks below instead of being rejected here.
unsigned allowed_verbs(alpacacore::DeviceType type, const std::string& method_name) {
    unsigned common = lookup_verbs(kCommonMethods, method_name);
    if (common != 0) {
        return common;
    }
    return lookup_verbs(*kDeviceTypeTables.at(static_cast<std::size_t>(type)), method_name);
}

const char* http_method_name(alpacahttp::HttpMethod method) {
    switch (method) {
        case alpacahttp::HttpMethod::GET:
            return "GET";
        case alpacahttp::HttpMethod::POST:
            return "POST";
        case alpacahttp::HttpMethod::PUT:
            return "PUT";
        case alpacahttp::HttpMethod::DELETE_:
            return "DELETE";
        default:
            return "UNKNOWN";
    }
}

// Per-client Connected tracking (issue #160): identify the caller by its
// Alpaca ClientID (query param on GET, form/JSON field on PUT), qualified by
// the connection's peer address (issue #163) through
// ClientConnectionLedger::client_key.

// The answer to a Connected=true past kMaxClientsPerDevice or
// kMaxClientsPerAddress. Returned, not
// thrown: a client can cause it, so it logs at DEBUG (ADR 0007 rule 9), where
// a thrown InvalidOperation logs at ERROR.
alpacahttp::Response refuse_full_client_registry(const alpacahttp::DeviceCall& call) {
    const std::string message =
        "Connected refused: " + std::to_string(alpacahttp::ClientConnectionLedger::kMaxClientsPerDevice) +
        " clients, or " + std::to_string(alpacahttp::ClientConnectionLedger::kMaxClientsPerAddress) +
        " from your address, already hold this device; a client that stops polling is dropped after 10 "
        "minutes";
    alpacahttp::util::log_debug(message);
    return call.error(alpacacore::AlpacaError::InvalidOperation, message);
}

// Issue #1764: the web UI marks its own device requests (the Celestron
// calibration action) with this header, so they never refresh a client's
// registration and the Devices dot shows only real client activity. Kept in
// step with WEB_UI_CLIENT_HEADER in web/format.js (tests/web/field_use.test.js).
constexpr const char* kWebUiClientHeader = "X-AlpacaBridge-Client";
constexpr const char* kWebUiClientValue = "web-ui";

nlohmann::json make_log_level_payload() {
    nlohmann::json payload;
    payload["Level"] = log_level_to_string(alpacacore::logging::get_log_level());
    payload["SupportedLevels"] = {"TRACE", "DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"};
    return payload;
}

}  // namespace

namespace alpacahttp {

namespace {

// Alpaca defines ClientID as a uint32. Anything else counts as absent (issue
// #1738): the key is stored verbatim, so an arbitrary string would let one
// client hold a registry entry of any size for the whole stale window.
bool is_uint32_client_id(std::string_view id) {
    if (id.empty() || id.size() > 10) {
        return false;
    }
    std::uint64_t value = 0;
    for (const char c : id) {
        if (c < '0' || c > '9') {
            return false;
        }
        value = value * 10 + static_cast<std::uint64_t>(c - '0');
    }
    return value <= std::numeric_limits<std::uint32_t>::max();
}

// The result comes in by value and goes back out (#2897): a local returned by
// name would leave its exception cleanup on the closing brace, a line no input
// reaches.
ClientKey client_key_into(ClientKey result, const alpacahttp::Request& request) {
    const auto accept = [&result](std::string id) {
        if (is_uint32_client_id(id)) {
            result.key = std::move(id);
            result.has_client_id = true;
        }
    };
    if (request.method() == alpacahttp::HttpMethod::GET) {
        if (request.has_query_param("ClientID")) {
            accept(request.get_query_param("ClientID"));
        }
    } else if (!request.body().empty()) {
        bool json_has_client_id = false;
        if (auto json_opt = alpacahttp::parse_json(request.body())) {
            if (const auto* val = find_json_value(*json_opt, "ClientID")) {
                if (val->is_string()) {
                    json_has_client_id = true;
                    accept(val->get<std::string>());
                } else if (val->is_number_integer()) {
                    json_has_client_id = true;
                    if (val->is_number_unsigned()) {
                        accept(std::to_string(val->get<std::uint64_t>()));
                    }
                }
            }
        }
        if (!json_has_client_id) {
            if (auto value = get_form_value(request.body(), "ClientID")) {
                accept(*value);
            }
        }
    }
    // Qualify by peer address (issue #163); ClientID-less callers share one
    // anonymous slot per address.
    result.key = alpacahttp::ClientConnectionLedger::client_key(
        request.remote_address(), result.has_client_id ? std::optional<std::string_view>(result.key) : std::nullopt);
    return result;
}

}  // namespace

// Declared in router_helpers.h (open-astro#2771: the telescope routes key MoveAxis leases with it).
ClientKey extract_client_key(const alpacahttp::Request& request) { return client_key_into({}, request); }

// open-astro#765: configuredevice answers 400 for a refusal that starts with this.
constexpr const char* kHardwareConfigRefusal = alpacacore::util::kHardwareConfigRefusal;

namespace {
// Issue #358: a driver that refuses a connect explains why, and the client
// never saw it -- the reason reached the server log and stopped there, so
// every "why won't it connect" question started with asking the operator for
// the log. AsyncConnectable now keeps the reason; this reads it back for the
// 38 drivers that derive from it, and falls back to the old constant for
// anything that does not, or when the failure produced no text.
//
// The text goes out verbatim. Driver messages are written for logs and can
// name host paths (a serial port, a config field), which is exactly what an
// operator needs to act on and is no more than the same message already
// visible in the log file the web UI serves.
std::string connect_failure_reason(const alpacacore::AlpacaDriver& device) {
    std::string reason = device.get_last_connect_error();
    return reason.empty() ? std::string("Connection failed") : reason;
}

// open-astro#2771: the moveaxislease Action's Parameters. An empty value ("" in a form, "{}" when the request sent
// none, "\"\"" for an empty JSON string) reads the caller's lease and gives std::nullopt; a whole number of
// seconds, bare or as a JSON string (a JSON-body value arrives dump()ed, quotes and all), sets it. Anything else,
// or a number outside 0..30, is InvalidValue, which the caller checks before the connection.
std::optional<int> parse_move_axis_lease(std::string_view text) {
    using Book = alpacacore::util::MoveAxisLeaseBook;
    const auto trim = [](std::string_view value) {
        while (!value.empty() && std::isspace(static_cast<unsigned char>(value.front())) != 0) {
            value.remove_prefix(1);
        }
        while (!value.empty() && std::isspace(static_cast<unsigned char>(value.back())) != 0) {
            value.remove_suffix(1);
        }
        return value;
    };
    std::string_view value = trim(text);
    if (value == "{}") {
        return std::nullopt;
    }
    if (value.size() >= 2 && value.front() == '"' && value.back() == '"') {
        value = trim(value.substr(1, value.size() - 2));
    }
    if (value.empty()) {
        return std::nullopt;
    }
    int seconds = -1;
    const auto [end, error] = std::from_chars(value.data(), value.data() + value.size(), seconds);
    if (error != std::errc() || end != value.data() + value.size() || seconds < 0 || seconds > Book::kMaxLeaseSeconds) {
        throw alpacacore::AlpacaException(
            "moveaxislease takes a whole number of seconds from " + std::to_string(Book::kMinLeaseSeconds) + " to " +
                std::to_string(Book::kMaxLeaseSeconds) + ", 0 to clear the lease, or nothing to read it",
            alpacacore::AlpacaError::InvalidValue);
    }
    return seconds;
}

// open-astro#2856: a Connect to a telescope that reads disconnected or connecting ends every MoveAxis its lease book
// still holds: after a lost link nothing this server started runs on, and a relink stop may go out inside this
// Connect. The 1 s timer does the same on its next tick; this covers a loss and a Connect that both fall between
// two ticks.
void end_move_axis_motion(alpacacore::AlpacaDriver& device) {
    if (auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(&device)) {
        telescope->move_axis_leases().note_motion_ended();
    }
}

// open-astro#2771: a client that leaves a telescope (Connected=false, Disconnect) drops its MoveAxis lease, and the
// last one out (`remaining` 0, the device disconnects) drops every lease and MoveAxis entry. Returns `remaining`.
std::size_t end_move_axis_leases(alpacacore::AlpacaDriver& device, const std::string& client_key,
                                 std::size_t remaining) {
    if (auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(&device)) {
        if (remaining == 0) {
            telescope->move_axis_leases().clear();
        } else {
            telescope->move_axis_leases().set_lease(client_key, 0);
        }
    }
    return remaining;
}

// open-astro#2771: Action("moveaxislease", ...) on a telescope, served here for every telescope driver. The value
// check comes first (InvalidValue while disconnected too), then the connection. The lease belongs to the caller's
// registry key (address + ClientID); the web UI's own requests never hold one, and only a key the Connected
// registry holds sets one, so one host cycling ClientIDs cannot fill the book (#2857). `device` is the telescope's
// key in `ledger`.
std::string move_axis_lease_action(alpacacore::TelescopeDriver& telescope, const Request& request,
                                   std::string_view parameters, ClientConnectionLedger& ledger, const void* device) {
    const std::optional<int> seconds = parse_move_axis_lease(parameters);
    if (telescope.get_connecting() || !telescope.get_connected()) {
        throw alpacacore::AlpacaException("moveaxislease: the telescope is not connected",
                                          alpacacore::AlpacaError::NotConnected);
    }
    const std::string client = extract_client_key(request).key;
    const bool caller_registered = ledger.is_registered(device, client);
    auto& book = telescope.move_axis_leases();
    if (!seconds) {
        return std::to_string(book.lease_seconds(client));
    }
    if (*seconds > 0 && request.get_header(kWebUiClientHeader) == kWebUiClientValue) {
        throw alpacacore::AlpacaException("moveaxislease: the web UI does not hold MoveAxis leases",
                                          alpacacore::AlpacaError::InvalidOperation);
    }
    if (*seconds > 0 && !caller_registered) {
        // Asked before Connected=true: logged at DEBUG, so a host cycling ClientIDs adds no ERROR line (0007 rule 9).
        throw alpacacore::AlpacaException::asked_too_early(
            "moveaxislease: send Connected=true with this ClientID before setting a lease");
    }
    if (!book.set_lease(client, *seconds)) {
        // Full: a client that went stale without a disconnect left its lease here. Drop those. The registry then
        // holds every client left in the book, and the caller, so there is a place.
        static_assert(alpacacore::util::MoveAxisLeaseBook::kMaxLeasedClients >=
                      ClientConnectionLedger::kMaxClientsPerDevice);
        for (const std::string& holder : book.leased_clients()) {
            if (!ledger.is_active(device, holder)) {
                book.set_lease(holder, 0);
            }
        }
        book.set_lease(client, *seconds);
    }
    util::log_info("MoveAxis lease on telescope #" + std::to_string(telescope.get_device_number()) + " for client " +
                   util::escape_for_log(client) +
                   (*seconds > 0 ? ": " + std::to_string(*seconds) + " s" : std::string(": cleared")));
    return std::to_string(*seconds);
}

}  // namespace

// open-astro#1660: SlewToCoordinates and SlewToTarget are served by starting
// the async slew and waiting here, so a driver that cannot slew is refused
// before anything is parsed or written.
void require_can_slew(const alpacacore::TelescopeDriver& telescope) {
    if (!telescope.get_can_slew()) {
        throw alpacacore::AlpacaException("This mount cannot slew; CanSlew is false",
                                          alpacacore::AlpacaError::MethodNotImplemented);
    }
}

// Waits while Slewing is true, up to limit (Router::sync_slew_wait_limit(),
// 90 s: under the 100 s long-call timeout of ASCOM Alpaca clients, so they
// read this error and not their own timeout). On expiry the slew is NOT
// aborted. A stopping server (open-astro#1705) ends the wait the same way, so
// a stop does not wait out the limit. An exception from get_slewing()
// propagates as is.
void wait_for_slew_end(const alpacacore::TelescopeDriver& telescope, std::chrono::milliseconds limit,
                       const std::atomic<bool>& stopping) {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (telescope.get_slewing()) {
        if (stopping.load(std::memory_order_relaxed)) {
            throw alpacacore::AlpacaException("The server is stopping; the slew continues, poll Slewing for its end",
                                              alpacacore::AlpacaError::DriverException);
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            throw alpacacore::AlpacaException(
                "The slew was still running after " +
                    std::to_string(std::chrono::duration_cast<std::chrono::seconds>(limit).count()) +
                    " s; it continues, poll Slewing for its end",
                alpacacore::AlpacaError::DriverException);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

namespace {

// open-astro#711: libstdc++ std::regex recurses once per repeated character,
// so a long path segment overflowed the worker stack and killed the server.
// route() refuses anything longer before a regex sees it. The longest valid
// path today is under 100 bytes; 2048 stays far below the crash depth.
constexpr std::size_t kMaxRequestPathBytes = 2048;

// open-astro#392: the host part of a Host header or an http.allowed_hosts
// entry: port removed, lowercased, one trailing dot removed. A bracketed IPv6
// literal keeps its brackets. std::nullopt when the value cannot name a host:
// an unbracketed name with two or more colons (a bare IPv6 literal, which a
// browser never sends), an unclosed bracket, or text after the bracket that is
// not a port.
std::optional<std::string> normalize_host(std::string_view value) {
    std::string_view name = value;
    if (!name.empty() && name.front() == '[') {
        const auto close = name.find(']');
        if (close == std::string_view::npos) {
            return std::nullopt;
        }
        const auto rest = name.substr(close + 1);
        if (!rest.empty() && rest.front() != ':') {
            return std::nullopt;
        }
        name = name.substr(0, close + 1);
    } else if (const auto colon = name.find(':'); colon != std::string_view::npos) {
        if (name.find(':', colon + 1) != std::string_view::npos) {
            return std::nullopt;
        }
        name = name.substr(0, colon);
    }
    std::string normalized(name);
    std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (!normalized.empty() && normalized.back() == '.') {
        normalized.pop_back();
    }
    return normalized;
}

// The entries set_allowed_hosts() stores: trimmed, normalized like a Host
// header, empty and unusable ones dropped. The description PUT compares and
// persists this form, so file, memory and the lockout check all see one list.
// `normalized` comes in empty, by value (see escape_yaml_into).
std::vector<std::string> normalize_host_list_into(std::vector<std::string> normalized,
                                                  const std::vector<std::string>& hosts) {
    for (const auto& entry : hosts) {
        const auto first = entry.find_first_not_of(" \t");
        if (first == std::string::npos) {
            continue;
        }
        auto name = normalize_host(std::string_view(entry).substr(first, entry.find_last_not_of(" \t") - first + 1));
        if (name && !name->empty() && *name != ".") {
            normalized.push_back(std::move(*name));
        }
    }
    return normalized;
}

std::vector<std::string> normalize_host_list(const std::vector<std::string>& hosts) {
    return normalize_host_list_into({}, hosts);
}

// open-astro#392: whether a normalized allowed-hosts entry can match a Host
// header: an optional leading '.' and dot-separated labels of [a-z0-9_-]
// (1..63 each, 253 in all), or a bracketed IPv6 literal.
bool valid_host_entry(const std::string& entry) {
    if (entry.size() > 2 && entry.front() == '[' && entry.back() == ']') {
        // inet_pton stops at a NUL, so refuse anything but address characters first.
        const std::string inner = entry.substr(1, entry.size() - 2);
        const bool chars_ok = std::all_of(inner.begin(), inner.end(), [](unsigned char c) {
            return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || c == ':' || c == '.';
        });
        in6_addr addr{};
        return chars_ok && inet_pton(AF_INET6, inner.c_str(), &addr) == 1;
    }
    std::string_view rest = entry;
    if (!rest.empty() && rest.front() == '.') {
        rest.remove_prefix(1);
    }
    if (rest.empty() || rest.size() > 253) {
        return false;
    }
    std::size_t label = 0;
    for (const char c : rest) {
        if (c == '.') {
            if (label == 0) {
                return false;
            }
            label = 0;
            continue;
        }
        const bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-';
        if (!ok || ++label > 63) {
            return false;
        }
    }
    return label != 0;
}

constexpr std::size_t kMaxAllowedHostEntries = 64;

// The description PUT refuses a bad entry instead of dropping it. Fills
// `normalized` and returns "" when the list is acceptable, else the message
// for the first problem. A port suffix must be digits (normalize_host would
// otherwise read "http://x.lan" as the host "http").
std::string allowed_hosts_problem(const std::vector<std::string>& raw, std::vector<std::string>& normalized) {
    if (raw.size() > kMaxAllowedHostEntries) {
        return "AllowedHosts holds more than 64 entries";
    }
    normalized.clear();
    for (const auto& entry : raw) {
        auto name = normalize_host(entry);
        bool ok = name && valid_host_entry(*name);
        if (ok) {
            const auto port_at = entry.find(':', entry.front() == '[' ? entry.find(']') : 0);
            if (port_at != std::string::npos) {
                const auto port = std::string_view(entry).substr(port_at + 1);
                ok = !port.empty() && port.size() <= 5 &&
                     std::all_of(port.begin(), port.end(), [](unsigned char c) { return std::isdigit(c) != 0; });
            }
        }
        if (!ok) {
            std::string shown = entry.substr(0, 80);
            std::replace_if(shown.begin(), shown.end(), [](unsigned char c) { return c < 0x20 || c > 0x7e; }, '?');
            return "AllowedHosts entry '" + shown + "' is not a host name";
        }
        normalized.push_back(std::move(*name));
    }
    return {};
}

// `joined` comes in empty, by value (see escape_yaml_into).
std::string join_host_list_into(std::string joined, const std::vector<std::string>& hosts) {
    for (const auto& host : hosts) {
        if (!joined.empty()) {
            joined += ", ";
        }
        joined += host;
    }
    return joined;
}

std::string join_host_list(const std::vector<std::string>& hosts) { return join_host_list_into({}, hosts); }

// `suffix` starts with a dot; the name must have at least one character
// before it, so ".local" alone is not a .local name.
bool has_label_suffix(std::string_view name, std::string_view suffix) {
    return name.size() > suffix.size() && name.substr(name.size() - suffix.size()) == suffix;
}

// A parser, not a pattern: "1.2.3.4.evil.example" and "0x7f.1" are names.
bool is_ip_literal(const std::string& name) {
    if (name.size() > 2 && name.front() == '[' && name.back() == ']') {
        in6_addr v6{};
        return ::inet_pton(AF_INET6, name.substr(1, name.size() - 2).c_str(), &v6) == 1;
    }
    in_addr v4{};
    return ::inet_pton(AF_INET, name.c_str(), &v4) == 1;
}

// `name` is normalized and non-empty. The reserved suffixes never resolve
// through public DNS (RFC 6761 .localhost, RFC 6762 .local, RFC 8375
// .home.arpa, ICANN 2024 .internal), so a rebinding attacker cannot use them.
bool host_allowed(const std::string& name, const std::vector<std::string>& allowed_hosts,
                  const std::string& machine_hostname) {
    if (is_ip_literal(name) || name == "localhost" || has_label_suffix(name, ".localhost")) {
        return true;
    }
    if (!machine_hostname.empty() && (name == machine_hostname || name == machine_hostname + ".local")) {
        return true;
    }
    for (const std::string_view suffix : {".local", ".home.arpa", ".internal"}) {
        if (has_label_suffix(name, suffix)) {
            return true;
        }
    }
    for (const auto& entry : allowed_hosts) {
        if (entry.front() == '.') {
            if (name == std::string_view(entry).substr(1) || has_label_suffix(name, entry)) {
                return true;
            }
        } else if (name == entry) {
            return true;
        }
    }
    return false;
}

std::string read_machine_hostname() {
    std::array<char, 256> buffer{};
    if (::gethostname(buffer.data(), buffer.size() - 1) != 0) {
        return {};
    }
    return normalize_host(buffer.data()).value_or(std::string());
}

// The ClientTransactionID a 403 echoes, by the rule of the request it refuses (issue #4021): a device request as
// DeviceCall reads it, any other as a management request, where a non-zero query ID wins over the JSON body's.
std::uint32_t refused_client_tx_id(const Request& request) {
    if (request.path().rfind("/api/", 0) == 0) {
        return DeviceCall(request, 0).client_tx_id();
    }
    const ManagementCall call(request, 0, ManagementCall::TransactionIdPrecedence::Query);
    (void)call.json_body();
    return call.client_tx_id();
}

// open-astro#392: DNS rebinding. After a rebind the browser addresses this
// server by the attacker's name, sends it as Host (and as Origin, so the
// Origin==Host guard below passes), and treats the server as same-origin.
bool is_own_dns_name(const Request& request, const std::string& own_name) {
    return !own_name.empty() && normalize_host(request.get_header("Host")) == own_name;
}

// Refuse any Host that is not allowed, for every method and path. A missing or
// empty Host is allowed: HTTP/1.0 clients omit it, a browser never does.
// Logged at DEBUG only: a page under attack repeats the request.
std::optional<Response> reject_disallowed_host(const Request& request, std::uint32_t server_tx_id,
                                               const std::vector<std::string>& allowed_hosts,
                                               const std::string& machine_hostname) {
    const std::string host = request.get_header("Host");
    if (host.empty()) {
        return std::nullopt;
    }
    const auto name = normalize_host(host);
    if (name && !name->empty() && host_allowed(*name, allowed_hosts, machine_hostname)) {
        return std::nullopt;
    }
    // The header is client text: cut it to 255 bytes and replace anything
    // but printable ASCII, so the JSON body always serializes.
    std::string shown = host.substr(0, 255);
    std::replace_if(shown.begin(), shown.end(), [](unsigned char c) { return c < 0x20 || c > 0x7e; }, '?');
    util::log_debug("Refused request for Host '" + shown + "'");
    AlpacaResponse alpaca_response =
        make_error_response(refused_client_tx_id(request), server_tx_id, util::ErrorCode::INVALID_VALUE,
                            "Host '" + shown +
                                "' is not allowed; open the web UI by IP address and add it under Allowed host "
                                "names, or add it to http.allowed_hosts");
    Response resp;
    resp.set_content_type("application/json");
    resp.set_status(403, "Forbidden");
    resp.set_body(alpaca_response);
    return resp;
}

// A Device API request the router cannot interpret: HTTP 400 text/plain (#1476).
void set_bad_request_text(Response& response, const std::string& message);

}  // namespace

Router::Router() : Router(CatalogExtension{}) {}

Router::Router(const CatalogExtension& extend_catalog) : Router(extend_catalog, 0) {}

Router::Router(const CatalogExtension& extend_catalog, std::uint16_t listen_port)
    : Router(extend_catalog, listen_port, ClientClock{}) {}

Router::Router(const CatalogExtension& extend_catalog, std::uint16_t listen_port, ClientClock client_clock)
    : machine_hostname_(read_machine_hostname()),
      client_ledger_(std::make_unique<ClientConnectionLedger>(std::move(client_clock))),
      persisted_store_(std::make_unique<PersistedConfigStore>(std::filesystem::path("config"))),
      secret_store_(std::make_unique<SecretStore>(std::filesystem::path("config"))) {
    listen_port_->store(listen_port, std::memory_order_release);
    learned_sink_->router = this;
    alpacacore::catalog::register_builtin_schemas(catalog_);
    alpacacore::catalog::register_builtin_factories(catalog_);
    if (extend_catalog) {
        extend_catalog(catalog_);
    }
    set_server_info("AlpacaHTTP", "AlpacaHTTP", alpacahttp::kVersion, "", "");
    load_persisted_devices();
}
Router::~Router() {
    cancel_delayed_callback();
    std::lock_guard<std::mutex> lock(learned_sink_->mutex);
    learned_sink_->router = nullptr;
}

namespace {
// Writes what a registration or a connect learned over `config`: a null member removes its key.
void merge_learned(nlohmann::json& config, const nlohmann::json& learned) {
    for (const auto& [field, value] : learned.items()) {
        if (value.is_null()) {
            config.erase(field);
        } else {
            config[field] = value;
        }
    }
}
}  // namespace

void Router::store_learned_config(const std::weak_ptr<const alpacacore::AlpacaDriver>& driver,
                                  const nlohmann::json& entry, const nlohmann::json& learned) {
    const std::string vendor = catalog_json::get_string(entry, "vendor");
    const std::string device_type = catalog_json::get_string(entry, "deviceType");
    const auto view = catalog_.describe({vendor, string_to_device_type(device_type)});
    if (!view) return;
    // The fields that say which unit the driver has: its selectors and what it learned. A catalog field borrows only
    // static storage, so a copy can outlive this call.
    std::vector<alpacacore::catalog::FieldRef> unit;
    for (const auto& field : view->fields) {
        if (field.role == alpacacore::catalog::Role::EnumerationIndex ||
            field.role == alpacacore::catalog::Role::DeviceId || learned.contains(field.key)) {
            unit.push_back(field);
        }
    }
    nlohmann::json now_known = entry;
    merge_learned(now_known, learned);
    const auto merge = [vendor, entry, now_known, learned, unit](nlohmann::json& saved) {
        const auto now = persisted_key(saved);
        if (!now || now->vendor != vendor) return false;
        // Issue #4033: an edit selected another unit while this driver connected.
        for (const auto& field : unit) {
            const nlohmann::json value = catalog_json::value_or_default(saved, field);
            if (value != catalog_json::value_or_default(entry, field) &&
                value != catalog_json::value_or_default(now_known, field)) {
                return false;
            }
        }
        merge_learned(saved, learned);
        return true;
    };
    const auto result = persisted_store_->edit_entry_of(driver, device_type, merge);
    if (result.changed && !result.saved) {
        // The driver keeps the learned identity and retries the write at the next connection.
        throw alpacacore::AlpacaException(persisted_store_->not_saved_text(), alpacacore::AlpacaError::DriverException);
    }
}

void Router::run_motion_watchdogs(std::chrono::steady_clock::time_point now) {
    const auto interval = motion_watchdog_interval();
    // Snapshot as shared_ptr copies: the registry never calls back into the
    // router, and this loop must not hold any registry lock while it does
    // mount I/O (get_slewing()/abort_slew(), up to the transport timeout) --
    // see the header comment's lock-order note.
    auto devices =
        alpacacore::management::DeviceRegistry::instance().get_devices_by_type(alpacacore::DeviceType::Telescope);
    for (const auto& device : devices) {
        auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
        if (telescope == nullptr) {
            continue;
        }
        // open-astro#2771: a MoveAxis lease is the client's own opt-in, so it
        // runs even with the silence watchdog disabled (interval 0). noexcept.
        telescope->stop_expired_move_axis_leases(now);
        if (interval <= std::chrono::milliseconds::zero()) {
            continue;
        }
        try {
            telescope->stop_motion_if_client_silent(now, interval);
        } catch (const std::exception& ex) {
            // stop_motion_if_client_silent() is declared noexcept, so an
            // exception escaping it calls std::terminate() before this
            // handler runs: this catch cannot fire today. It is kept only so
            // the loop stays safe if that function ever loses noexcept; the
            // real guard is the try/catch inside the function itself.
            util::log_error("Motion watchdog check failed for telescope #" +
                            std::to_string(telescope->get_device_number()) + ": " + log_what(ex));
        }
    }
}

void Router::check_host_clock(std::chrono::system_clock::time_point sys, std::chrono::steady_clock::time_point mono) {
    using alpacacore::util::HostClockEvent;
    using alpacacore::util::HostClockTrust;
    std::optional<HostClockEvent> event;
    if (const auto step = host_clock_step_detector_.observe(sys, mono)) {
        const auto t = std::chrono::system_clock::to_time_t(sys);
        std::tm tm{};
        char text[32] = "unknown";
        if (gmtime_r(&t, &tm) != nullptr) {
            std::strftime(text, sizeof text, "%Y-%m-%dT%H:%M:%SZ", &tm);
        }
        util::log_info("Host clock stepped by " + std::to_string(step->count()) + " ms (now " + text + ")");
        // Something set the clock (an outside clock_settime, NTP's first step).
        // Marked here, not in HostClock: HostClock only marks a set it made,
        // and an observed step must never reach its RTC write, which would
        // store a time nothing has verified.
        HostClockTrust::mark_set("host clock step");
        event = HostClockEvent{HostClockEvent::Kind::Stepped, *step};
    }
    // Read after the latch above, so a step is one Stepped event and never
    // also a BecameTrusted one. Starts false, so a host that is trusted at the
    // first tick re-checks a mount that connected before it.
    const bool trusted = HostClockTrust::trusted();
    if (!event && trusted && !host_clock_was_trusted_) {
        event = HostClockEvent{HostClockEvent::Kind::BecameTrusted, std::chrono::milliseconds(0)};
    }
    host_clock_was_trusted_ = trusted;
    if (!event) {
        return;
    }
    // Snapshot as shared_ptr copies, as run_motion_watchdogs() does: no
    // registry lock is held while the drivers run.
    auto devices =
        alpacacore::management::DeviceRegistry::instance().get_devices_by_type(alpacacore::DeviceType::Telescope);
    for (const auto& device : devices) {
        if (auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get())) {
            // noexcept: a driver must catch its own failures (TelescopeDriver's contract).
            telescope->on_host_clock_changed(*event);
        }
    }
}

void Router::set_server_info(std::string server_name, std::string manufacturer, std::string manufacturer_version,
                             std::string location, std::string profile_name) {
    std::lock_guard<std::mutex> lock(server_info_mutex_);
    server_name_ = std::move(server_name);
    manufacturer_ = std::move(manufacturer);
    manufacturer_version_ = std::move(manufacturer_version);
    location_ = std::move(location);
    profile_name_ = std::move(profile_name);
}

void Router::set_allowed_hosts(const std::vector<std::string>& hosts) {
    auto normalized = std::make_shared<std::vector<std::string>>(normalize_host_list(hosts));
    std::lock_guard<std::mutex> lock(allowed_hosts_mutex_);
    allowed_hosts_ = std::move(normalized);
}

void Router::set_config_path(std::string config_path) {
    std::lock_guard<std::mutex> lock(server_info_mutex_);
    config_path_ = std::move(config_path);
}

// open-astro#302: test-only seam, see router.h.
//
// open-astro#399: this used to replace the whole HostClock. Every
// host_clock_ dereference in route() runs on a request thread, and since #314
// the server's RTC probe thread is a second reader that is not a request
// path, so destroying the object left another thread holding a freed one --
// a use-after-free, not a stale read, prevented only by a comment. It now
// replaces the clock's hooks in place: the object outlives every reader and
// the enabled flag and step latches carry over on their own, so this no
// longer has to save and restore them.
void Router::set_host_clock_hooks(alpacacore::util::HostClock::IsSynchronizedFn is_synchronized,
                                  alpacacore::util::HostClock::SetTimeFn set_time,
                                  alpacacore::util::HostClock::HasRtcFn has_rtc,
                                  alpacacore::util::HostClock::WriteRtcFn write_rtc) {
    host_clock_.set_hooks(std::move(is_synchronized), std::move(set_time), std::move(has_rtc), std::move(write_rtc));
}

// open-astro#675: the HostClock::set_hooks() shape (#399). A plain
// assignment destroyed the callable a request thread could be inside; the
// snapshot a reader copied stays alive until its call returns.
void Router::set_now_fn(NowFn now_fn) {
    auto next = std::make_shared<const NowFn>(std::move(now_fn));
    std::lock_guard<std::mutex> lock(now_fn_mutex_);
    now_fn_ = std::move(next);
}

std::shared_ptr<const Router::NowFn> Router::current_now_fn() const {
    std::lock_guard<std::mutex> lock(now_fn_mutex_);
    return now_fn_;
}

void Router::set_shutdown_callback(std::function<void()> callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    shutdown_callback_ = std::move(callback);
}

void Router::set_restart_callback(std::function<void()> callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    restart_callback_ = std::move(callback);
}

void Router::start_delayed_callback(std::function<void()> callback) {
    std::lock_guard<std::mutex> lock(delayed_mutex_);
    if (delayed_pending_ || delayed_cancelled_) {
        return;
    }
    // A finished thread is past its callback, so joining it cannot deadlock.
    for (auto it = delayed_threads_.begin(); it != delayed_threads_.end();) {
        if (it->finished->load()) {
            it->thread.join();
            it = delayed_threads_.erase(it);
        } else {
            ++it;
        }
    }
    delayed_pending_ = true;
    auto finished = std::make_shared<std::atomic<bool>>(false);
    auto body = [this, finished, cb = std::move(callback)]() {
        {
            std::unique_lock<std::mutex> wait_lock(delayed_mutex_);
            if (delayed_cv_.wait_for(wait_lock, std::chrono::milliseconds(100),
                                     [this] { return delayed_cancelled_; })) {
                return;
            }
            delayed_pending_ = false;
        }
        // Touches no Router member after the delay: the callback may destroy the Router.
        cb();
        finished->store(true);
    };
    delayed_threads_.push_back({std::thread(std::move(body)), finished});
}

void Router::cancel_delayed_callback() {
    std::vector<DelayedThread> threads;
    {
        std::lock_guard<std::mutex> lock(delayed_mutex_);
        delayed_cancelled_ = true;
        threads.swap(delayed_threads_);
    }
    delayed_cv_.notify_all();
    for (auto& entry : threads) {
        // A callback that destroys the Server joins itself: join_or_abandon detaches then (ADR 0002).
        detail::join_or_abandon(entry.thread, "cancel_delayed_callback");
    }
}

Response Router::route(const Request& request, std::uint32_t server_transaction_id) {
    Response response;
    response.set_content_type("application/json");

    // Log incoming requests for debugging
    std::string method_str = (request.method() == HttpMethod::GET) ? "GET" : 
                           (request.method() == HttpMethod::POST) ? "POST" : 
                           (request.method() == HttpMethod::PUT) ? "PUT" : "UNKNOWN";
    util::log_debug("HTTP " + method_str + " " + util::escape_for_log(request.path()));

    try {
        // open-astro#711: before any regex, static file or setup handler. The
        // message gives the lengths, never the path itself.
        if (request.path().size() > kMaxRequestPathBytes) {
            set_bad_request_text(response, "Request path is " + std::to_string(request.path().size()) +
                                               " bytes; the limit is " + std::to_string(kMaxRequestPathBytes) +
                                               " bytes");
            return response;
        }

        // open-astro#392: before static files, setup pages and routing. Only
        // when http.host_check_enabled is on.
        if (host_check_enabled_.load(std::memory_order_acquire)) {
            std::shared_ptr<const std::vector<std::string>> allowed_hosts;
            {
                std::lock_guard<std::mutex> lock(allowed_hosts_mutex_);
                allowed_hosts = allowed_hosts_;
            }
            auto refused = reject_disallowed_host(request, server_transaction_id, *allowed_hosts, machine_hostname_);
            // The board's own name in Tailscale: nobody else can make that name point elsewhere. Asked for last,
            // because Tailscale has to answer it.
            if (refused && !(tailscale_ && is_own_dns_name(request, tailscale_->own_dns_name()))) {
                return *refused;
            }
        }

        // Handle static file requests (web UI)
        if (request.path().find("/web/") == 0) {
            return handle_static_file(request);
        }

        // Handle root path - serve web UI
        if (request.path() == "/" || request.path() == "") {
            if (request.method() == HttpMethod::GET) {
                return handle_static_file(request);
            }
        }

        // Handle driver setup pages: /setup/v1/{devicetype}/{devicenumber}/setup
        if (request.path().find("/setup/v1/") == 0) {
            return handle_setup(request, server_transaction_id);
        }

        RouteMatch match = parse_route(request.path());

        // Check if route is valid
        if (match.management == nullptr && match.device_type.empty()) {
            // No valid route matched - return 404
            response.set_status(404, "Not Found");
            std::uint32_t client_tx_id = 0;
            if (request.has_query_param("ClientTransactionID")) {
                client_tx_id = parse_client_transaction_id(request.get_query_param("ClientTransactionID"));
            }
            AlpacaResponse alpaca_response = make_error_response(
                client_tx_id, server_transaction_id,
                util::ErrorCode::INVALID_VALUE,
                "Endpoint not found: " + request.path()
            );
            response.set_body(alpaca_response);
            return response;
        }

        if (match.management != nullptr) {
            return handle_management(request, match, server_transaction_id);
        } else {
            return handle_device(request, match, server_transaction_id);
        }
    } catch (const std::exception& e) {
        util::log_error("Router error: " + log_what(e));
        AlpacaResponse alpaca_response = make_error_response(
            0, server_transaction_id,
            util::ErrorCode::DRIVER_ERROR,
            "Internal server error: " + std::string(e.what())
        );
        response.set_body(alpaca_response);
        return response;
    }
}

RouteMatch Router::parse_route(const std::string& path) {
    RouteMatch match;

    // open-astro#2485: the management paths, from the one route table.
    for (const ManagementRoute& route : management_routes()) {
        if (route.tail != nullptr ? route.tail(path, match.method_name) : path == route.path || path == route.alias) {
            match.management = &route;
            return match;
        }
    }

    // Device API: /api/v1/{devicetype}/{devicenumber}/{method}
    // Static: compiling a std::regex costs far more than matching it, and this
    // runs on every device request (#646).
    static const std::regex device_regex(R"(/api/v1/([^/]+)/([^/]+)/([^/?]+))");
    std::smatch matches;
    if (std::regex_match(path, matches, device_regex)) {
        match.device_type = matches[1].str();
        // #574: the yaml defines device_number as uint32 (0..4294967295).
        // std::stoul is a 64-bit parse on LP64 (arm64 Linux, this build), so
        // a digit string like "4294967296" (2^32) used to parse cleanly and
        // then wrap to 0 on the cast below, silently addressing device 0
        // instead of being rejected. Parse into an unsigned long long,
        // require the whole string to be digits, and range-check
        // against uint32_t's max before narrowing. A digit string that
        // overflows even a 64-bit parse (stoull throws out_of_range) is
        // caught the same way as the range-check failure, and so is anything
        // but digits: stoull alone takes a sign ("-1" wraps).
        const std::string number = matches[2].str();
        try {
            const unsigned long long device_number = std::stoull(number);
            if (!std::all_of(number.begin(), number.end(), [](char c) { return c >= '0' && c <= '9'; }) ||
                device_number > std::numeric_limits<std::uint32_t>::max()) {
                match.device_number_invalid = true;
            } else {
                match.device_number = static_cast<std::uint32_t>(device_number);
            }
        } catch (const std::exception&) {
            match.device_number_invalid = true;
        }
        match.method_name = matches[3].str();
        return match;
    }

    // Not found
    return match;
}

namespace {
// The three management paths with a tail; the tail travels in RouteMatch::method_name.
bool match_tail(const std::string& path, const std::regex& pattern, std::string& tail) {
    std::smatch found;
    if (!std::regex_match(path, found, pattern)) {
        return false;
    }
    tail = found[1].str();
    return true;
}

bool match_log_file_tail(const std::string& path, std::string& tail) {
    static const std::regex kLogfileItemRegex(R"(^/management/(?:v1/)?logfiles/([^/?]+)/?$)");
    return match_tail(path, kLogfileItemRegex, tail);
}

// WiFi manager: /management/v1/wifi/<sub>[/<arg>]; the tail is "status", "profiles", "profiles/<uuid>", ...
bool match_wifi_tail(const std::string& path, std::string& tail) {
    static const std::regex kWifiRegex(R"(^/management/(?:v1/)?wifi/([a-z]+(?:/[^/?]+)?)/?$)");
    return match_tail(path, kWifiRegex, tail);
}

// Software update: /management/v1/update/<status|check|install|channel>.
bool match_update_tail(const std::string& path, std::string& tail) {
    static const std::regex kUpdateRegex(R"(^/management/(?:v1/)?update/([a-z]+)/?$)");
    return match_tail(path, kUpdateRegex, tail);
}

// Suite install: /management/v1/suite/<status|check|install>.
bool match_suite_tail(const std::string& path, std::string& tail) {
    static const std::regex kSuiteRegex(R"(^/management/(?:v1/)?suite/([a-z]+)/?$)");
    return match_tail(path, kSuiteRegex, tail);
}

// Remote access: /management/v1/tailscale/<status|on|off|unlink>.
bool match_tailscale_tail(const std::string& path, std::string& tail) {
    static const std::regex kTailscaleRegex(R"(^/management/(?:v1/)?tailscale/([a-z]+)/?$)");
    return match_tail(path, kTailscaleRegex, tail);
}

// A table handler is one signature; these adapt the handlers that take less.
template <Response (Router::*Handle)(const Request&, std::uint32_t)>
Response call(Router& router, const Request& request, const RouteMatch& /*match*/, std::uint32_t server_tx_id) {
    return (router.*Handle)(request, server_tx_id);
}

template <Response (Router::*Handle)(const Request&, const RouteMatch&, std::uint32_t)>
Response call_with_match(Router& router, const Request& request, const RouteMatch& match, std::uint32_t server_tx_id) {
    return (router.*Handle)(request, match, server_tx_id);
}

template <Response (Router::*Handle)(const Request&, const std::string&, std::uint32_t)>
Response call_with_tail(Router& router, const Request& request, const RouteMatch& match, std::uint32_t server_tx_id) {
    return (router.*Handle)(request, match.method_name, server_tx_id);
}

unsigned verb_bit(HttpMethod method) {
    switch (method) {
        case HttpMethod::GET:
            return ManagementRoute::kVerbGet;
        case HttpMethod::POST:
            return ManagementRoute::kVerbPost;
        case HttpMethod::PUT:
            return ManagementRoute::kVerbPut;
        case HttpMethod::DELETE_:
            return ManagementRoute::kVerbDelete;
        case HttpMethod::UNKNOWN:
            break;
    }
    return ManagementRoute::kVerbOther;
}

// The known sub-path `tail` of a sub-routed row, null when it lists none or does not list the tail.
const ManagementSubRoute* find_sub_route(const ManagementRoute& route, const std::string& tail) {
    for (const ManagementSubRoute& sub : route.subs) {
        const std::string_view key = sub.sub;
        const auto brace = key.find('{');
        if (brace == std::string_view::npos ? tail == key : tail.rfind(key.substr(0, brace), 0) == 0) {
            return &sub;
        }
    }
    return nullptr;
}

// The Allow header of a 405: the accepted verbs. `allow` comes in empty, by
// value (see escape_yaml_into).
std::string allow_header_into(std::string allow, unsigned verbs) {
    for (const auto& [bit, name] : {std::pair<unsigned, const char*>{ManagementRoute::kVerbGet, "GET"},
                                    {ManagementRoute::kVerbPost, "POST"},
                                    {ManagementRoute::kVerbPut, "PUT"},
                                    {ManagementRoute::kVerbDelete, "DELETE"}}) {
        if ((verbs & bit) != 0) {
            allow += allow.empty() ? std::string(name) : std::string(", ") + name;
        }
    }
    return allow;
}

std::string allow_header(unsigned verbs) { return allow_header_into({}, verbs); }
}  // namespace

const std::vector<ManagementRoute>& Router::management_routes() {
    using G = ManagementRoute::Guard;
    using W = ManagementRoute::WrongVerb;
    constexpr unsigned kGet = ManagementRoute::kVerbGet;
    constexpr unsigned kWrite = ManagementRoute::kVerbPost | ManagementRoute::kVerbPut;
    constexpr unsigned kDelete = ManagementRoute::kVerbDelete;
    constexpr const char* kPostPut = "Method not allowed. Use POST or PUT.";
    // Decision 0007 surface 2: a route that accepts a verb other than GET changes state and is guarded.
    // Issue #348: a POST with Content-Type text/plain is not preflighted, so nothing on the browser side
    // stops a drive-by page from reaching these; the guard does. test_route_table section G walks this table.
    // open-astro#2648: the verbs of each known wifi and update sub-path. The row's `verbs` is their union.
    static const ManagementSubRoute kWifiSubs[] = {
        {"status", kGet},
        {"radio", kWrite},
        {"scan", kGet},
        {"profiles", kGet | kWrite},
        {"profiles/{arg}", kDelete},
        {"connect", kWrite},
        {"ap", kGet | kWrite},
        {"adapter", kWrite},
        {"country", kGet | kWrite},
    };
    static const ManagementSubRoute kUpdateSubs[] = {
        {"status", kGet},
        {"check", kWrite},
        {"install", kWrite},
        {"channel", kWrite},
    };
    static const ManagementSubRoute kSuiteSubs[] = {
        {"status", kGet},
        {"check", kWrite},
        {"install", kWrite},
    };
    static const ManagementSubRoute kTailscaleSubs[] = {
        {"status", kGet},
        {"on", kWrite},
        {"off", kWrite},
        {"unlink", kWrite},
    };
    // clang-format off
    static const std::vector<ManagementRoute> kRoutes = {
        // Root endpoint: server information (JSON API). Reads only.
        {"/api", "/api/", nullptr, kGet, G::None, "", W::MethodNotAllowed, "Unsupported HTTP method for api endpoint",
         false, &call<&Router::handle_root>},
        // PUT/POST rewrite the server description and the SyncSystemClockFromClients opt-out, which keeps a
        // cross-origin clock step from being accepted at all.
        {"/management/v1/description", "/management/description", nullptr, kGet | kWrite, G::BeforeVerbCheck,
         "server description", W::AlpacaText, "Unsupported HTTP method for description endpoint", false,
         &call<&Router::handle_description>},
        {"/management/v1/apiversions", "/management/apiversions", nullptr, kGet, G::None, "", W::AlpacaText,
         "Unsupported HTTP method for apiversions endpoint", false, &call<&Router::handle_api_versions>},
        {"/management/v1/buildinfo", "/management/buildinfo", nullptr, kGet, G::None, "", W::MethodNotAllowed,
         "Unsupported HTTP method for buildinfo endpoint", false, &call<&Router::handle_build_info>},
        {"/management/v1/configureddevices", "/management/configureddevices", nullptr, kGet, G::None, "",
         W::AlpacaText, "Unsupported HTTP method for configureddevices endpoint", false,
         &call<&Router::handle_configured_devices>},
        {"/management/v1/faileddevices", "/management/faileddevices", nullptr, kGet, G::None, "",
         W::MethodNotAllowed, "Unsupported HTTP method for faileddevices endpoint", false,
         &call<&Router::handle_failed_devices>},
        {"/management/v1/devicecatalog", "/management/devicecatalog", nullptr, kGet, G::None, "",
         W::MethodNotAllowed, "Unsupported HTTP method for devicecatalog endpoint", false,
         &call<&Router::handle_device_catalog>},
        {"/management/v1/thermalcameras", "/management/thermalcameras", nullptr, kGet, G::None, "",
         W::MethodNotAllowed, "Unsupported HTTP method for thermalcameras endpoint", false,
         &call<&Router::handle_thermal_cameras>},
        {"/management/v1/attachedcameras", "/management/attachedcameras", nullptr, kGet, G::None, "",
         W::MethodNotAllowed, "Unsupported HTTP method for attachedcameras endpoint", false,
         &call<&Router::handle_attached_cameras>},
        {"/management/v1/attacheddevices", "/management/attacheddevices", nullptr, kGet, G::None, "",
         W::MethodNotAllowed, "Unsupported HTTP method for attacheddevices endpoint", false,
         &call<&Router::handle_attached_devices>},
        {"/management/v1/networkadapters", "/management/networkadapters", nullptr, kGet, G::None, "",
         W::MethodNotAllowed, "Unsupported HTTP method for networkadapters endpoint", false,
         &call<&Router::handle_network_adapters>},
        // Rewrites persisted device configuration, which survives a restart.
        {"/management/v1/configuredevice", "/management/configuredevice", nullptr, kWrite, G::BeforeVerbCheck,
         "device configuration", W::MethodNotAllowed, kPostPut, false, &call<&Router::handle_configure_device>},
        // Removes a configured device, taking its persisted entry with it.
        {"/management/v1/removedevice", "/management/removedevice", nullptr, kWrite, G::BeforeVerbCheck,
         "device removal", W::MethodNotAllowed, kPostPut, false, &call<&Router::handle_remove_device>},
        // open-astro#2057: rewrites persisted device config, like configuredevice.
        {"/management/v1/updatedevice", "/management/updatedevice", nullptr, kWrite, G::BeforeVerbCheck,
         "device update", W::MethodNotAllowed, kPostPut, false, &call<&Router::handle_update_device>},
        // Turning the log level down is how evidence of the others gets hidden after the fact.
        {"/management/v1/loglevel", "/management/loglevel", nullptr, kGet | kWrite, G::BeforeVerbCheck, "log level",
         W::MethodNotAllowed, "Unsupported HTTP method for log level endpoint", false,
         &call<&Router::handle_log_level>},
        {"/management/v1/logs", "/management/logs", nullptr, kGet, G::None, "", W::MethodNotAllowed,
         "Unsupported HTTP method for logs endpoint", false, &call<&Router::handle_logs>},
        // The DELETE removes every log file. The guard follows the verb check, so a cross-origin wrong verb is
        // answered 405 (docs/wifi-api.md).
        {"/management/v1/logfiles", "/management/logfiles", nullptr, kGet | kDelete, G::AfterVerbCheck, "log files",
         W::MethodNotAllowed, "Unsupported HTTP method for log files endpoint", false,
         &call<&Router::handle_log_files_list>},
        // The DELETE destroys a log file. The guard comes before the name check, so a cross-origin caller learns
        // nothing about which names exist.
        {"/management/v1/logfiles/{name}", "/management/logfiles/{name}", &match_log_file_tail, kGet | kDelete,
         G::BeforeVerbCheck, "log file", W::MethodNotAllowed, "Unsupported HTTP method for log file endpoint", false,
         &call_with_tail<&Router::handle_log_file_item>},
        // Stops the daemon. On a remote rig undoing this needs physical access.
        {"/management/v1/shutdown", "/management/shutdown", nullptr, kWrite, G::BeforeVerbCheck, "shutdown",
         W::MethodNotAllowed, kPostPut, false, &call<&Router::handle_shutdown>},
        // Restarts the daemon, dropping every connected client mid-session.
        {"/management/v1/restart", "/management/restart", nullptr, kWrite, G::BeforeVerbCheck, "restart",
         W::MethodNotAllowed, kPostPut, false, &call<&Router::handle_restart>},
        // Sets the system clock, and marks the host client-stepped (open-astro#291).
        {"/management/v1/synctime", "/management/synctime", nullptr, kGet | kWrite, G::BeforeVerbCheck,
         "time synchronisation", W::MethodNotAllowed,
         "Method not allowed. GET reads the server time; POST or PUT sets it.", true,
         &call<&Router::handle_sync_time>},
        // PR #198: the first guarded routes.
        {"/management/v1/wifi/{sub}", "/management/wifi/{sub}", &match_wifi_tail, kGet | kWrite | kDelete,
         G::BeforeVerbCheck, "WiFi management", W::MethodNotAllowed, "Unsupported HTTP method for wifi endpoint",
         false, &call_with_match<&Router::handle_wifi>, kWifiSubs},
        // check fetches from the network, install starts the helper, channel switches the apt source.
        {"/management/v1/update/{sub}", "/management/update/{sub}", &match_update_tail, kGet | kWrite,
         G::BeforeVerbCheck, "software update", W::MethodNotAllowed, "Unsupported HTTP method for update endpoint",
         false, &call_with_match<&Router::handle_software_update>, kUpdateSubs},
        // check fetches from the network, install starts the helper.
        {"/management/v1/suite/{sub}", "/management/suite/{sub}", &match_suite_tail, kGet | kWrite,
         G::BeforeVerbCheck, "suite install", W::MethodNotAllowed, "Unsupported HTTP method for suite endpoint",
         false, &call_with_match<&Router::handle_suite_install>, kSuiteSubs},
        // Links the board to a Tailscale account, or cuts it off: who reaches this server changes.
        {"/management/v1/tailscale/{sub}", "/management/tailscale/{sub}", &match_tailscale_tail, kGet | kWrite,
         G::BeforeVerbCheck, "remote access", W::MethodNotAllowed, "Unsupported HTTP method for tailscale endpoint",
         false, &call_with_match<&Router::handle_tailscale>, kTailscaleSubs},
    };
    // clang-format on
    return kRoutes;
}

Response Router::handle_management(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id) {
    const ManagementRoute& route = *match.management;
    const ManagementCall call(request, server_tx_id, ManagementCall::TransactionIdPrecedence::Query);

    // A known sub-path of a sub-routed row answers for its own verbs; an unknown one reaches the handler, which
    // answers the unknown path whatever the verb (open-astro#2648).
    unsigned verbs = route.verbs;
    bool accepted = (verbs & verb_bit(request.method())) != 0;
    if (!route.subs.empty()) {
        const ManagementSubRoute* sub = find_sub_route(route, match.method_name);
        verbs = sub != nullptr ? sub->verbs : verbs;
        accepted = sub == nullptr || (verbs & verb_bit(request.method())) != 0;
    }
    if (route.guard == ManagementRoute::Guard::BeforeVerbCheck ||
        (route.guard == ManagementRoute::Guard::AfterVerbCheck && accepted)) {
        if (auto rejected = reject_cross_origin_request(request, server_tx_id, route.guard_what)) {
            return *rejected;
        }
    }
    if (accepted) {
        return route.handler(*this, request, match, server_tx_id);
    }

    if (route.wrong_verb == ManagementRoute::WrongVerb::AlpacaText) {
        // Alpaca API Reference s2.5: a method the path does not define is a text message with HTTP 400 (#1508).
        Response response;
        set_bad_request_text(response, route.wrong_verb_message);
        return response;
    }
    // open-astro#674: a non-zero query-string ID wins over one in the body.
    if (route.body_transaction_id && call.client_tx_id() == 0) {
        (void)call.json_body();
    }
    auto response = call.error(util::ErrorCode::INVALID_OPERATION, route.wrong_verb_message);
    response.set_status(405, "Method Not Allowed");
    response.set_header("Allow", allow_header(verbs));
    return response;
}

nlohmann::json Router::build_description_payload() const {
    nlohmann::json desc;

    // open-astro#392: the Host check settings the web UI edits.
    auto add_host_check_fields = [this](nlohmann::json& target) {
        std::shared_ptr<const std::vector<std::string>> hosts;
        {
            std::lock_guard<std::mutex> lock(allowed_hosts_mutex_);
            hosts = allowed_hosts_;
        }
        target["HostCheckEnabled"] = host_check_enabled_.load(std::memory_order_acquire);
        target["AllowedHosts"] = join_host_list(*hosts);
        // #1509: additive; every key the spec requires stays.
        target["DiscoveryPort"] = discovery_port_.load(std::memory_order_acquire);
    };

    std::string server_name;
    std::string manufacturer;
    std::string manufacturer_version;
    std::string location;
    std::string profile_name;
    {
        std::lock_guard<std::mutex> lock(server_info_mutex_);
        server_name = server_name_;
        manufacturer = manufacturer_;
        manufacturer_version = manufacturer_version_;
        location = location_;
        profile_name = profile_name_;
    }

    desc["ServerName"] = server_name;
    desc["Manufacturer"] = manufacturer;
    desc["ManufacturerVersion"] = manufacturer_version;
    desc["Location"] = location;
    desc["ProfileName"] = profile_name;
    add_clock_fields(desc);
    add_host_check_fields(desc);
    return desc;
}

// open-astro#289/#292: a telescope driver about to compute LST from a clock
// nothing has disciplined. Says which of the three states it is in and what
// will, or will not, correct it: a client UTCDate write is still to come, or
// setting the clock has been refused, or clients are not allowed to. Called
// from both connect paths (legacy PUT connected and the ITelescopeV4 PUT
// connect initiator).
void Router::warn_if_clock_undisciplined(alpacacore::AlpacaDriver& device) const {
    if (device.get_device_type() != alpacacore::DeviceType::Telescope || host_clock_.synchronized() ||
        host_clock_.stepped_by_client()) {
        return;
    }
    // open-astro#292: a clock the kernel loaded from a hardware RTC at boot is
    // usually right to seconds, so it is INFO -- but still a WARN when nothing
    // is allowed to correct it.
    // has_rtc() is a memory read: the probe behind it runs at startup and on
    // the server's RTC probe thread, never here (open-astro#314). It used to read
    // sysfs inline, which on a bus-attached RTC is an I2C transaction that can
    // block for the adapter timeout, on the connect initiator ascom-contract.instructions.md times
    // against the 1 s STANDARD target and with the connection op mutex held.
    const bool rtc = host_clock_.has_rtc();
    // enabled() alone does not mean "a client will correct it": without
    // CAP_SYS_TIME every step is refused and the clock is never corrected at
    // all, which is the one state that must not be quiet at connect.
    // A refused step is checked before the opt-out: Sync Time is the same
    // clock_settime in this process, so once the kernel has refused one, that
    // button is dead too and must not be recommended by either branch.
    const bool refused = host_clock_.step_ever_failed();
    const bool correctable = host_clock_.enabled() && !refused;
    const std::string msg =
        "Telescope " + std::to_string(device.get_device_number()) +
        (rtc ? " connecting on the hardware RTC's time (no NTP; the RTC's accuracy is unverified, nothing has "
               "checked it since it was last set)"
             : " connecting with an undisciplined host clock (no NTP, not yet set by a client)") +
        (correctable ? "; goto/LST math runs on it until a client writes UTCDate"
         : refused   ? "; goto/LST math runs on it and nothing in this process can correct it (setting the clock was "
                       "refused: no CAP_SYS_TIME, which the packaged systemd unit grants). Set the clock outside the "
                       "service, e.g. scripts/sync-clock.sh over SSH"
                   : "; goto/LST math runs on it, and syncSystemClockFromClients is off so no client will correct it. "
                     "Use the web UI's Sync Time");
    if (rtc && correctable) {
        util::log_info(msg);
    } else {
        util::log_warning(msg);
    }
}

// open-astro#289: clock state next to the server identity so the web UI and
// clients can see whether pointing math is running on a trusted clock.
void Router::add_clock_fields(nlohmann::json& desc) const {
    desc["ClockSynchronized"] = host_clock_.synchronized();
    desc["ClockSource"] = host_clock_.source();  // "ntp" | "client" | "rtc" | "none"
    desc["SyncSystemClockFromClients"] = host_clock_.enabled();
    // open-astro#354: the host's IANA zone ("" when unknown) so the web UI's
    // clock can render in the same zone as the log lines.
    desc["TimeZone"] = util::host_time_zone();
}

Response Router::handle_description(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    try {
        if (request.method() == HttpMethod::POST || request.method() == HttpMethod::PUT) {
            if (request.body().empty()) {
                auto response = call.error(util::ErrorCode::VALUE_NOT_SET, "Missing request body");
                response.set_status(400, "Bad Request");  // #1476: a write it cannot interpret (ADR 0007)
                return response;
            }

            const auto* json = call.json_body();
            if (json == nullptr) {
                auto response = call.error(util::ErrorCode::INVALID_VALUE, "Invalid JSON payload");
                response.set_status(400, "Bad Request");  // #1476
                return response;
            }

            // The first spelling present wins, including for type errors.
            const auto read_string_field =
                [&call](std::initializer_list<const char*> keys) -> std::optional<std::string> {
                const char* key = nullptr;
                const auto* value = call.json_field(keys, &key);
                if (value == nullptr) return std::nullopt;
                if (!value->is_string()) throw_invalid_value(std::string("Invalid value for ") + key);
                return value->get<std::string>();
            };
            const auto read_bool_field = [&call](std::initializer_list<const char*> keys) -> std::optional<bool> {
                const char* key = nullptr;
                const auto* value = call.json_field(keys, &key);
                if (value == nullptr) return std::nullopt;
                if (value->is_boolean()) return value->get<bool>();
                if (value->is_string()) return parse_bool_value(value->get<std::string>(), key);
                throw_invalid_value(std::string("Invalid value for ") + key);
            };
            const auto new_location = read_string_field({"Location", "location"});
            const auto new_profile_name = read_string_field({"ProfileName", "profileName", "profile_name"});
            if (new_location) refuse_over_long("Location", *new_location, kMaxNameBytes);
            if (new_profile_name) refuse_over_long("ProfileName", *new_profile_name, kMaxNameBytes);

            const auto new_sync_clock = read_bool_field(
                {"SyncSystemClockFromClients", "syncSystemClockFromClients", "sync_system_clock_from_clients"});
            // Validate Host settings before applying any changes.
            const auto new_host_check = read_bool_field({"HostCheckEnabled", "hostCheckEnabled", "host_check_enabled"});
            std::optional<std::vector<std::string>> new_allowed_hosts;
            if (const auto hosts = read_string_field({"AllowedHosts", "allowedHosts", "allowed_hosts"})) {
                std::vector<std::string> normalized_hosts;
                const auto problem = allowed_hosts_problem(split_host_list(*hosts), normalized_hosts);
                if (!problem.empty()) {
                    auto response = call.error(util::ErrorCode::INVALID_VALUE, problem);
                    response.set_status(400, "Bad Request");
                    return response;
                }
                new_allowed_hosts = std::move(normalized_hosts);
            }
            // #1509: discovery.port, a JSON integer or a numeric string, 1-65535.
            std::optional<std::uint16_t> new_discovery_port;
            if (const auto* value = call.json_field({"DiscoveryPort", "discoveryPort", "discovery_port"})) {
                const auto& v = *value;
                long long parsed = 0;
                bool numeric = false;
                if (v.is_number_integer()) {
                    parsed = v.get<long long>();
                    numeric = true;
                } else if (v.is_string()) {
                    const std::string text = v.get<std::string>();
                    if (!text.empty() && text.size() <= 5 &&
                        std::all_of(text.begin(), text.end(), [](unsigned char c) { return std::isdigit(c); })) {
                        parsed = std::stoll(text);
                        numeric = true;
                    }
                }
                if (!numeric || parsed < 1 || parsed > 65535) {
                    auto response =
                        call.error(util::ErrorCode::INVALID_VALUE, "DiscoveryPort must be an integer from 1 to 65535");
                    response.set_status(400, "Bad Request");
                    return response;
                }
                new_discovery_port = static_cast<std::uint16_t>(parsed);
            }
            if (!new_location && !new_profile_name && !new_sync_clock && !new_host_check && !new_allowed_hosts &&
                !new_discovery_port) {
                auto response =
                    call.error(util::ErrorCode::VALUE_NOT_SET,
                               "Request must include a 'Location', 'ProfileName', 'SyncSystemClockFromClients', "
                               "'HostCheckEnabled', 'AllowedHosts' or 'DiscoveryPort' property");
                response.set_status(400, "Bad Request");  // #1476
                return response;
            }

            // open-astro#392: validate, persist and apply as one step.
            std::lock_guard<std::mutex> write_lock(description_write_mutex_);

            const bool host_settings_carried = new_host_check.has_value() || new_allowed_hosts.has_value();
            std::vector<std::string> current_hosts;
            {
                std::lock_guard<std::mutex> lock(allowed_hosts_mutex_);
                current_hosts = *allowed_hosts_;
            }
            const bool current_host_check = host_check_enabled_.load(std::memory_order_acquire);

            // No self-lockout: the request that turns the check on, or edits
            // the list while it is on, must itself pass the new settings.
            // Same predicate as route().
            const bool resulting_host_check = new_host_check.value_or(current_host_check);
            const std::vector<std::string>& resulting_hosts = new_allowed_hosts ? *new_allowed_hosts : current_hosts;
            if (host_settings_carried && resulting_host_check) {
                const std::string host = request.get_header("Host");
                if (!host.empty()) {
                    const auto name = normalize_host(host);
                    const bool stays_in = name && !name->empty() &&
                                          (host_allowed(*name, resulting_hosts, machine_hostname_) ||
                                           (tailscale_ && is_own_dns_name(request, tailscale_->own_dns_name())));
                    if (!stays_in) {
                        std::string shown = host.substr(0, 255);
                        std::replace_if(
                            shown.begin(), shown.end(), [](unsigned char c) { return c < 0x20 || c > 0x7e; }, '?');
                        auto response = call.error(
                            util::ErrorCode::INVALID_VALUE,
                            "Host '" + shown +
                                "' would be refused by these settings; add it to the allowed host names or use the "
                                "IP address");
                        response.set_status(400, "Bad Request");
                        return response;
                    }
                }
            }

            std::string config_path;
            {
                std::lock_guard<std::mutex> lock(server_info_mutex_);
                config_path = config_path_;
            }

            if (!config_path.empty()) {
                std::vector<std::pair<std::string, std::string>> persist_values;
                std::vector<std::pair<std::string, std::string>> persist_http_values;
                if (new_host_check) {
                    persist_http_values.emplace_back("host_check_enabled", *new_host_check ? "true" : "false");
                }
                if (new_allowed_hosts) {
                    persist_http_values.emplace_back("allowed_hosts", join_host_list(*new_allowed_hosts));
                }
                if (new_location) {
                    persist_values.emplace_back("location", *new_location);
                }
                if (new_profile_name) {
                    persist_values.emplace_back("profile_name", *new_profile_name);
                }
                if (new_sync_clock) {
                    persist_values.emplace_back("sync_system_clock_from_clients", *new_sync_clock ? "true" : "false");
                }
                std::vector<std::pair<std::string, std::string>> persist_discovery_values;
                if (new_discovery_port) {
                    persist_discovery_values.emplace_back("port", std::to_string(*new_discovery_port));
                }
                std::string persist_error;
                if (!update_config_values(config_path,
                                          {{"server", persist_values},
                                           {"http", persist_http_values},
                                           {"discovery", persist_discovery_values}},
                                          persist_error)) {
                    return call.error(util::ErrorCode::DRIVER_ERROR,
                                      "Failed to persist server settings: " + persist_error);
                }
            }

            {
                std::lock_guard<std::mutex> lock(server_info_mutex_);
                if (new_location) {
                    location_ = *new_location;
                }
                if (new_profile_name) {
                    profile_name_ = *new_profile_name;
                }
            }
            if (new_sync_clock) {
                host_clock_.set_enabled(*new_sync_clock);
                util::log_info(std::string("syncSystemClockFromClients ") + (*new_sync_clock ? "enabled" : "disabled") +
                               " by " + request.remote_address());
            }
            // Never judge a request by the new flag with the old list: turn
            // the check on after the list, off before it.
            if (new_host_check && !*new_host_check) {
                set_host_check_enabled(false);
            }
            if (new_allowed_hosts) {
                set_allowed_hosts(*new_allowed_hosts);
            }
            if (new_host_check && *new_host_check) {
                set_host_check_enabled(true);
            }
            if (new_discovery_port) {
                set_discovery_port(*new_discovery_port);
                util::log_info("Discovery port set to " + std::to_string(*new_discovery_port) + " by " +
                               request.remote_address() + "; it applies when the service restarts");
            }
            if (new_host_check || new_allowed_hosts) {
                util::log_info("Host check settings changed by " + request.remote_address() +
                               ": enabled=" + (host_check_enabled_.load(std::memory_order_acquire) ? "true" : "false") +
                               ", allowed hosts='" + join_host_list(resulting_hosts) + "'");
            }
        }

        return call.ok(build_description_payload());
    } catch (const std::exception& e) {
        const bool is_write = request.method() == HttpMethod::POST || request.method() == HttpMethod::PUT;
        // A JSON type_error in a write is a field the server cannot interpret,
        // whatever field a later change adds without its own type check.
        const bool type_mismatch = dynamic_cast<const nlohmann::json::type_error*>(&e) != nullptr;
        const auto error_code =
            is_write && type_mismatch ? util::ErrorCode::INVALID_VALUE : util::exception_to_error_code(e);
        auto response = call.error(error_code, e.what());
        // #1476: an invalid field value in a write is a request the server
        // cannot interpret, answered 400 like the AllowedHosts refusal. A valid
        // write that fails (a persist error) stays HTTP 200.
        // A client can trigger the 400, so it logs at DEBUG (ADR 0007 rule 9).
        if (is_write && error_code == util::ErrorCode::INVALID_VALUE) {
            util::log_debug("Refused description write: " + log_what(e));
            response.set_status(400, "Bad Request");
        } else {
            util::log_error(std::string(is_write ? "Error writing description: " : "Error getting description: ") +
                            log_what(e));
        }
        return response;
    }
}

Response Router::handle_configured_devices(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    try {
        // A snapshot, so the iteration below (which calls into the device
        // registry) never races configure/remove handlers.
        const std::vector<nlohmann::json> persisted_snapshot = persisted_store_->snapshot();

        auto find_config = [&persisted_snapshot](const std::string& device_type,
                                                 int device_number) -> const nlohmann::json* {
            for (const auto& entry : persisted_snapshot) {
                if (PersistedConfigStore::matches(entry, device_type, device_number)) {
                    return &entry;
                }
            }
            return nullptr;
        };

        // Get devices from AlpacaCore registry
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto capabilities = registry.get_all_device_capabilities();

        nlohmann::json devices = nlohmann::json::array();
        for (const auto& cap : capabilities) {
            nlohmann::json device;
            device["DeviceName"] = cap.name;
            device["DeviceType"] = alpacacore::device_type_to_string(cap.type);
            device["DeviceNumber"] = cap.device_number;
            device["UniqueID"] = cap.unique_id;

            if (const auto* config = find_config(device["DeviceType"].get<std::string>(), cap.device_number)) {
                device["Vendor"] = config->value("vendor", "");
                device["Config"] = with_masked_passwords(
                    *config);  // a persisted entry: it holds no Secret field (decision 0004 rule 5)
                // Issue #3195: which Secret fields have a stored value, so the web form can say "set"; never a value.
                if (const auto keys = field_keys(*config, alpacacore::catalog::Role::Secret); !keys.empty()) {
                    const nlohmann::json stored =
                        secret_store_->get(stored_unique_id(*config), catalog_json::get_string(*config, "deviceType"),
                                           catalog_json::get_int(*config, "deviceNumber", -1));
                    nlohmann::json set = nlohmann::json::array();
                    for (const auto& key : keys) {
                        if (stored.contains(key)) set.push_back(key);
                    }
                    device["SecretsSet"] = set;
                }
            }

            // Surface the device's hardware firmware and/or vendor SDK version in
            // the web UI only. These are deliberately NOT added to the ASCOM
            // DriverInfo string so NINA and other Alpaca clients keep a clean
            // driver string. Each field is present only when the live driver
            // reports a value (the hooks return std::nullopt when unknown /
            // disconnected). Firmware and SdkVersion are distinct: Firmware is
            // the device's own firmware, SdkVersion is the vendor library version.
            if (auto driver = registry.get_device(cap.type, cap.device_number)) {
                // Issue #1764: client activity for the web UI status dot, read
                // from the router's per-client registry only (no driver call,
                // no hardware). The web UI's own requests never refresh it.
                const auto activity = client_ledger_->activity(driver.get());
                device["ActiveClients"] = activity.active_clients;
                if (activity.last_request_age) {
                    device["LastClientRequestAgeMs"] = activity.last_request_age->count();
                }
                // Connected feeds the web UI status dot (green/yellow). Omitted
                // when the call throws, so the UI shows "unknown" (red).
                // get_connecting() is lock-free; a driver mid-connect can hold its
                // coarse mutex across get_connected() for the whole connect, so
                // report false without asking (as the Connected endpoint does).
                try {
                    device["Connected"] = !driver->get_connecting() && driver->get_connected();
                } catch (const std::exception& e) {
                    util::log_warning("Connected query failed for " + cap.name + ": " + log_what(e));
                }
                // LinkFault: the latched link-health text of a driver that keeps
                // one. Connected stays true while it stands. Only when non-empty.
                try {
                    if (auto link_fault = driver->get_link_fault(); !link_fault.empty()) {
                        device["LinkFault"] = std::move(link_fault);
                    }
                } catch (const std::exception& e) {
                    util::log_warning("LinkFault query failed for " + cap.name + ": " + log_what(e));
                }
                try {
                    if (auto firmware = driver->get_device_firmware(); firmware.has_value()) {
                        device["Firmware"] = *firmware;
                    }
                } catch (const std::exception& e) {
                    util::log_warning("Firmware query failed for " + cap.name + ": " + log_what(e));
                }
                try {
                    if (auto sdk = driver->get_device_sdk_version(); sdk.has_value()) {
                        device["SdkVersion"] = *sdk;
                    }
                } catch (const std::exception& e) {
                    util::log_warning("SDK version query failed for " + cap.name + ": " + log_what(e));
                }
                // Decision 0024: the name is brand + model only, so the connection path and driver state a
                // driver used to append to it (the Sky-Watcher EQMOD eps source) reach the web UI here.
                try {
                    if (auto description = driver->get_description(); !description.empty()) {
                        device["Description"] = std::move(description);
                    }
                } catch (const std::exception& e) {
                    util::log_warning("Description query failed for " + cap.name + ": " + log_what(e));
                }

                // Issue #358, the Platform 7 half. PUT /connect returns success
                // immediately by design and completion is observed through
                // Connecting, so when the task fails there is no response left
                // to carry an error: the client -- NINA 3.x prefers this path
                // -- sees Connecting go false and Connected stay false, with
                // no message anywhere in the protocol. The reason has nowhere
                // to go in ASCOM, so it surfaces here instead, where the web
                // UI can show the operator what the driver actually said.
                // Present only while a failure stands; the next attempt clears
                // it. Like Firmware and SdkVersion, deliberately not part of
                // any ASCOM response.
                // try/catch like the two hooks above it: every implementation
                // today is the macro (a mutex and a string copy) so nothing can
                // throw in practice, but an override that does must not take
                // the whole device listing down with it.
                try {
                    if (std::string reason = driver->get_last_connect_error(); !reason.empty()) {
                        device["LastConnectError"] = reason;
                    }
                } catch (const std::exception& e) {
                    util::log_warning("Connect-error query failed for " + cap.name + ": " + log_what(e));
                }
            }
            // #1969: what registration said about this entry (a ZWO camera bound by
            // its index hint alone). Web UI only, like LastConnectError.
            if (std::string warning = registration_warning(cap.type, cap.device_number); !warning.empty()) {
                device["RegistrationWarning"] = std::move(warning);
            }
            devices.push_back(device);
        }

        return call.ok(devices);
    } catch (const std::exception& e) {
        util::log_error("Error getting configured devices: " + log_what(e));
        return call.failure("", e);
    }
}

Response Router::handle_failed_devices(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    try {
        const std::vector<nlohmann::json> persisted_snapshot = persisted_store_->snapshot();
        auto capabilities = alpacacore::management::DeviceRegistry::instance().get_all_device_capabilities();

        nlohmann::json devices = nlohmann::json::array();
        for (const auto& entry : persisted_snapshot) {
            const auto pkey = persisted_key(entry);
            std::string ptype = pkey ? pkey->device_type : "";
            int pnum = pkey ? pkey->device_number : -1;
            bool already_listed = false;
            for (const auto& cap : capabilities) {
                if (PersistedConfigStore::matches(entry, alpacacore::device_type_to_string(cap.type),
                                                  cap.device_number)) {
                    already_listed = true;
                    break;
                }
            }
            if (!already_listed) {
                nlohmann::json device;
                device["DeviceName"] = entry.value("vendor", "unknown") + " (failed to load)";
                device["DeviceType"] = ptype;
                device["DeviceNumber"] = pnum;
                device["UniqueID"] = stored_unique_id(entry);  // decision 0018
                device["Vendor"] = entry.value("vendor", "");
                device["Config"] = with_masked_passwords(entry);
                device["LoadError"] = true;
                devices.push_back(device);
            }
        }

        return call.ok(devices);
    } catch (const std::exception& e) {
        util::log_error("Error getting failed devices: " + log_what(e));
        return call.failure("", e);
    }
}

Response Router::handle_device(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id) {
    Response response;

    // One DeviceCall per request: it reads the client transaction id and parses
    // the body at most once for every dispatcher below.
    const DeviceCall call(request, server_tx_id);
    const std::uint32_t client_tx_id = call.client_tx_id();

    if (!is_lowercase_ascii(match.device_type) || !is_known_device_type_name(match.device_type)) {
        // Alpaca spec: HTTP 400 indicates the device could not interpret the
        // request, e.g. a misspelt device type or invalid device number.
        set_bad_request_text(response, "Unknown device type: " + match.device_type);
        return response;
    }

    // #574: a device-number digit string that doesn't fit in a uint32_t
    // (overflowed to a wrapped value, or overflowed even a 64-bit parse)
    // used to reach the device lookup as the wrapped/default number, or
    // throw out_of_range and come back as an internal-error 200. Reject it
    // the same way an unknown device type is rejected, above.
    if (match.device_number_invalid) {
        set_bad_request_text(response, "Invalid device number for device type: " + match.device_type);
        return response;
    }

    try {
        // Convert device type string to enum
        alpacacore::DeviceType device_type = string_to_device_type(match.device_type);

        const unsigned method_verbs =
            is_lowercase_ascii(match.method_name) ? allowed_verbs(device_type, match.method_name) : 0;
        if (method_verbs == 0) {
            set_bad_request_text(response, "Unknown method: " + match.method_name);
            return response;
        }

        // #574: reject a request whose verb the method does not accept (a PUT
        // to a GET property, a GET to a PUT command, any POST or DELETE)
        // before it reaches the ASCOM operation
        // (.claude/skills/ascom-alpaca-protocol/references/http-api-contract.md)
        // instead of letting it fall through to a "not yet implemented"
        // dispatcher fallback that answered HTTP 200 with 0x400.
        //
        // Decision 0007 rule 2: a foreign Origin is refused with 403 before
        // the verb check, so every device PUT that would reach a driver is
        // guarded, not only a wrong verb. The guard passes every GET.
        if (auto rejected = reject_cross_origin_request(request, server_tx_id, "device method")) {
            return *rejected;
        }
        const unsigned request_verb = request.method() == HttpMethod::GET   ? kVerbGet
                                      : request.method() == HttpMethod::PUT ? kVerbPut
                                                                            : 0U;
        if ((method_verbs & request_verb) == 0) {
            set_bad_request_text(
                response, "Method '" + match.method_name + "' does not accept " + http_method_name(request.method()));
            return response;
        }

        // Get device from registry
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        // #627: the registry keys devices by int, so a valid uint32 number
        // above INT_MAX names no device; it takes the not-found reply below
        // instead of a narrowing cast (4294967295 would look up -1).
        std::shared_ptr<alpacacore::AlpacaDriver> device;
        if (match.device_number <= static_cast<std::uint32_t>(std::numeric_limits<int>::max())) {
            device = registry.get_device(device_type, static_cast<int>(match.device_number));
        }

        if (!device) {
            set_bad_request_text(response,
                                 "Device not found: " + match.device_type + " #" + std::to_string(match.device_number));
            return response;
        }

        // Any request from a registered client refreshes its Connected
        // registration so routine polling keeps it from expiring as stale
        // (issue #160). The web UI's own requests do not (issue #1764).
        if (request.get_header(kWebUiClientHeader) != kWebUiClientValue) {
            client_ledger_->touch(device.get(), extract_client_key(request).key);
        }

        // open-astro#547: the single device-dispatch choke point for the
        // client-silence motion watchdog. Any request addressed to this
        // telescope -- including the client's own Slewing polls -- counts
        // as activity, with no per-endpoint list to keep in sync.
        //
        // A long-running call can block inside dispatch_device_method() below
        // for longer than the watchdog interval, while THIS client is
        // actively waiting on its own response -- note_client_activity()
        // only stamps once, at intake, so on its own it does not cover that
        // (review finding: the watchdog could abort a client's own in-flight
        // slew). in_flight_guard keeps this request counted as activity for
        // its whole duration via RAII, so it still decrements on an
        // exception out of dispatch.
        auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
        if (telescope != nullptr) {
            telescope->note_client_activity(std::chrono::steady_clock::now());
        }
        struct InFlightGuard {
            alpacacore::TelescopeDriver* driver;
            explicit InFlightGuard(alpacacore::TelescopeDriver* d) : driver(d) {
                if (driver != nullptr) {
                    driver->begin_client_request();
                }
            }
            ~InFlightGuard() {
                if (driver != nullptr) {
                    driver->end_client_request();
                }
            }
            InFlightGuard(const InFlightGuard&) = delete;
            InFlightGuard& operator=(const InFlightGuard&) = delete;
        } in_flight_guard(telescope);

        // Dispatch the method call
        return dispatch_device_method(device, match.method_name, call);

    } catch (const std::exception& e) {
        util::log_error("Device error: " + log_what(e));
        auto error_code = util::exception_to_error_code(e);
        AlpacaResponse alpaca_response = make_error_response(client_tx_id, server_tx_id, error_code, e.what());
        response.set_body(alpaca_response);
    }

    return response;
}

alpacacore::DeviceType Router::string_to_device_type(const std::string& type_str) const {
    if (type_str == "camera") return alpacacore::DeviceType::Camera;
    if (type_str == "telescope") return alpacacore::DeviceType::Telescope;
    if (type_str == "filterwheel") return alpacacore::DeviceType::FilterWheel;
    if (type_str == "focuser") return alpacacore::DeviceType::Focuser;
    if (type_str == "rotator") return alpacacore::DeviceType::Rotator;
    if (type_str == "dome") return alpacacore::DeviceType::Dome;
    if (type_str == "switch") return alpacacore::DeviceType::Switch;
    if (type_str == "covercalibrator") return alpacacore::DeviceType::CoverCalibrator;
    if (type_str == "observingconditions") return alpacacore::DeviceType::ObservingConditions;
    if (type_str == "safetymonitor") return alpacacore::DeviceType::SafetyMonitor;

    throw std::runtime_error("Unknown device type: " + type_str);
}

namespace {
// A Device API request the router cannot interpret: HTTP 400 with a short
// text/plain message (Alpaca API Reference s2.5 and the Device API 400 text).
void set_bad_request_text(Response& response, const std::string& message) {
    response.set_status(400, "Bad Request");
    response.set_content_type("text/plain");
    response.set_body(message);
}
}  // namespace

bool Router::device_is_current(const std::shared_ptr<alpacacore::AlpacaDriver>& device) {
    auto& registry = alpacacore::management::DeviceRegistry::instance();
    return registry.get_device(device->get_device_type(), device->get_device_number()) == device;
}

Response Router::dispatch_device_method(std::shared_ptr<alpacacore::AlpacaDriver> device,
                                        const std::string& method_name, const DeviceCall& call) {
    const Request& request = call.request();

    // A PUT on a camera can start, end or drop a frame: no imagearray GET shares a build across it.
    std::optional<ImageBuildEpoch> image_epoch;
    if (request.method() != HttpMethod::GET && device->get_device_type() == alpacacore::DeviceType::Camera) {
        image_epoch.emplace(device.get());
    }

    return call.run("device method", [&]() -> Response {
        // Handle common AlpacaDriver methods
        if (method_name == "name") {
            if (request.method() == HttpMethod::GET) {
                return call.ok(device->get_name());
            }
        }
        else if (method_name == "description") {
            if (request.method() == HttpMethod::GET) {
                return call.ok(device->get_description());
            }
        }
        else if (method_name == "driverinfo") {
            if (request.method() == HttpMethod::GET) {
                return call.ok(device->get_driver_info());
            }
        }
        else if (method_name == "driverversion") {
            if (request.method() == HttpMethod::GET) {
                return call.ok(device->get_driver_version());
            }
        }
        else if (method_name == "interfaceversion") {
            if (request.method() == HttpMethod::GET) {
                return call.ok(static_cast<std::int32_t>(device->get_interface_version()));
            }
        }
        else if (method_name == "connected") {
            if (request.method() == HttpMethod::GET) {
                // A dead upstream link (failed or dropped, not mid-transition)
                // invalidates every client's registration so all observers see
                // the disconnect and reconnect explicitly (issue #160).
                // try_lock, not lock: if a connection op is in flight the
                // state is mid-transition and the sweep must skip — and it
                // must not run inside PUT's register-then-connect gap, where
                // the device still looks dead and the sweep would wipe the
                // registration just added. Never blocks a polling GET behind
                // a slow connect.
                const auto op_mutex =
                    client_ledger_->op_mutex(device.get(), [&device] { return device_is_current(device); });
                if (op_mutex->try_lock()) {
                    std::lock_guard<std::mutex> op_lock(*op_mutex, std::adopt_lock);
                    if (!device->get_connecting() && !device->get_connected()) {
                        client_ledger_->clear(device.get());
                    }
                }
                // get_connecting() first, and short-circuit: it is the one
                // non-blocking signal the driver base guarantees, while a
                // driver's get_connected() may take the state mutex that its
                // connect sequence holds for the whole handshake (SynScan was
                // the original: 25 s on a silent handset, issue #130, whose
                // fix made that getter lock-free; the telescopes named there still have
                // the shape -- see async_connectable.h). Reading it
                // mid-transition stalled this poll for the entire connect,
                // the very client timeout the PUT wait below exists to
                // prevent. While a task is in flight the answer is false: a
                // connect is not connected yet, and a disconnect is on its way
                // down (the drivers clear the flag at the start of teardown).
                const bool device_connected = !device->get_connecting() && device->get_connected();
                const ClientKey client = extract_client_key(request);
                bool value;
                if (!client.has_client_id) {
                    // No ClientID → can't answer per-client; report device state.
                    value = device_connected;
                } else {
                    // Per-client semantics: a client only reads true if IT
                    // connected, not merely because another client did.
                    value = device_connected && client_ledger_->is_registered(device.get(), client.key);
                }
                return call.ok(value);
            }
            else if (request.method() == HttpMethod::PUT) {
                const bool connected = call.get_bool("Connected");

                // Per-client Connected refcounting (issue #160): the first
                // client in powers the upstream link, the last one out turns
                // it off. A dead link (not mid-transition) invalidates stale
                // registrations first so they can't block a fresh connect or
                // pin the decision below. The per-device op mutex makes the
                // whole decision + driver call atomic against other clients'
                // connection ops: without it, a client connecting during
                // another client's last-out teardown window could register
                // against a link that is about to drop and be left believing
                // it holds a live connection.
                const std::string client_key = extract_client_key(request).key;
                const auto op_mutex =
                    client_ledger_->op_mutex(device.get(), [&device] { return device_is_current(device); });
                std::lock_guard<std::mutex> op_lock(*op_mutex);
                if (!device->get_connecting() && !device->get_connected()) {
                    client_ledger_->clear(device.get());
                }

                if (connected) {
                    // Straggler guard: a request that fetched the device
                    // before a concurrent removedevice must not re-insert a
                    // registration nobody will reap (PR #164 review).
                    if (!device_is_current(device)) {
                        throw alpacacore::AlpacaException("Device has been removed",
                                                          alpacacore::AlpacaError::InvalidOperation);
                    }
                    if (!client_ledger_->register_client(device.get(), client_key)) {
                        return refuse_full_client_registry(call);
                    }
                }

                // get_connecting() is read first at every step here: a
                // driver's get_connected() may block on the state mutex its
                // connect sequence holds for the whole handshake (the SynScan
                // hand controller was the original, issue #130; its getter is
                // lock-free now, the telescopes named in async_connectable.h
                // still block), and calling it
                // while a task is in
                // flight stalled this handler for the entire connect, so the
                // wait deadline below never fired. A connect requested while a
                // task is in flight is still handed to the driver: the base
                // class queues it against an in-flight disconnect and drops
                // it against an in-flight connect
                // (.github/instructions/alpaca-http-conformance.instructions.md).
                if (connected && (device->get_connecting() || !device->get_connected())) {
                    // Start the async connect, then wait for it: Connected is
                    // synchronous in ASCOM, so this returns only once the
                    // device is connected or with the error (issue #776). The
                    // wait used to end at 8 s and reply success with the
                    // connect still running, which a connect that then failed
                    // turned into a success the client could never take back.
                    //
                    // Bounded, not open-ended (connect_wait_limit(), 60 s by
                    // default): the slowest connects known are a CFW3 boot
                    // (~17 s) and a first connect that has to scan first (two
                    // CFW3 boots, the 5.5 s iOptron Wi-Fi sweep), all well
                    // inside it, and a driver whose handshake never returns
                    // must not hold this worker and the device's op mutex
                    // forever. Other devices and every GET on this one stay
                    // served meanwhile: only this device's PUT connect /
                    // disconnect queue behind the op mutex, as they did for
                    // the old 8 s.
                    warn_if_clock_undisciplined(*device);
                    end_move_axis_motion(*device);
                    try {
                        device->connect();
                    } catch (const alpacacore::AlpacaException& e) {
                        // A synchronous connect() reports its own failure.
                        client_ledger_->unregister_client(device.get(), client_key);
                        // ASCOM Connected: "Do not use a NotConnectedException
                        // here".
                        if (e.error_code() == alpacacore::AlpacaError::NotConnected) {
                            throw alpacacore::AlpacaException(e.what(), alpacacore::AlpacaError::DriverException);
                        }
                        throw;
                    } catch (...) {
                        client_ledger_->unregister_client(device.get(), client_key);
                        throw;
                    }
                    const auto limit = connect_wait_limit();
                    const auto deadline = std::chrono::steady_clock::now() + limit;
                    while (device->get_connecting() && !stopping() && std::chrono::steady_clock::now() < deadline) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                    if (device->get_connecting()) {
                        // Withdraw the connect when no other client holds the
                        // device, so it cannot come up behind a client that was
                        // told it failed. The base class records the
                        // disconnect against the in-flight connect and runs it
                        // when the connect returns.
                        if (client_ledger_->unregister_client(device.get(), client_key) == 0) {
                            device->disconnect();
                        }
                        if (stopping()) {
                            throw alpacacore::AlpacaException(
                                device->get_name() + ": the server is stopping; the connect was abandoned",
                                alpacacore::AlpacaError::DriverException);
                        }
                        throw alpacacore::AlpacaException(
                            device->get_name() + " was still connecting after " +
                                std::to_string(std::chrono::duration_cast<std::chrono::seconds>(limit).count()) +
                                " s; the connect was abandoned",
                            alpacacore::AlpacaError::DriverException);
                    }
                    if (!device->get_connected()) {
                        // Failed connect: this client holds no live link.
                        client_ledger_->unregister_client(device.get(), client_key);
                        // The driver's own words when it has them, as a
                        // DriverException: ASCOM Connected says "Do not use a
                        // NotConnectedException here" (issue #776).
                        throw alpacacore::AlpacaException(connect_failure_reason(*device),
                                                          alpacacore::AlpacaError::DriverException);
                    }
                } else if (!connected &&
                           end_move_axis_leases(*device, client_key,
                                                client_ledger_->unregister_client(device.get(), client_key)) == 0) {
                    // A lost-link getter can report false before driver cleanup.
                    // Deliver explicit disconnect even then, as PUT /disconnect
                    // does; the driver owns idempotency and runtime-state reset.
                    // Last client out: tear down the upstream link. While other
                    // clients remain registered the device stays connected —
                    // one client's disconnect must not take the mount away
                    // from the imaging app still using it.
                    device->disconnect();
                    const auto limit =
                        std::chrono::milliseconds(disconnect_wait_limit_ms_.load(std::memory_order_relaxed));
                    const auto deadline = std::chrono::steady_clock::now() + limit;
                    // Connected can clear at the start of teardown. Only Connecting tracks the whole task.
                    while (device->get_connecting() && !stopping() && std::chrono::steady_clock::now() < deadline) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                    if (device->get_connecting()) {
                        throw alpacacore::AlpacaException(device->get_name() + " was still disconnecting",
                                                          alpacacore::AlpacaError::DriverException);
                    }
                }
                return call.ok_void();
            }
        }
        else if (method_name == "supportedactions") {
            if (request.method() == HttpMethod::GET) {
                nlohmann::json actions = nlohmann::json::array();
                bool lists_lease = false;
                for (const auto& action : device->get_supported_actions()) {
                    lists_lease = lists_lease ||
                                  alpacacore::util::same_action_name(action, alpacacore::util::kMoveAxisLeaseAction);
                    actions.push_back(action);
                }
                // open-astro#2771: every telescope offers moveaxislease, listed while connected as the
                // drivers' own Actions are.
                if (!lists_lease && dynamic_cast<alpacacore::TelescopeDriver*>(device.get()) != nullptr &&
                    !device->get_connecting() && device->get_connected()) {
                    actions.push_back(std::string(alpacacore::util::kMoveAxisLeaseAction));
                }
                return call.ok(actions);
            }
        }
        else if (method_name == "action") {
            if (request.method() == HttpMethod::PUT) {
                std::string action_name;
                std::string action_parameters = "{}";

                if (const auto* val = call.json_field("Action")) {
                    if (!val->is_string()) {
                        throw_bad_request("Invalid JSON value for parameter: Action");
                    }
                    action_name = val->get<std::string>();
                }
                if (const auto* val = call.json_field("Parameters")) {
                    action_parameters = val->dump();
                }
                if (action_name.empty()) {
                    if (auto value = call.form_field("Action")) {
                        action_name = *value;
                    }
                }
                if (auto value = call.form_field("Parameters")) {
                    action_parameters = *value;
                }
                if (action_name.empty()) {
                    throw_bad_request("Missing parameter: Action");
                }
                refuse_over_long("Action", action_name, kMaxActionNameBytes);
                refuse_over_long("Parameters", action_parameters, kMaxActionParametersBytes);

                auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
                if (telescope != nullptr &&
                    alpacacore::util::same_action_name(action_name, alpacacore::util::kMoveAxisLeaseAction)) {
                    return call.ok(
                        move_axis_lease_action(*telescope, request, action_parameters, *client_ledger_, device.get()));
                }

                std::string result = device->action(action_name, action_parameters);
                return call.ok(result);
            }
        }
        else if (method_name == "commandblind") {
            if (request.method() == HttpMethod::PUT) {
                const auto [command, raw] = call.command_parameters();

                device->command_blind(command, raw);
                return call.ok_void();
            }
        }
        else if (method_name == "commandbool") {
            if (request.method() == HttpMethod::PUT) {
                const auto [command, raw] = call.command_parameters();

                bool result = device->command_bool(command, raw);
                return call.ok(result);
            }
        }
        else if (method_name == "commandstring") {
            if (request.method() == HttpMethod::PUT) {
                const auto [command, raw] = call.command_parameters();

                std::string result = device->command_string(command, raw);
                return call.ok(result);
            }
        }
        else if (method_name == "connect") {
            if (request.method() == HttpMethod::PUT) {
                // Same per-client refcounting as PUT connected (issue #160).
                // Deliberately NOT the poll/unregister-on-failure path used by
                // PUT connected: Platform 7 Connect must return immediately,
                // with completion observed via Connecting. If the async
                // connect fails, this client's registration is a phantom until
                // the dead-link sweep clears it — harmless, since GET
                // connected ANDs the registration with real device state.
                const auto op_mutex =
                    client_ledger_->op_mutex(device.get(), [&device] { return device_is_current(device); });
                std::lock_guard<std::mutex> op_lock(*op_mutex);
                if (!device->get_connecting() && !device->get_connected()) {
                    client_ledger_->clear(device.get());
                }
                if (!device_is_current(device)) {
                    // Straggler guard — see PUT connected (PR #164 review).
                    throw alpacacore::AlpacaException("Device has been removed",
                                                      alpacacore::AlpacaError::InvalidOperation);
                }
                if (!client_ledger_->register_client(device.get(), extract_client_key(request).key)) {
                    return refuse_full_client_registry(call);
                }
                // get_connecting() first (see PUT connected): a mid-task
                // connect goes to the driver, whose base class reconciles it.
                if (device->get_connecting() || !device->get_connected()) {
                    // Same clock check as PUT connected: Platform 7 clients
                    // (NINA 3.x) prefer this path, so the warning has to cover
                    // both or it never fires for them (open-astro#289).
                    warn_if_clock_undisciplined(*device);
                    end_move_axis_motion(*device);
                    device->connect();
                }
                return call.ok_void();
            }
        }
        else if (method_name == "disconnect") {
            if (request.method() == HttpMethod::PUT) {
                const auto op_mutex =
                    client_ledger_->op_mutex(device.get(), [&device] { return device_is_current(device); });
                std::lock_guard<std::mutex> op_lock(*op_mutex);
                if (!device->get_connecting() && !device->get_connected()) {
                    client_ledger_->clear(device.get());
                }
                // Last client out tears down the link; otherwise only this
                // client's registration is dropped (issue #160).
                const std::string client_key = extract_client_key(request).key;
                if (end_move_axis_leases(*device, client_key,
                                         client_ledger_->unregister_client(device.get(), client_key)) == 0) {
                    device->disconnect();
                }
                return call.ok_void();
            }
        }
        else if (method_name == "connecting") {
            if (request.method() == HttpMethod::GET) {
                // Issue #776: Connecting is the completion property of
                // Connect(), so a connect that failed raises its error here,
                // on every read, until the next Connect or Disconnect, and for
                // 30 s at most (#3619: a later client is not turned away). Read
                // after get_connecting(): the base stores the error before it
                // publishes the task as finished.
                const bool connecting = device->get_connecting();
                if (!connecting) {
                    if (std::string failure = device->get_connecting_error(); !failure.empty()) {
                        throw alpacacore::AlpacaException(failure, alpacacore::AlpacaError::DriverException);
                    }
                }
                return call.ok(connecting);
            }
        }
        else if (method_name == "devicestate") {
            if (request.method() == HttpMethod::GET) {
                nlohmann::json values = nlohmann::json::array();
                for (const auto& entry : device->get_device_state()) {
                    nlohmann::json obj;
                    obj["Name"] = entry.name;
                    std::visit([&obj](const auto& val) { obj["Value"] = val; }, entry.value);
                    values.push_back(obj);
                }
                return call.ok(values);
            }
        }
        
        // Try device-specific methods
        alpacacore::DeviceType device_type = device->get_device_type();
        
        // Handle telescope-specific methods
        if (device_type == alpacacore::DeviceType::Telescope) {
            auto telescope = std::dynamic_pointer_cast<alpacacore::TelescopeDriver>(device);
            if (telescope) {
                return dispatch_telescope_method(telescope, method_name, call);
            }
        }
        if (device_type == alpacacore::DeviceType::Camera) {
            auto camera = std::dynamic_pointer_cast<alpacacore::CameraDriver>(device);
            if (camera) {
                return dispatch_camera_method(camera, method_name, call);
            }
        }
        if (device_type == alpacacore::DeviceType::Switch) {
            auto sw = std::dynamic_pointer_cast<alpacacore::SwitchDriver>(device);
            if (sw) {
                return dispatch_switch_method(sw, method_name, call);
            }
        }
        if (device_type == alpacacore::DeviceType::FilterWheel) {
            auto filterwheel = std::dynamic_pointer_cast<alpacacore::FilterWheelDriver>(device);
            if (filterwheel) {
                return dispatch_filterwheel_method(filterwheel, method_name, call);
            }
        }
        if (device_type == alpacacore::DeviceType::Focuser) {
            auto focuser = std::dynamic_pointer_cast<alpacacore::FocuserDriver>(device);
            if (focuser) {
                return dispatch_focuser_method(focuser, method_name, call);
            }
        }
        if (device_type == alpacacore::DeviceType::Rotator) {
            auto rotator = std::dynamic_pointer_cast<alpacacore::RotatorDriver>(device);
            if (rotator) {
                return dispatch_rotator_method(rotator, method_name, call);
            }
        }
        if (device_type == alpacacore::DeviceType::Dome) {
            auto dome = std::dynamic_pointer_cast<alpacacore::DomeDriver>(device);
            if (dome) {
                return dispatch_dome_method(dome, method_name, call);
            }
        }
        if (device_type == alpacacore::DeviceType::CoverCalibrator) {
            auto covercalibrator = std::dynamic_pointer_cast<alpacacore::CoverCalibratorDriver>(device);
            if (covercalibrator) {
                return dispatch_covercalibrator_method(covercalibrator, method_name, call);
            }
        }
        if (device_type == alpacacore::DeviceType::ObservingConditions) {
            auto observingconditions = std::dynamic_pointer_cast<alpacacore::ObservingConditionsDriver>(device);
            if (observingconditions) {
                return dispatch_observingconditions_method(observingconditions, method_name, call);
            }
        }
        if (device_type == alpacacore::DeviceType::SafetyMonitor) {
            auto safetymonitor = std::dynamic_pointer_cast<alpacacore::SafetyMonitorDriver>(device);
            if (safetymonitor) {
                return dispatch_safetymonitor_method(safetymonitor, method_name, call);
            }
        }
        
        // For other device types or if cast failed, return not implemented
        return call.error(util::ErrorCode::NOT_IMPLEMENTED,
                          "Method '" + method_name + "' not yet implemented for device type " +
                              std::string(alpacacore::device_type_to_string(device_type)));
    });
}

Response Router::handle_root(const Request& request, std::uint32_t server_tx_id) {
    Response response;
    response.set_content_type("application/json");
    
    std::uint32_t client_tx_id = 0;
    if (request.has_query_param("ClientTransactionID")) {
        client_tx_id = parse_client_transaction_id(request.get_query_param("ClientTransactionID"));
    }

    // Return a simple JSON response with server information
    nlohmann::json info;
    std::string server_name;
    std::string version;
    {
        std::lock_guard<std::mutex> lock(server_info_mutex_);
        server_name = server_name_;
        version = manufacturer_version_;
    }

    info["ServerName"] = server_name;
    info["Version"] = version;
    info["ManagementAPI"] = "/management/v1";
    info["DeviceAPI"] = "/api/v1";
    info["Endpoints"] = nlohmann::json::array({
        "/management/v1/description",
        "/management/v1/configureddevices",
        "/api/v1/{devicetype}/{devicenumber}/{method}"
    });

    AlpacaResponse alpaca_response(client_tx_id, server_tx_id);
    alpaca_response.value = info;
    response.set_body(alpaca_response);
    return response;
}

Response Router::handle_api_versions(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    try {
        // Alpaca API versions endpoint returns array of supported API versions
        // Currently only version 1 is defined
        nlohmann::json versions = nlohmann::json::array({1});

        auto response = call.ok(versions);
        util::log_info("API versions response: " + versions.dump());
        return response;
    } catch (const std::exception& e) {
        util::log_error("Error getting API versions: " + log_what(e));
        return call.failure("", e);
    }
}

Response Router::handle_build_info(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    // Independent of the ASCOM-spec description payload's ManufacturerVersion
    // (a static release number from VERSION) -- this reflects the actual git
    // checkout, so a dev build on a feature branch doesn't read as a release.
    // Build-time constants only: nothing here reads a request field or a device.
    nlohmann::json info;
    info["Version"] = alpacahttp::kVersion;
    info["GitBranch"] = alpacahttp::kGitBranch;
    info["GitCommit"] = alpacahttp::kGitCommit;
    info["GitDirty"] = alpacahttp::kGitDirty;
    info["GitIsRelease"] = alpacahttp::kGitIsRelease;
    info["GitRemoteUrl"] = alpacahttp::kGitRemoteUrl;

    return call.ok(info);
}

Response Router::handle_device_catalog(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    try {
        return call.ok(catalog_json::describe_json(catalog_));
    } catch (const std::exception& e) {
        util::log_error("Error getting device catalog: " + log_what(e));
        return call.failure("", e);
    }
}

// The cameras a vendor's camera-attached thermal switch can bind to, for the web
// UI's camera picker: GET /management/v1/thermalcameras?vendor=zwo. The lister
// (registered in the catalog when the vendor is built) may open cameras through
// the vendor's ref-counted wrapper to read their controls and serial.
Response Router::handle_thermal_cameras(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    const std::string vendor = request.get_query_param("vendor");
    try {
        const auto cameras = catalog_.list_thermal_cameras(vendor);
        if (!cameras.has_value()) {
            return call.error(util::ErrorCode::INVALID_VALUE, "No thermal switch camera listing for vendor '" +
                                                                  util::escape_for_log(vendor) + "' in this build");
        }
        nlohmann::json list = nlohmann::json::array();
        for (const auto& camera : *cameras) {
            list.push_back({{"Index", camera.index},
                            {"Name", camera.name},
                            {"Serial", camera.serial},
                            {"HasThermal", camera.has_thermal}});
        }
        return call.ok(list);
    } catch (const std::exception& e) {
        util::log_error("Error listing thermal switch cameras: " + log_what(e));
        return call.failure("", e);
    }
}

// The cameras a vendor's camera entry can bind to, for the web UI's camera
// picker (#1970): GET /management/v1/attachedcameras?vendor=zwo. Like the
// thermal listing, the lister may open each camera through the vendor's shared
// open table to read its serial.
Response Router::handle_attached_cameras(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    const std::string vendor = request.get_query_param("vendor");
    try {
        const auto cameras = catalog_.list_cameras(vendor);
        if (!cameras.has_value()) {
            return call.error(util::ErrorCode::INVALID_VALUE,
                              "No camera listing for vendor '" + util::escape_for_log(vendor) + "' in this build");
        }
        nlohmann::json list = nlohmann::json::array();
        for (const auto& camera : *cameras) {
            list.push_back({{"Index", camera.index}, {"Name", camera.name}, {"Serial", camera.serial}});
        }
        return call.ok(list);
    } catch (const std::exception& e) {
        util::log_error("Error listing attached cameras: " + log_what(e));
        return call.failure("", e);
    }
}

// The adapters a vendor's network devices announce on the LAN, for the web form's "Find adapter" button:
// GET /management/v1/networkadapters?vendor=celestron. The finder (registered in the catalog when the vendor is
// built) listens for its whole window on this worker and sends nothing. No router lock is held across it, so
// every other request is served meanwhile; one search runs at a time, so repeated clicks cannot pin the pool.
Response Router::handle_network_adapters(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    // The vendor first: an unknown vendor is refused without claiming the one-search flag (#2542).
    const std::string vendor = request.get_query_param("vendor");
    if (!catalog_.has_network_adapter_finder(vendor)) {
        return call.error(util::ErrorCode::INVALID_VALUE,
                          "No network adapter search for vendor '" + util::escape_for_log(vendor) + "' in this build");
    }
    if (network_adapter_search_.exchange(true)) {
        return call.error(util::ErrorCode::INVALID_OPERATION,
                          "A search for network adapters is already running; try again when it ends");
    }
    struct SearchEnd {
        std::atomic<bool>& running;
        ~SearchEnd() { running.store(false); }
    } search_end{network_adapter_search_};

    try {
        // Registered (checked above); finders are only added, never removed.
        const auto adapters =
            catalog_.find_network_adapters(vendor).value_or(std::vector<alpacacore::catalog::FoundNetworkAdapter>{});
        nlohmann::json list = nlohmann::json::array();
        for (const auto& adapter : adapters) {
            list.push_back({{"Host", adapter.host}, {"Ssid", adapter.ssid}, {"Module", adapter.module}});
        }
        return call.ok(list);
    } catch (const std::exception& e) {
        // INFO, not ERROR: any LAN host can start a search (decision 0007 rule 9).
        util::log_info("Search for network adapters failed: " + log_what(e));
        return call.failure("", e);
    }
}

namespace {

// Indexed by AttachedKind: Serial, Hid, Camera.
constexpr std::array<const char*, 3> kAttachedKindNames = {"serial", "hid", "camera"};
static_assert(static_cast<std::size_t>(alpacacore::catalog::AttachedKind::Camera) + 1 == kAttachedKindNames.size());

const char* attached_kind_name(alpacacore::catalog::AttachedKind kind) {
    return kAttachedKindNames.at(static_cast<std::size_t>(kind));
}

}  // namespace

// What is plugged in, for a setup flow (#2312): GET /management/v1/attacheddevices.
// Serial ports come from the by-id directory and sysfs without opening a port
// or taking a claim; each lists every catalog entry its USB identity matches,
// with the config a configuredevice call needs. A lister that throws is
// reported in Errors beside what the others found.
Response Router::handle_attached_devices(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    try {
        const std::vector<nlohmann::json> persisted_snapshot = persisted_store_->snapshot();
        // The configured devices as the catalog reads them. An entry the
        // catalog cannot read (unknown type, wrong-typed field) cannot hold a
        // port this listing could match, so it is skipped.
        std::vector<alpacacore::catalog::ConfiguredDevice> configured;
        for (const auto& entry : persisted_snapshot) {
            const auto key = persisted_key(entry);
            if (!key || key->vendor.empty()) continue;
            try {
                const alpacacore::catalog::DeviceKey device_key{key->vendor, string_to_device_type(key->device_type)};
                const auto view = catalog_.describe(device_key);
                if (!view) continue;
                configured.push_back(
                    {device_key, key->device_number, catalog_json::config_from_json(entry, view->fields)});
            } catch (const std::exception& e) {
                util::log_debug("attacheddevices: skipping configured entry " + util::escape_for_log(key->vendor) +
                                " " + util::escape_for_log(key->device_type) + " " +
                                std::to_string(key->device_number) + ": " + log_what(e));
            }
        }

        const auto listed = alpacacore::catalog::list_attached_devices(catalog_, configured, attached_device_roots_);

        nlohmann::json devices = nlohmann::json::array();
        for (const auto& device : listed.devices) {
            nlohmann::json candidates = nlohmann::json::array();
            for (const auto& candidate : device.candidates) {
                std::string type_lower = alpacacore::device_type_to_string(candidate.key.type);
                std::transform(type_lower.begin(), type_lower.end(), type_lower.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                nlohmann::json config = catalog_json::json_from_config(candidate.config);
                config["vendor"] = candidate.key.vendor;
                config["deviceType"] = type_lower;
                // Member by member, not a braced initializer list: the list's
                // exception cleanup lands on lines no input reaches (#2897).
                nlohmann::json entry = nlohmann::json::object();
                entry["Vendor"] = candidate.key.vendor;
                entry["DeviceType"] = alpacacore::device_type_to_string(candidate.key.type);
                entry["Config"] = std::move(config);
                candidates.push_back(std::move(entry));
            }
            nlohmann::json configured_as = nlohmann::json::array();
            for (const auto& ref : device.configured_as) {
                nlohmann::json entry = nlohmann::json::object();
                entry["DeviceType"] = alpacacore::device_type_to_string(ref.type);
                entry["DeviceNumber"] = ref.device_number;
                configured_as.push_back(std::move(entry));
            }
            nlohmann::json item = nlohmann::json::object();
            item["Kind"] = attached_kind_name(device.kind);
            item["Name"] = device.name;
            item["Candidates"] = std::move(candidates);
            item["Configured"] = !configured_as.empty();
            item["ConfiguredAs"] = std::move(configured_as);
            if (device.kind == alpacacore::catalog::AttachedKind::Camera) {
                item["Index"] = device.camera_index;
                item["SerialNumber"] = device.serial_number;
            } else {
                item["Port"] = device.port;
                if (!device.node.empty()) item["Node"] = device.node;
            }
            devices.push_back(std::move(item));
        }
        nlohmann::json errors = nlohmann::json::array();
        for (const auto& error : listed.errors) {
            // INFO, not WARNING: a client's GET triggers the listing (decision 0007 rule 9).
            util::log_info("attacheddevices: " + error.source + " failed: " + util::escape_for_log(error.message));
            errors.push_back({{"Source", error.source}, {"Message", error.message}});
        }

        return call.ok(nlohmann::json{{"Devices", std::move(devices)}, {"Errors", std::move(errors)}});
    } catch (const std::exception& e) {
        util::log_error("Error listing attached devices: " + log_what(e));
        return call.failure("", e);
    }
}

void Router::set_registration_warning(alpacacore::DeviceType type, int device_number, std::string warning) {
    std::lock_guard<std::mutex> lock(registration_warnings_mutex_);
    if (warning.empty()) {
        registration_warnings_.erase({type, device_number});
    } else {
        registration_warnings_[{type, device_number}] = std::move(warning);
    }
}

std::string Router::registration_warning(alpacacore::DeviceType type, int device_number) const {
    std::lock_guard<std::mutex> lock(registration_warnings_mutex_);
    const auto it = registration_warnings_.find({type, device_number});
    return it == registration_warnings_.end() ? std::string() : it->second;
}

Response Router::handle_static_file(const Request& request) {
    Response response;
    std::string file_path = request.path();
    
    // Map root to index.html
    if (file_path == "/" || file_path == "") {
        file_path = "/web/index.html";
    }
    
    // Remove leading slash and build full path
    if (file_path[0] == '/') {
        file_path = file_path.substr(1);
    }

    // route() calls this only for "/" and paths under "/web/", so file_path starts with "web/".

    // Security: reject any path containing a ".." segment (path traversal).
    // Checked on the raw request path so "web/../../etc/passwd" never reaches
    // the filesystem lookups below.
    {
        const std::filesystem::path requested(file_path);
        for (const auto& segment : requested) {
            if (segment == "..") {
                response.set_status(404, "Not Found");
                response.set_body("File not found");
                return response;
            }
        }
    }

    // Extract filename from path (e.g., web/index.html -> index.html)
    std::string filename = file_path.substr(4);  // Skip leading "web/" (4 characters)

    // Try multiple possible locations for web files
    std::vector<std::string> possible_roots = {
        "web",                         // Current directory
        "../web",                      // Parent directory (if running from build/)
        "../../web",                   // Two levels up
        "../AlpacaHTTP/web",           // From build directory
        "AlpacaHTTP/web",              // Alternative location
        "/usr/share/alpacabridge/web"  // Packaged install (.deb)
    };

    std::ifstream file;
    std::string full_path;
    bool found = false;

    for (const auto& root : possible_roots) {
        // Security: canonicalize and confine the resolved path under the web
        // root; symlinks or residual traversal escaping the root are rejected.
        // A root that cannot be resolved fails the path's resolution too (the root
        // is its prefix), so one check covers both.
        std::error_code root_ec;
        std::error_code ec;
        const auto canonical_root = std::filesystem::weakly_canonical(root, root_ec);
        const auto canonical_path = std::filesystem::weakly_canonical(std::filesystem::path(root) / filename, ec);
        if (root_ec || ec) {
            continue;
        }
        const auto root_str = canonical_root.string();
        const auto path_str = canonical_path.string();
        if (path_str.size() <= root_str.size() || !path_str.starts_with(root_str) ||
            path_str[root_str.size()] != std::filesystem::path::preferred_separator) {
            continue;
        }
        if (!std::filesystem::is_regular_file(canonical_path, ec)) {
            continue;  // a directory or a missing file is not served (#1741)
        }
        file.open(canonical_path, std::ios::binary);
        if (file.is_open()) {
            full_path = path_str;
            found = true;
            break;
        }
        file.close();
    }

    if (!found) {
        response.set_status(404, "Not Found");
        std::string error_msg = "File not found: " + file_path + "\n";
        error_msg += "Searched in:\n";
        for (const auto& root : possible_roots) {
            error_msg += "  - ";
            error_msg += root;
            error_msg += "/";
            error_msg += filename;
            error_msg += "\n";
        }
        response.set_body(error_msg);
        return response;
    }
    
    // Read file content
    std::string content((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    file.close();

    // Content type from the file's extension, not a substring of the path (#1741).
    const std::string extension = std::filesystem::path(full_path).extension().string();
    if (extension == ".html") {
        response.set_content_type("text/html");
    } else if (extension == ".css") {
        response.set_content_type("text/css");
    } else if (extension == ".js") {
        response.set_content_type("application/javascript");
    } else if (extension == ".json") {
        response.set_content_type("application/json");
    } else if (extension == ".ico") {
        response.set_content_type("image/x-icon");
    } else if (extension == ".svg") {
        response.set_content_type("image/svg+xml");
    } else if (extension == ".png") {
        response.set_content_type("image/png");
    } else {
        response.set_content_type("text/plain");
    }

    response.set_body(content);
    return response;
}

Response Router::handle_setup(const Request& request, std::uint32_t server_tx_id) {
    Response response;

    util::log_info("Handling setup endpoint: " + util::escape_for_log(request.path()));

    // Setup endpoints are expected to return an HTML page.
    // We provide a simple stub page that points users to the web UI.
    // Example path: /setup/v1/telescope/0/setup
    static const std::regex setup_regex(R"(/setup/v1/([^/]+)/(\d+)/setup)");
    std::smatch matches;

    if (!std::regex_match(request.path(), matches, setup_regex)) {
        // Client input, so DEBUG, escaped and cut to 256 bytes (#740).
        util::log_debug("Setup endpoint regex did not match: " + util::escape_for_log(request.path()));
        // Not a valid setup path; return 404 as Alpaca error.
        response.set_status(404, "Not Found");
        AlpacaResponse alpaca_response = make_error_response(
            0, server_tx_id,
            util::ErrorCode::INVALID_VALUE,
            "Endpoint not found: " + request.path()
        );
        response.set_body(alpaca_response);
        return response;
    }

    util::log_info("Setup endpoint matched for device type=" + matches[1].str() +
                   " device=" + matches[2].str());

    response.set_status(200, "OK");
    response.set_content_type("text/html");
    response.set_body(
        "<!DOCTYPE html><html><head><title>Alpaca Device Setup</title></head>"
        "<body><h2>Alpaca Device Setup</h2>"
        "<p>This device does not expose a custom setup page. "
        "Please use the AlpacaHTTP web interface at <a href=\"/\">/</a> to configure devices.</p>"
        "</body></html>"
    );
    return response;
}

namespace {

// Issue #860: `alignmentMode` ("auto", "altaz" or "equatorial") tells the
// SynScan and Celestron drivers the geometry of a mount whose handset does not
// report it. Returns the value when it is one of those three, nullopt when it
// is absent or unknown; an unknown value reads as "auto" and is not persisted.
std::optional<std::string> known_alignment_mode(const nlohmann::json& config) {
    if (!catalog_json::has_value(config, "alignmentMode") || !config.at("alignmentMode").is_string()) {
        return std::nullopt;
    }
    std::string mode = config.at("alignmentMode").get<std::string>();
    if (alpacacore::util::is_known_alignment_mode(mode)) {
        return mode;
    }
    return std::nullopt;
}

// #860 for a catalog descriptor with an `alignmentMode` field (Celestron,
// SynScan): the
// config without the key when its value is not one of the three known strings,
// so a wrong-typed or unknown value drops like the deleted arm's did instead
// of failing the typed read. Other configs come back unchanged. Keyed on the
// field name, not the vendor: do not add a second copy.
nlohmann::json without_unknown_alignment_mode(const nlohmann::json& config,
                                              std::span<const alpacacore::catalog::FieldRef> fields) {
    const bool declared = std::any_of(fields.begin(), fields.end(), [](const alpacacore::catalog::FieldRef& f) {
        return std::string_view(f.key) == "alignmentMode";
    });
    if (!declared || !config.is_object() || known_alignment_mode(config) || !config.contains("alignmentMode")) {
        return config;
    }
    nlohmann::json out = config;
    out.erase("alignmentMode");
    return out;
}

// A RecordList field (ports[]) is applied positionally, and the deleted ToupTek
// arm skipped an entry that is not an object ("ports":[null]) instead of refusing
// it. The typed read refuses a non-object entry, so each one becomes an empty
// object here: it keeps its position and overrides nothing. Other configs come
// back unchanged.
nlohmann::json with_object_record_entries(const nlohmann::json& config,
                                          std::span<const alpacacore::catalog::FieldRef> fields) {
    if (!config.is_object()) return config;
    nlohmann::json out = config;
    for (const auto& f : fields) {
        if (f.kind != alpacacore::catalog::FieldRef::Kind::RecordList) continue;
        const auto it = out.find(f.key);
        if (it == out.end() || !it->is_array()) continue;
        for (auto& elem : *it) {
            if (!elem.is_object()) elem = nlohmann::json::object();
        }
    }
    return out;
}

// Whether config_from_json can read `value` as the integer an Int selector holds: a
// JSON integer, or a float with no fractional part, inside the int64 range.
bool is_readable_integer(const nlohmann::json& value) {
    if (value.is_number_unsigned()) {
        return value.get<std::uint64_t>() <= static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());
    }
    if (value.is_number_integer()) return true;
    if (!value.is_number_float()) return false;
    const double d = value.get<double>();
    constexpr double kTwo63 = 9223372036854775808.0;
    return std::isfinite(d) && d == std::trunc(d) && d >= -kTwo63 && d < kTwo63;
}

// A stored selector (an enumeration index or device id) that is not an integer
// config_from_json can read -- "1", true, 1.5 -- is removed from `config` and its
// key returned, so the entry still registers and stays listed with the selector
// unset, as it did before the selectors were catalog fields. Used only for a
// schema with forget_dropped_selectors, whose callers also forget the key in the
// stored entry.
// `dropped` comes in empty, by value (see escape_yaml_into).
std::vector<std::string> drop_unreadable_selectors_into(std::vector<std::string> dropped, nlohmann::json& config,
                                                        std::span<const alpacacore::catalog::FieldRef> fields) {
    if (!config.is_object()) return dropped;
    for (const auto& f : fields) {
        if (f.role != alpacacore::catalog::Role::EnumerationIndex && f.role != alpacacore::catalog::Role::DeviceId) {
            continue;
        }
        const auto it = config.find(f.key);
        if (it == config.end() || it->is_null() || is_readable_integer(*it)) continue;
        config.erase(it);
        dropped.emplace_back(f.key);
    }
    return dropped;
}

std::vector<std::string> drop_unreadable_selectors(nlohmann::json& config,
                                                   std::span<const alpacacore::catalog::FieldRef> fields) {
    return drop_unreadable_selectors_into({}, config, fields);
}

}  // namespace

// One configuredevice, removedevice or updatedevice call at work on `devices` (issue #4021): a second call that names
// one of them waits for the first to end, so the registry and the stored list change together. It is no mutex over all
// edits, because a call can wait here for a Connect of its device, up to connect_wait_limit(): an edit of another
// device goes on. Taken before the op mutex and every store lock, all devices in one step, so two calls cannot wait for
// each other. Nothing that a driver destructor or a Connect waits for may take it. A caller declares the driver it
// removes before this object, so that the destructor of the driver runs when the next edit of the device can start.
class Router::DeviceEdit {
public:
    DeviceEdit(Router& router, std::set<EditedDevice> devices) : router_(router), devices_(std::move(devices)) {
        std::unique_lock<std::mutex> lock(router_.device_edits_mutex_);
        router_.device_edit_ended_.wait(lock, [this] {
            return std::none_of(devices_.begin(), devices_.end(), [this](const EditedDevice& device) {
                return router_.device_edits_.count(device) != 0;
            });
        });
        router_.device_edits_.insert(devices_.begin(), devices_.end());
    }
    ~DeviceEdit() {
        std::lock_guard<std::mutex> lock(router_.device_edits_mutex_);
        for (const EditedDevice& device : devices_) router_.device_edits_.erase(device);
        router_.device_edit_ended_.notify_all();
    }
    DeviceEdit(const DeviceEdit&) = delete;
    DeviceEdit& operator=(const DeviceEdit&) = delete;

private:
    Router& router_;
    const std::set<EditedDevice> devices_;
};

// Only after removal or successful replacement, outside the op lock. A refused edit restores the driver
// with its client registrations and downloads intact.
void Router::retire_device(alpacacore::AlpacaDriver& device) {
    // Purging under the op lock would let another caller create a second mutex for the same device (#162).
    client_ledger_->purge(&device);
    // An ImageArray request can still hold the old camera and block every other image build (#3924, #4170).
    if (auto* camera = dynamic_cast<alpacacore::CameraDriver*>(&device)) {
        camera->set_image_downloads_allowed(false);
    }
}

// The device a configuredevice call replaces, out of the registry while the new
// one registers. Unless replaced() ran, it goes back as it was, connection
// included, so a refused edit changes nothing: the caller's DeviceEdit keeps its
// number free. Its stored entry is left alone until the new one is stored.
class Router::DeviceBeingReplaced {
public:
    DeviceBeingReplaced(Router& router, const PersistedKey& key, const nlohmann::json& expected, nlohmann::json& config)
        : router_(router), key_(key) {
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        const auto type = router_.string_to_device_type(key_.device_type);
        driver_ = registry.get_device(type, key_.device_number);
        if (!driver_) {
            capture_entry(expected, config);
            return;
        }
        // Under the op mutex, as a removal is, so no connection op is in progress
        // on the driver when it leaves.
        const auto op_mutex =
            router_.client_ledger_->op_mutex(driver_.get(), [this] { return device_is_current(driver_); });
        std::lock_guard<std::mutex> op_lock(*op_mutex);
        // An asynchronous connect outlives the op lock. Its learned serial could otherwise
        // reach storage after the replacement has already bound to the old index.
        if (type == alpacacore::DeviceType::Camera && driver_->get_connecting()) {
            throw alpacacore::AlpacaException("Wait for the camera connection to finish before editing it",
                                              alpacacore::AlpacaError::InvalidOperation);
        }
        capture_entry(expected, config);
        registry.unregister_device(type, key_.device_number);
    }
    ~DeviceBeingReplaced() {
        if (driver_) alpacacore::management::DeviceRegistry::instance().register_device(driver_);
    }
    DeviceBeingReplaced(const DeviceBeingReplaced&) = delete;
    DeviceBeingReplaced& operator=(const DeviceBeingReplaced&) = delete;

    const nlohmann::json* entry() const { return entry_ ? &*entry_ : nullptr; }

    // The new device, with the config `now`, is registered: forgets the old one and returns its driver. The caller
    // stores the new entry and saves, then releases its reference after its DeviceEdit has ended.
    std::shared_ptr<alpacacore::AlpacaDriver> replaced(const nlohmann::json& now) {
        if (!PersistedConfigStore::matches(now, key_.device_type, key_.device_number)) {
            router_.persisted_store_->remove(key_.device_type, key_.device_number);
            router_.set_registration_warning(router_.string_to_device_type(key_.device_type), key_.device_number, {});
        }
        if (driver_) router_.retire_device(*driver_);
        return std::exchange(driver_, nullptr);
    }

private:
    // Snapshot only after the connection has finished. Compare with what the web form saw before
    // unregistering the old driver, so a stale edit can never drop an identity learned meanwhile.
    void capture_entry(const nlohmann::json& expected, nlohmann::json& config) {
        for (const auto& entry : router_.persisted_store_->snapshot()) {
            if (!PersistedConfigStore::matches(entry, key_.device_type, key_.device_number)) continue;
            entry_ = entry;
        }
        catalog_json::prepare_edit(router_.catalog_, expected, entry(), config);
    }

    Router& router_;
    const PersistedKey key_;
    std::optional<nlohmann::json> entry_;
    std::shared_ptr<alpacacore::AlpacaDriver> driver_;
};

// The change is live even if the device list could not be saved. The web UI reads one warning (#1969, #4183).
std::string Router::device_change_message(std::string success, bool save_failed, std::string warning) const {
    if (save_failed) {
        if (!warning.empty()) warning += ". ";
        warning += "This change applies to this session but " + persisted_store_->not_saved_text();
    }
    if (!warning.empty()) success += ". Warning: " + warning;
    return success;
}

Response Router::handle_configure_device(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    try {
        // Parse JSON body
        std::string parse_error;
        std::optional<nlohmann::json> parsed = parse_json(request.body(), &parse_error);
        if (!parsed) {
            return call.error(util::ErrorCode::INVALID_VALUE, "Invalid JSON: " + parse_error);
        }
        nlohmann::json& config = *parsed;

        std::string vendor = catalog_json::get_string(config, "vendor");
        std::string device_type_str = catalog_json::get_string(config, "deviceType");

        if (vendor.empty() || device_type_str.empty()) {
            return call.error(util::ErrorCode::INVALID_VALUE, "Missing required fields: deviceType and vendor");
        }

        // open-astro#444: the opt-out flag is vendor-agnostic and consumed by
        // the router alone, so no catalog descriptor declares it.
        // Refuse a non-boolean here (the #388 rule: a wrong-typed field is
        // named to the caller, never left to throw from a later read) rather
        // than let sanitize_device_config() copy it verbatim into the file.
        if (catalog_json::has_value(config, "learnSiteFromClient") && !config["learnSiteFromClient"].is_boolean()) {
            return call.error(util::ErrorCode::INVALID_VALUE,
                              std::string("Device config field 'learnSiteFromClient' must be a boolean (got ") +
                                  config["learnSiteFromClient"].type_name() + ")");
        }

        // An edit names the device it replaces, which may have another type or
        // number. That device stays when the new config is refused.
        std::optional<PersistedKey> replaces;
        nlohmann::json expected;
        if (catalog_json::has_value(config, "replaces")) {
            replaces = persisted_key(config["replaces"]);
            if (!replaces || replaces->device_number < 0) {
                return call.error(util::ErrorCode::INVALID_VALUE,
                                  "Field 'replaces' must be an object with a deviceType and a deviceNumber");
            }
            expected = std::move(config["replaces"]);
            try {
                (void)string_to_device_type(replaces->device_type);
            } catch (const std::exception&) {
                return call.error(util::ErrorCode::INVALID_VALUE, "Invalid device type: " + replaces->device_type);
            }
        }
        config.erase("replaces");

        // Held from the choice of the uniqueId until the new entry is stored (issue #4021). The driver this call
        // replaces is declared first, so it is destroyed after the hold ends: that can take long.
        std::shared_ptr<alpacacore::AlpacaDriver> old_driver;
        std::set<EditedDevice> edited;
        for (const auto& key : {persisted_key(config), replaces}) {
            if (key) edited.emplace(key->device_type, key->device_number);
        }
        const DeviceEdit edit(*this, std::move(edited));

        // Decision 0018 and open-astro#2292: the uniqueId this call keeps or mints,
        // and its slot under the entry cap, held until this call returns.
        const auto reservation = persisted_store_->reserve_unique_id(config, replaces);
        if (!reservation) {
            return call.error(util::ErrorCode::INVALID_OPERATION,
                              "The server holds " + std::to_string(PersistedConfigStore::kMaxEntries) +
                                  " configured devices, the most it keeps; remove one before adding another");
        }

        // Issue #3195: a Secret field the form leaves empty keeps the stored value (the web UI never shows it).
        fill_stored_secrets(config);
        if (const std::string key = fill_stored_url_passwords(config); !key.empty()) {
            return call.error(util::ErrorCode::INVALID_VALUE,
                              "Enter the password in " + key +
                                  " again: the server keeps a password only for the address it was saved with");
        }

        std::optional<DeviceBeingReplaced> old_device;
        if (replaces) old_device.emplace(*this, *replaces, expected, config);
        // Issue #4033: what a client wrote since this call began, for the new driver; add_or_replace() has the rest.
        persisted_store_->apply_kept_edits(config);

        std::string error_message;
        nlohmann::json learned_config = nlohmann::json::object();
        std::string warning;
        if (!register_device_from_config(config, error_message, ConfigSource::Api, &learned_config, &warning,
                                         old_device ? old_device->entry() : nullptr)) {
            if (error_message.empty()) {
                error_message = "Failed to register device. Please verify the configuration.";
            }
            std::int32_t error_code = util::ErrorCode::INVALID_VALUE;
            if (error_message.find("not yet supported") != std::string::npos ||
                error_message.find("not enabled") != std::string::npos) {
                error_code = util::ErrorCode::NOT_IMPLEMENTED;
            }
            auto response = call.error(error_code, error_message);
            if (error_message.rfind(kHardwareConfigRefusal, 0) == 0) {
                response.set_status(400, "Bad Request");
            }
            return response;
        }

        nlohmann::json stored_config = config;
        stored_config.update(learned_config);
        if (old_device) old_driver = old_device->replaced(stored_config);
        if (!store_secrets(stored_config)) {
            const std::string not_saved = "its secret settings are in use for this session but could NOT be saved";
            warning = warning.empty() ? not_saved : warning + "; " + not_saved;
        }
        persisted_store_->add_or_replace(sanitize_device_config(stored_config));
        const bool save_failed = !persisted_store_->save();
        return call.ok(device_change_message("Device registered successfully", save_failed, std::move(warning)));
    } catch (const std::exception& e) {
        // A config field the client typed wrong is InvalidValue: DEBUG, not ERROR (ADR 0007 rule 9).
        if (const auto* alpaca = dynamic_cast<const alpacacore::AlpacaException*>(&e)) {
            log_alpaca_exception("Error configuring device", *alpaca);
        } else {
            util::log_error("Error configuring device: " + log_what(e));
        }
        return call.failure("", e);
    }
}

Response Router::handle_remove_device(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    try {
        // Parse JSON body
        std::string parse_error;
        std::optional<nlohmann::json> parsed = parse_json(request.body(), &parse_error);
        if (!parsed) {
            return call.error(util::ErrorCode::INVALID_VALUE, "Invalid JSON: " + parse_error);
        }
        nlohmann::json& config = *parsed;

        std::string device_type_str = catalog_json::get_string(config, "deviceType");
        int device_number = catalog_json::get_int(config, "deviceNumber", -1);

        // Issue #3195: a client that edits a device by removing it and adding it again sends keepSecrets, so the
        // device's Secret fields are kept for the add; any other removal deletes them. A non-boolean is named, as
        // learnSiteFromClient is on configuredevice.
        if (catalog_json::has_value(config, "keepSecrets") && !config["keepSecrets"].is_boolean()) {
            return call.error(
                util::ErrorCode::INVALID_VALUE,
                std::string("Field 'keepSecrets' must be a boolean (got ") + config["keepSecrets"].type_name() + ")");
        }
        const bool keep_secrets = catalog_json::has_value(config, "keepSecrets") && config["keepSecrets"].get<bool>();

        if (device_type_str.empty() || device_number < 0) {
            return call.error(util::ErrorCode::INVALID_VALUE, "Missing required fields: deviceType and deviceNumber");
        }
        
        // Convert device type string to enum
        alpacacore::DeviceType device_type;
        try {
            device_type = string_to_device_type(device_type_str);
        } catch (const std::exception& e) {
            return call.error(util::ErrorCode::INVALID_VALUE, "Invalid device type: " + device_type_str);
        }
        
        auto& registry = alpacacore::management::DeviceRegistry::instance();

        // No other edit of this device runs until its entry and its driver are both out (issue #4021). The driver is
        // declared first, so its destructor, which can take long, runs after the hold ends (issue #3922).
        std::shared_ptr<alpacacore::AlpacaDriver> device;
        const DeviceEdit edit(*this, {{device_type_str, device_number}});
        device = registry.get_device(device_type, device_number);

        // The removed entry's unique ID names its secrets (decision 0004 rule 5), so it is read before the removal.
        std::string removed_unique_id;
        for (const auto& entry : persisted_store_->snapshot()) {
            if (PersistedConfigStore::matches(entry, device_type_str, device_number)) {
                removed_unique_id = stored_unique_id(entry);
            }
        }
        const bool was_persisted = persisted_store_->remove(device_type_str, device_number);
        const bool save_failed = was_persisted && !persisted_store_->save();
        if (!keep_secrets && !removed_unique_id.empty()) {
            secret_store_->remove(removed_unique_id, device_type_str);
        }
        set_registration_warning(device_type, device_number, {});

        // Drop any per-client Connected registrations before the driver goes
        // away; a re-registered device at the same address must start clean.
        // The op mutex is held across clear + registry removal so an
        // in-flight connection op on this device can't re-register between
        // the clear and the removal (PR #161 review).
        bool was_registered = false;
        if (device) {
            {
                const auto op_mutex =
                    client_ledger_->op_mutex(device.get(), [&device] { return device_is_current(device); });
                std::lock_guard<std::mutex> op_lock(*op_mutex);
                client_ledger_->clear(device.get());
                was_registered = registry.unregister_device(device_type, device_number);
            }
            retire_device(*device);
        }

        if (was_registered || was_persisted) {
            util::log_info("Removed device: " + device_type_str + " #" + std::to_string(device_number));
            return call.ok(device_change_message("Device removed successfully", save_failed));
        } else {
            return call.error(util::ErrorCode::INVALID_VALUE,
                              "Device not found: " + device_type_str + " #" + std::to_string(device_number));
        }

    } catch (const std::exception& e) {
        // A config field the client typed wrong is InvalidValue: DEBUG, not ERROR (ADR 0007 rule 9).
        if (const auto* alpaca = dynamic_cast<const alpacacore::AlpacaException*>(&e)) {
            log_alpaca_exception("Error removing device", *alpaca);
        } else {
            util::log_error("Error removing device: " + log_what(e));
        }
        return call.failure("", e);
    }
}

Response Router::handle_update_device(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    const auto refuse = [&](const std::string& message) { return call.error(util::ErrorCode::INVALID_VALUE, message); };
    try {
        const nlohmann::json config = parse_json(request.body()).value_or(nlohmann::json());
        if (!config.is_object()) {
            return refuse("Invalid JSON body: expected an object");
        }
        static const char* const kKeys[] = {"apertureDiameter", "focalLength"};
        for (const auto& item : config.items()) {
            const auto& k = item.key();
            if (k != "deviceType" && k != "deviceNumber" && k != kKeys[0] && k != kKeys[1]) {
                return refuse("Unknown field: " + util::escape_for_log(k, 64) +
                              ". Allowed: deviceType, deviceNumber, apertureDiameter, focalLength");
            }
        }
        // get_int rejects a number that does not fit an int instead of wrapping it (ADR 0007).
        const int device_number = catalog_json::get_int(config, "deviceNumber", -1);
        if (!config.contains("deviceType") || !config["deviceType"].is_string() || device_number < 0) {
            return refuse("Missing or invalid required fields: deviceType (string) and deviceNumber (integer >= 0)");
        }
        if (config["deviceType"].get<std::string>() != "telescope") {
            return refuse("Only deviceType telescope can be updated in place");
        }
        std::vector<std::pair<const char*, double>> updates;
        for (const char* key : kKeys) {
            if (!config.contains(key)) {
                continue;
            }
            const auto& v = config[key];
            if (!v.is_number()) {
                return refuse(std::string(key) + " must be a number (metres)");
            }
            const double d = v.get<double>();
            if (!std::isfinite(d) || d < 0.0) {
                return refuse(std::string(key) + " must be finite and >= 0 (metres)");
            }
            updates.emplace_back(key, d);
        }
        if (updates.empty()) {
            return refuse("Nothing to update: send apertureDiameter and/or focalLength (metres)");
        }

        const DeviceEdit hold(*this, {{"telescope", device_number}});  // issue #4021
        auto device = alpacacore::management::DeviceRegistry::instance().get_device(alpacacore::DeviceType::Telescope,
                                                                                    device_number);
        auto* telescope = dynamic_cast<alpacacore::TelescopeDriver*>(device.get());
        if (telescope == nullptr) {
            return refuse("Device not found: telescope #" + std::to_string(device_number));
        }
        for (const auto& [key, value] : updates) {
            if (std::string_view(key) == "apertureDiameter") {
                telescope->set_aperture_diameter(value);
            } else {
                telescope->set_focal_length(value);
            }
        }
        // Not gated by learnSiteFromClient: that opt-out protects a surveyed site, not optics.
        nlohmann::json fields = nlohmann::json::object();
        for (const auto& [key, value] : updates) {
            fields[key] = value;
        }
        const auto edit = persisted_store_->update_fields(device, "telescope", fields);
        const bool save_failed = edit.changed && !edit.saved;
        if (save_failed) {
            util::log_warning("Telescope " + std::to_string(device_number) +
                              " optics are in use for this session but " + persisted_store_->not_saved_text());
        }
        return call.ok(device_change_message("Device updated successfully", save_failed));
    } catch (const std::exception& e) {
        if (const auto* alpaca = dynamic_cast<const alpacacore::AlpacaException*>(&e)) {
            log_alpaca_exception("Error updating device", *alpaca);
        } else {
            util::log_error("Error updating device: " + log_what(e));
        }
        return call.failure("", e);
    }
}

Response Router::handle_log_level(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);
    try {
        if (request.method() == HttpMethod::GET) {
            return call.ok(make_log_level_payload());
        }

        // POST or PUT: the route table answers any other verb.
        if (request.body().empty()) {
            return call.error(util::ErrorCode::VALUE_NOT_SET, "Missing request body");
        }
        if (call.json_body() == nullptr) {
            return call.error(util::ErrorCode::INVALID_VALUE, "Invalid JSON payload");
        }

        const nlohmann::json* level_node = call.json_field({"level", "Level"});
        if (level_node == nullptr) {
            return call.error(util::ErrorCode::VALUE_NOT_SET, "Request must include a 'level' property");
        }
        if (!level_node->is_string()) {
            return call.error(util::ErrorCode::INVALID_VALUE, "'level' must be a string");
        }
        const std::string requested_level = level_node->get<std::string>();

        auto parsed_level = util::parse_log_level_name(requested_level);
        if (!parsed_level.has_value()) {
            return call.error(util::ErrorCode::INVALID_VALUE, "Unknown log level: " + requested_level);
        }

        try {
            util::change_runtime_log_level(*parsed_level);
        } catch (const std::exception& save_err) {
            // Persistence is best-effort; failure must not block the API.
            util::log_warning(std::string("Failed to persist log level: ") + log_what(save_err));
        }
        util::log_info("Log level set to " + log_level_to_string(*parsed_level));
        return call.ok(make_log_level_payload());
    } catch (const std::exception& e) {
        return call.failure("Failed to update log level: ", e);
    }
}

Response Router::handle_logs(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    // Serve today's on-disk daily file. The in-memory history buffer was
    // removed in favor of the durable per-day files in logging.directory.
    // No file yet is an empty body, not an error.
    const std::string today = util::current_log_filename();
    const std::string log_directory = util::get_log_directory();
    std::string logs;

    if (!log_directory.empty()) {
        const std::filesystem::path path =
            std::filesystem::path(log_directory) / today;
        std::error_code exists_ec;
        if (std::filesystem::exists(path, exists_ec)) {
            try {
                logs = util::read_log_file(today);
            } catch (const std::exception& e) {
                // Real failure (size cap, permission denied, etc.) — surface
                // to the client rather than silently returning an empty body.
                return call.failure("Failed to read log file: ", e);
            }
        }
    }

    std::string format;
    if (request.has_query_param("format")) {
        format = request.get_query_param("format");
        std::transform(format.begin(), format.end(), format.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    }

    if (format == "plain" || format == "text") {
        Response response;
        response.set_content_type("text/plain");
        if (request.has_query_param("download")) {
            response.set_header("Content-Disposition",
                "attachment; filename=\"" + today + "\"");
        }
        response.set_body(logs);
        return response;
    }

    return call.ok(logs);
}


Response Router::handle_log_files_list(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    if (request.method() == HttpMethod::DELETE_) {
        const auto files = util::list_log_files();
        const std::filesystem::path log_directory = util::get_log_directory();
        std::size_t deleted = 0;
        try {
            for (const auto& info : files) {
                try {
                    util::delete_log_file(info.name);
                } catch (const std::exception&) {
                    // A concurrent request may have deleted it between the
                    // snapshot and now; the goal state is reached either way.
                    std::error_code exists_ec;
                    if (log_directory.empty() || std::filesystem::exists(log_directory / info.name, exists_ec)) {
                        throw;
                    }
                }
                ++deleted;
            }
            util::log_info("Deleted " + std::to_string(deleted) + " log file(s)");
            nlohmann::json payload;
            payload["DeletedCount"] = deleted;
            return call.ok(payload);
        } catch (const std::exception& e) {
            // Partial deletion is possible — tell the caller exactly how far
            // it got rather than leaving the outcome ambiguous. Details (which
            // can include errno text) go to the server log, not the response.
            util::log_warning("Delete log files failed: " + log_what(e));
            return call.error(util::ErrorCode::DRIVER_ERROR,
                              "Failed to delete log files (deleted " + std::to_string(deleted) + " of " +
                                  std::to_string(files.size()) +
                                  " before the failure); see the server log for details");
        }
    }

    if (request.has_query_param("download")) {
        // One archive build at a time: each holds the combined text plus its
        // gzip buffer. A concurrent request is refused, never queued.
        std::unique_lock<std::mutex> archive_lock(log_archive_mutex_, std::try_to_lock);
        if (!archive_lock.owns_lock()) {
            return call.error(util::ErrorCode::INVALID_OPERATION,
                              "Log archive build already in progress; retry shortly");
        }
        Response response;
        try {
            auto files = util::list_log_files();
            // Cap the combined archive so a long retention window cannot
            // build an OOM-sized string on a small SBC. Keep the newest
            // files (the relevant ones for debugging) and drop the oldest;
            // the newest file is always included.
            constexpr std::uint64_t kMaxArchiveBytes = 32ull * 1024 * 1024;
            // gzip_compress takes the whole archive in one pass with zlib's
            // 32-bit counts; the cap (plus the headers and the newest file it
            // always keeps, at most kMaxLogFileReadBytes) stays far inside them.
            static_assert(kMaxArchiveBytes < std::numeric_limits<uInt>::max() / 2,
                          "archive cap must fit gzip_compress's single pass");
            std::size_t included = 0;
            std::uint64_t total_bytes = 0;
            for (const auto& info : files) {
                // Budget what read_log_file can actually return: a file over
                // its per-file cap contributes only a short error note, so it
                // must not consume its full on-disk size from the budget and
                // crowd out smaller, readable files.
                const std::uint64_t effective = std::min<std::uint64_t>(info.size, util::kMaxLogFileReadBytes);
                if (included > 0 && total_bytes + effective > kMaxArchiveBytes) {
                    break;
                }
                total_bytes += effective;
                ++included;
            }
            // list_log_files() is newest-first; emit oldest-first so the
            // combined file reads chronologically.
            std::string combined;
            if (included < files.size()) {
                combined += "===== " + std::to_string(files.size() - included) +
                            " older log file(s) omitted: archive capped at " + std::to_string(kMaxArchiveBytes >> 20) +
                            " MiB =====\n\n";
            }
            for (std::size_t i = included; i-- > 0;) {
                const auto& info = files[i];
                combined += "===== " + info.name + " =====\n";
                try {
                    combined += util::read_log_file(info.name);
                } catch (const std::exception& e) {
                    combined += std::string("[unable to read: ") + e.what() + "]\n";
                }
                if (!combined.empty() && combined.back() != '\n') {
                    combined += '\n';
                }
                combined += '\n';
            }
            response.set_content_type("application/gzip");
            response.set_header("Content-Disposition", "attachment; filename=\"alpacabridge-logs.txt.gz\"");
            response.set_body(gzip_compress(combined));
            return response;
        } catch (const std::exception& e) {
            // Not call.failure(): a gzip_compress() throw comes after the
            // Content-Disposition header above, and the error reply has always
            // kept it, so the envelope goes into this response.
            response.set_body(make_error_response(call.client_tx_id(), call.server_tx_id(),
                                                  util::exception_to_error_code(e),
                                                  std::string("Failed to build log archive: ") + e.what()));
            return response;
        }
    }

    // No catch here (#2897): list_log_files() reads the directory with error
    // codes and the reply replaces invalid UTF-8, so no input makes this throw;
    // a failed directory step would reach route()'s internal-error reply.
    nlohmann::json payload;
    payload["Directory"] = util::get_log_directory();
    nlohmann::json files = nlohmann::json::array();
    for (const auto& info : util::list_log_files()) {
        nlohmann::json entry;
        entry["Name"] = info.name;
        entry["Size"] = info.size;
        entry["Modified"] = info.modified_unix;
        files.push_back(std::move(entry));
    }
    payload["Files"] = std::move(files);
    return call.ok(payload);
}

Response Router::handle_log_file_item(const Request& request,
                                      const std::string& filename,
                                      std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    // The route table answers a wrong verb before the name is checked, so the answer does not depend on the
    // name (#2484).
    if (!util::is_valid_log_filename(filename)) {
        return call.error(util::ErrorCode::INVALID_VALUE, "Invalid log file name");
    }

    if (request.method() == HttpMethod::GET) {
        try {
            const std::string contents = util::read_log_file(filename);
            Response response;
            response.set_content_type("text/plain");
            if (request.has_query_param("download")) {
                response.set_header(
                    "Content-Disposition",
                    "attachment; filename=\"" + filename + "\"");
            }
            response.set_body(contents);
            return response;
        } catch (const std::exception& e) {
            // DRIVER_ERROR is the right runtime-failure code here: the
            // endpoint exists (so NOT_IMPLEMENTED would be misleading); the
            // failure is "file missing", "size cap exceeded", or generic I/O.
            return call.failure("Failed to read log file: ", e);
        }
    }

    try {
        util::delete_log_file(filename);
        util::log_info("Deleted log file " + filename);
        nlohmann::json payload;
        payload["Deleted"] = filename;
        return call.ok(payload);
    } catch (const std::exception& e) {
        return call.failure("Failed to delete log file: ", e);
    }
}

Response Router::handle_shutdown(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    std::function<void()> shutdown_callback;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        shutdown_callback = shutdown_callback_;
    }
    if (shutdown_callback) {
        auto response = call.ok(std::string("Shutdown initiated"));

        // Call callback asynchronously (after response is sent). The delay
        // lets the response go out first; the Router owns and joins the thread.
        start_delayed_callback(std::move(shutdown_callback));

        return response;
    } else {
        return call.error(util::ErrorCode::NOT_IMPLEMENTED, "Shutdown callback not configured");
    }
}

// CSRF guard shared by the state-changing management endpoints (PR #198
// follow-up; extended to synctime by issue #298). These endpoints are
// unauthenticated under the trusted-LAN threat model, so a malicious page
// open in a browser on the same LAN could otherwise fire a cross-origin
// request at them. Browsers always attach an Origin header to a cross-origin
// mutating request, so reject any whose Origin host does not match the Host
// the request was addressed to. Non-browser clients (curl, native apps) send
// no Origin and are unaffected, as is the same-origin web portal.
//
// Returns the 403 response to send, or std::nullopt when the request may
// proceed. `what` names the endpoint in the error message.
// The Alpaca convention is that ClientTransactionID echoes what the client
// sent, and clients are allowed to match responses to requests on it; this
// path used to hardcode 0, so the one reply whose explanation a client most
// needs to surface ("your origin was refused") was the one reply it could not
// attribute (issue #384).
std::optional<Response> reject_cross_origin_request(const Request& request, std::uint32_t server_tx_id,
                                                    const char* what) {
    if (request.method() == HttpMethod::GET || !request.has_header("Origin")) {
        return std::nullopt;
    }
    const std::string origin = request.get_header("Origin");
    const std::string host = request.get_header("Host");
    // Strip scheme from Origin, then compare host[:port] exactly.
    const auto scheme_end = origin.find("://");
    const std::string origin_host = scheme_end == std::string::npos ? origin : origin.substr(scheme_end + 3);
    if (!host.empty() && origin_host == host) {
        return std::nullopt;
    }
    AlpacaResponse alpaca_response =
        make_error_response(refused_client_tx_id(request), server_tx_id, util::ErrorCode::INVALID_VALUE,
                            std::string("Cross-origin ") + what + " requests are not allowed");
    Response resp;
    resp.set_content_type("application/json");
    resp.set_status(403, "Forbidden");
    resp.set_body(alpaca_response);
    return resp;
}

Response Router::handle_sync_time(const Request& request, std::uint32_t server_tx_id) {
    // Note: like the restart/shutdown management endpoints, this is
    // intentionally unauthenticated — the web UI is served on the LAN and the
    // threat model assumes a trusted network. Setting the system clock has a
    // wider blast radius than restart/shutdown (an incorrect clock can break
    // TLS validation / log ordering elsewhere on the SBC), so the epoch is
    // sanity-bounded to 2000-2100 UTC below. Deployments on untrusted networks
    // should firewall the management port.
    //
    // open-astro#676: one copy of the 2000..2100 UTC window, shared with the
    // UTCDate client-step path.
    using alpacacore::util::HostClock;
    // #674: a non-zero query ID wins, otherwise echo the body ID.
    const ManagementCall call(request, server_tx_id, ManagementCall::TransactionIdPrecedence::Query);
    const auto* body_json = call.json_body();

    // GET returns the server's current time (epoch seconds) without changing
    // anything — the web UI polls this to display a live server clock and to
    // detect drift against the browser's clock.
    if (request.method() == HttpMethod::GET) {
        const auto now_seconds = static_cast<std::int64_t>(
            std::chrono::duration_cast<std::chrono::seconds>((*current_now_fn())().time_since_epoch()).count());
        // open-astro#670: report a clock POST would refuse to set as an error,
        // not as a Value the UI would render as a year-1970 or year-2100+ time.
        if (now_seconds < HostClock::kMinEpoch || now_seconds > HostClock::kMaxEpoch) {
            return call.error(
                util::ErrorCode::INVALID_OPERATION,
                "Host clock is outside 2000-01-01..2100-01-01 UTC; set the time with POST /management/v1/synctime.");
        }
        return call.ok(now_seconds);
    }

    // POST or PUT sets the clock; the route table answers any other verb.
    // Parse the client's Unix epoch (seconds). Accept either {"Epoch": n} or
    // {"Value": n} for compatibility with the other management endpoints.
    // find_json_value() answers nullptr for a body that is not an object, and an
    // integer always converts, so nothing here throws.
    std::int64_t epoch_seconds = -1;
    if (const auto& json_opt = body_json) {
        if (const auto* val = find_json_value(*json_opt, "Epoch")) {
            if (val->is_number_integer() || val->is_number_unsigned()) {
                epoch_seconds = val->get<std::int64_t>();
            }
        } else if (const auto* val = find_json_value(*json_opt, "Value")) {
            if (val->is_number_integer() || val->is_number_unsigned()) {
                epoch_seconds = val->get<std::int64_t>();
            }
        }
    }

    // Sanity range: 2000-01-01 .. 2100-01-01 UTC. Reject anything outside —
    // a bogus value (or a clock reset) would break Alpaca timestamps worse
    // than not syncing at all.
    if (epoch_seconds < HostClock::kMinEpoch || epoch_seconds > HostClock::kMaxEpoch) {
        return call.error(util::ErrorCode::INVALID_VALUE,
                          "Epoch must be a Unix timestamp in seconds between 2000-01-01 and 2100-01-01 UTC");
    }

    // open-astro#2479: HostClock sets the clock, writes the RTC and marks the
    // host clock trusted (ClockSource, connect-time warning, mount clocks).
    const auto set =
        host_clock_.set_from_operator(std::chrono::system_clock::time_point(std::chrono::seconds(epoch_seconds)));
    if (set.outcome == HostClock::Outcome::Failed) {
        // open-astro#292: HostClock latched the failure, so the connect line
        // stops claiming the clock is about to be corrected.
        return call.error(util::ErrorCode::DRIVER_ERROR, set.error);
    }

    return call.ok(epoch_seconds);
}

util::WifiManager& Router::wifi_manager() {
    std::lock_guard<std::mutex> lock(wifi_manager_init_mutex_);
    if (!wifi_manager_) {
        // Same relative state dir as registered_devices.json — resolves to
        // /var/lib/alpacabridge/config under the packaged service.
        wifi_manager_ = std::make_unique<util::WifiManager>("config");
        wifi_manager_->apply_persisted_country();
    }
    return *wifi_manager_;
}

Response Router::handle_wifi(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id) {
    // Unauthenticated like the other management endpoints (trusted-LAN threat
    // model — see handle_sync_time). Privileged operations are bounded by the
    // polkit rule (NetworkManager actions) and CAP_NET_ADMIN (country only).
    const ManagementCall call(request, server_tx_id);

    const std::string& sub = match.method_name;
    const bool is_get = request.method() == HttpMethod::GET;
    const bool is_put = request.method() == HttpMethod::PUT || request.method() == HttpMethod::POST;
    const bool is_delete = request.method() == HttpMethod::DELETE_;

    auto body_json = [&]() -> nlohmann::json {
        auto parsed = parse_json(request.body());
        if (!parsed || !parsed->is_object()) {
            throw util::WifiError("request body must be a JSON object");
        }
        return *parsed;
    };
    auto fail = [&](int code, const std::string& msg) { return call.error(code, msg); };
    auto get_ssid = [](const nlohmann::json& body) {
        if (const auto* hex = find_json_value(body, "SsidHex")) {
            if (!hex->is_string()) throw util::WifiError("SsidHex (string) is required");
            return util::ssid_from_hex(hex->get<std::string>());
        }
        const auto* ssid = find_json_value(body, "Ssid");
        if (!ssid || !ssid->is_string()) throw util::WifiError("Ssid (string) or SsidHex (string) is required");
        return ssid->get<std::string>();
    };

    try {
        auto& wifi = wifi_manager();
        nlohmann::json value;

        if (sub == "status" && is_get) {
            value = wifi.status();
        } else if (sub == "radio" && is_put) {
            auto body = body_json();
            const auto* v = find_json_value(body, "Enabled");
            if (!v || !v->is_boolean()) throw util::WifiError("Enabled (bool) is required");
            wifi.set_wireless_enabled(v->get<bool>());
            value = nlohmann::json{{"Enabled", v->get<bool>()}};
        } else if (sub == "scan" && is_get) {
            value = wifi.scan();
        } else if (sub == "profiles" && is_get) {
            value = wifi.profiles();
        } else if (sub == "profiles" && is_put) {
            auto body = body_json();
            const auto ssid = get_ssid(body);
            std::string passphrase;
            if (const auto* p = find_json_value(body, "Passphrase"); p && p->is_string()) {
                passphrase = p->get<std::string>();
            }
            bool autoconnect = true;
            if (const auto* a = find_json_value(body, "Autoconnect"); a && a->is_boolean()) {
                autoconnect = a->get<bool>();
            }
            int priority = 0;
            if (const auto* pr = find_json_value(body, "Priority"); pr && pr->is_number_integer()) {
                // Range-check before narrowing: get<int>() wraps 2^32 to 0.
                if (pr->is_number_unsigned() ? !std::in_range<int>(pr->get<std::uint64_t>())
                                             : !std::in_range<int>(pr->get<std::int64_t>())) {
                    throw util::WifiError("Priority must be an int");
                }
                priority = static_cast<int>(pr->get<std::int64_t>());
            }
            value = wifi.save_profile(ssid, passphrase, autoconnect, priority);
        } else if (sub.rfind("profiles/", 0) == 0 && is_delete) {
            wifi.delete_profile(sub.substr(std::string("profiles/").size()));
            value = nlohmann::json{{"Deleted", true}};
        } else if (sub == "connect" && is_put) {
            auto body = body_json();
            const auto* uuid = find_json_value(body, "Uuid");
            if (!uuid || !uuid->is_string()) throw util::WifiError("Uuid (string) is required");
            // The response races the association: if the client reached us
            // over this wifi link it may lose connectivity right after this
            // returns. The web UI warns before calling.
            wifi.connect_profile(uuid->get<std::string>());
            value = nlohmann::json{{"Connecting", true}};
        } else if (sub == "ap" && is_get) {
            value = wifi.get_ap();
        } else if (sub == "ap" && is_put) {
            auto body = body_json();
            const auto ssid = get_ssid(body);
            std::string passphrase;
            if (const auto* p = find_json_value(body, "Passphrase"); p && p->is_string()) {
                passphrase = p->get<std::string>();
            }
            std::string band = "a";
            if (const auto* b = find_json_value(body, "Band"); b && b->is_string()) {
                band = b->get<std::string>();
            }
            std::uint32_t channel = 0;
            if (const auto* c = find_json_value(body, "Channel"); c && c->is_number_unsigned()) {
                if (!std::in_range<std::uint32_t>(c->get<std::uint64_t>())) {
                    throw util::WifiError("Channel must be a uint32");
                }
                channel = static_cast<std::uint32_t>(c->get<std::uint64_t>());
            }
            bool enabled = true;
            if (const auto* e = find_json_value(body, "Enabled"); e && e->is_boolean()) {
                enabled = e->get<bool>();
            }
            std::optional<bool> autoconnect;  // left out: as Enabled
            if (const auto* a = find_json_value(body, "Autoconnect"); a && a->is_boolean()) {
                autoconnect = a->get<bool>();
            }
            value = wifi.set_ap(ssid, passphrase, band, channel, enabled, autoconnect);
        } else if (sub == "adapter" && is_put) {
            // Issue #856: the client adapter preference, a permanent MAC or "" to
            // clear. The manager validates the form before it touches the bus; the
            // length cap bounds the string first (decision 0007 rule 4).
            auto body = body_json();
            const auto* mac = find_json_value(body, "Mac");
            if (!mac || !mac->is_string()) throw util::WifiError("Mac (string) is required");
            if (mac->get_ref<const std::string&>().size() > 17) {
                throw util::WifiError("Mac must be six hex pairs separated by ':' (or empty to clear)");
            }
            value = wifi.set_client_adapter(mac->get<std::string>());
        } else if (sub == "country" && is_get) {
            value = wifi.get_country();
        } else if (sub == "country" && is_put) {
            auto body = body_json();
            const auto* cc = find_json_value(body, "Alpha2");
            if (!cc || !cc->is_string()) throw util::WifiError("Alpha2 (string) is required");
            wifi.set_country(cc->get<std::string>());
            value = nlohmann::json{{"Alpha2", cc->get<std::string>()}};
        } else {
            return fail(util::ErrorCode::INVALID_VALUE, "Unknown wifi endpoint or method: " + sub);
        }

        return call.ok(value);
    } catch (const util::WifiError& e) {
        return fail(util::ErrorCode::DRIVER_ERROR, std::string("WiFi: ") + e.what());
    } catch (const std::exception& e) {
        return fail(util::ErrorCode::DRIVER_ERROR, std::string("WiFi (internal): ") + e.what());
    }
}

void Router::set_software_update_manager(std::unique_ptr<util::SoftwareUpdateManager> manager) {
    software_update_ = std::move(manager);
}

namespace {

std::optional<RigBusy> rig_busy_now() {
    return rig_busy(alpacacore::management::DeviceRegistry::instance().get_all_devices());
}

// What the rig is busy with now, for the update status and right before an install (docs/software-update.md).
std::optional<std::string> rig_busy_text() {
    const auto busy = rig_busy_now();
    return busy ? std::optional<std::string>(busy->text()) : std::nullopt;
}

// The same for the suite install, with the code that a client has its own words for (docs/suite-install.md).
std::optional<util::SuiteBlock> suite_rig_check() {
    const auto busy = rig_busy_now();
    if (!busy) return std::nullopt;
    return util::SuiteBlock{busy->activity == RigBusy::Activity::Tracking ? "tracking" : "busy", busy->text()};
}

// One program that installs packages at a time.
constexpr const char* kTailscaleAtWork = "Remote access is being turned on; try again when it has finished";

}  // namespace

void Router::set_tailscale_manager(std::unique_ptr<util::TailscaleManager> manager) { tailscale_ = std::move(manager); }

Response Router::handle_tailscale(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id) {
    // Unauthenticated like handle_software_update() (decision 0007): whoever reaches this server may link the board,
    // and take a link away. No field of the request is read, and the unit comes from a fixed table.
    const ManagementCall call(request, server_tx_id);
    if (!tailscale_) return call.error(util::ErrorCode::NOT_IMPLEMENTED, "Remote access not configured");

    const std::string& sub = match.method_name;
    try {
        // The route table has refused every other verb of these four.
        if (sub == "status") return call.ok(tailscale_->status(request.remote_address()));
        const auto* action = std::find(util::kTailscaleActions.begin(), util::kTailscaleActions.end(), sub);
        if (action == util::kTailscaleActions.end()) {
            return call.error(util::ErrorCode::INVALID_VALUE, "Unknown tailscale endpoint: " + sub);
        }
        const bool update_running =
            (suite_install_ && suite_install_->running()) || (software_update_ && software_update_->running());
        return call.ok(tailscale_->perform(static_cast<util::TailscaleAction>(action - util::kTailscaleActions.begin()),
                                           update_running, request.remote_address()));
    } catch (const util::SoftwareUpdateError& e) {
        return call.error(e.alpaca_error(), e.what());
    } catch (const std::exception& e) {
        return call.error(util::ErrorCode::DRIVER_ERROR, std::string("Remote access (internal): ") + e.what());
    }
}

void Router::set_suite_install_manager(std::unique_ptr<util::SuiteInstallManager> manager) {
    suite_install_ = std::move(manager);
}

Response Router::handle_suite_install(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id) {
    // Unauthenticated like handle_software_update(), and bounded the same way: no field of the request is read, the
    // helper unit installs fixed packages from the host's own signed apt sources, and the polkit rule lets the
    // service user start that unit and nothing else of it.
    const ManagementCall call(request, server_tx_id);
    if (!suite_install_) return call.error(util::ErrorCode::NOT_IMPLEMENTED, "Suite install not configured");

    const std::string& sub = match.method_name;
    try {
        // The route table has refused every other verb of these three.
        if (sub == "status") return call.ok(suite_install_->status(suite_rig_check));
        if (sub == "check") return call.ok(suite_install_->check(suite_rig_check));
        if (sub == "install") {
            if (tailscale_ && tailscale_->turning_on()) {
                return call.error(util::ErrorCode::INVALID_OPERATION, kTailscaleAtWork);
            }
            return call.ok(suite_install_->install(suite_rig_check));
        }
        return call.error(util::ErrorCode::INVALID_VALUE, "Unknown suite endpoint: " + sub);
    } catch (const util::SoftwareUpdateError& e) {
        return call.error(e.alpaca_error(), e.what());
    } catch (const std::exception& e) {
        return call.error(util::ErrorCode::DRIVER_ERROR, std::string("Suite install (internal): ") + e.what());
    }
}

Response Router::handle_software_update(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id) {
    // Unauthenticated like every other management endpoint (trusted-LAN
    // threat model, see handle_sync_time). What a caller can make happen is
    // bounded outside this process: the helper unit installs one fixed
    // package from the host's own signed apt sources, and the polkit rule
    // lets the service user start seven units and nothing else: the update
    // unit, the two channel instances, the suite unit and the three remote
    // access instances. The channel route takes no request
    // text into a unit name (a two-entry table picks it). The check is
    // read-only.
    const ManagementCall call(request, server_tx_id);

    auto fail = [&](std::int32_t code, const std::string& msg) { return call.error(code, msg); };

    if (!software_update_) {
        return fail(util::ErrorCode::NOT_IMPLEMENTED, "Software update not configured");
    }

    const std::string& sub = match.method_name;
    const bool is_get = request.method() == HttpMethod::GET;
    const bool is_put = request.method() == HttpMethod::PUT || request.method() == HttpMethod::POST;

    try {
        // One root helper at a time: apt would keep the second waiting and then fail it.
        if ((sub == "install" || sub == "channel") && is_put && suite_install_ && suite_install_->running()) {
            return fail(util::ErrorCode::INVALID_OPERATION, "Ara is being installed; try again when it has finished");
        }
        if ((sub == "install" || sub == "channel") && is_put && tailscale_ && tailscale_->turning_on()) {
            return fail(util::ErrorCode::INVALID_OPERATION, kTailscaleAtWork);
        }
        nlohmann::json value;
        if (sub == "status" && is_get) {
            value = software_update_->status();
        } else if (sub == "check" && is_put) {
            value = software_update_->check();
        } else if (sub == "install" && is_put) {
            value = software_update_->install(rig_busy_text);
        } else if (sub == "channel" && is_put) {
            // Body {"Channel":"stable"|"beta"}; anything else is refused
            // before the manager is reached. The unit started is picked from
            // the manager's two-entry table, never built from this text, and
            // the text is not echoed.
            const nlohmann::json body = parse_json(request.body()).value_or(nlohmann::json());
            std::optional<util::UpdateChannel> channel;
            if (body.is_object() && body.contains("Channel") && body["Channel"].is_string()) {
                channel = util::parse_channel(body["Channel"].get<std::string>());
            }
            if (!channel) {
                auto bad = fail(util::ErrorCode::INVALID_VALUE, "Channel must be \"stable\" or \"beta\"");
                bad.set_status(400, "Bad Request");
                return bad;
            }
            value = software_update_->set_channel(*channel);
        } else {
            return fail(util::ErrorCode::INVALID_VALUE, "Unknown update endpoint or method: " + sub);
        }
        const auto busy = rig_busy_text();
        value["RigBusy"] = busy ? nlohmann::json(*busy) : nlohmann::json(nullptr);
        return call.ok(value);
    } catch (const util::SoftwareUpdateError& e) {
        return fail(e.alpaca_error(), e.what());
    } catch (const std::exception& e) {
        return fail(util::ErrorCode::DRIVER_ERROR, std::string("Software update (internal): ") + e.what());
    }
}

Response Router::handle_restart(const Request& request, std::uint32_t server_tx_id) {
    const ManagementCall call(request, server_tx_id);

    std::function<void()> restart_callback;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        restart_callback = restart_callback_;
    }
    if (restart_callback) {
        auto response = call.ok(std::string("Restart initiated"));

        start_delayed_callback(std::move(restart_callback));

        return response;
    }

    return call.error(util::ErrorCode::NOT_IMPLEMENTED, "Restart callback not configured");
}

namespace {
// The subject of the WARN the two helpers below log: "Persisted skywatcher
// telescope 1". Kept in one place so the two lines read alike in the log.
std::string persisted_device_subject(const std::string& vendor, const std::string& device_type, int device_number) {
    return "Persisted " + vendor + " " + device_type + " " + std::to_string(device_number);
}

// The vendor as the deleted arm texts spelled it: Schema::vendor_label when the
// descriptor sets one ("Player One"), else the first word of its display name
// ("Astroasis Oasis Focuser" -> "Astroasis").
std::string vendor_label(const alpacacore::catalog::DescriptorView& view) {
    if (!view.vendor_label.empty()) return std::string(view.vendor_label);
    const std::string name(view.display_name);
    const auto space = name.find(' ');
    return space == std::string::npos ? name : name.substr(0, space);
}

// #508 item 2: connectionType is compared in lower case everywhere, so the
// config is folded once on the way into registration and into the stored entry
// (catalog::fold_connection_type_value). An unknown value stays unknown.
nlohmann::json with_folded_connection_type(const nlohmann::json& config) {
    if (!config.is_object()) return config;
    auto it = config.find("connectionType");
    if (it == config.end() || !it->is_string()) return config;
    nlohmann::json folded = config;
    folded["connectionType"] = alpacacore::catalog::fold_connection_type_value(it->get<std::string>());
    return folded;
}
}  // namespace

bool Router::register_device_from_config(const nlohmann::json& raw_config, std::string& error_message,
                                         ConfigSource source, nlohmann::json* learned_config, std::string* warning,
                                         const nlohmann::json* replaces) {
    const nlohmann::json config = with_folded_connection_type(raw_config);
    std::string device_type_str = catalog_json::get_string(config, "deviceType");
    std::string vendor = catalog_json::get_string(config, "vendor");
    int device_number = catalog_json::get_int(config, "deviceNumber", -1);

    if (device_type_str.empty() || vendor.empty() || device_number < 0) {
        error_message = "Missing required fields: deviceType, vendor, and deviceNumber";
        return false;
    }

    auto& registry = alpacacore::management::DeviceRegistry::instance();

    // open-astro#664: the catalog is consulted before the not-supported answer below. A
    // device_type_str the catalog doesn't recognise (string_to_device_type()
    // throws) just skips the consult -- the final "not yet
    // supported" message still answers, unchanged. Only that lookup is
    // guarded: an AlpacaException out of config_from_json below must
    // propagate like a catalog_json::get_string() failure does today, not be swallowed here.
    std::optional<alpacacore::DeviceType> device_type_key;
    try {
        device_type_key = string_to_device_type(device_type_str);
    } catch (const std::exception& ex) {
        // Unknown device_type_str: answer not supported.
        util::log_debug("register_device_from_config: device type \"" + util::escape_for_log(device_type_str) +
                        "\" is not catalog-recognized (" + log_what(ex) + "); the device is answered as not supported");
    }
    if (device_type_key) {
        const alpacacore::catalog::DeviceKey key{vendor, *device_type_key};
        if (auto view = catalog_.describe(key)) {
            nlohmann::json prepared =
                with_object_record_entries(without_unknown_alignment_mode(config, view->fields), view->fields);
            if (view->forget_dropped_selectors && source == ConfigSource::Persisted) {
                for (const std::string& dropped : drop_unreadable_selectors(prepared, view->fields)) {
                    util::log_warning(persisted_device_subject(vendor, device_type_str, device_number) +
                                      " has invalid '" + dropped + "' (expected an integer); dropping it");
                    if (learned_config != nullptr) (*learned_config)[dropped] = nullptr;
                }
            }
            const auto origin =
                source == ConfigSource::Api ? alpacacore::catalog::Source::Api : alpacacore::catalog::Source::Persisted;
            const auto [result, corrections] = catalog_json::normalize_entry(catalog_, *view, prepared, origin);
            if (source == ConfigSource::Api) {
                if (result.rejection) {
                    error_message = *result.rejection;
                    return false;
                }
            } else {
                // A descriptor may disable a damaged selector instead of falling back to a usable default.
                const bool repairs =
                    std::ranges::any_of(view->fields, [](const auto& field) { return field.repair_saved != nullptr; });
                for (const auto& warning : result.warnings) {
                    util::log_warning(persisted_device_subject(vendor, device_type_str, device_number) +
                                      " config normalized: " + warning +
                                      (repairs ? ". Check the saved setting before connecting."
                                               : ". The saved value is not used: the field falls back to its default, "
                                                 "or stays unset if it has none.") +
                                      " Registered so it stays listed and editable in the web UI.");
                }
                if (learned_config != nullptr) {
                    // #508 item 5: a saved site coordinate that the descriptor declares and
                    // normalize() dropped as out of range is forgotten in the stored entry
                    // too, so the entry holds what the driver uses and the next save does not
                    // write it back. A coordinate the descriptor does not declare is never in
                    // `normalized`, so it is left alone.
                    const auto normalized = catalog_json::json_from_config(result.config);
                    for (const auto& [field, value] : corrections.items()) (*learned_config)[field] = value;
                    for (const char* key : {"siteLatitude", "siteLongitude"}) {
                        const auto original = config.find(key);
                        const bool declared =
                            std::any_of(view->fields.begin(), view->fields.end(),
                                        [key](const auto& field) { return std::string_view{field.key} == key; });
                        if (declared && original != config.end() && original->is_number() &&
                            normalized.find(key) == normalized.end()) {
                            (*learned_config)[key] = nullptr;
                        }
                    }
                }
                if (view->forget_dropped_selectors && learned_config != nullptr) {
                    const auto normalized = catalog_json::json_from_config(result.config);
                    for (const auto& field : view->fields) {
                        if (field.role != alpacacore::catalog::Role::EnumerationIndex &&
                            field.role != alpacacore::catalog::Role::DeviceId) {
                            continue;
                        }
                        const auto original = config.find(field.key);
                        if (original != config.end() && !original->is_null() &&
                            normalized.find(field.key) == normalized.end()) {
                            (*learned_config)[field.key] = nullptr;
                        }
                    }
                }
            }
            if (!view->available) {
                error_message = vendor_label(*view) + " support not enabled. Rebuild with -D" +
                                std::string(view->build_option) + "=ON";
                return false;
            }
            // A factory with a bind hook sees the other stored entries of its key
            // (read from a snapshot, so no store lock is held when the hook runs: it may
            // enumerate the SDK) and may hand learned config back. Any other factory
            // gets no peers and learns nothing.
            std::vector<alpacacore::catalog::PeerEntry> peers;
            std::optional<int> replaces_device_number;
            if (catalog_.has_bind(key)) {
                const std::string wanted_type = to_lower_copy(device_type_str);
                // A connect can learn fields between the edit's snapshot and this one. Match the held slot.
                const auto replaced_key = replaces ? persisted_key(*replaces) : std::nullopt;
                for (const auto& other : persisted_store_->snapshot()) {
                    const auto other_key = persisted_key(other);
                    if (replaced_key &&
                        PersistedConfigStore::matches(other, replaced_key->device_type, replaced_key->device_number)) {
                        if (other_key && other_key->device_type == wanted_type) {
                            replaces_device_number = other_key->device_number;
                        }
                        continue;
                    }
                    if (!other_key || other_key->vendor != vendor || other_key->device_type != wanted_type) {
                        continue;
                    }
                    const std::string subject =
                        persisted_device_subject(vendor, device_type_str, other_key->device_number);
                    try {
                        nlohmann::json neighbour = with_object_record_entries(other, view->fields);
                        if (view->forget_dropped_selectors) drop_unreadable_selectors(neighbour, view->fields);
                        // A hand-edited neighbour with a wrong-typed field stays a peer without
                        // that field, so its other identity fields (a uniqueId) are still claimed.
                        for (const auto& f : view->fields) {
                            const auto it = neighbour.find(f.key);
                            if (it == neighbour.end()) continue;
                            nlohmann::json single = nlohmann::json::object();
                            single[f.key] = *it;
                            try {
                                (void)catalog_json::config_from_json(single, view->fields);
                            } catch (const std::exception& ex) {
                                util::log_debug("register_device_from_config: ignoring field " + std::string(f.key) +
                                                " of a stored " + subject + " as a peer (" + log_what(ex) + ")");
                                neighbour.erase(f.key);
                            }
                        }
                        peers.push_back(
                            {other_key->device_number, catalog_json::config_from_json(neighbour, view->fields)});
                    } catch (const std::exception& ex) {
                        util::log_debug("register_device_from_config: ignoring a stored " + subject + " as a peer (" +
                                        log_what(ex) + ")");
                    }
                }
            }
            // Decision 0018: the configured device's stored ID is its UniqueID.
            std::string unique_id = stored_unique_id(config);
            const bool new_unique_id = unique_id.empty();
            if (new_unique_id) unique_id = alpacacore::util::generate_unique_id();
            // The driver, and its config: its entry, with all that is learned.
            struct Registered {
                std::weak_ptr<const alpacacore::AlpacaDriver> driver;
                nlohmann::json config;
            };
            const auto registered = std::make_shared<Registered>();
            registered->config = prepared;
            auto bound = catalog_.bind(
                key, result.config, device_number,
                {source == ConfigSource::Api ? alpacacore::catalog::Source::Api
                                             : alpacacore::catalog::Source::Persisted,
                 peers,
                 [sink = learned_sink_, registered](const alpacacore::catalog::DeviceConfig& learned_at_connect) {
                     const nlohmann::json learned = catalog_json::json_from_config(learned_at_connect);
                     std::lock_guard<std::mutex> lock(sink->mutex);
                     // A failed disk write still commits the in-memory entry. Keep its snapshot for retries.
                     const auto previous = registered->config;
                     merge_learned(registered->config, learned);
                     if (sink->router != nullptr) {
                         sink->router->store_learned_config(registered->driver, previous, learned);
                     }
                 },
                 // Decision 0023 rule 4: the listener binds the wildcard of both families, so every local and
                 // loopback address on this port is this server.
                 [port = listen_port_]() -> std::vector<alpacacore::catalog::ListenAddress> {
                     const int listening = port->load(std::memory_order_acquire);
                     if (listening == 0) return {};
                     return {{"0.0.0.0", listening}, {"::", listening}};
                 },
                 replaces_device_number});
            if (bound.rejection) {
                error_message = *bound.rejection;
                return false;
            }
            if (learned_config != nullptr) {
                const nlohmann::json learned = catalog_json::json_from_config(bound.learned);
                for (const auto& [field, value] : learned.items()) {
                    (*learned_config)[field] = value;
                }
                for (const auto& field : bound.erased) {
                    (*learned_config)[field] = nullptr;
                }
            }
            if (new_unique_id && learned_config != nullptr) (*learned_config)["uniqueId"] = unique_id;
            // Before the driver is registered, so before a connect or a client uses it.
            if (learned_config != nullptr) merge_learned(registered->config, *learned_config);
            std::shared_ptr<alpacacore::AlpacaDriver> driver = std::move(bound.driver);
            driver->assign_unique_id(unique_id);
            registered->driver = driver;
            persisted_store_->set_driver(driver, unique_id);
            if (registry.register_device(std::move(driver))) {
                util::log_info("Registered " + vendor_label(*view) + " " + device_type_str);
                std::string joined;
                for (const auto& text : bound.warnings) joined += (joined.empty() ? "" : " ") + text;
                set_registration_warning(*device_type_key, device_number, joined);
                if (warning != nullptr) *warning = std::move(joined);
                return true;
            }
            error_message = "Failed to register device. Device may already exist.";
            return false;
        }
    }

    error_message = "Vendor/device type combination not yet supported: " + vendor + "/" + device_type_str;
    return false;
}

namespace {
// open-astro#664: the catalog-driven half of Router::sanitize_device_config()
// below. Every declared, non-secret, present-and-non-null field survives;
// undeclared keys drop. A RecordList recurses element-wise so a nested
// secret (or undeclared nested key) drops too; type checking a value is
// DeviceCatalog::normalize's job, not this function's, so a RecordList field
// holding something other than an array is copied through unexamined.
// `out` comes in as an empty object, by value (see escape_yaml_into).
nlohmann::json sanitize_fields_into(nlohmann::json out, const nlohmann::json& config,
                                    std::span<const alpacacore::catalog::FieldRef> fields) {
    for (const auto& f : fields) {
        if (f.role == alpacacore::catalog::Role::Secret) continue;
        const auto it = config.find(f.key);
        if (it == config.end() || it->is_null()) continue;
        if (f.kind == alpacacore::catalog::FieldRef::Kind::RecordList && it->is_array()) {
            nlohmann::json records = nlohmann::json::array();
            for (const auto& elem : *it) {
                records.push_back(
                    elem.is_object() ? sanitize_fields_into(nlohmann::json::object(), elem, f.record_fields) : elem);
            }
            out[f.key] = std::move(records);
        } else {
            out[f.key] = *it;
        }
    }
    return out;
}

nlohmann::json sanitize_fields_json(const nlohmann::json& config,
                                    std::span<const alpacacore::catalog::FieldRef> fields) {
    return sanitize_fields_into(nlohmann::json::object(), config, fields);
}
}  // namespace

nlohmann::json Router::sanitize_device_config(const nlohmann::json& raw_config) const {
    const nlohmann::json config = with_folded_connection_type(raw_config);
    nlohmann::json sanitized = nlohmann::json::object();

    auto copy_if_present = [&](const char* key) {
        if (catalog_json::has_value(config, key)) {
            sanitized[key] = config.at(key);
        }
    };

    copy_if_present("vendor");
    copy_if_present("deviceType");
    copy_if_present("deviceNumber");

    std::string vendor = catalog_json::get_string(config, "vendor");
    std::string device_type = catalog_json::get_string(config, "deviceType");

    // open-astro#664: a vendor/type is sanitized from its catalog descriptor's own
    // field list (every vendor is one now). The vendor-agnostic keys at the end are
    // kept for any config, as they were through the deleted arms.
    try {
        const alpacacore::catalog::DeviceKey key{vendor, string_to_device_type(device_type)};
        if (auto view = catalog_.describe(key)) {
            const auto extra = sanitize_fields_json(without_unknown_alignment_mode(config, view->fields), view->fields);
            for (const auto& [k, v] : extra.items()) {
                sanitized[k] = v;
            }
        }
    } catch (const std::exception& ex) {
        // Unknown device_type: only the vendor-agnostic keys below are kept.
        util::log_debug("sanitize_device_config: device type \"" + util::escape_for_log(device_type) +
                        "\" is not catalog-recognized (" + log_what(ex) + "); only the vendor-agnostic keys are kept");
    }

    copy_if_present("responseTimeoutMs");
    copy_if_present("apertureDiameter");
    copy_if_present("focalLength");
    copy_if_present("siteLatitude");
    copy_if_present("siteLongitude");
    copy_if_present("siteElevation");
    copy_if_present("learnSiteFromClient");  // open-astro#444
    copy_if_present("syncTimeOnConnect");
    // Decision 0018: the server-owned stored ID, for every device type.
    if (const std::string unique_id = stored_unique_id(config); !unique_id.empty()) {
        sanitized["uniqueId"] = unique_id;
    }

    return sanitized;
}

std::vector<std::string> Router::field_keys(const nlohmann::json& config, alpacacore::catalog::Role role) const {
    // An unknown device type declares no field; the registration names the problem. Only the type lookup is
    // guarded, as in register_device_from_config().
    const std::string device_type_str = catalog_json::get_string(config, "deviceType");
    std::optional<alpacacore::DeviceType> device_type;
    try {
        device_type = string_to_device_type(device_type_str);
    } catch (const std::exception& ex) {
        util::log_debug("field_keys: device type \"" + util::escape_for_log(device_type_str) +
                        "\" is not catalog-recognized (" + log_what(ex) + "); it declares no field");
    }
    std::vector<std::string> keys;
    if (!device_type) return keys;
    const alpacacore::catalog::DeviceKey key{catalog_json::get_string(config, "vendor"), *device_type};
    if (auto view = catalog_.describe(key)) {
        for (const auto& f : view->fields) {
            if (f.role == role) keys.emplace_back(f.key);
        }
    }
    return keys;
}

void Router::fill_stored_secrets(nlohmann::json& config) const {
    const std::vector<std::string> keys = field_keys(config, alpacacore::catalog::Role::Secret);
    if (keys.empty()) return;
    const nlohmann::json stored =
        secret_store_->get(stored_unique_id(config), catalog_json::get_string(config, "deviceType"),
                           catalog_json::get_int(config, "deviceNumber", -1));
    for (const std::string& key : keys) {
        const auto sent = config.find(key);
        if (sent != config.end() && sent->is_string() && !sent->get<std::string>().empty()) continue;
        if (const auto kept = stored.find(key); kept != stored.end()) {
            config[key] = *kept;
        } else if (sent != config.end() && sent->is_string()) {
            config.erase(key);  // empty, and nothing stored: as if not sent, so a required key is named as missing
        }
    }
}

nlohmann::json Router::with_masked_passwords(nlohmann::json config) const {
    for (const std::string& key : field_keys(config, alpacacore::catalog::Role::Url)) {
        const auto url = config.find(key);
        if (url != config.end() && url->is_string()) *url = util::mask_url_password(url->get<std::string>());
    }
    return config;
}

std::string Router::fill_stored_url_passwords(nlohmann::json& config) const {
    const std::string unique_id = stored_unique_id(config);
    for (const std::string& key : field_keys(config, alpacacore::catalog::Role::Url)) {
        const auto sent = config.find(key);
        if (sent == config.end() || !sent->is_string()) continue;
        const std::string url = sent->get<std::string>();
        if (!util::has_masked_url_password(url)) continue;
        std::optional<std::string> filled;
        for (const auto& entry : persisted_store_->snapshot()) {
            const auto stored = entry.find(key);
            if (stored_unique_id(entry) == unique_id && stored != entry.end() && stored->is_string()) {
                filled = util::with_stored_url_password(url, stored->get<std::string>());
            }
        }
        if (!filled) return key;
        *sent = *filled;
    }
    return {};
}

bool Router::store_secrets(const nlohmann::json& config) {
    nlohmann::json secrets = nlohmann::json::object();
    for (const std::string& key : field_keys(config, alpacacore::catalog::Role::Secret)) {
        const auto value = config.find(key);
        if (value != config.end() && value->is_string() && !value->get<std::string>().empty()) secrets[key] = *value;
    }
    const auto number = config.find("deviceNumber");
    if (secrets.empty() || number == config.end() || !number->is_number_integer()) return true;
    return secret_store_->put(stored_unique_id(config), catalog_json::get_string(config, "deviceType"),
                              number->get<int>(), secrets);
}

void Router::persist_client_site(const std::shared_ptr<const alpacacore::AlpacaDriver>& device, const char* key,
                                 double value) {
    // A NaN passes every driver's range check (both comparisons are false)
    // and parses, so the setter takes it for the session; nlohmann dumps a
    // non-finite double as null, which the next start reads as "absent" and
    // the driver then refuses to connect. The surveyed value stays on disk.
    // The ioptron schema's normalize applies the same rule on the config path.
    if (!std::isfinite(value)) {
        return;
    }
    // Only the telescope routes call this, with the telescope they dispatched to.
    const int device_number = device->get_device_number();
    // Typed reads (persisted_key), never value(): a malformed neighbour in
    // the list is simply not a match. The store saves a change, outside its
    // list lock; the file I/O is on a PUT setter, not on a getter or
    // DeviceState, so a polling client never waits on it (the lock-free
    // get_connected() rule in alpaca-http-conformance.instructions.md is
    // unaffected); it runs once per changed value.
    nlohmann::json fields = nlohmann::json::object();
    fields[key] = value;
    // The opt-out: an operator with a surveyed pier position does not
    // want a phone's GPS, good to perhaps 5 m, overwriting it. Default
    // on, because the value the mount is using RIGHT NOW is the one
    // the client set, and a restart should start from the same site
    // the last session ended on rather than an older one.
    // Typed, not value(): a hand-edited file can carry "false" or 0
    // here, and nlohmann's value() throws on that, which would turn
    // every site PUT into an error. Only a boolean false is the
    // opt-out; the API path refuses any other type at registration.
    const auto declined = [](const nlohmann::json& entry) {
        const auto flag = entry.find("learnSiteFromClient");
        return flag != entry.end() && flag->is_boolean() && !flag->get<bool>();
    };
    // An unchanged value is not re-saved: most clients re-send their site on every connect.
    // By the driver: since the setter ran, an edit can give this telescope another number and ID, and another
    // telescope can take the old ones.
    const auto edit = persisted_store_->update_fields(
        device, "telescope", fields, [declined](const nlohmann::json& entry) { return !declined(entry); });
    if (edit.entry && declined(*edit.entry)) {
        util::log_debug("Telescope " + std::to_string(device_number) + ": client " + key +
                        " not persisted (learnSiteFromClient is false)");
        return;
    }
    if (!edit.changed || !edit.entry) {
        return;  // no persisted entry (a device registered for this process only), or same value
    }
    std::ostringstream msg;
    msg << "Telescope " << device_number << " (" << catalog_json::get_string(*edit.entry, "vendor") << "): client "
        << key << " = " << std::fixed << std::setprecision(6) << value;
    if (edit.saved) {
        util::log_info(msg.str() + " persisted to " + persisted_store_->file().generic_string());
    } else {
        // The entry in memory holds the value (the driver is using it), so
        // the same value re-sent takes the unchanged skip; say plainly that
        // the file does not have it rather than claiming it was persisted.
        util::log_warning(msg.str() + " is in use for this session but " + persisted_store_->not_saved_text());
    }
}

void Router::load_persisted_devices() {
    // The store reads the file and keeps the list; the loaded devices register
    // afterwards, with no store lock held, since driver-registry calls may
    // block on hardware. The constructor's call is this store's first load.
    PersistedConfigStore::LoadResult loaded =
        persisted_store_->load([this](const nlohmann::json& entry) { return sanitize_device_config(entry); });
    secret_store_->load();
    // Decision 0021: once per start, whatever the file holds, so the boot ID
    // is recorded even before the first device is configured.
    const bool new_boot = alpacacore::util::PowerPortStateStore::begin_server_start();
    if (!loaded.parsed) {
        return;
    }
    const std::set<std::string>& live_unique_ids = loaded.live_unique_ids;
    // Entries this start gives their first GUID (the upgrade, or a hand-edited
    // file): only their drivers adopt state saved under a driver-built ID.
    const std::set<std::string>& first_unique_ids = loaded.first_unique_ids;
    // A removed rotator's offset goes here, not at removal: the web UI's edit
    // removes and re-adds the entry with the same stored ID (decisions 0008, 0018).
    if (const std::size_t pruned = alpacacore::util::RotatorSyncOffsetStore::prune_unknown_unique_ids(live_unique_ids);
        pruned > 0) {
        util::log_info("Removed " + std::to_string(pruned) + " sync offset(s) of rotators no longer configured");
    }
    // Issue #3195: a removal deletes a device's secrets, but an edit's removal (keepSecrets) keeps them for the add;
    // an edit that never added the device again leaves them here.
    if (const std::size_t pruned = secret_store_->prune(live_unique_ids); pruned > 0) {
        util::log_info("Removed the secrets of " + std::to_string(pruned) + " device(s) no longer configured");
    }
    if (const std::size_t pruned = alpacacore::util::PowerPortStateStore::prune_unknown_unique_ids(live_unique_ids);
        pruned > 0) {
        util::log_info("Removed " + std::to_string(pruned) +
                       " saved power port state(s) of devices no longer configured");
    }

    for (const auto& entry : loaded.entries) {
        const char* failure = "Failed to load persisted device: ";
        std::string error_message;
        try {
            nlohmann::json learned_config = nlohmann::json::object();
            nlohmann::json with_secrets = entry;  // the stored entry holds none (decision 0004 rule 5)
            fill_stored_secrets(with_secrets);
            if (!register_device_from_config(with_secrets, error_message, ConfigSource::Persisted, &learned_config)) {
                // The message can quote the saved vendor / deviceType; the file is
                // outside the server's control, so escape it (no cut: the whole
                // message is the diagnosis).
                util::log_warning("Skipping persisted device: " +
                                  util::escape_for_log(error_message, error_message.size()));
            } else if (!learned_config.empty()) {
                // What the registration returned for the entry (a new UniqueID, a
                // cleared duplicate ZWO serial) goes back into the stored entry.
                if (const auto key = persisted_key(entry)) {  // a registered entry has one
                    failure = "Device registered but learned configuration was not saved: ";
                    store_learned_config(alpacacore::management::DeviceRegistry::instance().get_device(
                                             string_to_device_type(key->device_type), key->device_number),
                                         entry, learned_config);
                }
            }
        } catch (const std::exception& e) {
            util::log_error(failure + log_what(e));
        }
    }

    // Decision 0018: state a driver saved under its own ID moves to the GUID
    // here, once, for the devices that held their number before this start. A
    // device configured later keeps a GUID from the start and never adopts, so
    // it cannot inherit what a removed device saved under the same number.
    if (!first_unique_ids.empty()) {
        for (const auto& device : alpacacore::management::DeviceRegistry::instance().get_all_devices()) {
            if (first_unique_ids.count(device->get_unique_id()) == 0) {
                continue;
            }
            try {
                device->adopt_legacy_state();
            } catch (const std::exception& e) {
                util::log_warning("Could not move the saved state of " + device->get_unique_id() + ": " + log_what(e));
            }
        }
    }

    // Decision 0021: power ports take their power-on state here, once per start.
    // Never at connect and never for a device added or edited later, so neither
    // a client reconnecting nor a config edit changes a live output.
    for (const auto& device : alpacacore::management::DeviceRegistry::instance().get_all_devices()) {
        try {
            device->apply_power_on_state(new_boot);
        } catch (const std::exception& e) {
            util::log_warning("Could not apply the power-on state of " + device->get_unique_id() + ": " + log_what(e));
        }
    }
}

}  // namespace alpacahttp
