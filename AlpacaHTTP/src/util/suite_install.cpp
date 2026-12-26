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

#include "alpacahttp/suite_install.h"

#include <alpacacore/util/http_client.h>

#include <algorithm>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <istream>
#include <limits>
#include <sstream>
#include <system_error>
#include <utility>

#include "alpacahttp/util/error_mapping.h"
#include "alpacahttp/util/logging_adapter.h"

namespace alpacahttp::util {

namespace {

// The helper's marker lines (debian/alpacabridge-suite-install).
constexpr std::string_view kStartedTag = "=== AlpacaBridge suite install started ";
constexpr std::string_view kStepTag = "=== STEP: ";
constexpr std::string_view kPutBackTag = "=== PUT BACK: ";
constexpr std::string_view kSuccessTag = "=== RESULT: success ";
constexpr std::string_view kFailureTag = "=== RESULT: failure ";
constexpr std::string_view kCodeTag = "code=";

// What the page shows while a step runs, by its place in kSuiteSteps.
constexpr std::array<const char*, kSuiteSteps.size()> kStepTexts{"Checking this computer and the download server.",
                                                                 "Downloading.",
                                                                 "Making sure that the rig is not working.",
                                                                 "Installing.",
                                                                 "Starting every part.",
                                                                 "Making sure that every part answers."};

// Every failure code the helper gives; another one is "internal".
constexpr std::array<std::string_view, 12> kFailureCodes{
    "busy",        "tracking",         "other_update_running", "not_on_server", "no_internet", "server_unreachable",
    "clock_wrong", "not_enough_space", "apt_refused",          "start_failed",  "interrupted", "internal"};

constexpr std::size_t kAraServer = 1;  // its place in kSuitePackages
static_assert(std::string_view(kSuitePackages[kAraServer].name) == "openastroara-server");

constexpr std::array<std::string_view, 3> kPutBackStates{"running", "done", "failed"};

bool starts_with(std::string_view text, std::string_view tag) { return text.substr(0, tag.size()) == tag; }

// Takes the first word off `text`.
std::string_view take_word(std::string_view& text) {
    const auto end = std::min(text.find(' '), text.size());
    const std::string_view word = text.substr(0, end);
    text.remove_prefix(std::min(end + 1, text.size()));
    return word;
}

// "2026-12-25T16:36:08Z" in Unix seconds.
std::optional<std::int64_t> parse_time(std::string_view text) {
    std::tm utc{};
    std::istringstream in{std::string(text)};
    in >> std::get_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
    if (in.fail()) return std::nullopt;
    return static_cast<std::int64_t>(::timegm(&utc));
}

// The last `max_bytes` of `log`, from the start of a line. No more than that is read.
std::string read_tail(std::istream& log, std::size_t max_bytes) {
    log.clear();
    log.seekg(0, std::ios::end);
    const auto size = static_cast<std::size_t>(std::max<std::streamoff>(log.tellg(), 0));
    const std::size_t start = size > max_bytes ? size - max_bytes : 0;
    log.seekg(static_cast<std::streamoff>(start));
    std::string tail(size - start, '\0');
    log.read(tail.data(), static_cast<std::streamsize>(tail.size()));
    tail.resize(static_cast<std::size_t>(log.gcount()));
    if (start == 0) return tail;
    const auto line_end = tail.find('\n');
    return line_end == std::string::npos ? std::string() : tail.substr(line_end + 1);
}

template <typename T>
nlohmann::json or_null(const std::optional<T>& value) {
    return value ? nlohmann::json(*value) : nlohmann::json(nullptr);
}
nlohmann::json null_if_empty(const std::string& text) {
    return text.empty() ? nlohmann::json(nullptr) : nlohmann::json(text);
}

SuiteBlock check_block(FetchFailure failure) {
    switch (failure) {
        case FetchFailure::NoInternet:
            return {"no_internet", "This computer has no internet connection."};
        case FetchFailure::ClockWrong:
            return {"clock_wrong", "The clock of this computer is wrong. Set the time, then try again."};
        case FetchFailure::ServerUnreachable:
            break;
    }
    return {"server_unreachable", "The download server does not answer. Try again later."};
}

// Why a run ended without a result line. `unit_failed`: systemd saw it end, so it was no power cut.
SuiteBlock no_result_reason(const SuiteInstallSettings& settings, bool unit_failed, bool log_empty) {
    std::error_code unknown;  // then `available` is the largest number
    const auto disk = std::filesystem::space(std::filesystem::path(settings.transcript_path).parent_path(), unknown);
    if (unit_failed && disk.available < settings.spare_bytes) {
        return {"not_enough_space", "The disk of this computer is full."};
    }
    if (log_empty) return {"internal", "The installation failed and left no log."};
    return {"interrupted", "The installation was cut off before it finished."};
}

}  // namespace

SuiteTranscript parse_suite_transcript(std::istream& log) {
    SuiteTranscript out;
    std::string line(kSuiteLineBytes, '\0');
    while (log.getline(line.data(), static_cast<std::streamsize>(line.size())), log.gcount() > 0) {
        if (log.fail() && !log.eof()) {
            log.clear();
            log.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        out.empty = false;
        std::string_view text = std::string_view(line).substr(0, line.find('\0'));
        if (starts_with(text, kStepTag)) {
            text.remove_prefix(kStepTag.size());
            const auto* step = std::find(kSuiteSteps.begin(), kSuiteSteps.end(), take_word(text));
            if (step != kSuiteSteps.end()) out.step = static_cast<std::size_t>(step - kSuiteSteps.begin());
            continue;
        }
        if (starts_with(text, kStartedTag)) {
            out.started_at = parse_time(text.substr(kStartedTag.size()));
            continue;
        }
        if (starts_with(text, kPutBackTag)) {
            text.remove_prefix(kPutBackTag.size());
            const auto* state = std::find(kPutBackStates.begin(), kPutBackStates.end(), take_word(text));
            if (state != kPutBackStates.end()) out.put_back = *state;
            continue;
        }
        const bool failure = starts_with(text, kFailureTag);
        if (!failure && !starts_with(text, kSuccessTag)) continue;
        out.finished = true;
        text.remove_prefix(kSuccessTag.size());
        take_word(text);  // the time
        if (failure) {
            const std::string_view code = starts_with(text, kCodeTag) ? take_word(text).substr(kCodeTag.size()) : "";
            const bool known = std::find(kFailureCodes.begin(), kFailureCodes.end(), code) != kFailureCodes.end();
            out.failure_code = known ? code : "internal";
        }
        out.text = text;
    }
    return out;
}

std::optional<std::string> find_installed_version(std::istream& dpkg_status, std::string_view package) {
    bool wanted = false;
    bool installed = false;
    for (std::string line; std::getline(dpkg_status, line);) {
        const std::string_view text = line;
        if (starts_with(text, "Package: ")) {
            wanted = text.substr(9) == package;
            installed = false;
        } else if (starts_with(text, "Status: ")) {
            // "install ok installed": what was asked, an error flag, what is.
            installed = text.substr(text.rfind(' ') + 1) == "installed";
        } else if (wanted && installed && starts_with(text, "Version: ")) {
            return line.substr(9);
        }
    }
    return std::nullopt;
}

SuiteInstallManager::SuiteInstallManager(SuiteInstallSettings settings,
                                         std::unique_ptr<SoftwareUpdateBackend> installer,
                                         std::unique_ptr<SoftwareUpdateBackend> updater,
                                         std::shared_ptr<alpacacore::util::HttpClient> ara_server)
    : settings_(std::move(settings)),
      installer_(std::move(installer)),
      updater_(std::move(updater)),
      ara_server_(std::move(ara_server)) {}

std::optional<SuiteBlock> SuiteInstallManager::ask_ara_server() {
    SuiteBlock unclear{"busy", "Ara Server does not say whether the rig is working. Try again later."};
    try {
        const auto reply = ara_server_->get(kAraServerBusyUrl, kAraServerTimeout);
        if (reply.status != 200) return unclear;
        const auto answer = nlohmann::json::parse(reply.body);
        if (!answer.at("busy").get<bool>()) return std::nullopt;
        if (answer.value("reason", nlohmann::json()) == "tracking") {
            return SuiteBlock{"tracking", "The mount is tracking. Stop tracking or disconnect it, then try again."};
        }
        return SuiteBlock{"busy", "Ara Server is working. Try again when it has finished."};
    } catch (const alpacacore::util::HttpConnectRefused&) {
        // Nobody listens. One that is still starting refuses too: the helper asks for longer.
        return std::nullopt;
    } catch (const std::exception&) {
        return unclear;
    }
}

std::optional<SuiteBlock> SuiteInstallManager::ask_rig(const SuiteRigCheck& rig_check, bool own_devices_only) {
    auto own = rig_check();
    if (own_devices_only || (own && own->code == "busy")) return own;
    auto server = ask_ara_server();
    // "tracking" says that nothing else goes on.
    return own && !(server && server->code == "busy") ? own : server;
}

SuiteInstallManager::Repair SuiteInstallManager::repair_state(bool cut_off) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!cut_off) {
        pending_since_.reset();
        return Repair::None;
    }
    const auto now = std::chrono::steady_clock::now();
    if (!pending_since_) pending_since_ = now;
    return now - *pending_since_ < settings_.repair_wait ? Repair::Awaited : Repair::Overdue;
}

SuiteInstallManager::Reading SuiteInstallManager::read_host() {
    Reading now;
    now.channel = installer_->read_channel();
    now.other_update =
        updater_->installer_state().state == "running" || updater_->channel_switch_state().state == "running";
    const InstallerState unit = installer_->installer_state();
    // After the unit's state: a run that ends in between has written its result by then.
    std::ifstream log(settings_.transcript_path, std::ios::binary);
    now.transcript = parse_suite_transcript(log);
    now.log = read_tail(log, kLogTailBytes);
    std::error_code unknown;
    const Repair repair = repair_state(unit.state != "running" && !now.transcript.finished &&
                                       std::filesystem::exists(settings_.journal_path, unknown));
    for (std::size_t i = 0; i < kSuitePackages.size(); ++i) {
        std::ifstream dpkg_status(settings_.dpkg_status_path);
        now.installed[i] = find_installed_version(dpkg_status, kSuitePackages[i].name);
    }
    if (unit.state == "unavailable") {
        now.state = unit.state;
        now.detail = unit.detail;
        now.transcript = {};
    } else if (unit.state == "running" || repair == Repair::Awaited) {
        now.state = "running";
        if (now.transcript.finished) {
            // Of the run before: this one has not opened its transcript yet.
            now.transcript = {};
            now.log.clear();
        }
        if (repair == Repair::Awaited) now.transcript.put_back = "running";
        now.transcript.step = now.transcript.step.value_or(0);
        now.detail =
            now.transcript.put_back.empty() ? kStepTexts[*now.transcript.step] : "Putting the old versions back.";
    } else if (now.transcript.empty && unit.state != "failed" && repair == Repair::None) {
        now.state = "idle";
    } else {
        if (repair == Repair::Overdue) {
            now.transcript.put_back = "failed";
            now.transcript.failure_code = "interrupted";
            now.transcript.text = "The update was cut off, and the old versions are not back.";
        } else if (!now.transcript.finished) {
            const SuiteBlock reason = no_result_reason(settings_, unit.state == "failed", now.transcript.empty);
            now.transcript.failure_code = reason.code;
            now.transcript.text = reason.text;
            // The way back is over, or its journal would be there; only its end did not fit on the disk.
            if (now.transcript.put_back == "running") now.transcript.put_back = "failed";
        }
        now.state = now.transcript.failure_code.empty() ? "succeeded" : "failed";
        now.detail = now.transcript.text;
    }
    return now;
}

SuiteInstallManager::Reading SuiteInstallManager::read(const SuiteRigCheck& rig_check) {
    Reading now = read_host();
    bool going = false;
    bool asked = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        going = now.state == "running" || install_in_flight_;
        asked = going || (now.state != "unavailable" && work_locked(now));
    }
    // During a run Ara Server is away or about to be: the helper asks here only for this server's own devices.
    if (asked) now.rig = ask_rig(rig_check, going);
    return now;
}

bool SuiteInstallManager::checked_locked(UpdateChannel channel) const { return checked_channel_ == channel; }

bool SuiteInstallManager::newer_locked(const Reading& now, std::size_t package) const {
    const auto& installed = now.installed[package];
    const auto& latest = latest_[package];
    return checked_locked(now.channel) && installed && latest && compare_debian_versions(*latest, *installed) > 0;
}

bool SuiteInstallManager::work_locked(const Reading& now) const {
    // After a failed run a second one starts and checks the services again, whatever is installed.
    if (now.state == "failed") return true;
    for (std::size_t i = 0; i < kSuitePackages.size(); ++i) {
        if (!now.installed[i] || newer_locked(now, i)) return true;
    }
    return false;
}

std::optional<SuiteBlock> SuiteInstallManager::block_locked(const Reading& now) const {
    if (now.state == "unavailable") {
        return SuiteBlock{"internal", "This AlpacaBridge was not installed as a package and cannot install Ara."};
    }
    if (now.state == "running" || install_in_flight_) {
        // The helper asks here, in the middle of its run, whether the rig started to work.
        return now.rig ? now.rig : SuiteBlock{"other_update_running", "The installation is already running."};
    }
    if (!work_locked(now)) return SuiteBlock{"nothing_missing", "Everything is installed."};
    if (now.rig) return now.rig;
    if (now.other_update) {
        return SuiteBlock{"other_update_running", "An update is running. Try again when it has finished."};
    }
    // With nothing missing a run that failed can start again without the download server.
    const bool complete = std::all_of(now.installed.begin(), now.installed.end(), [](const auto& v) { return !!v; });
    if (complete || !checked_locked(now.channel)) return std::nullopt;
    if (check_block_) return check_block_;
    for (std::size_t i = 0; i < kSuitePackages.size(); ++i) {
        if (!now.installed[i] && !latest_[i]) {
            return SuiteBlock{"not_on_server",
                              std::string(kSuitePackages[i].title) + " is not on the download server yet."};
        }
    }
    return std::nullopt;
}

nlohmann::json SuiteInstallManager::status_locked(const Reading& now) const {
    // A check of another channel says nothing about this one, not even that it was made.
    const bool checked = checked_locked(now.channel);
    nlohmann::json out;
    out["ContractVersion"] = 2;
    out["Packages"] = nlohmann::json::array();
    out["Missing"] = nlohmann::json::array();
    bool any_newer = false;
    for (std::size_t i = 0; i < kSuitePackages.size(); ++i) {
        const bool newer = newer_locked(now, i);
        any_newer = any_newer || newer;
        out["Packages"].push_back({{"Name", kSuitePackages[i].name},
                                   {"Title", kSuitePackages[i].title},
                                   {"InstalledVersion", or_null(now.installed[i])},
                                   {"LatestVersion", or_null(checked ? latest_[i] : std::nullopt)},
                                   {"UpdateAvailable", newer}});
        if (!now.installed[i]) out["Missing"].push_back(kSuitePackages[i].name);
    }
    out["UpdateAvailable"] = any_newer;
    out["CheckedAt"] =
        checked && checked_at_
            ? nlohmann::json(std::chrono::duration_cast<std::chrono::seconds>(checked_at_->time_since_epoch()).count())
            : nlohmann::json(nullptr);
    out["CheckInProgress"] = check_in_flight_;
    out["CheckError"] = or_null(checked ? check_error_ : std::nullopt);
    out["CheckErrorCode"] = checked && check_block_ ? nlohmann::json(check_block_->code) : nlohmann::json(nullptr);
    const auto block = block_locked(now);
    out["CanInstall"] = !block;
    out["BlockedCode"] = block ? nlohmann::json(block->code) : nlohmann::json(nullptr);
    out["BlockedText"] = block ? nlohmann::json(block->text) : nlohmann::json(nullptr);
    const auto& step = now.transcript.step;
    nlohmann::json& installer = out["Installer"];
    installer["State"] = now.state;
    installer["Step"] = step ? nlohmann::json(kSuiteSteps[*step]) : nlohmann::json(nullptr);
    installer["StepIndex"] = step ? *step + 1 : 0;
    installer["StepCount"] = kSuiteSteps.size();
    installer["StartedAt"] = or_null(now.transcript.started_at);
    installer["PutBack"] = null_if_empty(now.transcript.put_back);
    installer["FailureCode"] = null_if_empty(now.transcript.failure_code);
    installer["Detail"] = now.detail;
    installer["Log"] = now.log;
    return out;
}

nlohmann::json SuiteInstallManager::status(const SuiteRigCheck& rig_check) {
    const Reading now = read(rig_check);
    std::lock_guard<std::mutex> lock(mutex_);
    return status_locked(now);
}

void SuiteInstallManager::fetch_index() {
    const UpdateChannel channel = installer_->read_channel();
    const bool stock = settings_.packages_url == kDefaultPackagesUrl;
    std::array<std::optional<std::string>, kSuitePackages.size()> latest;
    std::optional<std::string> error;
    std::optional<SuiteBlock> failure;
    try {
        const std::string index = installer_->fetch_url(stock ? channel_packages_url(channel) : settings_.packages_url,
                                                        SoftwareUpdateManager::kFetchTimeout);
        std::transform(kSuitePackages.begin(), kSuitePackages.end(), latest.begin(),
                       [&index](const SuitePackage& package) { return find_package_version(index, package.name); });
        auto& ara_server = latest[kAraServer];
        if (ara_server && compare_debian_versions(*ara_server, kAraServerMinimum) < 0) ara_server.reset();
        log_info("Suite install check: the download server was read");
    } catch (const UpdateFetchError& e) {
        error = e.what();
        failure = check_block(e.failure());
        // A client starts each check, so its failures are not WARNING (decision 0007 rule 9).
        log_info(e.what());
    }
    std::lock_guard<std::mutex> lock(mutex_);
    checked_at_ = std::chrono::system_clock::now();
    checked_channel_ = channel;
    latest_ = std::move(latest);
    check_error_ = std::move(error);
    check_block_ = std::move(failure);
}

nlohmann::json SuiteInstallManager::check(const SuiteRigCheck& rig_check) {
    // Turned off in the configuration, it reads nothing and is no failure: the helper reads the server through apt.
    bool fetch = !settings_.packages_url.empty();
    if (fetch) {
        std::lock_guard<std::mutex> lock(mutex_);
        fetch = !std::exchange(check_in_flight_, true);
    }
    if (fetch) {
        struct ClearInFlight {
            SuiteInstallManager& self;
            ~ClearInFlight() {
                std::lock_guard<std::mutex> lock(self.mutex_);
                self.check_in_flight_ = false;
            }
        } clear_in_flight{*this};
        fetch_index();
    }
    return status(rig_check);
}

nlohmann::json SuiteInstallManager::install(const SuiteRigCheck& rig_check) {
    const Reading now = read(rig_check);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (now.state == "unavailable") {
            throw SoftwareUpdateError(ErrorCode::NOT_IMPLEMENTED,
                                      "Installing Ara is not available on this host: " + now.detail);
        }
        if (const auto block = block_locked(now)) throw SoftwareUpdateError(ErrorCode::INVALID_OPERATION, block->text);
        install_in_flight_ = true;
    }
    {
        struct ClearInFlight {
            SuiteInstallManager& self;
            ~ClearInFlight() {
                std::lock_guard<std::mutex> lock(self.mutex_);
                self.install_in_flight_ = false;
            }
        } clear_in_flight{*this};
        log_info("Suite install: installing and updating the parts");
        installer_->start_installer();
    }
    return status(rig_check);
}

bool SuiteInstallManager::running() { return read_host().state == "running"; }

}  // namespace alpacahttp::util
