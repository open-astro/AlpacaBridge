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

#pragma once

// Suite install backend for the /management/v1/suite/* endpoints
// (docs/suite-install.md): the install and the update of the three parts of the
// OpenAstro suite: alpacabridge, openastroara-server and openastro-guider.
//
// It has the shape of the software update (software_update.h). The daemon only
// reads: the installed versions from dpkg's status file, the versions on the
// download server from the Packages index, and the helper's transcript. The
// install itself is the root-owned oneshot unit alpacabridge-suite.service,
// which runs /usr/libexec/alpacabridge/suite-install. The daemon asks systemd to
// start it and passes nothing: the package names are fixed in the helper, and
// apt verifies the repository signature. The helper repeats every check itself,
// so what the daemon reports before the start only spares a useless one.
//
// During an update this process is replaced: the new daemon reads what the
// helper of the old version writes, so the transcript and the journal keep
// their form (docs/suite-install.md).

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <istream>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>

#include "alpacahttp/software_update.h"

namespace alpacacore::util {
class HttpClient;
}  // namespace alpacacore::util

namespace alpacahttp::util {

inline constexpr const char* kSuiteInstallerUnit = "alpacabridge-suite.service";
// Written by debian/alpacabridge-suite-install under the unit's
// LogsDirectory=alpacabridge-update (root:root 0755), for the reason
// kUpdateLogPath is there.
inline constexpr const char* kSuiteLogPath = "/var/log/alpacabridge-update/suite.log";
// The helper makes this file before it changes an installed part and deletes it
// at the end, also after the way back. While it is there and the unit does not
// run, an update was cut off (a power cut) and is not repaired yet.
inline constexpr const char* kSuiteJournalPath = "/var/lib/alpacabridge-suite/put-back";
inline constexpr const char* kDpkgStatusPath = "/var/lib/dpkg/status";
// Whether Ara Server lets this host be updated now. The daemon cannot read the
// port of its server.env, which only root and Ara Server can; the helper does.
inline constexpr const char* kAraServerBusyUrl = "http://127.0.0.1:5555/api/v1/server/busy";
// The first Ara Server that the helper installs (its ARA_SERVER_MINIMUM). An
// older one on the download server counts as none.
inline constexpr std::string_view kAraServerMinimum = "0.9.0~~";
// The helper's SPARE_KB: with less room it installs nothing.
inline constexpr std::uintmax_t kSuiteSpareBytes = 204800ULL * 1024;

struct SuitePackage {
    const char* name;
    const char* title;
};
// The suite, in the order the status lists it. The helper has the same names.
inline constexpr std::array<SuitePackage, 3> kSuitePackages{
    {{"alpacabridge", "AlpacaBridge"}, {"openastroara-server", "Ara Server"}, {"openastro-guider", "Ara Guider"}}};

// The helper's steps in their order; the status reports a step's place, from 1.
inline constexpr std::array<const char*, 6> kSuiteSteps{"check", "download", "prepare", "install", "start", "verify"};

// Why an install cannot start now, or why one failed: one of the codes that
// docs/suite-install.md lists, for a client that has its own words, and a short
// English text for the web UI.
struct SuiteBlock {
    std::string code;
    std::string text;
};

// What this server's own cameras and mounts do that an install must not disturb:
// code "busy" or "tracking", nullopt when nothing. The router answers it from
// the devices (src/http/rig_busy.h); the manager knows no devices.
using SuiteRigCheck = std::function<std::optional<SuiteBlock>()>;

// What the helper's transcript says.
struct SuiteTranscript {
    bool empty = true;                       // no line at all
    std::optional<std::int64_t> started_at;  // when the run began, in Unix seconds
    std::optional<std::size_t> step;         // the last step begun, an index into kSuiteSteps
    std::string put_back;                    // "running", "done" or "failed"; empty when nothing went back
    bool finished = false;                   // it ends with a result
    std::string failure_code;                // empty after a success
    std::string text;                        // the result line's text
};
// Line by line, so its size does not matter: of a longer line than this, only
// the start is looked at.
inline constexpr std::size_t kSuiteLineBytes = 1024;
SuiteTranscript parse_suite_transcript(std::istream& log);

// The version of `package` that dpkg has fully installed, from its status file;
// nullopt when it has none (never installed, removed, or cut off half-way).
std::optional<std::string> find_installed_version(std::istream& dpkg_status, std::string_view package);

struct SuiteInstallSettings {
    // Config::update_packages_url(), read as SoftwareUpdateSettings reads it:
    // empty turns the check off, the stock index follows the host's channel.
    std::string packages_url;
    std::string dpkg_status_path = kDpkgStatusPath;
    std::string transcript_path = kSuiteLogPath;
    // Less free room than this explains a failed run that left no result: the transcript did not fit.
    std::uintmax_t spare_bytes = kSuiteSpareBytes;
    std::string journal_path = kSuiteJournalPath;
    // How long an update that was cut off is shown as being repaired before the unit runs: the repair unit
    // starts it while the host starts. After that nobody is going to, and a client can start it.
    std::chrono::seconds repair_wait{60};
};

// Policy over two backends and Ara Server's busy question. Thread-safe, and as
// in SoftwareUpdateManager no network, sd-bus or file read runs while mutex_ is
// held.
class SuiteInstallManager {
public:
    // Bytes of the transcript the status carries (the tail).
    static constexpr std::size_t kLogTailBytes = SoftwareUpdateManager::kLogTailBytes;
    // For Ara Server's answer, so that a status stays quick.
    static constexpr std::chrono::milliseconds kAraServerTimeout{2000};

    // installer: over kSuiteInstallerUnit; it also fetches the index.
    // updater: over the update and channel units, to stay out of their way.
    // ara_server: asks kAraServerBusyUrl.
    SuiteInstallManager(SuiteInstallSettings settings, std::unique_ptr<SoftwareUpdateBackend> installer,
                        std::unique_ptr<SoftwareUpdateBackend> updater,
                        std::shared_ptr<alpacacore::util::HttpClient> ara_server);

    // The payload docs/suite-install.md describes ("ContractVersion": 2).
    // Nothing is fetched and nothing changes. Ara Server is asked whether it is
    // busy only when there is something to install and no run is going.
    nlohmann::json status(const SuiteRigCheck& rig_check);

    // Fetch the index once and return status(). A failed fetch is no error of
    // the request: CheckError and BlockedCode carry it. A check that arrives
    // while another is fetching returns at once, with CheckInProgress true.
    nlohmann::json check(const SuiteRigCheck& rig_check);

    // Start the helper and return status(). Throws SoftwareUpdateError:
    // INVALID_OPERATION with BlockedText when BlockedCode is set, or when
    // another request is starting it; NOT_IMPLEMENTED when the unit is not
    // installed; otherwise whatever the backend throws.
    nlohmann::json install(const SuiteRigCheck& rig_check);

    // The helper is at work, or about to repair an update that was cut off, so
    // an update of AlpacaBridge alone must wait.
    bool running();

private:
    // One reading of the host.
    struct Reading {
        UpdateChannel channel = UpdateChannel::Stable;
        std::string state;   // Installer.State
        std::string detail;  // Installer.Detail
        std::string log;     // its last kLogTailBytes
        SuiteTranscript transcript;
        std::array<std::optional<std::string>, kSuitePackages.size()> installed;
        std::optional<SuiteBlock> rig;
        bool other_update = false;
    };
    // Everything but `rig`.
    Reading read_host();
    // And `rig`, as far as it decides something now.
    Reading read(const SuiteRigCheck& rig_check);
    std::optional<SuiteBlock> ask_rig(const SuiteRigCheck& rig_check, bool own_devices_only);
    std::optional<SuiteBlock> ask_ara_server();
    // An update that was cut off: its repair is about to begin, or should have begun long ago.
    enum class Repair : std::uint8_t { None, Awaited, Overdue };
    Repair repair_state(bool cut_off);
    void fetch_index();
    // Everything the last check found is of this channel's index.
    bool checked_locked(UpdateChannel channel) const;
    // This installed part has a newer version on the download server.
    bool newer_locked(const Reading& now, std::size_t package) const;
    // An install would have something to do.
    bool work_locked(const Reading& now) const;
    std::optional<SuiteBlock> block_locked(const Reading& now) const;
    nlohmann::json status_locked(const Reading& now) const;

    const SuiteInstallSettings settings_;
    const std::unique_ptr<SoftwareUpdateBackend> installer_;
    const std::unique_ptr<SoftwareUpdateBackend> updater_;
    const std::shared_ptr<alpacacore::util::HttpClient> ara_server_;

    std::mutex mutex_;
    // Since when an update that was cut off waits for its repair.
    std::optional<std::chrono::steady_clock::time_point> pending_since_;
    bool check_in_flight_ = false;
    bool install_in_flight_ = false;
    // The last check: when, of which channel, what it found, or why it failed
    // and what that blocks.
    std::optional<std::chrono::system_clock::time_point> checked_at_;
    std::optional<UpdateChannel> checked_channel_;
    std::array<std::optional<std::string>, kSuitePackages.size()> latest_;
    std::optional<std::string> check_error_;
    std::optional<SuiteBlock> check_block_;
};

}  // namespace alpacahttp::util
