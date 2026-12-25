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

// Suite install (docs/suite-install.md): the helper's transcript, dpkg's status file, the manager's policy over
// scripted backends, what the rig is asked, and the shipped helper, unit and polkit rule. The helper itself runs in
// containers (scripts/tests/suite_install/run.sh); test_routing_connect_and_device_numbers covers the endpoints.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacahttp/suite_install.h>
#include <alpacahttp/util/error_mapping.h>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "http/suite_rig_check.h"
#include "route_table_stubs.h"
#include "test_assert.h"

namespace {

using alpacacore::CameraState;
using alpacahttp::suite_rig_check;
using alpacahttp::util::FetchFailure;
using alpacahttp::util::find_installed_version;
using alpacahttp::util::InstallerState;
using alpacahttp::util::kDefaultPackagesUrl;
using alpacahttp::util::kSuitePackages;
using alpacahttp::util::kSuiteSteps;
using alpacahttp::util::SoftwareUpdateError;
using alpacahttp::util::SuiteBlock;
using alpacahttp::util::SuiteInstallManager;
using alpacahttp::util::UpdateChannel;
using alpacahttp::util::UpdateFetchError;
namespace ErrorCode = alpacahttp::util::ErrorCode;

// A systemd unit and a download server under script.
class FakeBackend final : public alpacahttp::util::SoftwareUpdateBackend {
public:
    std::string index =
        "Package: alpacabridge\nVersion: 7.1.0\n\nPackage: openastroara-server\nVersion: 0.9.0\n\n"
        "Package: openastro-guider\nVersion: 3.1.0\n";
    std::optional<FetchFailure> fetch_failure;
    std::vector<std::string> urls;
    std::function<void()> on_fetch;
    int starts = 0;
    bool start_refused = false;
    std::function<void()> on_start;
    InstallerState state;
    InstallerState channel_state;
    UpdateChannel channel = UpdateChannel::Stable;

    std::string fetch_url(const std::string& url, std::chrono::milliseconds) override {
        urls.push_back(url);
        if (on_fetch) on_fetch();
        if (fetch_failure) throw UpdateFetchError(*fetch_failure, "Update check failed: scripted");
        return index;
    }
    void start_installer() override {
        ++starts;
        if (on_start) on_start();
        if (start_refused) throw SoftwareUpdateError(ErrorCode::DRIVER_ERROR, "could not start: Access denied");
        state.state = "running";
    }
    InstallerState installer_state() override { return state; }
    UpdateChannel read_channel() override { return channel; }
    void start_channel_switch(UpdateChannel) override {}
    InstallerState channel_switch_state() override { return channel_state; }
};

std::string dpkg_stanza(const std::string& package, const std::string& version,
                        const std::string& status = "install ok installed") {
    return "Package: " + package + "\nStatus: " + status + "\nPriority: optional\nVersion: " + version +
           "\nDescription: x\n\n";
}

// The manager on a host of its own: a dpkg status file and a transcript in a fresh directory. Idle rig.
struct Host {
    std::filesystem::path dir;
    FakeBackend* installer = nullptr;
    FakeBackend* updater = nullptr;
    std::optional<SuiteBlock> rig;
    std::unique_ptr<SuiteInstallManager> manager;

    // spare_bytes: 0 is a disk with room, the largest number a full one.
    explicit Host(const std::string& packages_url = kDefaultPackagesUrl, std::uintmax_t spare_bytes = 0) {
        std::string tmpl = (std::filesystem::temp_directory_path() / "suite-install-XXXXXX").string();
        EXPECT(::mkdtemp(tmpl.data()) != nullptr);
        dir = tmpl;
        auto suite_unit = std::make_unique<FakeBackend>();
        auto update_units = std::make_unique<FakeBackend>();
        installer = suite_unit.get();
        updater = update_units.get();
        manager = std::make_unique<SuiteInstallManager>(
            alpacahttp::util::SuiteInstallSettings{packages_url, (dir / "status").string(),
                                                   (dir / "suite.log").string(), spare_bytes},
            std::move(suite_unit), std::move(update_units));
        installed({"alpacabridge"});
    }
    ~Host() {
        std::error_code ignored;
        std::filesystem::remove_all(dir, ignored);
    }
    Host(const Host&) = delete;
    Host& operator=(const Host&) = delete;

    void installed(const std::vector<std::string>& packages) const {
        std::ofstream status(dir / "status");
        status << dpkg_stanza("adduser", "3.152");
        for (const auto& package : packages) {
            status << dpkg_stanza(package, package == "alpacabridge"          ? "7.1.0"
                                           : package == "openastroara-server" ? "0.9.0"
                                                                              : "3.1.0");
        }
    }
    void transcript(const std::string& text) const { std::ofstream(dir / "suite.log") << text; }

    nlohmann::json status() { return manager->status(rig_check()); }
    nlohmann::json check() { return manager->check(rig_check()); }
    nlohmann::json install() { return manager->install(rig_check()); }
    alpacahttp::util::SuiteRigCheck rig_check() {
        return [this] { return rig; };
    }
    // The error an install is refused with; aborts when it is not.
    std::pair<int, std::string> install_refusal() {
        try {
            install();
        } catch (const SoftwareUpdateError& e) {
            return {e.alpaca_error(), e.what()};
        }
        EXPECT(false);
        return {};
    }
};

const std::vector<std::string> kAll = {"alpacabridge", "openastroara-server", "openastro-guider"};
const std::string kCutOff = "=== STEP: check t\n=== STEP: install t\nUnpacking ...\n";
const std::string kSucceeded =
    "=== STEP: verify t\n=== RESULT: success 2026-12-25T16:36:12Z Installed: Ara Server 0.9.0\n";
const std::string kStartFailed =
    "=== STEP: verify t\n=== RESULT: failure 2026-12-25T16:39:07Z code=start_failed Ara Server does not answer.\n";

class RigCamera final : public route_table_stubs::CameraStub {
public:
    explicit RigCamera(CameraState state) : CameraStub(0), state_(state) { set_connected(true); }
    CameraState get_camera_state() const override { return state_; }

private:
    CameraState state_;
};

class RigMount final : public route_table_stubs::TelescopeStub {
public:
    bool slewing = false;
    bool tracking = false;
    bool connecting = false;
    std::function<bool()> pulse_guiding = [] { return false; };
    RigMount() : TelescopeStub(0) { set_connected(true); }
    bool get_connecting() const override { return connecting; }
    bool get_slewing() const override { return slewing; }
    bool get_tracking() const override { return tracking; }
    bool get_is_pulse_guiding() const override { return pulse_guiding(); }
};

std::string rig_code(const std::vector<std::shared_ptr<alpacacore::AlpacaDriver>>& devices) {
    const auto block = suite_rig_check(devices);
    return block ? block->code : "";
}

alpacahttp::util::SuiteTranscript parsed(const std::string& log) {
    std::istringstream in(log);
    return alpacahttp::util::parse_suite_transcript(in);
}

}  // namespace

int main() {
    const std::filesystem::path repo_root = ALPACAHTTP_REPO_ROOT;
    const auto read_file = [](const std::filesystem::path& file) {
        std::ifstream in(file);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };

    {
        // case: a suite transcript gives the last step, the result and only a known failure code
        const auto running = parsed("=== started\n=== STEP: check t\nGet:1\n=== STEP: download t\nGet:2\n");
        EXPECT(running.step == 1U);
        EXPECT(!running.finished);
        const auto done = parsed(kSucceeded);
        EXPECT(done.finished && done.failure_code.empty());
        EXPECT(done.step == 5U);
        EXPECT(done.text == "Installed: Ara Server 0.9.0");
        const auto failed = parsed(kStartFailed);
        EXPECT(failed.finished && failed.failure_code == "start_failed");
        EXPECT(failed.text == "Ara Server does not answer.");
        EXPECT(parsed("=== RESULT: failure t code=made_up x\n").failure_code == "internal");
        EXPECT(parsed("=== RESULT: failure\n").failure_code.empty());  // no such line
        EXPECT(parsed("=== RESULT: failure t\n").failure_code == "internal");
        // A marker inside another line and a step nobody knows count for nothing.
        const auto odd = parsed("x === STEP: verify t\n=== STEP: dance t\necho === RESULT: success t\n");
        EXPECT(!odd.step && !odd.finished);
        EXPECT(parsed("").empty && !parsed("\n").empty);
        // Of a line without an end only the start counts, and the lines after it still do.
        const std::string endless(5 * (alpacahttp::util::kSuiteLineBytes - 1), 'x');  // whole reads, no rest
        const auto after = parsed("=== STEP: download t\n" + endless + "=== STEP: verify t\n" + endless);
        EXPECT(after.step == 1U && !after.finished);
        const auto cut = parsed("=== RESULT: failure t code=busy " + endless + "\n=== STEP: start t\n");
        EXPECT(cut.failure_code == "busy" && cut.step == 4U && cut.text.size() < alpacahttp::util::kSuiteLineBytes);
    }

    {
        // case: an installed version is one that dpkg has fully installed
        const auto version = [](const std::string& status, const char* package) {
            std::istringstream in(status);
            return find_installed_version(in, package);
        };
        const std::string status =
            dpkg_stanza("openastro-guider-dbgsym", "1.0") + dpkg_stanza("openastro-guider", "3.1.0");
        EXPECT(version(status, "openastro-guider") == "3.1.0");
        EXPECT(!version(status, "alpacabridge"));
        EXPECT(version(dpkg_stanza("a", "1", "hold ok installed"), "a") == "1");
        // Removed but not purged, and cut off while it was unpacked or configured.
        for (const char* state : {"deinstall ok config-files", "install reinstreq half-installed",
                                  "install ok unpacked", "install ok half-configured"}) {
            EXPECT(!version(dpkg_stanza("a", "1", state) + dpkg_stanza("b", "2"), "a"));
        }
    }

    {
        // case: the suite status is the sample that the Ara app is tested with
        const auto samples =
            nlohmann::json::parse(read_file(repo_root / "AlpacaHTTP/tests/fixtures/suite_status.json"));
        Host host;
        const auto expect_sample = [&](const char* name) {
            auto status = host.status();
            EXPECT(status["CheckedAt"].is_number_integer());
            EXPECT(status["CheckedAt"] > 1790535600);
            status["CheckedAt"] = 1790535600;
            if (status != samples[name]) std::cerr << name << ": " << status.dump(2) << "\n";
            EXPECT(status == samples[name]);
        };
        host.check();
        expect_sample("missing");
        host.installer->state.state = "running";
        host.transcript(samples["running"]["Installer"]["Log"]);
        expect_sample("running");
        host.installer->state.state = "failed";
        host.transcript(samples["failed"]["Installer"]["Log"]);
        host.installed(kAll);
        expect_sample("failed");
    }

    {
        // case: a suite check reads the index of the host's channel, and nothing is known before it
        Host host;
        auto status = host.status();
        EXPECT(status["CheckedAt"].is_null() && status["Packages"][1]["LatestVersion"].is_null());
        EXPECT(status["CanInstall"] == true);  // the helper looks for itself
        EXPECT(host.installer->urls.empty());
        host.check();
        EXPECT(host.installer->urls == std::vector<std::string>{kDefaultPackagesUrl});
        // What was read for one channel says nothing about the other.
        host.installer->channel = UpdateChannel::Beta;
        EXPECT(host.status()["Packages"][1]["LatestVersion"].is_null());
        host.check();
        EXPECT(host.installer->urls.back() == alpacahttp::util::channel_packages_url(UpdateChannel::Beta));
        EXPECT(host.status()["Packages"][1]["LatestVersion"] == "0.9.0");
    }

    {
        // case: a failed suite check is told by its code, and the next one clears it
        Host host;
        for (const auto& [failure, code] : {std::pair{FetchFailure::NoInternet, "no_internet"},
                                            {FetchFailure::ServerUnreachable, "server_unreachable"},
                                            {FetchFailure::ClockWrong, "clock_wrong"}}) {
            host.installer->fetch_failure = failure;
            const auto status = host.check();
            EXPECT(status["CheckError"] == "Update check failed: scripted");
            EXPECT(status["BlockedCode"] == code);
            // The technical reason for a bug report, plain words for the page.
            EXPECT(status["BlockedText"].get<std::string>().find("scripted") == std::string::npos);
            EXPECT(status["CanInstall"] == false && status["CheckInProgress"] == false);
        }
        host.installer->fetch_failure.reset();
        const auto status = host.check();
        EXPECT(status["CheckError"].is_null() && status["CanInstall"] == true);
    }

    {
        // case: a configured index address is read as it is, and an empty one turns the suite check off
        Host mirror("https://mirror.example/Packages");
        mirror.check();
        EXPECT(mirror.installer->urls == std::vector<std::string>{"https://mirror.example/Packages"});
        Host off("");
        const auto status = off.check();
        EXPECT(off.installer->urls.empty());
        // No failure: the helper reads the server through apt, and a client may go on.
        EXPECT(status["CheckError"].is_null() && status["CheckedAt"].is_null());
        EXPECT(status["CanInstall"] == true);
    }

    {
        // case: a suite check that arrives during another one returns at once and fetches nothing
        Host host;
        std::mutex m;
        std::condition_variable cv;
        bool parked = false;
        bool release = false;
        host.installer->on_fetch = [&] {
            std::unique_lock<std::mutex> lock(m);
            if (parked) return;  // only the first one waits
            parked = true;
            cv.notify_all();
            cv.wait(lock, [&] { return release; });
        };
        nlohmann::json first;
        std::thread checker([&] { first = host.check(); });
        {
            std::unique_lock<std::mutex> lock(m);
            cv.wait(lock, [&] { return parked; });
        }
        const auto second = host.check();
        EXPECT(second["CheckInProgress"] == true);
        EXPECT(host.installer->urls.size() == 1);
        {
            std::lock_guard<std::mutex> lock(m);
            release = true;
        }
        cv.notify_all();
        checker.join();
        EXPECT(first["CheckInProgress"] == false && first["Packages"][2]["LatestVersion"] == "3.1.0");
    }

    {
        // case: a suite install is refused for the reason that the status gives
        struct Reason {
            const char* code;
            std::function<void(Host&)> make;
        };
        const std::vector<Reason> reasons = {
            {"busy", [](Host& h) { h.rig = SuiteBlock{"busy", "Camera is working."}; }},
            {"tracking", [](Host& h) { h.rig = SuiteBlock{"tracking", "The mount is tracking."}; }},
            {"other_update_running", [](Host& h) { h.installer->state.state = "running"; }},
            {"other_update_running", [](Host& h) { h.updater->state.state = "running"; }},
            {"other_update_running", [](Host& h) { h.updater->channel_state.state = "running"; }},
            {"nothing_missing", [](Host& h) { h.installed(kAll); }},
            {"nothing_missing",
             [](Host& h) {
                 h.installed(kAll);
                 h.transcript(kSucceeded);
             }},
            {"not_on_server",
             [](Host& h) {
                 h.installer->index = "Package: openastro-guider\nVersion: 3.1.0\n";
                 h.check();
             }},
            {"no_internet",
             [](Host& h) {
                 h.installer->fetch_failure = FetchFailure::NoInternet;
                 h.check();
             }},
            // The packages are in, the services are still being checked.
            {"other_update_running",
             [](Host& h) {
                 h.installer->state.state = "running";
                 h.installed(kAll);
             }},
            // The helper asks in the middle of its own run whether the rig started to work.
            {"busy",
             [](Host& h) {
                 h.installer->state.state = "running";
                 h.rig = SuiteBlock{"busy", "Camera is working."};
             }},
        };
        for (const auto& reason : reasons) {
            Host host;
            reason.make(host);
            const auto status = host.status();
            if (status["BlockedCode"] != reason.code) std::cerr << reason.code << ": " << status.dump(2) << "\n";
            EXPECT(status["BlockedCode"] == reason.code);
            EXPECT(status["CanInstall"] == false);
            const auto [number, text] = host.install_refusal();
            EXPECT(number == ErrorCode::INVALID_OPERATION);
            EXPECT(status["BlockedText"] == text);
            EXPECT(host.installer->starts == 0);
        }
        Host host;
        host.installer->index = "Package: openastro-guider\nVersion: 3.1.0\n";
        EXPECT(host.check()["BlockedText"] == "Ara Server is not on the download server yet.");
        host.installed({"alpacabridge", "openastroara-server"});  // only what is missing must be there
        EXPECT(host.status()["CanInstall"] == true);
    }

    {
        // case: a host without the suite unit says so and an install is not implemented
        Host host;
        host.installer->state = {"unavailable", "alpacabridge-suite.service is not installed on this host", ""};
        host.transcript(kStartFailed);
        const auto status = host.status();
        EXPECT(status["Installer"]["State"] == "unavailable");
        EXPECT(status["Installer"]["Detail"] == host.installer->state.detail);
        EXPECT(status["Installer"]["Step"].is_null() && status["Installer"]["FailureCode"].is_null());
        EXPECT(status["CanInstall"] == false && status["BlockedCode"] == "internal");
        const auto [number, text] = host.install_refusal();
        EXPECT(number == ErrorCode::NOT_IMPLEMENTED);
        EXPECT(text.find(host.installer->state.detail) != std::string::npos);
        EXPECT(host.installer->starts == 0);
    }

    {
        // case: a suite install starts the unit once and shows it running from its first step
        Host host;
        host.transcript(kStartFailed);  // of an earlier run; the new one has not opened its own yet
        EXPECT(!host.manager->running());
        const auto status = host.install();
        EXPECT(host.installer->starts == 1);
        EXPECT(host.manager->running());
        EXPECT(status["Installer"]["State"] == "running");
        EXPECT(status["Installer"]["Step"] == "check" && status["Installer"]["StepIndex"] == 1);
        EXPECT(status["Installer"]["FailureCode"].is_null() && status["Installer"]["Log"] == "");
        host.transcript("=== AlpacaBridge suite install started t\n");  // opened, no step yet
        EXPECT(host.status()["Installer"]["Step"] == "check");
    }

    {
        // case: a start that systemd refuses is reported and leaves the next suite install possible
        Host host;
        host.installer->start_refused = true;
        const auto [number, text] = host.install_refusal();
        EXPECT(number == ErrorCode::DRIVER_ERROR);
        EXPECT(text == "could not start: Access denied");
        host.installer->start_refused = false;
        EXPECT(host.status()["BlockedCode"].is_null());
        host.install();
        EXPECT(host.installer->starts == 2);
    }

    {
        // case: a second suite install is refused while the first one is being started
        Host host;
        std::pair<int, std::string> second;
        host.installer->on_start = [&] {
            host.installer->on_start = nullptr;
            second = host.install_refusal();
        };
        host.install();
        EXPECT(second.first == ErrorCode::INVALID_OPERATION);
        EXPECT(host.installer->starts == 1);
    }

    {
        // case: a failed suite install can run again although nothing is missing
        Host host;
        host.installed(kAll);
        host.transcript(kStartFailed);
        auto status = host.status();
        EXPECT(status["Missing"].empty() && status["CanInstall"] == true);
        host.transcript(kCutOff);  // killed, or the host lost power
        status = host.status();
        EXPECT(status["Installer"]["State"] == "failed");
        EXPECT(status["Installer"]["FailureCode"] == "interrupted");
        EXPECT(status["Installer"]["Step"] == "install" && status["CanInstall"] == true);
        host.install();
        EXPECT(host.installer->starts == 1);
        host.installer->state.state = "idle";
        host.transcript(kSucceeded);
        status = host.status();
        EXPECT(status["Installer"]["State"] == "succeeded" && status["Installer"]["FailureCode"].is_null());
        EXPECT(status["Installer"]["Detail"] == "Installed: Ara Server 0.9.0");
    }

    {
        // case: a suite install that fails without a result is told by the disk and by what it left
        Host roomy;
        Host full(kDefaultPackagesUrl, std::numeric_limits<std::uintmax_t>::max());
        const auto failure = [](Host& host) {
            const auto status = host.status();
            EXPECT(status["Installer"]["State"] == "failed" && status["CanInstall"] == true);
            EXPECT(!status["Installer"]["Detail"].get<std::string>().empty());
            return status["Installer"]["FailureCode"].get<std::string>();
        };
        // Not even the first line was written, but systemd knows that the run failed.
        roomy.installer->state.state = full.installer->state.state = "failed";
        EXPECT(failure(roomy) == "internal");
        EXPECT(failure(full) == "not_enough_space");
        roomy.transcript(kCutOff);
        full.transcript(kCutOff);
        EXPECT(failure(roomy) == "interrupted");
        EXPECT(failure(full) == "not_enough_space");
        // A result that was written counts, and after a power cut systemd knows of no failure.
        full.transcript(kStartFailed);
        EXPECT(failure(full) == "start_failed");
        full.installer->state.state = "idle";
        full.transcript(kCutOff);
        EXPECT(failure(full) == "interrupted");
        full.transcript("");
        EXPECT(full.status()["Installer"]["State"] == "idle");
    }

    {
        // case: a long suite transcript is sent as its tail and still gives the step
        Host host;
        host.installer->state.state = "running";
        std::string log = "=== STEP: download t\n";
        while (log.size() < 3 * SuiteInstallManager::kLogTailBytes) log += "Get:1 https://apt.example/a.deb [1 kB]\n";
        host.transcript(log);
        const auto status = host.status();
        EXPECT(status["Installer"]["Step"] == "download");
        const std::string tail = status["Installer"]["Log"];
        EXPECT(tail.size() <= SuiteInstallManager::kLogTailBytes &&
               tail.size() > SuiteInstallManager::kLogTailBytes / 2);
        EXPECT(tail.rfind("Get:1", 0) == 0);
        host.transcript(std::string(2 * SuiteInstallManager::kLogTailBytes, 'x'));  // one endless line
        EXPECT(host.status()["Installer"]["Log"] == "");
    }

    {
        // case: the rig check tells a working device from a tracking mount and an idle rig
        const auto camera = [](CameraState state) { return std::make_shared<RigCamera>(state); };
        EXPECT(rig_code({}).empty());
        EXPECT(rig_code({camera(CameraState::Idle), camera(CameraState::Error), std::make_shared<RigMount>()}).empty());
        for (const auto state :
             {CameraState::Waiting, CameraState::Exposing, CameraState::Reading, CameraState::Download}) {
            EXPECT(rig_code({camera(state)}) == "busy");
        }
        auto mount = std::make_shared<RigMount>();
        mount->tracking = true;
        EXPECT(rig_code({mount}) == "tracking");
        EXPECT(rig_code({mount, camera(CameraState::Exposing)}) == "busy");  // whatever comes first
        EXPECT(suite_rig_check({camera(CameraState::Exposing)})->text ==
               "Route Table Stub camera is working. Try again when it has finished.");
        mount->slewing = true;
        EXPECT(rig_code({mount}) == "busy");
        mount->slewing = mount->tracking = false;
        mount->pulse_guiding = [] { return true; };
        EXPECT(rig_code({mount}) == "busy");
        // A mount that cannot pulse-guide is idle; one that cannot say is not.
        mount->pulse_guiding = []() -> bool {
            throw alpacacore::AlpacaException("no guide port", alpacacore::AlpacaError::PropertyNotImplemented);
        };
        EXPECT(rig_code({mount}).empty());
        mount->pulse_guiding = []() -> bool { throw alpacacore::AlpacaException("no answer"); };
        EXPECT(rig_code({mount}) == "busy");
        mount->pulse_guiding = []() -> bool { throw std::runtime_error("no answer"); };
        EXPECT(rig_code({mount}) == "busy");
        mount->connecting = true;
        EXPECT(rig_code({mount}).empty());
        mount->connecting = false;
        mount->set_connected(false);
        EXPECT(rig_code({mount}).empty());
    }

    {
        // case: the suite helper and its unit name the packages, steps, codes and files that the daemon knows
        const std::string helper = read_file(repo_root / "debian/alpacabridge-suite-install");
        const std::string unit = read_file(repo_root / "debian/alpacabridge-suite.service");
        std::string packages;
        for (const auto& package : kSuitePackages) {
            packages += (packages.empty() ? "" : " ") + std::string(package.name);
            EXPECT(helper.find(std::string(package.name) + ") echo \"" + package.title + "\"") != std::string::npos);
        }
        EXPECT(helper.find("\nPACKAGES=(" + packages + ")\n") != std::string::npos);
        // Every step, in the daemon's order.
        std::vector<std::string> steps;
        std::istringstream lines(helper);
        for (std::string line; std::getline(lines, line);) {
            line.erase(0, line.find_first_not_of(' '));
            if (line.rfind("step ", 0) == 0) steps.push_back(line.substr(5));
        }
        EXPECT(steps == std::vector<std::string>(kSuiteSteps.begin(), kSuiteSteps.end()));
        // Every code the helper fails with reaches the client under its own name.
        std::size_t codes = 0;
        std::istringstream words(helper);
        for (std::string word; words >> word;) {
            if (word != "fail") continue;
            std::string code;
            words >> code;
            if (code.find_first_not_of("abcdefghijklmnopqrstuvwxyz_") != std::string::npos) continue;
            ++codes;
            EXPECT(parsed("=== RESULT: failure t code=" + code + " x\n").failure_code == code);
        }
        EXPECT(codes >= 20);
        // The transcript is the one file, in the directory the unit makes; root only, never the service user's.
        const std::filesystem::path log = alpacahttp::util::kSuiteLogPath;
        EXPECT(helper.find("\nLOG=" + log.string() + "\n") != std::string::npos);
        EXPECT(log.parent_path().parent_path() == "/var/log");
        EXPECT(unit.find("\nLogsDirectory=" + log.parent_path().filename().string() + "\n") != std::string::npos);
        EXPECT(unit.find("\nUser=") == std::string::npos);
        // Both sides call the same disk full.
        EXPECT(helper.find("\nSPARE_KB=" + std::to_string(alpacahttp::util::kSuiteSpareBytes / 1024) + "\n") !=
               std::string::npos);
        // Nothing is passed in, no step limit ends a dpkg run, and nothing starts it at boot.
        EXPECT(unit.find("\nExecStart=/usr/libexec/alpacabridge/suite-install\n") != std::string::npos);
        EXPECT(unit.find("\nTimeoutStartSec=infinity\n") != std::string::npos);
        EXPECT(unit.find("\n[Install]\n") == std::string::npos);
        for (const char* never : {"upgrade -", "dist-upgrade", "full-upgrade", "autoremove", "apt-get remove"}) {
            EXPECT(helper.find(never) == std::string::npos);
        }
        const std::string rules = read_file(repo_root / "debian/rules");
        EXPECT(rules.find("/usr/lib/systemd/system/" + std::string(alpacahttp::util::kSuiteInstallerUnit) + "\n") !=
               std::string::npos);
        EXPECT(rules.find("/usr/libexec/alpacabridge/suite-install\n") != std::string::npos);
    }

    std::cout << "Suite install tests passed\n";
    return 0;
}
