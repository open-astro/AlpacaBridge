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
// scripted backends and a scripted Ara Server, and the shipped helper, units and polkit rule. The helper itself runs in
// containers (scripts/tests/suite_install/run.sh); test_routing_connect_and_device_numbers covers the endpoints.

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
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "fake_http_client.h"
#include "test_assert.h"

namespace {

using alpacacore::test::FakeHttpClient;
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

// The manager on a host of its own: a dpkg status file, a transcript and a journal in a fresh directory. Idle rig,
// and nobody listens on Ara Server's port.
struct Host {
    std::filesystem::path dir;
    FakeHttpClient ara_server;
    FakeBackend* installer = nullptr;
    FakeBackend* updater = nullptr;
    std::optional<SuiteBlock> rig;
    std::unique_ptr<SuiteInstallManager> manager;

    // spare_bytes: 0 is a disk with room, the largest number a full one.
    explicit Host(const std::string& packages_url = kDefaultPackagesUrl, std::uintmax_t spare_bytes = 0,
                  std::chrono::seconds repair_wait = std::chrono::hours(1)) {
        std::string tmpl = (std::filesystem::temp_directory_path() / "suite-install-XXXXXX").string();
        EXPECT(::mkdtemp(tmpl.data()) != nullptr);
        dir = tmpl;
        auto suite_unit = std::make_unique<FakeBackend>();
        auto update_units = std::make_unique<FakeBackend>();
        installer = suite_unit.get();
        updater = update_units.get();
        manager = std::make_unique<SuiteInstallManager>(
            alpacahttp::util::SuiteInstallSettings{packages_url, (dir / "status").string(),
                                                   (dir / "suite.log").string(), spare_bytes,
                                                   (dir / "put-back").string(), repair_wait},
            std::move(suite_unit), std::move(update_units), ara_server.client());
        installed({"alpacabridge"});
        ara_server.refuse_next(1000);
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
    // All three, in these versions.
    void versions(const std::string& bridge, const std::string& server, const std::string& guider) const {
        std::ofstream(dir / "status") << dpkg_stanza("alpacabridge", bridge)
                                      << dpkg_stanza("openastroara-server", server)
                                      << dpkg_stanza("openastro-guider", guider);
    }
    // What the download server has.
    void index(const std::string& bridge, const std::string& server, const std::string& guider) const {
        installer->index = "Package: alpacabridge\nVersion: " + bridge +
                           "\n\nPackage: openastroara-server\nVersion: " + server +
                           "\n\nPackage: openastro-guider\nVersion: " + guider + "\n";
    }
    void transcript(const std::string& text) const { std::ofstream(dir / "suite.log") << text; }
    // The helper is changing installed parts, or was cut off while it did.
    void journal(bool there) const {
        if (there) {
            std::ofstream(dir / "put-back") << "started t\n";
        } else {
            std::filesystem::remove(dir / "put-back");
        }
    }
    void ara_server_says(const std::string& body, long status = 200) {
        ara_server.refuse_next(0);
        ara_server.set_status(status);
        ara_server.set_body_source([body] { return body; });
    }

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
const std::string kStarted = "=== AlpacaBridge suite install started 2026-12-25T16:36:08Z\n";
constexpr std::int64_t kStartedAt = 1798216568;
const std::string kCutOff = "=== STEP: check t\n=== STEP: install t\nUnpacking ...\n";
const std::string kSucceeded =
    "=== STEP: verify t\n=== RESULT: success 2026-12-25T16:36:12Z Installed: Ara Server 0.9.0\n";
const std::string kStartFailed =
    "=== STEP: verify t\n=== RESULT: failure 2026-12-25T16:39:07Z code=start_failed Ara Server does not answer.\n";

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
        // case: a suite transcript names its run and tells how far the way back is
        const auto run = parsed(kStarted + kCutOff);
        EXPECT(run.started_at == kStartedAt && run.put_back.empty());
        EXPECT(!parsed(kCutOff).started_at);
        EXPECT(!parsed("=== AlpacaBridge suite install started soon\n").started_at);
        std::string log = kStarted + kCutOff;
        for (const char* state : {"running", "done", "failed"}) {
            log += "=== PUT BACK: " + std::string(state) + " t\n";
            const auto back = parsed(log);
            EXPECT(back.put_back == state && !back.finished);
            EXPECT(back.step == 3U);  // it stays at the step that failed
        }
        EXPECT(parsed(log + "=== PUT BACK: sideways t\n").put_back == "failed");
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
        const auto expect_sample = [&](Host& host, const char* name) {
            const auto& sample = samples[name];
            auto status = host.status();
            EXPECT(status["CheckedAt"].is_null() == sample["CheckedAt"].is_null());
            if (status["CheckedAt"].is_number_integer() && status["CheckedAt"] > sample["CheckedAt"]) {
                status["CheckedAt"] = sample["CheckedAt"];
            }
            // The transcript always says when the run began; some samples show only its end.
            std::string log = status["Installer"]["Log"];
            if (log.rfind(kStarted, 0) == 0 && sample["Installer"]["Log"] != log) log.erase(0, kStarted.size());
            status["Installer"]["Log"] = log;
            if (status != sample) std::cerr << name << ": " << status.dump(2) << "\n";
            EXPECT(status == sample);
        };
        const auto log_of = [&](const char* name) {
            const std::string log = samples[name]["Installer"]["Log"];
            return log.rfind(kStarted, 0) == 0 ? log : kStarted + log;
        };
        {
            Host host;
            host.check();
            expect_sample(host, "missing");
        }
        {
            Host host;
            host.installed(kAll);
            host.index("7.2.0", "0.9.1", "3.1.0");
            host.check();
            expect_sample(host, "update_available");
            host.rig = SuiteBlock{"tracking", "EQ6-R is tracking. Stop tracking or disconnect it, then try again."};
            expect_sample(host, "blocked");
            host.rig.reset();
            host.versions("7.2.0", "0.9.1", "3.1.0");
            expect_sample(host, "up_to_date");
            host.versions("7.2.0", "0.9.0", "3.1.0");
            host.installer->state.state = "failed";
            host.transcript(log_of("put_back"));
            expect_sample(host, "put_back");
        }
        {
            // A new daemon in the middle of the run: the check is forgotten, the run is not.
            Host host;
            host.versions("7.2.0", "0.9.0", "3.1.0");
            host.installer->state.state = "running";
            host.journal(true);
            host.transcript(log_of("running"));
            expect_sample(host, "running");
            host.versions("7.2.0", "0.9.1", "3.1.0");
            host.installer->state.state = "idle";
            host.journal(false);
            host.transcript(log_of("succeeded"));
            expect_sample(host, "succeeded");
        }
        {
            Host host;
            host.installed(kAll);
            host.check();
            host.installer->state.state = "failed";
            host.transcript(log_of("failed"));
            expect_sample(host, "failed");
        }
    }

    {
        // case: an installed part with a newer version on the download server is an update, by dpkg's order
        const auto newer = [](const nlohmann::json& status) {
            std::vector<bool> parts;
            for (const auto& package : status["Packages"]) parts.push_back(package["UpdateAvailable"]);
            EXPECT(status["UpdateAvailable"] == (parts[0] || parts[1] || parts[2]));
            return parts;
        };
        using Parts = std::vector<bool>;
        Host host;
        host.versions("7.1.0", "0.9.0~~nightly", "3.10.0");
        EXPECT(newer(host.status()) == Parts({false, false, false}));  // unknown before a check
        host.index("7.1.0", "0.9.0", "3.9.0");
        EXPECT(newer(host.check()) == Parts({false, true, false}));
        EXPECT(host.status()["CanInstall"] == true);
        host.versions("7.2.0~~own", "0.9.0", "3.9.0");  // a newer one of their own stays
        EXPECT(newer(host.status()) == Parts({false, false, false}));
        EXPECT(host.status()["BlockedCode"] == "nothing_missing");
        host.installed({"openastroara-server"});  // a part that is not there is missing, not old
        host.index("7.1.0", "0.9.1", "3.1.0");
        EXPECT(newer(host.check()) == Parts({false, true, false}));
        EXPECT(host.status()["Missing"].size() == 2);
        // Of the other channel nothing is known.
        host.installer->channel = UpdateChannel::Beta;
        EXPECT(newer(host.status()) == Parts({false, false, false}));
        // After a check that failed either.
        host.installer->channel = UpdateChannel::Stable;
        host.installer->fetch_failure = FetchFailure::NoInternet;
        EXPECT(newer(host.check()) == Parts({false, false, false}));
    }

    {
        // case: an Ara Server from before the suite install counts as not on the download server
        for (const auto& [version, counts] :
             {std::pair{"0.8.9", false}, {"0.9.0~~", true}, {"0.9.0~beta1", true}, {"0.9.0", true}}) {
            Host host;
            host.index("7.1.0", version, "3.1.0");
            const auto status = host.check();
            EXPECT(status["Packages"][1]["LatestVersion"].is_null() != counts);
            EXPECT((status["BlockedCode"] == "not_on_server") != counts);
        }
        Host host;
        host.versions("7.1.0", "0.8.0", "3.1.0");
        host.index("7.1.0", "0.8.9", "3.1.0");
        EXPECT(host.check()["UpdateAvailable"] == false);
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
        // What was read for one channel says nothing about the other: a time without a version would say that the
        // download server does not have the part.
        const auto unchecked = [&host] {
            const auto now = host.status();
            return now["Packages"][1]["LatestVersion"].is_null() && now["CheckedAt"].is_null() &&
                   now["CheckError"].is_null() && now["CheckErrorCode"].is_null() && now["CanInstall"] == true;
        };
        host.installer->channel = UpdateChannel::Beta;
        EXPECT(unchecked());
        host.installer->fetch_failure = FetchFailure::NoInternet;
        EXPECT(host.check()["CheckErrorCode"] == "no_internet");
        host.installer->channel = UpdateChannel::Stable;
        EXPECT(unchecked());
        host.installer->channel = UpdateChannel::Beta;
        host.installer->fetch_failure.reset();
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
            EXPECT(status["CheckErrorCode"] == code);
            EXPECT(status["BlockedCode"] == code);
            // The technical reason for a bug report, plain words for the page.
            EXPECT(status["BlockedText"].get<std::string>().find("scripted") == std::string::npos);
            EXPECT(status["CanInstall"] == false && status["CheckInProgress"] == false);
        }
        host.installer->fetch_failure.reset();
        const auto status = host.check();
        EXPECT(status["CheckError"].is_null() && status["CheckErrorCode"].is_null() && status["CanInstall"] == true);
        // With nothing missing it blocks nothing, but it is told.
        host.installed(kAll);
        host.installer->fetch_failure = FetchFailure::NoInternet;
        const auto complete = host.check();
        EXPECT(complete["CheckErrorCode"] == "no_internet" && complete["BlockedCode"] == "nothing_missing");
        host.transcript(kStartFailed);  // a run that failed can start again at a dark site
        EXPECT(host.status()["CanInstall"] == true);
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
        // case: a suite install waits for an Ara Server that works or gives no clear answer
        struct Answer {
            const char* what;
            const char* code;  // nullptr: free
            std::function<void(Host&)> make;
        };
        const auto says = [](const char* body, long status = 200) {
            return [body, status](Host& host) { host.ara_server_says(body, status); };
        };
        const std::vector<Answer> answers = {
            {"free", nullptr, says(R"({"busy":false,"reason":null})")},
            {"nobody listens", nullptr, [](Host&) {}},
            {"a plan runs", "busy", says(R"({"busy":true,"reason":"plan"})")},
            {"the mount tracks", "tracking", says(R"({"busy":true,"reason":"tracking"})")},
            {"no reason", "busy", says(R"({"busy":true})")},
            {"an older one", "busy", says("", 404)},
            {"an error that looks free", "busy", says(R"({"busy":false})", 500)},
            {"no JSON", "busy", says("busy:false")},
            {"another answer", "busy", says(R"({"ok":true})")},
            {"no answer in time", "busy",
             [](Host& host) {
                 host.ara_server.refuse_next(0);
                 host.ara_server.fail_next(1000);
             }},
        };
        for (const auto& answer : answers) {
            Host host;
            answer.make(host);
            const auto status = host.status();
            const auto want = answer.code == nullptr ? nlohmann::json(nullptr) : nlohmann::json(answer.code);
            if (status["BlockedCode"] != want) std::cerr << answer.what << ": " << status.dump(2) << "\n";
            EXPECT(status["BlockedCode"] == want);
            const auto asked = host.ara_server.requests();
            EXPECT(asked.size() == 1 && asked[0].method == "GET");
            EXPECT(asked[0].url == "http://127.0.0.1:5555/api/v1/server/busy");
            EXPECT(asked[0].timeout == std::chrono::seconds(2));
            if (answer.code == nullptr) {
                host.install();
                EXPECT(host.installer->starts == 1);
                EXPECT(host.ara_server.calls() == 2);  // again right before the start
            } else {
                EXPECT(status["BlockedText"] == host.install_refusal().second);
                EXPECT(host.installer->starts == 0);
            }
        }
    }

    {
        // case: something that works comes before a mount that only tracks, whoever says it
        const auto blocked = [](const char* own, const char* server_reason) {
            Host host;
            host.rig = SuiteBlock{own, "Own words."};
            host.ara_server_says(R"({"busy":true,"reason":")" + std::string(server_reason) + "\"}");
            const auto status = host.status();
            return std::pair<std::string, bool>(status["BlockedCode"], status["BlockedText"] == "Own words.");
        };
        EXPECT(blocked("tracking", "exposure") == std::pair(std::string("busy"), false));
        EXPECT(blocked("tracking", "tracking") == std::pair(std::string("tracking"), true));
        EXPECT(blocked("busy", "tracking") == std::pair(std::string("busy"), true));
        Host host;
        host.rig = SuiteBlock{"tracking", "Own words."};
        host.ara_server_says(R"({"busy":false,"reason":null})");
        EXPECT(host.status()["BlockedCode"] == "tracking");
    }

    {
        // case: Ara Server is asked only when there is something to install and no run is going
        Host host;
        int own = 0;
        const auto asks = [&](bool install = false) {
            own = 0;
            const int before = host.ara_server.calls();
            const alpacahttp::util::SuiteRigCheck rig = [&own] {
                ++own;
                return std::optional<SuiteBlock>();
            };
            if (install) {
                host.manager->install(rig);
            } else {
                host.manager->status(rig);
            }
            return std::pair(own, host.ara_server.calls() - before);
        };
        EXPECT(asks() == std::pair(1, 1));
        host.installed(kAll);
        EXPECT(asks() == std::pair(0, 0));  // nothing to do: nobody looks at the rig
        host.installer->state.state = "running";
        EXPECT(asks() == std::pair(1, 0));  // the helper asks this server for its own devices
        host.installer->state.state = "unavailable";
        EXPECT(asks() == std::pair(0, 0));
        host.installer->state.state = "idle";
        host.transcript(kStartFailed);
        EXPECT(asks(true) == std::pair(2, 1));  // before the start, and for the answer after it
        // A check that fails is an error and never a free rig.
        host.transcript(kStarted + kSucceeded);
        host.installed({"alpacabridge"});
        bool passed_on = false;
        try {
            host.manager->install([]() -> std::optional<SuiteBlock> { throw std::runtime_error("no answer"); });
        } catch (const std::runtime_error&) {
            passed_on = true;
        }
        EXPECT(passed_on && host.installer->starts == 1);
    }

    {
        // case: an update that was cut off is shown as going back until its repair is over
        Host host;
        host.versions("7.2.0", "0.9.0", "3.1.0");
        host.transcript(kStarted + kCutOff);
        host.journal(true);
        // The host starts again: this server is there before the repair unit has started the helper.
        const auto expect_going_back = [&](const char* step) {
            const auto status = host.status();
            const auto& installer = status["Installer"];
            EXPECT(installer["State"] == "running" && installer["PutBack"] == "running");
            EXPECT(installer["StartedAt"] == kStartedAt && installer["Step"] == step);
            EXPECT(installer["FailureCode"].is_null() && installer["Detail"] == "Putting the old versions back.");
            EXPECT(status["BlockedCode"] == "other_update_running");
            EXPECT(host.manager->running());
        };
        expect_going_back("install");
        host.installer->state.state = "running";
        host.transcript(kStarted + kCutOff + "=== PUT BACK: running t\n");
        expect_going_back("install");
        // Over: the helper has written its result and deleted its journal.
        host.transcript(kStarted + kCutOff + "=== PUT BACK: running t\n=== PUT BACK: done t\n" +
                        "=== RESULT: failure t code=interrupted The update was cut off. The old version is back.\n");
        host.journal(false);
        host.installer->state.state = "failed";
        auto status = host.status();
        EXPECT(status["Installer"]["State"] == "failed" && status["Installer"]["PutBack"] == "done");
        EXPECT(status["Installer"]["FailureCode"] == "interrupted" && status["CanInstall"] == true);
        EXPECT(!host.manager->running());
        // Over, and the full disk took no more lines.
        host.transcript(kStarted + kCutOff + "=== PUT BACK: running t\n");
        status = host.status();
        EXPECT(status["Installer"]["State"] == "failed" && status["Installer"]["PutBack"] == "failed");
        // The transcript was lost with the power: some hosts keep /var/log in memory.
        std::filesystem::remove(host.dir / "suite.log");
        host.installer->state.state = "idle";
        host.journal(true);
        status = host.status();
        EXPECT(status["Installer"]["State"] == "running" && status["Installer"]["PutBack"] == "running");
        // Cut off after the result was written: that one counts.
        host.transcript(kStarted + kSucceeded);
        EXPECT(host.status()["Installer"]["State"] == "succeeded");
    }

    {
        // case: a repair that does not begin is not waited for without end, and can be started
        Host host(kDefaultPackagesUrl, 0, std::chrono::seconds(0));
        host.versions("7.2.0", "0.9.0", "3.1.0");
        host.journal(true);
        for (const std::string& log :
             {kStarted + kCutOff, kStarted + kCutOff + "=== PUT BACK: running t\n", std::string()}) {
            host.transcript(log);
            const auto status = host.status();
            EXPECT(status["Installer"]["State"] == "failed" && status["Installer"]["PutBack"] == "failed");
            EXPECT(status["Installer"]["FailureCode"] == "interrupted");
            EXPECT(status["CanInstall"] == true && !host.manager->running());
        }
        host.install();
        EXPECT(host.installer->starts == 1);
        // Each one has its own time to wait.
        Host patient(kDefaultPackagesUrl, 0, std::chrono::hours(1));
        patient.journal(true);
        EXPECT(patient.manager->running());
        patient.journal(false);
        EXPECT(!patient.manager->running());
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
        // case: the suite helper and its unit name the packages, steps, codes and files that the daemon knows
        const std::string helper = read_file(repo_root / "debian/alpacabridge-suite-install");
        const std::string unit = read_file(repo_root / "debian/alpacabridge-suite.service");
        const std::string repair = read_file(repo_root / "debian/alpacabridge-suite-repair.service");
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
        // The journal is a file of root too, and what the repair unit looks for.
        const std::filesystem::path journal = alpacahttp::util::kSuiteJournalPath;
        EXPECT(helper.find("\nSTATE=" + journal.parent_path().string() + "\n") != std::string::npos);
        EXPECT(helper.find("\nJOURNAL=\"$STATE/" + journal.filename().string() + "\"\n") != std::string::npos);
        EXPECT(journal.parent_path().parent_path() == "/var/lib");
        EXPECT(unit.find("\nStateDirectory=" + journal.parent_path().filename().string() + "\n") != std::string::npos);
        EXPECT(repair.find("\nConditionPathExists=" + journal.string() + "\n") != std::string::npos);
        // The repair starts the same unit, before the two parts that must not run until it is over, and after a kill.
        EXPECT(repair.find("/usr/bin/systemctl start " + std::string(alpacahttp::util::kSuiteInstallerUnit) +
                           " && break;") != std::string::npos);
        EXPECT(repair.find("\nBefore=openastro-guider.service openastroara-server.service\n") != std::string::npos);
        EXPECT(unit.find("\nOnFailure=alpacabridge-suite-repair.service\n") != std::string::npos);
        // The marker lines, as the daemon reads them.
        EXPECT(helper.find("mark \"AlpacaBridge suite install started $started\"") != std::string::npos);
        for (const char* state : {"running", "done", "failed"}) {
            EXPECT(helper.find("mark \"PUT BACK: " + std::string(state) + " $(stamp)\"") != std::string::npos);
        }
        EXPECT(helper.find("\nARA_SERVER_MINIMUM='" + std::string(alpacahttp::util::kAraServerMinimum) + "'\n") !=
               std::string::npos);
        // Both sides call the same disk full.
        EXPECT(helper.find("\nSPARE_KB=" + std::to_string(alpacahttp::util::kSuiteSpareBytes / 1024) + "\n") !=
               std::string::npos);
        // Nothing is passed in, no step limit ends a dpkg run, and nothing starts it at boot.
        EXPECT(unit.find("\nExecStart=/usr/libexec/alpacabridge/suite-install\n") != std::string::npos);
        EXPECT(unit.find("\nTimeoutStartSec=infinity\n") != std::string::npos);
        EXPECT(unit.find("\n[Install]\n") == std::string::npos && repair.find("\n[Install]\n") == std::string::npos);
        for (const char* never : {"upgrade -", "dist-upgrade", "full-upgrade", "autoremove", "apt-get remove"}) {
            EXPECT(helper.find(never) == std::string::npos);
        }
        const std::string rules = read_file(repo_root / "debian/rules");
        EXPECT(rules.find("/usr/lib/systemd/system/" + std::string(alpacahttp::util::kSuiteInstallerUnit) + "\n") !=
               std::string::npos);
        EXPECT(rules.find("/usr/libexec/alpacabridge/suite-install\n") != std::string::npos);
        EXPECT(rules.find("/usr/lib/systemd/system/alpacabridge-suite-repair.service\n") != std::string::npos);
        EXPECT(rules.find("/usr/lib/systemd/system/multi-user.target.wants/alpacabridge-suite-repair.service\n") !=
               std::string::npos);
        EXPECT(rules.find("\tdh_installsystemd alpacabridge.service\n") != std::string::npos);
    }

    std::cout << "Suite install tests passed\n";
    return 0;
}
