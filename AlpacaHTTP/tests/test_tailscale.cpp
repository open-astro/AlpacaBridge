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

// Remote access (docs/remote-access.md): Tailscale's status, the helper's transcript, the manager's policy over
// scripted units, the socket, the endpoints, and the shipped helper, unit and sample answers. The helper itself runs
// in scripts/tests/test_tailscale_helper.py.

#include <alpacahttp/router.h>
#include <alpacahttp/suite_install.h>
#include <alpacahttp/tailscale.h>
#include <alpacahttp/util/error_mapping.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "test_assert.h"

namespace {

using alpacahttp::util::InstallerState;
using alpacahttp::util::is_tailscale_address;
using alpacahttp::util::kTailscaleActionCount;
using alpacahttp::util::kTailscaleActions;
using alpacahttp::util::parse_tailscale_status;
using alpacahttp::util::read_tailscale_socket;
using alpacahttp::util::SoftwareUpdateError;
using alpacahttp::util::TailscaleAction;
using alpacahttp::util::TailscaleManager;
using alpacahttp::util::TailscaleSettings;
using alpacahttp::util::UpdateChannel;
namespace ErrorCode = alpacahttp::util::ErrorCode;

const std::filesystem::path kRepoRoot = ALPACAHTTP_REPO_ROOT;
constexpr const char* kLan = "192.168.1.20";
constexpr const char* kTailnet = "100.64.0.9";
constexpr const char* kLink = "https://login.tailscale.com/a/0123456789abcdef";
constexpr const char* kStarted = "=== AlpacaBridge Tailscale on started 2027-01-01T20:00:00Z\n";

// What tailscaled 1.94.2 answers on a board that nobody linked, as far as it matters here.
nlohmann::json unlinked(const std::string& login_url = "") {
    return {{"Version", "1.94.2"},
            {"BackendState", "NeedsLogin"},
            {"AuthURL", login_url},
            {"TailscaleIPs", nullptr},
            {"Self", {{"DNSName", ""}, {"UserID", 0}, {"Online", false}}},
            {"CurrentTailnet", nullptr},
            {"User", nullptr}};
}

// A linked board, by the types of Tailscale's ipnstate.Status.
nlohmann::json linked(const std::string& backend_state = "Running") {
    return {
        {"BackendState", backend_state},
        {"HaveNodeKey", true},
        {"AuthURL", ""},
        {"TailscaleIPs", {"100.101.102.103", "fd7a:115c:a1e0::1"}},
        {"Self", {{"DNSName", "OpenAstro.tail1234.ts.net."}, {"UserID", 42}, {"KeyExpiry", "2027-07-01T00:00:00Z"}}},
        {"CurrentTailnet", {{"Name", "example.com"}}},
        {"User", {{"42", {{"ID", 42}, {"LoginName", "observer@example.com"}}}}}};
}

// The same board off or expired after a restart: Tailscale keeps the key, and its status says nothing of the account.
nlohmann::json restarted(const std::string& backend_state = "Stopped") {
    return {{"BackendState", backend_state},
            {"HaveNodeKey", true},
            {"AuthURL", ""},
            {"TailscaleIPs", nullptr},
            {"Self", {{"DNSName", ""}, {"UserID", 0}}},
            {"CurrentTailnet", nullptr},
            {"User", nullptr}};
}

nlohmann::json preferences(bool ssh = false) {
    return {{"RunSSH", ssh}, {"Config", {{"UserProfile", {{"ID", 42}, {"LoginName", "observer@example.com"}}}}}};
}

class FakeUnit final : public alpacahttp::util::SoftwareUpdateBackend {
public:
    int starts = 0;
    std::function<void()> on_start;
    InstallerState state;
    std::string fetch_url(const std::string&, std::chrono::milliseconds) override { return ""; }
    void start_installer() override {
        if (on_start) on_start();
        ++starts;
        state.state = "running";
    }
    InstallerState installer_state() override { return state; }
    UpdateChannel read_channel() override { return UpdateChannel::Stable; }
    void start_channel_switch(UpdateChannel) override {}
    InstallerState channel_switch_state() override { return {}; }
};

struct Board {
    std::filesystem::path dir;
    std::array<FakeUnit*, kTailscaleActionCount> units{};
    std::optional<nlohmann::json> tailscale;  // nullopt: nobody answers on the socket
    nlohmann::json prefs = preferences();
    int reads = 0;
    std::unique_ptr<TailscaleManager> manager;

    explicit Board(std::chrono::milliseconds name_lifetime = std::chrono::hours(1)) {
        std::string tmpl = (std::filesystem::temp_directory_path() / "tailscale-XXXXXX").string();
        EXPECT(::mkdtemp(tmpl.data()) != nullptr);
        dir = tmpl;
        TailscaleManager::Units owned;
        for (std::size_t i = 0; i < owned.size(); ++i) {
            auto unit = std::make_unique<FakeUnit>();
            units.at(i) = unit.get();
            owned.at(i) = std::move(unit);
        }
        manager = std::make_unique<TailscaleManager>(
            TailscaleSettings{(dir / "log").string(), (dir / "tailscaled").string(), name_lifetime}, std::move(owned),
            [this](const std::string& what) {
                if (what == "prefs") return std::optional<std::string>(prefs.dump());
                EXPECT(what == "status?peers=false");
                ++reads;
                return tailscale ? std::optional<std::string>(tailscale->dump()) : std::nullopt;
            });
    }
    ~Board() {
        std::error_code ignored;
        std::filesystem::remove_all(dir, ignored);
    }
    Board(const Board&) = delete;
    Board& operator=(const Board&) = delete;

    void write(const char* file, const std::string& text) const { std::ofstream(dir / file) << text; }
    FakeUnit& unit(TailscaleAction action) const { return *units.at(static_cast<std::size_t>(action)); }
    nlohmann::json status(const char* from = kLan) const { return manager->status(from); }
    int starts() const { return units[0]->starts + units[1]->starts + units[2]->starts; }
    // The error number of a refused action, 0 when it was accepted.
    std::int32_t perform(TailscaleAction action, bool update_running = false) const {
        try {
            manager->perform(action, update_running, kLan);
            return 0;
        } catch (const SoftwareUpdateError& e) {
            return e.alpaca_error();
        }
    }
};

std::string read_file(const std::filesystem::path& file) {
    std::ifstream in(file);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// One answer on a Unix socket, as tailscaled gives it. Returns the request.
std::string serve_once(const std::filesystem::path& path, const std::string& reply, const std::function<void()>& ask) {
    const int listener = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, path.c_str(), sizeof(address.sun_path) - 1);
    EXPECT(::bind(listener, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
    EXPECT(::listen(listener, 1) == 0);
    std::string request;
    std::thread server([&]() {
        const int client = ::accept(listener, nullptr, nullptr);
        std::array<char, 4096> buffer{};
        const auto got = ::recv(client, buffer.data(), buffer.size(), 0);
        if (got > 0) request.assign(buffer.data(), static_cast<std::size_t>(got));
        static_cast<void>(::send(client, reply.data(), reply.size(), MSG_NOSIGNAL));
        ::close(client);
    });
    ask();
    server.join();
    ::close(listener);
    return request;
}

alpacahttp::Response send(alpacahttp::Router& router, const std::string& method, const std::string& path,
                          const std::string& host = "localhost", const std::string& from = kLan) {
    alpacahttp::Request request;
    EXPECT(request.parse(method + " " + path + " HTTP/1.1\r\nHost: " + host + "\r\nContent-Length: 2\r\n\r\n{}"));
    request.set_remote_address(from);
    return router.route(request, 1);
}

}  // namespace

int main() {
    {
        // case: the status gives the shared sample answers
        const auto samples =
            nlohmann::json::parse(read_file(kRepoRoot / "AlpacaHTTP" / "tests" / "fixtures" / "tailscale_status.json"));
        Board board;
        EXPECT(board.status() == samples["not_installed"]);

        board.unit(TailscaleAction::On).state.state = "running";
        board.write("log", std::string(kStarted) + "=== STEP: install 2027-01-01T20:00:01Z\n");
        EXPECT(board.status() == samples["installing"]);

        board.unit(TailscaleAction::On).state.state = "idle";
        board.write("log", std::string(kStarted) +
                               "=== RESULT: failure 2027-01-01T20:00:09Z code=no_internet This computer has no "
                               "internet connection.\n");
        EXPECT(board.status() == samples["failed_install"]);

        board.write("log", std::string(kStarted) + "=== RESULT: success 2027-01-01T20:00:09Z\n");
        board.tailscale = unlinked(kLink);
        EXPECT(board.status() == samples["needs_login"]);

        board.tailscale = linked();
        auto connected = board.status(kTailnet);
        EXPECT(connected["KeyExpiresAt"] == 1814400000);
        EXPECT(connected == samples["connected"]);

        board.tailscale = linked("Stopped");
        EXPECT(board.status() == samples["off_linked"]);

        board.tailscale.reset();
        board.write("tailscaled", "");
        EXPECT(board.status() == samples["not_answering"]);

        board.tailscale = unlinked(kLink);
        board.prefs = preferences(true);
        EXPECT(board.status() == samples["needs_login_hidden"]);
    }

    {
        // case: every state of Tailscale has its own word
        Board board;
        const auto state = [&board]() { return board.status()["State"].get<std::string>(); };
        board.write("tailscaled", "");
        EXPECT(state() == "not_answering");
        board.tailscale = unlinked();
        EXPECT(state() == "off");
        board.tailscale = linked("Starting");
        EXPECT(state() == "connecting");
        // Started without internet, a linked board that is on says "NoState" until it has reached the server.
        board.tailscale = restarted("NoState");
        EXPECT(state() == "connecting" && board.status()["Linked"] == true);
        board.tailscale = linked("NeedsMachineAuth");
        EXPECT(state() == "needs_approval");
        board.tailscale = linked("NeedsLogin");
        EXPECT(state() == "expired");
        (*board.tailscale)["AuthURL"] = kLink;
        EXPECT(state() == "needs_login" && board.status()["Linked"] == true);
        // While the helper connects, a board without a link yet is not "off".
        board.unit(TailscaleAction::On).state.state = "running";
        board.write("log", std::string(kStarted) + "=== STEP: connect 2027-01-01T20:00:01Z\n");
        board.tailscale = unlinked();
        EXPECT(state() == "connecting");
        board.tailscale.reset();
        EXPECT(state() == "connecting");
        board.unit(TailscaleAction::Unlink).state.state = "unavailable";
        EXPECT(state() == "unavailable");
    }

    {
        // case: a status that Tailscale did not write is none, and odd fields read as empty
        for (const char* none : {"", "no json", "[]", "{}", R"({"BackendState":7})"}) {
            EXPECT(!parse_tailscale_status(none));
        }
        const auto odd = parse_tailscale_status(
            R"({"BackendState":"Running","HaveNodeKey":"yes","AuthURL":[],"TailscaleIPs":[1,"100.64.0.1"],"Self":3})");
        EXPECT(odd && !odd->linked && odd->login_url.empty() && odd->account.empty());
        EXPECT(odd->addresses == std::vector<std::string>{"100.64.0.1"});

        auto tagged = linked();
        tagged["User"] = nlohmann::json::object();
        EXPECT(parse_tailscale_status(tagged.dump())->account == "example.com");
    }

    {
        // case: only a plain https address becomes a login link
        const std::string long_link = "https://" + std::string(600, 'a');
        for (const std::string& bad :
             {std::string("javascript:alert(1)"), std::string("http://login.tailscale.com/a/1"),
              std::string("https://a b"), std::string("https://a\n"), long_link}) {
            EXPECT(parse_tailscale_status(unlinked(bad).dump())->login_url.empty());
        }
        EXPECT(parse_tailscale_status(unlinked(kLink).dump())->login_url == kLink);
    }

    {
        // case: the account of a linked board is named after a restart too
        Board board;
        for (const char* backend_state : {"Stopped", "NeedsLogin"}) {
            board.tailscale = restarted(backend_state);
            EXPECT(board.status()["Linked"] == true && board.status()["Account"] == "observer@example.com");
            EXPECT(board.status()["DnsName"].is_null());
        }
        board.tailscale = unlinked();
        EXPECT(board.status()["Account"].is_null());
    }

    {
        // case: no login link is given while Tailscale SSH is on, and every action still works
        for (const auto action : {TailscaleAction::On, TailscaleAction::Off, TailscaleAction::Unlink}) {
            Board board;
            board.tailscale = unlinked(kLink);
            EXPECT(board.status()["LoginUrl"] == kLink);
            board.prefs = preferences(true);
            EXPECT(board.status()["State"] == "needs_login" && board.status()["LoginUrl"].is_null());
            EXPECT(board.perform(action) == 0 && board.unit(action).starts == 1);
        }
        Board expired;
        expired.prefs = preferences(true);
        expired.tailscale = linked("NeedsLogin");
        (*expired.tailscale)["AuthURL"] = kLink;
        EXPECT(expired.status()["State"] == "expired" && expired.status()["LoginUrl"].is_null());
        expired.tailscale = linked("Stopped");
        (*expired.tailscale)["AuthURL"] = kLink;
        EXPECT(expired.status()["State"] == "off");
        EXPECT(expired.perform(TailscaleAction::Off) == 0 && expired.starts() == 1);
    }

    {
        // case: a status without readable preferences is no answer
        Board board;
        board.tailscale = unlinked(kLink);
        for (const auto& prefs : {nlohmann::json::object(), nlohmann::json("no")}) {
            board.prefs = prefs;
            EXPECT(board.status()["State"] == "not_answering" && board.status()["LoginUrl"].is_null());
        }
        EXPECT(board.perform(TailscaleAction::Off) == 0 && board.starts() == 1);
    }

    {
        // case: a board whose unlink did not reach the server is off and still linked
        Board board;
        board.prefs["LoggedOut"] = true;
        for (const char* backend_state : {"Stopped", "NeedsLogin"}) {
            board.tailscale = restarted(backend_state);
            EXPECT(board.status()["State"] == "off" && board.status()["Linked"] == true);
        }
        // Its key is still good, so on connects it to the same account and unlink can be tried again.
        EXPECT(board.perform(TailscaleAction::Unlink) == 0 && board.starts() == 1);
    }

    {
        // case: a page that came through Tailscale is known as such also when Tailscale does not answer
        Board board;
        board.write("tailscaled", "");
        EXPECT(board.status(kTailnet)["ViaTailscale"] == true && board.status(kLan)["ViaTailscale"] == false);
    }

    {
        // case: a key that never expires is told from an expiry that is not known
        auto node = linked();
        node["Self"].erase("KeyExpiry");
        EXPECT(parse_tailscale_status(node.dump())->key_never_expires);
        node["Self"]["KeyExpiry"] = "0001-01-01T00:00:00Z";  // Go's way to write no time
        EXPECT(parse_tailscale_status(node.dump())->key_never_expires);
        EXPECT(!parse_tailscale_status(linked().dump())->key_never_expires);
        EXPECT(!parse_tailscale_status(restarted().dump())->key_never_expires);
        EXPECT(!parse_tailscale_status(unlinked().dump())->key_never_expires);
    }

    {
        // case: a cut-off run is reported, and no error once the board is connected
        Board board;
        board.write("log", kStarted);
        EXPECT(board.status()["ErrorCode"] == "interrupted");
        board.write("log", "=== RESULT: failure 2027-01-01T20:00:09Z code=made_up Words.\n");
        EXPECT(board.status()["ErrorCode"] == "internal" && board.status()["ErrorText"] == "Words.");
        board.unit(TailscaleAction::Off).state.state = "running";
        EXPECT(board.status()["ErrorCode"].is_null() && board.status()["Action"] == "off");
        board.unit(TailscaleAction::Off).state.state = "idle";
        board.tailscale = linked();
        EXPECT(board.status()["ErrorCode"].is_null());
    }

    {
        // case: an action that is done already, or runs, starts nothing and succeeds
        Board board;
        EXPECT(board.perform(TailscaleAction::Off) == 0 && board.perform(TailscaleAction::Unlink) == 0);
        for (const auto& node : {linked(), linked("Starting"), linked("NeedsMachineAuth"), unlinked(kLink)}) {
            board.tailscale = node;
            EXPECT(board.perform(TailscaleAction::On) == 0);
        }
        board.tailscale = restarted();
        EXPECT(board.perform(TailscaleAction::Off) == 0);
        EXPECT(board.starts() == 0);

        board.unit(TailscaleAction::On).state.state = "running";
        EXPECT(board.perform(TailscaleAction::On) == 0);
        EXPECT(board.perform(TailscaleAction::Off) == ErrorCode::INVALID_OPERATION);
        EXPECT(board.starts() == 0);
    }

    {
        // case: each action starts its own unit when there is something to do
        struct Row {
            TailscaleAction action;
            nlohmann::json tailscale;
        };
        for (const Row& row :
             {Row{TailscaleAction::On, unlinked()}, Row{TailscaleAction::On, restarted()},
              Row{TailscaleAction::On, linked("NeedsLogin")}, Row{TailscaleAction::Off, linked()},
              Row{TailscaleAction::Off, unlinked(kLink)}, Row{TailscaleAction::Unlink, linked()},
              Row{TailscaleAction::Unlink, restarted()}, Row{TailscaleAction::Unlink, unlinked(kLink)}}) {
            Board board;
            board.tailscale = row.tailscale;
            EXPECT(board.perform(row.action) == 0);
            EXPECT(board.unit(row.action).starts == 1 && board.starts() == 1);
        }
    }

    {
        // case: a Tailscale that does not answer is never taken for off
        for (const auto action : {TailscaleAction::On, TailscaleAction::Off, TailscaleAction::Unlink}) {
            Board board;
            board.write("tailscaled", "");
            EXPECT(board.perform(action) == 0);
            EXPECT(board.unit(action).starts == 1);
        }
    }

    {
        // case: turning on waits for an update, turning off does not
        Board board;
        EXPECT(board.perform(TailscaleAction::On, true) == ErrorCode::INVALID_OPERATION && board.starts() == 0);
        board.tailscale = linked();
        EXPECT(board.perform(TailscaleAction::Off, true) == 0 && board.starts() == 1);
        EXPECT(!board.manager->turning_on());
        board.unit(TailscaleAction::On).state.state = "running";
        EXPECT(board.manager->turning_on());
    }

    {
        // case: a second client cannot start another action while one is being started
        Board board;
        std::int32_t second = 0;
        board.unit(TailscaleAction::On).on_start = [&]() { second = board.perform(TailscaleAction::Unlink); };
        EXPECT(board.perform(TailscaleAction::On) == 0);
        EXPECT(second == ErrorCode::INVALID_OPERATION && board.starts() == 1);
    }

    {
        // case: an installation without the units refuses every action
        Board board;
        for (auto* unit : board.units) unit->state.state = "unavailable";
        for (const auto action : {TailscaleAction::On, TailscaleAction::Off, TailscaleAction::Unlink}) {
            EXPECT(board.perform(action) == ErrorCode::NOT_IMPLEMENTED);
        }
        EXPECT(board.starts() == 0);
    }

    {
        // case: only Tailscale's own address ranges count as coming through it
        for (const char* inside : {"100.64.0.0", "100.127.255.255", "fd7a:115c:a1e0::1", "fd7a:115c:a1e0:ffff::1"}) {
            EXPECT(is_tailscale_address(inside));
        }
        for (const char* outside :
             {"100.63.255.255", "100.128.0.0", "192.168.1.2", "fd7a:115c:a1e1::1", "fe80::1", "", "x"}) {
            EXPECT(!is_tailscale_address(outside));
        }
        // Some providers use the same range, so it counts only while Tailscale is connected.
        Board board;
        board.tailscale = restarted();
        EXPECT(board.status(kTailnet)["ViaTailscale"] == false);
        board.tailscale = linked();
        EXPECT(board.status(kLan)["ViaTailscale"] == false);
    }

    {
        // case: the board's own name is asked for once in its lifetime
        Board board;
        board.tailscale = linked();
        EXPECT(board.manager->own_dns_name() == "openastro.tail1234.ts.net");
        board.tailscale.reset();
        EXPECT(board.manager->own_dns_name() == "openastro.tail1234.ts.net" && board.reads == 1);

        Board impatient{std::chrono::milliseconds(0)};
        EXPECT(impatient.manager->own_dns_name().empty());
        impatient.tailscale = linked();
        EXPECT(impatient.manager->own_dns_name() == "openastro.tail1234.ts.net");
        impatient.tailscale.reset();  // one slow answer takes nothing away
        EXPECT(impatient.manager->own_dns_name() == "openastro.tail1234.ts.net");
        impatient.tailscale = linked("Stopped");
        EXPECT(impatient.manager->own_dns_name().empty());
    }

    {
        // case: the socket is asked under the name that Tailscale answers to, and only a whole answer counts
        const Board board;
        const auto path = board.dir / "sock";
        std::optional<std::string> body;
        const auto ask = [&]() {
            body = read_tailscale_socket(path.string(), std::chrono::seconds(5), "status?peers=false");
        };
        const std::string request =
            serve_once(path, "HTTP/1.1 200 OK\r\nContent-Length: 2\r\nConnection: close\r\n\r\n{}", ask);
        EXPECT(body == "{}");
        EXPECT(request.rfind("GET /localapi/v0/status?peers=false HTTP/1.1\r\n", 0) == 0);
        EXPECT(request.find("Host: local-tailscaled.sock\r\n") != std::string::npos);

        std::filesystem::remove(path);
        serve_once(path, "HTTP/1.1 403 Forbidden\r\nContent-Length: 2\r\nConnection: close\r\n\r\n{}", ask);
        EXPECT(!body);
        std::filesystem::remove(path);
        const std::string endless(2 * 1024 * 1024, 'x');
        serve_once(path, "HTTP/1.1 200 OK\r\nConnection: close\r\n\r\n" + endless, ask);
        EXPECT(!body);
        std::filesystem::remove(path);
        ask();
        EXPECT(!body);
    }

    {
        // case: the tailscale endpoints answer, start the unit and keep updates waiting
        alpacahttp::Router router;
        const auto json_of = [&router](const std::string& method, const std::string& path, const char* from = kLan) {
            const auto response = send(router, method, path, "localhost", from);
            EXPECT(response.status_code() == 200);
            return nlohmann::json::parse(response.body());
        };
        EXPECT(json_of("GET", "/management/v1/tailscale/status")["ErrorNumber"] == ErrorCode::NOT_IMPLEMENTED);

        Board board;
        FakeUnit* unit = &board.unit(TailscaleAction::On);
        board.tailscale = linked();
        router.set_tailscale_manager(std::move(board.manager));
        auto updater = std::make_unique<FakeUnit>();
        FakeUnit* update = updater.get();
        router.set_software_update_manager(std::make_unique<alpacahttp::util::SoftwareUpdateManager>(
            alpacahttp::util::SoftwareUpdateSettings{"1.0.0", "", "alpacabridge", "", ""}, std::move(updater)));
        auto installer = std::make_unique<FakeUnit>();
        FakeUnit* suite = installer.get();
        router.set_suite_install_manager(std::make_unique<alpacahttp::util::SuiteInstallManager>(
            alpacahttp::util::SuiteInstallSettings{"", (board.dir / "dpkg").string(), (board.dir / "suite").string(), 0,
                                                   (board.dir / "journal").string()},
            std::move(installer), std::make_unique<FakeUnit>(), nullptr));

        auto json = json_of("GET", "/management/tailscale/status?ClientTransactionID=77", kTailnet);
        EXPECT(json["ErrorNumber"] == 0 && json["ClientTransactionID"] == 77);
        EXPECT(json["Value"]["State"] == "connected" && json["Value"]["ViaTailscale"] == true);
        EXPECT(json_of("POST", "/management/v1/tailscale/bogus")["ErrorNumber"] == ErrorCode::INVALID_VALUE);

        board.tailscale = unlinked();
        for (FakeUnit* other : {update, suite}) {
            other->state.state = "running";
            EXPECT(json_of("POST", "/management/v1/tailscale/on")["ErrorNumber"] == ErrorCode::INVALID_OPERATION);
            EXPECT(unit->starts == 0);
            other->state.state = "idle";
        }
        unit->on_start = []() { throw std::runtime_error("no bus"); };
        json = json_of("POST", "/management/v1/tailscale/on");
        EXPECT(json["ErrorNumber"] == ErrorCode::DRIVER_ERROR);
        EXPECT(json["ErrorMessage"] == "Remote access (internal): no bus");
        unit->on_start = nullptr;
        json = json_of("PUT", "/management/v1/tailscale/on");
        EXPECT(json["ErrorNumber"] == 0 && json["Value"]["Action"] == "on" && unit->starts == 1);

        for (const char* path :
             {"/management/v1/update/install", "/management/v1/update/channel", "/management/v1/suite/install"}) {
            json = json_of("POST", path);
            EXPECT(json["ErrorNumber"] == ErrorCode::INVALID_OPERATION);
            EXPECT(json["ErrorMessage"].get<std::string>().rfind("Remote access is being turned on", 0) == 0);
        }
        EXPECT(update->starts == 0 && suite->starts == 0);
    }

    {
        // case: the Host check lets in the board's own Tailscale name and no other
        alpacahttp::Router router;
        Board board;
        board.tailscale = linked();
        router.set_tailscale_manager(std::move(board.manager));
        router.set_host_check_enabled(true);
        const auto code = [&router](const std::string& host) {
            return send(router, "GET", "/management/v1/tailscale/status", host).status_code();
        };
        EXPECT(code("openastro.tail1234.ts.net:6800") == 200);
        EXPECT(code("OpenAstro.tail1234.ts.net") == 200);
        EXPECT(code("other.tail1234.ts.net") == 403);
        EXPECT(code("evil.example") == 403);
        // So an operator who comes by that name may save the allowed hosts, and is not told to be locked out.
        const auto save = [&router](const std::string& host) {
            const std::string body = R"({"HostCheckEnabled":true,"AllowedHosts":"scope.example"})";
            alpacahttp::Request request;
            EXPECT(request.parse("PUT /management/v1/description HTTP/1.1\r\nHost: " + host +
                                 "\r\nContent-Type: application/json\r\nContent-Length: " +
                                 std::to_string(body.size()) + "\r\n\r\n" + body));
            return router.route(request, 1).status_code();
        };
        EXPECT(save("openastro.tail1234.ts.net:6800") == 200);
        router.set_host_check_enabled(false);
        EXPECT(save("evil.example") == 400);
        EXPECT(board.reads >= 1);
    }

    {
        // case: helper, unit and daemon name the same actions, steps, codes and files
        const std::string helper = read_file(kRepoRoot / "debian" / "alpacabridge-tailscale");
        const std::string unit = read_file(kRepoRoot / "debian" / "alpacabridge-tailscale@.service");
        const auto in_helper = [&helper](const std::string& text) { return helper.find(text) != std::string::npos; };
        EXPECT(in_helper(std::string("LOG=") + alpacahttp::util::kTailscaleLogPath + "\n"));
        EXPECT(unit.find("ExecStart=/usr/libexec/alpacabridge/tailscale %i\n") != std::string::npos);
        EXPECT(unit.find("LogsDirectory=alpacabridge-tailscale\n") != std::string::npos);
        EXPECT(unit.find("\nKillMode=mixed\n") != std::string::npos);  // dpkg is not stopped in the middle
        EXPECT(unit.find("\n[Install]") == std::string::npos);
        for (std::size_t i = 0; i < kTailscaleActionCount; ++i) {
            EXPECT(in_helper(std::string("\n    ") + kTailscaleActions.at(i) + ") "));
            EXPECT(alpacahttp::util::kTailscaleUnits.at(i) ==
                   std::string("alpacabridge-tailscale@") + kTailscaleActions.at(i) + ".service");
        }
        EXPECT(in_helper("step install\n") && in_helper("step connect\n"));

        // Every code the helper can give passes the daemon's list.
        std::size_t codes = 0;
        for (auto at = helper.find("fail "); at != std::string::npos; at = helper.find("fail ", at + 1)) {
            const std::string code = helper.substr(at + 5, helper.find_first_of(" \n", at + 5) - at - 5);
            if (code.find_first_not_of("abcdefghijklmnopqrstuvwxyz_") != std::string::npos || code.empty()) continue;
            if (helper.compare(at + 5 + code.size(), 2, " \"") != 0) continue;
            alpacahttp::util::TailscaleTranscript transcript;
            transcript.read_line("=== RESULT: failure 2027-01-01T20:00:09Z code=" + code + " Words");
            EXPECT(transcript.failure_code == code && transcript.failure_text == "Words");
            ++codes;
        }
        EXPECT(codes >= 12);
    }

    std::cout << "All Tailscale tests passed" << std::endl;
    return 0;
}
