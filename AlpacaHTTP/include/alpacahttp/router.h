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

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/camera_driver.h>
#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/covercalibrator_driver.h>
#include <alpacacore/device_registry.h>
#include <alpacacore/dome_driver.h>
#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/rotator_driver.h>
#include <alpacacore/safetymonitor_driver.h>
#include <alpacacore/switch_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/host_clock.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacahttp/config.h>
#include <alpacahttp/software_update.h>
#include <alpacahttp/suite_install.h>
#include <alpacahttp/tailscale.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <map>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "request.h"
#include "response.h"
#include "version.h"
#include "wifi_manager.h"

namespace alpacahttp {

class DeviceCall;  // src/http/device_call.h: one Device API call, built per request
class PersistedConfigStore;  // src/http/persisted_config_store.h: config/registered_devices.json
class SecretStore;           // src/http/secret_store.h: config/secrets.json (issue #3195)
class ClientConnectionLedger;  // src/http/client_connection_ledger.h: per-client Connected bookkeeping
class Router;
struct ManagementRoute;

// open-astro#2648: one known sub-path of a sub-routed management row (wifi/{sub}, update/{sub}, suite/{sub},
// tailscale/{sub}) and the verbs it accepts. `sub` is the tail; a tail written "prefix/{arg}" is every tail that starts
// "prefix/".
struct ManagementSubRoute {
    const char* sub;
    unsigned verbs;
};

struct RouteMatch {
    std::string device_type;
    std::uint32_t device_number = 0;
    // A device method, or the tail of a management path (logfiles/<name>, wifi/<sub>, update/<sub>, suite/<sub>,
    // tailscale/<sub>).
    std::string method_name;
    // open-astro#2485: the management route table row the path matched, null for a device path.
    const ManagementRoute* management = nullptr;
    // #574: set when the path's device number is not all digits, or doesn't
    // fit in a uint32_t (either overflowed to a wrapped value, or the digit
    // string itself overflowed even a 64-bit parse). device_type and
    // method_name are still populated from the match so handle_device can
    // report a specific 400 instead of falling through to a device lookup
    // against the wrapped/default device_number.
    bool device_number_invalid = false;
};

// open-astro#2485: one row of the management route table (Router::management_routes()). parse_route() matches
// the path against it and handle_management() applies, in order: the origin guard when it runs before the verb
// check, the verb check, the guard when it runs after it, then the handler.
struct ManagementRoute {
    static constexpr unsigned kVerbGet = 1U << 0;
    static constexpr unsigned kVerbPost = 1U << 1;
    static constexpr unsigned kVerbPut = 1U << 2;
    static constexpr unsigned kVerbDelete = 1U << 3;
    static constexpr unsigned kVerbOther = 1U << 4;  // a verb Request::parse_method does not know

    // reject_cross_origin_request() (decision 0007). It passes every GET.
    enum class Guard : std::uint8_t {
        None,
        BeforeVerbCheck,  // every request but a GET, a wrong verb included
        AfterVerbCheck,   // an accepted verb only: the logfiles collection, where a wrong verb is answered 405
    };
    // The answer to a verb the route does not accept (decision 0007 rule 13).
    enum class WrongVerb : std::uint8_t {
        AlpacaText,        // an Alpaca-defined path: 400 with a text/plain message (#1508)
        MethodNotAllowed,  // an AlpacaBridge-only path: 405, Allow and InvalidOperation (#2484)
    };
    using Handler = Response (*)(Router&, const Request&, const RouteMatch&, std::uint32_t server_tx_id);
    // Matches a path with a tail and stores the tail; null for an exact path.
    using TailMatcher = bool (*)(const std::string& path, std::string& tail);

    const char* path;   // "/management/v1/<name>", or "/api"; a tail is written {name}
    const char* alias;  // the unversioned spelling
    TailMatcher tail;
    unsigned verbs;
    Guard guard;
    const char* guard_what;  // names the route in the 403 message
    WrongVerb wrong_verb;
    const char* wrong_verb_message;
    // open-astro#674: synctime echoes a ClientTransactionID sent only in the JSON body on every reply.
    bool body_transaction_id;
    Handler handler;
    // open-astro#2648: a sub-routed row lists its known sub-paths. Their verbs replace `verbs` in the verb check
    // and the Allow header; a tail not listed reaches the handler, which answers the unknown path.
    std::span<const ManagementSubRoute> subs = {};
};

class Router {
public:
    Router();
    ~Router();

    // open-astro#2485: the management route table; public so test_route_table can walk it.
    static const std::vector<ManagementRoute>& management_routes();

    // open-astro#664: a hook that adds descriptors to the catalog before
    // load_persisted_devices() runs, so a ConfigSource::Persisted device can
    // see them. Router() (above) delegates to this with an empty hook;
    // production never passes one -- only tests, which need a descriptor the
    // built-in registration functions don't provide, use it.
    using CatalogExtension = std::function<void(alpacacore::catalog::DeviceCatalog&)>;
    explicit Router(const CatalogExtension& extend_catalog);
    // As above, knowing the HTTP port the server listens on before the saved
    // devices load, so a proxied device configured on this server is refused
    // there too (decision 0023 rule 4). The Server passes its configured port.
    Router(const CatalogExtension& extend_catalog, std::uint16_t listen_port);
    // As above, with the clock that stamps and ages the per-client Connected
    // registrations (issue #1764; steady_clock::now() when empty). Only tests
    // pass one; the clock must outlive the Router.
    using ClientClock = std::function<std::chrono::steady_clock::time_point()>;
    Router(const CatalogExtension& extend_catalog, std::uint16_t listen_port, ClientClock client_clock);

    // The catalog register_device_from_config() and sanitize_device_config()
    // consult, also served at GET /management/v1/devicecatalog. Non-const: tests add descriptors to it
    // directly via alpacahttp::test_catalog helpers.
    alpacacore::catalog::DeviceCatalog& catalog() { return catalog_; }

    // Where GET /management/v1/attacheddevices reads serial ports (#2312): the
    // real /dev and /sys unless a test points it at a fake tree. Set before
    // the router serves requests; it is not locked.
    void set_attached_device_roots(alpacacore::catalog::AttachedDeviceRoots roots) {
        attached_device_roots_ = std::move(roots);
    }

    void set_server_info(std::string server_name, std::string manufacturer, std::string manufacturer_version,
                         std::string location, std::string profile_name = "");
    void set_config_path(std::string config_path);
    // open-astro#289: whether a client's Telescope.UTCDate write may step the
    // host clock when the kernel reports it undisciplined (no NTP/RTC).
    void set_sync_system_clock_from_clients(bool enabled) { host_clock_.set_enabled(enabled); }
    bool sync_system_clock_from_clients() const { return host_clock_.enabled(); }

    // Test-only seam (open-astro#302): replace the host clock with one whose
    // four probes are fakes (adjtimex, clock_settime, the sysfs RTC read and
    // the RTC write), so every path that sets the clock -- the UTCDate PUT
    // (#289) and the synctime POST (#2479) -- and the connect-time warning can
    // be driven in a test without touching the real system clock. Both
    // paths set the clock, write the RTC and latch HostClockTrust inside
    // HostClock, so a test asserts all three through these hooks.
    //
    // open-astro#399: this replaces only the clock's PROBES, in place. The
    // HostClock object is never destroyed, so -- unlike the version that
    // swapped the whole object -- there is no rule about calling it before
    // the router serves a request or before Server::start(). A request thread
    // or the RTC probe thread mid-call cannot be left holding a freed object.
    //
    // Everything that is not a probe therefore carries over on its own: the
    // syncSystemClockFromClients setting AND the step latches (stepped_,
    // step_failed_). The latches describe what has happened to the HOST
    // clock, which changing how the driver reads that clock does not undo, so
    // a test that steps the clock and then re-installs hooks still sees
    // ClockSource == "client". A test that wants a clean slate wants a new
    // Router.
    void set_host_clock_hooks(
        alpacacore::util::HostClock::IsSynchronizedFn is_synchronized, alpacacore::util::HostClock::SetTimeFn set_time,
        alpacacore::util::HostClock::HasRtcFn has_rtc = [] { return false; },
        alpacacore::util::HostClock::WriteRtcFn write_rtc =
            [](std::string&, std::string&) { return alpacacore::util::HostClock::RtcWrite::NoDevice; });

    // open-astro#670: test seam for the wall clock GET /management/v1/synctime
    // reports. Production never sets it; the default is system_clock::now.
    //
    // open-astro#675: safe to call while requests are being served, like
    // set_host_clock_hooks() (#399). The clock lives in an immutable snapshot
    // that a request copies under a mutex and calls with the lock released, so
    // a replacement never destroys the callable a request thread is inside.
    using NowFn = std::function<std::chrono::system_clock::time_point()>;
    void set_now_fn(NowFn now_fn);

    // open-astro#314: re-run the hardware-RTC probe and cache the answer.
    // Called from the server's RTC probe thread, never from a request path
    // and never from the reactor: the
    // probe is an I2C transaction on a bus-attached RTC and can block for the
    // adapter timeout, and the connect initiator it used to sit on is timed
    // against the 1 s STANDARD target.
    void refresh_rtc_probe() { host_clock_.refresh_rtc(); }

    // open-astro#547: the client-silence motion watchdog's configured
    // interval. Defaults to AlpacaCore's kClientSilenceStopInterval (30 s,
    // util/motion_policy.h); Server sets it from Config at construction. An
    // atomic, not a mutex: read every ~1 s by the timer thread, written at
    // most once at startup (and by tests), so a lock would buy nothing.
    void set_motion_watchdog_interval(std::chrono::milliseconds interval) {
        motion_watchdog_ms_.store(interval.count(), std::memory_order_relaxed);
    }
    std::chrono::milliseconds motion_watchdog_interval() const {
        return std::chrono::milliseconds(motion_watchdog_ms_.load(std::memory_order_relaxed));
    }

    // open-astro#776: how long PUT Connected=true waits for a connect task.
    void set_connect_wait_limit(std::chrono::milliseconds limit) {
        connect_wait_limit_ms_.store(limit.count(), std::memory_order_relaxed);
    }
    std::chrono::milliseconds connect_wait_limit() const {
        return std::chrono::milliseconds(connect_wait_limit_ms_.load(std::memory_order_relaxed));
    }

    void set_disconnect_wait_limit_for_test(std::chrono::milliseconds limit) {
        disconnect_wait_limit_ms_.store(limit.count(), std::memory_order_relaxed);
    }

    // open-astro#1660: how long PUT SlewToCoordinates / SlewToTarget wait for
    // Slewing to clear. Kept under 100 s, the ASCOM Alpaca client's long-call
    // timeout, so the client sees our answer and not its own timeout.
    void set_sync_slew_wait_limit(std::chrono::milliseconds limit) {
        sync_slew_wait_limit_ms_.store(limit.count(), std::memory_order_relaxed);
    }
    std::chrono::milliseconds sync_slew_wait_limit() const {
        return std::chrono::milliseconds(sync_slew_wait_limit_ms_.load(std::memory_order_relaxed));
    }

    // open-astro#1705: Server::stop() sets this before it joins the workers so
    // a worker in the sync-slew, connect or disconnect wait leaves it at once; start()
    // clears it, so a restart waits as before.
    void set_stopping(bool stopping) { stopping_.store(stopping, std::memory_order_relaxed); }
    bool stopping() const { return stopping_.load(std::memory_order_relaxed); }

    // open-astro#392: extra names route() accepts as a request's Host, on
    // top of the built-in ones (IP literals, localhost, this machine's name,
    // *.local, *.home.arpa, *.internal). An entry with a leading dot is a
    // suffix (".lan" allows "lan" and every "*.lan"); entries are normalized
    // like the Host header and empty ones dropped. Replaces the previous list.
    // Server sets it from Config at construction; PUT /management/v1/description
    // (AllowedHosts) calls it too, after the self-lockout, env-fixed and
    // cross-origin checks: when the check is on, a rebound page cannot get a
    // request past it, and cross-origin writes are refused with 403.
    void set_allowed_hosts(const std::vector<std::string>& hosts);

    // http.host_check_enabled: whether route() applies the Host allowlist at
    // all. Off by default, so a request is not refused for its Host name; the
    // Origin==Host cross-origin guard does not depend on it. Lock-free, so it
    // may be flipped while requests run; the next request sees the new value.
    void set_host_check_enabled(bool enabled) { host_check_enabled_.store(enabled, std::memory_order_release); }

    // discovery.port as saved (#1509): the server's value at start, then the
    // value a PUT saved. The description reports it and the web UI edits it;
    // the responder binds the saved port only at the next restart.
    void set_discovery_port(std::uint16_t port) { discovery_port_.store(port, std::memory_order_release); }
    // Decision 0023 rule 4: the HTTP port this server listens on, on every
    // address (the listener binds the wildcard). A proxied device's factory and
    // its Connect read it through BindContext::listen_addresses to refuse an
    // upstream that is this server. 0 means not known yet (no check). The
    // Server sets the port it bound, which differs from the configured one when
    // that was 0.
    void set_listen_port(std::uint16_t port) { listen_port_->store(port, std::memory_order_release); }

    // open-astro#547: check every registered telescope for client silence
    // during motion and stop any that have gone quiet past the configured
    // interval. Called once a second from the server's existing low-
    // frequency timer thread (open-astro#314's rtc_probe_thread_, retasked
    // to tick this too) -- never from the reactor (get_slewing()/
    // abort_slew() are mount I/O, up to the transport timeout) and never
    // while holding any router lock (it takes only each driver's own
    // mutex_, so calling it under a router lock would be a new, undocumented
    // lock-order edge). open-astro#2771: it first stops every axis whose
    // MoveAxis lease ran out, on every tick and whatever the interval is
    // (<= 0 disables only the silence watchdog).
    void run_motion_watchdogs(std::chrono::steady_clock::time_point now);

    // open-astro#2419: watch the host realtime clock for a step against the
    // monotonic clock, and util::HostClockTrust::trusted() for its false ->
    // true edge, and hand either to every registered telescope's
    // on_host_clock_changed(), so a mount that keeps its own clock re-syncs
    // it. A step also latches HostClockTrust (something set the clock). Called
    // on every tick of the same timer thread as run_motion_watchdogs(),
    // before it and whatever the watchdog interval is; `sys` and `mono` are
    // that tick's two clock readings, so a test feeds synthetic pairs. Only
    // that thread touches the detector state.
    void check_host_clock(std::chrono::system_clock::time_point sys, std::chrono::steady_clock::time_point mono);

    // Software update (docs/software-update.md): the manager behind
    // /management/v1/update/*. Server installs one over the production
    // backend; tests inject one over a scripted backend. Without it the
    // endpoints answer NOT_IMPLEMENTED, like restart without its callback.
    void set_software_update_manager(std::unique_ptr<util::SoftwareUpdateManager> manager);

    // Suite install (docs/suite-install.md): the manager behind
    // /management/v1/suite/*, installed the same way.
    void set_suite_install_manager(std::unique_ptr<util::SuiteInstallManager> manager);

    // Remote access (docs/remote-access.md): the manager behind
    // /management/v1/tailscale/*, installed the same way. With the Host check
    // on, its own_dns_name() is an allowed Host.
    void set_tailscale_manager(std::unique_ptr<util::TailscaleManager> manager);

    // Set shutdown callback (called when shutdown endpoint is requested)
    void set_shutdown_callback(std::function<void()> callback);
    // Set restart callback (called when restart endpoint is requested)
    void set_restart_callback(std::function<void()> callback);

    // Test seam: holds the log archive lock so a test can observe the busy answer.
    std::unique_lock<std::mutex> hold_log_archive_lock_for_test() {
        return std::unique_lock<std::mutex>(log_archive_mutex_);
    }

    // Cancel the pending delayed shutdown/restart callback and join its thread.
    // Server::~Server() calls this first, so the callback (which reaches the
    // Server) cannot run after teardown starts (open-astro#1739). One-way:
    // delayed_cancelled_ never resets, so the Router starts no further delayed callback.
    void cancel_delayed_callback();
    std::size_t delayed_thread_count_for_test() {
        std::lock_guard<std::mutex> lock(delayed_mutex_);
        return delayed_threads_.size();
    }

    // Test seam (#2897): the device dispatch without the route table's method and verb
    // gate, so a test reaches each per-type dispatcher's answer for a method it does not
    // serve. Through route() no request gets there (test_route_table check C).
    Response dispatch_device_method_for_test(std::shared_ptr<alpacacore::AlpacaDriver> device,
                                             const std::string& method_name, const DeviceCall& call) {
        return dispatch_device_method(std::move(device), method_name, call);
    }

    // Route request and generate response
    Response route(const Request& request, std::uint32_t server_transaction_id);

private:
    // open-astro#664: populated in the constructor, before load_persisted_devices().
    alpacacore::catalog::DeviceCatalog catalog_;
    alpacacore::catalog::AttachedDeviceRoots attached_device_roots_;

    // Set and copied under callback_mutex_: a setter may run while a handler reads.
    std::function<void()> shutdown_callback_;
    std::function<void()> restart_callback_;
    std::mutex callback_mutex_;

    // The 100 ms delayed shutdown/restart callback. A second request while one
    // is waiting out the delay is dropped; once its callback runs, a later
    // request (a restart can repeat) starts a new thread. A thread sets its
    // `finished` flag after the callback returns; the next start joins and drops
    // finished threads, and cancel_delayed_callback() joins the rest.
    void start_delayed_callback(std::function<void()> callback);
    std::mutex delayed_mutex_;
    std::condition_variable delayed_cv_;
    bool delayed_cancelled_ = false;
    bool delayed_pending_ = false;
    struct DelayedThread {
        std::thread thread;
        std::shared_ptr<std::atomic<bool>> finished;
    };
    std::vector<DelayedThread> delayed_threads_;

    // open-astro#392: normalized allowed_hosts entries, replaced wholesale by
    // set_allowed_hosts() and read by every request; the lock guards only the
    // pointer copy. machine_hostname_ is set once in the constructor.
    std::shared_ptr<const std::vector<std::string>> allowed_hosts_ = std::make_shared<const std::vector<std::string>>();
    mutable std::mutex allowed_hosts_mutex_;
    std::atomic<bool> host_check_enabled_{false};
    std::atomic<std::uint16_t> discovery_port_{Config::kDefaultDiscoveryPort};
    // Shared with the listen_addresses source a proxied device keeps, so the
    // driver never reads a destroyed Router.
    std::shared_ptr<std::atomic<std::uint16_t>> listen_port_ = std::make_shared<std::atomic<std::uint16_t>>(0);
    // Serializes a description PUT's validate, persist and apply, so two
    // writes cannot interleave and leave the file and memory disagreeing.
    // route() never takes it.
    std::mutex description_write_mutex_;
    // Serialises the log archive build (GET /management/v1/logfiles?download),
    // taken with try_lock so a second request is refused, not queued.
    std::mutex log_archive_mutex_;
    std::string machine_hostname_;

    // open-astro#547.
    std::atomic<std::chrono::milliseconds::rep> motion_watchdog_ms_{
        std::chrono::duration_cast<std::chrono::milliseconds>(alpacacore::util::kClientSilenceStopInterval).count()};

    // open-astro#776.
    std::atomic<bool> stopping_{false};
    std::atomic<std::chrono::milliseconds::rep> connect_wait_limit_ms_{60000};
    std::atomic<std::chrono::milliseconds::rep> disconnect_wait_limit_ms_{8000};
    std::atomic<std::chrono::milliseconds::rep> sync_slew_wait_limit_ms_{90000};

    // True while a networkadapters search runs: it holds one of the shared workers for the finder's whole
    // listen, so concurrent searches could pin the pool (decision 0007, surface 2 resource budget).
    std::atomic<bool> network_adapter_search_{false};

    // Lazily constructed on first /management/v1/wifi/* request so setups
    // without NetworkManager (or without a wifi adapter) pay no cost.
    // Persists its state (regulatory country) under the same relative
    // "config" dir as registered_devices.json.
    std::unique_ptr<util::WifiManager> wifi_manager_;
    std::mutex wifi_manager_init_mutex_;
    util::WifiManager& wifi_manager();

    // Set once at construction by Server (or a test), read by every
    // /management/v1/update/* request; the manager serializes internally.
    std::unique_ptr<util::SoftwareUpdateManager> software_update_;
    std::unique_ptr<util::SuiteInstallManager> suite_install_;  // the same for /management/v1/suite/*
    std::unique_ptr<util::TailscaleManager> tailscale_;         // and for /management/v1/tailscale/*

    // Parse route from path
    RouteMatch parse_route(const std::string& path);

    // Convert device type string to enum
    alpacacore::DeviceType string_to_device_type(const std::string& type_str) const;

    // Handle management endpoints
    Response handle_management(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id);
    Response handle_root(const Request& request, std::uint32_t server_tx_id);
    Response handle_description(const Request& request, std::uint32_t server_tx_id);
    Response handle_api_versions(const Request& request, std::uint32_t server_tx_id);
    Response handle_build_info(const Request& request, std::uint32_t server_tx_id);
    Response handle_configured_devices(const Request& request, std::uint32_t server_tx_id);
    std::string device_change_message(std::string success, bool save_failed, std::string warning = {}) const;
    Response handle_configure_device(const Request& request, std::uint32_t server_tx_id);
    // GET /management/v1/faileddevices (web UI extension).
    Response handle_failed_devices(const Request& request, std::uint32_t server_tx_id);
    // open-astro#664: GET /management/v1/devicecatalog, serving catalog_json::describe_json(catalog_).
    Response handle_device_catalog(const Request& request, std::uint32_t server_tx_id);
    Response handle_thermal_cameras(const Request& request, std::uint32_t server_tx_id);
    Response handle_attached_cameras(const Request& request, std::uint32_t server_tx_id);
    // open-astro#2312: GET /management/v1/attacheddevices, every detected serial,
    // HID and camera device with the catalog entries it could be; opens no serial port.
    Response handle_attached_devices(const Request& request, std::uint32_t server_tx_id);
    // GET /management/v1/networkadapters?vendor=celestron: the adapters a vendor's finder hears announce
    // themselves on the LAN (the SkyPortal WiFi beacon), for the web form's "Find adapter" button. The finder
    // blocks for its whole listen (5 s for the SkyPortal) on this worker, with no router lock held; one search
    // runs at a time, and a second request meanwhile is refused at once (network_adapter_search_).
    Response handle_network_adapters(const Request& request, std::uint32_t server_tx_id);
    Response handle_remove_device(const Request& request, std::uint32_t server_tx_id);
    // open-astro#2057: in-place telescope optics update (apertureDiameter, focalLength), no re-registration.
    Response handle_update_device(const Request& request, std::uint32_t server_tx_id);
    Response handle_shutdown(const Request& request, std::uint32_t server_tx_id);
    Response handle_restart(const Request& request, std::uint32_t server_tx_id);
    Response handle_sync_time(const Request& request, std::uint32_t server_tx_id);
    std::shared_ptr<const NowFn> current_now_fn() const;
    // WiFi manager (see docs/wifi-manager-design.md); match.method_name
    // carries the sub-endpoint (status/scan/profiles/connect/ap/country/radio)
    // and, for profile deletes, the UUID.
    Response handle_wifi(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id);
    // Software update (docs/software-update.md); match.method_name carries
    // the sub-endpoint (status/check/install).
    Response handle_software_update(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id);
    // Suite install (docs/suite-install.md); match.method_name carries the
    // sub-endpoint (status/check/install).
    Response handle_suite_install(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id);
    // Remote access (docs/remote-access.md); the same.
    Response handle_tailscale(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id);
    Response handle_log_level(const Request& request, std::uint32_t server_tx_id);
    Response handle_logs(const Request& request, std::uint32_t server_tx_id);
    Response handle_log_files_list(const Request& request, std::uint32_t server_tx_id);
    Response handle_log_file_item(const Request& request,
                                  const std::string& filename,
                                  std::uint32_t server_tx_id);
    Response handle_static_file(const Request& request);
    Response handle_setup(const Request& request, std::uint32_t server_tx_id);

    // Handle device endpoints
    Response handle_device(const Request& request, const RouteMatch& match, std::uint32_t server_tx_id);
    
    // Dispatch device method calls
    Response dispatch_device_method(std::shared_ptr<alpacacore::AlpacaDriver> device, const std::string& method_name,
                                    const DeviceCall& call);

    // open-astro#274: where a device config came from decides what a failed
    // validation rule means. A config arriving over
    // /management/v1/configuredevice can still be corrected by the caller, so
    // it is rejected. One already on disk cannot: dropping it removes the
    // device from the registry, and /management/v1/configureddevices -- the
    // web UI's only source of devices -- then cannot show it, leaving no way
    // to edit the entry that is at fault. Persisted configs are registered
    // anyway and left for the driver's connect-time guard to refuse.
    class DeviceBeingReplaced;  // router.cpp
    // Issue #4021: the devices (lowercase type, number) that a configuredevice, removedevice or updatedevice call is
    // changing now. Only DeviceEdit (router.cpp) uses these; the mutex is a leaf, held for no work.
    class DeviceEdit;
    using EditedDevice = std::pair<std::string, int>;
    std::mutex device_edits_mutex_;
    std::condition_variable device_edit_ended_;
    std::set<EditedDevice> device_edits_;
    enum class ConfigSource : std::uint8_t { Api, Persisted };

    //
    // \p learned_config, when given, receives the keys the registration worked
    // out about the device that the entry does not yet carry (a ZWO camera's
    // serialNumber, cameraName and uniqueId, #914). The caller stores them
    // with the entry: this function never writes the persisted list itself,
    // because the API path has not added the entry to it yet. \p warning, when
    // given, receives the bind hook's warnings for a device that registered (#1969).
    // \p replaces, when given, is the stored entry an edit moves here: it is no
    // peer of the new device.
    bool register_device_from_config(const nlohmann::json& config, std::string& error_message,
                                     ConfigSource source = ConfigSource::Api, nlohmann::json* learned_config = nullptr,
                                     std::string* warning = nullptr, const nlohmann::json* replaces = nullptr);

    nlohmann::json sanitize_device_config(const nlohmann::json& config) const;
    // Loads persisted_store_ once, then registers its entries, prunes the
    // stores keyed by uniqueId, adopts legacy state and applies power-on state.
    // Called from the constructor only, so the list is loaded before any request
    // routes; no handler calls it (issue #2483).
    void load_persisted_devices();

    nlohmann::json build_description_payload() const;
    
    // Dispatch telescope-specific method calls
    Response dispatch_telescope_method(std::shared_ptr<alpacacore::TelescopeDriver> telescope,
                                       const std::string& method_name, const DeviceCall& call);

    Response dispatch_camera_method(std::shared_ptr<alpacacore::CameraDriver> camera, const std::string& method_name,
                                    const DeviceCall& call);

    Response dispatch_switch_method(std::shared_ptr<alpacacore::SwitchDriver> sw, const std::string& method_name,
                                    const DeviceCall& call);

    Response dispatch_filterwheel_method(std::shared_ptr<alpacacore::FilterWheelDriver> filterwheel,
                                         const std::string& method_name, const DeviceCall& call);

    Response dispatch_focuser_method(std::shared_ptr<alpacacore::FocuserDriver> focuser, const std::string& method_name,
                                     const DeviceCall& call);

    Response dispatch_rotator_method(std::shared_ptr<alpacacore::RotatorDriver> rotator, const std::string& method_name,
                                     const DeviceCall& call);

    Response dispatch_dome_method(std::shared_ptr<alpacacore::DomeDriver> dome, const std::string& method_name,
                                  const DeviceCall& call);

    Response dispatch_covercalibrator_method(std::shared_ptr<alpacacore::CoverCalibratorDriver> covercalibrator,
                                             const std::string& method_name, const DeviceCall& call);

    Response dispatch_observingconditions_method(
        std::shared_ptr<alpacacore::ObservingConditionsDriver> observingconditions, const std::string& method_name,
        const DeviceCall& call);

    Response dispatch_safetymonitor_method(std::shared_ptr<alpacacore::SafetyMonitorDriver> safetymonitor,
                                           const std::string& method_name, const DeviceCall& call);

    void add_clock_fields(nlohmann::json& desc) const;
    void warn_if_clock_undisciplined(alpacacore::AlpacaDriver& device) const;

    // open-astro#444: a client-set site coordinate (SiteLatitude, SiteLongitude
    // or SiteElevation PUT) is written through to the device's persisted
    // entry in config/registered_devices.json, so a location that only ever
    // arrives from a client (a phone's GPS through an app, a gpsd feed) is
    // still there after a restart. Called only after the driver has accepted
    // the value. `key` is the persisted camelCase field name. A persisted
    // entry whose `learnSiteFromClient` is false is left alone; an unchanged
    // value is not re-saved; a device with no persisted entry is a no-op.
    void persist_client_site(const std::shared_ptr<const alpacacore::AlpacaDriver>& device, const char* key,
                             double value);

    // True while `device` is still the DeviceRegistry's driver for its
    // type/number. Straggler requests that fetched the shared_ptr before a
    // removedevice must not re-insert registry/op-mutex entries for it —
    // nothing would ever reap them (PR #164 review of issue #162).
    static bool device_is_current(const std::shared_ptr<alpacacore::AlpacaDriver>& device);
    void retire_device(alpacacore::AlpacaDriver& device);

    // Per-client Connected bookkeeping (issues #160, #2521); src/http/client_connection_ledger.h.
    std::unique_ptr<ClientConnectionLedger> client_ledger_;

    // config/registered_devices.json (issue #2481); src/http/persisted_config_store.h.
    std::unique_ptr<PersistedConfigStore> persisted_store_;
    // config/secrets.json (issue #3195, decision 0004 rule 5): the Secret fields persisted_store_ never holds.
    std::unique_ptr<SecretStore> secret_store_;
    // The keys of the fields with `role` the catalog declares for `config`'s vendor and type; empty when it declares
    // none or does not know the pair.
    std::vector<std::string> field_keys(const nlohmann::json& config, alpacacore::catalog::Role role) const;
    // Fills each Secret field `config` leaves out or sends empty with the value stored for its unique ID, and drops
    // an empty one with nothing stored: an edit that does not retype a key keeps it.
    void fill_stored_secrets(nlohmann::json& config) const;
    // `config` as a client may see it: the password in each Url field is masked (decision 0007 rule 8).
    nlohmann::json with_masked_passwords(nlohmann::json config) const;
    // Puts the stored password back into each Url field `config` sends masked, as the edit form does. The key of a
    // field whose address is not the one the password was saved for, or for which none is stored; else empty.
    std::string fill_stored_url_passwords(nlohmann::json& config) const;
    // Stores the non-empty Secret fields of a device that registered. False when the file could not be written.
    bool store_secrets(const nlohmann::json& config);
    // A driver can outlive this Router in the device registry, so its connect-time store goes through this.
    struct LearnedConfigSink {
        std::mutex mutex;
        Router* router = nullptr;
    };
    std::shared_ptr<LearnedConfigSink> learned_sink_ = std::make_shared<LearnedConfigSink>();
    // Merges @p learned into the stored entry of @p driver, which was made from the config @p entry, then saves. Not
    // when the stored entry now names another unit than @p entry and @p learned do.
    void store_learned_config(const std::weak_ptr<const alpacacore::AlpacaDriver>& driver, const nlohmann::json& entry,
                              const nlohmann::json& learned);

    // #1969: what the bind hook said about a device that did register (a ZWO
    // camera that learned no identity), keyed by type and number, shown as
    // RegistrationWarning in configureddevices. Set by each registration, erased
    // by removedevice. A leaf lock: nothing else is taken or called under it.
    mutable std::mutex registration_warnings_mutex_;
    std::map<std::pair<alpacacore::DeviceType, int>, std::string> registration_warnings_;
    void set_registration_warning(alpacacore::DeviceType type, int device_number, std::string warning);
    std::string registration_warning(alpacacore::DeviceType type, int device_number) const;

    mutable std::mutex server_info_mutex_;
    std::string server_name_ = "AlpacaHTTP";
    std::string manufacturer_ = "AlpacaHTTP";
    // Default version - will be overridden by set_server_info() which uses alpacahttp::kVersion
    // This fallback uses the version constant from version.h (which comes from VERSION file via CMake)
    std::string manufacturer_version_ = alpacahttp::kVersion;
    std::string location_;
    std::string profile_name_;
    std::string config_path_;

    // Thread-safe; owns the "has a client stepped the clock" state (#289).
    //
    // BY VALUE since open-astro#399. It was a unique_ptr so the test seam
    // could swap the whole object in, which meant the seam destroyed
    // something request threads (and, since #314, the RTC probe thread) might
    // be inside. The seam now replaces the clock's hooks in place, so nothing
    // needs to be swapped -- and holding it by value also restores
    // const-propagation, which a unique_ptr silently drops: a const Router
    // method could reach a non-const HostClock through the pointer.
    alpacacore::util::HostClock host_clock_;
    // open-astro#2419: check_host_clock()'s state, touched only by the
    // server's timer thread (or a test standing in for it).
    alpacacore::util::HostClockStepDetector host_clock_step_detector_;
    bool host_clock_was_trusted_ = false;
    // open-astro#675: replaced wholesale by set_now_fn(), never mutated; see
    // current_now_fn().
    std::shared_ptr<const NowFn> now_fn_ =
        std::make_shared<const NowFn>([] { return std::chrono::system_clock::now(); });
    mutable std::mutex now_fn_mutex_;
};

} // namespace alpacahttp
