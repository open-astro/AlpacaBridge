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

#pragma once

// Test-only: each telescope driver over its roster fake, for the fake ConformU server (fake_conformu_server.cpp, #2078
// slice 6). One factory per telescope row that is not Sky-Watcher (conformu_skywatcher_factory.h keeps its own, two
// fakes behind one driver), each guarded by the FAKE_CONFORMU_<VENDOR> macro the server's CMake sets when that vendor
// is built. Each fake is a function-local static, built when its row is served, so it outlives every driver the server
// builds. It lives here, not in AlpacaHTTP, so the vendor headers stay out of AlpacaHTTP (scripts/check_layering.py).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/task_clock.h>

#include <memory>

#ifdef FAKE_CONFORMU_CELESTRON
#include <alpacacore/vendor/celestron/celestron_cgx_telescope_driver.h>
#include <alpacacore/vendor/celestron/celestron_telescope_driver.h>

#include "fake_celestron_aux_tcp_adapter.h"
#include "fake_celestron_cgx_mount.h"
#include "fake_celestron_handset.h"
#include "fake_mount_server.h"
#endif
#ifdef FAKE_CONFORMU_SYNSCAN
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>

#include "fake_mount_server.h"
#include "fake_synscan_handset.h"
#endif
#ifdef FAKE_CONFORMU_BISQUE
#include <alpacacore/vendor/bisque/bisque_telescope_driver.h>

#include "fake_bisque_mount.h"
#include "fake_mount_server.h"
#endif
#ifdef FAKE_CONFORMU_ONSTEP
#include <alpacacore/vendor/onstep/onstep_telescope_driver.h>

#include "fake_mount_server.h"
#include "fake_onstep_mount.h"
#endif
#ifdef FAKE_CONFORMU_ZWO
#include <alpacacore/vendor/zwo/zwo_telescope_driver.h>

#include "fake_zwo_mount.h"
#endif
#ifdef FAKE_CONFORMU_IOPTRON
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>

#include "fake_ioptron_mount.h"
#endif

#ifdef FAKE_CONFORMU_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_telescope_driver.h>

#include "alpaca_upstream_script.h"
#endif

namespace alpacacore::test::conformu {

#ifdef FAKE_CONFORMU_REMOTEALPACA
inline std::unique_ptr<TelescopeDriver> make_remotealpaca_telescope(int device_number) {
    static AlpacaUpstreamScript upstream(AlpacaUpstreamScript::Kind::Telescope);
    static FakeHttpClient http;
    static const bool installed = [] {
        upstream.enable_mount_motion();
        upstream.install(http);
        return true;
    }();
    (void)installed;
    vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 32323;
    return vendor::remotealpaca::create_remotealpaca_telescope(device_number, config, http.client(), {},
                                                               util::default_task_clock());
}
#endif

#ifdef FAKE_CONFORMU_IOPTRON
// The HAE16 EQ (":MountInfo#" 0012) in ConformU mode: it answers from the shared motion model (#2614), so a GOTO
// takes its travel time and Park reports parked.
inline FakeIoptronMount& ioptron_mount() {
    static FakeIoptronMount mount("0012", FakeIoptronMount::conformu_motion_config());
    return mount;
}
// The driver over the fake's loopback TCP port, with the made-up Sydney Opera House site (never a real site).
inline std::unique_ptr<TelescopeDriver> make_ioptron_telescope(int device_number) {
    vendor::ioptron::ConnectionInfo connection;
    connection.type = vendor::ioptron::ConnectionType::Network;
    connection.host = "127.0.0.1";
    connection.tcp_port = ioptron_mount().port();
    return vendor::ioptron::create_ioptron_telescope_with_site(device_number, connection, -33.856784, 151.215297, 42.0,
                                                               /*sync_time_on_connect=*/true);
}
#endif

// The hand-controller rows (#2692): the handset fake in ConformU mode behind a FakeMountServer on loopback TCP, the
// driver on the real task clock and the made-up Sydney Opera House site (never a real site). The handset is declared
// first, so it outlives the server that holds its responder.
#ifdef FAKE_CONFORMU_CELESTRON
template <typename Transport>
struct CgxHost {
    FakeMountMotionModel::Config config;
    Transport transport;
    CgxHost() { transport.use_motion_model(config); }
};

template <typename Transport>
inline CgxHost<Transport>& cgx_host() {
    static CgxHost<Transport> host;
    return host;
}

inline std::unique_ptr<TelescopeDriver> make_cgx_telescope(int device_number) {
    auto& host = cgx_host<FakeCelestronCgxMount>();
    vendor::celestron::CelestronCgxConnectionInfo info;
    info.port_path = host.transport.slave_path();
    info.site_latitude_degrees = host.config.latitude_degrees;
    info.site_longitude_degrees = host.config.longitude_degrees;
    info.site_elevation_meters = 42.0;
    return vendor::celestron::create_celestron_cgx_telescope(device_number, info);
}

inline std::unique_ptr<TelescopeDriver> make_cgx_tcp_telescope(int device_number) {
    auto& host = cgx_host<FakeCelestronAuxTcpAdapter>();
    vendor::celestron::CelestronCgxConnectionInfo info;
    info.host = "127.0.0.1";
    info.tcp_port = host.transport.port();
    info.site_latitude_degrees = host.config.latitude_degrees;
    info.site_longitude_degrees = host.config.longitude_degrees;
    info.site_elevation_meters = 42.0;
    return vendor::celestron::create_celestron_cgx_telescope(device_number, info);
}

struct NexStarHost {
    FakeCelestronHandset handset{util::default_task_clock(), FakeCelestronHandset::conformu_motion_config()};
    FakeMountServer server{handset.responder()};

    NexStarHost() {
        handset.model_id.store(FakeCelestronHandset::kCpcModel);
        handset.pier_side.store('0');              // A fork on a wedge has no German-equatorial pier sides.
        handset.goto_stops_tracking.store(false);  // The CGX-L firmware quirk does not define the CPC model.
    }
};
inline NexStarHost& nexstar_mount() {
    static NexStarHost host;
    return host;
}
inline std::unique_ptr<TelescopeDriver> make_nexstar_telescope(int device_number) {
    vendor::celestron::ConnectionInfo connection;
    connection.type = vendor::celestron::ConnectionType::Network;
    connection.host = "127.0.0.1";
    connection.tcp_port = nexstar_mount().server.port();
    return vendor::celestron::create_celestron_telescope_with_site(
        device_number, connection, -33.856784, 151.215297, 42.0, /*sync_time_on_connect=*/true,
        vendor::celestron::CelestronAlignmentSetting::Equatorial);
}
#endif

#ifdef FAKE_CONFORMU_SYNSCAN
struct SynScanHost {
    FakeSynScanHandset handset{util::default_task_clock(), FakeSynScanHandset::conformu_motion_config()};
    FakeMountServer server{handset.responder()};
};
inline SynScanHost& synscan_mount() {
    static SynScanHost host;
    return host;
}
inline std::unique_ptr<TelescopeDriver> make_synscan_telescope(int device_number) {
    vendor::synscan::ConnectionInfo connection;
    connection.type = vendor::synscan::ConnectionType::Network;
    connection.host = "127.0.0.1";
    connection.tcp_port = synscan_mount().server.port();
    return vendor::synscan::create_synscan_telescope_with_site(device_number, connection,
                                                               vendor::synscan::SynScanVersion::V4, -33.856784,
                                                               151.215297, 42.0, /*sync_time_on_connect=*/true);
}
#endif

#ifdef FAKE_CONFORMU_BISQUE
// The TheSkyX responder in ConformU mode (#2697) behind a FakeMountServer on loopback TCP: a GOTO, a park and a home
// take their travel time and a DirectGuide holds its reply for its move, as TheSkyX's synchronous MoveTelescope does.
// The driver runs on the real task clock with the made-up Sydney Opera House site (never a real site). The mount is
// declared first, so it outlives the server that holds its responder.
struct BisqueHost {
    FakeBisqueMount mount{FakeBisqueMount::conformu_motion_config()};
    FakeMountServer server{mount.responder()};
    BisqueHost() { mount.guide_holds_for_pulse = true; }
};
inline BisqueHost& bisque_mount() {
    static BisqueHost host;
    return host;
}
inline std::unique_ptr<TelescopeDriver> make_bisque_telescope(int device_number) {
    vendor::bisque::ConnectionInfo connection;
    connection.host = "127.0.0.1";
    connection.tcp_port = bisque_mount().server.port();
    return vendor::bisque::create_bisque_telescope_with_site(device_number, connection, -33.856784, 151.215297, 42.0);
}
#endif

#ifdef FAKE_CONFORMU_ONSTEP
// The OnStepX mount fake (#2692) in ConformU mode behind a FakeMountServer on loopback TCP: a GOTO takes its travel
// time, a MoveAxis ends at the firmware's guide time limit, Park and FindHome are reached. The focuser, rotator and
// switch rows keep their OnStepXController (conformu_focuser_factories.h). The driver runs on the real task clock with
// the made-up Sydney Opera House site (never a real site). The mount is declared first, so it outlives the server that
// holds its responder.
struct OnStepMountHost {
    FakeOnStepMount mount;
    FakeMountServer server{mount.responder()};
};
inline OnStepMountHost& onstep_mount() {
    static OnStepMountHost host;
    return host;
}
inline std::unique_ptr<TelescopeDriver> make_onstep_telescope(int device_number) {
    vendor::onstep::ConnectionInfo connection;
    connection.type = vendor::onstep::ConnectionType::Network;
    connection.host = "127.0.0.1";
    connection.tcp_port = onstep_mount().server.port();
    connection.response_timeout_ms = 2000;
    return vendor::onstep::create_onstep_telescope_with_site(device_number, connection, -33.856784, 151.215297, 42.0,
                                                             /*sync_time_on_connect=*/true);
}
#endif

#ifdef FAKE_CONFORMU_ZWO
// The stateful ZWO AM mount (FakeZwoMount, #2692) in ConformU mode on loopback TCP: it answers from the shared motion
// model on the real clock, so a GOTO takes its travel time and a jog and a guide pulse move their axis. The driver
// runs on the real task clock with the made-up Sydney Opera House site (never a real site).
inline FakeZwoMount& zwo_mount() {
    static FakeZwoMount mount(util::default_task_clock(), FakeZwoMount::conformu_motion_config());
    return mount;
}
inline std::unique_ptr<TelescopeDriver> make_zwo_telescope(int device_number) {
    vendor::zwo::ConnectionInfo connection;
    connection.type = vendor::zwo::ConnectionType::Network;
    connection.host = "127.0.0.1";
    connection.tcp_port = zwo_mount().port();
    connection.response_timeout_ms = 2000;
    return vendor::zwo::create_zwo_telescope_with_site(device_number, connection, -33.856784, 151.215297, 42.0,
                                                       /*sync_time_on_connect=*/true);
}
#endif

}  // namespace alpacacore::test::conformu
