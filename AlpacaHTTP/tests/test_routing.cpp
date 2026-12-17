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

#include "test_routing_support.h"

int main() {
    run_host_time_zone();
    std::cout << "Testing routing...\n";

    alpacahttp::Router router;

    run_paths_and_camera_images(router);

    alpacahttp::Request request;

    // Test management endpoint parsing
    std::string test_request = "GET /management/v1/description HTTP/1.1\r\n\r\n";
    EXPECT(request.parse(test_request));
    EXPECT(request.path() == "/management/v1/description");

    // Test device endpoint parsing
    test_request = "GET /api/v1/camera/0/canconnect HTTP/1.1\r\n\r\n";
    EXPECT(request.parse(test_request));
    EXPECT(request.path() == "/api/v1/camera/0/canconnect");

    // Test query parameters
    test_request = "PUT /api/v1/telescope/0/slewtocoordinates?RightAscension=1.5&Declination=-20.3 HTTP/1.1\r\n\r\n";
    EXPECT(request.parse(test_request));
    EXPECT(request.path() == "/api/v1/telescope/0/slewtocoordinates");
    EXPECT(request.has_query_param("RightAscension"));
    EXPECT(request.has_query_param("Declination"));

    // Conformance: "Parameter names are not case sensitive, so clients and
    // drivers should be prepared for parameter names to be supplied ... with
    // any casing." Query parameter lookups must match regardless of casing.
    EXPECT(request.has_query_param("rightascension"));
    EXPECT(request.has_query_param("DECLINATION"));
    EXPECT(request.get_query_param("RIGHTASCENSION") == "1.5");
    EXPECT(request.get_query_param("declination") == "-20.3");
    EXPECT(!request.has_query_param("nonexistent"));

    run_requests_and_telescope_motion(router);
    run_vendor_config_switches_and_serial(router);
    run_zwo_config(router);
    run_vendor_config_round_trips(router);
    run_remote_and_serial_vendor_config(router);
    run_skywatcher_config_and_site(router);
    run_persisted_config_validation(router);
    run_config_roundtrip_table(router);
    run_configureddevices_and_static_files(router);
    run_host_clock();
    run_clock_check_wifi_and_responses(router);
    run_connect_and_device_numbers();
    run_catalog_and_attached_devices();
    run_startup_guids_and_description();
    run_config_file_comments_and_refusals();
    run_http_errors_and_logs();
    run_client_limits_and_setters();

    std::cout << "All routing tests passed!\n";
    return 0;
}
