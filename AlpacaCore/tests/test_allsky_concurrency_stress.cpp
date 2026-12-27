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

// Connect/disconnect/operate concurrency stress for the allsky camera (issue #3761), as for WeeWX: the image is
// FakeHttpClient behind LockedHttpClient (decision 0015 rule 2), so connects succeed and the poll (a frame at once,
// then one round a second on the real clock, mostly 304s) runs through the storm.

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/allsky/allsky_observingconditions_driver.h>

#include <chrono>
#include <memory>
#include <string>

#include "allsky_tiny_jpeg.h"
#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "fake_http_client.h"
#include "locked_http_client.h"

using alpacacore::AlpacaDriver;
namespace as = alpacacore::vendor::allsky;

namespace {

// The camera's server: HEAD answers, a GET holding the frame's ETag is answered 304 (the steady state: polls that
// download nothing), any other GET downloads the frame.
alpacacore::test::FakeHttpClient::Responder camera() {
    return [](const alpacacore::test::FakeHttpClient::Request& r) {
        alpacacore::util::HttpResponse reply{200, {}, {}};
        reply.etag = "\"tiny\"";
        if (r.method == "GET") {
            if (r.if_none_match == reply.etag) {
                reply.status = 304;
            } else {
                reply.body = alpacacore::test::allsky_tiny_jpeg();
            }
        }
        return reply;
    };
}

std::shared_ptr<alpacacore::util::HttpClient> locked(alpacacore::test::FakeHttpClient& fake) {
    fake.set_responder(camera());
    return std::make_shared<alpacacore::test::LockedHttpClient>(fake.client());
}

// The 1 s poll is the shortest the type allows; the schema's 30 s floor is the catalog's, not the driver's.
as::AllskyCameraConfig fast_camera() {
    as::AllskyCameraConfig c;
    c.image_url = "http://allsky.invalid/image.jpg";
    c.poll_interval = std::chrono::seconds(1);
    c.timeout = std::chrono::milliseconds(100);
    return c;
}

std::unique_ptr<alpacacore::ObservingConditionsDriver> make(alpacacore::test::FakeHttpClient& fake) {
    return as::create_allsky_observingconditions(0, fast_camera(), locked(fake),
                                                 alpacacore::util::default_task_clock());
}

}  // namespace

TEST_CASE("Allsky camera - concurrent connect/disconnect/operate stress", "[allsky][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake;
    auto driver = make(fake);
    alpacacore::test::StressCallGuard guard({alpacacore::AlpacaError::NotConnected,
                                             alpacacore::AlpacaError::ValueNotSet,
                                             alpacacore::AlpacaError::PropertyNotImplemented});
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) {
        auto& oc = static_cast<alpacacore::ObservingConditionsDriver&>(d);
        guard([&] { static_cast<void>(oc.get_cloud_cover()); });
        guard([&] { static_cast<void>(oc.get_temperature()); });
        guard([&] { static_cast<void>(oc.get_average_period()); });
        guard([&] { static_cast<void>(oc.get_time_since_last_update("")); });
        guard([&] { static_cast<void>(oc.get_sensor_description("CloudCover")); });
        guard([&] { static_cast<void>(oc.get_device_state()); });
        guard([&] { oc.refresh(); });
    });
    CHECK(alpacacore::test::settle_connected(*driver, false));
    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("Allsky camera - destruction races an in-flight connect", "[allsky][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake;
    fake.set_delay(std::chrono::milliseconds(2));
    alpacacore::test::run_destruction_during_connect_stress([&fake]() { return make(fake); });
}

TEST_CASE("Allsky camera - racing disconnect is never dropped", "[allsky][observingconditions][stress]") {
    alpacacore::test::FakeHttpClient fake;
    fake.set_delay(std::chrono::milliseconds(50));  // the Disconnect lands while the Connect's HEAD is in flight
    auto driver = make(fake);
    CHECK(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver) == false);
    CHECK(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, false) == false);
    CHECK(alpacacore::test::connected_then_connect_disconnect_settles_disconnected(*driver, true) == false);
}
