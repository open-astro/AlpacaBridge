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

// "Is the rig busy" (src/http/rig_busy.h) on stub devices: what counts as busy, what does not, and the words.

#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "http/rig_busy.h"
#include "route_table_stubs.h"
#include "test_assert.h"

namespace {

using alpacacore::AlpacaDriver;
using alpacacore::AlpacaException;
using alpacacore::CameraState;
using alpacacore::AlpacaError::DriverException;
using alpacacore::AlpacaError::NotConnected;
using alpacacore::AlpacaError::PropertyNotImplemented;
using alpacahttp::rig_busy;
using Activity = alpacahttp::RigBusy::Activity;

// A property that answers what the case sets, or throws it.
template <typename T>
using Answer = std::function<T()>;

template <typename T>
Answer<T> raises(int code) {
    return [code]() -> T { throw AlpacaException("scripted failure", code); };
}

// The link of a stub. Asking Connected while a connect or disconnect runs fails the test (issue #130).
struct Link {
    bool connecting = false;
    Answer<bool> connected = [] { return true; };
    bool ask() const {
        EXPECT(!connecting);
        return connected();
    }
};

class Camera final : public route_table_stubs::CameraStub {
public:
    explicit Camera(std::string name) : CameraStub(0), name_(std::move(name)) {}
    Link link;
    Answer<CameraState> state = [] { return CameraState::Idle; };

    std::string get_name() const override { return name_; }
    bool get_connecting() const override { return link.connecting; }
    bool get_connected() const override { return link.ask(); }
    CameraState get_camera_state() const override { return state(); }

private:
    std::string name_;
};

class Mount final : public route_table_stubs::TelescopeStub {
public:
    explicit Mount(std::string name) : TelescopeStub(0), name_(std::move(name)) {}
    Link link;
    Answer<bool> slewing = [] { return false; };
    Answer<bool> pulse_guiding = [] { return false; };
    Answer<bool> tracking = [] { return false; };

    std::string get_name() const override { return name_; }
    bool get_connecting() const override { return link.connecting; }
    bool get_connected() const override { return link.ask(); }
    bool get_slewing() const override { return slewing(); }
    bool get_is_pulse_guiding() const override { return pulse_guiding(); }
    bool get_tracking() const override { return tracking(); }

private:
    std::string name_;
};

const Answer<bool> kYes = [] { return true; };
const Answer<bool> kNo = [] { return false; };

std::optional<Activity> activity(const std::vector<std::shared_ptr<AlpacaDriver>>& devices) {
    const auto busy = rig_busy(devices);
    return busy ? std::optional<Activity>(busy->activity) : std::nullopt;
}

std::string text(const std::vector<std::shared_ptr<AlpacaDriver>>& devices) {
    const auto busy = rig_busy(devices);
    return busy ? busy->text() : "";
}

}  // namespace

int main() {
    std::cout << "Testing whether the rig is busy...\n";
    {
        // case: a camera is busy from the start of an exposure until its image is read out
        auto camera = std::make_shared<Camera>("Test Camera");
        for (const auto state :
             {CameraState::Waiting, CameraState::Exposing, CameraState::Reading, CameraState::Download}) {
            camera->state = [state] { return state; };
            EXPECT(activity({camera}) == Activity::Exposing);
        }
        EXPECT(text({camera}) == "Test Camera is taking an exposure. Try again when it has finished.");
        // Error is a state that was read: the camera failed and takes no exposure.
        for (const auto state : {CameraState::Idle, CameraState::Error}) {
            camera->state = [state] { return state; };
            EXPECT(!rig_busy({camera}).has_value());
        }
    }
    {
        // case: a mount that slews, pulse-guides or tracks is busy and an idle one is not
        auto mount = std::make_shared<Mount>("Test Mount");
        EXPECT(!rig_busy({mount}).has_value());
        mount->tracking = kYes;
        EXPECT(activity({mount}) == Activity::Tracking);
        EXPECT(text({mount}) == "Test Mount is tracking. Stop tracking or disconnect it, then try again.");
        mount->pulse_guiding = kYes;
        EXPECT(activity({mount}) == Activity::PulseGuiding);
        EXPECT(text({mount}) == "Test Mount is guiding. Stop guiding, then try again.");
        mount->slewing = kYes;
        EXPECT(activity({mount}) == Activity::Slewing);
        EXPECT(text({mount}) == "Test Mount is slewing. Try again when it has stopped.");
    }
    {
        // case: a connected camera or mount whose state cannot be read is busy
        const std::string unread = " is connected, but its state cannot be read. Disconnect it, then try again.";
        auto camera = std::make_shared<Camera>("Test Camera");
        camera->state = raises<CameraState>(DriverException);
        EXPECT(activity({camera}) == Activity::Unknown);
        EXPECT(text({camera}) == "Test Camera" + unread);
        // Each of the three questions to a mount, and an error that is not an Alpaca one.
        for (auto property : {&Mount::slewing, &Mount::pulse_guiding, &Mount::tracking}) {
            auto mount = std::make_shared<Mount>("Test Mount");
            (*mount).*property = raises<bool>(DriverException);
            EXPECT(activity({mount}) == Activity::Unknown);
            EXPECT(text({mount}) == "Test Mount" + unread);
            (*mount).*property = []() -> bool { throw std::runtime_error("scripted failure"); };
            EXPECT(activity({mount}) == Activity::Unknown);
        }
    }
    {
        // case: a disconnected device is not busy and is not asked for its state
        auto camera = std::make_shared<Camera>("Test Camera");
        auto mount = std::make_shared<Mount>("Test Mount");
        camera->link.connected = mount->link.connected = kNo;
        int asked = 0;
        camera->state = [&] {
            ++asked;
            return CameraState::Exposing;
        };
        mount->slewing = [&] {
            ++asked;
            return true;
        };
        EXPECT(!rig_busy({camera, mount}).has_value());
        EXPECT(asked == 0);
    }
    {
        // case: a device that is still connecting is not busy and is not asked for Connected
        auto camera = std::make_shared<Camera>("Test Camera");
        auto mount = std::make_shared<Mount>("Test Mount");
        camera->link.connecting = mount->link.connecting = true;
        camera->state = raises<CameraState>(NotConnected);
        mount->slewing = raises<bool>(NotConnected);
        EXPECT(!rig_busy({camera, mount}).has_value());
    }
    {
        // case: a device that disconnects while it is asked is not busy
        auto mount = std::make_shared<Mount>("Test Mount");
        mount->slewing = [raw = mount.get()]() -> bool {
            raw->link.connected = kNo;
            throw AlpacaException("not connected", NotConnected);
        };
        EXPECT(!rig_busy({mount}).has_value());
    }
    {
        // case: a mount without pulse guiding is judged by its other answers
        auto mount = std::make_shared<Mount>("Test Mount");
        mount->pulse_guiding = raises<bool>(PropertyNotImplemented);
        EXPECT(!rig_busy({mount}).has_value());
        mount->tracking = kYes;
        EXPECT(activity({mount}) == Activity::Tracking);
    }
    {
        // case: a mount that raises its last failed slew and still tracks is reported as tracking
        auto mount = std::make_shared<Mount>("Test Mount");
        mount->slewing = raises<bool>(DriverException);
        mount->tracking = kYes;
        EXPECT(activity({mount}) == Activity::Tracking);
    }
    {
        // case: with several busy devices an exposure is named first and an unread state last
        auto unread = std::make_shared<Camera>("Unread Camera");
        unread->state = raises<CameraState>(DriverException);
        auto mount = std::make_shared<Mount>("Test Mount");
        mount->tracking = kYes;
        auto camera = std::make_shared<Camera>("Test Camera");
        camera->state = [] { return CameraState::Exposing; };
        EXPECT(rig_busy({unread, mount})->device == "Test Mount");
        EXPECT(rig_busy({mount, unread})->device == "Test Mount");
        EXPECT(rig_busy({unread, mount, camera})->device == "Test Camera");
        EXPECT(rig_busy({camera, mount, unread})->device == "Test Camera");
    }
    {
        // case: other device types do not make the rig busy
        auto focuser = std::make_shared<route_table_stubs::FocuserStub>(0);
        focuser->set_connected(true);
        EXPECT(!rig_busy({focuser}).has_value());
        EXPECT(!rig_busy({}).has_value());
    }
    std::cout << "Rig busy tests passed\n";
    return 0;
}
