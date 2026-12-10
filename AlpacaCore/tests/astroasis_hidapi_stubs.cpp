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

// The hidapi C symbols the Astroasis wrapper calls, over a scripted bus (#2879). The contract is in
// fake_astroasis_hid.h; one TU only, because these are extern "C" definitions.

#include <hidapi/hidapi.h>

#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "fake_astroasis_hid.h"

namespace alpacacore::test {

namespace {

struct StubHandle {
    explicit StubHandle(std::shared_ptr<FakeHidState> state) : transport(std::move(state)) {}
    FakeHidTransport transport;
};

struct HidapiStub {
    std::mutex m;
    std::vector<HidapiStubDevice> devices;
    bool init_fails = false;
    std::set<hid_device_info*> enumerations;  // heads of the lists not yet freed
    std::set<StubHandle*> handles;            // handles not yet closed
};

HidapiStub& stub() {
    static HidapiStub s;
    return s;
}

// The handle hid_open_path gave out, or null for any other pointer.
StubHandle* live_handle(hid_device* dev) {
    auto& st = stub();
    std::lock_guard<std::mutex> lock(st.m);
    auto* handle = reinterpret_cast<StubHandle*>(dev);
    return st.handles.count(handle) != 0 ? handle : nullptr;
}

}  // namespace

HidapiStubBus::HidapiStubBus(std::vector<HidapiStubDevice> devices, bool init_fails) {
    auto& st = stub();
    std::lock_guard<std::mutex> lock(st.m);
    st.devices = std::move(devices);
    st.init_fails = init_fails;
}

HidapiStubBus::~HidapiStubBus() {
    auto& st = stub();
    std::lock_guard<std::mutex> lock(st.m);
    st.devices.clear();
    st.init_fails = false;
}

int hidapi_stub_live_enumerations() {
    auto& st = stub();
    std::lock_guard<std::mutex> lock(st.m);
    return static_cast<int>(st.enumerations.size());
}

int hidapi_stub_open_handles() {
    auto& st = stub();
    std::lock_guard<std::mutex> lock(st.m);
    return static_cast<int>(st.handles.size());
}

}  // namespace alpacacore::test

using alpacacore::test::live_handle;
using alpacacore::test::stub;
using alpacacore::test::StubHandle;

extern "C" {

int hid_init(void) {
    auto& st = stub();
    std::lock_guard<std::mutex> lock(st.m);
    return st.init_fails ? -1 : 0;
}

hid_device_info* hid_enumerate(unsigned short vendor_id, unsigned short product_id) {
    auto& st = stub();
    std::lock_guard<std::mutex> lock(st.m);
    hid_device_info* head = nullptr;
    hid_device_info** tail = &head;
    for (const auto& device : st.devices) {
        if ((vendor_id != 0 && vendor_id != device.vendor_id) || (product_id != 0 && product_id != device.product_id)) {
            continue;
        }
        auto* info = static_cast<hid_device_info*>(std::calloc(1, sizeof(hid_device_info)));
        info->path = device.path.empty() ? nullptr : strdup(device.path.c_str());
        info->vendor_id = device.vendor_id;
        info->product_id = device.product_id;
        *tail = info;
        tail = &info->next;
    }
    if (head != nullptr) st.enumerations.insert(head);
    return head;
}

void hid_free_enumeration(hid_device_info* devs) {
    auto& st = stub();
    std::lock_guard<std::mutex> lock(st.m);
    st.enumerations.erase(devs);
    while (devs != nullptr) {
        hid_device_info* next = devs->next;
        std::free(devs->path);
        std::free(devs);
        devs = next;
    }
}

hid_device* hid_open_path(const char* path) {
    auto& st = stub();
    std::lock_guard<std::mutex> lock(st.m);
    if (path == nullptr || st.init_fails) return nullptr;
    for (const auto& device : st.devices) {
        if (!device.path.empty() && device.path == path) {
            auto* handle = new StubHandle(device.state);
            st.handles.insert(handle);
            (void)handle->transport.open(path);
            return reinterpret_cast<hid_device*>(handle);
        }
    }
    return nullptr;
}

void hid_close(hid_device* dev) {
    std::unique_ptr<StubHandle> handle(live_handle(dev));  // freed even if the transport's close throws
    if (!handle) return;
    {
        auto& st = stub();
        std::lock_guard<std::mutex> lock(st.m);
        st.handles.erase(handle.get());
    }
    handle->transport.close();
}

int hid_write(hid_device* dev, const unsigned char* data, size_t length) {
    StubHandle* handle = live_handle(dev);
    return handle != nullptr ? handle->transport.write(data, length) : -1;
}

int hid_read_timeout(hid_device* dev, unsigned char* data, size_t length, int milliseconds) {
    StubHandle* handle = live_handle(dev);
    return handle != nullptr ? handle->transport.read(data, length, milliseconds) : -1;
}

}  // extern "C"
