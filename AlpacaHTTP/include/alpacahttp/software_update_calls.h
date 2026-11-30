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

// The libcurl and sd-bus calls SystemSoftwareUpdateBackend makes, one field per
// C function with that function's own signature (issue #2897). Production uses
// system_software_update_calls(): the library functions themselves, so the
// backend's calls are the same calls it made before the seam. A test passes its
// own table, so no case reaches the network or the system bus, and the backend
// never starts a real unit from a test. The table must outlive the backend.
//
// The calls that do no I/O stay direct: curl_global_init, curl_easy_strerror
// and sd_bus_error_free.
//
// A call through curl_setopt or curl_getinfo skips the type check curl's
// curl_easy_setopt and curl_easy_getinfo macros make under gcc: pass a value of
// exactly the type curl/curl.h documents for the option (long, curl_off_t, a
// pointer), never an int literal for a long option.
//
// Only software_update.cpp and its test include this header: it pulls in the
// libcurl and sd-bus headers, which software_update.h keeps out of every file
// that includes it.

#include <curl/curl.h>
#include <systemd/sd-bus.h>

namespace alpacahttp::util {

struct SoftwareUpdateSystemCalls {
    // libcurl easy interface: curl_easy_init, _setopt, _perform, _getinfo, _cleanup.
    CURL* (*curl_init)();
    CURLcode (*curl_setopt)(CURL* handle, CURLoption option, ...);
    CURLcode (*curl_perform)(CURL* handle);
    CURLcode (*curl_getinfo)(CURL* handle, CURLINFO info, ...);
    void (*curl_cleanup)(CURL* handle);

    // sd-bus: sd_bus_open_system, _unref, _call_method, _get_property,
    // _get_property_string, sd_bus_message_read and sd_bus_message_unref.
    int (*bus_open_system)(sd_bus** bus);
    sd_bus* (*bus_unref)(sd_bus* bus);
    int (*bus_call_method)(sd_bus* bus, const char* destination, const char* path, const char* interface,
                           const char* member, sd_bus_error* error, sd_bus_message** reply, const char* types, ...);
    int (*bus_get_property)(sd_bus* bus, const char* destination, const char* path, const char* interface,
                            const char* member, sd_bus_error* error, sd_bus_message** reply, const char* type);
    int (*bus_get_property_string)(sd_bus* bus, const char* destination, const char* path, const char* interface,
                                   const char* member, sd_bus_error* error, char** value);
    int (*bus_message_read)(sd_bus_message* message, const char* types, ...);
    sd_bus_message* (*bus_message_unref)(sd_bus_message* message);
};

}  // namespace alpacahttp::util
