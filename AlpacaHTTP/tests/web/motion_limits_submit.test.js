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

// Pins what the device form's submit handler sends for a mount's MoveAxis time
// limit and sync limit (#2642): a filled field is
// saved, an empty one is left out so the server default applies, and the direct
// Celestron CGX (protocol cgx-aux), which has no MoveAxis cap setting, sends the
// sync limit only. The handler runs over stubs, as in sky_watcher_vendor.test.js.
//
// Run: node --test AlpacaHTTP/tests/web/motion_limits_submit.test.js

const test = require('node:test');
const assert = require('node:assert/strict');
const { submit } = require('./catalog_submit_form.js');

const mount = (vendor, extra) => ({ deviceType: 'telescope', deviceNumber: '0', vendor, ...extra });

const submitMount = fields => submit(fields, {});

test('a Bisque mount saves a filled MoveAxis time limit and sync limit', async () => {
    const body = await submitMount(mount('bisque', { bisqueMoveAxisTimeLimitSeconds: '120', bisqueMaxSyncOffsetDegrees: '12.5' }));
    assert.equal(body.moveAxisTimeLimitSeconds, 120);
    assert.equal(body.maxSyncOffsetDegrees, 12.5);
});

test('a Bisque mount leaves empty motion limit fields out', async () => {
    const body = await submitMount(mount('bisque', { bisqueMoveAxisTimeLimitSeconds: '', bisqueMaxSyncOffsetDegrees: '' }));
    assert.equal('moveAxisTimeLimitSeconds' in body, false);
    assert.equal('maxSyncOffsetDegrees' in body, false);
});

test('a Celestron NexStar mount saves both motion limits', async () => {
    const body = await submitMount(mount('celestron', {
        celestronProtocol: 'nexstar', celestronMoveAxisTimeLimitSeconds: '30', celestronMaxSyncOffsetDegrees: '8',
    }));
    assert.equal(body.moveAxisTimeLimitSeconds, 30);
    assert.equal(body.maxSyncOffsetDegrees, 8);
});

test('a Celestron CGX mount drops the MoveAxis time limit and saves the sync limit', async () => {
    const body = await submitMount(mount('celestron', {
        celestronProtocol: 'cgx-aux', celestronConnectionType: 'serial', celestronPortPath: '/dev/ttyUSB0',
        celestronSiteLatitude: '-41.0', celestronSiteLongitude: '174.0',
        celestronMoveAxisTimeLimitSeconds: '30', celestronMaxSyncOffsetDegrees: '8',
    }));
    assert.equal(body.protocol, 'cgx-aux');
    assert.equal('moveAxisTimeLimitSeconds' in body, false);
    assert.equal(body.maxSyncOffsetDegrees, 8);
});
