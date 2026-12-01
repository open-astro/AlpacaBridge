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
// limit and sync limit (#2642, applyMotionLimits() in app.js): a filled field is
// saved, an empty one is left out so the server default applies, and the direct
// Celestron CGX (protocol cgx-aux), which has no MoveAxis cap setting, sends the
// sync limit only. The handler runs over stubs, as in sky_watcher_vendor.test.js.
//
// Run: node --test AlpacaHTTP/tests/web/motion_limits_submit.test.js

const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');

const { WEB, readWeb } = require('./catalog_form_fields.js');

const app = readWeb('app.js');
const { cgxConnectionType, normalizeAlignmentMode } = require(path.join(WEB, 'format.js'));

function wholeFunction(name) {
    const start = app.indexOf(`function ${name}(`);
    assert.ok(start >= 0, `app.js has no function ${name}`);
    return `${app.slice(start, app.indexOf('\n}\n', start))}\n}\n`;
}

// Submits the device form with `fields` and returns the configuredevice body.
async function submit(fields) {
    const marker = "document.getElementById('device-form').addEventListener('submit', ";
    const start = app.indexOf(marker);
    assert.ok(start >= 0, 'app.js has no device-form submit handler');
    const handlerSource = app.slice(start + marker.length, app.indexOf('\n});\n', start) + 2);
    const helpers = ['normalizeDeviceType', 'readOptionalNumber', 'applyOpticsMm', 'applyMotionLimits']
        .map(wholeFunction).join('');
    class FormData {
        get(name) { return fields[name] ?? null; }
        has(name) { return name in fields; }
    }
    const posts = [];
    const fetch = async (url, init) => {
        posts.push({ url, body: JSON.parse(init.body) });
        return { json: async () => ({ ErrorNumber: 0 }) };
    };
    const elements = { 'form-message': { style: {} } };
    const scope = {
        document: { getElementById: (id) => elements[id] ?? null }, FormData, fetch, API_BASE: '',
        MM_PER_METER: 1000, showFieldError: (field, text) => assert.fail(`field error on ${field}: ${text}`),
        clearFieldErrors: () => {}, cgxConnectionType, normalizeAlignmentMode, configureWarning: () => '',
        resetDeviceForm: () => {}, setTimeout: () => {}, loadDevices: () => {}, showTab: () => {},
    };
    const handler = new Function('scope', `with (scope) { ${helpers} return (${handlerSource}); }`)(scope);
    await handler.call({ dataset: {} }, { preventDefault: () => {} });
    assert.deepEqual(posts.map((p) => p.url), ['/management/v1/configuredevice']);
    return posts[0].body;
}

const mount = (vendor, extra) => ({ deviceType: 'telescope', deviceNumber: '0', vendor, ...extra });

test('a Bisque mount saves a filled MoveAxis time limit and sync limit', async () => {
    const body = await submit(mount('bisque', { bisqueMoveAxisTimeLimitSeconds: '120', bisqueMaxSyncOffsetDegrees: '12.5' }));
    assert.equal(body.moveAxisTimeLimitSeconds, 120);
    assert.equal(body.maxSyncOffsetDegrees, 12.5);
});

test('a Bisque mount leaves empty motion limit fields out', async () => {
    const body = await submit(mount('bisque', { bisqueMoveAxisTimeLimitSeconds: '', bisqueMaxSyncOffsetDegrees: '' }));
    assert.equal('moveAxisTimeLimitSeconds' in body, false);
    assert.equal('maxSyncOffsetDegrees' in body, false);
});

test('a Celestron NexStar mount saves both motion limits', async () => {
    const body = await submit(mount('celestron', {
        celestronProtocol: 'nexstar', celestronMoveAxisTimeLimitSeconds: '30', celestronMaxSyncOffsetDegrees: '8',
    }));
    assert.equal(body.moveAxisTimeLimitSeconds, 30);
    assert.equal(body.maxSyncOffsetDegrees, 8);
});

test('a Celestron CGX mount drops the MoveAxis time limit and saves the sync limit', async () => {
    const body = await submit(mount('celestron', {
        celestronProtocol: 'cgx-aux', celestronConnectionType: 'serial', celestronPortPath: '/dev/ttyUSB0',
        celestronSiteLatitude: '-41.0', celestronSiteLongitude: '174.0',
        celestronMoveAxisTimeLimitSeconds: '30', celestronMaxSyncOffsetDegrees: '8',
    }));
    assert.equal(body.protocol, 'cgx-aux');
    assert.equal('moveAxisTimeLimitSeconds' in body, false);
    assert.equal(body.maxSyncOffsetDegrees, 8);
});
