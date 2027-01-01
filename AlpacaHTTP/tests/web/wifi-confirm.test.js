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

// wifiRefresh is stubbed out; state is seeded by hand. Runs the real WiFi block of app.js (everything from WIFI_BASE to the end
// of the file) against a stub DOM, so the confirmation wiring is tested as shipped.

const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const APP_JS = process.env.WIFI_TEST_APP_JS || path.join(__dirname, '../../web/app.js');

function makeEl(props) {
    const handlers = {};
    const classes = new Set();
    return Object.assign({
        value: '', checked: false, style: {}, dataset: {}, handlers,
        classList: {
            toggle(c, on) { if (on) classes.add(c); else classes.delete(c); },
            contains(c) { return classes.has(c); },
        },
        addEventListener(name, fn) { handlers[name] = fn; },
    }, props);
}

async function setup({ apOn, confirmAnswer, host = 'pi.local', status }) {
    const src = fs.readFileSync(APP_JS, 'utf8');
    const block = src.slice(src.indexOf('const WIFI_BASE'));
    const els = {
        'wifi-section': makeEl(),
        'wifi-radio-toggle': makeEl({ checked: true }),
        'wifi-ap-toggle': makeEl({ checked: apOn }),
        'wifi-ap-ssid': makeEl({ value: 'Old Name' }),
        'wifi-ap-pass': makeEl({ value: '' }),
        'wifi-country': makeEl({ value: 'US', options: [1], focus() {} }),
        'wifi-message': makeEl(),
    };
    const bands = [makeEl({ dataset: { band: 'bg' } }), makeEl({ dataset: { band: 'a' } })];
    bands[0].classList.toggle('active', true);
    const requests = [];
    const prompts = [];
    const ctx = {
        document: {
            getElementById: (id) => els[id] || null,
            querySelectorAll: () => bands,
            querySelector: (sel) => (sel.includes('.active') ? bands.find((b) => b.classList.contains('active')) : null),
            activeElement: null,
        },
        location: { hostname: host },
        // The page's own dialog (issue #1764), defined above the WiFi block in app.js.
        confirmDialog: async (opts) => { prompts.push(opts.body); return confirmAnswer.value; },
        fetch: async (url, opts) => {
            requests.push({ url, method: opts.method, body: opts.body ? JSON.parse(opts.body) : undefined });
            return { json: async () => ({ ErrorNumber: 0, Value: {} }) };
        },
        setTimeout: () => 0,
        console,
    };
    vm.createContext(ctx);
    vm.runInContext(block + '\n;wifiRefresh = function () {}; globalThis.__wifiState = wifiState; globalThis.__init = wifiInit;', ctx);
    ctx.__wifiState.status = status || { Ssid: 'HomeNet', DeviceCount: 1, ApActive: apOn };
    ctx.__wifiState.ap = { Configured: true, Ssid: 'Old Name', Band: 'bg' };
    ctx.__init();
    const sent = () => requests.filter((r) => r.method === 'PUT');
    return { els, bands, prompts, sent, ctx };
}

const flush = () => new Promise((r) => setImmediate(r));

test('WiFi scan failure displays server markup as literal text', async () => {
    const { ctx, els } = await setup({ status: { WirelessEnabled: true } });
    const src = fs.readFileSync(APP_JS, 'utf8');
    vm.runInContext(src.match(/function escapeHtml\(text\) \{[\s\S]*?\n\}/)[0], ctx);
    const list = els['wifi-networks'] = makeEl();
    for (const [message, expected] of [
        ['<b>Busy</b> &amp;', '&lt;b&gt;Busy&lt;/b&gt; &amp;amp;'],
        ['Adapter busy', 'Adapter busy'],
    ]) {
        ctx.fetch = async () => ({ json: async () => ({ ErrorNumber: 1, ErrorMessage: message }) });
        await ctx.wifiRenderNetworks(true);
        assert.equal(list.innerHTML, `<p class="wifi-substatus">Scan failed: ${expected}</p>`);
    }
});

test('hotspot off, Cancel: no request, toggle stays on', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: false } });
    t.els['wifi-ap-toggle'].checked = false;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 1);
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-toggle'].checked, true);
});

test('hotspot off, OK: sends PUT /ap with Enabled false', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.els['wifi-ap-toggle'].checked = false;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 1);
    assert.equal(t.sent()[0].body.Enabled, false);
    assert.equal(t.sent()[0].body.Ssid, 'Old Name');
});

test('hotspot on confirms exactly once', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    t.els['wifi-ap-pass'].value = 'password123';
    t.els['wifi-ap-toggle'].checked = true;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 1);
    assert.equal(t.sent().length, 1);
    assert.equal(t.sent()[0].body.Enabled, true);
});

test('hotspot on, Cancel: no request, toggle back off', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: false } });
    t.els['wifi-ap-pass'].value = 'password123';
    t.els['wifi-ap-toggle'].checked = true;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-toggle'].checked, false);
});

test('hotspot name change, Cancel: no request, previous name restored', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: false } });
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 1);
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-ssid'].value, 'Old Name');
});

test('hotspot password change, Cancel: no request, field cleared', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: false } });
    t.els['wifi-ap-pass'].value = 'newpassword';
    t.els['wifi-ap-pass'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-pass'].value, '');
});

test('hotspot name change, OK: sends PUT /ap with the new name', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 1);
    assert.equal(t.sent()[0].body.Ssid, 'New Name');
    assert.equal(t.sent()[0].body.Enabled, true);
});

test('band click, Cancel: no request, previous band stays selected', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: false } });
    t.bands[1].handlers.click();
    await flush();
    assert.equal(t.prompts.length, 1);
    assert.equal(t.sent().length, 0);
    assert.equal(t.bands[0].classList.contains('active'), true);
    assert.equal(t.bands[1].classList.contains('active'), false);
});

test('band click, OK: sends PUT /ap with the new band', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.bands[1].handlers.click();
    await flush();
    assert.equal(t.sent().length, 1);
    assert.equal(t.sent()[0].body.Band, 'a');
});

// The server drops the stored channel for a 0, and the page has no channel control (issue #4355).
// Falsified by: app.js wifiApplyAp, send Channel 0 always.
test('hotspot name change and toggle, band unchanged: the stored channel is sent back', async () => {
    for (const edit of ['wifi-ap-ssid', 'wifi-ap-toggle']) {
        const t = await setup({ apOn: true, confirmAnswer: { value: true } });
        t.ctx.__wifiState.ap.Channel = 6;
        t.els['wifi-ap-ssid'].value = 'New Name';
        t.els['wifi-ap-toggle'].checked = edit === 'wifi-ap-ssid';
        t.els[edit].handlers.change();
        await flush();
        assert.equal(t.sent().length, 1);
        assert.equal(t.sent()[0].body.Band, 'bg');
        assert.equal(t.sent()[0].body.Channel, 6);
    }
});

// Falsified by: app.js wifiApplyAp, send the stored channel without the band check.
test('band click: channel 0 is sent, never the stored channel of the other band', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.ctx.__wifiState.ap.Channel = 6;
    t.bands[1].handlers.click();
    await flush();
    assert.equal(t.sent()[0].body.Band, 'a');
    assert.equal(t.sent()[0].body.Channel, 0);
});

// Falsified by: app.js wifiApplyAp, drop the `|| 0` after the stored channel.
test('hotspot with no stored channel, or not configured yet: channel 0 is sent', async () => {
    for (const ap of [{ Configured: true, Ssid: 'Old Name', Band: 'bg' }, { Configured: false }]) {
        const t = await setup({ apOn: false, confirmAnswer: { value: true } });
        t.ctx.__wifiState.ap = ap;
        t.els['wifi-ap-pass'].value = 'password123';
        t.els['wifi-ap-pass'].handlers.change();
        await flush();
        assert.equal(t.sent()[0].body.Channel, 0);
    }
});

test('hotspot edits while the hotspot is off save without a prompt', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: false } });
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 0);
    assert.equal(t.sent().length, 1);
    assert.equal(t.sent()[0].body.Enabled, false);
});

// Early returns of wifiApplyAp must put the edit back, like Cancel does.
test('hotspot name edit while busy: no request, previous name restored', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.ctx.__wifiState.busy = true;
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-ssid'].value, 'Old Name');
});

test('hotspot toggle while busy: no request, toggle put back', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.ctx.__wifiState.busy = true;
    t.els['wifi-ap-toggle'].checked = false;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-toggle'].checked, true);
});

test('hotspot name emptied: no request, previous name restored', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.els['wifi-ap-ssid'].value = '';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-ssid'].value, 'Old Name');
});

test('hotspot edit on 5 GHz with no country: no request, previous name restored', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.bands[0].classList.toggle('active', false);
    t.bands[1].classList.toggle('active', true);
    t.els['wifi-country'].value = '';
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-ssid'].value, 'Old Name');
});

test('hotspot toggled off on 5 GHz with no country: toggle put back on', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.bands[0].classList.toggle('active', false);
    t.bands[1].classList.toggle('active', true);
    t.els['wifi-country'].value = '';
    t.els['wifi-ap-toggle'].checked = false;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-toggle'].checked, true);
});

test('hotspot not configured, no password: no request, typed name kept', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    t.ctx.__wifiState.ap = { Configured: false, Ssid: '' };
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-ssid'].value, 'New Name');
});

test('hotspot not configured, name emptied by password first: typed password kept', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    t.ctx.__wifiState.ap = { Configured: false, Ssid: '' };
    t.els['wifi-ap-ssid'].value = '';
    t.els['wifi-ap-pass'].value = 'password123';
    t.els['wifi-ap-pass'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-pass'].value, 'password123');
});

// Falsified by: app.js undoInvalid, drop `fromToggle ||`, or delete the no-password undoInvalid() call.
test('hotspot not configured, toggled on with no password: no request, toggle put back off', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    t.ctx.__wifiState.ap = { Configured: false, Ssid: '' };
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-toggle'].checked = true;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-toggle'].checked, false);
});

// Falsified by: app.js 5 GHz return, change undoInvalid() to undo().
test('hotspot not configured, 5 GHz with no country: no request, typed name kept', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    t.ctx.__wifiState.ap = { Configured: false, Ssid: '' };
    t.bands[0].classList.toggle('active', false);
    t.bands[1].classList.toggle('active', true);
    t.els['wifi-country'].value = '';
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-ssid'].value, 'New Name');
});

test('hotspot not configured: name then password sends one PUT with both', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    t.ctx.__wifiState.ap = { Configured: false, Ssid: '' };
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    t.els['wifi-ap-pass'].value = 'password123';
    t.els['wifi-ap-pass'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 1);
    assert.equal(t.sent()[0].body.Ssid, 'New Name');
    assert.equal(t.sent()[0].body.Passphrase, 'password123');
});

test('WiFi radio off, Cancel: no request, toggle stays on', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: false } });
    t.els['wifi-radio-toggle'].checked = false;
    t.els['wifi-radio-toggle'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 1);
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-radio-toggle'].checked, true);
});

test('WiFi radio off, OK: sends PUT /radio with Enabled false', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    t.els['wifi-radio-toggle'].checked = false;
    t.els['wifi-radio-toggle'].handlers.change();
    await flush();
    assert.equal(t.sent().length, 1);
    assert.match(t.sent()[0].url, /\/radio$/);
    assert.equal(t.sent()[0].body.Enabled, false);
});

test('WiFi radio on saves without a prompt', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: false } });
    t.els['wifi-radio-toggle'].checked = true;
    t.els['wifi-radio-toggle'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 0);
    assert.equal(t.sent().length, 1);
    assert.equal(t.sent()[0].body.Enabled, true);
});

// Page served from the hotspot address on a dual-interface board: the client
// switch skip must NOT apply to actions that take the hotspot or radio away.
const ON_HOTSPOT = { host: '172.24.1.1', status: { Ssid: 'HomeNet', DeviceCount: 2, ApActive: true } };

test('on the hotspot address: hotspot off prompts once, Cancel sends nothing', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: false }, ...ON_HOTSPOT });
    t.els['wifi-ap-toggle'].checked = false;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 1);
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-toggle'].checked, true);
});

test('on the hotspot address: hotspot name edit prompts once, Cancel sends nothing', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: false }, ...ON_HOTSPOT });
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 1);
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-ap-ssid'].value, 'Old Name');
});

test('on the hotspot address: radio off prompts once, Cancel sends nothing', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: false }, ...ON_HOTSPOT });
    t.els['wifi-radio-toggle'].checked = false;
    t.els['wifi-radio-toggle'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 1);
    assert.equal(t.sent().length, 0);
    assert.equal(t.els['wifi-radio-toggle'].checked, true);
});

test('hotspot-only board (ApActive, no Ssid) on a LAN host: hotspot off prompts', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: false }, status: { DeviceCount: 1, ApActive: true } });
    t.els['wifi-ap-toggle'].checked = false;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.prompts.length, 1);
    assert.equal(t.sent().length, 0);
});

// Issue #4414: a box with one radio has its hotspot off whenever it is on a network.
// Falsified by: app.js wifiApplyAp, send `enabled` as Autoconnect for every edit.
test('an edit while the hotspot is off keeps whether it starts by itself', async () => {
    for (const stored of [true, false]) {
        for (const edit of ['wifi-ap-ssid', 'wifi-ap-pass', 'band']) {
            const t = await setup({ apOn: false, confirmAnswer: { value: true } });
            t.ctx.__wifiState.ap.Autoconnect = stored;
            if (edit === 'band') {
                t.bands[1].handlers.click();
            } else {
                t.els[edit].value = 'NewValue1';
                t.els[edit].handlers.change();
            }
            await flush();
            assert.equal(t.sent().length, 1);
            assert.equal(t.sent()[0].body.Enabled, false);
            assert.equal(t.sent()[0].body.Autoconnect, stored);
        }
    }
});

// Falsified by: app.js wifiApplyAp, drop the `stored.Autoconnect = autoconnect` line.
test('the switch changes whether the hotspot starts by itself, also for an edit right after it', async () => {
    const t = await setup({ apOn: true, confirmAnswer: { value: true } });
    t.ctx.__wifiState.ap.Autoconnect = true;
    t.els['wifi-ap-toggle'].checked = false;
    t.els['wifi-ap-toggle'].handlers.change();
    await flush();
    assert.equal(t.sent()[0].body.Autoconnect, false);
    t.els['wifi-ap-ssid'].value = 'New Name';
    t.els['wifi-ap-ssid'].handlers.change();
    await flush();
    assert.equal(t.sent()[1].body.Enabled, false);
    assert.equal(t.sent()[1].body.Autoconnect, false);
});

// Falsified by: app.js wifiApplyAp, drop `|| !configured`.
test('a new hotspot starts by itself when it is set up switched on', async () => {
    for (const on of [true, false]) {
        const t = await setup({ apOn: on, confirmAnswer: { value: true } });
        t.ctx.__wifiState.ap = { Configured: false };
        t.els['wifi-ap-pass'].value = 'password123';
        t.els['wifi-ap-pass'].handlers.change();
        await flush();
        assert.equal(t.sent()[0].body.Autoconnect, on);
    }
});

// Issue #4415. The list of networks with one saved network in range; taps it.
async function joinSetup({ failure, typed, security = 'WPA2', lost = false, more = [] }) {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    const asked = [];
    Object.assign(t.ctx, require('../../web/format.js'), {
        promptDialog: async (options) => { asked.push(options); return typed; },
    });
    const rows = [];
    t.ctx.escapeHtml = (text) => text;
    t.ctx.document.createElement = () => makeEl({ appendChild() {} });
    t.els['wifi-networks'] = makeEl({ children: [1], appendChild(row) { rows.push(row); } });
    const saved = { Uuid: 'u1', Ssid: 'Home', SsidHex: '486f6d65', Mode: 'infrastructure', Autoconnect: false, Priority: 7 };
    Object.assign(t.ctx.__wifiState, {
        status: { WirelessEnabled: true, State: 'disconnected', ...(failure ? { JoinFailure: failure } : {}) },
        profiles: [saved, ...more],
    });
    const networks = [{ Ssid: 'Home', SsidHex: '486F6D65', FrequencyMhz: 2412, SignalPercent: 60, Security: security }];
    const fetched = t.ctx.fetch;
    t.ctx.fetch = async (url, opts) => {
        const response = await fetched(url, opts);
        if (lost && url.endsWith('/connect')) throw new TypeError('Failed to fetch');
        if (url.endsWith('/scan')) return { json: async () => ({ ErrorNumber: 0, Value: networks }) };
        return url.endsWith('/profiles') && opts.method === 'GET' ? { json: async () => ({ ErrorNumber: 0, Value: [saved, ...more] }) } : response;
    };
    let follows = 0;
    t.ctx.wifiFollowJoin = () => { follows++; };
    await t.ctx.wifiRenderNetworks(false);
    rows[0].handlers.click();
    await flush();
    return { ...t, asked, follows };
}

// Falsified by: app.js wifiRenderNetworks, make askAgain always false.
test('a saved network whose last join failed asks for its password again and saves it', async () => {
    const t = await joinSetup({ failure: { Uuid: 'u1', Ssid: 'Home', SsidHex: '486f6d65', Reason: 'password' }, typed: 'right-password' });
    assert.equal(t.asked.length, 1);
    assert.match(t.asked[0].body, /last try to join this network failed/);
    const [save, connect] = t.sent();
    assert.deepEqual({ ...save.body }, { SsidHex: '486F6D65', Passphrase: 'right-password', Autoconnect: false, Priority: 7 });
    assert.equal(connect.body.Uuid, 'u1');
    assert.equal(t.els['wifi-message'].textContent, 'Joining Home...');
});

// Falsified by: app.js wifiRenderNetworks, drop the wifiSsidKey comparison from askAgain.
test('a saved network is joined without asking when another join failed, none did, or it is open', async () => {
    const other = { Uuid: 'u2', Ssid: 'Cabin', SsidHex: '436162696e', Reason: 'password' };
    const own = { Uuid: 'u1', Ssid: 'Home', SsidHex: '486f6d65', Reason: 'not-found' };
    for (const options of [{}, { failure: other }, { failure: own, security: 'Open' }]) {
        const t = await joinSetup(options);
        assert.equal(t.asked.length, 0);
        assert.deepEqual(t.sent().map((r) => ({ ...r.body })), [{ Uuid: 'u1' }]);
    }
});

// Falsified by: app.js wifiStartJoin, rethrow every error.
test('a join whose reply is lost in the network switch is followed like any other', async () => {
    const failure = { Uuid: 'u1', Ssid: 'Home', SsidHex: '486f6d65', Reason: 'password' };
    for (const lost of [false, true]) {
        for (const [options, text] of [[{}, 'Connecting to Home...'], [{ failure, typed: 'right-password' }, 'Joining Home...']]) {
            const t = await joinSetup({ ...options, lost });
            assert.equal(t.follows, 1);
            assert.equal(t.els['wifi-message'].textContent, text);
            assert.equal(t.ctx.__wifiState.joinText, text);
        }
    }
});

// Falsified by: app.js wifiStartJoin, swallow every error.
test('a join the box refuses is reported and not followed', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    Object.assign(t.ctx, require('../../web/format.js'));
    t.ctx.wifiFollowJoin = () => assert.fail('followed');
    t.ctx.fetch = async () => ({ json: async () => ({ ErrorNumber: 1, ErrorMessage: 'no such profile' }) });
    await t.ctx.wifiConnectSaved({ Uuid: 'u1', Ssid: 'Home' }, 1);
    assert.equal(t.els['wifi-message'].textContent, 'Could not connect: no such profile');
});

// Falsified by: app.js wifiRenderNetworks, keep the last profile of a network instead of the first.
test('of two saved profiles for one network, the one that takes the new password is joined', async () => {
    const second = { Uuid: 'u2', Ssid: 'Home', SsidHex: '486f6d65', Mode: 'infrastructure', Autoconnect: true, Priority: 0 };
    assert.equal((await joinSetup({ more: [second] })).sent()[0].body.Uuid, 'u1');
    const failure = { Uuid: 'u1', Ssid: 'Home', SsidHex: '486f6d65', Reason: 'password' };
    const [save, connect] = (await joinSetup({ more: [second], failure, typed: 'right-password' })).sent();
    assert.deepEqual([save.body.Autoconnect, save.body.Priority, connect.body.Uuid], [false, 7, 'u1']);
});

// Falsified by: app.js wifiForget, read only the profiles again.
test('forgetting a network reads the status again, so its failed join goes too', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    Object.assign(t.ctx, require('../../web/format.js'));
    const refreshes = [];
    t.ctx.wifiRefresh = async (options) => { refreshes.push(options); };
    await t.ctx.wifiForget({ Uuid: 'u1', Ssid: 'Home' }, 1);
    assert.equal(refreshes.length, 1);
});

// Falsified by: app.js wifiApplyAp, drop the return for a hotspot that was not read yet.
test('an edit before the hotspot was read is not saved, and the page reads it', async () => {
    for (const answers of [true, false]) {
        for (const edit of ['wifi-ap-ssid', 'wifi-ap-pass', 'wifi-ap-toggle']) {
            const t = await setup({ apOn: false, confirmAnswer: { value: true } });
            t.ctx.__wifiState.ap = null;
            t.ctx.wifiRefresh = async () => { if (answers) t.ctx.__wifiState.ap = { Configured: true, Ssid: 'Rig', Band: 'bg' }; };
            Object.assign(t.els[edit], edit === 'wifi-ap-toggle' ? { checked: true } : { value: 'password123' });
            t.els[edit].handlers.change();
            await flush();
            assert.equal(t.sent().length, 0);
            assert.equal(t.els['wifi-ap-toggle'].checked, false);
            assert.match(t.els['wifi-message'].textContent, answers ? /Make the change again/ : /could not be read/);
        }
    }
});

// Falsified by: app.js wifiShowJoin, drop the early return for another message.
test('the page says how the last join ended, and leaves another message alone', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    Object.assign(t.ctx, require('../../web/format.js'));
    const line = t.els['wifi-message'];
    const failed = { State: 'connected', JoinFailure: { Ssid: 'Home', SsidHex: '486f6d65', Reason: 'password' } };
    t.ctx.wifiShowJoin(failed);  // a new visit to the page
    assert.match(line.textContent, /^Could not join "Home": the password is probably wrong/);
    assert.equal(line.style.color, 'var(--danger-text)');
    t.ctx.wifiJoinMessage('Joining Home...');
    for (const State of ['deactivating', 'connecting']) t.ctx.wifiShowJoin({ State });
    assert.equal(line.textContent, 'Joining Home...');
    t.ctx.wifiShowJoin({ State: 'connected' });
    assert.equal(line.textContent, '');
    t.ctx.wifiMessage('Could not forget: busy', true);
    t.ctx.wifiShowJoin(failed);
    assert.equal(line.textContent, 'Could not forget: busy');
});

// Falsified by: app.js wifiFollowJoin, drop the try/catch around the status request.
test('a join is followed until it ends, also while the box does not answer', async () => {
    for (const [last, polls] of [[{ State: 'connected' }, 5], [{ State: 'disconnected' }, 5], [null, 20]]) {
        const t = await setup({ apOn: false, confirmAnswer: { value: true } });
        Object.assign(t.ctx, require('../../web/format.js'));
        // The join failed, and the box goes back to the network it was on.
        const back = { State: 'connecting', JoinFailure: { Ssid: 'Home', SsidHex: '486f6d65', Reason: 'password' } };
        const answers = [{ State: 'deactivating' }, null, { State: 'connecting' }, back];
        let asked = 0;
        let refreshed = 0;
        t.ctx.setTimeout = (fn) => { fn(); return 0; };
        t.ctx.wifiRefresh = async () => { refreshed++; };
        t.ctx.fetch = async () => {
            const status = asked < answers.length ? answers[asked] : last;
            asked++;
            if (!status) throw new TypeError('Failed to fetch');
            return { json: async () => ({ ErrorNumber: 0, Value: status }) };
        };
        await t.ctx.wifiFollowJoin();
        assert.equal(asked, polls);
        assert.equal(refreshed, 1);
    }
});

// Falsified by: format.js wifiApStateText, return 'Off' for every hotspot that is not running.
test('the hotspot line tells standby from switched off', () => {
    const { wifiApStateText } = require('../../web/format.js');
    const one = { WirelessEnabled: true, Device: 'wlan0', ApDevice: 'wlan0' };
    const ap = { Configured: true, Autoconnect: true };
    assert.equal(wifiApStateText({ ...one, ApActive: true }, ap), 'On');
    assert.match(wifiApStateText(one, ap), /^On standby\. It starts when no saved network is in range\.$/);
    assert.match(wifiApStateText(one, { ...ap, Autoconnect: false }), /stays off after a restart/);
    assert.match(wifiApStateText({ ...one, ApDevice: 'ap0' }, ap), /starts again after a restart/);
    assert.match(wifiApStateText({ ...one, WirelessEnabled: false }, ap), /while WiFi is off/);
    assert.deepStrictEqual([wifiApStateText(one, { Configured: false }), wifiApStateText(one, null)], ['Off', 'Off']);
});

// Falsified by: format.js wifiJoinFailureText, drop the 'password' case.
test('a failed join is explained by its reason', () => {
    const { wifiJoinFailureText } = require('../../web/format.js');
    const text = (Reason) => wifiJoinFailureText({ Ssid: 'Home', SsidHex: '486f6d65', Reason });
    assert.match(text('password'), /"Home": the password is probably wrong\. Tap the network to enter it again/);
    assert.match(text('not-found'), /did not answer\. It may be out of range, or the password may be wrong/);
    assert.match(text('no-address'), /gave this device no address/);
    assert.match(text('other'), /out of range, or the password may be wrong/);
});

// Falsified by: app.js wifiRefresh, drop the wifiShowJoin call.
test('a visit to the WiFi card shows how the last join ended and whether the hotspot is on standby', async () => {
    const t = await setup({ apOn: false, confirmAnswer: { value: true } });
    Object.assign(t.ctx, require('../../web/format.js'));
    const src = fs.readFileSync(APP_JS, 'utf8');
    vm.runInContext(src.match(/async function wifiRefresh\(\) \{[\s\S]*?\n\}/)[0], t.ctx);  // setup() stubs it out
    t.els['wifi-ap-substate'] = makeEl();
    t.ctx.wifiRenderNetworks = async () => {};
    const replies = {
        '/status': { Available: true, WirelessEnabled: true, State: 'connected', Ssid: 'Old', Device: 'wlan0', ApDevice: 'wlan0',
                     JoinFailure: { Ssid: 'Home', SsidHex: '486f6d65', Reason: 'password' } },
        '/ap': { Configured: true, Ssid: 'Rig', Band: 'bg', Autoconnect: true },
        '/profiles': [],
    };
    t.ctx.fetch = async (url) => ({ json: async () => ({ ErrorNumber: 0, Value: replies[url.slice(url.lastIndexOf('/'))] }) });
    await t.ctx.wifiRefresh();
    assert.match(t.els['wifi-message'].textContent, /^Could not join "Home"/);
    assert.match(t.els['wifi-ap-substate'].textContent, /^On standby\./);
});
