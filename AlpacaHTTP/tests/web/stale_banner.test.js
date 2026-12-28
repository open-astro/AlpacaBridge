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

// Issue #1764 item 5: the stale-data banner. Runs the real device list and
// status poll of app.js (device_page_harness.js) against a stub page, a scripted
// fetch and a fake clock, and checks what the page shows: the banner and its
// text, the stale marker and the words beside the status dots, and when the
// next poll goes out.
//
// Run: node --test AlpacaHTTP/tests/web/stale_banner.test.js

const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const { APP_JS, loadDevicePage } = require('./device_page_harness.js');

// The server: 'ok' answers one connected camera, 'refuse' rejects at once (a
// stopped server), 'hang' never answers until the request is aborted, '500' is
// a non-OK answer with a well-formed body, 'bad' is a body that is not JSON, 'alpaca-error' is an
// answer with a non-zero ErrorNumber.
function makeServer(clock) {
    const server = { mode: 'ok', failedMode: 'ok', calls: [], failedCalls: [] };
    const never = (signal) => new Promise((resolve, reject) => {
        if (signal) signal.addEventListener('abort', () => reject(Object.assign(new Error('aborted'), { name: 'AbortError' })));
    });
    server.fetch = (url, opts) => {
        const signal = opts && opts.signal;
        // The /faileddevices listing: 'ok' answers no rows, 'hang' never answers until its request is aborted.
        if (url.includes('/faileddevices')) {
            server.failedCalls.push({ at: clock.now });
            return server.failedMode === 'hang' ? never(signal)
                : Promise.resolve({ ok: true, json: async () => ({ ErrorNumber: 0, Value: [] }) });
        }
        server.calls.push({ url, at: clock.now });
        switch (server.mode) {
        case 'ok':
            return Promise.resolve({ ok: true, json: async () => ({ ErrorNumber: 0, Value: [
                { DeviceType: 'Camera', DeviceNumber: 0, Connected: true } ] }) });
        case 'refuse':
            return Promise.reject(new TypeError('Failed to fetch'));
        case 'hang':
            return never(signal);
        case '500':
            // A well-formed body, so only the HTTP status makes it a failure.
            return Promise.resolve({ ok: false, status: 500, json: async () => ({ ErrorNumber: 0, Value: [] }) });
        case 'bad':
            return Promise.resolve({ ok: true, json: async () => { throw new SyntaxError('Unexpected token'); } });
        case 'alpaca-error':
            // Value is an array, so only the ErrorNumber makes it a failure.
            return Promise.resolve({ ok: true, json: async () => ({ ErrorNumber: 1280, ErrorMessage: 'x', Value: [] }) });
        default:
            throw new Error('unknown server mode ' + server.mode);
        }
    };
    return server;
}

const flush = async () => { for (let i = 0; i < 8; i++) await new Promise((r) => setImmediate(r)); };

function load({ hidden = false, ...globals } = {}) {
    const clock = { now: 0 };
    const timers = [];
    let nextId = 1;
    const schedule = (fn, ms, every) => {
        const id = nextId++;
        timers.push({ id, fn, at: clock.now + Math.max(0, ms || 0), every });
        return id;
    };
    const cancel = (id) => {
        const i = timers.findIndex((t) => t.id === id);
        if (i >= 0) timers.splice(i, 1);
    };

    const server = makeServer(clock);
    const page = loadDevicePage({
        fetch: server.fetch,
        hidden,
        Date: { now: () => clock.now },
        setTimeout: (fn, ms) => schedule(fn, ms, null),
        clearTimeout: cancel,
        setInterval: (fn, ms) => schedule(fn, ms, ms),
        clearInterval: cancel,
        ...globals,
    });
    const banner = page.element('link-banner');
    banner.hidden = true;

    // Run every timer due up to clock.now + ms, in time order, letting each
    // fetch settle before the next timer fires.
    async function advance(ms) {
        const target = clock.now + ms;
        for (let runs = 0; ; runs++) {
            assert.ok(runs < 10000, 'timers keep firing at the same instant (a zero or undefined delay?)');
            timers.sort((a, b) => a.at - b.at || a.id - b.id);
            const t = timers[0];
            if (!t || t.at > target) break;
            clock.now = t.at;
            if (t.every) t.at += t.every; else timers.shift();
            t.fn();
            await flush();
        }
        clock.now = target;
        await flush();
    }

    return { poll: page.app, clock, server, banner, page, advance };
}

// Advance in 100 ms steps until the banner shows; the time it took, or null.
async function msUntilBanner(t, limitMs) {
    for (let waited = 0; waited <= limitMs; waited += 100) {
        if (!t.banner.hidden) return waited;
        await t.advance(100);
    }
    return null;
}

test('a stopped server shows the banner within 10 s, with the age of the last data (#1764)', async () => {
    const t = load();
    t.poll.startDeviceStatusPoll();
    await t.advance(5000);  // one good poll at 5 s
    assert.strictEqual(t.server.calls.length, 1);
    assert.strictEqual(t.banner.hidden, true, 'the banner shows while the bridge answers');
    await t.advance(1);     // the server stops just after a good poll: the worst case
    t.server.mode = 'refuse';
    const waited = await msUntilBanner(t, 10000);
    assert.ok(waited !== null && waited <= 10000, `banner after ${waited} ms`);
    assert.match(t.banner.textContent, /^This box is not answering, trying again\. Last update \d+ s ago\.$/);
});

test('a hung poll is aborted after 4 s and still shows the banner within 10 s (#1764)', async () => {
    const t = load();
    t.poll.startDeviceStatusPoll();
    await t.advance(5000);
    await t.advance(1);
    t.server.mode = 'hang';
    const waited = await msUntilBanner(t, 10000);
    assert.ok(waited !== null && waited <= 10000, `banner after ${waited} ms`);
    assert.match(t.banner.textContent, /^This box is not answering/);
    // The aborted request no longer holds the in-flight guard: the bridge comes
    // back and the next poll goes out and clears the banner.
    t.server.mode = 'ok';
    const before = t.server.calls.length;
    await t.advance(5000);
    assert.ok(t.server.calls.length > before, 'no poll went out after the hung one');
    assert.strictEqual(t.banner.hidden, true);
});

test('a hung failed-devices listing is aborted and the poll goes on (#1764)', async () => {
    const t = load();
    t.poll.startDeviceStatusPoll();
    await t.advance(5000);
    t.server.failedMode = 'hang';  // the first listing answers, the second never does
    await t.advance(5000);
    assert.strictEqual(t.server.failedCalls.length, 2);
    // Each poll now waits out the 4 s abort, then schedules the next 5 s later: 19 s and 28 s.
    const before = t.server.calls.length;
    await t.advance(20000);
    assert.ok(t.server.calls.length >= before + 2, 'a hung /faileddevices held every later poll');
    // The bridge then stops: the next listing fails and the banner shows within 10 s.
    t.server.mode = 'refuse';
    const waited = await msUntilBanner(t, 10000);
    assert.ok(waited !== null && waited <= 10000, `banner after ${waited} ms`);
});

for (const mode of ['500', 'bad', 'alpaca-error']) {
    test(`a ${mode} answer counts as a failed poll (#1764)`, async () => {
        const t = load();
        t.poll.startDeviceStatusPoll();
        await t.advance(5000);
        t.server.mode = mode;
        await t.advance(5000);
        assert.strictEqual(t.banner.hidden, false, `no banner after a ${mode} answer`);
        // The box did answer, so the banner must not send anyone to check the network.
        assert.match(t.banner.textContent, /^The device list did not load, trying again\. Last update \d+ s ago\.$/);
    });
}

test('a failed poll keeps the dot, marks it stale and says what was; recovery clears it and the banner (#1764)', async () => {
    const t = load();
    t.poll.startDeviceStatusPoll();
    await t.advance(5000);
    assert.match(t.page.rows()[0], /class="status-dot status-connected"[^>]*><\/span>Connected</);
    assert.strictEqual(t.page.element('rig-status-text').textContent, 'Nothing needs attention');
    t.server.mode = 'refuse';
    for (let failures = 0; failures < 2; failures++) {  // a second failure does not stack anything
        await t.advance(5000);
        const row = t.page.rows()[0];
        assert.match(row, /class="status-dot status-connected stale"/, 'the dot lost its last state or is not marked stale');
        assert.match(row, />Was connected</, 'the words beside a stale dot claim the device is connected now');
        assert.doesNotMatch(row, />Connected</);
        assert.match(row, /Last known state/);
        assert.strictEqual(t.page.element('devices-title').innerHTML, 'This box is not answering');
        assert.strictEqual(t.page.element('rig-status-text').textContent, 'No answer from this box');
    }
    t.server.mode = 'ok';
    await t.advance(10000);
    assert.strictEqual(t.banner.hidden, true);
    assert.match(t.page.rows()[0], /class="status-dot status-connected"[^>]*><\/span>Connected</, 'the stale marker survived recovery');
    assert.strictEqual(t.page.element('rig-status-text').textContent, 'Nothing needs attention');
});

test('the This box page hears once that the box went away and once that it is back', async () => {
    const told = [];
    const t = load({ renderBoxState: () => told.push('away'), boxAnswersAgain: () => told.push('back') });
    t.poll.startDeviceStatusPoll();
    await t.advance(10000);
    assert.deepStrictEqual(told, [], 'told of an outage that was none');
    t.server.mode = 'refuse';
    await t.advance(5000);
    t.server.mode = 'ok';
    await t.advance(15000);
    assert.deepStrictEqual(told, ['away', 'back']);
});

test('failed polls back off 5, 5, 10 and 15 s, and a good one resets to 5 s (#1764)', async () => {
    const t = load();
    t.poll.startDeviceStatusPoll();
    await t.advance(5000);
    t.server.mode = 'refuse';
    await t.advance(60000);
    const at = t.server.calls.map((c) => c.at);
    const gaps = at.slice(1).map((v, i) => v - at[i]);
    // First gap: good poll to first failure (5 s). Then 5, 5, 10, 15, 15 ...
    assert.deepStrictEqual(gaps.slice(0, 6), [5000, 5000, 5000, 10000, 15000, 15000]);
    t.server.mode = 'ok';
    const last = at[at.length - 1];
    await t.advance(last + 15000 - t.clock.now);  // the next poll succeeds
    const good = t.server.calls[t.server.calls.length - 1].at;
    await t.advance(5000);
    assert.strictEqual(t.server.calls[t.server.calls.length - 1].at, good + 5000, 'no 5 s poll after recovery');
});

test('the poll and the banner run on every tab while the page is visible (#1764)', async () => {
    const t = load();
    t.page.element('devices-tab').className = 'tab-content';  // another tab is shown
    t.poll.startDeviceStatusPoll();
    await t.advance(5000);
    assert.strictEqual(t.server.calls.length, 1, 'no poll while another tab is shown');
    t.server.mode = 'refuse';
    await t.advance(5000);
    assert.strictEqual(t.banner.hidden, false);
});

test('a hidden page does not poll (#1764)', async () => {
    const t = load({ hidden: true });
    t.poll.startDeviceStatusPoll();
    await t.advance(30000);
    assert.strictEqual(t.server.calls.length, 0);
    assert.strictEqual(t.banner.hidden, true);
});

test('index.html invalidates the cached scripts and stylesheet the banner needs (#1764)', () => {
    // app.js now calls linkStatus, STATUS_POLL_MS and STATUS_POLL_TIMEOUT_MS from format.js: a browser holding
    // the old format.js would throw a ReferenceError and never start the poll, and an old style.css has no
    // .link-banner or .stale rules.
    const html = fs.readFileSync(path.join(__dirname, '..', '..', 'web', 'index.html'), 'utf8');
    const version = (re) => Number((html.match(re) || [])[1]);
    assert.ok(version(/src="\/web\/format\.js\?v=(\d+)"/) > 19, 'invalidate the cached format.js that lacks linkStatus');
    assert.ok(version(/src="\/web\/app\.js\?v=(\d+)"/) > 52, 'invalidate the cached app.js without the banner poll');
    assert.ok(version(/href="\/web\/style\.css\?v=(\d+)"/) > 35, 'invalidate the cached style.css without the banner rules');
});

test('the banner age counts up between backed-off polls (#1764)', async () => {
    const t = load();
    t.poll.startDeviceStatusPoll();
    await t.advance(5000);  // a good poll at 5 s
    t.server.mode = 'refuse';
    await t.advance(5000);  // the failed poll at 10 s shows the banner; the next poll is due at 15 s
    assert.strictEqual(t.banner.hidden, false);
    const age = () => Number(/Last update (\d+) s ago/.exec(t.banner.textContent)[1]);
    const before = age();
    const calls = t.server.calls.length;
    await t.advance(3000);  // no poll is due in these 3 s: only the once-a-second redraw can move the text
    assert.strictEqual(t.server.calls.length, calls, 'a poll went out inside the window');
    assert.strictEqual(age(), before + 3, 'the banner age did not count up between polls');
});

test('a good device listing counts as a bridge answer for the banner (#1764)', () => {
    // loadDevices() runs outside the poll, so its call is checked in the source: a load
    // that lists the devices must clear the banner and restart the age at once, not at the next backed-off poll.
    const src = fs.readFileSync(APP_JS, 'utf8');
    const start = src.search(/^async function loadDevices\(/m);
    assert.ok(start >= 0, 'app.js has no loadDevices');
    const body = src.slice(start, src.indexOf('\n}\n', start) + 2);
    assert.match(body, /devices = devices\.concat\(await fetchFailedDevices\(\)\);\s*noteBridgeAnswered\(\);/,
        'loadDevices no longer calls noteBridgeAnswered() after a good listing');
});
