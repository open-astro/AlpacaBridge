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


// The This box page: the pure helpers that word its state (clockFace,
// boxClockState, boxUpdateState, boxWifiHeadline, boxHeadline, wifiSignalWord,
// logFileDay, logFilePartEnd, logLevelChoices in format.js), and the page code of app.js that
// must not lose what a user typed or show text from outside as markup.
//
// Run: node --test AlpacaHTTP/tests/web/box_page.test.js
//
// The page may say only what the server said: "clock in sync" needs NTP, "up
// to date" needs a check that ran, and "online" is never said, because nothing
// on the box tests the internet.

const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const WEB = path.join(__dirname, '..', '..', 'web');
const read = (name) => fs.readFileSync(path.join(WEB, name), 'utf8');
const { formatServerClock, clockFace, clockDriftText, boxClockState, boxUpdateState, boxWifiHeadline, boxHeadline,
        wifiSignalWord, logFileDay, logFilePartEnd, logLevelChoices } = require(path.join(WEB, 'format.js'));

test('clockFace splits real formatServerClock output in every zone tier (#1764)', () => {
    // It matches formatServerClock's exact layout; a change to that layout
    // would otherwise leave --:-- on the page with no error.
    const date = new Date(Date.UTC(2026, 8, 11, 11, 30, 48));
    for (const zone of ['Pacific/Auckland', 'UTC', 'Not/A_Zone', '']) {
        const full = formatServerClock(date, zone);
        const face = clockFace(full);
        assert.strictEqual(`${face.date} ${face.time}:48 (${face.zone})`, full, `zone ${zone || '(viewer)'}`);
    }
    for (const nothing of [formatServerClock(new Date(NaN), 'UTC'), '', undefined]) {
        assert.deepStrictEqual(clockFace(nothing), { date: '', time: '--:--', zone: '' });
    }
});

test('clockDriftText says how far and which way, and nothing within 2 s', () => {
    for (const same of [null, undefined, NaN, 0, 2000, -2000]) assert.strictEqual(clockDriftText(same), '');
    assert.strictEqual(clockDriftText(-190000), '3 min behind this device');
    assert.strictEqual(clockDriftText(45000), '45 s ahead of this device');
    assert.strictEqual(clockDriftText(-5 * 3600 * 1000), '5 h behind this device');
    assert.strictEqual(clockDriftText(30 * 86400 * 1000), '30 days ahead of this device');
});

test('the clock is in sync only with NTP; every other source is named', () => {
    const headline = (desc, offset = 0, error = '') => boxClockState(desc, offset, error).headline;
    assert.strictEqual(headline({ ClockSource: 'ntp', ClockSynchronized: true }), 'clock in sync');
    assert.strictEqual(headline({ ClockSource: 'client', ClockSynchronized: false }), 'clock set by an app or by hand');
    assert.strictEqual(headline({ ClockSource: 'rtc', ClockSynchronized: false }), 'clock not checked');
    assert.strictEqual(headline({ ClockSource: 'none', ClockSynchronized: false }), 'clock not checked');
    // An older server reports no source: only the comparison with this device is known.
    assert.strictEqual(headline({}), 'clock matches this device');
    assert.strictEqual(headline({}, null), '');
    // The fix that is offered is one that this box accepts.
    assert.match(boxClockState({ ClockSource: 'none' }, 0, '').text, /connect a mount/);
    assert.doesNotMatch(boxClockState({ ClockSource: 'none', SyncSystemClockFromClients: false }, 0, '').text, /connect a mount/);
});

test('a clock that is off or invalid wins over its source', () => {
    const ntp = { ClockSource: 'ntp', ClockSynchronized: true };
    const off = boxClockState(ntp, -190000, '');
    assert.strictEqual(off.shape, 'error');
    assert.strictEqual(off.headline, 'clock 3 min behind this device');
    // Under NTP the box is right and Sync time is refused, so it must not be offered.
    assert.doesNotMatch(off.text, /Sync time/);
    assert.match(boxClockState({ ClockSource: 'rtc' }, -190000, '').text, /Press Sync time/);
    assert.deepStrictEqual(boxClockState(ntp, 0, 'Host clock is outside 2000-01-01..2100-01-01 UTC'),
                           { shape: 'error', text: 'This box has no valid time. Press Sync time.', headline: 'clock error' });
});

test('up to date is said only after a check that ran, lately', () => {
    const now = Date.UTC(2026, 11, 25);
    const checked = { InstalledVersion: '7.0.0', LatestVersion: '7.0.0', CheckEnabled: true, CheckedAt: now / 1000 - 3600 };
    const headline = (values) => boxUpdateState({ ...checked, ...values }, now).headline;
    assert.strictEqual(headline({}), 'up to date');
    assert.strictEqual(headline({ CheckedAt: now / 1000 - 30 * 86400 }), 'updates not checked lately');
    assert.strictEqual(headline({ LatestVersion: null }), 'updates not checked');
    assert.strictEqual(headline({ CheckError: 'Could not resolve host' }), 'update check failed');
    assert.strictEqual(headline({ CheckEnabled: false }), 'update check off');
    assert.strictEqual(headline({ CheckInProgress: true }), 'checking for updates');
    assert.strictEqual(headline({ LatestVersion: '7.1.0', UpdateAvailable: true }), 'version 7.1.0 is ready');
    assert.strictEqual(headline({ UpdateAvailable: true, Installer: { State: 'running' } }), 'installing an update');
    assert.strictEqual(boxUpdateState(checked, now).shape, 'connected');
    assert.strictEqual(boxUpdateState({ ...checked, CheckError: 'x' }, now).shape, 'error');
});

test('the WiFi words claim a joined network, never the internet', () => {
    const on = { Available: true, WirelessEnabled: true, State: 'connected', Ssid: 'Home', DeviceCount: 1, ApActive: false };
    const headline = (values) => boxWifiHeadline({ ...on, ...values });
    assert.strictEqual(headline({}), 'on WiFi');
    assert.strictEqual(headline({ WirelessEnabled: false }), 'WiFi off');
    assert.strictEqual(headline({ State: 'disconnected', Ssid: '' }), 'not on WiFi');
    // One radio: while the hotspot is on, Ssid is the hotspot's own name.
    assert.strictEqual(headline({ ApActive: true, Ssid: 'OpenAstro' }), 'on its own hotspot');
    // No adapter (or no NetworkManager to ask) says nothing, also when the request failed.
    assert.strictEqual(headline({ Available: false }), '');
    assert.strictEqual(boxWifiHeadline(null), '');
});

test('the headline waits for every part and leaves out what is not known', () => {
    assert.strictEqual(boxHeadline(['up to date', 'on WiFi', 'clock in sync'], true), 'Up to date, on WiFi, clock in sync');
    assert.strictEqual(boxHeadline(['up to date', undefined, 'clock in sync'], true), 'Checking this box');
    assert.strictEqual(boxHeadline(['', 'WiFi off', ''], true), 'WiFi off');
    assert.strictEqual(boxHeadline(['', '', ''], true), 'This box');
    assert.strictEqual(boxHeadline(['', '', ''], false), 'This box is not answering');
});

test('signal words and bars change at the same strength', () => {
    assert.deepStrictEqual([100, 66, 65, 33, 32, 0].map(wifiSignalWord), ['strong', 'strong', 'medium', 'medium', 'weak', 'weak']);
});

test('log files are named by the day on the box, across months and years', () => {
    assert.strictEqual(logFileDay('alpacabridge-2026-12-25.log', '2026-12-25'), 'Today');
    assert.strictEqual(logFileDay('alpacabridge-2026-12-24.log', '2026-12-25'), 'Yesterday');
    assert.strictEqual(logFileDay('alpacabridge-2026-12-31.log', '2027-01-01'), 'Yesterday');
    assert.strictEqual(logFileDay('alpacabridge-2026-12-23.log', '2026-12-25'), '23 December');
    assert.strictEqual(logFileDay('alpacabridge-2026-12-23.log', '2027-01-05'), '23 December 2026');
    assert.strictEqual(logFileDay('alpacabridge-2026-12-25.2.log', '2026-12-25'), 'Today, older part 2');
    // The box's date is not known until its clock has been read.
    assert.strictEqual(logFileDay('alpacabridge-2026-12-25.log', ''), '25 December 2026');
    assert.strictEqual(logFileDay('other.log', '2026-12-25'), 'other.log');
});

test('a part of a day says when it ends, a whole day does not', () => {
    const written = clockFace(formatServerClock(new Date(Date.UTC(2026, 11, 25, 13, 53)), 'UTC'));
    assert.strictEqual(logFilePartEnd('alpacabridge-2026-12-25.1.log', written), ', until 13:53');
    assert.strictEqual(logFilePartEnd('alpacabridge-2026-12-25.log', written), '');
    // No time is known for a file the server gave none, so none is shown.
    assert.strictEqual(logFilePartEnd('alpacabridge-2026-12-25.1.log', clockFace('')), '');
});

test('the log level offers what the server supports, in order', () => {
    assert.deepStrictEqual(logLevelChoices(['trace', 'INFO', 'Error']).map((l) => l.level), ['ERROR', 'INFO', 'TRACE']);
    assert.strictEqual(logLevelChoices(undefined).length, 6);
});

// The source of one top-level function of app.js.
function appFunction(name) {
    const m = new RegExp(`^(?:async )?function ${name}\\([\\s\\S]*?\\n\\}`, 'm').exec(read('app.js'));
    assert.ok(m, 'no ' + name + ' in app.js');
    return m[0];
}

test('a reload fills a settings field but never wipes text that is not saved', () => {
    const els = { field: { value: '', dataset: { save: 'button' } }, button: { disabled: true } };
    const ctx = { document: { getElementById: (id) => els[id] } };
    vm.createContext(ctx);
    vm.runInContext(appFunction('fillSetting') + appFunction('syncSaveButton'), ctx);
    ctx.fillSetting('field', 'Backyard Rig');
    assert.strictEqual(els.field.value, 'Backyard Rig');
    assert.strictEqual(els.button.disabled, true);
    els.field.value = 'Back';
    ctx.fillSetting('field', 'Backyard Rig');
    assert.strictEqual(els.field.value, 'Back');
    assert.strictEqual(els.button.disabled, false, 'text that is not saved can be saved');
    els.field.value = 'Backyard Rig';
    ctx.fillSetting('field', 'Barn');
    assert.strictEqual(els.field.value, 'Barn', 'a change made elsewhere shows when nothing was typed');
});

test('an opened section stays in view while the page loads, until the user acts', async () => {
    let scrolled = 0;
    const page = new EventTarget();
    const ctx = {
        AbortController, Promise,
        window: Object.assign(page, { location: { hash: '#logs' } }),
        menuView: () => ({ section: 'logging-section' }),
        document: { getElementById: (id) => { assert.strictEqual(id, 'logging-section'); return { scrollIntoView: () => { scrolled++; } }; } },
    };
    vm.createContext(ctx);
    vm.runInContext(appFunction('keepSectionInView'), ctx);
    const done = [];
    ctx.keepSectionInView([0, 1, 2].map((i) => new Promise((resolve) => { done[i] = resolve; })));
    const settle = () => new Promise((resolve) => setImmediate(resolve));
    done[1]();
    await settle();
    assert.strictEqual(scrolled, 1);
    done[0]();
    await settle();
    assert.strictEqual(scrolled, 2);
    page.dispatchEvent(new Event('wheel'));
    done[2]();
    await settle();
    assert.strictEqual(scrolled, 2, 'the page must not move under a user who scrolls');
});

// Runs functions of app.js with `globals` in place of the rest of the page.
function runApp(names, globals) {
    const ctx = vm.createContext({ API_BASE: '', LOG_FILES_ENDPOINT: '/logfiles', ...globals });
    vm.runInContext(names.map(appFunction).join('\n'), ctx);
    return ctx;
}

const json = (body) => ({ ok: true, headers: { get: () => 'application/json' }, json: async () => body });

test('a log file the box refuses to delete is not called deleted', async () => {
    let answer;
    const said = [];
    const page = runApp(['deleteLogFile'], {
        confirmDialog: async () => true, loadLogFiles: async () => {}, setLogFilesStatus: (text) => said.push(text),
        fetch: async () => json(answer),
    });
    // A failed delete comes with HTTP 200.
    answer = { ErrorNumber: 0x500, ErrorMessage: 'Failed to delete log file: Permission denied' };
    await page.deleteLogFile('a.log');
    assert.strictEqual(said.pop(), 'Failed to delete a.log: Failed to delete log file: Permission denied');
    answer = { ErrorNumber: 0, ErrorMessage: '', Value: { Deleted: 'a.log' } };
    await page.deleteLogFile('a.log');
    assert.strictEqual(said.pop(), 'Deleted a.log.');
});

test('the log viewer shows the file pressed last, and stays closed after Hide', async () => {
    const answers = {};
    const shown = [];
    const said = [];
    const page = runApp(['viewLogFile', 'clearLogFileViewer'], {
        logFileAsk: 0, viewedLogFile: '', INLINE_VIEW_MAX_BYTES: 100, placeLogFileViewer() {},
        document: { getElementById: () => ({}) },
        setLogFileViewer: (name) => shown.push(name), setLogFilesStatus: (text) => said.push(text),
        fetch: (url) => new Promise((resolve, reject) => { answers[url.split('/').pop()] = { resolve, reject }; }),
    });
    const text = { ok: true, headers: { get: () => 'text/plain' }, text: async () => 'x' };
    const slow = page.viewLogFile('today.log', 1);
    const quick = page.viewLogFile('yesterday.log', 1);
    answers['yesterday.log'].resolve(text);
    await quick;
    answers['today.log'].resolve(text);
    await slow;
    assert.deepStrictEqual(shown, ['yesterday.log'], 'a slow answer replaced the file pressed after it');
    // Refresh reads the open file again; Hide while that runs.
    const again = page.viewLogFile('today.log', 1);
    page.clearLogFileViewer();
    answers['today.log'].resolve(text);
    await again;
    assert.deepStrictEqual(shown, ['yesterday.log'], 'the file came back after Hide');
    assert.strictEqual(said.pop(), '', 'the line still says that a file loads');
    const failing = page.viewLogFile('today.log', 1);
    page.clearLogFileViewer();
    answers['today.log'].reject(new Error('gone'));
    await failing;
    assert.strictEqual(said.pop(), '', 'a file nobody waits for reported an error');
});

test('the newest log opens by itself once, beside the list and never when it is too large to show', () => {
    const run = (values) => {
        const opened = [];
        const page = runApp(['openNewestLog'], {
            logFiles: [{ Name: 'new.log', Size: 10 }, { Name: 'old.log', Size: 1 }], logsSeen: true, newestLogOpened: false,
            viewedLogFile: '', detailsBeside: { matches: true }, INLINE_VIEW_MAX_BYTES: 100,
            viewLogFile: (name) => opened.push(name), ...values,
        });
        page.openNewestLog();
        page.openNewestLog();
        return opened;
    };
    assert.deepStrictEqual(run({}), ['new.log']);
    assert.deepStrictEqual(run({ logsSeen: false }), [], 'a file was fetched before the user got to the logs');
    assert.deepStrictEqual(run({ detailsBeside: { matches: false } }), [], 'on a narrow screen it would push the list down');
    assert.deepStrictEqual(run({ viewedLogFile: 'old.log' }), []);
    assert.deepStrictEqual(run({ logFiles: [{ Name: 'new.log', Size: 101 }] }), []);
    assert.deepStrictEqual(run({ logFiles: [] }), []);
});

test('This box is read again when it is opened, when its menu link is pressed again and when the box is back', () => {
    let reads = 0;
    let open = false;
    const page = runApp(['noticeBoxPage', 'boxAnswersAgain'], {
        boxPageOpen: false, boxState: { desc: {} }, renderBoxState() {}, keepSectionInView() {},
        refreshServerInfo: () => { reads += 1; },
        document: { getElementById: () => ({ classList: { contains: () => open } }) },
    });
    const press = (link, defaultPrevented) =>
        page.noticeBoxPage({ type: 'click', defaultPrevented, target: { closest: () => (link ? {} : null) } });
    const readsAfter = (act) => { const before = reads; act(); return reads - before; };
    assert.strictEqual(readsAfter(() => press(true, true)), 0, 'another page was opened');
    assert.strictEqual(readsAfter(() => page.boxAnswersAgain()), 0, 'nobody looks at This box');
    open = true;
    assert.strictEqual(readsAfter(() => press(true, true)), 1, 'opening the page');
    assert.strictEqual(readsAfter(() => press(true, true)), 1, 'the menu link of the open page');
    assert.strictEqual(readsAfter(() => press(false, false)), 0, 'a press on anything else');
    assert.strictEqual(readsAfter(() => press(true, false)), 0, 'a link opened in a new tab');
    assert.strictEqual(readsAfter(() => page.boxAnswersAgain()), 1, 'the box is back');
    page.boxPageOpen = false;
    page.boxState.desc = null;
    assert.strictEqual(readsAfter(() => page.boxAnswersAgain()), 1, 'the menu has no rig name yet');
});

test('while the box does not answer, This box claims nothing about it', () => {
    const els = {};
    const page = runApp(['renderBoxState'], {
        ...require(path.join(WEB, 'format.js')), devicesPhase: 'ready', serverClockOffsetMs: 0, serverClockErrorText: '',
        boxState: { desc: { ClockSource: 'ntp', ClockSynchronized: true }, wifi: { Available: false },
                    update: { InstalledVersion: '7.0.0', LatestVersion: '7.0.0', CheckEnabled: true } },
        document: { getElementById: (id) => (els[id] = els[id] || {}) },
    });
    page.renderBoxState();
    assert.strictEqual(els['server-title'].textContent, 'Up to date, clock in sync');
    page.devicesPhase = 'lost';
    page.renderBoxState();
    assert.strictEqual(els['server-title'].textContent, 'This box is not answering');
    assert.strictEqual(els['server-clock-state'].textContent, 'Clock state unknown');
    assert.strictEqual(els['update-summary'].textContent, 'Update state unknown');
});

test('only a part that got no answer is asked for again by the clock refresh', () => {
    const page = runApp(['setBoxState'], { boxState: {}, unansweredParts: new Set(), renderBoxState() {}, TypeError });
    page.setBoxState('wifi', null, new TypeError('Failed to fetch'));
    assert.deepStrictEqual([...page.unansweredParts], ['wifi']);
    // The same error every minute would be a poll: a host without a system bus gives one.
    page.setBoxState('wifi', null, new Error('cannot connect to system bus'));
    assert.deepStrictEqual([...page.unansweredParts], []);
    page.setBoxState('desc', null, new TypeError('Failed to fetch'));
    page.setBoxState('desc', {});
    assert.deepStrictEqual([...page.unansweredParts], []);
    assert.match(appFunction('refreshServerClockOffset'), /if \(result !== null && unansweredParts\.size > 0\) \{\s*refreshServerInfo\(\);/);
});

// Falsified by: format.js wifiApStateText, return 'Off' for every hotspot that is not running.
test('the hotspot line tells standby from switched off', () => {
    const { wifiApStateText } = require(path.join(WEB, 'format.js'));
    const one = { WirelessEnabled: true, Device: 'wlan0', ApDevice: 'wlan0' };
    const ap = { Configured: true, Autoconnect: true };
    assert.match(wifiApStateText({ ...one, ApActive: true }, ap), /^On\. Join it/);
    assert.match(wifiApStateText(one, ap), /^On standby\. It starts when no saved network is in range\.$/);
    assert.match(wifiApStateText(one, { ...ap, Autoconnect: false }), /stays off after a restart/);
    assert.match(wifiApStateText({ ...one, ApDevice: 'ap0' }, ap), /starts again after a restart/);
    assert.match(wifiApStateText({ ...one, WirelessEnabled: false }, ap), /while WiFi is off/);
    assert.deepStrictEqual([wifiApStateText(one, { Configured: false }), wifiApStateText(one, null)], ['Off', 'Off']);
});

// Falsified by: format.js wifiJoinFailureText, drop the 'password' case.
test('a failed join is explained by its reason', () => {
    const { wifiJoinFailureText } = require(path.join(WEB, 'format.js'));
    const text = (Reason) => wifiJoinFailureText({ Ssid: 'Home', SsidHex: '486f6d65', Reason });
    assert.match(text('password'), /"Home": the password is probably wrong\. Press Join to enter it again/);
    assert.match(text('not-found'), /did not answer\. It may be out of range, or the password may be wrong/);
    assert.match(text('no-address'), /gave this box no address/);
    assert.match(text('other'), /out of range, or the password may be wrong/);
});

test('a visit reuses a recent WiFi scan; Scan again and a change of the WiFi make a new one', async () => {
    const calls = [];
    const status = { Available: true, WirelessEnabled: true };
    let now = 1e12;
    const list = { children: [] };
    const page = runApp(['wifiRefresh', 'wifiRenderNetworks', 'wifiScanClicked'], {
        ...require(path.join(WEB, 'format.js')), Date: { now: () => now }, WIFI_SCAN_FRESH_MS: 180000,
        wifiState: { status: null, ap: null, profiles: [], networks: [], scannedAt: 0 },
        wifiApi: async (sub) => { calls.push(sub); return sub === '/status' ? status : []; },
        wifiEl: (id) => (id === 'wifi-networks' ? list : { querySelector: () => ({}), getAttribute: () => null,
                                                           setAttribute() {}, removeAttribute() {} }),
        document: { querySelector: () => ({}) }, setBoxState() {}, wifiShow() {}, wifiShowJoin() {}, wifiRenderAdapters() {},
        focusedButton: () => null, focusButton() {},
    });
    const scans = async (act) => { calls.length = 0; await act(); return calls.filter((sub) => sub === '/scan').length; };
    const visit = () => page.wifiRefresh({ scan: false });
    assert.strictEqual(await scans(visit), 1, 'the first visit has no networks to show');
    assert.strictEqual(await scans(visit), 0, 'a visit scanned again');
    assert.strictEqual(await scans(() => page.wifiRefresh()), 1, 'after a change of the WiFi');
    assert.strictEqual(await scans(() => page.wifiScanClicked()), 1);
    assert.ok(calls.includes('/status'), 'Scan again left the state of the box as it was');
    now += 180001;
    assert.strictEqual(await scans(visit), 1, 'an old scan was kept');
    status.WirelessEnabled = false;
    assert.strictEqual(await scans(visit), 0);
    status.WirelessEnabled = true;
    assert.strictEqual(await scans(visit), 1, 'the networks from before the radio was off were kept');
    assert.match(appFunction('refreshServerInfo'), /wifiRefresh\(\{ scan: false \}\)/);
});

// Falsified by: app.js wifiRefresh, drop the wifiShowJoin call.
test('a visit to the WiFi page shows how the last join ended and whether the hotspot is on standby', async () => {
    const status = { Available: true, WirelessEnabled: true, Device: 'wlan0', ApDevice: 'wlan0', JoinFailure: { Reason: 'password' } };
    const els = {};
    const shown = [];
    const page = runApp(['wifiRefresh'], {
        ...require(path.join(WEB, 'format.js')),
        wifiState: { status: null, ap: null, profiles: [] },
        wifiApi: async (sub) => ({ '/status': status, '/ap': { Configured: true, Ssid: 'Rig', Autoconnect: true } })[sub] || [],
        wifiEl: (id) => els[id] || (els[id] = {}),
        document: { querySelector: () => ({}) }, setBoxState() {}, wifiShow() {}, wifiShowJoin(s) { shown.push(s); },
        wifiRenderAdapters() {}, wifiSetBandUi() {}, wifiRenderNetworks() {},
    });
    await page.wifiRefresh({ scan: false });
    assert.deepStrictEqual(shown, [status]);
    assert.match(els['wifi-ap-substate'].textContent, /^On standby\./);
});

test('log text and file names are written as text, never as markup', () => {
    assert.match(appFunction('setLogFileViewer'), /body\.textContent = /);
    for (const name of ['setLogFileViewer', 'highlightLogErrors', 'placeLogFileViewer', 'labelLogFiles']) {
        assert.doesNotMatch(appFunction(name), /innerHTML/, name);
    }
    // The one innerHTML of a row holds no value from the server.
    assert.doesNotMatch(/innerHTML = ([\s\S]*?);\n/.exec(appFunction('logFileRowElement'))[1], /file\.|\$\{/);
});
