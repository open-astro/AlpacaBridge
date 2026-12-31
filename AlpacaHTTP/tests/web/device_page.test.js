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

// The Devices page: the words of its headline, rows and problem cards
// (format.js), and what a load and the status poll do with a new listing
// (app.js, run through device_page_harness.js).
//
// Run: node --test AlpacaHTTP/tests/web/device_page.test.js

const test = require('node:test');
const assert = require('node:assert');

const f = require('../../web/format.js');
const { loadDevicePage } = require('./device_page_harness.js');

const CONNECTED = { Connected: true, ActiveClients: 1, LastClientRequestAgeMs: 500 };
const QUIET = { Connected: true, ActiveClients: 1, LastClientRequestAgeMs: 125000 };
const IDLE = { Connected: false, ActiveClients: 0 };
const PROBLEM = { Connected: false, ActiveClients: 0, LastConnectError: 'No ZWO EFW wheels detected' };

const headline = (devices, phase = 'ready') => {
    const h = f.devicesHeadline(f.deviceSummary(devices), phase);
    return h.text + '|' + h.attention;
};

test('the headline counts connected, idle and attention, and a quiet device is idle', () => {
    assert.deepStrictEqual(f.deviceSummary([CONNECTED, CONNECTED, QUIET, IDLE, PROBLEM]),
        { total: 5, connected: 2, idle: 2, attention: 1 });
    assert.strictEqual(headline([CONNECTED, CONNECTED, QUIET, PROBLEM]), '2 connected, 1 idle, |1 needs attention');
    assert.strictEqual(headline([CONNECTED, PROBLEM, PROBLEM]), '1 connected, |2 need attention');
});

test('the headline leaves out what is zero and has words for every rig', () => {
    assert.strictEqual(headline([]), 'No devices yet|');
    assert.strictEqual(headline([CONNECTED]), '1 connected|');
    assert.strictEqual(headline([IDLE]), '1 idle|');
    assert.strictEqual(headline([CONNECTED, CONNECTED]), 'All 2 connected|');
    assert.strictEqual(headline([IDLE, QUIET]), 'All 2 idle|');
    assert.strictEqual(headline([PROBLEM]), '|1 needs attention');
    assert.strictEqual(headline([], 'loading'), 'Loading devices|');
    assert.strictEqual(headline([CONNECTED], 'lost'), 'This box is not answering|');
    assert.strictEqual(headline([CONNECTED], 'refused'), 'The device list did not load|');
});

test('the state line in the menu says what needs attention, and never "fine" for a box that does not answer', () => {
    const rig = (devices, phase = 'ready') => f.rigStatusLine(f.deviceSummary(devices), phase);
    assert.deepStrictEqual(rig([CONNECTED, IDLE, PROBLEM]), { state: 'error', text: '1 of 3 needs attention' });
    assert.deepStrictEqual(rig([PROBLEM, PROBLEM, IDLE]), { state: 'error', text: '2 of 3 need attention' });
    assert.deepStrictEqual(rig([CONNECTED, IDLE]), { state: 'connected', text: 'Nothing needs attention' });
    assert.deepStrictEqual(rig([IDLE]), { state: 'idle', text: 'Nothing needs attention' });
    assert.deepStrictEqual(rig([]), { state: 'idle', text: 'No devices yet' });
    assert.deepStrictEqual(rig([CONNECTED], 'lost'), { state: 'error', text: 'No answer from this box' });
    assert.deepStrictEqual(rig([CONNECTED], 'refused'), { state: 'error', text: 'Device list did not load' });
});

test('a row says the state in a word and who is using the device in a line', () => {
    const words = (device, stale = false) => { const w = f.deviceWords(device, stale); return `${w.state}: ${w.word}; ${w.line}`; };
    assert.strictEqual(words(CONNECTED), 'connected: Connected; 1 app using it');
    assert.strictEqual(words({ ...CONNECTED, ActiveClients: 2 }), 'connected: Connected; 2 apps in the last 10 minutes');
    assert.strictEqual(words(IDLE), 'idle: Idle; No app connected');
    assert.strictEqual(words(QUIET), 'quiet: Idle; Connected, no app request for 125 s');
    assert.strictEqual(words({ Connected: true, ActiveClients: 1 }), 'quiet: Idle; Connected, no app request in the last 10 min');
    assert.strictEqual(words(PROBLEM), 'error: Problem; ');
    // An older server sends no ActiveClients: nothing is known about apps.
    assert.strictEqual(words({ Connected: true }), 'connected: Connected; ');
    assert.strictEqual(words({ Connected: false }), 'idle: Idle; ');
});

test('while the box does not answer, a row says what was, not what is', () => {
    for (const [device, word] of [[CONNECTED, 'Was connected'], [QUIET, 'Was idle'], [IDLE, 'Was idle'], [PROBLEM, 'Had a problem']]) {
        assert.deepStrictEqual(f.deviceWords(device, true),
            { state: f.deviceStatus(device).state, word, line: 'Last known state' });
    }
});

test('a problem card keeps the words of the driver', () => {
    assert.deepStrictEqual(f.problemText(PROBLEM), { title: 'No ZWO EFW wheels detected', more: '' });
    assert.deepStrictEqual(f.problemText({ Connected: true, LinkFault: 'no answer for 12 s' }),
        { title: 'This device stopped answering.', more: 'no answer for 12 s' });
    assert.deepStrictEqual(f.problemText({ ...PROBLEM, LinkFault: 'gone' }),
        { title: 'No ZWO EFW wheels detected', more: 'It also stopped answering: gone' });
    assert.strictEqual(f.problemText({ LoadError: true }).title, 'This device did not load.');
    assert.strictEqual(f.problemText({}).title, 'The state of this device could not be read.');
});

// Texts the drivers really throw, with the settings they are thrown for.
const SERIAL = { connectionType: 'serial', portPath: '/dev/ttyUSB0' };
const NETWORK = { connectionType: 'network', host: '10.0.0.9' };
const DRIVER_ERRORS = [
    ['missing', 'No ZWO EFW wheels detected'],
    ['missing', 'ZWO EFW 1f2a not attached (1 found); plug it in and Connect again, or re-save the device'],
    ['missing', 'Failed to open serial port /dev/ttyUSB0: No such file or directory', SERIAL],
    ['missing', 'No Sky-Watcher motor controller found on any serial port or via Wi-Fi discovery (UDP 11880).'],
    ['missing', 'gp_camera_init failed (camera not connected or busy)'],
    ['permission', 'Failed to open serial port /dev/ttyUSB0: Permission denied', SERIAL],
    ['permission', 'EFWOpen failed: EFW_ERROR_GENERAL_ERROR (device index 0 of 0 enumerated devices, /dev/hidraw3: permission denied)'],
    ['busy', 'Failed to open serial port /dev/ttyUSB0: Device or resource busy (another program holds it open exclusively)', SERIAL],
    ['scanning', 'Serial port /dev/ttyUSB0 is busy: the iOptron auto-detect scan is still probing it. Try again in a few seconds.', SERIAL],
    ['port-shared', 'Serial port /dev/ttyUSB0 is already in use by the connected ZWO mount. Each device needs its own port; '
        + 'check the port setting of both devices.', SERIAL],
    ['port-shared', 'SVBONY SV905C already claimed by another configured device - set a distinct Camera Index per camera'],
    ['port-shared', 'this device is held by another connected device'],
    ['port-shared', 'ZWO camera at index 0 belongs to another device entry; pick this entry\u2019s camera again'],
    ['one-only', 'Only one iOptron mount per bridge: another iOptron mount is connected'],
    ['name', 'Failed to connect to OnStep mount: host not found (Name or service not known)', NETWORK],
    ['refused', 'Failed to connect to TheSkyX at 10.0.0.4:3040: Connection refused', NETWORK],
    ['silent', 'Failed to connect to iOptron mount: No route to host', NETWORK],
    ['silent', 'Failed to connect to iOptron mount: no answer within 5000 ms', NETWORK],
    ['silent', 'Timeout waiting for SynScan response', SERIAL],
    ['silent', "No SVBONY SV241 answered on /dev/ttyUSB0 (x). Check the box's USB cable and power, and that no other program "
        + 'has its port open.', SERIAL],
    ['wrong-device', 'The device on this port is not an OnStep controller (:GVP# answered "x")', SERIAL],
    ['wrong-device', 'Device on /dev/ttyUSB0 reported model code 5035, another iOptron product, not an iEAF', SERIAL],
    ['setting', "WandererCover: portPath is required when connectionType is 'serial' (or use 'auto')."],
    ['setting', 'QHY CFW3 connectionType "serial" requires portPath: set the serial port in the device settings'],
    ['firmware', 'WandererRotator firmware 1 is older than the minimum supported 2; please upgrade the firmware'],
    ['board', "Failed to open GPIO chip '/dev/gpiochip4': Permission denied"],
    ['login', 'OpenWeather refused the API key (HTTP 401); a new key can take two hours to work'],
    ['limit', 'OpenWeather call limit reached (HTTP 429); raise pollIntervalSeconds'],
    ['web', 'Allsky image URL answered HTTP 404'],
    ['bluetooth', 'No Bluetooth adapter found'],
    ['depends', 'Conditions safety: ObservingConditions 0 did not connect: HTTP 500'],
    ['general', 'Something nobody has seen'],
];

test('the steps on a problem card follow the kind of error the driver reported', () => {
    for (const [kind, text, config] of DRIVER_ERRORS) {
        assert.strictEqual(f.problemHelp({ LastConnectError: text, Config: config || {} }).kind, kind, text);
    }
    assert.strictEqual(f.problemHelp({ LoadError: true }).kind, 'load');
    assert.strictEqual(f.problemHelp({ Connected: true, LinkFault: 'no answer for 12 s' }).kind, 'link');
    assert.strictEqual(f.problemHelp({}).kind, 'unavailable');
});

test('every problem gets two or three short steps', () => {
    const devices = DRIVER_ERRORS.flatMap(([, text]) => [{}, SERIAL, NETWORK].map(Config => ({ LastConnectError: text, Config })))
        .concat({ LoadError: true }, { LinkFault: 'x' }, { LinkFault: 'x', Config: NETWORK }, {});
    for (const device of devices) {
        const { steps } = f.problemHelp(device);
        assert.ok(steps.length === 2 || steps.length === 3, JSON.stringify([device, steps]));
        steps.forEach(step => assert.match(step, /^[A-Z][^\u2014]{8,110}[.?!]$/));
    }
});

test('the steps fit how the device is reached: no cable to push for a network device', () => {
    const first = (text, Config, Vendor) => f.problemHelp({ LastConnectError: text, Config, Vendor }).steps[0];
    assert.match(first('No ZWO EFW wheels detected', {}), /cable/);
    assert.match(first('Timeout waiting for a response', SERIAL), /cable/);
    for (const config of [NETWORK, { upstreamHost: '10.0.0.2' }, { weewxUrl: 'http://weewx.local/alpaca.json' }]) {
        assert.match(first('no answer within 5000 ms', config), /same network/);
    }
    assert.match(first('no answer within 5000 ms', { apiKey: '' }, 'openweather'), /internet/);
    assert.match(first('no answer within 5000 ms', {}, 'openmeteo'), /internet/);
    assert.match(first('the station did not answer', {}, 'jackery'), /close to this box/);
    // Auto-detect looked on USB and on the network: either can be the way in.
    assert.match(first('No Sky-Watcher motor controller found on any serial port or via Wi-Fi discovery (UDP 11880).',
        { connectionType: 'auto' }), /cable or its WiFi/);
});

test('a settings label reads like the rest of the page and keeps its abbreviations', () => {
    for (const [form, row] of [['Serial Port:', 'Serial port'], ['TCP Port:', 'TCP port'], ['iFR Index:', 'iFR index'],
        ['WeeWX JSON URL:', 'WeeWX JSON URL'], ['Filter Names (optional):', 'Filter names']]) {
        assert.strictEqual(f.settingLabel(form), row);
    }
});

test('a saved port list reads as words, not as JSON', () => {
    assert.strictEqual(f.listSettingText([{ gpio: 13, name: 'Dew heater', pwm: true }, { gpio: 18, name: '', pwm: false }]),
        'Dew heater (GPIO 13, PWM), Port 2 (GPIO 18)');
    assert.strictEqual(f.listSettingText(['a', 2]), 'a, 2');
    // The iMate saves no names: its ports go by what is printed on the box.
    assert.strictEqual(f.listSettingText([{ pwm: false }, { pwm: true }, { pwm: false }], f.IMATE_PORT_NAMES),
        'DC3 (always on), DC1 (PWM), DC2');
});

// ---- the page ----

const row = (DeviceType, DeviceNumber, extra = {}) =>
    ({ DeviceType, DeviceNumber, DeviceName: DeviceType + ' ' + DeviceNumber, UniqueID: DeviceType + DeviceNumber, Vendor: 'zwo',
       ...CONNECTED, ...extra });
const answer = (value) => ({ ok: true, json: async () => ({ ErrorNumber: 0, Value: value }) });

test('a poll that finds a device added or removed elsewhere tells the rest of the page; a new name only redraws the list on Add', () => {
    let told = 0;
    let named = 0;
    const { app } = loadDevicePage({ onDevicesChanged: () => { told += 1; }, drawOnRig: () => { named += 1; } });
    const polls = [
        ['first list', [row('Camera', 0)], 1],
        ['same set, other state', [row('Camera', 0, IDLE)], 1],
        ['added', [row('Camera', 0), row('Focuser', 0)], 2],
        // Drivers learn the name of the model on Connect: no reason to look for gear, which can open a camera.
        ['renamed', [row('Camera', 0, { DeviceName: 'Guide camera' }), row('Focuser', 0)], 2],
        ['same set, other order', [row('Focuser', 0), row('Camera', 0, { DeviceName: 'Guide camera' })], 2],
        ['removed', [row('Focuser', 0)], 3],
    ];
    for (const [what, devices, expected] of polls) {
        app.showDevices(devices);
        assert.strictEqual(told, expected, what);
    }
    app.showDevices([row('Focuser', 0)], true);
    assert.strictEqual(told, 4, 'a load tells about the same set too');
    assert.strictEqual(named, 1, 'the new name');
});

test('the list is in the order of the device types, and a device that failed and has loaded since is there once', () => {
    const { app } = loadDevicePage({});
    app.showDevices([row('Switch', 0), row('Camera', 1), row('Camera', 0), row('Telescope', 0),
        { ...row('camera', 0), LoadError: true }]);
    assert.deepStrictEqual(Array.from(app.devices(), d => d.DeviceName), ['Telescope 0', 'Camera 0', 'Camera 1', 'Switch 0']);
    assert.ok(app.devices().every(d => d.LoadError !== true), 'the loaded device wins');
});

test('text from the server is escaped in a row', () => {
    const { app } = loadDevicePage({});
    app.showDevices([row('Camera', 0, { DeviceName: '<img src=x onerror="alert(1)">' })]);
    assert.ok(!app.rows()[0].includes('<img'));
    assert.ok(app.rows()[0].includes('&lt;img src=x onerror=&quot;alert(1)&quot;&gt;'));
});

test('a row says that a device has a setup warning', () => {
    const { app } = loadDevicePage({});
    app.showDevices([row('Telescope', 0, { RegistrationWarning: 'No site saved' }), row('Camera', 0)]);
    assert.deepStrictEqual(Array.from(app.rows(), html => html.includes('Has a setup warning')), [true, false]);
});

test('a load that fails with a list on screen keeps the list; without one it offers another try', async () => {
    let online = false;
    const page = loadDevicePage({ fetch: async (url) => {
        if (!online) throw new TypeError('Failed to fetch');
        return answer(url.includes('faileddevices') ? [] : [row('Camera', 0)]);
    } });
    assert.strictEqual(await page.app.loadDevices(), false);
    assert.strictEqual(page.element('devices-title').innerHTML, 'This box is not answering');
    online = true;
    assert.strictEqual(await page.app.loadDevices(), true);
    assert.strictEqual(page.element('menu-device-count').textContent, '1');
    online = false;
    assert.strictEqual(await page.app.loadDevices(), false);
    assert.strictEqual(page.app.devices().length, 1);
});

test('a list that the box refuses is not called a box that does not answer', async () => {
    const page = loadDevicePage({ fetch: async () => ({ ok: true, json: async () =>
        ({ ErrorNumber: 1279, ErrorMessage: 'registry locked', Value: null }) }) });
    assert.strictEqual(await page.app.loadDevices(), false);
    assert.strictEqual(page.element('devices-title').innerHTML, 'The device list did not load');
    assert.match(page.app.errorHtml(), /This box answered: registry locked/);
    assert.match(page.app.errorHtml(), /Open logs/);
    assert.doesNotMatch(page.app.errorHtml(), /network/);
});

test('a poll or a load without an answer about failed devices keeps the ones on screen', async () => {
    let failedAnswer = 'ok';
    let poll = null;
    const page = loadDevicePage({
        setTimeout: (fn) => { if (fn.name === 'pollDeviceStatus') poll = fn; return 0; },
        clearTimeout() {},
        setInterval() {},
        fetch: async (url) => {
            if (!url.includes('faileddevices')) return answer([row('Camera', 0)]);
            if (failedAnswer === 'reset') throw new Error('reset');
            if (failedAnswer === '500') return { ...answer([]), ok: false };
            return answer([{ DeviceType: 'focuser', DeviceNumber: 0, DeviceName: 'zwo (failed to load)', Vendor: 'zwo', LoadError: true }]);
        },
    });
    page.app.startDeviceStatusPoll();
    await poll();
    assert.strictEqual(page.app.devices().length, 2);
    for (failedAnswer of ['reset', '500']) {
        await poll();
        assert.strictEqual(page.app.devices().length, 2, 'poll, ' + failedAnswer);
        await page.app.loadDevices();
        assert.strictEqual(page.app.devices().length, 2, 'load, ' + failedAnswer);
    }
});

test('the list drops details that are not drawn any more (their calibration poll ends with them) and leaves the rest in place', () => {
    const { app } = loadDevicePage({});
    const moves = [];
    const list = { childNodes: [], contains: node => list.childNodes.includes(node),
                   insertBefore(node, before) {
                       moves.push(node.name);
                       const at = list.childNodes.indexOf(node);
                       if (at >= 0) list.childNodes.splice(at, 1);
                       list.childNodes.splice(before ? list.childNodes.indexOf(before) : list.childNodes.length, 0, node);
                   } };
    const node = name => ({ name, remove() { list.childNodes.splice(list.childNodes.indexOf(this), 1); } });
    const [mount, details, camera, focuser] = ['mount', 'details', 'camera', 'focuser'].map(node);
    app.placeDeviceNodes(list, [mount, details, camera]);
    moves.length = 0;
    app.placeDeviceNodes(list, [mount, camera, focuser]);
    assert.deepStrictEqual(list.childNodes.map(n => n.name), ['mount', 'camera', 'focuser']);
    assert.deepStrictEqual(moves, ['focuser'], 'a node in its place was moved, which would drop the keyboard focus');
});
