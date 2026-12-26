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

// The Add a device page: the words of its steps, its summary and the list of
// plugged-in devices (format.js), how that list is asked for and what its Add
// button fills in (add_page.js, run in a vm with element stubs), and the markup
// both rely on (index.html). The form's own fill and submit are pinned by the
// catalog_*.test.js files.
//
// Run: node --test AlpacaHTTP/tests/web/add_page.test.js

const test = require('node:test');
const assert = require('node:assert');
const vm = require('node:vm');

const f = require('../../web/format.js');
const schema = require('../../web/catalog_schema.js');
const { readWeb, readCatalogFixture, deviceFormHtml, formFields } = require('./catalog_form_fields.js');

const html = readWeb('index.html');
const page = readWeb('add_page.js');
const app = readWeb('app.js');
const catalog = readCatalogFixture();

const PORT = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0';
const NAMES = {
    brands: { gemini: 'Gemini', onstep: 'OnStep', wandererastro: 'WandererAstro', ioptron: 'iOptron',
        touptek: 'ToupTek', zwo: 'ZWO', synscan: 'Sky-Watcher', skywatcher: 'Sky-Watcher' },
    variants: { synscan: 'Hand controller (SynScan)', skywatcher: 'Direct cable (EQMOD)' },
    offered: (vendor) => vendor !== 'notbuilt',
};
const candidate = (Vendor, DeviceType) => ({ Vendor, DeviceType,
    Config: { vendor: Vendor, deviceType: DeviceType.toLowerCase(), connectionType: 'serial', portPath: PORT } });
const serial = (...Candidates) => ({ Kind: 'serial', Name: 'usb-1a86_USB_Serial-if00-port0', Port: PORT,
    Node: '/dev/ttyUSB1', Configured: false, Candidates });
const camera = (Name, x = {}) => ({ Kind: 'camera', Name, Index: 0, Configured: false,
    Candidates: [{ Vendor: 'touptek', DeviceType: 'Camera', Config: { vendor: 'touptek', deviceType: 'camera', cameraIndex: 0 } }], ...x });
const entries = (...Devices) => f.pluggedInEntries({ Devices }, NAMES);

test('only devices that are not set up and that this build has a driver for are offered', () => {
    const found = entries(camera('A', { Configured: true }), camera('B', { Configured: undefined }), camera('C'),
        serial(candidate('notbuilt', 'Focuser')), camera('D', { Candidates: [] }), null);
    assert.deepStrictEqual(found.map(e => e.name), ['ToupTek C']);
    for (const value of [undefined, null, {}, { Devices: 'x' }]) {
        assert.deepStrictEqual(f.pluggedInEntries(value, NAMES), []);
    }
});

test('a camera goes by its own name, with the brand put before it once', () => {
    const [bare, branded] = entries(camera('ATR585M'), camera('ToupTek ATR585M'));
    assert.strictEqual(bare.name, 'ToupTek ATR585M');
    assert.strictEqual(branded.name, 'ToupTek ATR585M');
    assert.strictEqual(branded.what, 'Camera, on USB');
    assert.strictEqual(branded.icon, 'i-camera');
    assert.deepStrictEqual(branded.choices.map(c => [c.vendor, c.deviceType, c.config.cameraIndex]), [['touptek', 'camera', 0]]);
});

test('a serial port is named after its one match, never after its USB chip', () => {
    const [entry] = entries(serial(candidate('gemini', 'Focuser')));
    assert.strictEqual(entry.name, 'Gemini focuser');
    assert.strictEqual(entry.what, 'Focuser, on USB (/dev/ttyUSB1)');
    assert.strictEqual(entry.raw, 'usb-1a86_USB_Serial-if00-port0, ' + PORT);
});

test('a port that fits several brands says so in words, in the order of its choices', () => {
    const [entry] = entries(serial(candidate('gemini', 'Focuser'), candidate('wandererastro', 'Rotator'), candidate('onstep', 'Telescope')));
    assert.strictEqual(entry.name, 'Unknown USB device');
    assert.strictEqual(entry.what, 'Could be a Gemini focuser, an OnStep mount or a WandererAstro rotator (/dev/ttyUSB1)');
    assert.deepStrictEqual(entry.choices.map(c => c.label), ['Gemini focuser', 'OnStep mount', 'WandererAstro rotator']);
    assert.strictEqual(entry.choices[1].config.portPath, PORT);
});

test('more than four matches are not listed in the sentence', () => {
    assert.strictEqual(f.couldBeText(['a b', 'c d', 'e f', 'g h']), 'Could be an a b, a c d, an e f or a g h');
    assert.strictEqual(f.couldBeText(['a', 'b', 'c', 'd', 'e']), 'Many brands use this USB chip');
});

test('the two Sky-Watcher drivers are told apart by how they are connected', () => {
    const [entry] = entries(serial(candidate('synscan', 'Telescope'), candidate('skywatcher', 'Telescope')));
    assert.deepStrictEqual(entry.choices.map(c => [c.vendor, c.label]), [
        ['skywatcher', 'Sky-Watcher mount, Direct cable (EQMOD)'],
        ['synscan', 'Sky-Watcher mount, Hand controller (SynScan)'],
    ]);
    assert.strictEqual(entry.what, 'Could be a Sky-Watcher mount (/dev/ttyUSB1)');
});

test('the button works only with a type and a brand, and says what is missing', () => {
    const steps = (x) => { const s = f.addFormSteps({ type: '', vendor: '', ...x }); return [s.type, s.brand, s.connection, s.check, s.ready, s.reason]; };
    assert.deepStrictEqual(steps({}), ['now', 'wait', 'wait', 'wait', false, 'Pick a type to start.']);
    assert.deepStrictEqual(steps({ type: 'camera' }), ['done', 'now', 'wait', 'wait', false, 'Pick the brand next.']);
    assert.deepStrictEqual(steps({ type: 'camera', vendor: 'zwo' }), ['done', 'done', 'now', 'now', true, 'Ready to add.']);
    assert.strictEqual(steps({ type: 'camera', vendor: 'zwo', editing: true })[5], 'Ready to save.');
    // The submit itself refuses with the message at the picker, so the button stays live.
    assert.deepStrictEqual(steps({ type: 'camera', vendor: 'zwo', unpicked: true }).slice(4), [true, 'Choose the camera in step 3.']);
    assert.deepStrictEqual(steps({ type: 'switch', vendor: 'jackery', missing: 'serial number' }).slice(4),
        [true, 'Fill in the serial number in step 3.']);
});

test('a form label reads as part of a sentence', () => {
    for (const [label, words] of [['Serial Port:', 'serial port'], ['Site Latitude (deg):', 'site latitude'], ['IP Address:', 'IP address'],
        ['API key:', 'API key'], ['WeeWX JSON URL:', 'WeeWX JSON URL'], ['Image URL:', 'image URL']]) {
        assert.strictEqual(f.fieldWords(label), words);
    }
});

test('the summary title is the brand with the type, or the brand alone where the type adds nothing', () => {
    assert.strictEqual(f.newDeviceTitle('', ''), 'Nothing chosen yet');
    assert.strictEqual(f.newDeviceTitle('telescope', ''), 'Mount');
    assert.strictEqual(f.newDeviceTitle('telescope', 'iOptron'), 'iOptron mount');
    assert.strictEqual(f.newDeviceTitle('observingconditions', 'WeeWX'), 'WeeWX');
});

test('the Connection line says what the shown fields hold', () => {
    const field = (key, value, role = 'Plain') => ({ key, value, role });
    const type = (value) => field('connectionType', value, 'Discriminator');
    const cases = [
        [[type('auto'), field('portPath', PORT, 'PortPath')], 'Auto-detect'],
        [[type('serial'), field('portPath', '/dev/ttyUSB0', 'PortPath')], 'Serial/USB, /dev/ttyUSB0'],
        [[type('serial'), field('portPath', '', 'PortPath')], 'Serial/USB'],
        [[type('network'), field('host', '10.0.0.9', 'Host'), field('tcpPort', '4030')], 'Network/WiFi, 10.0.0.9:4030'],
        [[field('host', '', 'Host'), field('upstreamPort', '32323')], 'Network/WiFi'],
        [[field('cameraIndex', '0', 'EnumerationIndex')], 'USB, index 0'],
        [[field('focuserIndex', '0', 'EnumerationIndex'), field('focuserId', 'A7', 'DeviceId')], 'USB, ID A7'],
        [[field('powerOnState', 'leave')], 'Built into this box'],
        [[field('maxWind', '10')], ''],
    ];
    for (const [fields, text] of cases) assert.strictEqual(f.connectionText(fields, null), text);
    assert.strictEqual(f.connectionText([], ''), 'Not chosen yet');
    assert.strictEqual(f.connectionText([], 'ZWO ASI120MM Mini'), 'USB, ZWO ASI120MM Mini');
});

test('a web address shows its host only: the rest can hold a password', () => {
    const shown = f.connectionText([{ key: 'weewxUrl', role: 'Url', value: 'https://me:secret@weather.local/x.json?key=abc' }], null);
    assert.strictEqual(shown, 'Web address, weather.local');
    assert.strictEqual(f.connectionText([{ key: 'apiKey', role: 'Secret', value: 'abc' }], null), 'Internet');
});

// ---- index.html ----

test('every device type of the form has a tile name and an icon in the page', () => {
    const select = deviceFormHtml(html).match(/<select id="device-type"[\s\S]*?<\/select>/)[0];
    const types = [...select.matchAll(/<option value="([^"]+)"/g)].map(m => m[1]);
    assert.strictEqual(types.length, 10);
    for (const type of types) {
        const info = f.deviceTypeInfo(type);
        assert.notStrictEqual(info.icon, 'i-box', `${type} has no icon of its own`);
        assert.ok(html.includes(`<symbol id="${info.icon}"`), `no symbol ${info.icon}`);
    }
});

test('the tiles stand beside the native selects, which stay in the form under their names', () => {
    const form = deviceFormHtml(html);
    for (const [id, name, box] of [['device-type', 'deviceType', 'type-tiles'], ['vendor', 'vendor', 'brand-chips']]) {
        assert.match(form, new RegExp(`<select id="${id}" name="${name}"`));
        assert.ok(form.includes(`id="${box}"`), `no #${box}`);
    }
    assert.match(page, /select\.tabIndex = -1;/);
});

test('add_page.js loads after format.js, which it reads, and before app.js, which calls it', () => {
    const at = (file) => html.indexOf(`<script src="/web/${file}?v=`);
    assert.ok(at('format.js') >= 0 && at('format.js') < at('add_page.js') && at('add_page.js') < at('app.js'));
});

test('without a device list step 1 says so and offers to try again', () => {
    const form = deviceFormHtml(html);
    assert.match(form, /id="catalog-missing-text"/);
    assert.match(form, /<button type="button" id="catalog-retry"[^>]*>[\s\S]{0,200}?Try again/);
    assert.match(page, /getElementById\('catalog-retry'\)\.addEventListener\('click', async \(\) => \{[\s\S]{0,120}?await ensureCatalog\(\)/);
});

// Looking can open a camera, so it happens only on a load, a change or a tap.
test('add_page.js sets no timer', () => {
    assert.doesNotMatch(page, /setTimeout|setInterval|requestAnimationFrame/);
});

// ---- asking what is plugged in ----

// An element that keeps what add_page.js writes. drawPluggedIn() builds a box
// by innerHTML and then looks inside it, so each selector gets its own child.
function stubElement() {
    const children = new Map();
    const element = {
        dataset: {}, style: {}, hidden: false, textContent: '', innerHTML: '', value: '', options: [], classList: { toggle() {}, add() {} },
        listeners: {}, focused: 0, scrolled: 0,
        addEventListener(type, fn) { this.listeners[type] = fn; },
        dispatchEvent() {}, setAttribute() {}, focus() { this.focused += 1; }, scrollIntoView() { this.scrolled += 1; },
        querySelectorAll: () => [],
        querySelector(selector) {
            if (!children.has(selector)) children.set(selector, stubElement());
            return children.get(selector);
        },
        get firstElementChild() { return this.innerHTML === '' ? null : {}; },
    };
    return element;
}

// Runs add_page.js with its app.js neighbours stubbed. syncAddPage(), which
// only draws, is taken out.
function loadPage({ answers = [], globals = {} } = {}) {
    const elements = {};
    const document = {
        addEventListener() {}, querySelectorAll: () => [],
        getElementById: (id) => (elements[id] ||= stubElement()),
        querySelector: (selector) => (elements[selector] ||= stubElement()),
    };
    document.getElementById('vendor').options = Object.entries(NAMES.brands).map(([value, textContent]) => ({ value, textContent }));
    document.getElementById('sky-watcher-connection').options = [];
    const asked = [];
    const context = vm.createContext({ ...f, ...schema, document, console, API_BASE: '', currentDevices: [], Event: class { constructor(type) { this.type = type; } },
        loadCatalog: async () => catalog, ensureCatalog: async () => catalog,
        fetch: async (url) => { asked.push(url); return answers[Math.min(asked.length, answers.length) - 1](); }, ...globals });
    for (const name of ['escapeHtml', 'setHtml', 'deviceName']) {
        vm.runInContext(app.match(new RegExp(`^function ${name}\\([\\s\\S]*?\\n\\}\\n`, 'm'))[0], context);
    }
    vm.runInContext(page + '\nsyncAddPage = () => {};', context);
    return { context, elements, asked, run: (code) => vm.runInContext(code, context) };
}

const reply = (Value, status = 200) => () => ({ status, json: async () => ({ ErrorNumber: 0, ErrorMessage: '', Value }) });

test('a found device is drawn on both pages, with its name as text and never as markup', async () => {
    const p = loadPage({ answers: [reply({ Devices: [camera('<img src=x>')], Errors: [] })] });
    await p.run('refreshPluggedIn()');
    for (const id of ['plugged-in-devices', 'plugged-in-add']) {
        const list = p.elements[id].querySelector('.plugged-in-list').innerHTML;
        assert.ok(list.includes('ToupTek &lt;img src=x&gt;'), id);
        assert.ok(!list.includes('<img'), id);
        assert.strictEqual(p.elements[id].hidden, false);
    }
    assert.deepStrictEqual(p.asked, ['/management/v1/attacheddevices']);
});

test('nothing found, an older server and a failure hide the list on Devices and leave one line on Add', async () => {
    const cases = [
        [reply({ Devices: [], Errors: [] }), 'Nothing new is plugged in. Pick your device below.', false],
        [reply(null, 404), 'This box cannot tell what is plugged in. Pick your device below.', true],
        [() => { throw new Error('no answer'); }, 'Could not look for plugged-in devices: no answer. Pick your device below.', false],
    ];
    for (const [answer, note, againHidden] of cases) {
        const p = loadPage({ answers: [answer] });
        await p.run('refreshPluggedIn()');
        assert.strictEqual(p.elements['plugged-in-devices'].hidden, true, note);
        assert.strictEqual(p.elements['plugged-in-add'].hidden, false, note);
        assert.strictEqual(p.elements['plugged-in-add'].querySelector('.plugged-in-note').textContent, note);
        assert.strictEqual(p.elements['plugged-in-add'].querySelector('.plugged-in-again').hidden, againHidden, note);
    }
});

test('a place the box could not look at is named, beside what it did find', async () => {
    const p = loadPage({ answers: [reply({ Devices: [camera('C')], Errors: [{ Source: 'zwo camera lister', Message: 'no permission' }] })] });
    await p.run('refreshPluggedIn()');
    assert.strictEqual(p.elements['plugged-in-add'].querySelector('.plugged-in-note').textContent,
        'Could not look everywhere: zwo camera lister: no permission.');
});

test('a rig without devices hears what the look came to, and has one Look again button', async () => {
    const drawn = async (answer) => {
        const p = loadPage({ answers: [answer] });
        await p.run('refreshPluggedIn()');
        const box = p.elements['.empty-state'];
        return [box.querySelector('.empty-state-note').textContent, box.querySelector('.plugged-in-again').hidden,
            box.querySelector('.empty-state-text').textContent];
    };
    assert.deepStrictEqual(await drawn(reply({ Devices: [] })), ['Nothing new is plugged in.', false, '']);
    assert.deepStrictEqual(await drawn(reply({ Devices: [camera('C')] })), ['', true, '']);
    assert.deepStrictEqual(await drawn(reply(null, 404)),
        ['', true, 'This box cannot tell what is plugged in. Pick your first device yourself.']);
});

test('the same answer leaves the list alone, and with it a brand chosen in it', async () => {
    const p = loadPage({ answers: [reply({ Devices: [camera('C')] })] });
    await p.run('refreshPluggedIn()');
    const list = p.elements['plugged-in-add'].querySelector('.plugged-in-list');
    list.innerHTML = 'chosen';
    await p.run('refreshPluggedIn()');
    assert.strictEqual(list.innerHTML, 'chosen');
});

test('coming to a page looks for gear only to set it up: on Add, and on Devices while the rig is empty', () => {
    const asks = ({ open, hidden = false, phase = 'ready', editing = 'false', rig = [] }) => {
        const p = loadPage({ answers: [reply({ Devices: [] })], globals: { devicesPhase: phase, currentDevices: rig } });
        p.context.document.hidden = hidden;
        for (const id of ['devices-tab', 'configure-tab']) {
            p.context.document.getElementById(id).classList.contains = () => id === open;
        }
        p.context.document.getElementById('device-form').dataset.editing = editing;
        p.run('lookForGearHere()');
        return p.asked.length;
    };
    assert.strictEqual(asks({ open: 'devices-tab' }), 1);
    const rig = [{ DeviceType: 'Camera', DeviceNumber: 0 }];
    assert.strictEqual(asks({ open: 'devices-tab', rig }), 0, 'a look opens cameras, so not in a session');
    assert.strictEqual(asks({ open: 'configure-tab', rig }), 1);
    assert.strictEqual(asks({ open: 'server-tab' }), 0);
    assert.strictEqual(asks({ open: 'configure-tab', editing: 'true' }), 0);
    assert.strictEqual(asks({ open: 'devices-tab', hidden: true }), 0);
    assert.strictEqual(asks({ open: 'devices-tab', phase: 'lost' }), 0);
    assert.strictEqual(asks({ open: 'devices-tab', phase: 'loading' }), 0, 'the first load asks by itself');
});

test('a call during a running one asks once more, and only the last answer is drawn', async () => {
    const p = loadPage({ answers: [reply({ Devices: [camera('Old')] }), reply({ Devices: [camera('New')] })] });
    await p.run('Promise.all([refreshPluggedIn(), refreshPluggedIn(), refreshPluggedIn()])');
    assert.strictEqual(p.asked.length, 2);
    const list = p.elements['plugged-in-add'].querySelector('.plugged-in-list').innerHTML;
    assert.ok(list.includes('ToupTek New') && !list.includes('Old'));
});

// ---- Add on a plugged-in device ----

test('Add fills in only what the server named, marks a named index as chosen, and stops at the button', async () => {
    const filled = [];
    const set = {};
    const fields = formFields(html);
    const globals = {
        showTab: (tab) => { set.tab = tab; }, updateVendorOptions() {}, updateFieldApplicability() {}, zwoCameraPicker: { reset() {} },
        setFormValue: (id, value) => { set[id] = value; }, readFormFields: () => fields,
        fillAssignments: (assignments) => { filled.push(...assignments.map(a => [a.key, a.value])); return []; },
        indexFields: schema.deriveIndexFields(catalog, fields),
    };
    const p = loadPage({ globals });
    p.context.serialChoice = { vendor: 'wandererastro', deviceType: 'rotator', config: candidate('wandererastro', 'Rotator').Config };
    await p.run("addPluggedIn(serialChoice, 'WandererAstro rotator')");
    assert.deepStrictEqual([set.tab, set['device-type'], set.vendor], ['configure', 'rotator', 'wandererastro']);
    assert.deepStrictEqual(filled.sort(), [['connectionType', 'serial'], ['portPath', PORT]]);
    assert.strictEqual(p.elements['#device-form button[type="submit"]'].focused, 1);
    assert.strictEqual(p.elements['step-check'].scrolled, 1);

    filled.length = 0;
    p.context.cameraChoice = { vendor: 'touptek', deviceType: 'camera', config: { vendor: 'touptek', deviceType: 'camera', cameraIndex: 0 } };
    await p.run("addPluggedIn(cameraChoice, 'ToupTek ATR585M')");
    assert.deepStrictEqual(filled, [['cameraIndex', 0]]);
    const index = fields.find(field => field.vendor === 'touptek' && field.deviceType === 'camera' && field.configKey === 'cameraIndex');
    assert.strictEqual(p.elements[index.id].dataset.userModified, 'true');
});

// ---- a field the server refuses empty ----

test('the first shown field that the server refuses empty is named, a stored key is not', () => {
    const fields = formFields(html);
    const first = (vendor, type, { hide = [], values = {}, stored = [] } = {}) => {
        const elements = {};
        const document = { addEventListener() {}, querySelector: stubElement, getElementById: (id) => (elements[id] ||= {
            id, value: values[id] || '', parentElement: null, hidden: hide.includes(id), style: {},
            dataset: stored.includes(id) ? { stored: 'true' } : {},
            hasAttribute: (name) => new RegExp(`<input[^>]*\\bid="${id}"[^>]*\\s${name}[\\s>]`).test(html),
            labels: [{ textContent: (html.match(new RegExp(`<label for="${id}">([^<]*)`)) || [])[1] }] }) };
        const p = loadPage({ globals: { document, catalogData: catalog, readFormFields: () => fields, vendorArg: vendor, typeArg: type } });
        const found = p.run('firstEmptyField(vendorArg, typeArg)');
        return found && [found.element.id, found.name];
    };
    assert.deepStrictEqual(first('jackery', 'switch'), ['jackery-switch-serial', 'serial number']);
    assert.strictEqual(first('jackery', 'switch', { values: { 'jackery-switch-serial': 'HR1' } }), null);
    assert.deepStrictEqual(first('openweather', 'observingconditions'), ['openweather-api-key', 'API key']);
    assert.strictEqual(first('openweather', 'observingconditions', { stored: ['openweather-api-key'] }), null);
    assert.strictEqual(first('weewx', 'observingconditions', { hide: ['weewx-url'] }), null, 'a hidden field was asked for');
    // Empty means auto-discovery there.
    assert.strictEqual(first('ioptron', 'telescope', { hide: ['ioptron-port-path'] }), null);
});

test('every control in the port tables and every data-needed field has a name to be heard by', () => {
    const tables = [...html.matchAll(/<tbody>[\s\S]*?<\/tbody>/g)].map(m => m[0]).join('');
    const controls = [...tables.matchAll(/<(?:input|select)\b[^>]*>/g)].map(m => m[0]);
    assert.ok(controls.length >= 22);
    controls.forEach(tag => assert.match(tag, /aria-label="[^"]+"/));
    const needed = [...html.matchAll(/<input\b[^>]*\bdata-needed\b[^>]*>/g)].map(m => m[0].match(/\bid="([^"]+)"/)[1]);
    assert.ok(needed.length >= 40);
    needed.forEach(id => assert.ok(html.includes(`<label for="${id}">`), `${id} has no label`));
});
