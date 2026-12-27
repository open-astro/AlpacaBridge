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

// Issue #1764: web UI field-use fixes. The pure helpers (deviceStatus,
// menuView, the header and note constants) are tested
// from format.js; the markup and wiring that need a DOM are pinned by reading
// index.html, app.js, style.css and router.cpp, as hostcheck.test.js does.
//
// Run: node --test AlpacaHTTP/tests/web/field_use.test.js

const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const WEB = path.join(__dirname, '..', '..', 'web');
const read = (name) => fs.readFileSync(path.join(WEB, name), 'utf8');
const format = require(path.join(WEB, 'format.js'));

test('deviceStatus is green only with a client request in the last 60 s (#1764)', () => {
    const { deviceStatus, CLIENT_REQUEST_FRESH_MS } = format;
    assert.strictEqual(CLIENT_REQUEST_FRESH_MS, 60000);
    const row = (age) => ({ Connected: true, ActiveClients: 1, LastClientRequestAgeMs: age });
    assert.deepStrictEqual(deviceStatus(row(0)), { state: 'connected', text: 'Client connected' });
    assert.strictEqual(deviceStatus(row(60000)).state, 'connected');
    assert.deepStrictEqual(deviceStatus(row(60001)),
                           { state: 'quiet', text: 'Connected, no client request for 60 s' });
    assert.strictEqual(deviceStatus(row(125400)).text, 'Connected, no client request for 125 s');
    // Red is unchanged: a link fault outranks any activity.
    assert.strictEqual(deviceStatus({ ...row(0), LinkFault: 'no reply' }).state, 'error');
});

test('deviceStatus is quiet with no client request in the window, and an older server keeps the plain reading (#1764)', () => {
    const { deviceStatus } = format;
    assert.deepStrictEqual(deviceStatus({ Connected: true, ActiveClients: 0 }),
                           { state: 'quiet', text: 'Connected, no client request in the last 10 min' });
    // A row without ActiveClients comes from a server that does not report activity.
    assert.strictEqual(deviceStatus({ Connected: true }).state, 'connected');
    assert.strictEqual(deviceStatus({ Connected: false, ActiveClients: 0 }).state, 'idle');
    assert.strictEqual(deviceStatus({ Connected: true, ActiveClients: 1, LastClientRequestAgeMs: 'x' }).state,
                       'quiet');
});

test('the web UI marks its device requests with the header the router skips (#1764)', () => {
    const { WEB_UI_CLIENT_HEADER } = format;
    const router = fs.readFileSync(path.join(__dirname, '..', '..', 'src', 'http', 'router.cpp'), 'utf8');
    assert.ok(router.includes(`kWebUiClientHeader = "${WEB_UI_CLIENT_HEADER.name}"`),
              'router.cpp skips a different header name');
    assert.ok(router.includes(`kWebUiClientValue = "${WEB_UI_CLIENT_HEADER.value}"`),
              'router.cpp skips a different header value');
    const app = read('app.js');
    const action = app.slice(app.indexOf('async function calibrationAction('),
                             app.indexOf('function initCalibrationControls('));
    assert.ok(action.includes('[WEB_UI_CLIENT_HEADER.name]: WEB_UI_CLIENT_HEADER.value'),
              'the calibration action is sent without the web UI header');
});

test('no native alert, confirm or prompt is left in the web UI (#1764)', () => {
    const native = /(^|[^\w.$])(window\.)?(alert|confirm|prompt)\s*\(/m;
    for (const name of ['app.js', 'format.js', 'catalog_schema.js', 'index.html']) {
        const match = read(name).match(native);
        assert.strictEqual(match, null, `${name} still calls a native dialog: ${match && match[0]}`);
    }
});

test('the in-page dialog: Enter confirms, Cancel is not a submit button (#1764)', () => {
    const html = read('index.html');
    const dialog = html.slice(html.indexOf('<dialog id="ui-dialog"'), html.indexOf('</dialog>'));
    assert.ok(dialog.length > 0, 'index.html has no #ui-dialog');
    assert.match(dialog, /<form method="dialog"/);
    assert.match(dialog, /<button id="ui-dialog-cancel"[^>]*type="button"/);
    assert.match(dialog, /<button id="ui-dialog-confirm"[^>]*type="submit" value="confirm"/);
    assert.match(html, /<div id="toast-region"/);
});

// Runs the real openView, showTab and initTabs from app.js (the "Tab
// management" block) against stub links and panels.
const menuPage = (address) => {
    const src = read('app.js');
    const block = src.slice(src.indexOf('// Tab management'), src.indexOf('// Restore the configure form to a clean'));
    assert.ok(block.includes('function initTabs()') && block.includes('function showTab('));
    const classSet = () => {
        const set = new Set();
        return { add: (c) => set.add(c), remove: (c) => set.delete(c), contains: (c) => set.has(c),
                 toggle: (c, on) => (on ? set.add(c) : set.delete(c)) };
    };
    const page = { resets: 0, looks: 0, pushed: [], scrolled: [], focused: [], listeners: {}, form: { id: 'device-form', dataset: {} } };
    const heading = (id) => ({ focus: () => page.focused.push(id) });
    const panels = ['devices', 'configure', 'server'].map((name) => ({
        id: name + '-tab', classList: classSet(), querySelector: (sel) => (sel === 'h1' ? heading(name) : null) }));
    const sections = ['wifi-section', 'update-section', 'logging-section'].map((id) => ({
        id, scrollIntoView: () => page.scrolled.push(id), querySelector: (sel) => (sel === 'h2' ? heading(id) : null) }));
    const links = Object.keys(format.MENU_VIEWS).map((view) => {
        const attrs = {};
        return { dataset: { view }, classList: classSet(), attrs,
                 setAttribute: (k, v) => { attrs[k] = v; }, removeAttribute: (k) => { delete attrs[k]; } };
    });
    const location = { hash: address };
    const doc = {
        addEventListener: (type, fn) => { page.listeners[type] = fn; },
        querySelectorAll: (sel) => ({ '.tab': links, '.tab-content': panels }[sel]),
        getElementById: (id) => [...panels, ...sections, page.form].find((e) => e.id === id) || null,
    };
    const win = {
        location, scrollTo: () => page.scrolled.push('top'),
        history: { pushState: (state, title, url) => { page.pushed.push(url); location.hash = url; } },
        addEventListener: (type, fn) => { page.listeners[type] = fn; },
    };
    const ctx = { document: doc, window: win, menuView: format.menuView, menuViewName: format.menuViewName,
                  resetDeviceForm: () => { page.resets += 1; }, lookForGearHere: () => { page.looks += 1; } };
    vm.createContext(ctx);
    vm.runInContext(block + '\n;initTabs();', ctx);
    page.open = () => panels.filter((p) => p.classList.contains('active')).map((p) => p.id);
    page.current = () => links.filter((l) => l.attrs['aria-current'] === 'page').map((l) => l.dataset.view);
    page.click = (view, more) => {
        let prevented = false;
        page.listeners.click({ button: 0, ...more, preventDefault: () => { prevented = true; },
                               target: { closest: (sel) => (sel === 'a[data-view]' ? { dataset: { view } } : null) } });
        return prevented;
    };
    page.goBackTo = (hash) => { location.hash = hash; page.listeners.hashchange(); };
    page.show = (...args) => { ctx.args = args; vm.runInContext('showTab(...args)', ctx); };
    return page;
};

test('a menu link opens its page, marks itself current, gets an address and moves the focus (#1764)', () => {
    const page = menuPage('');
    assert.strictEqual(page.click('add'), true);
    assert.deepStrictEqual(page.open(), ['configure-tab']);
    assert.deepStrictEqual(page.current(), ['add']);
    assert.strictEqual(page.resets, 1, 'opening Add did not reset the form');
    assert.deepStrictEqual(page.pushed, ['#add']);
    assert.deepStrictEqual(page.focused, ['configure']);
    page.click('logs');
    assert.deepStrictEqual(page.open(), ['server-tab']);
    assert.deepStrictEqual(page.current(), ['logs']);
    assert.deepStrictEqual(page.scrolled.slice(-1), ['logging-section']);
    assert.deepStrictEqual(page.focused.slice(-1), ['logging-section']);
    // The same link again scrolls back to the place without a second history entry.
    page.click('logs');
    assert.deepStrictEqual(page.pushed, ['#add', '#logs']);
    // A click that means "open in a new tab" is left to the browser.
    assert.strictEqual(page.click('devices', { ctrlKey: true }), false);
    assert.deepStrictEqual(page.open(), ['server-tab']);
});

test('Back, Forward and a typed address open the right page, an unknown one opens Devices (#1764)', () => {
    const page = menuPage('#wifi');
    assert.deepStrictEqual(page.open(), ['server-tab'], 'an address in the first load was ignored');
    assert.deepStrictEqual(page.current(), ['wifi']);
    assert.deepStrictEqual(page.focused, [], 'the first load took the focus');
    page.goBackTo('#add');
    assert.deepStrictEqual(page.open(), ['configure-tab']);
    page.goBackTo('');
    assert.deepStrictEqual(page.open(), ['devices-tab']);
    page.goBackTo('#no-such-page');
    assert.deepStrictEqual(page.open(), ['devices-tab']);
    assert.deepStrictEqual(page.pushed, [], 'following the address wrote a new history entry');
});

test('Back to a half-filled Add form keeps it; the Add link and Back to an edit start a clean one', () => {
    const page = menuPage('');
    page.click('add');
    page.click('logs');
    assert.strictEqual(page.resets, 1);
    page.goBackTo('#add');
    assert.strictEqual(page.resets, 1, 'Back emptied a half-filled form');
    page.click('logs');
    page.click('add');
    assert.strictEqual(page.resets, 2, 'the Add link no longer starts a clean form');
    page.form.dataset.editing = 'true';
    page.click('logs');
    page.goBackTo('#add');
    assert.strictEqual(page.resets, 3, 'Back showed the settings of an edit that was left');
});

test('an edit opens the form without clearing it (#1764)', () => {
    const page = menuPage('');
    page.show('configure', { preserveForm: true });
    assert.deepStrictEqual(page.open(), ['configure-tab']);
    assert.strictEqual(page.resets, 0);
});

test('coming to a page asks whether to look for plugged-in gear; the first load and an edit do not', () => {
    const page = menuPage('#add');
    assert.strictEqual(page.looks, 0, 'the first load asks twice');
    page.click('devices');
    page.goBackTo('#add');
    assert.strictEqual(page.looks, 2);
    page.show('configure', { preserveForm: true });
    assert.strictEqual(page.looks, 2);
});

test('menuView reads names and addresses, and menuViewName is its inverse (#1764)', () => {
    const { MENU_VIEWS, menuView, menuViewName } = format;
    for (const [name, view] of Object.entries(MENU_VIEWS)) {
        assert.strictEqual(menuView('#' + name), view);
        assert.strictEqual(menuView(name), view);
        assert.strictEqual(menuViewName(view.tab, view.section), name);
    }
    for (const none of ['', '#', null, undefined, '#constructor', '#toString']) assert.strictEqual(menuView(none), null);
    assert.strictEqual(menuViewName('server', 'no-such-section'), 'devices');
});

test('deviceTypeInfo has a plain name for all ten device types and falls back to the type itself (#1764)', () => {
    const { DEVICE_TYPE_INFO, deviceTypeInfo } = format;
    const html = read('index.html');
    const catalog = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'fixtures', 'devicecatalog.json'), 'utf8'));
    for (const type of new Set(catalog.map((d) => d.deviceType))) assert.ok(DEVICE_TYPE_INFO[type], 'no name for ' + type);
    assert.strictEqual(Object.keys(DEVICE_TYPE_INFO).length, 10);
    for (const type of Object.keys(DEVICE_TYPE_INFO)) {
        assert.ok(html.includes(`<symbol id="${deviceTypeInfo(type).icon}"`), 'no icon for ' + type);
    }
    assert.strictEqual(deviceTypeInfo('Telescope').name, 'Mount');
    assert.strictEqual(deviceTypeInfo('FilterWheel').name, 'Filter wheel');
    assert.deepStrictEqual(deviceTypeInfo('Toaster'), { icon: 'i-box', name: 'Toaster', tile: 'Toaster', hint: '' });
    assert.strictEqual(deviceTypeInfo(undefined).name, 'Device');
});

test('the ASIAIR duplicate GPIO error goes under the port that repeats a line (#1764)', () => {
    const { asiairRepeatedGpioPort, asiairDuplicateGpioError } = format;
    assert.strictEqual(asiairRepeatedGpioPort([12, 13, 26, 18]), -1);
    assert.strictEqual(asiairRepeatedGpioPort([12, 13, 12, 18]), 2);
    assert.strictEqual(asiairRepeatedGpioPort([12, 13, 13, 12]), 2, 'the first repeat wins');
    assert.strictEqual(asiairRepeatedGpioPort([NaN, NaN, 26, 18]), -1, 'blank ports never repeat');
    assert.strictEqual(asiairRepeatedGpioPort([NaN, 18, NaN, 18]), 3);
    // The port it picks is the second one the error message names.
    for (const gpios of [[12, 13, 12, 18], [12, 13, 13, 12], [NaN, 18, NaN, 18]]) {
        const port = asiairRepeatedGpioPort(gpios);
        assert.match(asiairDuplicateGpioError(gpios), new RegExp(`for ports \\d and ${port + 1}\\.`));
    }
    assert.ok(read('app.js').includes(
        "showFieldError('asiairPortGpio' + Math.max(asiairRepeatedGpioPort(asiairGpios), 0), duplicateGpio);"));
});

test('the menu is a list of links, each with an address, a view that exists and one marked current (#1764)', () => {
    const html = read('index.html');
    const nav = html.slice(html.indexOf('<nav class="menu" aria-label="Main">'), html.indexOf('</nav>'));
    const links = [...nav.matchAll(/<a class="tab[^"]*" href="#([a-z]+)" data-view="([a-z]+)"[^>]*>/g)];
    assert.deepStrictEqual(links.map((m) => m[1]), Object.keys(format.MENU_VIEWS));
    for (const [, href, view] of links) assert.strictEqual(href, view);
    assert.strictEqual((nav.match(/aria-current="page"/g) || []).length, 1);
    for (const { tab, section } of Object.values(format.MENU_VIEWS)) {
        assert.match(html, new RegExp(`<section id="${tab}-tab" class="tab-content[^"]*" aria-labelledby="[a-z-]+"`));
        if (section) assert.ok(html.includes(`id="${section}"`), 'no ' + section);
    }
    // Every other in-page link names a view that exists too.
    for (const m of html.matchAll(/data-view="([^"]*)"/g)) assert.ok(format.menuView(m[1]), 'unknown view ' + m[1]);
});

test('one focus-visible ring and a reduced-motion block for every transition (#1764)', () => {
    const css = read('style.css');
    assert.match(css, /^:focus-visible \{\n {4}outline: 2px solid/m, 'no global :focus-visible rule');
    assert.match(css, /\.oa-switch input:focus-visible \+ \.oa-slider/);
    assert.match(css, /@media \(prefers-reduced-motion: reduce\) \{\n {4}\*,\n {4}\*::before,\n {4}\*::after \{\n {8}transition: none !important;/,
                 'no reduced-motion block for the transitions');
});

test('on a phone a focused control stops clear of the bars at the top and the bottom', () => {
    const phone = read('style.css').match(/@media \(max-width: 900px\) \{([\s\S]*?)\n\}/)[1];
    const [, top, bottom] = phone.match(/\n {4}html \{\n {8}scroll-padding: (\d+)px 0 calc\((\d+)px \+ env\(safe-area-inset-bottom\)\);/);
    assert.ok(Number(top) > 64, 'less than the height of the logo bar');
    assert.ok(Number(bottom) > 72, 'less than the height of the menu');
});

test('the empty Devices state is an Add device button that opens Configure (#1764)', () => {
    const app = read('app.js');
    const empty = app.slice(app.indexOf('<div class="empty-state">'), app.indexOf('updateAutoNumbering();'));
    assert.match(empty, /<button type="button" class="btn btn-primary empty-state-add" onclick="openView\('add'\)">Add device<\/button>/);
});

test('the Host check toggle warns that other clients using an unlisted name are refused (#1764)', () => {
    const { HOST_CHECK_LOCKOUT_NOTE } = format;
    assert.match(HOST_CHECK_LOCKOUT_NOTE, /NINA/);
    assert.match(HOST_CHECK_LOCKOUT_NOTE, /will be refused/);
    assert.match(HOST_CHECK_LOCKOUT_NOTE, /add every name they use first/);
    assert.ok(!/—/.test(HOST_CHECK_LOCKOUT_NOTE), 'portal copy uses no em dash');
    const app = read('app.js');
    const row = app.slice(app.indexOf('id="server-host-check-toggle"'), app.indexOf('id="server-allowed-hosts-input"'));
    assert.ok(row.includes('aria-describedby="server-host-check-note"'));
    assert.ok(row.includes('<span id="server-host-check-note" class="info-note">${escapeHtml(HOST_CHECK_LOCKOUT_NOTE)}</span>'),
              'the toggle row does not render the lockout warning');
});
