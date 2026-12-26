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

// The Add a device page around the form that app.js fills and submits: the type
// tiles and brand buttons, the "Check and add" panel, and the devices the box
// sees on USB but nobody has set up (also listed at the end of the Devices
// page). The form's #device-type and #vendor selects hold the choice; the tiles
// and buttons only set them and show what they hold, so a type or brand picked
// in any other way (an edit, a reset, a catalog that loads late) looks the same.
// Loaded before app.js, whose functions and state are used only once the page
// is up. The parts without a DOM are in format.js.

// ---- steps 1 to 4 ----

// The steps an edit opens folded, by the id of the step: changing the type or
// the brand of a saved device is rare, and on a phone the tiles are two screens.
const foldedSteps = new Set();

// The name of the plugged-in device the form was filled from, kept while the
// form still holds the type and brand it came with.
let pickedDevice = null;

function useIcon(id) {
    return '<svg class="icon" aria-hidden="true"><use href="#' + escapeHtml(id) + '"/></svg>';
}

function selectedLabel(select) {
    const option = select.selectedOptions[0];
    return option && option.value !== '' ? option.textContent.trim() : '';
}

// Whether the form shows this element, by its own and its parents' hidden mark
// or inline display. Not offsetParent: that is null for every field while the
// page itself is not the open one.
function shownInForm(element) {
    for (let node = element; node && node.id !== 'device-form'; node = node.parentElement) {
        if (node.hidden || node.style.display === 'none') {
            return false;
        }
    }
    return true;
}

// A tile or brand button sets the select the way a user's pick does, so the
// form's own change handlers run.
function pickOption(select, value) {
    select.value = value;
    select.dispatchEvent(new Event('change', { bubbles: true }));
}

// The brand picked for the user because its type has no other.
let onlyBrand = '';

function pickType(type) {
    const vendorSelect = document.getElementById('vendor');
    // Such a brand is not kept for the next type: nobody chose it.
    if (onlyBrand !== '' && vendorSelect.value === onlyBrand) {
        vendorSelect.value = '';
    }
    onlyBrand = '';
    pickOption(document.getElementById('device-type'), type);
    const offered = [...vendorSelect.options].filter(option => option.value !== '' && !option.hidden);
    if (vendorSelect.value === '' && offered.length === 1) {
        onlyBrand = offered[0].value;
        pickOption(vendorSelect, onlyBrand);
    }
}

function pickButton(value, html) {
    return `<button type="button" class="pick" data-value="${escapeHtml(value)}" aria-pressed="false">${html}</button>`;
}

function drawTypeTiles() {
    const byName = (a, b) => a.info.tile.localeCompare(b.info.tile, 'en');
    document.getElementById('type-tiles').innerHTML = [...document.getElementById('device-type').options]
        .filter(option => option.value !== '')
        .map(option => ({ type: option.value, info: deviceTypeInfo(option.value) })).sort(byName)
        .map(({ type, info }) => pickButton(type, useIcon(info.icon) + `<span>${escapeHtml(info.tile)}` +
            (info.hint ? `<span class="dim">${escapeHtml(info.hint)}</span>` : '') + '</span>')).join('');
}

// Redrawn only when the offered brands change, so a pressed button keeps the focus.
function drawBrandChips() {
    const box = document.getElementById('brand-chips');
    const brands = [...document.getElementById('vendor').options]
        .filter(option => option.value !== '' && !option.hidden)
        .map(option => ({ vendor: option.value, name: option.textContent.trim() }))
        .sort((a, b) => a.name.localeCompare(b.name, 'en', { sensitivity: 'base' }));
    const drawn = brands.map(brand => brand.vendor).join(' ');
    if (box.dataset.drawn !== drawn) {
        box.dataset.drawn = drawn;
        box.innerHTML = brands.map(brand => pickButton(brand.vendor, escapeHtml(brand.name))).join('');
    }
}

function markPicked(box, value) {
    box.querySelectorAll('.pick').forEach(button => {
        button.setAttribute('aria-pressed', button.dataset.value === value ? 'true' : 'false');
    });
}

// The fields that the block of this brand and type shows now, each with its
// catalog entry and its control. Empty until the catalog is here.
function shownFields(vendor, type) {
    const descriptor = Array.isArray(catalogData)
        ? catalogData.find(entry => entry.vendor === vendor && entry.deviceType === type) : undefined;
    return !descriptor ? [] : readFormFields()
        .filter(field => field.vendor === vendor && field.deviceType === type)
        .map(field => ({ key: field.configKey, element: document.getElementById(field.id),
            entry: descriptor.fields.find(entry => entry.key === field.configKey) || {} }))
        .filter(field => field.element && shownInForm(field.element));
}

// The first field that shows empty and that the server refuses empty: one the
// catalog requires, or one marked data-needed in index.html. The `required`
// attribute is no use there: it would also stop the form for a hidden block.
// A key that the server holds already (showSecretStates()) may stay empty.
function firstEmptyField(vendor, type) {
    const field = shownFields(vendor, type).find(({ element, entry }) => element.value.trim() === '' &&
        (entry.required === true || element.hasAttribute('data-needed')) && element.dataset.stored !== 'true');
    return field ? { element: field.element, name: fieldWords(field.element.labels[0].textContent) } : null;
}

// The connection of the device being set up, in words: the fields its brand's
// block shows now, or the camera picked there.
function currentConnectionText(vendor, type) {
    const picker = [zwoCameraPicker, zwoDewHeaterPicker, touptekThermalPicker, playerOneThermalPicker]
        .map(entry => entry.field)
        .find(field => field && field.closest('[data-vendor]').dataset.vendor === vendor && shownInForm(field));
    if (picker && picker.value !== 'manual') {
        return connectionText([], selectedLabel(picker));
    }
    return connectionText(shownFields(vendor, type)
        .map(({ key, element, entry }) => ({ key, value: element.value, role: entry.role })), null);
}

// Draws the four steps from what the form holds. Runs after every change of the
// form: from #vendor's change handler, which every path that rebuilds the
// options ends in, after an edit is filled in, and on what the user types.
function syncAddPage() {
    const form = document.getElementById('device-form');
    const typeSelect = document.getElementById('device-type');
    const vendorSelect = document.getElementById('vendor');
    const numberInput = document.getElementById('device-number');
    const type = typeSelect.value;
    const vendor = vendorSelect.value;
    const editing = form.dataset.editing === 'true';
    const brand = selectedLabel(vendorSelect);
    const connection = type && vendor ? currentConnectionText(vendor, type) : '';
    const unpicked = connection === connectionText([], '');
    const empty = type && vendor ? firstEmptyField(vendor, type) : null;
    const steps = addFormSteps({ type, vendor, editing, unpicked, missing: empty ? empty.name : '' });

    // Step 1: nothing to pick from until the catalog is here.
    const typeTiles = document.getElementById('type-tiles');
    const offeredTypes = [...typeSelect.options].filter(option => option.value !== '' && !option.hidden);
    typeTiles.querySelectorAll('.pick').forEach(tile => {
        tile.hidden = !offeredTypes.some(option => option.value === tile.dataset.value);
    });
    markPicked(typeTiles, type);
    const failed = document.getElementById('form-message').dataset.catalogError === 'true';
    document.getElementById('catalog-missing').hidden = offeredTypes.length > 0;
    document.getElementById('catalog-retry').hidden = !failed;
    document.getElementById('catalog-missing-text').textContent = failed
        ? 'This box did not send its list of devices, so there is nothing to pick from. ' +
          document.getElementById('form-message').textContent
        : Array.isArray(catalogData) ? 'This box has no device drivers installed.' : 'Loading the list of devices.';

    drawBrandChips();
    const brandChips = document.getElementById('brand-chips');
    markPicked(brandChips, vendor);

    const drawStep = (id, state, note, body) => {
        const step = document.getElementById(id);
        const folded = foldedSteps.has(id) && state === 'done';
        step.dataset.state = state;
        step.querySelector('.step-note').textContent = state === 'wait' ? steps.why : folded ? note : '';
        body.hidden = state === 'wait' || folded;
        const change = step.querySelector('.step-change');
        if (change) {
            change.hidden = !folded;
        }
    };
    const info = deviceTypeInfo(type);
    drawStep('step-type', steps.type, info.tile, typeTiles);
    drawStep('step-brand', steps.brand, brand, brandChips);
    drawStep('step-connection', steps.connection, '', document.querySelector('#step-connection .step-body'));

    // Step 4: the summary and the button.
    const fromPlug = pickedDevice && pickedDevice.vendor === vendor && pickedDevice.deviceType === type
        ? pickedDevice.name : '';
    const number = numberInput.value.trim();
    document.getElementById('step-check').dataset.state = steps.check;
    document.getElementById('step-check-title').textContent = editing ? 'Check and save' : 'Check and add';
    document.getElementById('check-icon').setAttribute('href', '#' + (type ? info.icon : 'i-plus'));
    document.getElementById('check-name').textContent = editing && form.dataset.originalName
        || fromPlug || newDeviceTitle(type, brand);
    document.getElementById('check-slot').textContent = !type ? 'It fills in here as you pick.'
        : info.name + ' ' + number + (!editing && numberInput.dataset.userModified !== 'true' ? ', the next free number' : '');
    const row = (id, text, none) => {
        const cell = document.getElementById(id);
        cell.textContent = text || none;
        cell.classList.toggle('dim', !text);
    };
    row('check-type', type && info.tile, 'Not chosen yet');
    row('check-brand', brand, 'Not chosen yet');
    row('check-connection', connection, 'Not chosen yet');
    document.getElementById('check-connection').parentElement.hidden = Boolean(vendor) && connection === '';
    row('check-number', type && number, type ? 'Not filled in yet' : 'Fills itself');
    document.getElementById('device-number-now').textContent = number;
    document.getElementById('check-reason').textContent = steps.reason;
    form.querySelector('button[type="submit"]').disabled = !steps.ready;
    document.getElementById('form-quiet').hidden = !type && !editing;
    const pluggedInBox = document.getElementById('plugged-in-add');
    pluggedInBox.hidden = editing || !pluggedInBox.firstElementChild;
}

// The short fields sit two to a row on a wide screen; one with a long help text
// or a long choice, a table, a picker or a tick box keeps the whole row. Every
// box that holds fields becomes such a grid (style.css).
const SHORT_FIELD_HELP = 130;
const SHORT_FIELD_CHOICE = 34;

function layOutFields() {
    document.querySelectorAll('#step-connection .form-group').forEach(group => {
        const control = group.querySelector(':scope > input:not([type="checkbox"]), :scope > select');
        const help = [...group.querySelectorAll(':scope > small')].map(node => node.textContent.trim()).join(' ');
        const choices = control && control.options ? [...control.options].map(option => option.textContent.trim().length) : [];
        group.classList.toggle('field-short', Boolean(control) && help.length <= SHORT_FIELD_HELP &&
            Math.max(0, ...choices) <= SHORT_FIELD_CHOICE);
        for (let box = group.parentElement; box && box.closest('.vendor-config'); box = box.parentElement) {
            if (box.tagName === 'DIV') {
                box.classList.add('fields');
            }
        }
    });
}

function initAddPage() {
    const form = document.getElementById('device-form');
    const picks = [['device-type', 'type-tiles', pickType],
        ['vendor', 'brand-chips', vendor => pickOption(document.getElementById('vendor'), vendor)]];
    picks.forEach(([selectId, boxId, pick]) => {
        const select = document.getElementById(selectId);
        const box = document.getElementById(boxId);
        [select, form.querySelector(`label[for="${selectId}"]`)].forEach(node => {
            node.classList.add('visually-hidden');
            node.setAttribute('aria-hidden', 'true');
        });
        select.tabIndex = -1;
        // A message about the type or the brand focuses the select; show the user its buttons.
        select.addEventListener('focus', () => {
            const button = box.querySelector('.pick[aria-pressed="true"]') || box.querySelector('.pick:not([hidden])');
            if (button) {
                button.focus();
            }
        });
        box.addEventListener('click', event => {
            const button = event.target.closest('.pick');
            // A second tap on the picked one must not empty the fields below it.
            if (button && button.dataset.value !== select.value) {
                pick(button.dataset.value);
            }
        });
    });
    drawTypeTiles();
    layOutFields();

    // What came of the last try no longer describes a form the user changes.
    const message = document.getElementById('form-message');
    ['input', 'change'].forEach(type => form.addEventListener(type, () => {
        if (message.dataset.catalogError !== 'true') {
            message.style.display = 'none';
        }
        syncAddPage();
    }));
    document.addEventListener('visibilitychange', lookForGearHere);
    // The camera pickers fill in when the box answers, with no event of their own.
    const pickers = new MutationObserver(syncAddPage);
    form.querySelectorAll('select[id$="-camera"], select[id$="-camera-picker"]')
        .forEach(select => pickers.observe(select, { childList: true }));
    // The browser cannot show its message on a field inside a closed "Device number".
    form.addEventListener('invalid', event => {
        const fold = event.target.closest('details');
        if (fold) {
            fold.open = true;
        }
    }, true);

    form.querySelectorAll('.step-change').forEach(button => button.addEventListener('click', () => {
        const step = button.closest('.step');
        foldedSteps.delete(step.id);
        syncAddPage();
        step.querySelector('.pick[aria-pressed="true"]').focus();
    }));
    document.getElementById('catalog-retry').addEventListener('click', async () => {
        // The plugged-in list needs the catalog too.
        if (await ensureCatalog()) {
            refreshPluggedIn();
        }
    });
    document.getElementById('form-quiet').addEventListener('click', () => {
        if (form.dataset.editing === 'true') {
            openView('devices');
            return;
        }
        resetDeviceForm();
        window.scrollTo(0, 0);
        document.getElementById('configure-title').focus({ preventScroll: true });
    });
    syncAddPage();
}

// ---- already on this rig ----

function drawOnRig() {
    document.getElementById('on-rig-list').innerHTML = currentDevices.map(device => {
        const info = deviceTypeInfo(device.DeviceType);
        return `<li>${useIcon(info.icon)}<strong>${escapeHtml(deviceName(device))}</strong>` +
            `<span class="dim">${escapeHtml(info.name + ' ' + device.DeviceNumber)}</span></li>`;
    }).join('');
    document.querySelector('.on-rig').hidden = currentDevices.length === 0;
    syncAddPage();
}

// Called by the device list after each load and each change of the set of
// devices. A device that only got another name redraws the list above.
function onDevicesChanged() {
    drawOnRig();
    refreshPluggedIn();
}

// ---- plugged in, not set up yet ----

let pluggedInEntriesShown = [];
let pluggedInRun = null;
let pluggedInStale = false;

// Asks the box what is plugged in and draws it on both pages. Only when the page
// loads, the user sets gear up (lookForGearHere) or asks for it, and when the set
// of devices changed: never on a timer, because the box may open a camera to read
// its serial number.
// A call during a running one (a device was just added) asks once more before
// anything is drawn.
function refreshPluggedIn() {
    if (pluggedInRun) {
        pluggedInStale = true;
        return pluggedInRun;
    }
    const run = async () => {
        const again = [...document.querySelectorAll('.plugged-in-again span')];
        again.forEach(label => { label.textContent = 'Looking'; });
        let found;
        do {
            pluggedInStale = false;
            found = await findPluggedIn();
        } while (pluggedInStale);
        again.forEach(label => { label.textContent = 'Look again'; });
        drawPluggedIn('plugged-in-devices', found);
        drawPluggedIn('plugged-in-add', found);
        drawEmptyRig(found);
        pluggedInEntriesShown = found.entries;
        syncAddPage();
    };
    pluggedInRun = run().finally(() => { pluggedInRun = null; });
    return pluggedInRun;
}

function lookAgain() {
    // Not while it is looking: that would only ask twice.
    if (!pluggedInRun) {
        refreshPluggedIn();
    }
}

// The user came to a page, from the menu, with Back or from another browser tab:
// what was plugged in since the last look shows up on Add a device, and on
// Devices while the rig is empty. A rig in use is left alone, because the look
// opens cameras: a glance at Devices during a session must not. Not for an edit,
// which has no such list, nor for a box that does not answer.
function lookForGearHere() {
    const isOpen = id => document.getElementById(id).classList.contains('active');
    const settingUp = (isOpen('devices-tab') && currentDevices.length === 0) ||
        (isOpen('configure-tab') && document.getElementById('device-form').dataset.editing !== 'true');
    if (settingUp && !document.hidden && devicesPhase !== 'loading' && devicesPhase !== 'lost') {
        refreshPluggedIn();
    }
}

const asSentence = text => text.replace(/\.?$/, '.');

// { entries, note, known }: the note is one quiet line, and known is false for
// an older server that has no such list.
async function findPluggedIn() {
    try {
        const response = await fetch(API_BASE + '/management/v1/attacheddevices', { cache: 'no-store' });
        if (response.status === 404) {
            return { entries: [], note: 'This box cannot tell what is plugged in.', known: false };
        }
        const data = await response.json();
        if (data.ErrorNumber !== 0) {
            throw new Error(data.ErrorMessage || 'error ' + data.ErrorNumber);
        }
        const catalog = await loadCatalog();
        const labels = id => Object.fromEntries([...document.getElementById(id).options]
            .map(option => [option.value, option.textContent.trim()]));
        const brands = labels('vendor');
        const entries = pluggedInEntries(data.Value, {
            brands,
            variants: labels('sky-watcher-connection'),
            offered: (vendor, type) => Object.hasOwn(brands, vendor) && offeredVendors(catalog, type).includes(vendor),
        });
        const errors = (data.Value && data.Value.Errors) || [];
        const note = errors.length > 0
            ? asSentence('Could not look everywhere: ' + errors.map(error => error.Source + ': ' + error.Message).join('; '))
            : entries.length === 0 ? 'Nothing new is plugged in.' : '';
        return { entries, note, known: true };
    } catch (error) {
        return { entries: [], note: asSentence('Could not look for plugged-in devices: ' + error.message), known: true };
    }
}

function pluggedInRow(entry, index) {
    const choice = entry.choices.length < 2 ? ''
        : `<select class="plugged-in-choice" aria-label="What is it?"><option value="">Choose what it is</option>` +
          entry.choices.map((option, i) => `<option value="${i}">${escapeHtml(option.label)}</option>`).join('') + '</select>';
    return `<li class="plugged-in-row" data-index="${index}">` +
        `<span class="icon-tile">${useIcon(entry.icon)}</span>` +
        `<div class="plugged-in-text" title="${escapeHtml(entry.raw)}"><strong>${escapeHtml(entry.name)}</strong>` +
        `<span class="dim">${escapeHtml(entry.what)}</span></div>${choice}` +
        `<button type="button" class="btn plugged-in-add" aria-label="Add ${escapeHtml(entry.name)}"${choice ? ' disabled' : ''}>Add</button></li>`;
}

// The Devices page shows the list only when there is something on it; the Add
// page says in one line that there is nothing, beside the button to look again.
// setHtml() leaves the same list alone, and with it a choice made in it.
function drawPluggedIn(id, { entries, note, known }) {
    const box = document.getElementById(id);
    if (!box) {
        return;
    }
    if (!box.firstElementChild) {
        box.innerHTML = '<div class="plugged-in-head"><h2>Plugged in, not set up yet</h2><p class="plugged-in-note dim" role="status"></p>' +
            '<button type="button" class="btn btn-small plugged-in-again"><svg class="icon icon-small" aria-hidden="true"><use href="#i-again"/></svg>' +
            '<span>Look again</span></button></div><ul class="plugged-in-list"></ul>';
        box.addEventListener('click', handlePluggedInClick);
        box.addEventListener('change', event => {
            event.target.closest('.plugged-in-row').querySelector('.plugged-in-add').disabled = event.target.value === '';
        });
    }
    box.querySelector('h2').hidden = entries.length === 0;
    box.querySelector('.plugged-in-note').textContent = entries.length > 0 ? note : note + ' Pick your device below.';
    box.querySelector('.plugged-in-again').hidden = !known;
    setHtml(box.querySelector('.plugged-in-list'), entries.map(pluggedInRow).join(''));
    box.dataset.found = entries.length;
    box.hidden = id === 'plugged-in-devices' && entries.length === 0;
}

// The Devices page of a rig without devices (DEVICES_EMPTY_HTML in app.js): what
// the look came to. A list under it has a Look again button of its own.
function drawEmptyRig({ entries, note, known }) {
    const box = document.querySelector('.empty-state');
    if (!box) {
        return;
    }
    if (!known) {
        box.querySelector('.empty-state-text').textContent = note + ' Pick your first device yourself.';
    }
    box.querySelector('.empty-state-note').textContent = known && entries.length === 0 ? note : '';
    const again = box.querySelector('.plugged-in-again');
    const hadFocus = document.activeElement === again;
    again.hidden = !known || entries.length > 0;
    if (hadFocus && again.hidden) {
        document.querySelector('#plugged-in-devices .plugged-in-again').focus();
    }
}

function handlePluggedInClick(event) {
    if (event.target.closest('.plugged-in-again')) {
        lookAgain();
        return;
    }
    const button = event.target.closest('.plugged-in-add');
    if (!button) {
        return;
    }
    const row = button.closest('.plugged-in-row');
    const entry = pluggedInEntriesShown[Number(row.dataset.index)];
    const select = row.querySelector('.plugged-in-choice');
    const choice = entry && entry.choices[select ? Number(select.value) : 0];
    if (choice) {
        addPluggedIn(choice, select ? choice.label : entry.name);
    }
}

// Opens a clean Add form filled in from what the server says this device needs,
// at "Check and add", so one more tap adds it. Everything can still be changed.
async function addPluggedIn(choice, name) {
    showTab('configure');
    const catalog = await ensureCatalog();
    const descriptor = catalog && catalog.find(entry => entry.vendor === choice.vendor && entry.deviceType === choice.deviceType);
    if (!descriptor) {
        return;
    }
    setFormValue('device-type', choice.deviceType);
    updateVendorOptions();
    setFormValue('vendor', choice.vendor);
    updateVendorOptions();

    const config = choice.config;
    const formFields = readFormFields();
    // Only what the config names: the rest keeps the clean form's values and
    // the index app.js numbered for it.
    const named = editAssignments(descriptor, config, formFields).filter(field => Object.hasOwn(config, field.key));
    const discriminators = fillAssignments(named);
    named.filter(field => indexFields.some(index => index.fieldId === field.id)).forEach(field => {
        document.getElementById(field.id).dataset.userModified = 'true';
    });
    // The Celestron mount's connection type is the one choice an edit fills by hand.
    formFields.filter(field => field.manual && field.control === 'select' && field.vendor === choice.vendor &&
        field.deviceType === choice.deviceType && Object.hasOwn(config, field.configKey)).forEach(field => {
        setFormValue(field.id, config[field.configKey]);
        discriminators.push(document.getElementById(field.id));
    });
    if (choice.vendor === 'zwo' && choice.deviceType === 'camera') {
        zwoCameraPicker.reset(config);
    }
    discriminators.forEach(element => element.dispatchEvent(new Event('change')));
    updateFieldApplicability();

    pickedDevice = { name, vendor: choice.vendor, deviceType: choice.deviceType };
    syncAddPage();
    document.getElementById('step-check').scrollIntoView({ block: 'nearest' });
    document.querySelector('#device-form button[type="submit"]').focus({ preventScroll: true });
}

document.addEventListener('DOMContentLoaded', initAddPage);
