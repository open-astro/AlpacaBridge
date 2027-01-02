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

// AlpacaHTTP Web UI
const API_BASE = '';
const LOGGING_ENDPOINT = '/management/v1/loglevel';
const LOG_FILES_ENDPOINT = '/management/v1/logfiles';

const FILTERWHEEL_CUSTOM_VALUE = '__custom__';
const FILTERWHEEL_PRESET_OPTIONS = [
    { value: 'Luminance', label: 'Luminance (L)', aliases: ['L', 'lum', 'luminance'] },
    { value: 'Red', label: 'Red (R)', aliases: ['R', 'red'] },
    { value: 'Green', label: 'Green (G)', aliases: ['G', 'green'] },
    { value: 'Blue', label: 'Blue (B)', aliases: ['B', 'blue'] },
    { value: 'Ha', label: 'H-alpha (H)', aliases: ['H', 'halpha', 'h-alpha'] },
    { value: 'OIII', label: 'OIII (O)', aliases: ['O', 'o3'] },
    { value: 'SII', label: 'SII (S)', aliases: ['S', 's2'] },
    { value: "U'", label: "Sloan (U')", aliases: ["U'", 'uprime', 'sloan-u', 'sloan-uprime'] },
    { value: "G'", label: "Sloan (G')", aliases: ["G'", 'gprime', 'sloan-g', 'sloan-gprime'] },
    { value: "R'", label: "Sloan (R')", aliases: ["R'", 'rprime', 'sloan-r', 'sloan-rprime'] },
    { value: "I'", label: "Sloan (I')", aliases: ["I'", 'iprime', 'sloan-i', 'sloan-iprime'] },
    { value: "Z'", label: "Sloan (Z')", aliases: ["Z'", 'zprime', 'sloan-z', 'sloan-zprime'] },
    { value: 'Clear', label: 'Clear (C)', aliases: ['clear', 'clr'] },
    { value: 'Dark', label: 'Dark (D)', aliases: ['dark'] },
    { value: 'UV', label: 'UV (U)', aliases: ['uv'] },
    { value: 'IR', label: 'IR (I)', aliases: ['ir'] }
];
const FILTERWHEEL_PRESET_LOOKUP = new Map();
const FILTERWHEEL_SHORT_CODES = new Map();
const ALPACA_DEVICE_ORDER = [
    'telescope',
    'camera',
    'filterwheel',
    'focuser',
    'rotator',
    'dome',
    'switch'
];
FILTERWHEEL_PRESET_OPTIONS.forEach(option => {
    FILTERWHEEL_PRESET_LOOKUP.set(normalizeFilterName(option.value), option.value);
    (option.aliases || []).forEach(alias => {
        FILTERWHEEL_PRESET_LOOKUP.set(normalizeFilterName(alias), option.value);
    });
});

[
    { code: 'L', names: ['luminance', 'lum', 'l'] },
    { code: 'R', names: ['red', 'r'] },
    { code: 'G', names: ['green', 'g'] },
    { code: 'B', names: ['blue', 'b'] },
    { code: 'H', names: ['ha', 'halpha', 'h-alpha'] },
    { code: 'O', names: ['oiii', 'o3'] },
    { code: 'S', names: ['sii', 's2'] },
    { code: "U'", names: ["u'", 'uprime', 'sloan-u', 'sloan-uprime'] },
    { code: "G'", names: ["g'", 'gprime', 'sloan-g', 'sloan-gprime'] },
    { code: "R'", names: ["r'", 'rprime', 'sloan-r', 'sloan-rprime'] },
    { code: "I'", names: ["i'", 'iprime', 'sloan-i', 'sloan-iprime'] },
    { code: "Z'", names: ["z'", 'zprime', 'sloan-z', 'sloan-zprime'] },
    { code: 'CLR', names: ['clear', 'clr'] },
    { code: 'DRK', names: ['dark'] },
    { code: 'UV', names: ['uv'] },
    { code: 'IR', names: ['ir'] }
].forEach(entry => {
    entry.names.forEach(name => {
        FILTERWHEEL_SHORT_CODES.set(normalizeFilterName(name), entry.code);
    });
});

// The log level is one choice: the least severe message that is still written.
function getLogLevelToggles() {
    return Array.from(document.querySelectorAll('#log-level-toggles button'));
}


// Draws the levels the server supports (once) and marks the one in use.
function syncLogControls(payload) {
    const choices = logLevelChoices(payload.SupportedLevels || payload.supportedLevels);
    const level = String(payload.Level || payload.level || '').toUpperCase();
    const container = document.getElementById('log-level-toggles');
    if (container.childElementCount !== choices.length) {
        container.replaceChildren(...choices.map(choice => {
            const button = document.createElement('button');
            button.type = 'button';
            button.dataset.level = choice.level;
            button.textContent = choice.name;
            button.addEventListener('click', () => requestLogLevelUpdate(choice.level));
            return button;
        }));
    }
    getLogLevelToggles().forEach(button => {
        button.setAttribute('aria-pressed', button.dataset.level === level ? 'true' : 'false');
    });
    const current = choices.find(choice => choice.level === level);
    document.getElementById('log-level-status').textContent = current ? current.note : `Current log level: ${level || 'unknown'}`;
}

// The loglevel endpoint's answer, read (no level) or set.
async function fetchLogLevel(level) {
    const response = await fetch(API_BASE + LOGGING_ENDPOINT, level ? {
        method: 'PUT',
        headers: {
            'Content-Type': 'application/json',
        },
        body: JSON.stringify({ level })
    } : undefined);
    if (!response.ok) {
        throw new Error(`HTTP error! status: ${response.status}`);
    }
    const data = await response.json().catch(() => {
        throw new Error('Invalid JSON response from server');
    });
    if (data.ErrorNumber !== 0) {
        throw new Error(data.ErrorMessage || 'Unknown server error');
    }
    return parseResponseValue(data.Value) || {};
}

// One change at a time. The buttons are not disabled meanwhile: that would take the keyboard focus away.
let logLevelBusy = false;

async function requestLogLevelUpdate(level) {
    if (logLevelBusy) {
        return;
    }
    logLevelBusy = true;
    try {
        syncLogControls({ Level: level, ...await fetchLogLevel(level) });
    } catch (error) {
        await loadLogSettings();
        document.getElementById('log-level-status').textContent = `Failed to update log level: ${error.message}`;
    } finally {
        logLevelBusy = false;
    }
}

// ---- In-page dialog, toasts and inline field errors (issue #1764) ----
// The page never opens a native browser dialog: a white system dialog ruins
// dark adaptation at night and blocks the page. confirmDialog(),
// noticeDialog() and promptDialog() share the #ui-dialog <dialog> in
// index.html. Esc and Cancel resolve as "no", and every close returns focus to
// the control that opened the dialog. One dialog at a time: a second call
// waits for the first to close.
let uiDialogQueue = Promise.resolve();

function openUiDialog({ title, body, confirmLabel, cancelLabel, danger, input }) {
    const run = () => new Promise(resolve => {
        const dialog = document.getElementById('ui-dialog');
        if (!dialog || typeof dialog.showModal !== 'function') {
            resolve(null);
            return;
        }
        const trigger = document.activeElement;
        const confirmBtn = document.getElementById('ui-dialog-confirm');
        const cancelBtn = document.getElementById('ui-dialog-cancel');
        const field = document.getElementById('ui-dialog-field');
        const fieldInput = document.getElementById('ui-dialog-input');
        document.getElementById('ui-dialog-title').textContent = title || '';
        document.getElementById('ui-dialog-body').textContent = body || '';
        confirmBtn.textContent = confirmLabel || 'OK';
        confirmBtn.className = 'btn ' + (danger ? 'btn-danger' : 'btn-primary');
        cancelBtn.hidden = cancelLabel === null;
        cancelBtn.textContent = cancelLabel || 'Cancel';
        field.hidden = !input;
        fieldInput.value = '';
        if (input) {
            document.getElementById('ui-dialog-input-label').textContent = input.label || '';
            fieldInput.type = input.type || 'text';
        }
        const onCancel = () => dialog.close('');
        const onClose = () => {
            dialog.removeEventListener('close', onClose);
            cancelBtn.removeEventListener('click', onCancel);
            const confirmed = dialog.returnValue === 'confirm';
            const value = input ? fieldInput.value : null;
            fieldInput.value = '';
            if (trigger && typeof trigger.focus === 'function' && trigger.isConnected) {
                trigger.focus();
            }
            resolve(confirmed ? (input ? value : true) : (input ? null : false));
        };
        cancelBtn.addEventListener('click', onCancel);
        dialog.addEventListener('close', onClose);
        dialog.returnValue = '';
        dialog.showModal();
        // A destructive action starts on Cancel, so a stray Enter cannot confirm it.
        (input ? fieldInput : (danger && cancelLabel !== null ? cancelBtn : confirmBtn)).focus();
    });
    const result = uiDialogQueue.then(run);
    uiDialogQueue = result.catch(() => null);
    return result;
}

// Resolves true on Confirm, false on Cancel or Esc.
async function confirmDialog(options) {
    return (await openUiDialog(Object.assign({ confirmLabel: 'Confirm', cancelLabel: 'Cancel' }, options))) === true;
}

// A message that needs reading before going on; resolves when it is closed.
async function noticeDialog(title, body) {
    await openUiDialog({ title, body, confirmLabel: 'OK', cancelLabel: null });
}

// Resolves to the typed text, or null on Cancel or Esc.
function promptDialog(options) {
    return openUiDialog(Object.assign({ confirmLabel: 'OK', cancelLabel: 'Cancel' }, options));
}

// A short result line at the bottom of the screen. Success toasts go after
// TOAST_MS; an error or a warning stays until dismissed, so it cannot be missed.
const TOAST_MS = 5000;

function showToast(message, kind) {
    const region = document.getElementById('toast-region');
    if (!region) {
        return;
    }
    const isError = kind === 'error';
    const toast = document.createElement('div');
    toast.className = 'toast' + (isError || kind === 'warning' ? ' toast-' + kind : '');
    toast.setAttribute('role', isError ? 'alert' : 'status');
    const text = document.createElement('span');
    text.textContent = message;
    const close = document.createElement('button');
    close.type = 'button';
    close.className = 'toast-close';
    close.setAttribute('aria-label', 'Dismiss');
    close.textContent = '×';
    close.addEventListener('click', () => toast.remove());
    toast.append(text, close);
    region.appendChild(toast);
    if (!isError && kind !== 'warning') {
        setTimeout(() => toast.remove(), TOAST_MS);
    }
}

// A form validation message shown under its field. `field` is an element, an
// element id or a #device-form control name; the field is focused and marked
// aria-invalid. The message clears when the field changes and on the next
// submit or form reset.
function showFieldError(field, message) {
    const form = document.getElementById('device-form');
    let el = field;
    if (typeof field === 'string') {
        el = document.getElementById(field) || (form ? form.elements.namedItem(field) : null);
    }
    if (el && !el.tagName && el.length) {
        el = el[0];  // a RadioNodeList
    }
    if (!el || !el.parentNode) {
        const messageDiv = document.getElementById('form-message');
        if (messageDiv) {
            messageDiv.style.display = 'block';
            messageDiv.className = 'message error';
            messageDiv.textContent = message;
        }
        return;
    }
    clearFieldError(el);
    const note = document.createElement('p');
    note.className = 'field-error';
    note.id = (el.id || el.name || 'field') + '-error';
    note.setAttribute('role', 'alert');
    note.textContent = message;
    el.insertAdjacentElement('afterend', note);
    el.dataset.fieldErrorId = note.id;
    el.dataset.describedByBefore = el.getAttribute('aria-describedby') || '';
    el.setAttribute('aria-invalid', 'true');
    el.setAttribute('aria-describedby', (el.dataset.describedByBefore + ' ' + note.id).trim());
    const clear = () => clearFieldError(el);
    el.addEventListener('input', clear, { once: true });
    el.addEventListener('change', clear, { once: true });
    const fold = el.closest && el.closest('details');
    if (fold) {
        fold.open = true;
    }
    el.focus();
}

function clearFieldError(el) {
    if (!el || !el.dataset || !el.dataset.fieldErrorId) {
        return;
    }
    const note = document.getElementById(el.dataset.fieldErrorId);
    if (note) {
        note.remove();
    }
    if (el.dataset.describedByBefore) {
        el.setAttribute('aria-describedby', el.dataset.describedByBefore);
    } else {
        el.removeAttribute('aria-describedby');
    }
    el.removeAttribute('aria-invalid');
    delete el.dataset.fieldErrorId;
    delete el.dataset.describedByBefore;
}

function clearFieldErrors(form) {
    if (!form) {
        return;
    }
    form.querySelectorAll('[data-field-error-id]').forEach(clearFieldError);
}

// Tab management
// The menu is a list of links (issue #1764: reachable by keyboard, with
// aria-current on the open one). Each has an address of its own (#logs), so
// the Back button works and a page can be opened directly; WiFi, Updates and
// Logs are places on the This box page. menuView() in format.js holds the map.
function initTabs() {
    document.addEventListener('click', event => {
        const link = event.target.closest('a[data-view]');
        if (!link || event.ctrlKey || event.metaKey || event.shiftKey || event.button !== 0) {
            return;
        }
        event.preventDefault();
        openView(link.dataset.view);
    });
    // Back, Forward and an address typed by hand. pushState() fires no hashchange.
    // Back to a half-filled Add form keeps it; an edit that was left is over.
    window.addEventListener('hashchange', () => openView(window.location.hash, {
        fromAddress: true, preserveForm: document.getElementById('device-form').dataset.editing !== 'true' }));
    if (menuView(window.location.hash)) {
        openView(window.location.hash, { fromAddress: true, firstLoad: true });
    }
}

function openView(name, options) {
    const view = menuView(name) || menuView('devices');
    showTab(view.tab, { ...options, section: view.section });
    // Gear plugged in since the last look shows up when the user comes to set it up. The first load asks by itself.
    if (!(options && options.firstLoad)) {
        lookForGearHere();
    }
}

function showTab(tabName, options) {
    const { section = '', preserveForm = false, fromAddress = false, firstLoad = false } = options || {};
    document.querySelectorAll('.tab-content').forEach(tab => {
        tab.classList.remove('active');
    });
    const panel = document.getElementById(tabName + '-tab');
    panel.classList.add('active');
    editAsked = null;
    const viewName = menuViewName(tabName, section);
    document.querySelectorAll('.tab').forEach(link => {
        const selected = link.dataset.view === viewName;
        link.classList.toggle('active', selected);
        if (selected) {
            link.setAttribute('aria-current', 'page');
        } else {
            link.removeAttribute('aria-current');
        }
    });

    // Opening the Add page fresh starts a clean form so a previously
    // edited/half-filled device's settings never leak in. Edit flows, which
    // populate the form first, and Back pass {preserveForm: true} to skip this.
    if (tabName === 'configure' && !preserveForm) {
        resetDeviceForm();
    }

    if (!fromAddress && window.location.hash !== '#' + viewName) {
        window.history.pushState(null, '', '#' + viewName);
    }
    // Start at the top of the page, or at the asked section, and move the
    // focus there so a keyboard or screen-reader user lands on its heading.
    const target = section ? document.getElementById(section) : null;
    if (target) {
        target.scrollIntoView();
    } else {
        window.scrollTo(0, 0);
    }
    const heading = (target || panel).querySelector(target ? 'h2' : 'h1');
    if (heading && !firstLoad) {
        heading.focus({ preventScroll: true });
    }
}

// One snapshot per edit. A later connect or a save from another tab can change
// the slot before submission, even when the slot keeps its UniqueID.
function captureCameraEdit(deviceType, vendor, config, descriptor) {
    if (deviceType !== 'camera') return undefined;
    if (config.serialNumber != null && typeof config.serialNumber !== 'string') {
        return { original: { vendor, damagedSerial: true }, modified: new Set() };
    }
    const original = { vendor, serialNumber: config.serialNumber || '' };
    let invalidSelector = false;
    if (!original.serialNumber) {
        for (const field of descriptor?.fields ?? []) {
            if (field.role === 'EnumerationIndex' || field.role === 'DeviceId') {
                const value = config[field.key] ?? field.default;
                original[field.key] = value;
                // Some SDKs use -1 for an unused selector (ZWO index or ID).
                if (field.type === 'int' && value !== field.default &&
                    (!Number.isInteger(value) || value < 0 || value > 2147483647)) invalidSelector = true;
            }
        }
    }
    return { original, invalidSelector, modified: new Set() };
}

// Do not prefill a manual selector or model from a damaged identity.
function cameraEditValues(edit, config) {
    return edit?.original.damagedSerial
        ? { ...config, cameraIndex: '', cameraId: '', serialNumber: '', cameraName: '' }
        : config;
}

function applyCameraEdit(edit, device, uniqueId, fields, values, pickedCamera) {
    Object.assign(device.replaces, edit.original, { uniqueId });
    // Text inputs strip CR/LF. Preserve the original for validation until an
    // explicit edit. ZWO's picker supplies its own selection.
    const { vendor, serialNumber } = edit.original;
    if (device.deviceType !== 'camera' || pickedCamera) return;
    const sameVendor = device.vendor === vendor;
    // fields contains only controls for the target vendor and device type.
    const edited = key => fields.some(field => field.configKey === key && edit.modified.has(field.id));
    if (sameVendor && vendor !== 'zwo' && serialNumber && !edited('serialNumber') &&
        !edited('cameraIndex') && !edited('cameraId')) device.serialNumber = serialNumber;
    if (sameVendor && edit.original.damagedSerial && !edited('serialNumber')) delete device.serialNumber;
    // Changing brands can still use the same SDK listing. An untouched index
    // in the new section is not a choice made in that section.
    const unpinning = (serialNumber || edit.original.damagedSerial) && !device.serialNumber;
    if (unpinning || (!sameVendor && edit.invalidSelector)) {
        if (!edited('cameraIndex')) delete device.cameraIndex;
        if (!edited('cameraId')) delete device.cameraId;
    }
    // Both manual and catalog controls can supply a zero default for a blank.
    if (serialNumber || edit.original.damagedSerial || edit.invalidSelector) {
        const control = fields.find(field => field.configKey === 'cameraIndex');
        if (control && !String(values[control.id] ?? '').trim()) delete device.cameraIndex;
    }
}

// Restore the configure form to a clean "Add Device" state: native defaults,
// edit mode cleared, vendor sub-sections and filter-wheel slot UIs resynced.
function resetDeviceForm() {
    const form = document.getElementById('device-form');
    if (!form) {
        return;
    }
    form.reset();
    clearFieldErrors(form);
    // form.reset() already fires the form's 'reset' listener (which calls
    // setEditMode(false)); call it explicitly too so this helper is
    // self-contained and doesn't silently rely on that listener existing.
    setEditMode(false);
    // Hidden inputs keep script-set values through form.reset().
    for (const id of ['zwo-camera-serial', 'zwo-camera-name',
        'zwo-camera-loaded-index', 'zwo-camera-loaded-id']) {
        setFormValue(id, '');
    }
    // Re-run the vendor option/sub-section toggles against the reset values so
    // stale vendor-specific blocks are hidden and slot UIs reflect empty input.
    keepVendor = '';
    keepType = '';
    updateDeviceTypeOptions();
    updateVendorOptions();
    zwoFilterwheelSlotUI.syncSlotsFromTextarea();
    playerOneFilterwheelSlotUI.syncSlotsFromTextarea();
    touptekFilterwheelSlotUI.syncSlotsFromTextarea();
    qhyFilterwheelSlotUI.syncSlotsFromTextarea();
    const messageDiv = document.getElementById('form-message');
    if (messageDiv) {
        messageDiv.style.display = 'none';
    }
    ensureCatalog();
}

let currentDevices = [];

function extractDeviceConfig(device) {
    return device.Config || device.config || null;
}

function extractDeviceType(device) {
    const config = extractDeviceConfig(device);
    return normalizeDeviceType(device.DeviceType || device.deviceType || (config && config.deviceType));
}

function extractDeviceNumber(device) {
    const config = extractDeviceConfig(device);
    const value = device.DeviceNumber ?? device.deviceNumber ?? (config && config.deviceNumber);
    const parsed = Number.parseInt(value, 10);
    return Number.isNaN(parsed) ? null : parsed;
}

function extractVendor(device) {
    const config = extractDeviceConfig(device);
    const value = device.Vendor || (config && config.vendor) || '';
    return value.toString().trim().toLowerCase();
}

function getNextAvailableNumber(usedNumbers) {
    let candidate = 0;
    while (usedNumbers.has(candidate)) {
        candidate += 1;
    }
    return candidate;
}

function getNextDeviceNumberForType(deviceType) {
    const normalizedType = normalizeDeviceType(deviceType);
    if (!normalizedType) {
        return null;
    }
    const used = new Set();
    currentDevices.forEach(device => {
        const type = extractDeviceType(device);
        if (type !== normalizedType) {
            return;
        }
        const number = extractDeviceNumber(device);
        if (number !== null && number >= 0) {
            used.add(number);
        }
    });
    return getNextAvailableNumber(used);
}

// Index-addressed config fields that auto-increment per (vendor, deviceType),
// derived from the device catalog and the annotated form by ensureCatalog().
// See deriveIndexFields() in catalog_schema.js for what counts as one and how
// its `idFieldId` (the serial/ID input that pins a specific unit) is chosen.
let indexFields = [];

// The device catalog (GET /management/v1/devicecatalog), fetched once per page
// load through loadCatalog(); null until it has loaded, so no vendor is offered
// and #vendor and #device-type stay disabled (fail closed). keepVendor and
// keepType are the vendor and type of the device being edited: they stay
// offered even if this build lacks them.
let catalogData = null;
let keepVendor = '';
let keepType = '';
const loadCatalog = catalogLoader(() => fetch('/management/v1/devicecatalog').then(response => {
    if (!response.ok) {
        throw new Error(`HTTP ${response.status}`);
    }
    return response.json();
}));

// Hand-written device controls mapped to catalog fields. The fill and save
// annotations independently select manual handling. Save also reads the
// control name, conversion and blank policy. The path locates the nearest
// discriminator when several groups expose the same catalog key.
function readFormFields() {
    return Array.from(document.querySelectorAll('#device-form [data-config-key]')).map(element => {
        const path = [];
        for (let node = element.parentElement; node && node.id !== 'device-form'; node = node.parentElement) {
            if (node.tagName === 'DIV' && node.id) {
                path.unshift(node.id);
            }
        }
        const vendorScope = element.closest('[data-vendor]');
        const typeScope = element.closest('[data-device-type]');
        return {
            id: element.id,
            name: element.getAttribute('name'),
            vendor: vendorScope ? vendorScope.dataset.vendor : null,
            deviceType: typeScope ? typeScope.dataset.deviceType : null,
            configKey: element.dataset.configKey,
            control: element.tagName === 'INPUT' ? (element.getAttribute('type') || 'text') : element.tagName.toLowerCase(),
            manual: element.dataset.configFill === 'manual',
            save: element.dataset.configSave || null,
            blank: element.dataset.configBlank || null,
            readOnly: element.hasAttribute('readonly'),
            path
        };
    });
}

// Puts an element back to what index.html gives it.
function restoreMarkupDefault(element) {
    if (element.tagName === 'SELECT') {
        Array.from(element.options).forEach(option => {
            option.selected = option.defaultSelected;
        });
        if (element.selectedIndex === -1) {
            element.selectedIndex = 0;
        }
    } else if (element.type === 'checkbox') {
        element.checked = element.defaultChecked;
    } else {
        element.value = element.defaultValue;
    }
}

// Hides the form group of every mapped field whose catalog appliesWhen names a
// Discriminator holding another value. A group shared by several fields hides
// only when none of them applies. Runs on every change in the device form.
function updateFieldApplicability() {
    const vendor = document.getElementById('vendor').value;
    const deviceType = normalizeDeviceType(document.getElementById('device-type').value);
    const formFields = readFormFields();
    const descriptor = Array.isArray(catalogData)
        ? catalogData.find(d => d.vendor === vendor && d.deviceType === deviceType) : undefined;
    const values = {};
    formFields.forEach(field => {
        const element = document.getElementById(field.id);
        values[field.id] = element.type === 'checkbox' ? element.checked : element.value;
    });
    const applies = applicability(descriptor, formFields, values);
    const groupApplies = new Map();
    Object.keys(applies).forEach(id => {
        const group = document.getElementById(id).closest('.form-group');
        if (group) {
            groupApplies.set(group, groupApplies.get(group) === true || applies[id]);
        }
    });
    groupApplies.forEach((shown, group) => {
        group.hidden = !shown;
    });
}

// Waits for the catalog and applies it: the index fields, the vendor list.
// A failed load is shown as text (never markup) and the next form open tries
// again. Returns the catalog, or null when there is none.
async function ensureCatalog() {
    const messageDiv = document.getElementById('form-message');
    try {
        catalogData = await loadCatalog();
        indexFields = deriveIndexFields(catalogData, readFormFields());
        if (messageDiv && messageDiv.dataset.catalogError === 'true') {
            delete messageDiv.dataset.catalogError;
            messageDiv.style.display = 'none';
        }
    } catch (error) {
        if (messageDiv) {
            messageDiv.dataset.catalogError = 'true';
            messageDiv.style.display = 'block';
            messageDiv.className = 'message error';
            messageDiv.textContent = `Could not load the device list: ${error.message}`;
        }
    }
    updateDeviceTypeOptions();
    updateVendorOptions();
    return catalogData;
}

// Lowest unused value of field.configKey across already-configured devices that
// match this field's (vendor, deviceType). Each SDK enumerates from 0, so the
// scan is intentionally scoped to the same vendor and type.
function getNextIndexForField(field) {
    const used = new Set();
    currentDevices.forEach(device => {
        if (extractVendor(device) !== field.vendor) {
            return;
        }
        if (extractDeviceType(device) !== field.deviceType) {
            return;
        }
        const config = extractDeviceConfig(device);
        const parsed = Number.parseInt(config && config[field.configKey], 10);
        if (!Number.isNaN(parsed) && parsed >= 0) {
            used.add(parsed);
        }
    });
    return getNextAvailableNumber(used);
}

function maybeAutoFillDeviceNumber() {
    const form = document.getElementById('device-form');
    const deviceNumberInput = document.getElementById('device-number');
    const deviceTypeSelect = document.getElementById('device-type');
    if (!form || !deviceNumberInput || !deviceTypeSelect) {
        return;
    }
    if (form.dataset.editing === 'true') {
        return;
    }
    if (deviceNumberInput.dataset.userModified === 'true') {
        return;
    }
    const nextNumber = getNextDeviceNumberForType(deviceTypeSelect.value);
    if (nextNumber === null) {
        return;
    }
    deviceNumberInput.value = nextNumber;
}

// Auto-fill the vendor index field(s) for the currently selected vendor +
// device type, so adding a second device of the same vendor/type doesn't
// silently reuse index 0. Skips a field the user has edited, or whose
// serial/ID twin is filled in (the ID pins the unit, making the index moot).
function maybeAutoFillIndexFields() {
    const form = document.getElementById('device-form');
    const vendorSelect = document.getElementById('vendor');
    const deviceTypeSelect = document.getElementById('device-type');
    if (!form || !vendorSelect || !deviceTypeSelect) {
        return;
    }
    if (form.dataset.editing === 'true') {
        return;
    }
    const vendor = vendorSelect.value;
    const deviceType = normalizeDeviceType(deviceTypeSelect.value);
    indexFields.forEach(field => {
        if (field.vendor !== vendor || field.deviceType !== deviceType) {
            return;
        }
        const input = document.getElementById(field.fieldId);
        if (!input || input.dataset.userModified === 'true') {
            return;
        }
        // The ZWO camera index is a by-hand fallback behind the camera picker
        // (#1970): a count of saved cameras is no guess at what is plugged in.
        if (input.dataset.autoNumber === 'off') {
            return;
        }
        if (field.idFieldId) {
            const idInput = document.getElementById(field.idFieldId);
            if (idInput && idInput.value.trim() !== '') {
                return;
            }
        }
        input.value = getNextIndexForField(field);
    });
}

function updateAutoNumbering() {
    maybeAutoFillDeviceNumber();
    maybeAutoFillIndexFields();
}

// Persisted devices that did not register. They are not in the standard
// configureddevices list (open-astro#576); this UI-only extension endpoint
// serves them so their card can still be edited or removed. A failure here
// leaves the registered devices usable and the failed ones on screen as they
// are. `signal` (optional) aborts the request.
async function fetchFailedDevices(signal) {
    const known = () => currentDevices.filter(device => device.LoadError === true);
    try {
        const response = await fetch(API_BASE + '/management/v1/faileddevices?ts=' + Date.now(), { cache: 'no-store', signal });
        if (!response.ok) return known();
        const data = await response.json();
        if (data.ErrorNumber !== 0 || !Array.isArray(data.Value)) return known();
        return data.Value;
    } catch (e) {
        return known();
    }
}

// ---- Devices page ----
// Drawn from currentDevices: a problem card for each device in error, then a
// row for each other one, and the details of the picked device right after its
// card or row. drawDevices() runs after every load and every status poll and
// changes only what differs, so the open details, the scroll position and the
// keyboard focus stay where they are.

// 'loading' until the first listing, 'lost' while the box does not answer,
// 'refused' while it answers without a list.
let devicesPhase = 'loading';
let devicesLoaded = false;
// Why the last read of the list failed: the box's own words, or '' when it gave no answer.
let devicesError = '';
let devicesSkeletonHtml = '';
let pickedDeviceKey = null;
// The page picks a device itself only where the details have their own column.
let pickedByHand = false;
const detailsBeside = window.matchMedia('(min-width: 1181px)');
// The card or row of each device on screen, and the one details element.
const deviceNodes = new Map();
let detailsNode = null;

function deviceKey(device) {
    return normalizeDeviceType(device.DeviceType) + ' ' + device.DeviceNumber;
}

function deviceByKey(key) {
    return currentDevices.find(device => deviceKey(device) === key) || null;
}

// The server names a device that did not load after its vendor key, "zwo (failed to load)".
function deviceName(device) {
    return String((device.LoadError === true ? vendorName(device.Vendor) : device.DeviceName) || 'Unknown device');
}

// "Mount 0"
function deviceKind(device) {
    return deviceTypeInfo(device.DeviceType).name + ' ' + device.DeviceNumber;
}

// The set of devices on screen, and what they are called, so a change is noticed.
// Two keys: many drivers learn the name of the model when an app connects them,
// and that must not start a search for plugged-in gear, which can open a camera.
function deviceSetKey() {
    return JSON.stringify(currentDevices.map(device => [deviceKey(device), device.LoadError === true]));
}

function deviceNamesKey() {
    return JSON.stringify(currentDevices.map(deviceName));
}

// True while the list on screen is the last known one, not the present one.
function devicesStale() {
    return devicesPhase === 'lost' || devicesPhase === 'refused';
}

function sortDevices(devices) {
    const rank = device => {
        const order = ALPACA_DEVICE_ORDER.indexOf(normalizeDeviceType(device.DeviceType));
        return order < 0 ? ALPACA_DEVICE_ORDER.length : order;
    };
    return devices.slice().sort((a, b) => rank(a) - rank(b)
        || (Number.parseInt(a.DeviceNumber, 10) || 0) - (Number.parseInt(b.DeviceNumber, 10) || 0)
        || deviceName(a).localeCompare(deviceName(b)));
}

function iconHtml(name, small) {
    return `<svg class="icon${small ? ' icon-small' : ''}" aria-hidden="true"><use href="#${escapeHtml(name)}"/></svg>`;
}

// Writes markup only when it differs from what this element was given last.
function setHtml(element, html) {
    if (element.drawnHtml !== html) {
        element.drawnHtml = html;
        element.innerHTML = html;
    }
}

function stateWordHtml(words) {
    return `<span class="state-word state-${words.state}"><span class="status-dot status-${words.state}`
        + `${devicesStale() ? ' stale' : ''}" aria-hidden="true"></span>${words.word}</span>`;
}

// "Mount 0, 1 app using it": the second line of a device where its state has no line of its own.
function kindLineHtml(device, words) {
    return escapeHtml(deviceKind(device)).replace(/ (?=\S+$)/, '&nbsp;') + (words.line ? `<span class="device-line-after">, <span>${
        escapeHtml(words.line.charAt(0).toLowerCase() + words.line.slice(1))}</span></span>` : '');
}

function deviceRowHtml(device) {
    const words = deviceWords(device, devicesStale());
    const warning = device.RegistrationWarning ? '<span class="device-note">Has a setup warning</span>' : '';
    return `<span class="device-row-line">
        <span class="icon-tile">${iconHtml(deviceTypeInfo(device.DeviceType).icon)}</span>
        <span class="device-title"><strong>${escapeHtml(deviceName(device))}</strong>
            <span class="dim">${kindLineHtml(device, words)}</span>${warning}</span>
        <span class="device-state">${stateWordHtml(words)} <span class="device-line">${escapeHtml(words.line)}</span></span>
        <span class="device-row-more">${iconHtml('i-chevron')}</span>
    </span>`;
}

function createDeviceRow(key) {
    const row = document.createElement('button');
    row.type = 'button';
    row.className = 'device-row';
    row.dataset.deviceKey = key;
    row.addEventListener('click', () => pickDevice(key));
    return row;
}

function drawDeviceRow(row, device, picked) {
    row.classList.toggle('is-picked', picked);
    row.setAttribute('aria-expanded', picked ? 'true' : 'false');
    setHtml(row, deviceRowHtml(device));
}

function createProblemCard(key) {
    const card = document.createElement('section');
    card.className = 'problem-card';
    card.dataset.deviceKey = key;
    card.innerHTML = `<div class="problem-what"></div>
        <div class="problem-help">
            <h3>What to do</h3>
            <ol class="problem-steps"></ol>
            <div class="problem-actions">
                <button type="button" class="btn problem-show"></button>
                <a class="btn problem-logs" href="#logs" data-view="logs"></a>
            </div>
        </div>`;
    card.querySelector('.problem-show').addEventListener('click', () => {
        pickDevice(key);
        // Beside the list the details may be out of sight of the card: go there.
        if (detailsBeside.matches && detailsNode) {
            detailsNode.querySelector('h2').focus();
        }
    });
    return card;
}

function drawProblemCard(card, device, picked) {
    const words = deviceWords(device, devicesStale());
    const problem = problemText(device);
    // Drivers write from three words to three lines: long ones get a smaller size.
    const size = problem.title.length > 140 ? ' is-very-long' : problem.title.length > 60 ? ' is-long' : '';
    card.classList.toggle('is-picked', picked);
    card.setAttribute('aria-label', deviceName(device) + ', ' + words.word);
    setHtml(card.querySelector('.problem-what'), `<div class="problem-head">
            <span class="icon-tile">${iconHtml(deviceTypeInfo(device.DeviceType).icon)}</span>
            <div class="device-title"><h2>${escapeHtml(deviceName(device))}</h2>
                <span class="dim">${escapeHtml(deviceKind(device))}</span></div>
            ${stateWordHtml(words)}
        </div>
        <p class="problem-text${size}">${escapeHtml(problem.title)}</p>
        ${problem.more ? `<p class="problem-more">${escapeHtml(problem.more)}</p>` : ''}`);
    setHtml(card.querySelector('.problem-steps'),
            problemHelp(device).steps.map(step => `<li>${escapeHtml(step)}</li>`).join(''));
    // Several cards can show: heard without the card around it, a button needs its device's name.
    const ofDevice = `<span class="visually-hidden"> for ${escapeHtml(deviceName(device))}</span>`;
    const show = card.querySelector('.problem-show');
    setHtml(show, (picked && !detailsBeside.matches ? 'Hide details' : 'Show details') + ofDevice);
    setHtml(card.querySelector('.problem-logs'), 'Open logs' + ofDevice);
    show.setAttribute('aria-expanded', picked ? 'true' : 'false');
}

// One details element at a time: another device, or none, removes it, which
// also ends its calibration poll.
function createDeviceDetails(key) {
    const details = document.createElement('section');
    details.id = 'device-details';
    details.className = 'device-details';
    details.dataset.deviceKey = key;
    details.innerHTML = `<div class="details-inner">
        <div class="details-head"><span class="icon-tile"></span>
            <div class="device-title"><h2 tabindex="-1"></h2><span class="dim details-line"></span></div></div>
        <div class="details-state"></div>
        <div class="details-bar"><h3>Settings</h3>
            <button type="button" class="btn btn-edit-device">${iconHtml('i-edit', true)}<span>Edit</span></button></div>
        <div class="details-settings"></div>
        <h3>About this device</h3>
        <div class="details-about"></div>
        <div class="details-calibration"></div>
        <div class="details-delete">
            <button type="button" class="btn btn-danger btn-delete-device">${iconHtml('i-trash', true)}Delete</button></div>
    </div>`;
    details.querySelector('.btn-edit-device').addEventListener('click', () => handleEditDeviceClick(key));
    details.querySelector('.btn-delete-device').addEventListener('click', () => handleDeleteDeviceClick(key));
    return details;
}

function drawDeviceDetails(details, device) {
    const words = deviceWords(device, devicesStale());
    const config = extractDeviceConfig(device);
    const part = name => details.querySelector(name);
    details.classList.toggle('is-problem', words.state === 'error');
    details.setAttribute('aria-label', 'Details of ' + deviceName(device));
    setHtml(part('.icon-tile'), iconHtml(deviceTypeInfo(device.DeviceType).icon));
    setHtml(part('h2'), escapeHtml(deviceName(device)));
    setHtml(part('.details-line'), kindLineHtml(device, words));
    setHtml(part('.details-state'), `<span class="dim">Status</span>${stateWordHtml(words)}`);
    // Reading the labels off the form is the one costly part, so it runs only for changed settings.
    const configKey = JSON.stringify(config);
    if (details.dataset.config !== configKey) {
        details.dataset.config = configKey;
        setHtml(part('.details-settings'), renderDeviceSettings(config) || '<p class="dim">Nothing to set for this device.</p>');
    }
    setHtml(part('.details-about'), deviceFactsHtml([
        ['ASCOM type', device.DeviceType],
        ['Device number', device.DeviceNumber],
        ['Vendor', vendorName(device.Vendor || (config && config.vendor))],
        ['Unique ID', device.UniqueID],
        ['Description', device.Description],
        ['Firmware', device.Firmware],
        ['SDK version', device.SdkVersion],
        ['Last connect error', device.LastConnectError],
        ['Link problem', device.LinkFault],
        ['Setup warning', device.RegistrationWarning],
    ]));
    // A connect or a disconnect changes what the motor can answer: start over.
    const calibration = part('.details-calibration');
    const calibrationKey = showsCalibrationControls(device) ? 'connected: ' + device.Connected : '';
    if (calibration.dataset.shown !== calibrationKey) {
        calibration.dataset.shown = calibrationKey;
        calibration.innerHTML = calibrationKey ? `<div class="calibration-controls" data-device-number="${escapeHtml(device.DeviceNumber)}">
            <h3>Calibration</h3>
            <div class="calibration-status" role="status" aria-live="polite">Checking calibration...</div>
            <div class="calibration-hint"></div>
            <div class="calibration-buttons">
                <button class="btn btn-calibrate" type="button" disabled>Calibrate</button>
                <button class="btn btn-danger btn-abort-calibration" type="button" disabled hidden>Abort</button>
            </div>
        </div>` : '';
    }
}

// Opens the details of a device. Under the list's own rows (a narrow screen) a second press closes them.
function pickDevice(key) {
    editAsked = null;
    pickedDeviceKey = pickedDeviceKey === key && !detailsBeside.matches ? null : key;
    pickedByHand = pickedDeviceKey !== null;
    drawDevices();
    // Details that closed above can have moved this one off the screen.
    deviceNodes.get(key).scrollIntoView({ block: 'nearest' });
}

function settlePickedDevice() {
    if (pickedDeviceKey !== null && !deviceByKey(pickedDeviceKey)) {
        pickedDeviceKey = null;
        pickedByHand = false;
    }
    if (!detailsBeside.matches && !pickedByHand) {
        pickedDeviceKey = null;
    } else if (pickedDeviceKey === null && detailsBeside.matches) {
        const first = currentDevices.find(device => deviceStatus(device).state !== 'error') || currentDevices[0];
        pickedDeviceKey = first ? deviceKey(first) : null;
    }
}

// The headline, the number in the menu and the rig's state line.
function drawDeviceTotals() {
    const summary = deviceSummary(currentDevices);
    const headline = devicesHeadline(summary, devicesPhase);
    // A number and its word stay on one line.
    setHtml(document.getElementById('devices-title'), escapeHtml(headline.text).replace(/(\d) /g, '$1&nbsp;')
        + (headline.attention ? `<span class="attention">${escapeHtml(headline.attention)}</span>` : ''));
    document.getElementById('devices-tab').classList.toggle('is-empty', devicesLoaded && summary.total === 0);
    document.getElementById('menu-device-count').textContent = devicesLoaded ? String(summary.total) : '';
    const rig = rigStatusLine(summary, devicesPhase);
    document.getElementById('rig-status').hidden = devicesPhase === 'loading';
    document.getElementById('rig-status-shape').className = 'status-dot status-' + rig.state;
    document.getElementById('rig-status-text').textContent = rig.text;
}

// Issue #1764: the empty state is a control, not directions. drawEmptyRig() in
// add_page.js fills in what the last look for plugged-in gear came to.
const DEVICES_EMPTY_HTML = `<div class="empty-state">
        <p class="empty-state-text">Plug your gear into this box, then press Look again. For a mount on WiFi or a weather station, pick it yourself.</p>
        <div class="empty-state-actions">
            <button type="button" class="btn btn-primary empty-state-add" onclick="openView('add')">Add device</button>
            <button type="button" class="btn plugged-in-again" onclick="lookAgain()">${iconHtml('i-again', true)}<span>Look again</span></button>
        </div>
        <p class="empty-state-note" role="status"></p>
    </div>`;

// The headline over it says what is wrong. The status poll keeps asking.
function devicesErrorHtml() {
    const refused = devicesPhase === 'refused';
    return `<div class="devices-error" role="alert">
        <p>${refused ? 'This box answered: ' + escapeHtml(devicesError)
            : 'Check that this box is on and that you are on its network. This page keeps trying.'}</p>
        <div class="devices-error-actions">
            <button type="button" class="btn devices-retry" onclick="loadDevices()">Try again</button>
            ${refused ? '<a class="btn" href="#logs" data-view="logs">Open logs</a>' : ''}
        </div>
    </div>`;
}

function drawDevices() {
    const list = document.getElementById('devices-list');
    settlePickedDevice();
    drawDeviceTotals();
    if (currentDevices.length === 0) {
        const hadFocus = list.contains(document.activeElement);
        deviceNodes.clear();
        detailsNode = null;
        setHtml(list, devicesLoaded ? DEVICES_EMPTY_HTML : devicesStale() ? devicesErrorHtml() : devicesSkeletonHtml);
        if (hadFocus && !list.contains(document.activeElement)) {
            document.getElementById('devices-title').focus({ preventScroll: true });
        }
        return;
    }

    const problems = [];
    const rows = [];
    const inUse = new Set();
    for (const device of currentDevices) {
        const key = deviceKey(device);
        const isProblem = deviceStatus(device).state === 'error';
        const picked = key === pickedDeviceKey;
        const group = isProblem ? problems : rows;
        let node = deviceNodes.get(key);
        if (!node || node.classList.contains('problem-card') !== isProblem) {
            node = isProblem ? createProblemCard(key) : createDeviceRow(key);
            deviceNodes.set(key, node);
        }
        (isProblem ? drawProblemCard : drawDeviceRow)(node, device, picked);
        inUse.add(key);
        group.push(node);
        if (picked) {
            if (!detailsNode || detailsNode.dataset.deviceKey !== key) {
                detailsNode = createDeviceDetails(key);
            }
            drawDeviceDetails(detailsNode, device);
            group.push(detailsNode);
        }
    }
    if (pickedDeviceKey === null) {
        detailsNode = null;
    }
    [...deviceNodes.keys()].filter(key => !inUse.has(key)).forEach(key => deviceNodes.delete(key));
    placeDeviceNodes(list, [...problems, ...(rows.length > 0 ? [deviceColumnsNode()] : []), ...rows]);

    const calibration = detailsNode && detailsNode.querySelector('.calibration-controls');
    if (calibration && !calibration.dataset.started) {
        calibration.dataset.started = 'true';
        initCalibrationControls(calibration);
    }
}

// The column titles over the rows, made once.
let deviceColumns = null;
function deviceColumnsNode() {
    if (!deviceColumns) {
        deviceColumns = document.createElement('div');
        deviceColumns.className = 'device-columns dim';
        deviceColumns.setAttribute('aria-hidden', 'true');
        deviceColumns.innerHTML = '<span>Device</span><span>Status</span>';
    }
    return deviceColumns;
}

// Makes `nodes` the children of the list, moving only those out of place. A
// moved or replaced element drops the keyboard focus, so that is put back: on
// the same control, else on the same device, else on the headline.
function placeDeviceNodes(list, nodes) {
    const focused = document.activeElement;
    const focusedHome = focused && list.contains(focused) ? focused.closest('[data-device-key]') : null;
    list.drawnHtml = null;
    Array.from(list.childNodes).filter(child => !nodes.includes(child)).forEach(child => child.remove());
    nodes.forEach((node, index) => {
        if (list.childNodes[index] !== node) {
            list.insertBefore(node, list.childNodes[index] || null);
        }
    });
    if (focusedHome && document.activeElement !== focused) {
        const home = deviceNodes.get(focusedHome.dataset.deviceKey);
        const next = list.contains(focused) ? focused
            : home ? (home.querySelector('.problem-show') || home) : document.getElementById('devices-title');
        next.focus({ preventScroll: true });
    }
}

// Takes a fresh listing. `tell` is true after a load: the parts of the page
// that depend on the set of devices hear about it even when it is the same.
function showDevices(devices, tell) {
    const before = devicesLoaded ? deviceSetKey() : null;
    const namesBefore = deviceNamesKey();
    const wasLost = devicesPhase === 'lost';
    // The failed devices come from a second answer, which can still name one that has loaded since.
    const byKey = new Map();
    devices.forEach(device => byKey.set(deviceKey(device), byKey.get(deviceKey(device)) || device));
    currentDevices = sortDevices([...byKey.values()]);
    devicesLoaded = true;
    devicesPhase = 'ready';
    drawDevices();
    if (wasLost) {
        boxAnswersAgain();
    }
    if (tell || deviceSetKey() !== before) {
        updateAutoNumbering();
        onDevicesChanged();
    } else if (deviceNamesKey() !== namesBefore) {
        drawOnRig();
    }
}

// Whether a failed read of the list got an answer: fetch() throws a TypeError
// when none came, and an AbortError when the poll stopped waiting for one.
function boxAnswered(error) {
    return error.name !== 'TypeError' && error.name !== 'AbortError';
}

// The list could not be read: the last known devices stay, marked as such.
function showDevicesLost(error) {
    const isBack = devicesPhase === 'lost' && boxAnswered(error);
    devicesPhase = boxAnswered(error) ? 'refused' : 'lost';
    devicesError = boxAnswered(error) ? error.message : '';
    drawDevices();
    if (isBack) {
        boxAnswersAgain();
    } else {
        renderBoxState();
    }
}

// Reads the list of devices. Answers false when the box did not give one; a
// list already on screen then stays. `keepQuiet` (the re-read before an edit)
// tells the rest of the page only about a set that really changed.
async function loadDevices({ keepQuiet = false } = {}) {
    deviceListVersion += 1;
    const version = deviceListVersion;
    if (!devicesLoaded) {
        devicesPhase = 'loading';
        drawDevices();
    }
    try {
        const response = await fetch(API_BASE + '/management/v1/configureddevices?ts=' + Date.now(), { cache: 'no-store' });
        if (!response.ok) {
            throw new Error('HTTP ' + response.status);
        }
        const data = await response.json();
        if (data.ErrorNumber !== 0) {
            throw new Error(data.ErrorMessage || 'error ' + data.ErrorNumber);
        }
        let devices = parseResponseValue(data.Value) || [];
        if (!Array.isArray(devices)) {
            throw new Error('the answer holds no list');
        }
        devices = devices.concat(await fetchFailedDevices());
        noteBridgeAnswered();
        // A later load has the newer list.
        if (version === deviceListVersion) {
            showDevices(devices, !keepQuiet);
        }
        return true;
    } catch (error) {
        console.error('Error loading devices:', error);
        devicesError = boxAnswered(error) ? error.message : '';
        if (!devicesLoaded) {
            showDevicesLost(error);
        }
        return false;
    }
}

function initDevicesPage() {
    devicesSkeletonHtml = document.getElementById('devices-list').innerHTML;
    document.getElementById('rig-address').textContent = window.location.host;
    detailsBeside.addEventListener('change', drawDevices);
}

// ---- Celestron focus motor calibration (issue #1411) ----
// Uses the generic Alpaca action endpoint; parsing and wording live in
// format.js. Abort is sent only while the last CalibrationStatus said
// "Calibrating". Failed reads during a run keep polling (Abort stays hidden)
// until a read succeeds; the poll stops when the run ends, a failed read
// follows any other state, or the device's details close. Status polls never
// overlap each other, and refresh() clears any pending timer so only one poll
// chain exists.
const CALIBRATION_POLL_MS = 2000;
let calibrationTransactionId = 0;

async function calibrationAction(deviceNumber, actionName) {
    calibrationTransactionId += 1;
    const response = await fetch(API_BASE + '/api/v1/focuser/' + encodeURIComponent(deviceNumber) + '/action', {
        method: 'PUT',
        // The web UI's own request: not client activity for the status dot (#1764).
        headers: { 'Content-Type': 'application/x-www-form-urlencoded',
                   [WEB_UI_CLIENT_HEADER.name]: WEB_UI_CLIENT_HEADER.value },
        body: calibrationActionBody(actionName, calibrationTransactionId),
    });
    if (!response.ok) {
        throw new Error('HTTP error! status: ' + response.status);
    }
    const data = await response.json();
    if (data.ErrorNumber) {
        throw new Error(data.ErrorMessage || ('Error ' + data.ErrorNumber));
    }
    return data.Value;
}

function initCalibrationControls(box) {
    const deviceNumber = box.dataset.deviceNumber;
    const statusEl = box.querySelector('.calibration-status');
    const hintEl = box.querySelector('.calibration-hint');
    const startBtn = box.querySelector('.btn-calibrate');
    const abortBtn = box.querySelector('.btn-abort-calibration');
    let state = 'unknown';
    let lastGoodState = 'unknown';
    let timer = null;
    let inFlight = false;
    let busy = false;

    const render = (errorText) => {
        statusEl.textContent = calibrationStatusText(state, errorText);
        statusEl.className = calibrationStatusClass(state);
        hintEl.textContent = calibrationHint(state);
        startBtn.disabled = busy || !mayStartCalibration(state);
        abortBtn.hidden = !mayAbortCalibration(state);
        abortBtn.disabled = busy || !mayAbortCalibration(state);
    };
    const stop = () => {
        if (timer !== null) {
            clearTimeout(timer);
            timer = null;
        }
    };
    const refresh = async () => {
        stop();
        if (inFlight) return;
        if (!box.isConnected) return;
        inFlight = true;
        let errorText = '';
        let failed = false;
        try {
            state = parseCalibrationStatus(await calibrationAction(deviceNumber, 'CalibrationStatus'));
            lastGoodState = state;
        } catch (e) {
            state = 'unknown';
            failed = true;
            errorText = e.message || String(e);
        } finally {
            inFlight = false;
        }
        if (!box.isConnected) return;
        render(errorText);
        if (keepPollingCalibration(lastGoodState, state, failed)) {
            timer = setTimeout(refresh, CALIBRATION_POLL_MS);
        }
    };
    const act = async (actionName) => {
        busy = true;
        render('');
        stop();
        let failure = '';
        try {
            await calibrationAction(deviceNumber, actionName);
        } catch (e) {
            failure = actionName + ' failed: ' + (e.message || String(e));
        }
        busy = false;
        // Wait for any status read already running, then read the real state.
        while (inFlight) {
            await new Promise(resolve => setTimeout(resolve, 100));
        }
        await refresh();
        if (failure && box.isConnected) {
            statusEl.textContent = failure + ' ' + statusEl.textContent;
        }
    };

    startBtn.addEventListener('click', async () => {
        if (!mayStartCalibration(state)) return;
        if (!(await confirmDialog({ title: 'Calibrate the focus motor?', body: calibrationConfirmText(),
                                     confirmLabel: 'Calibrate' }))) return;
        // The status can change while the dialog is open.
        if (!mayStartCalibration(state)) return;
        act('Calibrate');
    });
    abortBtn.addEventListener('click', async () => {
        if (!mayAbortCalibration(state)) return;
        // Read the status again: the cached state can be 2 s old.
        busy = true;
        render('');
        stop();
        while (inFlight) {
            await new Promise(resolve => setTimeout(resolve, 100));
        }
        let stillRunning = false;
        try {
            stillRunning = mayAbortFromStatus(await calibrationAction(deviceNumber, 'CalibrationStatus'));
        } catch (e) {
            stillRunning = false;
        }
        if (!stillRunning) {
            busy = false;
            await refresh();
            return;
        }
        await act('AbortCalibration');
    });
    render('');
    refresh();
}

// The device whose Edit waits for the box, or null. Opening another place or
// another device's details takes the wish back (showTab(), pickDevice()).
let editAsked = null;

async function handleEditDeviceClick(key) {
    if (editAsked === key) {
        return;
    }
    editAsked = key;
    const { DeviceType: deviceType, DeviceNumber: deviceNumber } = deviceByKey(key);
    const button = detailsNode.querySelector('.btn-edit-device');
    // Not disabled: that would take the keyboard focus away.
    const showOpening = opening => {
        button.setAttribute('aria-disabled', String(opening));
        button.querySelector('span').textContent = opening ? 'Opening' : 'Edit';
    };
    showOpening(true);
    // Read the list again before opening the form: the last poll can be some
    // seconds old, and a form filled from old settings would silently save
    // them over a change made in another tab.
    const read = await loadDevices({ keepQuiet: true });
    showOpening(false);
    if (editAsked !== key) {
        return;
    }
    editAsked = null;
    if (!read) {
        showToast('The settings could not be read from this box' + (devicesError ? ': ' + devicesError : '.'), 'error');
        return;
    }
    // Look up by type and number: they are what names the device to the server.
    const device = currentDevices.find(d => d.DeviceType === deviceType && d.DeviceNumber === deviceNumber);
    if (!device) {
        showToast('That device is no longer on this box.', 'error');
        return;
    }
    await startEditDevice(device);
}

function handleDeleteDeviceClick(key) {
    const device = deviceByKey(key);
    deleteDevice(device.DeviceType, device.DeviceNumber);
}

function normalizeDeviceType(value) {
    if (!value) {
        return '';
    }
    return value.toString().trim().toLowerCase();
}

// Camera picker for a camera-attached thermal switch; the option model and its
// wording live in format.js (thermalCameraOptions / Selection / Hint). The select
// has no name, so it never reaches FormData; the submit reads read() instead.
function createThermalCameraPicker({ vendor, selectId, controls, isTakenBy }) {
    const select = document.getElementById(selectId);
    const hint = document.getElementById(selectId + '-hint');
    const refresh = document.getElementById(selectId + '-refresh');
    let cameras = [];
    let listError = '';
    let saved = null;
    let loaded = false;
    let loadSeq = 0;

    function taken() {
        const editing = document.getElementById('device-form')?.dataset.editing === 'true';
        const editedNumber = editing ? Number(document.getElementById('device-number')?.value) : null;
        return currentDevices
            .filter(d => extractVendor(d) === vendor && extractDeviceType(d) === 'switch')
            .filter(d => !(editing && Number(d.DeviceNumber) === editedNumber))
            .map(d => extractDeviceConfig(d) || {})
            .filter(c => isTakenBy(c));
    }

    function updateHint() {
        if (hint) {
            hint.textContent = thermalCameraHint(cameras, select.value, controls, listError, saved, taken());
        }
    }

    function render() {
        if (!select) {
            return;
        }
        const model = thermalCameraOptions(cameras, saved, controls, select.value, taken());
        select.replaceChildren(...model.options.map(o => {
            const option = document.createElement('option');
            option.value = o.value;
            option.textContent = o.label;
            option.disabled = o.disabled;
            return option;
        }));
        select.value = model.selected;
        updateHint();
    }

    async function load() {
        const seq = ++loadSeq;
        loaded = true;
        if (hint) {
            hint.textContent = 'Listing attached cameras...';
        }
        try {
            const response = await fetch(API_BASE + '/management/v1/thermalcameras?vendor=' +
                                         encodeURIComponent(vendor), { cache: 'no-store' });
            const data = await response.json();
            if (seq !== loadSeq) {
                return;
            }
            if (data.ErrorNumber && data.ErrorNumber !== 0) {
                cameras = null;
                listError = data.ErrorMessage || 'error ' + data.ErrorNumber;
            } else {
                cameras = Array.isArray(data.Value) ? data.Value : [];
                listError = '';
            }
        } catch (e) {
            if (seq !== loadSeq) {
                return;
            }
            cameras = null;
            listError = e.message;
        }
        render();
    }

    if (select) {
        select.addEventListener('change', updateHint);
    }
    if (refresh) {
        refresh.addEventListener('click', () => load());
    }

    return {
        // Called by the section toggler each time the picker is shown.
        ensureLoaded() {
            if (!loaded) {
                load();
            }
        },
        // The next show lists the cameras again (a new form, or another device).
        invalidate() {
            loaded = false;
        },
        // A new form (null) or the edited device's config. A listing already in
        // flight renders against it when it lands.
        reset(config) {
            saved = config ? { cameraIndex: config.cameraIndex, serialNumber: config.serialNumber,
                               cameraId: config.cameraId } : null;
            if (select) {
                select.value = '';
            }
            render();
        },
        // The binding to submit, or null with the select focused when no camera is
        // picked: the form always asks, it never guesses (a rig can carry several
        // heater cameras).
        read() {
            const selection = thermalCameraSelection(select ? select.value : '', cameras, saved);
            if (!selection && select) {
                select.focus();
            }
            return selection;
        },
        missingMessage: 'Choose the camera this ' + controls + ' is on.',
        field: select,
    };
}

const zwoDewHeaterPicker = createThermalCameraPicker({
    vendor: 'zwo', selectId: 'zwo-dewheater-camera', controls: 'dew heater',
    isTakenBy: c => (c.switchType || 'dewheater') === 'dewheater',
});
const touptekThermalPicker = createThermalCameraPicker({
    vendor: 'touptek', selectId: 'touptek-thermal-camera', controls: 'dew heater or fan',
    isTakenBy: c => c.switchType === 'thermal',
});
const playerOneThermalPicker = createThermalCameraPicker({
    vendor: 'playerone', selectId: 'playerone-switch-camera', controls: 'dew heater or fan',
    isTakenBy: () => true,
});

// Camera picker of the ZWO camera form (#1970); the option model and its wording
// live in format.js (zwoCameraOptions / Selection / Hint). The select has no name,
// so it never reaches FormData; the submit reads read() instead. The index and ID
// boxes show only for 'manual'.
function createZwoCameraPicker() {
    const select = document.getElementById('zwo-camera-picker');
    const hint = document.getElementById('zwo-camera-picker-hint');
    const refresh = document.getElementById('zwo-camera-picker-refresh');
    const manualFields = document.getElementById('zwo-camera-manual-fields');
    let cameras = [];
    let listError = '';
    let saved = null;
    let loaded = false;
    let loading = false;
    let loadSeq = 0;

    // Serials the other ZWO camera entries hold; an edited entry's own is not taken,
    // even after the edit changes its device number.
    function taken() {
        const form = document.getElementById('device-form');
        const editing = form?.dataset.editing === 'true';
        const editedNumber = editing
            ? Number(form.dataset.originalDeviceNumber ?? document.getElementById('device-number')?.value) : null;
        return currentDevices
            .filter(d => extractVendor(d) === 'zwo' && extractDeviceType(d) === 'camera')
            .filter(d => !(editing && Number(d.DeviceNumber) === editedNumber))
            .map(d => (extractDeviceConfig(d) || {}).serialNumber)
            .filter(serial => typeof serial === 'string' && serial !== '');
    }

    function update() {
        if (hint && select) {
            // Until the first listing lands, `cameras` is [] and would read as "none attached".
            hint.textContent = loading ? 'Listing attached cameras...'
                                       : zwoCameraHint(cameras, select.value, listError, saved);
        }
        if (manualFields && select) {
            manualFields.style.display = select.value === 'manual' ? 'block' : 'none';
        }
    }

    function render() {
        if (!select) {
            return;
        }
        const model = zwoCameraOptions(cameras, saved, select.value, taken());
        select.replaceChildren(...model.options.map(o => {
            const option = document.createElement('option');
            option.value = o.value;
            option.textContent = o.label;
            option.disabled = o.disabled;
            return option;
        }));
        select.value = model.selected;
        update();
    }

    async function load() {
        const seq = ++loadSeq;
        loaded = true;
        loading = true;
        update();
        try {
            const response = await fetch(API_BASE + '/management/v1/attachedcameras?vendor=zwo', { cache: 'no-store' });
            const data = await response.json();
            if (seq !== loadSeq) {
                return;
            }
            if (data.ErrorNumber && data.ErrorNumber !== 0) {
                cameras = null;
                listError = data.ErrorMessage || 'error ' + data.ErrorNumber;
            } else {
                cameras = Array.isArray(data.Value) ? data.Value : [];
                listError = '';
            }
        } catch (e) {
            if (seq !== loadSeq) {
                return;
            }
            cameras = null;
            listError = e.message;
        }
        loading = false;
        render();
    }

    if (select) {
        select.addEventListener('change', update);
    }
    if (refresh) {
        refresh.addEventListener('click', () => load());
    }

    return {
        ensureLoaded() {
            if (!loaded) {
                load();
            }
        },
        invalidate() {
            loaded = false;
        },
        // A new form (null) or the edited entry's config.
        reset(config) {
            saved = config ? { cameraIndex: config.cameraIndex, cameraId: config.cameraId,
                               serialNumber: config.serialNumber, cameraName: config.cameraName } : null;
            if (select) {
                select.value = '';
            }
            render();
        },
        // The binding to submit, or null with the select focused when nothing is picked.
        read() {
            const selection = zwoCameraSelection(select ? select.value : '', cameras, saved);
            if (!selection && select) {
                select.focus();
            }
            return selection;
        },
        missingMessage: 'Choose the camera this entry is for, or enter its index by hand.',
        field: select,
    };
}

const zwoCameraPicker = createZwoCameraPicker();

// Issue #3195: empties each Secret field's box and says in its placeholder whether the server holds a value; an
// empty box keeps the stored value.
function showSecretStates(states) {
    states.forEach(({ id, set }) => {
        const element = document.getElementById(id);
        if (element) {
            element.value = '';
            element.placeholder = set ? 'Set (leave empty to keep it)' : 'Not set';
            element.dataset.stored = String(Boolean(set));
        }
    });
}

// Counts the forms opened, so that the answer to a save, which can take as long
// as a slow Connect, knows whether the form it came from is still the one on the
// Add page. savingForm is the form being sent, or 0.
let openForm = 1;
let savingForm = 0;

// The form's button. Not disabled while it saves: that would take the keyboard focus away.
function drawSubmitButton() {
    const editing = document.getElementById('device-form').dataset.editing === 'true';
    const saving = savingForm === openForm;
    document.querySelector('#device-form button[type="submit"]').setAttribute('aria-disabled', String(saving));
    document.getElementById('device-submit-text').textContent = saving ? 'Saving' : editing ? 'Save changes' : 'Add device';
    document.getElementById('device-submit-icon').setAttribute('href', editing ? '#i-check' : '#i-plus');
}

// `name` is the edited device's name, for the page's title and its summary.
function setEditMode(isEditing, name = '') {
    const configureTitle = document.getElementById('configure-title');
    const quietButton = document.getElementById('form-quiet');
    const form = document.getElementById('device-form');
    if (configureTitle) {
        configureTitle.textContent = isEditing ? `Edit ${name || 'device'}` : 'Add a device';
    }
    if (quietButton) {
        quietButton.textContent = isEditing ? 'Cancel' : 'Start over';
    }
    // The Add page's own state (add_page.js): an edit opens with the type and
    // brand steps folded, and neither mode inherits a plugged-in device's name.
    pickedDevice = null;
    foldedSteps.clear();
    if (isEditing) {
        foldedSteps.add('step-type').add('step-brand');
    }
    if (form) {
        form.dataset.editing = isEditing ? 'true' : 'false';
        form.dataset.originalName = isEditing ? name : '';
        openForm += 1;
        drawSubmitButton();
        [zwoDewHeaterPicker, touptekThermalPicker, playerOneThermalPicker, zwoCameraPicker].forEach(p => {
            p.invalidate();
            p.reset(null);
        });
        if (!isEditing) {
            // A new device holds no secret: no box may keep a key, or the placeholder of an earlier edit.
            form.querySelectorAll('input[type="password"]').forEach(element => {
                element.value = '';
                element.placeholder = 'Not set';
                delete element.dataset.stored;
            });
            delete form.dataset.originalDeviceType;
            delete form.dataset.originalDeviceNumber;
            delete form.dataset.originalUniqueId;
            delete form.cameraEdit;
            const deviceNumberInput = document.getElementById('device-number');
            if (deviceNumberInput) {
                delete deviceNumberInput.dataset.userModified;
            }
            // Clear the manual-edit flag on every vendor index field so the next
            // fresh "Add Device" re-derives them instead of treating a prior
            // edit's value as user-pinned.
            indexFields.forEach(field => {
                const input = document.getElementById(field.fieldId);
                if (input) {
                    delete input.dataset.userModified;
                }
            });
            updateAutoNumbering();
        }
    }
}

// The serial and model name the server learned for a ZWO camera
// (#914). An edit removes the entry and adds it again, so the form resends
// them; only while the index and id are the ones the form loaded. A changed
// index or id points the entry at another body, which then learns its own.
function zwoCameraIdentityFields(formData) {
    const loadedIndex = String(document.getElementById('zwo-camera-loaded-index')?.value ?? '');
    const loadedId = String(document.getElementById('zwo-camera-loaded-id')?.value ?? '');
    const indexValue = String(formData.get('cameraIndex') ?? '');
    const idValue = String(formData.get('cameraId') ?? '');
    const fields = {};
    // Only an edit of that entry resends them; an add never inherits the
    // hidden values of a camera edited earlier.
    const form = document.getElementById('device-form');
    if (!form || form.dataset.editing !== 'true') {
        return fields;
    }
    if (loadedIndex === '' && loadedId === '') {
        return fields;
    }
    if (indexValue !== loadedIndex || idValue !== loadedId) {
        return fields;
    }
    const pairs = [
        ['serialNumber', 'zwoCameraSerial'],
        ['cameraName', 'zwoCameraName'],
    ];
    for (const [key, name] of pairs) {
        const value = formData.get(name);
        if (typeof value === 'string' && value !== '') {
            fields[key] = value;
        }
    }
    return fields;
}

function setFormValue(elementId, value) {
    const element = document.getElementById(elementId);
    if (!element) {
        return;
    }
    element.value = value !== undefined && value !== null ? value : '';
}

function updateApertureAreaFromDiameter(diameterId, areaId) {
    const diameterEl = document.getElementById(diameterId);
    const areaEl = document.getElementById(areaId);
    if (!diameterEl || !areaEl) {
        return;
    }

    const diameterMm = Number.parseFloat(diameterEl.value);
    if (!Number.isFinite(diameterMm) || diameterMm <= 0) {
        areaEl.value = '';
        return;
    }

    // Diameter is entered in mm; the derived area is shown in m^2, the unit
    // the Alpaca ApertureArea property reports.
    const radius = diameterMm / MM_PER_METER / 2;
    const area = Math.PI * radius * radius;
    areaEl.value = area.toFixed(6);
}

// Generic fill: gives each control its saved value (editAssignments() in
// catalog_schema.js). An absent value shows the markup default. Returns the
// Discriminators in descriptor order; the caller sends each a change event once
// everything is filled, so the per-vendor togglers show the saved branch.
function fillAssignments(assignments) {
    const discriminators = [];
    assignments.forEach(assignment => {
        const element = document.getElementById(assignment.id);
        if (!element) {
            return;
        }
        if (assignment.value === null) {
            restoreMarkupDefault(element);
        } else if (element.type === 'checkbox') {
            element.checked = assignment.value;
        } else {
            element.value = assignment.value;
        }
        if (assignment.discriminator) {
            discriminators.push(element);
        }
    });
    return discriminators;
}

async function startEditDevice(device) {
    // Open the Add a device page first, without resetting the form we are about to
    // populate, so a failed catalog load shows its message where the user is.
    showTab('configure', { preserveForm: true });
    const catalog = await ensureCatalog();
    if (!catalog) {
        return;
    }
    const config = device.Config || device.config || {};
    const vendor = device.Vendor || config.vendor || '';
    const deviceType = normalizeDeviceType(device.DeviceType || device.deviceType);

    setEditMode(true, deviceName(device));
    keepType = deviceType;
    updateDeviceTypeOptions();
    setFormValue('device-type', deviceType);
    setFormValue('device-number', device.DeviceNumber);
    keepVendor = vendor;
    setFormValue('vendor', vendor);
    updateVendorOptions();

    // The 'change' handler runs every vendor sub-section toggler
    // (updateZwoConfigFields / updateTouptekConfigFields /
    // updatePlayerOneConfigFields), so device-type-aware blocks like
    // playerone-filterwheel-fields are shown for edits through this
    // dispatch - no explicit toggler calls are needed here.
    document.getElementById('vendor').dispatchEvent(new Event('change'));

    // Every mapped, non-manual, writable field of this vendor and type takes its
    // saved value from the catalog descriptor. An absent Discriminator takes its
    // catalog default.
    const formFields = readFormFields();
    const descriptor = catalog.find(d => d.vendor === vendor && d.deviceType === deviceType);
    const cameraEdit = captureCameraEdit(deviceType, vendor, config, descriptor);
    // Another edit may have populated an inactive brand's controls. A later
    // vendor change must not import those selectors into this camera.
    if (cameraEdit) {
        fillAssignments(formFields.filter(field => field.deviceType === 'camera' && field.vendor !== vendor)
            .map(field => ({ id: field.id, value: null })));
    }
    const values = cameraEditValues(cameraEdit, config);
    const discriminators = fillAssignments(editAssignments(descriptor, values, formFields));

    // Issue #3195: a Secret field is never returned; its box is emptied and says whether a value is stored.
    showSecretStates(secretStates(descriptor, formFields, device.SecretsSet));

    // Hand-written residue: the fields marked data-config-fill="manual" (the
    // catalog cannot express them), the pickers, the port tables and the
    // filter-slot UIs. Optics are saved in metres and shown in millimetres.
    const apertureMm = opticsMetersToMm(config.apertureDiameter);
    const focalLengthMm = opticsMetersToMm(config.focalLength);
    if (vendor === 'ioptron') {
        setFormValue('aperture-diameter', apertureMm);
        setFormValue('focal-length', focalLengthMm);
        updateApertureAreaFromDiameter('aperture-diameter', 'aperture-area');
    } else if (vendor === 'synscan') {
        setFormValue('synscan-aperture-diameter', apertureMm);
        setFormValue('synscan-focal-length', focalLengthMm);
        updateApertureAreaFromDiameter('synscan-aperture-diameter', 'synscan-aperture-area');
    } else if (vendor === 'skywatcher') {
        setFormValue('skywatcher-aperture-diameter', apertureMm);
        setFormValue('skywatcher-focal-length', focalLengthMm);
        updateApertureAreaFromDiameter('skywatcher-aperture-diameter', 'skywatcher-aperture-area');
    } else if (vendor === 'onstep') {
        setFormValue('onstep-aperture-diameter', apertureMm);
        setFormValue('onstep-focal-length', focalLengthMm);
        updateApertureAreaFromDiameter('onstep-aperture-diameter', 'onstep-aperture-area');
    } else if (vendor === 'rainbowastro') {
        setFormValue('rainbowastro-aperture-diameter', apertureMm);
        setFormValue('rainbowastro-focal-length', focalLengthMm);
        updateApertureAreaFromDiameter('rainbowastro-aperture-diameter', 'rainbowastro-aperture-area');
    } else if (vendor === 'celestron' && deviceType === 'telescope') {
        setFormValue('celestron-aperture-diameter', apertureMm);
        setFormValue('celestron-focal-length', focalLengthMm);
    } else if (vendor === 'bisque') {
        setFormValue('bisque-aperture-diameter', apertureMm);
        setFormValue('bisque-focal-length', focalLengthMm);
    } else if (vendor === 'zwo' && deviceType === 'telescope') {
        setFormValue('zwo-mount-aperture-diameter', apertureMm);
        setFormValue('zwo-mount-focal-length', focalLengthMm);
        updateApertureAreaFromDiameter('zwo-mount-aperture-diameter', 'zwo-mount-aperture-area');
    }
    setFormValue('celestron-alignment-mode', normalizeAlignmentMode(config.alignmentMode));
    setFormValue('synscan-alignment-mode', normalizeAlignmentMode(config.alignmentMode));
    // A direct CGX mount (cgx-aux) is USB or SkyPortal WiFi, never auto-detected.
    const celestronConnection = document.getElementById('celestron-connection-type');
    if (celestronConnection && vendor === 'celestron' && deviceType === 'telescope') {
        celestronConnection.value = config.protocol === 'cgx-aux' ? cgxConnectionType(config.connectionType) : (config.connectionType || 'auto');
        discriminators.unshift(celestronConnection);
    }
    // learnSiteFromClient is a key the router keeps for every device; absent means on.
    const skywatcherLearnSite = document.getElementById('skywatcher-learn-site-from-client');
    if (skywatcherLearnSite) {
        skywatcherLearnSite.checked = config.learnSiteFromClient !== false;
    }
    const zwoMountLearnSite = document.getElementById('zwo-mount-learn-site-from-client');
    if (zwoMountLearnSite) {
        zwoMountLearnSite.checked = config.learnSiteFromClient !== false;
    }
    if (vendor === 'ioptron' && deviceType === 'switch' && Array.isArray(config.ports)) {
        // positional: index 1 = DC1, index 2 = DC2
        [1, 2].forEach(i => {
            const pwmCheckbox = document.getElementById('ioptron-port-pwm-' + i);
            if (pwmCheckbox && config.ports[i]) {
                pwmCheckbox.checked = config.ports[i].pwm === true;
            }
        });
    }
    if (vendor === 'touptek' && deviceType === 'switch') {
        if ((config.switchType || 'stellavita') === 'thermal') {
            touptekThermalPicker.reset(config);
        }
        if (Array.isArray(config.ports)) {
            // positional: index 0 = Port 1 .. 3 = Port 4
            [0, 1, 2, 3].forEach(i => {
                const pwmCheckbox = document.getElementById('touptek-port-pwm-' + i);
                if (pwmCheckbox && config.ports[i]) {
                    pwmCheckbox.checked = config.ports[i].pwm === true;
                }
            });
        }
    }
    if (vendor === 'playerone' && deviceType === 'switch') {
        playerOneThermalPicker.reset(config);
    }
    if (vendor === 'zwo' && deviceType === 'switch' && (config.switchType || 'dewheater') === 'dewheater') {
        zwoDewHeaterPicker.reset(config);
    }
    // #914: the picker and hidden fields use the same trusted snapshot.
    const zwo = cameraEdit?.original.vendor === 'zwo';
    const saved = zwo && !cameraEdit.original.damagedSerial ? config : null;
    if (cameraEdit) zwoCameraPicker.reset(saved);
    setFormValue('zwo-camera-serial', saved?.serialNumber ?? '');
    setFormValue('zwo-camera-name', saved?.cameraName ?? '');
    setFormValue('zwo-camera-loaded-index', saved?.cameraIndex ?? '');
    setFormValue('zwo-camera-loaded-id', saved?.cameraId ?? '');

    // Populate the ASIAIR Pro Switch per-port table from the saved config.
    // When the saved device omits ports/gpioChip/pwmFrequencyHz (one-click
    // default flow), the HTML's pre-filled defaults remain in place.
    // gpioChip is not loaded: the read-only field holds the one chip the
    // server accepts, so a saved config naming another chip is corrected on
    // save instead of being refused with a field the user cannot edit.
    if (vendor === 'zwo' &&
        (config.switchType === 'asiair' || config.switchType === 'asiair-plus-picm4')) {
        if (Array.isArray(config.ports)) {
            for (let i = 0; i < 4; i += 1) {
                const port = config.ports[i];
                if (!port) continue;
                if (port.name !== undefined && port.name !== null) {
                    setFormValue('asiair-port-name-' + i, port.name);
                }
                // A saved line the select does not offer would blank it, and
                // the submit skips a blank port; keep the row's default.
                const gpioSelect = document.getElementById('asiair-port-gpio-' + i);
                if (gpioSelect && port.gpio !== undefined && port.gpio !== null) {
                    gpioSelect.value = String(port.gpio);
                    if (gpioSelect.selectedIndex === -1) {
                        gpioSelect.value = gpioSelect.querySelector('option[selected]').value;
                    }
                }
                const pwmCheckbox = document.getElementById('asiair-port-pwm-' + i);
                if (pwmCheckbox) {
                    pwmCheckbox.checked = port.pwm === true;
                }
            }
        }
    }
    // Populate the ASIAIR Plus (RK3568) per-port table from the saved config.
    // The kernel module fixes the per-port hardware mapping, so only the
    // channel names and per-port PWM flags are configurable here. devicePath
    // is not loaded, for the same reason as gpioChip above. pwmFrequencyHz is
    // auto-managed by the wrapper and not shown.
    if (vendor === 'zwo' && config.switchType === 'asiair-plus-rk3568') {
        if (Array.isArray(config.ports)) {
            for (let i = 0; i < 4; i += 1) {
                const port = config.ports[i];
                if (!port) continue;
                if (port.name !== undefined && port.name !== null) {
                    setFormValue('asiair-plus-port-name-' + i, port.name);
                }
                const pwmCheckbox = document.getElementById('asiair-plus-port-pwm-' + i);
                if (pwmCheckbox) {
                    pwmCheckbox.checked = port.pwm === true;
                }
            }
        }
    }

    // Each Discriminator change shows its branch, outer branch last (descriptor order).
    discriminators.forEach(element => element.dispatchEvent(new Event('change')));
    // The filter-name textareas were filled above; rebuild each slot list from its text.
    [[ioptronFilterwheelSlotUI, 'ioptron', 'filterwheel'], [qhyFilterwheelSlotUI, 'qhy', 'filterwheel'],
        [touptekFilterwheelSlotUI, 'touptek', 'filterwheel'], [playerOneFilterwheelSlotUI, 'playerone', 'filterwheel'],
        [wandererFilterwheelSlotUI, 'wandererastro', 'filterwheel'], [zwoFilterwheelSlotUI, 'zwo', 'filterwheel']
    ].forEach(([slotUI, slotVendor, slotType]) => {
        if (vendor === slotVendor && deviceType === slotType) {
            slotUI.syncSlotsFromTextarea();
        }
    });
    updateFieldApplicability();

    const messageDiv = document.getElementById('form-message');
    if (messageDiv) {
        messageDiv.style.display = 'none';
    }

    const form = document.getElementById('device-form');
    if (form) {
        form.dataset.originalDeviceType = deviceType;
        form.dataset.originalDeviceNumber = String(device.DeviceNumber);
        form.cameraEdit = cameraEdit;
        // Decision 0018: an edit removes the entry and adds it again, so it sends
        // the device's stored ID back to keep its UniqueID (and a rotator's offset).
        form.dataset.originalUniqueId = typeof config.uniqueId === 'string' ? config.uniqueId : '';
    }
    syncAddPage();
}

// Light poll of the Devices listing: hands every answer to showDevices(), which
// updates the page in place. It runs on every page of the menu while the tab
// is visible, because it also drives the menu's state line and the stale-data
// banner (issue #1764 item 5): a refused, timed-out, non-OK or malformed answer
// shows the banner, turns the words beside each shape into "Was connected", and
// backs off the next poll (linkStatus() in format.js). A hidden page does not
// poll.
let deviceStatusPollTimer = null;
let deviceStatusPollInFlight = false;
let deviceStatusFailures = 0;
// What the last failed poll threw.
let deviceStatusError = null;
let deviceStatusLastGoodAt = null;
// Counts the loads, so a poll that a load overtook does not bring back the old list.
let deviceListVersion = 0;

function scheduleDeviceStatusPoll(delayMs) {
    if (deviceStatusPollTimer !== null) clearTimeout(deviceStatusPollTimer);
    deviceStatusPollTimer = setTimeout(pollDeviceStatus, delayMs);
}

// The banner text carries the age of the last good data, so it is redrawn
// every second while it shows, not only on a poll.
function renderLinkBanner() {
    const banner = document.getElementById('link-banner');
    if (!banner) return;
    const link = linkStatus(deviceStatusFailures, deviceStatusLastGoodAt, Date.now(),
                            deviceStatusFailures > 0 && boxAnswered(deviceStatusError));
    if (banner.textContent !== link.text) banner.textContent = link.text;
    banner.hidden = !link.banner;
}

// Called after any good answer from the bridge, so the age counts from it.
function noteBridgeAnswered() {
    deviceStatusFailures = 0;
    deviceStatusLastGoodAt = Date.now();
    renderLinkBanner();
}

// One status listing, refused after STATUS_POLL_TIMEOUT_MS so a hung request
// counts as a failure and never holds the in-flight guard. Resolves to the
// device rows, or throws.
async function fetchDeviceStatusRows() {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), STATUS_POLL_TIMEOUT_MS);
    try {
        const response = await fetch(API_BASE + '/management/v1/configureddevices?ts=' + Date.now(),
                                     { cache: 'no-store', signal: controller.signal });
        if (!response.ok) throw new Error('HTTP ' + response.status);
        const data = await response.json();
        if (data.ErrorNumber !== 0) throw new Error(data.ErrorMessage || 'error ' + data.ErrorNumber);
        if (!Array.isArray(data.Value)) throw new Error('the answer holds no list');
        return data.Value;
    } finally {
        clearTimeout(timer);
    }
}

// The failed-devices listing gets the same deadline. It answers when aborted,
// so a hung second request cannot hold this poll, and with it every later one,
// after the first listing already answered.
async function fetchFailedDevicesWithin(timeoutMs) {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), timeoutMs);
    try {
        return await fetchFailedDevices(controller.signal);
    } finally {
        clearTimeout(timer);
    }
}

async function pollDeviceStatus() {
    deviceStatusPollTimer = null;
    if (document.hidden) {
        scheduleDeviceStatusPoll(STATUS_POLL_MS);
        return;
    }
    // A listing can stall behind a driver mutex during a connect; never queue a second request.
    if (deviceStatusPollInFlight) return;
    deviceStatusPollInFlight = true;
    const version = deviceListVersion;
    let devices = null;
    try {
        const rows = await fetchDeviceStatusRows();
        noteBridgeAnswered();
        devices = rows.concat(await fetchFailedDevicesWithin(STATUS_POLL_TIMEOUT_MS));
    } catch (e) {
        if (version === deviceListVersion) {
            deviceStatusFailures += 1;
            deviceStatusError = e;
            renderLinkBanner();
        }
    } finally {
        deviceStatusPollInFlight = false;
        scheduleDeviceStatusPoll(linkStatus(deviceStatusFailures, deviceStatusLastGoodAt, Date.now()).nextDelayMs);
    }
    if (version !== deviceListVersion) {
        return;
    }
    if (devices === null) {
        showDevicesLost(deviceStatusError);
    } else {
        showDevices(devices);
    }
}

let deviceStatusPollStarted = false;

function startDeviceStatusPoll() {
    if (deviceStatusPollStarted) return;
    deviceStatusPollStarted = true;
    scheduleDeviceStatusPoll(STATUS_POLL_MS);
    setInterval(renderLinkBanner, 1000);
}

function showDeviceChange(message, value) {
    const warning = configureWarning(value);
    showToast(warning ? message + ' ' + warning : message, warning ? 'warning' : '');
}

// Delete device
async function deleteDevice(deviceType, deviceNumber) {
    const normalizedType = normalizeDeviceType(deviceType);
    if (!normalizedType) {
        showToast('Error deleting device: Invalid device type', 'error');
        return;
    }

    const device = currentDevices.find(d => normalizeDeviceType(d.DeviceType) === normalizedType && d.DeviceNumber === deviceNumber);
    const kind = deviceTypeInfo(deviceType).name + ' ' + deviceNumber;
    if (!(await confirmDialog({ title: `Delete ${device ? deviceName(device) : kind}?`,
                                 body: `${kind}: its saved settings are removed, and apps lose it until you add it again.`,
                                 confirmLabel: 'Delete', danger: true }))) {
        return;
    }

    try {
        const response = await fetch(API_BASE + '/management/v1/removedevice', {
            method: 'POST',
            headers: {
                'Content-Type': 'application/json',
            },
            body: JSON.stringify({
                deviceType: normalizedType,
                deviceNumber: deviceNumber
            })
        });

        const result = await response.json();
        
        if (result.ErrorNumber === 0) {
            showDeviceChange('Device deleted.', result.Value);
            loadDevices();
        } else {
            showToast('Error deleting device: ' + result.ErrorMessage, 'error');
        }
    } catch (error) {
        showToast('Error deleting device: ' + error.message, 'error');
    }
}

// ---- This box page ----

// What the page knows of this box. undefined: not answered yet; null: the
// request failed. renderBoxState() turns it into the headline, the strip and
// the menu's clock line.
const boxState = { desc: undefined, update: undefined, wifi: undefined };
// The parts whose last read got no answer at all (fetch() then throws a
// TypeError). An error that the box did answer is not asked for again: a host
// without a system bus gives the same one every time.
const unansweredParts = new Set();

function setBoxState(part, value, error) {
    boxState[part] = value;
    if (error instanceof TypeError) {
        unansweredParts.add(part);
    } else {
        unansweredParts.delete(part);
    }
    renderBoxState();
}

function renderBoxState() {
    const show = (id, state) => {
        document.getElementById(id).textContent = state.text;
        document.getElementById(id + '-shape').className = 'status-dot status-' + state.shape;
    };
    // While the box does not answer, what it said before counts for nothing here.
    const { desc, update, wifi } = devicesPhase === 'lost' ? { desc: null, update: null, wifi: null } : boxState;
    const words = [undefined, wifi === undefined ? undefined : boxWifiHeadline(wifi), undefined];
    if (update !== undefined) {
        const state = update ? boxUpdateState(update, Date.now() + (serverClockOffsetMs || 0))
            : { shape: 'idle', text: 'Update state unknown', headline: '' };
        show('update-summary', state);
        words[0] = state.headline;
    }
    if (desc !== undefined) {
        // A box that no longer answers has a clock that nobody can vouch for.
        const state = boxClockState(desc, desc && serverClockOffsetMs, serverClockErrorText);
        show('server-clock-state', state);
        words[2] = state.headline;
    }
    document.getElementById('server-title').textContent = boxHeadline(words, !!desc);

    // The menu says it on every page: a mount points by this clock.
    const drift = clockDriftText(serverClockOffsetMs);
    document.getElementById('rig-clock').hidden = !serverClockErrorText && !drift;
    document.getElementById('rig-clock-text').textContent = serverClockErrorText ? 'This box has no valid time' : 'Box clock ' + drift;
}

// The box was away and has answered the status poll. An open This box page is
// read again: joining a network or switching the hotspot, which it offers, drops
// the link in normal use. Every page shows the rig's name and version.
function boxAnswersAgain() {
    renderBoxState();
    if (boxPageOpen || boxState.desc === null) {
        refreshServerInfo();
    }
}

// Load server info
async function loadServerInfo() {
    const errorLine = document.getElementById('server-info-error');
    try {
        const response = await fetch(API_BASE + '/management/v1/description');
        if (!response.ok) {
            throw new Error(`HTTP error! status: ${response.status}`);
        }
        const data = await response.json().catch(() => {
            throw new Error('Invalid JSON response from server');
        });
        if (data.ErrorNumber !== 0) {
            throw new Error(data.ErrorMessage || 'Unknown error');
        }
        renderServerInfo(parseResponseValue(data.Value) || {});
        errorLine.hidden = true;
    } catch (error) {
        console.error('Error loading server info:', error);
        setBoxState('desc', null, error);
        errorLine.textContent = 'Could not read the settings of this box: ' + error.message;
        errorLine.hidden = false;
    }
}

function renderServerInfo(desc) {
    const version = resolveDescriptionValue(desc, ['ManufacturerVersion', 'manufacturerVersion', 'Version', 'version']) || '';
    // open-astro#354: adopt the host zone for the clock. A missing field
    // (older server) or '' keeps the browser-zone rendering.
    serverTimeZone = String(resolveDescriptionValue(desc, ['TimeZone']) || '');
    updateServerClock();
    setBoxState('desc', desc);

    document.getElementById('header-version').textContent = version ? 'v' + version : '';
    document.getElementById('box-version').textContent = version || 'Unknown';
    const profileName = resolveDescriptionValue(desc, ['ProfileName', 'profileName', 'profile_name']) || '';
    updateHeaderProfileName(profileName);
    updateHeaderBuildBadge();

    fillSetting('server-profile-input', profileName);
    fillSetting('server-location-input', resolveDescriptionValue(desc, ['Location', 'location']) || '');
    renderAdvancedSettings(desc);
}

// Puts the box's value in a settings field, unless the user has typed in it
// since the last one: a reload must never wipe an edit that is not saved yet.
function fillSetting(id, value) {
    const input = document.getElementById(id);
    const edited = input.value !== (input.dataset.saved || '');
    input.dataset.saved = value;
    if (!edited) {
        input.value = value;
    }
    syncSaveButton(input);
}

// A Save button is on only while its field differs from what the box holds.
function syncSaveButton(input) {
    document.getElementById(input.dataset.save).disabled = input.value === (input.dataset.saved || '');
}

// The settings an older server may not report, each shown only when it does.
// The markup is built once for a set of settings; a reload then only fills it.
function renderAdvancedSettings(desc) {
    const box = document.getElementById('advanced-settings');
    const syncFromClients = resolveDescriptionValue(desc, ['SyncSystemClockFromClients']);
    const hostCheck = hostCheckSettings(desc);
    const discoveryPort = discoveryPortSetting(desc);
    const shown = [hostCheck !== null, typeof syncFromClients === 'boolean', discoveryPort !== null].join();
    if (box.dataset.shown !== shown) {
        box.dataset.shown = shown;
        box.innerHTML = `
            ${hostCheck ? `
            <div class="box-setting">
                <div class="box-setting-head">
                    <strong id="server-host-check-label">Restrict host names</strong>
                    <button class="info-btn" type="button" aria-label="About host names" data-info-title="Restrict host names" data-info-text="On: this box answers only when it is opened by an allowed name (the Host header of the request), so a web page on the internet cannot reach it through a rebound DNS name. Off: any name is served.">i</button>
                    <label class="oa-switch"><input id="server-host-check-toggle" type="checkbox" aria-labelledby="server-host-check-label" aria-describedby="server-host-check-note"><span class="oa-slider"></span></label>
                </div>
                <span id="server-host-check-note" class="info-note">${escapeHtml(HOST_CHECK_LOCKOUT_NOTE)}</span>
            </div>` : ''}
            ${typeof syncFromClients === 'boolean' ? `
            <div class="box-setting">
                <div class="box-setting-head">
                    <strong id="server-sync-clock-label">Clock from an app</strong>
                    <button class="info-btn" type="button" aria-label="About the clock from an app" data-info-title="Clock from an app" data-info-text="Used only when this box has no internet time (NTP). The time an app sends when it connects a mount (Telescope.UTCDate; NINA, SkySafari and PHD2 all send it) then sets the clock of this box. It never overrides NTP, chrony or GPS time.">i</button>
                    <label class="oa-switch"><input id="server-sync-clock-toggle" type="checkbox" aria-labelledby="server-sync-clock-label" aria-describedby="server-sync-clock-note"><span class="oa-slider"></span></label>
                </div>
                <span id="server-sync-clock-note" class="info-note">With no internet, an app that connects a mount sets the time.</span>
            </div>` : ''}
            ${hostCheck ? `
            <div class="box-field">
                <label for="server-allowed-hosts-input">Allowed host names</label>
                <div class="box-with-button">
                    <input id="server-allowed-hosts-input" type="text" autocomplete="off" aria-describedby="server-allowed-hosts-note" data-save="server-allowed-hosts-save">
                    <button id="server-allowed-hosts-save" class="btn" type="button" aria-label="Save allowed host names" disabled>Save</button>
                </div>
                <span id="server-allowed-hosts-note" class="info-note">For example: .lan, astropi.home. Separate names with commas. A leading dot allows a domain and every name under it. Always allowed: ${escapeHtml(HOST_CHECK_ALWAYS_ALLOWED)}.</span>
            </div>` : ''}
            ${discoveryPort !== null ? `
            <div class="box-field">
                <label for="server-discovery-port-input">Discovery port</label>
                <div class="box-with-button">
                    <input id="server-discovery-port-input" type="number" min="1" max="65535" step="1" autocomplete="off" aria-describedby="server-discovery-port-note" data-save="server-discovery-port-save">
                    <button id="server-discovery-port-save" class="btn" type="button" aria-label="Save discovery port" disabled>Save</button>
                </div>
                <span id="server-discovery-port-note" class="info-note">The UDP port where apps look for this box (default 32227). A change takes effect after a restart.</span>
            </div>` : ''}
        `;
        const listen = (id, type, action) => document.getElementById(id)?.addEventListener(type, action);
        listen('server-sync-clock-toggle', 'change', event => updateSyncClockFromClients(event.target.checked));
        listen('server-host-check-toggle', 'change', event => saveHostCheckSettings({HostCheckEnabled: event.target.checked}));
        listen('server-allowed-hosts-save', 'click', () =>
            saveHostCheckSettings({AllowedHosts: document.getElementById('server-allowed-hosts-input').value}));
        listen('server-discovery-port-save', 'click', () =>
            saveDiscoveryPortSetting(document.getElementById('server-discovery-port-input').value));
    }
    if (typeof syncFromClients === 'boolean') {
        document.getElementById('server-sync-clock-toggle').checked = syncFromClients;
    }
    if (hostCheck) {
        document.getElementById('server-host-check-toggle').checked = hostCheck.enabled;
        fillSetting('server-allowed-hosts-input', hostCheck.hosts);
    }
    if (discoveryPort !== null) {
        fillSetting('server-discovery-port-input', String(discoveryPort));
    }
}

// The settings fields of the page: typing turns Save on, Enter presses it.
function initSettingFields() {
    document.getElementById('box-address').textContent = window.location.host;
    const page = document.getElementById('server-tab');
    page.addEventListener('input', event => {
        if (event.target.dataset.save) {
            syncSaveButton(event.target);
        }
    });
    page.addEventListener('keydown', event => {
        if (event.key === 'Enter' && event.target.dataset.save) {
            event.preventDefault();
            document.getElementById(event.target.dataset.save).click();
        }
    });
    document.getElementById('server-profile-save').addEventListener('click', updateServerProfileName);
    document.getElementById('server-location-save').addEventListener('click', updateServerLocation);
}

// Re-read only the clock's source after something changed the clock.
async function refreshClockRow() {
    try {
        const response = await fetch(API_BASE + '/management/v1/description');
        const data = await response.json();
        if (data.ErrorNumber === 0) {
            setBoxState('desc', parseResponseValue(data.Value) || {});
        }
    } catch (e) {
        // leave the words as they were; the next full refresh corrects them
    }
}

function resolveDescriptionValue(desc, keys) {
    if (!desc || typeof desc !== 'object') {
        return '';
    }
    for (const key of keys) {
        if (Object.prototype.hasOwnProperty.call(desc, key)) {
            return desc[key];
        }
    }
    return '';
}

// The line under the settings that were saved: the rig's name and location, or Advanced.
function setServerInfoStatus(message, isError = false, id = 'server-info-status') {
    const status = document.getElementById(id);
    status.textContent = message;
    status.classList.toggle('error', isError);
}

const setAdvancedStatus = (message, isError) => setServerInfoStatus(message, isError, 'advanced-status');

// One settings PUT: the error text ('' when it saved) and the settings the
// server then holds. It refuses a change that would lock this browser out with
// HTTP 400 and the reason, so the body is read before the status.
async function putDescription(values) {
    try {
        const response = await fetch(API_BASE + '/management/v1/description', {
            method: 'PUT',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify(values)
        });
        const data = await response.json().catch(() => null);
        const error = settingsSaveError(response.status, data);
        return { error, desc: error ? null : parseResponseValue(data.Value) || {} };
    } catch (e) {
        return { error: e.message, desc: null };
    }
}

// Saves one text field of the description (`key`) and shows what the server
// kept. Returns that value, or null when it was not saved.
async function saveDescriptionText(inputId, key, what) {
    const input = document.getElementById(inputId);
    const typed = input.value;
    setServerInfoStatus(`Saving the ${what}...`);
    const { error, desc } = await putDescription({ [key]: typed });
    if (error) {
        setServerInfoStatus(`Failed to save the ${what}: ${error}`, true);
        return null;
    }
    const kept = typeof desc[key] === 'string' ? desc[key] : typed;
    input.dataset.saved = typed;
    fillSetting(inputId, kept);
    setServerInfoStatus(`Saved the ${what}.`);
    return kept;
}

async function updateServerLocation() {
    await saveDescriptionText('server-location-input', 'Location', 'location');
}

async function updateServerProfileName() {
    const name = await saveDescriptionText('server-profile-input', 'ProfileName', 'rig name');
    if (name !== null) {
        updateHeaderProfileName(name);
    }
}

// The rig's name in the menu and on the This box page.
function updateHeaderProfileName(profileName) {
    document.getElementById('header-profile').textContent = profileName || '';
    document.getElementById('box-rig-name').textContent = profileName || 'This box';
}

// Shows a badge next to the version number when this build isn't coming from
// a release tag -- e.g. a PR branch or a PR head checked out for local
// testing -- so it can't be mistaken for an official release. kVersion
// (VERSION file) stays the same on every branch; GitBranch/GitCommit come
// from the actual checkout. buildBadgeLabel() (format.js) holds the rule and
// is unit-tested; everything here is DOM wiring.
let _buildBadgeChecked = false;
async function updateHeaderBuildBadge() {
    if (_buildBadgeChecked) return;
    const badge = document.getElementById('header-build-badge');
    if (!badge) return;
    try {
        const response = await fetch(API_BASE + '/management/v1/buildinfo');
        // Any COMPLETE HTTP answer settles it, including a 404 from a server
        // too old to have the endpoint -- re-asking every poll would buy
        // nothing. Anything that THROWS (server restarting mid-load, link
        // dropped, a body that ends mid-JSON) is the transient case and must
        // leave the flag clear so the next loadServerInfo() retries. The
        // latch therefore sits after the parse, not before it: setting it
        // first meant a truncated body hid the badge for the life of the
        // page, which is the one outcome this feature exists to prevent.
        if (!response.ok) {
            _buildBadgeChecked = true;
            return;
        }
        const data = await response.json();
        _buildBadgeChecked = true;
        if (data.ErrorNumber !== 0) return;
        const view = buildBadgeLabel(parseResponseValue(data.Value) || {});
        if (!view) {
            badge.hidden = true;
            return;
        }
        badge.textContent = view.label;
        badge.title = view.title;
        if (view.href) {
            badge.href = view.href;
        } else {
            badge.removeAttribute('href');
        }
        badge.hidden = false;
    } catch (e) {
        console.error('Error loading build info:', e);
    }
}

// open-astro#289: persist the client-clock policy through the description PUT.
async function updateSyncClockFromClients(enabled) {
    setAdvancedStatus('Saving...');
    const { error } = await putDescription({SyncSystemClockFromClients: !!enabled});
    if (error) {
        setAdvancedStatus('Clock from an app not saved: ' + error, true);
        loadServerInfo();
        return;
    }
    setAdvancedStatus(enabled ? 'Apps may set the clock when there is no internet time.' : 'Apps will not touch the clock.');
    refreshClockRow();
}

// open-astro#392: save the Host check toggle or list. The settings reload
// either way, to show what the server holds; a refused list stays in its field
// so it can be corrected (fillSetting()).
async function saveHostCheckSettings(values) {
    setAdvancedStatus('Saving host names...');
    const { error } = await putDescription(values);
    if (!error && typeof values.AllowedHosts === 'string') {
        document.getElementById('server-allowed-hosts-input').dataset.saved = values.AllowedHosts;
    }
    await loadServerInfo();
    setAdvancedStatus(error ? 'Host names not saved: ' + error : 'Host names saved.', !!error);
    if (error) {
        document.getElementById('advanced-status').scrollIntoView({block: 'nearest'});
    }
}

// #1509: save the discovery port. The server validates 1-65535 and answers 400
// with the reason; the responder binds the new port at the next restart.
async function saveDiscoveryPortSetting(text) {
    setAdvancedStatus('Saving the discovery port...');
    const { error } = await putDescription({DiscoveryPort: String(text).trim()});
    if (!error) {
        document.getElementById('server-discovery-port-input').dataset.saved = text;
    }
    await loadServerInfo();
    setAdvancedStatus(error ? 'Discovery port not saved: ' + error : 'Discovery port saved. It takes effect after a restart.', !!error);
}

// Reads every part of This box again: at page start, each time noticeBoxPage()
// says so, and when the box answers again. Returns the loads.
function refreshServerInfo() {
    return [loadServerInfo(), loadLogSettings(), loadLogFiles(), updateRefresh(), wifiRefresh({ scan: false }),
            remoteRefresh()];
}

// The networks and the log files are drawn new after each read. These two put
// the keyboard focus back on the button with the same words.
function focusedButton(list) {
    return list.contains(document.activeElement) ? document.activeElement.getAttribute('aria-label') : null;
}

function focusButton(list, label) {
    if (label) {
        [...list.querySelectorAll('button')].find(button => button.getAttribute('aria-label') === label)
            ?.focus({ preventScroll: true });
    }
}

// The parts of This box arrive one after another, and each one pushes the
// sections under it down. Puts the section of the address (#logs) back in view
// after each load, until the user scrolls, types or presses something.
function keepSectionInView(loads) {
    const { section } = menuView(window.location.hash) || {};
    if (!section) {
        return;
    }
    const watch = new AbortController();
    for (const type of ['wheel', 'touchstart', 'pointerdown', 'keydown', 'hashchange']) {
        window.addEventListener(type, () => watch.abort(), { signal: watch.signal, passive: true });
    }
    for (const load of loads) {
        load.finally(() => {
            if (!watch.signal.aborted) {
                document.getElementById(section).scrollIntoView();
            }
        });
    }
    Promise.allSettled(loads).then(() => watch.abort());
}

// Runs after each click and address change: when This box has just been opened,
// or a menu link to it is pressed while it is open, it is read again, so its
// state is never from an earlier visit.
let boxPageOpen = false;

function noticeBoxPage(event) {
    const open = document.getElementById('server-tab').classList.contains('active');
    // initTabs() has taken the click on a menu link; one that opens a new tab stays with the browser.
    const asked = event.type === 'click' && event.defaultPrevented && event.target.closest('a[data-view]');
    if (open && (!boxPageOpen || asked)) {
        keepSectionInView(refreshServerInfo());
    }
    boxPageOpen = open;
}

// ---------------------------------------------------------------------------
// Remote access with Tailscale (docs/remote-access.md)
// ---------------------------------------------------------------------------

let remoteStatus = null;
let remotePollTimer = null;

async function remoteApi(sub, method) {
    const response = await fetch(API_BASE + '/management/v1/tailscale/' + sub, { method: method || 'GET' });
    const result = await response.json();
    // `refused`: the box has answered, so the connection is still there.
    if (result.ErrorNumber !== 0) throw Object.assign(new Error(result.ErrorMessage || 'unknown error'), { refused: true });
    return result.Value;
}

function remoteMessage(text, isError) {
    const el = document.getElementById('remote-message');
    el.textContent = text;
    el.classList.toggle('error', !!isError);
}

// One path for the dark squares, with the white edge that a camera needs.
function drawQrCode(svg, text) {
    const rows = qrMatrix(text);
    svg.toggleAttribute('hidden', !rows);
    if (!rows) return;
    const size = rows.length + 8;
    svg.setAttribute('viewBox', '0 0 ' + size + ' ' + size);
    const path = document.createElementNS('http://www.w3.org/2000/svg', 'path');
    path.setAttribute('d', rows.flatMap((row, y) => row.map((on, x) => (on ? `M${x + 4} ${y + 4}h1v1h-1z` : ''))).join(''));
    svg.replaceChildren(path);
}

function remoteRender(status) {
    const view = remoteAccessView(status);
    const shownLink = remoteStatus && remoteStatus.LoginUrl;
    remoteStatus = status;
    document.getElementById('remote-line').textContent = view.line;
    document.getElementById('remote-error').textContent = view.error;
    document.getElementById('remote-hint').textContent = view.hint;
    document.getElementById('remote-key-help').hidden = !(view.details && status.KeyExpiresAt);

    document.getElementById('remote-login').hidden = !view.login;
    if (view.login && status.LoginUrl !== shownLink) {
        document.getElementById('remote-login-link').href = status.LoginUrl;
        drawQrCode(document.getElementById('remote-login-code'), status.LoginUrl);
    }

    const details = document.getElementById('remote-details');
    details.hidden = !view.details;
    const port = window.location.port ? ':' + window.location.port : '';
    const rows = view.details
        ? [['Address', status.DnsName ? 'http://' + status.DnsName + port : ''], ['IP address', (status.Addresses || [])[0]]]
        : [];
    details.replaceChildren(...rows.filter(row => row[1]).flatMap(([name, value]) => {
        const dt = document.createElement('dt');
        const dd = document.createElement('dd');
        dt.textContent = name;
        dd.textContent = value;
        return [dt, dd];
    }));

    // Drawn new only when they change, so a poll does not take the focus off one.
    const buttons = document.getElementById('remote-buttons');
    const wanted = JSON.stringify(view.buttons);
    if (buttons.dataset.shown !== wanted) {
        buttons.dataset.shown = wanted;
        buttons.replaceChildren(...Object.entries(view.buttons).map(([action, label]) => {
            const button = document.createElement('button');
            button.type = 'button';
            button.className = action === 'on' ? 'btn btn-primary' : 'btn';
            button.textContent = label;
            button.addEventListener('click', () => remoteClicked(action));
            return button;
        }));
    }

    clearTimeout(remotePollTimer);
    if (remoteAccessMoves(status)) remotePollTimer = setTimeout(remotePoll, 2000);
}

// Goes on while the page is open and in front; noticeBoxPage() starts it again.
async function remotePoll() {
    if (!boxPageOpen) return;
    if (document.hidden) {
        document.addEventListener('visibilitychange', remotePoll, { once: true });
        return;
    }
    await remoteRefresh();
}

async function remoteRefresh() {
    clearTimeout(remotePollTimer);
    try {
        remoteRender(await remoteApi('status'));
        remoteMessage('');
    } catch (error) {
        remoteMessage('Could not read the state of remote access: ' + error.message, true);
        // The box may be back in a moment; a page that was cut off for good says why.
        if (remoteAccessMoves(remoteStatus)) remotePollTimer = setTimeout(remotePoll, 2000);
    }
}

async function remoteClicked(action) {
    const before = remoteStatus;
    const question = remoteAccessQuestion(action, before);
    if (question && !(await confirmDialog(question))) return;
    let cutsOff = action !== 'on' && before.ViaTailscale;
    clearTimeout(remotePollTimer);
    remoteMessage('');
    try {
        const status = await remoteApi(action, 'POST');
        remoteRender(status);
    } catch (error) {
        if (!cutsOff || error.refused) {
            cutsOff = false;
            await remoteRefresh();
            remoteMessage(error.message, true);
        }
    }
    if (cutsOff) {
        clearTimeout(remotePollTimer);
        remoteMessage('This page is cut off now. Open it again from the network of this box.');
    }
}

// ---------------------------------------------------------------------------
// Software update (docs/software-update.md)
// ---------------------------------------------------------------------------

const UPDATE_BASE = API_BASE + '/management/v1/update';
let updatePollTimer = null;
// The version that was running when Install was pressed: the poll reloads the
// page once a DIFFERENT version answers, which is how it knows the restart
// that the upgrade performs has completed.
let updateInstallFromVersion = null;
let updateRestartSeen = false;

function updateEl(id) {
    return document.getElementById(id);
}

async function updateApi(sub, method, body) {
    const options = { method: method || 'GET' };
    if (body !== undefined) {
        options.headers = { 'Content-Type': 'application/json' };
        options.body = JSON.stringify(body);
    }
    const response = await fetch(UPDATE_BASE + '/' + sub, options);
    const result = await response.json();
    if (result.ErrorNumber !== 0) throw new Error(result.ErrorMessage || 'unknown error');
    return result.Value;
}

// True while the message says that the status could not be read: the next good
// read takes that one away, and no other.
let updateReadErrorShown = false;

function updateMessage(text, isError) {
    const el = updateEl('update-message');
    if (!el) return;
    updateReadErrorShown = false;
    el.textContent = text || '';
    el.classList.toggle('error', !!isError);
}

function updateReadFailed(error) {
    updateMessage('Could not read the update status: ' + error.message, true);
    updateReadErrorShown = true;
}

function updateRender(status) {
    const installed = updateEl('update-installed');
    const line = updateEl('update-status-line');
    const installBtn = updateEl('update-install');
    const installerLine = updateEl('update-installer-line');
    const log = updateEl('update-log');
    setBoxState('update', status);
    if (updateReadErrorShown) updateMessage('');

    const installer = status.Installer || {};
    const checkBtn = updateEl('update-check');
    if (checkBtn) checkBtn.disabled = updateCheckRunning || status.CheckEnabled === false;
    installed.textContent = status.InstalledVersion || '?';
    line.textContent = updateStatusText(status);
    line.classList.toggle('update-available', !!status.UpdateAvailable);

    // The button shows only when there is something to install AND this host
    // can install it; a source build gets the apt instructions instead.
    const canInstall = !!status.UpdateAvailable && installer.State !== 'running' && installer.State !== 'unavailable';
    installBtn.hidden = !canInstall;
    installBtn.disabled = !canInstall;

    // The newer version's plain-language notes, so the operator decides
    // with the changes in front of them. Rendered from a fixed Markdown
    // subset with everything escaped first (format.js renderReleaseNotes).
    const notes = updateEl('update-notes');
    const notesBody = updateEl('update-notes-body');
    const notesTitle = updateEl('update-notes-title');
    const notesMissing = updateEl('update-notes-missing');
    const releaseLink = updateEl('update-release-link');
    if (notes && notesBody && notesTitle && notesMissing && releaseLink) {
        if (status.UpdateAvailable) {
            notesTitle.textContent = "What's new in " + status.LatestVersion;
            const rendered = renderReleaseNotes(status.ReleaseNotes || '');
            notesBody.innerHTML = rendered;
            notesBody.hidden = !rendered;
            notesMissing.hidden = !!rendered;
            notesMissing.textContent = rendered ? ''
                : 'The release notes could not be fetched' + (status.ReleaseUrl ? '; read them on the release page.' : '.');
            if (status.ReleaseUrl) {
                releaseLink.href = status.ReleaseUrl;
                releaseLink.hidden = false;
            } else {
                releaseLink.hidden = true;
            }
            notes.hidden = false;
        } else {
            notesBody.innerHTML = '';
            notes.hidden = true;
        }
    }

    updateRenderChannel(status);

    installerLine.textContent = installerStateText(installer);
    installerLine.classList.toggle('error', installer.State === 'failed');
    if (installer.Log) {
        log.textContent = installer.Log;
        log.hidden = false;
        log.scrollTop = log.scrollHeight;
    } else {
        log.textContent = '';
        log.hidden = true;
    }
}

// The Stable and Beta buttons show the select's choice and set it.
function showChannelChoice() {
    const select = updateEl('update-channel');
    for (const button of document.querySelectorAll('#update-channel-buttons button')) {
        button.setAttribute('aria-pressed', button.dataset.channel === select.value ? 'true' : 'false');
        button.disabled = select.disabled;
    }
}

function initChannelButtons() {
    updateEl('update-channel-buttons').addEventListener('click', event => {
        const button = event.target.closest('button');
        const select = updateEl('update-channel');
        if (!button || button.dataset.channel === select.value) return;
        select.value = button.dataset.channel;
        showChannelChoice();
        updateChannelChanged();
    });
}

// The channel selector, its note and the switch progress line.
function updateRenderChannel(status) {
    const select = updateEl('update-channel');
    const note = updateEl('update-channel-note');
    const line = updateEl('update-channel-line');
    if (!select) return;
    const state = channelSelectorState(status);
    select.value = state.value;
    select.disabled = state.disabled;
    showChannelChoice();
    if (note) note.textContent = state.note;
    const channelSwitch = status.ChannelSwitch || {};
    if (line) {
        line.textContent = channelSwitchText(channelSwitch, channelSwitchStartedHere);
        line.classList.toggle('error', channelSwitchStartedHere && channelSwitch.State === 'failed');
    }
}

// True once this page started a switch; a finished switch from an earlier
// session is not announced again.
let channelSwitchStartedHere = false;
let channelPollTimer = null;
let channelPollInFlight = false;

function channelStopPolling() {
    if (!channelPollTimer) return;
    clearInterval(channelPollTimer);
    channelPollTimer = null;
}

// Follow a running switch until it ends. A tick is skipped while the previous
// status request is still in flight, so a slow server cannot stack requests.
function channelStartPolling() {
    if (channelPollTimer) return;
    channelPollTimer = setInterval(async () => {
        if (channelPollInFlight) return;
        channelPollInFlight = true;
        try {
            const status = await updateApi('status', 'GET');
            updateRender(status);
            const state = (status.ChannelSwitch || {}).State;
            if (state !== 'running') {
                channelStopPolling();
                if (state === 'succeeded' && !updateEl('update-check').disabled) updateCheckClicked();
            }
        } catch (error) {
            updateReadFailed(error);
        } finally {
            channelPollInFlight = false;
        }
    }, 2000);
}

async function updateChannelChanged() {
    const select = updateEl('update-channel');
    if (!select) return;
    const choice = select.value;
    let installed = '';
    try {
        const status = await updateApi('status', 'GET');
        installed = status.InstalledVersion || '';
        if (choice === (status.Channel || 'stable')) {
            updateRender(status);
            return;
        }
    } catch (error) {
        updateReadFailed(error);
        select.value = choice === 'beta' ? 'stable' : 'beta';
        showChannelChoice();
        return;
    }
    const notice = channelDowngradeNotice(choice, installed);
    if (!(await confirmDialog({ title: 'Switch the update channel to ' + (choice === 'beta' ? 'Beta' : 'Stable') + '?',
                                 body: notice || '', confirmLabel: 'Switch' }))) {
        select.value = choice === 'beta' ? 'stable' : 'beta';
        showChannelChoice();
        return;
    }
    select.disabled = true;
    showChannelChoice();
    updateMessage('');
    try {
        const started = await updateApi('channel', 'POST', { Channel: choice });
        channelSwitchStartedHere = true;
        updateRender(started);
        channelStartPolling();
    } catch (error) {
        updateMessage(error.message, true);
        try { updateRender(await updateApi('status', 'GET')); } catch (e) { /* message already shown */ }
    }
}

async function updateRefresh() {
    try {
        const status = await updateApi('status', 'GET');
        updateRender(status);
        if ((status.ChannelSwitch || {}).State === 'running') {
            channelSwitchStartedHere = true;
            channelStartPolling();
        }
        if ((status.Installer || {}).State === 'running') {
            // A page opened (or reloaded) mid-install joins the run: remember
            // the version now answering so the poll can still detect the
            // switch to the new one.
            if (!updateInstallFromVersion) updateInstallFromVersion = status.InstalledVersion || null;
            updateStartPolling();
        }
    } catch (error) {
        setBoxState('update', null, error);
        updateReadFailed(error);
    }
}

// True while a check started here runs: a visit to the page reads the status
// again, which must not turn the button back on.
let updateCheckRunning = false;

async function updateCheckClicked() {
    const btn = updateEl('update-check');
    if (!btn || updateCheckRunning) return;
    updateCheckRunning = true;
    btn.textContent = 'Checking...';
    btn.disabled = true;
    updateMessage('');
    try {
        let status = await updateApi('check', 'POST');
        // Another tab's check is fetching: the server answers at once rather
        // than holding a worker on it (issue #1765), so wait for that one here.
        // A check takes at most two 15 s fetches.
        for (let i = 0; status.CheckInProgress && i < 40; ++i) {
            updateRender(status);
            await new Promise(resolve => setTimeout(resolve, 1000));
            status = await updateApi('status', 'GET');
        }
        updateRender(status);
    } catch (error) {
        updateMessage(error.message, true);
        // The status still carries the failure and whatever was known before.
        try { updateRender(await updateApi('status', 'GET')); } catch (e) { /* message already shown */ }
    } finally {
        updateCheckRunning = false;
        btn.textContent = 'Check for updates';
        btn.disabled = false;
    }
}

async function updateInstallClicked() {
    let status;
    try {
        status = await updateApi('status', 'GET');
    } catch (error) {
        updateReadFailed(error);
        return;
    }
    if (!status.UpdateAvailable) {
        updateRender(status);
        updateMessage('No update is available. Check for updates first.', true);
        return;
    }
    // The server refuses it too, and asks again when Install is confirmed.
    if (status.RigBusy) {
        updateRender(status);
        updateMessage(status.RigBusy, true);
        return;
    }
    const latest = status.LatestVersion;
    const installed = status.InstalledVersion;
    if (!(await confirmDialog({ title: 'Install Ara Alpaca ' + latest + ' (currently ' + installed + ')?',
                                 body: 'The server restarts when the upgrade finishes and every connected client is ' +
                                     'disconnected for a few seconds. Do not start an exposure or move the mount ' +
                                     'until it has finished.',
                                 confirmLabel: 'Install' }))) {
        return;
    }
    const btn = updateEl('update-install');
    if (btn) btn.disabled = true;
    updateMessage('');
    try {
        updateInstallFromVersion = installed;
        updateRestartSeen = false;
        const started = await updateApi('install', 'POST');
        updateRender(started);
        updateStartPolling();
    } catch (error) {
        updateInstallFromVersion = null;
        updateMessage(error.message, true);
        if (btn) btn.disabled = false;
    }
}

function updateStartPolling() {
    if (updatePollTimer) return;
    updatePollTimer = setInterval(updatePollTick, 2000);
}

function updateStopPolling() {
    if (!updatePollTimer) return;
    clearInterval(updatePollTimer);
    updatePollTimer = null;
}

async function updatePollTick() {
    let status;
    try {
        status = await updateApi('status', 'GET');
    } catch (error) {
        // The upgrade restarts the service part-way through: a failed poll
        // here is the expected shape, not an error to show.
        updateRestartSeen = true;
        updateMessage('The server is restarting to finish the update. Waiting for it to come back...');
        return;
    }
    if (updateInstallFromVersion && status.InstalledVersion && status.InstalledVersion !== updateInstallFromVersion) {
        updateStopPolling();
        updateRender(status);
        updateMessage('Updated to ' + status.InstalledVersion + '. Reloading...');
        setTimeout(() => { window.location.reload(); }, 1500);
        return;
    }
    updateRender(status);
    const state = (status.Installer || {}).State;
    if (state === 'running') {
        if (updateRestartSeen) updateMessage('The server is back. Finishing the update...');
        return;
    }
    // Not running any more and the version did not change: the run ended
    // without installing anything, or the new package restarted us back on
    // the same number (a dev build). Stop and leave the transcript up.
    updateStopPolling();
    updateInstallFromVersion = null;
    if (state === 'succeeded') {
        updateMessage(updateRestartSeen
            ? 'The update finished. Reload the page to see the new version.'
            : 'The update finished without changing the installed version.');
        if (updateRestartSeen) setTimeout(() => { window.location.reload(); }, 1500);
    } else if (state === 'failed') {
        updateMessage('The update did not complete. The transcript above has the details.', true);
    }
}

// Sync the SBC's system clock from the browser's clock. The browser machine
// is assumed to have correct time (its OS NTP), which makes it a simple
// time source for internet-less SBCs that cannot reach an NTP server.
async function syncTime() {
    if (!(await confirmDialog({ title: 'Sync the server\'s clock to this computer\'s time?',
                                 body: 'This is useful when the server has no internet (no NTP) and its clock drifts or resets after a reboot.',
                                 confirmLabel: 'Sync time' }))) {
        return;
    }

    // Capture the epoch AFTER the user confirms: an epoch taken before the
    // dialog would be stale by however long it was open.
    const epoch = Math.floor(Date.now() / 1000);
    const t0 = Date.now();

    try {
        const response = await fetch(API_BASE + '/management/v1/synctime', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ Epoch: epoch })
        });

        let result = null;
        try {
            result = await response.json();
        } catch (e) {
            result = null;
        }

        if (result && result.ErrorNumber === 0 && isValidClockSeconds(result.Value)) {
            // Account for round-trip latency so the confirmation shows the
            // server's adjusted time, not the browser's send time.
            const roundTripMs = Date.now() - t0;
            const serverTime = new Date((result.Value * 1000) + Math.floor(roundTripMs / 2));
            refreshServerClockOffset();
            showToast('Time synced. Server time is now ' + serverTime.toLocaleString() + ' (UTC offset ' + (serverTime.getTimezoneOffset() / -60) + 'h).');
            refreshClockRow();  // the source is now "client" (open-astro#292); that row only
        } else {
            showToast('Error syncing time: ' + (result ? (result.ErrorMessage || 'invalid time value') : 'unknown error'), 'error');
        }
    } catch (e) {
        showToast('Error syncing time: ' + e.message, 'error');
    }
}

// Live server clock: fetch the SBC's time once, remember its offset from the
// browser's clock, and tick the display locally every second - no per-second
// network traffic. Re-synced every 60 s and after a Sync Time. If server and
// browser disagree by more than 2 s the clock turns red as a "needs sync" hint.
let serverClockOffsetMs = null;
// open-astro#354: the host's IANA zone from the description payload's
// TimeZone field ('' until the first successful load, or when the host
// cannot name one); formatServerClock() falls back to the browser's zone.
let serverTimeZone = '';
// open-astro#677: the synctime ErrorMessage while the server refuses to report
// its time (serverClockError() in web/format.js), '' otherwise.
let serverClockErrorText = '';

async function refreshServerClockOffset() {
    // serverClockAfterRefresh() in web/format.js decides what the reply, or a
    // failed fetch (result null), does to the offset and the error text.
    let result = null;
    let midpoint = 0;
    try {
        const t0 = Date.now();
        const response = await fetch(API_BASE + '/management/v1/synctime');
        result = await response.json();
        midpoint = t0 + (Date.now() - t0) / 2;
    } catch (e) {
        result = null;
    }
    const next = serverClockAfterRefresh({ offsetMs: serverClockOffsetMs, errorText: serverClockErrorText },
                                         result, midpoint);
    serverClockOffsetMs = next.offsetMs;
    serverClockErrorText = next.errorText;
    updateServerClock();
    renderBoxState();
    // Reads what an outage too short for the status poll to notice has cut off.
    if (result !== null && unansweredParts.size > 0) {
        refreshServerInfo();
    }
}

// The live server clock's formatting helpers (localZoneLabel,
// formatServerClock, clockFace) live in web/format.js, which index.html loads
// first, so they can be unit-tested from Node without a DOM stub (open-astro#385).

function updateServerClock() {
    const el = document.getElementById('server-clock');
    if (el.dataset.defaultTitle === undefined) {
        el.dataset.defaultTitle = el.title;
    }
    if (serverClockErrorText) {
        // open-astro#677: the reply carried no time, so show none, in the red
        // "needs sync" style, with the server's reason on hover; the #670
        // refusal names Sync time as the fix.
        el.textContent = 'clock error';
        el.title = serverClockErrorText;
        el.classList.add('drift');
        // A title tooltip never shows on a touch screen and a strong takes no
        // keyboard focus, so the clock becomes a control that shows the
        // message (showServerClockError()) until the error clears.
        el.tabIndex = 0;
        el.setAttribute('role', 'button');
        return;
    }
    const known = serverClockOffsetMs !== null;
    const full = known ? formatServerClock(new Date(Date.now() + serverClockOffsetMs), serverTimeZone) : '';
    const face = clockFace(full);
    const text = face.time + (face.zone ? ' ' + face.zone : '');
    // The GET returns whole seconds, so up to 1 s of the offset is
    // quantization, not drift; only flag beyond CLOCK_DRIFT_MS.
    el.classList.toggle('drift', known && Math.abs(serverClockOffsetMs) > CLOCK_DRIFT_MS);
    // This runs every second and the text changes every minute.
    if (el.textContent === text) {
        return;
    }
    el.removeAttribute('tabindex');
    el.removeAttribute('role');
    el.title = (face.date ? face.date + ' ' + text + '. ' : '') + el.dataset.defaultTitle;
    el.textContent = face.time;
    if (face.zone) {
        const zone = document.createElement('small');
        zone.textContent = ' ' + face.zone;
        el.append(zone);
    }
    labelLogFiles(face.date);
}

// open-astro#677: a tap, click, Enter or Space on the clock while it
// reads "clock error" shows the server's message, which the title tooltip
// alone keeps from touch and keyboard users.
function showServerClockError(event) {
    if (!serverClockErrorText) {
        return;
    }
    if (event.type === 'keydown' && event.key !== 'Enter' && event.key !== ' ') {
        return;
    }
    event.preventDefault();
    noticeDialog('Server clock error',
                 serverClockErrorText + '\n\nTo set it from this device, press Sync time beside the clock on the This box page.');
}

// Shutdown server
async function shutdownServer() {
    if (!(await confirmDialog({ title: 'Shut down the server?',
                                 body: 'This stops all services. Every connected client loses its devices.',
                                 confirmLabel: 'Shut Down', danger: true }))) {
        return;
    }
    
    try {
        const response = await fetch(API_BASE + '/management/v1/shutdown', {
            method: 'POST'
        });
        
        let result = null;
        try {
            result = await response.json();
        } catch (e) {
            result = null;
        }

        if (!result || result.ErrorNumber === 0) {
            showToast('Server shutdown started. The server will stop shortly.');
            // Hidden, not removed: the page's timers still write to it.
            setTimeout(() => {
                document.querySelector('.shell').hidden = true;
                document.getElementById('server-stopped').hidden = false;
            }, 1000);
        } else {
            showToast('Error shutting down server: ' + result.ErrorMessage, 'error');
        }
    } catch (error) {
        showToast('Shutdown request sent. If the server does not stop, check the server logs. Error: ' + error.message, 'error');
    }
}

// Restart server
async function restartServer() {
    if (!(await confirmDialog({ title: 'Restart the server?',
                                 body: 'This briefly interrupts services. Connected clients lose their devices for a few seconds.',
                                 confirmLabel: 'Restart', danger: true }))) {
        return;
    }

    try {
        const response = await fetch(API_BASE + '/management/v1/restart', {
            method: 'POST'
        });

        let result = null;
        try {
            result = await response.json();
        } catch (e) {
            result = null;
        }

        if (!result || result.ErrorNumber === 0) {
            showToast('Server restart started. The page reloads in a few seconds.');
            setTimeout(() => {
                window.location.reload();
            }, 3000);
        } else {
            showToast('Error restarting server: ' + result.ErrorMessage, 'error');
        }
    } catch (error) {
        showToast('Restart request sent. If the server does not restart, check the server logs. Error: ' + error.message, 'error');
    }
}

// Log level management
async function loadLogSettings() {
    try {
        syncLogControls(await fetchLogLevel());
    } catch (error) {
        document.getElementById('log-level-status').textContent = `Unable to load log settings: ${error.message}`;
    }
}

async function downloadAllLogs() {
    setLogFilesStatus('Preparing log archive…');

    try {
        const response = await fetch(API_BASE + LOG_FILES_ENDPOINT + '?download=1');
        if (!response.ok) {
            throw new Error(`HTTP error! status: ${response.status}`);
        }

        // The server answers a refused or failed build with a JSON error body.
        if ((response.headers.get('Content-Type') || '').includes('application/json')) {
            const body = await response.json();
            throw new Error(body.ErrorMessage || 'unknown error');
        }

        const blob = await response.blob();
        const date = new Date().toISOString().slice(0, 10);
        const filename = `alpacabridge-logs-${date}.txt.gz`;
        const url = URL.createObjectURL(blob);
        const anchor = document.createElement('a');
        anchor.href = url;
        anchor.download = filename;
        document.body.appendChild(anchor);
        anchor.click();
        anchor.remove();
        URL.revokeObjectURL(url);
        setLogFilesStatus(`Downloaded ${filename}`);
    } catch (error) {
        setLogFilesStatus(`Failed to download logs: ${error.message}`);
    }
}

// Log file management (on-disk daily files)
function formatLogFileSize(bytes) {
    if (!Number.isFinite(bytes) || bytes < 0) {
        return '–';
    }
    if (bytes < 1024) {
        return `${bytes} B`;
    }
    const units = ['KB', 'MB', 'GB', 'TB'];
    let value = bytes / 1024;
    let unit = 0;
    while (value >= 1024 && unit < units.length - 1) {
        value /= 1024;
        unit++;
    }
    return `${value.toFixed(value >= 10 ? 0 : 1)} ${units[unit]}`;
}

function setLogFilesStatus(text) {
    const statusEl = document.getElementById('log-files-status');
    if (statusEl) {
        statusEl.textContent = text;
    }
}

// The file open in the viewer, '' for none, and the list as last read.
let viewedLogFile = '';
let logFiles = [];
// Counts what the viewer was asked for, so an answer that a later press overtook is dropped.
let logFileAsk = 0;
// A box keeps up to 90 days of files; the newest are what anyone looks for.
const LOG_FILES_SHOWN = 7;
// The newest error lines that are coloured: tens of thousands take the browser seconds to draw.
const LOG_ERRORS_COLOURED = 5000;
let allLogFilesShown = false;

// Errors in the text are coloured with a highlight, which adds no element to
// the page however long the file is. A browser without it shows plain text.
function highlightLogErrors(body) {
    if (typeof Highlight !== 'function' || !CSS.highlights) return;
    const marks = new Highlight();
    if (body.firstChild) {
        for (const m of [...body.textContent.matchAll(/^[^[\n]*\[(?:ERROR|CRITICAL)\].*$/gm)].slice(-LOG_ERRORS_COLOURED)) {
            const range = new StaticRange({ startContainer: body.firstChild, startOffset: m.index,
                                            endContainer: body.firstChild, endOffset: m.index + m[0].length });
            marks.add(range);
        }
    }
    CSS.highlights.set('log-error', marks);
}

function setLogFileViewer(filename, contents) {
    const body = document.getElementById('log-file-viewer-body');
    viewedLogFile = filename;
    // The heading names the day, so each line starts with its time.
    body.textContent = contents.replace(/^\d{4}-\d{2}-\d{2} (?=\d{2}:\d{2}:\d{2})/gm, '');
    highlightLogErrors(body);
    placeLogFileViewer();
    body.scrollTop = body.scrollHeight;
}

function clearLogFileViewer() {
    logFileAsk += 1;
    viewedLogFile = '';
    setLogFilesStatus('');
    document.getElementById('log-file-viewer-body').textContent = '';
    placeLogFileViewer();
}

const logFileRow = (name) => [...document.querySelectorAll('.log-file-row')].find(row => row.dataset.name === name);

// Puts the viewer after the row of its file and names both. Without a file it is hidden.
function placeLogFileViewer() {
    const viewer = document.getElementById('log-file-viewer');
    const row = viewedLogFile ? logFileRow(viewedLogFile) : null;
    viewer.hidden = !row;
    document.getElementById('log-file-idle').hidden = !viewer.hidden || !logFiles.length;
    if (row) {
        row.after(viewer);
        const written = logFileWritten(viewedLogFile);
        document.getElementById('log-file-viewer-name').textContent = viewedLogFile +
            (written.zone ? `, last written at ${written.time} ${written.zone}` : '');
    }
    labelLogFiles();
}

// When a file was last written, on the box's clock.
function logFileWritten(name) {
    const { Modified } = logFiles.find(file => file.Name === name) || {};
    return clockFace(isValidClockSeconds(Modified) ? formatServerClock(new Date(Modified * 1000), serverTimeZone) : '');
}

// Names the days ("Today") by the box's own date, which is known only after
// its clock has been read and changes at its midnight.
let boxToday = '';

function labelLogFiles(today = boxToday) {
    boxToday = today;
    for (const row of document.querySelectorAll('.log-file-row')) {
        const day = logFileDay(row.dataset.name, boxToday);
        const open = row.dataset.name === viewedLogFile;
        row.querySelector('strong').textContent = day;
        row.querySelector('.dim').textContent = row.dataset.size + logFilePartEnd(row.dataset.name, logFileWritten(row.dataset.name));
        const [view, download, remove] = row.querySelectorAll('button');
        view.textContent = open ? 'Hide' : 'View';
        view.setAttribute('aria-expanded', open ? 'true' : 'false');
        view.setAttribute('aria-label', `${view.textContent} ${day}`);
        download.setAttribute('aria-label', `Download ${day}`);
        remove.setAttribute('aria-label', `Delete ${day}`);
    }
    document.getElementById('log-file-viewer-title').textContent = viewedLogFile ? logFileDay(viewedLogFile, boxToday) : '';
}

async function loadLogFiles() {
    try {
        const response = await fetch(API_BASE + LOG_FILES_ENDPOINT);
        if (!response.ok) {
            throw new Error(`HTTP ${response.status}`);
        }
        const text = await response.text();
        const payload = JSON.parse(text);
        if (payload.ErrorNumber !== 0) {
            throw new Error(payload.ErrorMessage || `Server error ${payload.ErrorNumber}`);
        }
        const inner = parseResponseValue(payload.Value) || {};
        const directory = inner.Directory || '';
        const files = Array.isArray(inner.Files) ? inner.Files : [];
        renderLogFiles(directory, files);
    } catch (error) {
        renderLogFiles('', []);
        document.getElementById('log-files-directory').textContent = '';
        setLogFilesStatus(`Failed to load log files: ${error.message}`);
    }
}

function renderLogFiles(directory, files) {
    logFiles = files;
    document.getElementById('log-files-directory').textContent = directory ? `Kept in ${directory} on this box.` : '';
    setLogFilesStatus(files.length ? ''
        : directory ? 'No log files yet. They appear here once the server writes some.'
        : 'No log files: writing logs to files is turned off.');
    drawLogFileRows();
}

function drawLogFileRows() {
    const listEl = document.getElementById('log-files-list');
    const viewer = document.getElementById('log-file-viewer');
    if (viewedLogFile && !logFiles.some(file => file.Name === viewedLogFile)) {
        viewedLogFile = '';
    }
    const shown = allLogFilesShown ? logFiles : logFiles.slice(0, LOG_FILES_SHOWN);
    // The viewer is taken out and put back, which would start its text at the top.
    const body = document.getElementById('log-file-viewer-body');
    const { scrollTop } = body;
    const focused = focusedButton(listEl);
    listEl.replaceChildren(...shown.map(logFileRowElement), viewer);
    const older = document.getElementById('log-files-older');
    older.hidden = logFiles.length <= LOG_FILES_SHOWN;
    older.setAttribute('aria-expanded', allLogFilesShown ? 'true' : 'false');
    older.textContent = allLogFilesShown ? 'Show fewer' : `Show ${logFiles.length - LOG_FILES_SHOWN} older`;
    placeLogFileViewer();
    body.scrollTop = scrollTop;
    focusButton(listEl, focused);
    openNewestLog();
}

// Where the open file has its own column, the newest one is open when the user
// first gets to the logs: once, and only a file that View would open.
let logsSeen = false;
let newestLogOpened = false;

function openNewestLog() {
    const newest = logFiles[0];
    if (!newest || !logsSeen || newestLogOpened || viewedLogFile || !detailsBeside.matches) {
        return;
    }
    newestLogOpened = true;
    if (!(newest.Size > INLINE_VIEW_MAX_BYTES)) {
        viewLogFile(newest.Name, newest.Size);
    }
}

function toggleOlderLogFiles() {
    allLogFilesShown = !allLogFilesShown;
    drawLogFileRows();
}

// One file: its day, its size and what can be done with it. labelLogFiles() writes the words.
function logFileRowElement(file) {
    const row = document.createElement('div');
    row.className = 'log-file-row';
    row.dataset.name = file.Name;
    row.dataset.size = formatLogFileSize(file.Size);
    row.title = file.Name;
    row.innerHTML = '<span class="log-file-info"><strong></strong><span class="dim"></span></span><span class="log-file-actions">' +
        '<button type="button" class="btn btn-small" aria-controls="log-file-viewer"></button>' +
        '<button type="button" class="btn btn-small">Download</button>' +
        '<button type="button" class="btn btn-small btn-danger">Delete</button></span>';
    const [view, download, remove] = row.querySelectorAll('button');
    view.addEventListener('click', () => (file.Name === viewedLogFile ? clearLogFileViewer() : viewLogFile(file.Name, file.Size)));
    download.addEventListener('click', () => downloadLogFile(file.Name));
    remove.addEventListener('click', () => deleteLogFile(file.Name));
    return row;
}

// Reads the list again, and the open file with it: that is how new lines are read.
async function refreshLogs() {
    await loadLogFiles();
    const open = logFiles.find(file => file.Name === viewedLogFile);
    if (open) {
        await viewLogFile(open.Name, open.Size);
    }
}

const INLINE_VIEW_MAX_BYTES = 5 * 1024 * 1024;  // 5 MiB

async function viewLogFile(filename, sizeBytes = null) {
    if (Number.isFinite(sizeBytes) && sizeBytes > INLINE_VIEW_MAX_BYTES) {
        clearLogFileViewer();
        setLogFilesStatus(
            `${filename} is ${formatLogFileSize(sizeBytes)}, too large to show here. Use Download instead.`
        );
        return;
    }
    logFileAsk += 1;
    const ask = logFileAsk;
    setLogFilesStatus(`Loading ${filename}…`);
    try {
        const response = await fetch(`${API_BASE}${LOG_FILES_ENDPOINT}/${encodeURIComponent(filename)}`);
        if (!response.ok) {
            throw new Error(`HTTP ${response.status}`);
        }
        // A failed read is answered with HTTP 200 and a JSON error body.
        if ((response.headers.get('Content-Type') || '').includes('application/json')) {
            throw new Error((await response.json()).ErrorMessage || 'unknown error');
        }
        const contents = await response.text();
        if (ask !== logFileAsk) {
            return;
        }
        // First, because the viewer is as high as the section, which this line makes higher.
        setLogFilesStatus('');
        setLogFileViewer(filename, contents || '(file is empty)');
    } catch (error) {
        if (ask === logFileAsk) {
            setLogFilesStatus(`Failed to load ${filename}: ${error.message}`);
        }
    }
}

async function downloadLogFile(filename) {
    setLogFilesStatus(`Downloading ${filename}…`);
    try {
        const response = await fetch(
            `${API_BASE}${LOG_FILES_ENDPOINT}/${encodeURIComponent(filename)}?download=1`);
        if (!response.ok) {
            throw new Error(`HTTP ${response.status}`);
        }
        // A failed read is answered with HTTP 200 and a JSON error body.
        if ((response.headers.get('Content-Type') || '').includes('application/json')) {
            const body = await response.json();
            throw new Error(body.ErrorMessage || 'unknown error');
        }
        const blob = await response.blob();
        const url = URL.createObjectURL(blob);
        const anchor = document.createElement('a');
        anchor.href = url;
        anchor.download = filename;
        document.body.appendChild(anchor);
        anchor.click();
        anchor.remove();
        URL.revokeObjectURL(url);
        setLogFilesStatus(`Downloaded ${filename}`);
    } catch (error) {
        setLogFilesStatus(`Failed to download ${filename}: ${error.message}`);
    }
}

async function deleteAllLogFiles() {
    if (!(await confirmDialog({ title: 'Delete all log files?', body: 'Every stored log file is deleted. This cannot be undone.',
                                 confirmLabel: 'Delete All', danger: true }))) {
        return;
    }
    setLogFilesStatus('Deleting all log files…');
    try {
        const response = await fetch(API_BASE + LOG_FILES_ENDPOINT, { method: 'DELETE' });
        if (!response.ok) {
            throw new Error(`HTTP ${response.status}`);
        }
        const payload = JSON.parse(await response.text());
        if (payload.ErrorNumber !== 0) {
            throw new Error(payload.ErrorMessage || `Server error ${payload.ErrorNumber}`);
        }
        const value = parseResponseValue(payload.Value) || {};
        await loadLogFiles();
        const count = Number.isFinite(value.DeletedCount) ? value.DeletedCount : 0;
        setLogFilesStatus(`Deleted ${count} log file${count === 1 ? '' : 's'}.`);
    } catch (error) {
        setLogFilesStatus(`Failed to delete log files: ${error.message}`);
    }
}

async function deleteLogFile(filename) {
    if (!(await confirmDialog({ title: 'Delete log file?', body: `Delete ${filename}? This cannot be undone.`,
                                 confirmLabel: 'Delete', danger: true }))) {
        return;
    }
    setLogFilesStatus(`Deleting ${filename}…`);
    try {
        const response = await fetch(
            `${API_BASE}${LOG_FILES_ENDPOINT}/${encodeURIComponent(filename)}`,
            { method: 'DELETE' });
        if (!response.ok) {
            throw new Error(`HTTP ${response.status}`);
        }
        // A failed delete is answered with HTTP 200 and an error in the body.
        const payload = await response.json();
        if (payload.ErrorNumber !== 0) {
            throw new Error(payload.ErrorMessage || `Server error ${payload.ErrorNumber}`);
        }
        await loadLogFiles();
        setLogFilesStatus(`Deleted ${filename}.`);
    } catch (error) {
        setLogFilesStatus(`Failed to delete ${filename}: ${error.message}`);
    }
}

// Device form handling
// Offers only the device types the catalog has an available descriptor for
// (keepType, the type of the device being edited, stays); a hidden type is
// never left selected. Disabled until a catalog is loaded.
function updateDeviceTypeOptions() {
    const deviceTypeSelect = document.getElementById('device-type');
    if (!deviceTypeSelect) {
        return;
    }
    const options = [...deviceTypeSelect.querySelectorAll('option')].filter(option => option.value !== '');
    const offered = offeredDeviceTypes(catalogData, options.map(option => option.value), keepType);
    options.forEach(option => {
        option.hidden = !offered.includes(option.value);
        option.disabled = option.hidden;
    });
    deviceTypeSelect.disabled = !Array.isArray(catalogData);
    if (deviceTypeSelect.value !== '' && !offered.includes(deviceTypeSelect.value)) {
        deviceTypeSelect.value = '';
    }
}

function updateVendorOptions() {
    const deviceTypeSelect = document.getElementById('device-type');
    const vendorSelect = document.getElementById('vendor');
    if (!deviceTypeSelect || !vendorSelect) {
        return;
    }

    const deviceType = normalizeDeviceType(deviceTypeSelect.value);
    const order = [...vendorSelect.options].map(option => option.value);
    const state = vendorSelectState(catalogData, deviceType, vendorSelect.value, keepVendor, order);
    vendorSelect.querySelectorAll('option').forEach(option => {
        if (option.value === '') {
            return;
        }
        // Only the shown member of a vendor group is enabled; the others would
        // show as a second, identical entry in a picker that ignores hidden.
        const shown = state.shown.includes(option.value);
        option.hidden = !shown;
        option.disabled = !shown;
    });
    vendorSelect.disabled = state.disabled;
    vendorSelect.value = state.value;

    vendorSelect.dispatchEvent(new Event('change'));
}

// The connection choice appears when the selected vendor shares its catalog
// vendorLabel with another offered vendor; its value is the selected key.
function updateVendorConnection() {
    const vendorSelect = document.getElementById('vendor');
    const connectionGroup = document.getElementById('sky-watcher-connection-group');
    const connectionSelect = document.getElementById('sky-watcher-connection');
    const deviceType = normalizeDeviceType(document.getElementById('device-type').value);
    const order = [...vendorSelect.options].map(option => option.value);
    const state = vendorSelectState(catalogData, deviceType, vendorSelect.value, keepVendor, order);
    connectionGroup.hidden = state.group.length < 2;
    connectionSelect.value = state.value;
}

// The connection choice picks which group member #vendor holds; updateVendorOptions
// swaps the shown member and fires #vendor's change, which swaps the section.
function selectVendorConnection() {
    document.getElementById('vendor').value = document.getElementById('sky-watcher-connection').value;
    updateVendorOptions();
}

document.getElementById('device-type').addEventListener('change', updateVendorOptions);
document.getElementById('sky-watcher-connection').addEventListener('change', selectVendorConnection);

document.getElementById('vendor').addEventListener('change', function() {
    updateVendorConnection();
    const vendor = this.value;
    const configs = document.querySelectorAll('.vendor-config');
    configs.forEach(config => config.style.display = 'none');
    
    if (vendor === 'astroasis') {
        document.getElementById('astroasis-config').style.display = 'block';
    } else if (vendor === 'deepskydad') {
        document.getElementById('deepskydad-config').style.display = 'block';
    } else if (vendor === 'pegasusastro') {
        document.getElementById('pegasusastro-config').style.display = 'block';
    } else if (vendor === 'ioptron') {
        document.getElementById('ioptron-config').style.display = 'block';
    } else if (vendor === 'synscan') {
        document.getElementById('synscan-config').style.display = 'block';
    } else if (vendor === 'skywatcher') {
        updateSkywatcherConfigFields();
    } else if (vendor === 'celestron') {
        document.getElementById('celestron-config').style.display = 'block';
        updateCelestronConnectionFields();
        updateCelestronDeviceFields();
    } else if (vendor === 'onstep') {
        document.getElementById('onstep-config').style.display = 'block';
        updateOnStepDeviceFields();
    } else if (vendor === 'rainbowastro') {
        document.getElementById('rainbowastro-config').style.display = 'block';
    } else if (vendor === 'bisque') {
        document.getElementById('bisque-config').style.display = 'block';
    } else if (vendor === 'zwo') {
        document.getElementById('zwo-config').style.display = 'block';
    } else if (vendor === 'qhy') {
        document.getElementById('qhy-config').style.display = 'block';
    } else if (vendor === 'svbony') {
        document.getElementById('svbony-config').style.display = 'block';
    } else if (vendor === 'altair') {
        document.getElementById('altair-config').style.display = 'block';
    } else if (vendor === 'iguider') {
        document.getElementById('iguider-config').style.display = 'block';
    } else if (vendor === 'ifr') {
        document.getElementById('ifr-config').style.display = 'block';
        updateIfrConfigFields();
    } else if (vendor === 'jackery') {
        document.getElementById('jackery-config').style.display = 'block';
        updateJackeryConfigFields();
    } else if (vendor === 'primalucelab') {
        document.getElementById('primalucelab-config').style.display = 'block';
        updatePrimaLuceConfigFields();
    } else if (vendor === 'gphoto') {
        document.getElementById('gphoto-config').style.display = 'block';
    } else if (vendor === 'touptek') {
        document.getElementById('touptek-config').style.display = 'block';
    } else if (vendor === 'playerone') {
        document.getElementById('playerone-config').style.display = 'block';
    } else if (vendor === 'weewx') {
        document.getElementById('weewx-config').style.display = 'block';
    } else if (vendor === 'openmeteo') {
        document.getElementById('openmeteo-config').style.display = 'block';
    } else if (vendor === 'openweather') {
        document.getElementById('openweather-config').style.display = 'block';
    } else if (vendor === 'conditions') {
        document.getElementById('conditions-config').style.display = 'block';
    } else if (vendor === 'allsky') {
        document.getElementById('allsky-config').style.display = 'block';
    } else if (vendor === 'remotealpaca') {
        document.getElementById('remotealpaca-config').style.display = 'block';
        updateRemoteAlpacaConfigFields();
    } else if (vendor === 'gemini') {
        document.getElementById('gemini-config').style.display = 'block';
        updateGeminiConfigFields();
    } else if (vendor === 'wandererastro') {
        document.getElementById('wandererastro-config').style.display = 'block';
        updateWandererastroConfigFields();
    }

    updateZwoConfigFields();
    updateTouptekConfigFields();
    updatePlayerOneConfigFields();
    updateIoptronConfigFields();
    updateQhyConfigFields();
    updateSvbonyConfigFields();
    updateAutoNumbering();
    syncAddPage();
});

// Gemini covers three device types from one vendor config block: the
// Automatic Astro Focuser Pro (focuser), the flat panels (CoverCalibrator)
// and the Power & Data Hubs Advanced 3 (Switch). Show the relevant
// sub-section based on Device Type (same pattern as updateIoptronConfigFields).
function updateGeminiConfigFields() {
    const focuserSection = document.getElementById('gemini-focuser-fields');
    const flatPanelSection = document.getElementById('gemini-flatpanel-fields');
    const pdhSection = document.getElementById('gemini-pdh-fields');
    if (!focuserSection || !flatPanelSection || !pdhSection) {
        return;
    }
    const deviceTypeSelect = document.getElementById('device-type');
    const deviceType = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) : '';
    const isCoverCalibrator = deviceType === 'covercalibrator';
    const isSwitch = deviceType === 'switch';
    const isFocuser = !isCoverCalibrator && !isSwitch;
    focuserSection.style.display = isFocuser ? 'block' : 'none';
    flatPanelSection.style.display = isCoverCalibrator ? 'block' : 'none';
    pdhSection.style.display = isSwitch ? 'block' : 'none';
    // Disable the hidden sections' inputs too (not just display:none) so
    // stale portPath/baudRate/connectionType values can't leak into the
    // other device type's config if form serialization ever changes
    // (matches the QHY camera/filterwheel split from PR #142).
    setFieldGroupEnabled(focuserSection, isFocuser);
    setFieldGroupEnabled(flatPanelSection, isCoverCalibrator);
    setFieldGroupEnabled(pdhSection, isSwitch);
    if (isCoverCalibrator) {
        updateGeminiFlatPanelModelFields();
    }
}

// The CoverCalibrator sub-section itself covers two hardware models (Cover
// Lite, light-only vs. Automatic FlatPanel v2, motorized cover) sharing one
// vendor+deviceType slot. Show the relevant model's fields and disable the
// other's inputs (same stale-value-leak rationale as updateGeminiConfigFields).
function updateGeminiFlatPanelModelFields() {
    const modelSelect = document.getElementById('gemini-flatpanel-model');
    const liteSection = document.getElementById('gemini-flatpanel-lite-fields');
    const v2Section = document.getElementById('gemini-flatpanel-v2-fields');
    const proSection = document.getElementById('gemini-flatpanel-pro-fields');
    if (!modelSelect || !liteSection || !v2Section || !proSection) {
        return;
    }
    const isV2 = modelSelect.value === 'v2';
    const isPro = modelSelect.value === 'pro';
    const isLite = !isV2 && !isPro;
    liteSection.style.display = isLite ? 'block' : 'none';
    v2Section.style.display = isV2 ? 'block' : 'none';
    proSection.style.display = isPro ? 'block' : 'none';
    setFieldGroupEnabled(liteSection, isLite);
    setFieldGroupEnabled(v2Section, isV2);
    setFieldGroupEnabled(proSection, isPro);
}

// WandererAstro covers three device types from one vendor config block: the
// WandererCover V4 (covercalibrator), the WandererRotator (rotator) and
// the SFW filter wheels (filterwheel). Show the relevant sub-section based on
// the selected device type.
function updateWandererastroConfigFields() {
    const coverSection = document.getElementById('wandererastro-cover-fields');
    const rotatorSection = document.getElementById('wandererastro-rotator-fields');
    const filterwheelSection = document.getElementById('wandererastro-filterwheel-fields');
    const boxSection = document.getElementById('wandererastro-box-fields');
    if (!coverSection || !rotatorSection || !filterwheelSection || !boxSection) {
        return;
    }
    const deviceTypeSelect = document.getElementById('device-type');
    const deviceType = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) : '';
    const isRotator = deviceType === 'rotator';
    const isFilterWheel = deviceType === 'filterwheel';
    const isBox = deviceType === 'switch';
    const isCover = !isRotator && !isFilterWheel && !isBox;
    coverSection.style.display = isCover ? 'block' : 'none';
    rotatorSection.style.display = isRotator ? 'block' : 'none';
    filterwheelSection.style.display = isFilterWheel ? 'block' : 'none';
    boxSection.style.display = isBox ? 'block' : 'none';
    // Disable the hidden sections' inputs too (not just display:none) so
    // stale portPath/baudRate/connectionType values can't leak into the
    // other device type's config (matches the Gemini/QHY split pattern).
    setFieldGroupEnabled(coverSection, isCover);
    setFieldGroupEnabled(rotatorSection, isRotator);
    setFieldGroupEnabled(filterwheelSection, isFilterWheel);
    setFieldGroupEnabled(boxSection, isBox);
}

// iOptron covers three device types from one vendor config block: the mount
// (telescope), the iMate PowerBox (switch) and the iEAF focuser. Show the
// relevant sub-section based on the selected device type.
// Sky-Watcher offers the EQMOD telescope and the SynLink switch: show the one the Device Type names.
function updateSkywatcherConfigFields() {
    const deviceTypeSelect = document.getElementById('device-type');
    const isSwitch = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) === 'switch' : false;
    document.getElementById('skywatcher-config').style.display = isSwitch ? 'none' : 'block';
    document.getElementById('skywatcher-switch-config').style.display = isSwitch ? 'block' : 'none';
}

function updateIoptronConfigFields() {
    const telescopeSection = document.getElementById('ioptron-telescope-config');
    const switchSection = document.getElementById('ioptron-switch-config');
    const focuserSection = document.getElementById('ioptron-focuser-config');
    const filterwheelSection = document.getElementById('ioptron-filterwheel-config');
    const cameraSection = document.getElementById('ioptron-camera-config');
    if (!telescopeSection || !switchSection || !focuserSection || !filterwheelSection || !cameraSection) {
        return;
    }
    const deviceTypeSelect = document.getElementById('device-type');
    const deviceType = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) : '';
    const isSwitch = deviceType === 'switch';
    const isFocuser = deviceType === 'focuser';
    const isFilterWheel = deviceType === 'filterwheel';
    const isCamera = deviceType === 'camera';
    telescopeSection.style.display = (isSwitch || isFocuser || isFilterWheel || isCamera) ? 'none' : 'block';
    switchSection.style.display = isSwitch ? 'block' : 'none';
    focuserSection.style.display = isFocuser ? 'block' : 'none';
    filterwheelSection.style.display = isFilterWheel ? 'block' : 'none';
    cameraSection.style.display = isCamera ? 'block' : 'none';
    setFieldGroupEnabled(cameraSection, isCamera && document.getElementById('vendor')?.value === 'ioptron');
}

// The iFR offers a Focuser and a Rotator from one vendor block: show the one the Device Type names, and disable
// the other's inputs so its values cannot leak into this device's config.
function updateIfrConfigFields() {
    const focuserSection = document.getElementById('ifr-focuser-config');
    const rotatorSection = document.getElementById('ifr-rotator-config');
    if (!focuserSection || !rotatorSection) {
        return;
    }
    const deviceTypeSelect = document.getElementById('device-type');
    const isRotator = deviceTypeSelect && normalizeDeviceType(deviceTypeSelect.value) === 'rotator';
    focuserSection.style.display = isRotator ? 'none' : 'block';
    rotatorSection.style.display = isRotator ? 'block' : 'none';
    setFieldGroupEnabled(focuserSection, !isRotator);
    setFieldGroupEnabled(rotatorSection, isRotator);
}

// Remote Alpaca has one sub-section per proxied device type, each with the
// same four fields; show the one for the Device Type and disable the other so
// its inputs never reach FormData (same pattern as updateIfrConfigFields).
function updateRemoteAlpacaConfigFields() {
    const sections = {
        observingconditions: document.getElementById('remotealpaca-observingconditions-fields'),
        safetymonitor: document.getElementById('remotealpaca-safetymonitor-fields'),
        rotator: document.getElementById('remotealpaca-rotator-fields'),
        filterwheel: document.getElementById('remotealpaca-filterwheel-fields'),
        switch: document.getElementById('remotealpaca-switch-fields'),
        telescope: document.getElementById('remotealpaca-telescope-fields'),
        focuser: document.getElementById('remotealpaca-focuser-fields'),
        covercalibrator: document.getElementById('remotealpaca-covercalibrator-fields'),
        dome: document.getElementById('remotealpaca-dome-fields'),
        camera: document.getElementById('remotealpaca-camera-fields')
    };
    const deviceTypeSelect = document.getElementById('device-type');
    const deviceType = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) : '';
    Object.entries(sections).forEach(([kind, section]) => {
        if (!section) {
            return;
        }
        const shown = kind === deviceType;
        section.style.display = shown ? 'block' : 'none';
        setFieldGroupEnabled(section, shown);
    });
}

// Jackery offers a Safety Monitor and the read-only Power Gauges (a Switch) from one vendor block, as the iFR
// does: show the one the Device Type names, and disable the other's inputs so its serial cannot leak into this
// device's config. The serial is upper-cased by the catalog's normalize, not here.
function updateJackeryConfigFields() {
    const sections = {
        safetymonitor: document.getElementById('jackery-safetymonitor-config'),
        switch: document.getElementById('jackery-switch-config'),
    };
    if (!sections.safetymonitor || !sections.switch) {
        return;
    }
    const deviceTypeSelect = document.getElementById('device-type');
    const type = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) : 'safetymonitor';
    const shown = sections[type] ? type : 'safetymonitor';
    Object.keys(sections).forEach(kind => {
        sections[kind].style.display = kind === shown ? 'block' : 'none';
        setFieldGroupEnabled(sections[kind], kind === shown);
    });
}

['focuser', 'rotator'].forEach(kind => {
    const select = document.getElementById(`ifr-${kind}-connection-type`);
    if (select) {
        select.addEventListener('change', function() {
            const serial = this.value === 'serial';
            document.getElementById(`ifr-${kind}-auto-config`).style.display = serial ? 'none' : 'block';
            document.getElementById(`ifr-${kind}-serial-config`).style.display = serial ? 'block' : 'none';
        });
    }
});

// SVBONY offers its cameras, the SV241 Pro power box (Switch) and the SV242 focuser from one vendor block: show the one
// the Device Type names, and disable the others' inputs so their values cannot leak into this device's config.
function updateSvbonyConfigFields() {
    const deviceTypeSelect = document.getElementById('device-type');
    const type = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) : 'camera';
    const groups = { switch: 'svbony-sv241-config', focuser: 'svbony-sv242-config', camera: 'svbony-camera-config' };
    const shownId = document.getElementById('vendor').value === 'svbony' ? groups[type] : undefined;
    for (const id of Object.values(groups)) {
        const group = document.getElementById(id);
        if (!group) {
            continue;
        }
        group.style.display = id === shownId ? 'block' : 'none';
        setFieldGroupEnabled(group, id === shownId);
    }
}

for (const model of ['sv241', 'sv242']) {
    const select = document.getElementById(`svbony-${model}-connection-type`);
    if (select) {
        select.addEventListener('change', function() {
            const serial = this.value === 'serial';
            document.getElementById(`svbony-${model}-auto-config`).style.display = serial ? 'none' : 'block';
            document.getElementById(`svbony-${model}-serial-config`).style.display = serial ? 'block' : 'none';
        });
    }
}

// PrimaLuceLab offers a Focuser, the ARCO Rotator, the ECCO2 ObservingConditions and the ALTO or GIOTTO
// CoverCalibrator from one vendor block, as the iFR does: show the one the Device Type names, and disable the others'
// inputs so their values cannot leak into this device's config.
function updatePrimaLuceConfigFields() {
    const sections = {
        focuser: document.getElementById('primalucelab-focuser-config'),
        rotator: document.getElementById('primalucelab-rotator-config'),
        observingconditions: document.getElementById('primalucelab-ecco-config'),
        covercalibrator: document.getElementById('primalucelab-alto-config'),
    };
    if (!sections.focuser || !sections.rotator || !sections.observingconditions || !sections.covercalibrator) {
        return;
    }
    const deviceTypeSelect = document.getElementById('device-type');
    const type = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) : 'focuser';
    const shown = sections[type] ? type : 'focuser';
    Object.keys(sections).forEach(kind => {
        sections[kind].style.display = kind === shown ? 'block' : 'none';
        setFieldGroupEnabled(sections[kind], kind === shown);
    });
}

['focuser', 'rotator', 'ecco', 'alto'].forEach(kind => {
    const select = document.getElementById(`primalucelab-${kind}-connection-type`);
    if (select) {
        select.addEventListener('change', function() {
            const serial = this.value === 'serial';
            document.getElementById(`primalucelab-${kind}-auto-config`).style.display = serial ? 'none' : 'block';
            document.getElementById(`primalucelab-${kind}-serial-config`).style.display = serial ? 'block' : 'none';
        });
    }
});

const ioptronConnectionType = document.getElementById('ioptron-connection-type');
if (ioptronConnectionType) {
    ioptronConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('ioptron-serial-config').style.display = type === 'serial' ? 'block' : 'none';
        document.getElementById('ioptron-network-config').style.display = type === 'network' ? 'block' : 'none';
    });
}

// Picking the iEFW model pre-selects the matching slot count so the filter
// name pickers appear without a second click (the wheel still reports its own
// slot count at connect).
const ioptronFilterwheelModel = document.getElementById('ioptron-filterwheel-model');
if (ioptronFilterwheelModel) {
    ioptronFilterwheelModel.addEventListener('change', function() {
        const slotSelect = document.getElementById('ioptron-filterwheel-slot-count');
        if (!slotSelect) {
            return;
        }
        slotSelect.value = this.value === 'iefw18' ? '8' : '5';
        slotSelect.dispatchEvent(new Event('change'));
    });
}

const ioptronFilterwheelConnectionType = document.getElementById('ioptron-filterwheel-connection-type');
if (ioptronFilterwheelConnectionType) {
    ioptronFilterwheelConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('ioptron-filterwheel-auto-config').style.display = type === 'serial' ? 'none' : 'block';
        document.getElementById('ioptron-filterwheel-serial-config').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const qhyCfwWheelType = document.getElementById('qhy-cfw-wheel-type');
if (qhyCfwWheelType) {
    qhyCfwWheelType.addEventListener('change', function() {
        const isCfw3 = this.value === 'cfw3-usb';
        document.getElementById('qhy-cfw-integrated-config').style.display = isCfw3 ? 'none' : 'block';
        document.getElementById('qhy-cfw3-config').style.display = isCfw3 ? 'block' : 'none';
    });
}

const qhyCfw3ConnectionType = document.getElementById('qhy-cfw3-connection-type');
if (qhyCfw3ConnectionType) {
    qhyCfw3ConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('qhy-cfw3-auto-config').style.display = type === 'serial' ? 'none' : 'block';
        document.getElementById('qhy-cfw3-serial-config').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const qhyFocuserConnectionType = document.getElementById('qhy-focuser-connection-type');
if (qhyFocuserConnectionType) {
    qhyFocuserConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('qhy-focuser-auto-config').style.display = type === 'serial' ? 'none' : 'block';
        document.getElementById('qhy-focuser-serial-config').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const ioptronIeafConnectionType = document.getElementById('ioptron-ieaf-connection-type');
if (ioptronIeafConnectionType) {
    ioptronIeafConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('ioptron-ieaf-auto-config').style.display = type === 'serial' ? 'none' : 'block';
        document.getElementById('ioptron-ieaf-serial-config').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const zwoSwitchTypeSelect = document.getElementById('zwo-switch-type');
if (zwoSwitchTypeSelect) {
    zwoSwitchTypeSelect.addEventListener('change', updateZwoConfigFields);
}

const touptekSwitchTypeSelect = document.getElementById('touptek-switch-type');
if (touptekSwitchTypeSelect) {
    touptekSwitchTypeSelect.addEventListener('change', updateTouptekConfigFields);
}

const skywatcherConnectionType = document.getElementById('skywatcher-connection-type');
if (skywatcherConnectionType) {
    skywatcherConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('skywatcher-serial-config').style.display = type === 'serial' ? 'block' : 'none';
        document.getElementById('skywatcher-network-config').style.display = type === 'network' ? 'block' : 'none';
    });
}

const synscanConnectionType = document.getElementById('synscan-connection-type');
if (synscanConnectionType) {
    synscanConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('synscan-serial-config').style.display = type === 'serial' ? 'block' : 'none';
        document.getElementById('synscan-network-config').style.display = type === 'network' ? 'block' : 'none';
    });
}

// The OnStep block holds the telescope, the focuser (#2223), the rotator (#2221) and the switch (#2222): show the one
// the Device Type names, and disable the others' inputs so their values cannot leak into this device's config.
function updateOnStepDeviceFields() {
    const sections = {
        focuser: document.getElementById('onstep-focuser-config'),
        rotator: document.getElementById('onstep-rotator-config'),
        switch: document.getElementById('onstep-switch-config'),
        telescope: document.getElementById('onstep-telescope-config'),
    };
    if (Object.values(sections).some((section) => !section)) {
        return;
    }
    const deviceTypeSelect = document.getElementById('device-type');
    const deviceType = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) : '';
    const shown = sections[deviceType] ? deviceType : 'telescope';
    Object.entries(sections).forEach(([type, section]) => {
        section.style.display = type === shown ? 'block' : 'none';
        setFieldGroupEnabled(section, type === shown);
    });
}

[
    ['onstep-connection-type', 'onstep'],
    ['onstep-focuser-connection-type', 'onstep-focuser'],
    ['onstep-rotator-connection-type', 'onstep-rotator'],
    ['onstep-switch-connection-type', 'onstep-switch'],
    ['rainbowastro-connection-type', 'rainbowastro'],
].forEach(([id, prefix]) => {
    const select = document.getElementById(id);
    if (select) {
        select.addEventListener('change', function() {
            const type = this.value;
            document.getElementById(`${prefix}-serial-config`).style.display = type === 'serial' ? 'block' : 'none';
            document.getElementById(`${prefix}-network-config`).style.display = type === 'network' ? 'block' : 'none';
        });
    }
});

const celestronConnectionType = document.getElementById('celestron-connection-type');
const celestronProtocol = document.getElementById('celestron-protocol');
// Celestron covers the mount (telescope) and the focus motor (focuser, issue
// #896) from one vendor config block; show the sub-section for Device Type.
function updateCelestronDeviceFields() {
    const focuserSection = document.getElementById('celestron-focuser-config');
    const telescopeSection = document.getElementById('celestron-telescope-config');
    const switchSection = document.getElementById('celestron-switch-config');
    if (!focuserSection || !telescopeSection || !switchSection) {
        return;
    }
    const deviceTypeSelect = document.getElementById('device-type');
    const deviceType = deviceTypeSelect ? normalizeDeviceType(deviceTypeSelect.value) : '';
    const isFocuser = deviceType === 'focuser';
    const isSwitch = deviceType === 'switch';
    const isTelescope = !isFocuser && !isSwitch;
    focuserSection.style.display = isFocuser ? 'block' : 'none';
    switchSection.style.display = isSwitch ? 'block' : 'none';
    telescopeSection.style.display = isTelescope ? 'block' : 'none';
    // Hidden required telescope fields must not block saving a switch.
    setFieldGroupEnabled(telescopeSection, isTelescope);
    setFieldGroupEnabled(switchSection, isSwitch);
}

const celestronDewConnectionType = document.getElementById('celestron-dew-connection-type');
if (celestronDewConnectionType) {
    celestronDewConnectionType.addEventListener('change', function() {
        document.getElementById('celestron-dew-serial-fields').style.display = this.value === 'serial' ? 'block' : 'none';
    });
}

function updateCelestronConnectionFields() {
    const directUsb = celestronProtocol && celestronProtocol.value === 'cgx-aux';
    const nexstarOnly = document.getElementById('celestron-nexstar-only');
    if (nexstarOnly) nexstarOnly.style.display = directUsb ? 'none' : 'block';
    const cgxSite = document.getElementById('celestron-cgx-site-config');
    if (cgxSite) cgxSite.style.display = directUsb ? 'block' : 'none';
    // The CGX is USB or SkyPortal WiFi: no auto-detect.
    const autoOption = celestronConnectionType && celestronConnectionType.querySelector('option[value="auto"]');
    if (autoOption) {
        autoOption.hidden = directUsb;
        autoOption.disabled = directUsb;
    }
    if (directUsb && celestronConnectionType) {
        celestronConnectionType.value = cgxConnectionType(celestronConnectionType.value);
    }
    const type = celestronConnectionType ? celestronConnectionType.value : 'auto';
    document.getElementById('celestron-serial-config').style.display = type === 'serial' ? 'block' : 'none';
    document.getElementById('celestron-network-config').style.display = type === 'network' ? 'block' : 'none';
    const cgxWifi = directUsb && type === 'network';
    const host = document.getElementById('celestron-host');
    if (cgxWifi && host && !host.value.trim()) host.value = CGX_SKYPORTAL_DEFAULT_HOST;
    const find = document.getElementById('celestron-cgx-find');
    if (find) find.style.display = cgxWifi ? 'block' : 'none';
    const connectionHelp = document.getElementById('celestron-connection-help');
    if (connectionHelp) connectionHelp.style.display = directUsb ? 'block' : 'none';
    const tcpPortHelp = document.getElementById('celestron-tcp-port-help');
    if (tcpPortHelp) {
        tcpPortHelp.textContent = directUsb ? 'The SkyPortal adapter listens on port 2000.'
            : 'Default port for NexStar WiFi bridges.';
    }
    const baudGroup = document.getElementById('celestron-baud-group');
    if (baudGroup) baudGroup.style.display = directUsb ? 'none' : 'block';
    const portHelp = document.getElementById('celestron-port-help');
    if (portHelp) {
        portHelp.textContent = directUsb
            ? 'Select the mount USB serial device. The driver uses its fixed 115200-baud AUX protocol; no hand controller is required.'
            : 'Linux: /dev/ttyUSB0. Connect to the RS-232 port on the NexStar hand control.';
    }
}

// "Find adapter" on the CGX WiFi form: the server listens 5 s for the SkyPortal adapter's beacon
// (GET /management/v1/networkadapters?vendor=celestron). The result only fills the IP Address box.
const celestronFindButton = document.getElementById('celestron-cgx-find-button');
const celestronAdapterSelect = document.getElementById('celestron-cgx-adapters');
const celestronFindStatus = document.getElementById('celestron-cgx-find-status');
const celestronHostInput = document.getElementById('celestron-host');
async function findCelestronAdapters() {
    celestronFindButton.disabled = true;
    celestronAdapterSelect.style.display = 'none';
    celestronFindStatus.textContent = 'Listening for the SkyPortal adapter (5 s)...';
    let model;
    try {
        const response = await fetch(API_BASE + '/management/v1/networkadapters?vendor=celestron', { cache: 'no-store' });
        const data = await response.json();
        model = data.ErrorNumber && data.ErrorNumber !== 0
            ? skyPortalAdapterOptions(null, data.ErrorMessage || 'error ' + data.ErrorNumber)
            : skyPortalAdapterOptions(Array.isArray(data.Value) ? data.Value : []);
    } catch (e) {
        model = skyPortalAdapterOptions(null, e.message);
    }
    celestronFindButton.disabled = false;
    celestronFindStatus.textContent = model.status;
    if (model.fill) celestronHostInput.value = model.fill;
    celestronAdapterSelect.replaceChildren(...model.options.map(o => {
        const option = document.createElement('option');
        option.value = o.value;
        option.textContent = o.label;
        option.disabled = o.disabled;
        return option;
    }));
    celestronAdapterSelect.value = '';
    celestronAdapterSelect.style.display = model.options.length ? 'block' : 'none';
}
if (celestronFindButton && celestronAdapterSelect && celestronFindStatus && celestronHostInput) {
    celestronFindButton.addEventListener('click', findCelestronAdapters);
    celestronAdapterSelect.addEventListener('change', () => {
        if (celestronAdapterSelect.value) celestronHostInput.value = celestronAdapterSelect.value;
    });
}
if (celestronConnectionType) {
    celestronConnectionType.addEventListener('change', updateCelestronConnectionFields);
}
if (celestronProtocol) {
    celestronProtocol.addEventListener('change', updateCelestronConnectionFields);
}

const zwoMountConnectionType = document.getElementById('zwo-mount-connection-type');
if (zwoMountConnectionType) {
    zwoMountConnectionType.addEventListener('change', function() {
        const type = this.value;
        // Auto-detect needs no port/host; only show the config for an explicit transport.
        document.getElementById('zwo-mount-serial-config').style.display = type === 'serial' ? 'block' : 'none';
        document.getElementById('zwo-mount-network-config').style.display = type === 'network' ? 'block' : 'none';
    });
}

const geminiConnectionType = document.getElementById('gemini-connection-type');
if (geminiConnectionType) {
    geminiConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('gemini-auto-fields').style.display = type === 'auto' ? 'block' : 'none';
        document.getElementById('gemini-serial-fields').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const geminiFlatPanelConnectionType = document.getElementById('gemini-flatpanel-connection-type');
if (geminiFlatPanelConnectionType) {
    geminiFlatPanelConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('gemini-flatpanel-auto-fields').style.display = type === 'auto' ? 'block' : 'none';
        document.getElementById('gemini-flatpanel-serial-fields').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const geminiFlatPanelModel = document.getElementById('gemini-flatpanel-model');
if (geminiFlatPanelModel) {
    geminiFlatPanelModel.addEventListener('change', updateGeminiFlatPanelModelFields);
}

const geminiFlatPanelV2ConnectionType = document.getElementById('gemini-flatpanel-v2-connection-type');
if (geminiFlatPanelV2ConnectionType) {
    geminiFlatPanelV2ConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('gemini-flatpanel-v2-auto-fields').style.display = type === 'auto' ? 'block' : 'none';
        document.getElementById('gemini-flatpanel-v2-serial-fields').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const geminiPdhConnectionType = document.getElementById('gemini-pdh-connection-type');
if (geminiPdhConnectionType) {
    geminiPdhConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('gemini-pdh-auto-fields').style.display = type === 'auto' ? 'block' : 'none';
        document.getElementById('gemini-pdh-serial-fields').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const geminiFlatPanelProConnectionType = document.getElementById('gemini-flatpanel-pro-connection-type');
if (geminiFlatPanelProConnectionType) {
    geminiFlatPanelProConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('gemini-flatpanel-pro-auto-fields').style.display = type === 'auto' ? 'block' : 'none';
        document.getElementById('gemini-flatpanel-pro-serial-fields').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const wandererastroRotatorConnectionType = document.getElementById('wandererastro-rotator-connection-type');
if (wandererastroRotatorConnectionType) {
    wandererastroRotatorConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('wandererastro-rotator-auto-fields').style.display = type === 'auto' ? 'block' : 'none';
        document.getElementById('wandererastro-rotator-serial-fields').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const wandererastroFilterwheelConnectionType = document.getElementById('wandererastro-filterwheel-connection-type');
if (wandererastroFilterwheelConnectionType) {
    wandererastroFilterwheelConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('wandererastro-filterwheel-auto-fields').style.display = type === 'auto' ? 'block' : 'none';
        document.getElementById('wandererastro-filterwheel-serial-fields').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const wandererastroBoxConnectionType = document.getElementById('wandererastro-box-connection-type');
if (wandererastroBoxConnectionType) {
    wandererastroBoxConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('wandererastro-box-auto-fields').style.display = type === 'auto' ? 'block' : 'none';
        document.getElementById('wandererastro-box-serial-fields').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const wandererastroConnectionType = document.getElementById('wandererastro-connection-type');
if (wandererastroConnectionType) {
    wandererastroConnectionType.addEventListener('change', function() {
        const type = this.value;
        document.getElementById('wandererastro-auto-fields').style.display = type === 'auto' ? 'block' : 'none';
        document.getElementById('wandererastro-serial-fields').style.display = type === 'serial' ? 'block' : 'none';
    });
}

const deviceNumberInput = document.getElementById('device-number');
if (deviceNumberInput) {
    deviceNumberInput.addEventListener('input', () => {
        deviceNumberInput.dataset.userModified = 'true';
    });
}

// Mark any vendor index field as user-modified once edited, so auto-numbering
// leaves it alone. One delegated listener, so it covers every field in
// indexFields whenever the catalog arrives.
document.getElementById('device-form').addEventListener('input', event => {
    if (indexFields.some(field => field.fieldId === event.target.id)) {
        event.target.dataset.userModified = 'true';
    }
    event.currentTarget?.cameraEdit?.modified.add(event.target.id);
    if (event.target.dataset.clearsSerial) setFormValue(event.target.dataset.clearsSerial, '');
});
document.getElementById('device-form').addEventListener('change', updateFieldApplicability);

// Slot-count + per-slot filter name pickers. Every filterwheel vendor config
// gets an instance (see http-integration.instructions.md "FilterWheel vendors — required web UI"); the factory
// wires all events and keeps the slot rows and names textarea in sync.
const zwoFilterwheelSlotUI = createFilterwheelSlotUI({
    countSelectId: 'filterwheel-slot-count',
    customInputId: 'filterwheel-slot-custom',
    slotListId: 'filterwheel-slot-list',
    namesTextareaId: 'filterwheel-names'
});

const playerOneFilterwheelSlotUI = createFilterwheelSlotUI({
    countSelectId: 'playerone-filterwheel-slot-count',
    customInputId: 'playerone-filterwheel-slot-custom',
    slotListId: 'playerone-filterwheel-slot-list',
    namesTextareaId: 'playerone-filter-names'
});

const touptekFilterwheelSlotUI = createFilterwheelSlotUI({
    countSelectId: 'touptek-filterwheel-slot-count',
    customInputId: 'touptek-filterwheel-slot-custom',
    slotListId: 'touptek-filterwheel-slot-list',
    namesTextareaId: 'touptek-filter-names'
});

const ioptronFilterwheelSlotUI = createFilterwheelSlotUI({
    countSelectId: 'ioptron-filterwheel-slot-count',
    customInputId: 'ioptron-filterwheel-slot-custom',
    slotListId: 'ioptron-filterwheel-slot-list',
    namesTextareaId: 'ioptron-filter-names'
});

const wandererFilterwheelSlotUI = createFilterwheelSlotUI({
    countSelectId: 'wandererastro-filterwheel-slot-count',
    customInputId: 'wandererastro-filterwheel-slot-custom',
    slotListId: 'wandererastro-filterwheel-slot-list',
    namesTextareaId: 'wandererastro-filter-names'
});

const qhyFilterwheelSlotUI = createFilterwheelSlotUI({
    countSelectId: 'qhy-filterwheel-slot-count',
    customInputId: 'qhy-filterwheel-slot-custom',
    slotListId: 'qhy-filterwheel-slot-list',
    namesTextareaId: 'qhy-filter-names'
});

const apertureDiameterInput = document.getElementById('aperture-diameter');
if (apertureDiameterInput) {
    apertureDiameterInput.addEventListener('input', () =>
        updateApertureAreaFromDiameter('aperture-diameter', 'aperture-area'));
}
const skywatcherApertureDiameterInput = document.getElementById('skywatcher-aperture-diameter');
if (skywatcherApertureDiameterInput) {
    skywatcherApertureDiameterInput.addEventListener('input', () =>
        updateApertureAreaFromDiameter('skywatcher-aperture-diameter', 'skywatcher-aperture-area'));
}

const synscanApertureDiameterInput = document.getElementById('synscan-aperture-diameter');
if (synscanApertureDiameterInput) {
    synscanApertureDiameterInput.addEventListener('input', () =>
        updateApertureAreaFromDiameter('synscan-aperture-diameter', 'synscan-aperture-area'));
}
const onstepApertureDiameterInput = document.getElementById('onstep-aperture-diameter');
if (onstepApertureDiameterInput) {
    onstepApertureDiameterInput.addEventListener('input', () =>
        updateApertureAreaFromDiameter('onstep-aperture-diameter', 'onstep-aperture-area'));
}
const rainbowastroApertureDiameterInput = document.getElementById('rainbowastro-aperture-diameter');
if (rainbowastroApertureDiameterInput) {
    rainbowastroApertureDiameterInput.addEventListener('input', () =>
        updateApertureAreaFromDiameter('rainbowastro-aperture-diameter', 'rainbowastro-aperture-area'));
}
const zwoMountApertureDiameterInput = document.getElementById('zwo-mount-aperture-diameter');
if (zwoMountApertureDiameterInput) {
    zwoMountApertureDiameterInput.addEventListener('input', () =>
        updateApertureAreaFromDiameter('zwo-mount-aperture-diameter', 'zwo-mount-aperture-area'));
}

function readOptionalNumber(formData, name) {
    const rawValue = formData.get(name);
    if (rawValue === null || rawValue === undefined) {
        return null;
    }
    const trimmed = rawValue.toString().trim();
    if (trimmed === '') {
        return null;
    }
    const value = Number.parseFloat(trimmed);
    return Number.isFinite(value) ? value : null;
}

// Telescope optics are entered and displayed in millimetres (what every scope
// is sold in), but the config file and the Alpaca ITelescope API both use
// metres per the ASCOM spec. The mm<->m conversion lives only here in the UI.
const MM_PER_METER = 1000;

function opticsMetersToMm(value) {
    const meters = Number(value);
    if (!Number.isFinite(meters) || meters <= 0) {
        return null;
    }
    return Number((meters * MM_PER_METER).toFixed(3));
}

// Reads the optional optics form fields (in mm) and stores them on deviceData
// in metres. Returns false, after showing a field error, when a value is
// negative or small enough that the user almost certainly typed metres into
// the mm field.
function applyOpticsMm(formData, deviceData, apertureField, focalField) {
    // Per-field "typed metres into the mm field" thresholds, set below any
    // real optic but above any metres-typo: camera lenses on trackers go down
    // to ~8 mm focal length (~3 mm aperture at f/2.8), while metre values top
    // out around 3.9 (C14 focal length) and 0.5 (aperture). So <5 mm focal
    // length and <1 mm aperture can only be metres typed into the mm field.
    const fields = [
        [apertureField, 'apertureDiameter', 'Aperture diameter', 1],
        [focalField, 'focalLength', 'Focal length', 5],
    ];
    for (const [formName, configKey, label, minMm] of fields) {
        const mm = readOptionalNumber(formData, formName);
        // null (empty field) and an explicit 0 both mean "unset" - the router
        // only injects values > 0 into the drivers, so don't store a 0.
        if (mm === null || mm === 0) {
            continue;
        }
        if (mm < 0) {
            showFieldError(formName, `${label} cannot be negative.`);
            return false;
        }
        if (mm < minMm) {
            showFieldError(formName, `${label} of ${mm} mm looks too small. This field is in millimetres ` +
                `(e.g. a 480 mm focal length is entered as 480). Please re-enter the value in mm.`);
            return false;
        }
        deviceData[configKey] = mm / MM_PER_METER;
    }
    return true;
}

function normalizeFilterName(name) {
    return String(name || '').toLowerCase().replace(/[^a-z0-9]/g, '');
}

// expandShorthand: when true (the live UI preview), a single all-caps token is
// split into per-character names for display. On SUBMIT it must be false so the
// raw token is sent to the server, where util::FilterWheelSlots (filterwheel_slots.h) expands
// it ONLY when its length matches the wheel's real slot count. Splitting here
// without knowing the slot count would send e.g. "LRGB" as 4 names to a 5-slot
// wheel, which gets silently padded (pre-connect) or rejected (post-connect).
function parseFilterNamesInput(rawValue, expandShorthand = true) {
    if (!rawValue) {
        return [];
    }
    let names = rawValue
        .toString()
        .split(/\r?\n/)
        .map(name => name.trim())
        .filter(name => name.length > 0);
    if (expandShorthand && names.length === 1) {
        // Expand a single delimiter-less token into per-slot single-character
        // names ("LRGB" -> L,R,G,B) only when it looks like a shorthand code:
        // no lowercase letters. This keeps ordinary names like "Clear" or
        // "Ha_NB" intact instead of exploding them into characters.
        const candidate = names[0];
        if (candidate.length > 1 && !/[,\s;]/.test(candidate) && !/[a-z]/.test(candidate)) {
            names = candidate.split('');
        }
    }
    return names;
}

function resolveFilterPreset(name) {
    if (!name) {
        return null;
    }
    return FILTERWHEEL_PRESET_LOOKUP.get(normalizeFilterName(name)) || null;
}

function resolveFilterShortCode(name) {
    if (!name) {
        return '';
    }
    const normalized = normalizeFilterName(name);
    return FILTERWHEEL_SHORT_CODES.get(normalized) || name.trim();
}

function formatFilterNamesShort(names) {
    if (!Array.isArray(names)) {
        return formatSettingValue(names);
    }
    const mapped = names.map(name => resolveFilterShortCode(name)).filter(Boolean);
    return mapped.join(', ');
}

function createFilterwheelSlotUI(ids) {
    const countSelect = document.getElementById(ids.countSelectId);
    const customInput = document.getElementById(ids.customInputId);
    const slotList = document.getElementById(ids.slotListId);
    const textarea = document.getElementById(ids.namesTextareaId);
    let syncInProgress = false;

    function getSlotCount() {
        if (!countSelect) {
            return null;
        }
        const selected = countSelect.value;
        if (!selected) {
            return null;
        }
        if (selected === 'custom') {
            if (!customInput) {
                return null;
            }
            const customValue = Number.parseInt(customInput.value, 10);
            return Number.isFinite(customValue) && customValue > 0 ? customValue : null;
        }
        const parsed = Number.parseInt(selected, 10);
        return Number.isFinite(parsed) ? parsed : null;
    }

    function updateCustomVisibility() {
        if (!countSelect || !customInput) {
            return;
        }
        const showCustom = countSelect.value === 'custom';
        customInput.style.display = showCustom ? 'block' : 'none';
        if (!showCustom) {
            customInput.value = '';
        }
    }

    function buildSlotRow(index, name) {
        const row = document.createElement('div');
        row.className = 'filterwheel-slot-row';

        const label = document.createElement('span');
        label.className = 'filterwheel-slot-label';
        label.textContent = `Slot ${index}`;

        const select = document.createElement('select');
        select.setAttribute('aria-label', `Slot ${index}`);
        const placeholder = document.createElement('option');
        placeholder.value = '';
        placeholder.textContent = 'Select filter';
        select.appendChild(placeholder);

        FILTERWHEEL_PRESET_OPTIONS.forEach(option => {
            const opt = document.createElement('option');
            opt.value = option.value;
            opt.textContent = option.label;
            select.appendChild(opt);
        });

        const customOpt = document.createElement('option');
        customOpt.value = FILTERWHEEL_CUSTOM_VALUE;
        customOpt.textContent = 'Custom';
        select.appendChild(customOpt);

        const rowCustomInput = document.createElement('input');
        rowCustomInput.type = 'text';
        rowCustomInput.placeholder = 'Custom name';
        rowCustomInput.setAttribute('aria-label', `Slot ${index}, custom name`);

        const resolvedPreset = resolveFilterPreset(name);
        if (resolvedPreset) {
            select.value = resolvedPreset;
        } else if (name) {
            select.value = FILTERWHEEL_CUSTOM_VALUE;
            rowCustomInput.value = name;
        } else {
            select.value = '';
        }

        const updateCustomState = () => {
            const isCustom = select.value === FILTERWHEEL_CUSTOM_VALUE;
            row.classList.toggle('custom-active', isCustom);
            rowCustomInput.disabled = !isCustom;
            if (!isCustom) {
                rowCustomInput.value = '';
            }
        };

        select.addEventListener('change', () => {
            updateCustomState();
            syncNamesFromSlots();
        });

        rowCustomInput.addEventListener('input', () => {
            syncNamesFromSlots();
        });

        updateCustomState();

        row.appendChild(label);
        row.appendChild(select);
        row.appendChild(rowCustomInput);
        return row;
    }

    function renderSlots(slotCount, names) {
        if (!slotList) {
            return;
        }
        slotList.innerHTML = '';
        if (!slotCount || slotCount <= 0) {
            return;
        }
        for (let i = 0; i < slotCount; i += 1) {
            const defaultName = `Filter ${i + 1}`;
            const name = names[i] || defaultName;
            slotList.appendChild(buildSlotRow(i + 1, name));
        }
    }

    function syncNamesFromSlots() {
        if (syncInProgress) {
            return;
        }
        if (!textarea || !slotList) {
            return;
        }
        const rows = Array.from(slotList.querySelectorAll('.filterwheel-slot-row'));
        if (rows.length === 0) {
            return;
        }
        syncInProgress = true;
        const names = rows.map((row, index) => {
            const select = row.querySelector('select');
            const rowCustomInput = row.querySelector('input[type="text"]');
            const selected = select ? select.value : '';
            if (selected === FILTERWHEEL_CUSTOM_VALUE) {
                const customName = rowCustomInput ? rowCustomInput.value.trim() : '';
                return customName || `Filter ${index + 1}`;
            }
            if (selected) {
                return selected;
            }
            return `Filter ${index + 1}`;
        });
        textarea.value = names.join('\n');
        syncInProgress = false;
    }

    function syncSlotsFromTextarea() {
        if (syncInProgress) {
            return;
        }
        if (!textarea || !countSelect) {
            return;
        }
        syncInProgress = true;
        const names = parseFilterNamesInput(textarea.value);
        if (names.length === 0) {
            countSelect.value = '';
            if (customInput) {
                customInput.value = '';
            }
            updateCustomVisibility();
            renderSlots(0, []);
            syncInProgress = false;
            return;
        }
        const countOption = countSelect.querySelector(`option[value="${names.length}"]`);
        if (countOption) {
            countSelect.value = String(names.length);
            if (customInput) {
                customInput.value = '';
            }
        } else {
            countSelect.value = 'custom';
            if (customInput) {
                customInput.value = String(names.length);
            }
        }
        updateCustomVisibility();
        renderSlots(names.length, names);
        syncInProgress = false;
    }

    if (countSelect) {
        updateCustomVisibility();
        countSelect.addEventListener('change', () => {
            updateCustomVisibility();
            const slotCount = getSlotCount();
            if (!slotCount) {
                renderSlots(0, []);
                return;
            }
            renderSlots(slotCount, []);
            syncNamesFromSlots();
        });
    }

    if (customInput) {
        customInput.addEventListener('input', () => {
            if (!countSelect || countSelect.value !== 'custom') {
                return;
            }
            const slotCount = getSlotCount();
            if (!slotCount) {
                renderSlots(0, []);
                return;
            }
            renderSlots(slotCount, []);
            syncNamesFromSlots();
        });
    }

    if (textarea) {
        textarea.addEventListener('input', () => {
            syncSlotsFromTextarea();
        });
    }

    return { syncSlotsFromTextarea };
}

function setFieldGroupEnabled(groupEl, enabled) {
    if (!groupEl) {
        return;
    }
    const fields = groupEl.querySelectorAll('input, select, textarea');
    fields.forEach(field => {
        field.disabled = !enabled;
    });
}

function updateTouptekConfigFields() {
    const deviceTypeSelect = document.getElementById('device-type');
    if (!deviceTypeSelect) {
        return;
    }
    const cameraFields = document.getElementById('touptek-camera-fields');
    const focuserFields = document.getElementById('touptek-focuser-fields');
    const filterwheelFields = document.getElementById('touptek-filterwheel-fields');
    const switchFields = document.getElementById('touptek-switch-fields');
    const deviceType = normalizeDeviceType(deviceTypeSelect.value);
    const isCamera = deviceType === 'camera';
    const isFocuser = deviceType === 'focuser';
    const isFilterWheel = deviceType === 'filterwheel';
    const isSwitch = deviceType === 'switch';
    if (cameraFields) {
        cameraFields.style.display = isCamera ? 'block' : 'none';
        setFieldGroupEnabled(cameraFields, isCamera);
    }
    if (focuserFields) {
        focuserFields.style.display = isFocuser ? 'block' : 'none';
        setFieldGroupEnabled(focuserFields, isFocuser);
    }
    if (filterwheelFields) {
        filterwheelFields.style.display = isFilterWheel ? 'block' : 'none';
        setFieldGroupEnabled(filterwheelFields, isFilterWheel);
    }
    if (switchFields) {
        switchFields.style.display = isSwitch ? 'block' : 'none';
        setFieldGroupEnabled(switchFields, isSwitch);
    }
    // ToupTek has two switch backends selected by switchType: the camera thermal
    // switch (dew heater + fan) and the StellaVita PowerBox (GPIO). Show only the
    // relevant sub-block so hidden fields don't submit.
    const switchTypeSelect = document.getElementById('touptek-switch-type');
    const thermalFields = document.getElementById('touptek-thermal-switch-fields');
    const stellavitaFields = document.getElementById('touptek-stellavita-switch-fields');
    const isThermal = isSwitch && switchTypeSelect && switchTypeSelect.value === 'thermal';
    const isStellavita = isSwitch && !isThermal;
    if (thermalFields) {
        thermalFields.style.display = isThermal ? 'block' : 'none';
        setFieldGroupEnabled(thermalFields, isThermal);
    }
    if (isThermal && document.getElementById('vendor')?.value === 'touptek') {
        touptekThermalPicker.ensureLoaded();
    }
    if (stellavitaFields) {
        stellavitaFields.style.display = isStellavita ? 'block' : 'none';
        setFieldGroupEnabled(stellavitaFields, isStellavita);
    }
}

function updateQhyConfigFields() {
    const deviceTypeSelect = document.getElementById('device-type');
    if (!deviceTypeSelect) {
        return;
    }
    const cameraFields = document.getElementById('qhy-camera-fields');
    const filterwheelFields = document.getElementById('qhy-filterwheel-fields');
    const focuserFields = document.getElementById('qhy-focuser-fields');
    const deviceType = normalizeDeviceType(deviceTypeSelect.value);
    const isCamera = deviceType === 'camera';
    const isFilterWheel = deviceType === 'filterwheel';
    const isFocuser = deviceType === 'focuser';
    if (cameraFields) {
        cameraFields.style.display = isCamera ? 'block' : 'none';
        setFieldGroupEnabled(cameraFields, isCamera);
    }
    if (filterwheelFields) {
        filterwheelFields.style.display = isFilterWheel ? 'block' : 'none';
        setFieldGroupEnabled(filterwheelFields, isFilterWheel);
    }
    if (focuserFields) {
        focuserFields.style.display = isFocuser ? 'block' : 'none';
        setFieldGroupEnabled(focuserFields, isFocuser);
    }
}

function updatePlayerOneConfigFields() {
    const deviceTypeSelect = document.getElementById('device-type');
    if (!deviceTypeSelect) {
        return;
    }
    const cameraFields = document.getElementById('playerone-camera-fields');
    const filterwheelFields = document.getElementById('playerone-filterwheel-fields');
    const switchFields = document.getElementById('playerone-switch-fields');
    const deviceType = normalizeDeviceType(deviceTypeSelect.value);
    const isCamera = deviceType === 'camera';
    const isFilterWheel = deviceType === 'filterwheel';
    const isSwitch = deviceType === 'switch';
    if (cameraFields) {
        cameraFields.style.display = isCamera ? 'block' : 'none';
        setFieldGroupEnabled(cameraFields, isCamera && document.getElementById('vendor')?.value === 'playerone');
    }
    if (filterwheelFields) {
        filterwheelFields.style.display = isFilterWheel ? 'block' : 'none';
        setFieldGroupEnabled(filterwheelFields, isFilterWheel);
    }
    if (switchFields) {
        switchFields.style.display = isSwitch ? 'block' : 'none';
        setFieldGroupEnabled(switchFields, isSwitch);
    }
    if (isSwitch && document.getElementById('vendor')?.value === 'playerone') {
        playerOneThermalPicker.ensureLoaded();
    }
}

function updateZwoConfigFields() {
    const deviceTypeSelect = document.getElementById('device-type');
    const telescopeFields = document.getElementById('zwo-telescope-fields');
    const switchTypeGroup = document.getElementById('zwo-switch-type-group');
    const cameraFields = document.getElementById('zwo-camera-fields');
    const filterwheelFields = document.getElementById('zwo-filterwheel-fields');
    const focuserFields = document.getElementById('zwo-focuser-fields');
    const rotatorFields = document.getElementById('zwo-rotator-fields');
    if (!deviceTypeSelect || !switchTypeGroup) {
        return;
    }
    const deviceType = normalizeDeviceType(deviceTypeSelect.value);
    const isTelescope = deviceType === 'telescope';
    const isCamera = deviceType === 'camera';
    const isSwitch = deviceType === 'switch';
    const isFilterWheel = deviceType === 'filterwheel';
    const isFocuser = deviceType === 'focuser';
    const isRotator = deviceType === 'rotator';

    if (telescopeFields) {
        telescopeFields.style.display = isTelescope ? 'block' : 'none';
        setFieldGroupEnabled(telescopeFields, isTelescope);
    }
    switchTypeGroup.style.display = isSwitch ? 'block' : 'none';

    const switchTypeSelect = document.getElementById('zwo-switch-type');
    const switchTypeValue = switchTypeSelect ? switchTypeSelect.value : 'dewheater';
    const isAsiairSwitch = isSwitch &&
        (switchTypeValue === 'asiair' || switchTypeValue === 'asiair-plus-picm4');
    const isAsiairPlusSwitch = isSwitch && switchTypeValue === 'asiair-plus-rk3568';
    const isDewHeater = isSwitch && !isAsiairSwitch && !isAsiairPlusSwitch;
    if (cameraFields) {
        cameraFields.style.display = isCamera ? 'block' : 'none';
        setFieldGroupEnabled(cameraFields, isCamera && document.getElementById('vendor')?.value === 'zwo');
    }
    if (isCamera && document.getElementById('vendor')?.value === 'zwo') {
        zwoCameraPicker.ensureLoaded();
    }
    const dewHeaterFields = document.getElementById('zwo-dewheater-fields');
    if (dewHeaterFields) {
        dewHeaterFields.style.display = isDewHeater ? 'block' : 'none';
        setFieldGroupEnabled(dewHeaterFields, isDewHeater);
    }
    if (isDewHeater && document.getElementById('vendor')?.value === 'zwo') {
        zwoDewHeaterPicker.ensureLoaded();
    }

    const asiairFields = document.getElementById('zwo-asiair-fields');
    if (asiairFields) {
        asiairFields.style.display = isAsiairSwitch ? 'block' : 'none';
        setFieldGroupEnabled(asiairFields, isAsiairSwitch);
    }

    const asiairPlusFields = document.getElementById('zwo-asiair-plus-fields');
    if (asiairPlusFields) {
        asiairPlusFields.style.display = isAsiairPlusSwitch ? 'block' : 'none';
        setFieldGroupEnabled(asiairPlusFields, isAsiairPlusSwitch);
    }
    if (filterwheelFields) {
        filterwheelFields.style.display = isFilterWheel ? 'block' : 'none';
        setFieldGroupEnabled(filterwheelFields, isFilterWheel);
    }
    if (focuserFields) {
        focuserFields.style.display = isFocuser ? 'block' : 'none';
        setFieldGroupEnabled(focuserFields, isFocuser);
    }
    if (rotatorFields) {
        rotatorFields.style.display = isRotator ? 'block' : 'none';
        setFieldGroupEnabled(rotatorFields, isRotator);
    }
}

document.getElementById('device-form').addEventListener('submit', async function(e) {
    e.preventDefault();
    if (savingForm === openForm) {
        return;
    }
    clearFieldErrors(this);

    const formData = new FormData(this);
    const deviceData = {
        deviceType: formData.get('deviceType'),
        deviceNumber: parseInt(formData.get('deviceNumber')),
        vendor: formData.get('vendor'),
        connectionType: formData.get('connectionType'),
    };

    let pickedCamera = false;
    const normalizedType = normalizeDeviceType(deviceData.deviceType);
    const descriptor = catalogData?.find(entry =>
        entry.vendor === deviceData.vendor && entry.deviceType === normalizedType);
    if (!descriptor) {
        showFieldError('vendor', 'The Device Catalog is unavailable for this device. Reload the form before saving.');
        return;
    }
    const fields = readFormFields().filter(field =>
        field.vendor === descriptor.vendor && field.deviceType === normalizedType);
    const valuesById = {};
    for (const field of fields) {
        if (field.save === 'dom') {
            const element = document.getElementById(field.id);
            valuesById[field.id] = field.control === 'checkbox' ? element?.checked : element?.value;
        } else {
            valuesById[field.id] = field.control === 'checkbox' ? formData.has(field.name) : formData.get(field.name);
        }
    }
    Object.assign(deviceData, saveAssignments(descriptor, fields, valuesById));

    if (deviceData.vendor === 'ioptron' && normalizedType === 'switch') {
        const dc1Pwm = formData.get('ioptronPortPwm1') === 'on';
        const dc2Pwm = formData.get('ioptronPortPwm2') === 'on';
        // Always emit the positional overlay on the fixed DC3/DC1/DC2 layout
        // (index 0 is the always-on DC3 pass-through, 1 = DC1, 2 = DC2) so any
        // per-port config is not dropped on a re-save with PWM un-ticked.
        deviceData.ports = [
            {},
            { pwm: dc1Pwm },
            { pwm: dc2Pwm },
        ];
    } else if (deviceData.vendor === 'ioptron' && normalizedType === 'filterwheel') {
        if (deviceData.connectionType !== 'serial') {
            const wheelIndex = readOptionalNumber(formData, 'ioptronFilterwheelIndex');
            deviceData.filterwheelIndex = wheelIndex !== null ? wheelIndex : 0;
        }
    } else if (deviceData.vendor === 'ioptron' && normalizedType === 'focuser') {
        if (deviceData.connectionType !== 'serial') {
            deviceData.focuserIndex = parseInt(formData.get('ioptronIeafFocuserIndex')) || 0;
        }
    } else if (deviceData.vendor === 'ioptron' && normalizedType === 'telescope') {
        if (deviceData.connectionType === 'network' && deviceData.host) {
            deviceData.tcpPort = parseInt(formData.get('ioptronTcpPort')) || 4030;
        }
        if (!applyOpticsMm(formData, deviceData, 'apertureDiameter', 'focalLength')) {
            return;
        }
    } else if (deviceData.vendor === 'synscan') {
        deviceData.alignmentMode = normalizeAlignmentMode(formData.get('synscanAlignmentMode'));
        if (!applyOpticsMm(formData, deviceData, 'synscanApertureDiameter', 'synscanFocalLength')) {
            return;
        }
    } else if (deviceData.vendor === 'skywatcher' && normalizedType === 'telescope') {
        if (!applyOpticsMm(formData, deviceData, 'skywatcherApertureDiameter', 'skywatcherFocalLength')) {
            return;
        }

        // open-astro#274: both are mandatory for this driver. The mount stores
        // no site of its own, so leaving them blank used to collapse to 0.0 and
        // put a southern rig on northern pointing math. The server rejects the
        // same config; this fails fast with a clearer message than a round trip.
        //
        // Deliberately checked here rather than with a `required` attribute on
        // the inputs: the vendor sections are hidden with display:none, which
        // does not exempt a control from constraint validation. A required
        // field inside the hidden skywatcher section would block submitting
        // the form for EVERY other vendor, with the browser silently refusing
        // to submit because it cannot focus the offending control.
        if (deviceData.siteLatitude == null || deviceData.siteLongitude == null) {
            showFieldError(deviceData.siteLatitude == null ? 'skywatcherSiteLatitude' : 'skywatcherSiteLongitude',
                'Site latitude and longitude are required for the Sky-Watcher direct driver. ' +
                'The mount stores no site of its own, and tracking direction, guide sign and ' +
                'pier side all depend on which hemisphere it is in.');
            return;
        }
        deviceData.backlashStepsRA = Math.max(0, parseInt(formData.get('skywatcherBacklashStepsRA'), 10) || 0);
        deviceData.backlashStepsDec = Math.max(0, parseInt(formData.get('skywatcherBacklashStepsDec'), 10) || 0);
        const skywatcherLearnSite = document.getElementById('skywatcher-learn-site-from-client');
        if (skywatcherLearnSite) {
            deviceData.learnSiteFromClient = skywatcherLearnSite.checked;  // open-astro#444
        }
    } else if (deviceData.vendor === 'onstep' && normalizedType === 'telescope') {
        if (!applyOpticsMm(formData, deviceData, 'onstepApertureDiameter', 'onstepFocalLength')) {
            return;
        }
    } else if (deviceData.vendor === 'rainbowastro' && normalizedType === 'telescope') {
        if (!applyOpticsMm(formData, deviceData, 'rainbowastroApertureDiameter', 'rainbowastroFocalLength')) {
            return;
        }
    } else if (deviceData.vendor === 'celestron' && normalizedType === 'focuser') {
        // Focus motor's own USB port: fixed 9600 baud, explicit port only (issue #896).
        if (!deviceData.portPath) {
            showFieldError('celestronFocuserPortPath', 'A serial port is required for the Celestron focus motor.');
            return;
        }
    } else if (deviceData.vendor === 'celestron' && normalizedType === 'switch') {
        // Smart DewHeater Controller: auto-detect, or an explicit USB port.
        if (deviceData.connectionType === 'serial' && !deviceData.portPath) {
            showFieldError('celestronDewPortPath', 'A serial port is required for manual connection.');
            return;
        }
    } else if (deviceData.vendor === 'celestron') {
        deviceData.connectionType = deviceData.protocol === 'cgx-aux'
            ? cgxConnectionType(formData.get('celestronConnectionType'))
            : (formData.get('celestronConnectionType') || 'auto');
        deviceData.alignmentMode = normalizeAlignmentMode(formData.get('celestronAlignmentMode'));
        if (deviceData.connectionType === 'serial') {
            deviceData.portPath = formData.get('celestronPortPath');
            if (deviceData.protocol !== 'cgx-aux') {
                deviceData.baudRate = parseInt(formData.get('celestronBaudRate')) || 9600;
            }
        } else if (deviceData.connectionType === 'network') {
            deviceData.host = (formData.get('celestronHost') || '').trim();
            deviceData.tcpPort = parseInt(formData.get('celestronTcpPort')) || 2000;
        }
        if (deviceData.protocol === 'cgx-aux') {
            const latitude = readOptionalNumber(formData, 'celestronSiteLatitude');
            const longitude = readOptionalNumber(formData, 'celestronSiteLongitude');
            if (latitude === null || longitude === null) {
                showFieldError(latitude === null ? 'celestronSiteLatitude' : 'celestronSiteLongitude',
                    'Site latitude and longitude are required for the direct CGX (USB or WiFi). Enter both coordinates to identify the hemisphere and calculate pointing.');
                return;
            }
            deviceData.siteLatitude = latitude;
            deviceData.siteLongitude = longitude;
            const elevation = readOptionalNumber(formData, 'celestronSiteElevation');
            if (elevation !== null) deviceData.siteElevation = elevation;
        }
        // "auto" needs no connection fields - port is discovered at startup

        if (!applyOpticsMm(formData, deviceData, 'celestronApertureDiameter', 'celestronFocalLength')) {
            return;
        }
        // #2818: NexStar only; the CGX backend refuses every Command* string.
        deviceData.allowRawMotionCommands = deviceData.protocol !== 'cgx-aux' && formData.has('celestronAllowRawMotionCommands');
    } else if (deviceData.vendor === 'bisque') {
        if (!applyOpticsMm(formData, deviceData, 'bisqueApertureDiameter', 'bisqueFocalLength')) {
            return;
        }
    } else if (deviceData.vendor === 'zwo') {
        if (normalizedType === 'telescope') {
            deviceData.connectionType = formData.get('zwoMountConnectionType') || 'serial';
            if (deviceData.connectionType === 'serial') {
                deviceData.portPath = formData.get('zwoMountPortPath');
                deviceData.baudRate = parseInt(formData.get('zwoMountBaudRate')) || 9600;
            } else {
                deviceData.host = formData.get('zwoMountHost');
                deviceData.tcpPort = parseInt(formData.get('zwoMountTcpPort')) || 4030;
            }
            if (!applyOpticsMm(formData, deviceData, 'zwoMountApertureDiameter', 'zwoMountFocalLength')) {
                return;
            }
            const zwoMountLearnSite = document.getElementById('zwo-mount-learn-site-from-client');
            if (zwoMountLearnSite) {
                deviceData.learnSiteFromClient = zwoMountLearnSite.checked;  // open-astro#444
            }
        }
        if (normalizedType === 'switch') {
            const switchType = formData.get('switchType');
            if (deviceData.vendor === 'zwo' &&
                (switchType === 'asiair' || switchType === 'asiair-plus-picm4')) {
                const gpioChip = formData.get('asiairGpioChip');
                if (gpioChip) {
                    deviceData.gpioChip = gpioChip;
                }
                const pwmFreq = Number.parseInt(formData.get('asiairPwmFrequency'), 10);
                if (!Number.isNaN(pwmFreq)) {
                    deviceData.pwmFrequencyHz = pwmFreq;
                }
                const asiairGpios = [0, 1, 2, 3].map((i) => Number.parseInt(formData.get('asiairPortGpio' + i), 10));
                const duplicateGpio = asiairDuplicateGpioError(asiairGpios);
                if (duplicateGpio) {
                    // Shown at the later of the two ports, the one that repeats a line.
                    showFieldError('asiairPortGpio' + Math.max(asiairRepeatedGpioPort(asiairGpios), 0), duplicateGpio);
                    return;
                }
                const ports = [];
                for (let i = 0; i < 4; i += 1) {
                    const name = formData.get('asiairPortName' + i);
                    const gpio = Number.parseInt(formData.get('asiairPortGpio' + i), 10);
                    if (Number.isNaN(gpio)) {
                        continue;
                    }
                    ports.push({
                        name: name || ('Port ' + (i + 1)),
                        gpio: gpio,
                        pwm: formData.get('asiairPortPwm' + i) === 'on',
                    });
                }
                if (ports.length > 0) {
                    deviceData.ports = ports;
                }
                deviceData.powerOnState = formData.get('asiairPowerOnState') || 'leave';
            }
            if (deviceData.vendor === 'zwo' && switchType === 'asiair-plus-rk3568') {
                const devicePath = formData.get('asiairPlusDevicePath');
                if (devicePath) {
                    deviceData.devicePath = devicePath;
                }
                // pwmFrequencyHz is no longer collected from the form - the
                // driver auto-sets it to 50 Hz (matching what ZWO's stock
                // daemon actually uses) for soft-PWM. Any value already in
                // the persisted config still takes effect via the router,
                // but the UI doesn't surface it.
                const plusPorts = [];
                for (let i = 0; i < 4; i += 1) {
                    const name = formData.get('asiairPlusPortName' + i);
                    plusPorts.push({
                        name: name || ('Port ' + (i + 1)),
                        pwm: formData.get('asiairPlusPortPwm' + i) === 'on',
                    });
                }
                deviceData.ports = plusPorts;
                deviceData.powerOnState = formData.get('asiairPlusPowerOnState') || 'leave';
            }
        }
        if (normalizedType === 'camera' || normalizedType === 'switch') {
            for (const key of ['cameraIndex', 'cameraId']) {
                const raw = formData.get(key);
                if (raw == null || raw === '') continue;
                const selector = normalizedType === 'camera' ? Number(raw) : Number.parseInt(raw, 10);
                if (Number.isFinite(selector)) deviceData[key] = selector;
            }
            if (normalizedType === 'camera') {
                const zwoCamera = zwoCameraPicker.read();
                if (!zwoCamera) {
                    showFieldError(zwoCameraPicker.field, zwoCameraPicker.missingMessage);
                    return;
                }
                if (zwoCamera.manual) {
                    Object.assign(deviceData, zwoCameraIdentityFields(formData));
                } else {
                    pickedCamera = true;
                    // The picked (or kept) binding replaces the index and ID boxes.
                    delete deviceData.cameraIndex;
                    delete deviceData.cameraId;
                    Object.assign(deviceData, zwoCamera);
                }
                try {
                    const bandwidth = zwoUsbBandwidth(formData.get('zwoUsbBandwidth'));
                    if (bandwidth !== undefined) deviceData.usbBandwidth = bandwidth;
                } catch (error) {
                    showFieldError('zwoUsbBandwidth', error.message);
                    return;
                }
            }
            if (normalizedType === 'switch' && (formData.get('switchType') || 'dewheater') === 'dewheater') {
                const dewCamera = zwoDewHeaterPicker.read();
                if (!dewCamera) {
                    showFieldError(zwoDewHeaterPicker.field, zwoDewHeaterPicker.missingMessage);
                    return;
                }
                Object.assign(deviceData, dewCamera);
                // The pick replaces a legacy cameraId binding: the server binds a
                // cameraId with no serial by that id and ignores the index.
                delete deviceData.cameraId;
            }
        }
    } else if (deviceData.vendor === 'qhy' && normalizedType === 'focuser') {
        if (deviceData.connectionType !== 'serial') {
            deviceData.focuserIndex = parseInt(formData.get('qhyFocuserIndex')) || 0;
        }
    } else if (deviceData.vendor === 'qhy' && normalizedType === 'filterwheel' && deviceData.wheelType === 'cfw3-usb') {
        // Standalone CFW3 on its own CP2102 serial port, fixed 9600 baud.
        if (deviceData.connectionType !== 'serial') {
            deviceData.filterwheelIndex = readOptionalNumber(formData, 'qhyCfw3FilterwheelIndex') ?? 0;
        }
    } else if (deviceData.vendor === 'qhy' && (normalizedType === 'camera' || normalizedType === 'filterwheel')) {
        // An integrated CFW selects its camera the same way as the camera form.
        const prefix = normalizedType === 'camera' ? 'qhyCamera' : 'qhyCfwCamera';
        const cameraId = (formData.get(`${prefix}Id`) || '').trim();
        if (cameraId) {
            deviceData.cameraId = cameraId;
        } else {
            deviceData.cameraIndex = readOptionalNumber(formData, `${prefix}Index`) ?? 0;
        }
    } else if (deviceData.vendor === 'ifr') {
        // Both halves carry the same fields under their own prefixed names (the FormData collision rule).
        const prefix = normalizedType === 'rotator' ? 'ifrRotator' : 'ifrFocuser';
        if (deviceData.connectionType !== 'serial') {
            const ifrIndex = readOptionalNumber(formData, `${prefix}Index`);
            deviceData.ifrIndex = ifrIndex !== null ? ifrIndex : 0;
        }
    } else if (deviceData.vendor === 'svbony' && normalizedType === 'switch') {
        if (deviceData.connectionType !== 'serial') {
            const sv241Index = readOptionalNumber(formData, 'svbonySv241Index');
            deviceData.sv241Index = sv241Index !== null ? sv241Index : 0;
        }
    } else if (deviceData.vendor === 'svbony' && normalizedType === 'focuser') {
        if (deviceData.connectionType !== 'serial') {
            const sv242Index = readOptionalNumber(formData, 'svbonySv242Index');
            deviceData.sv242Index = sv242Index !== null ? sv242Index : 0;
        }
    } else if (deviceData.vendor === 'primalucelab') {
        // Both halves carry the same fields under their own prefixed names (the FormData collision rule).
        const prefixes = {
            rotator: 'primaluceRotator',
            observingconditions: 'primaluceEcco',
            covercalibrator: 'primaluceAlto',
        };
        const prefix = prefixes[normalizedType] || 'primaluceFocuser';
        if (deviceData.connectionType !== 'serial') {
            const primaluceIndex = readOptionalNumber(formData, `${prefix}Index`);
            deviceData.primaluceIndex = primaluceIndex !== null ? primaluceIndex : 0;
        }
    } else if (deviceData.vendor === 'touptek' && normalizedType === 'switch') {
        if (deviceData.switchType === 'thermal') {
            // Camera thermal switch: dew heater + fan, sharing the camera's SDK
            // connection. ToupTek lists no serial, so a picked camera is an index
            // (the server learns its serial at the first connect, #4124) and the
            // saved one keeps the serial it learned.
            const thermalCamera = touptekThermalPicker.read();
            if (!thermalCamera) {
                showFieldError(touptekThermalPicker.field, touptekThermalPicker.missingMessage);
                return;
            }
            Object.assign(deviceData, thermalCamera);
        } else {
            const portPwm = [0, 1, 2, 3].map(function(i) {
                return formData.get('touptekPortPwm' + i) === 'on';
            });
            // Always emit the positional ports overlay (even all-false) so any
            // per-port config carried in the saved device (e.g. names) is not
            // dropped on a re-save with every PWM box un-ticked.
            deviceData.ports = portPwm.map(function(pwm) {
                return { pwm: pwm };
            });
        }
    } else if (deviceData.vendor === 'touptek') {
        if (normalizedType === 'focuser') {
            if (!deviceData.focuserId) {
                const touptekFocuserIndex = readOptionalNumber(formData, 'touptekFocuserIndex');
                deviceData.focuserIndex = touptekFocuserIndex !== null ? touptekFocuserIndex : 0;
            }
        } else if (normalizedType === 'filterwheel') {
            if (!deviceData.filterwheelId) {
                const touptekWheelIndex = readOptionalNumber(formData, 'touptekFilterwheelIndex');
                deviceData.filterwheelIndex = touptekWheelIndex !== null ? touptekWheelIndex : 0;
            }
        }
    } else if (deviceData.vendor === 'playerone' && normalizedType === 'switch') {
        const thermalCamera = playerOneThermalPicker.read();
        if (!thermalCamera) {
            showFieldError(playerOneThermalPicker.field, playerOneThermalPicker.missingMessage);
            return;
        }
        Object.assign(deviceData, thermalCamera);
    } else if (deviceData.vendor === 'openweather') {
        // Issue #3195: an empty key keeps the one stored on the server.
        deviceData.apiKey = formData.get('openweatherApiKey') || '';
    } else if (deviceData.vendor === 'gemini' && normalizedType === 'switch') {
        deviceData.switchType = 'pdh-adv3';
        if (deviceData.connectionType === 'auto') {
            const hubIndex = readOptionalNumber(formData, 'geminiPdhIndex');
            deviceData.hubIndex = hubIndex !== null ? hubIndex : 0;
        }
    } else if (deviceData.vendor === 'gemini' && normalizedType === 'covercalibrator') {
        const geminiFlatPanelModelEl = document.getElementById('gemini-flatpanel-model');
        const modelValue = geminiFlatPanelModelEl ? geminiFlatPanelModelEl.value : 'lite';
        const isV2 = modelValue === 'v2';
        const isPro = modelValue === 'pro';
        deviceData.flatPanelModel = isPro ? 'pro' : (isV2 ? 'v2' : 'lite');
        if (isPro) {
            const geminiFlatPanelProConnType = document.getElementById('gemini-flatpanel-pro-connection-type');
            deviceData.connectionType = geminiFlatPanelProConnType ? geminiFlatPanelProConnType.value : 'auto';
            if (deviceData.connectionType === 'auto') {
                const panelIndex = readOptionalNumber(formData, 'geminiFlatPanelProIndex');
                deviceData.panelIndex = panelIndex !== null ? panelIndex : 0;
            } else if (deviceData.connectionType === 'serial') {
                deviceData.portPath = formData.get('geminiFlatPanelProPortPath') || '';
                const baudRate = readOptionalNumber(formData, 'geminiFlatPanelProBaudRate');
                if (baudRate !== null) {
                    deviceData.baudRate = baudRate;
                }
            }
        } else if (isV2) {
            const geminiFlatPanelV2ConnType = document.getElementById('gemini-flatpanel-v2-connection-type');
            deviceData.connectionType = geminiFlatPanelV2ConnType ? geminiFlatPanelV2ConnType.value : 'auto';
            if (deviceData.connectionType === 'auto') {
                const panelIndex = readOptionalNumber(formData, 'geminiFlatPanelV2Index');
                deviceData.panelIndex = panelIndex !== null ? panelIndex : 0;
            } else if (deviceData.connectionType === 'serial') {
                deviceData.portPath = formData.get('geminiFlatPanelV2PortPath') || '';
                const baudRate = readOptionalNumber(formData, 'geminiFlatPanelV2BaudRate');
                if (baudRate !== null) {
                    deviceData.baudRate = baudRate;
                }
            }
        } else {
            const geminiFlatPanelConnType = document.getElementById('gemini-flatpanel-connection-type');
            deviceData.connectionType = geminiFlatPanelConnType ? geminiFlatPanelConnType.value : 'auto';
            if (deviceData.connectionType === 'auto') {
                const panelIndex = readOptionalNumber(formData, 'geminiFlatPanelIndex');
                deviceData.panelIndex = panelIndex !== null ? panelIndex : 0;
            } else if (deviceData.connectionType === 'serial') {
                deviceData.portPath = formData.get('geminiFlatPanelPortPath') || '';
                const baudRate = readOptionalNumber(formData, 'geminiFlatPanelBaudRate');
                if (baudRate !== null) {
                    deviceData.baudRate = baudRate;
                }
            }
        }
    } else if (deviceData.vendor === 'gemini') {
        if (deviceData.connectionType === 'auto') {
            const focuserIndex = readOptionalNumber(formData, 'geminiFocuserIndex');
            deviceData.focuserIndex = focuserIndex !== null ? focuserIndex : 0;
        }
    } else if (deviceData.vendor === 'wandererastro' && normalizedType === 'filterwheel') {
        if (deviceData.connectionType === 'auto') {
            const wheelIndex = readOptionalNumber(formData, 'wandererastroFilterwheelIndex');
            deviceData.wandererFilterwheelIndex = wheelIndex !== null ? wheelIndex : 0;
        }
    } else if (deviceData.vendor === 'wandererastro' && normalizedType === 'rotator') {
        if (deviceData.connectionType === 'auto') {
            const rotatorIndex = readOptionalNumber(formData, 'wandererastroRotatorIndex');
            deviceData.rotatorIndex = rotatorIndex !== null ? rotatorIndex : 0;
        }
    } else if (deviceData.vendor === 'wandererastro' && normalizedType === 'switch') {
        deviceData.switchType = 'wandererbox-pro-v3';
        if (deviceData.connectionType === 'auto') {
            const boxIndex = readOptionalNumber(formData, 'wandererastroBoxIndex');
            deviceData.boxIndex = boxIndex !== null ? boxIndex : 0;
        }
    } else if (deviceData.vendor === 'wandererastro') {
        if (deviceData.connectionType === 'auto') {
            const coverIndex = readOptionalNumber(formData, 'wandererastroCoverIndex');
            deviceData.coverIndex = coverIndex !== null ? coverIndex : 0;
        }
    } else if (deviceData.vendor === 'deepskydad') {
        if (deviceData.connectionType !== 'serial') {
            const panelIndex = readOptionalNumber(formData, 'deepskydadPanelIndex');
            deviceData.panelIndex = panelIndex !== null ? panelIndex : 0;
        }
    } else if (deviceData.vendor === 'pegasusastro') {
        if (deviceData.connectionType !== 'serial') {
            const rotatorIndex = readOptionalNumber(formData, 'pegasusastroRotatorIndex');
            deviceData.rotatorIndex = rotatorIndex !== null ? rotatorIndex : 0;
        }
    } else if (deviceData.vendor === 'astroasis') {
        if (!deviceData.hidPath) {
            const astroasisFocuserIndex = readOptionalNumber(formData, 'astroasisFocuserIndex');
            deviceData.focuserIndex = astroasisFocuserIndex !== null ? astroasisFocuserIndex : 0;
        }
    }

    // The checks above say more about their own fields; this one covers every other.
    const empty = firstEmptyField(descriptor.vendor, normalizedType);
    if (empty) {
        showFieldError(empty.element, 'Fill in the ' + empty.name + '.');
        return;
    }

    const messageDiv = document.getElementById('form-message');
    messageDiv.style.display = 'none';

    const form = openForm;
    savingForm = form;
    drawSubmitButton();
    // Under the button, or as a toast once the user has gone elsewhere.
    const showNotSaved = text => {
        if (form !== openForm || !addPageIsOpen()) {
            showToast(text, 'error');
            return;
        }
        messageDiv.style.display = 'block';
        messageDiv.className = 'message error';
        messageDiv.textContent = text;
    };
    try {
        const isEditing = this.dataset.editing === 'true';
        if (isEditing && this.dataset.originalUniqueId) {
            deviceData.uniqueId = this.dataset.originalUniqueId;
        }
        if (isEditing) {
            // One request replaces the device, which also may get another type
            // or number: a refused edit leaves the saved device as it was.
            const originalDeviceNumber = Number.parseInt(this.dataset.originalDeviceNumber, 10);
            if (!Number.isNaN(originalDeviceNumber)) {
                deviceData.replaces = {
                    deviceType: this.dataset.originalDeviceType || deviceData.deviceType,
                    deviceNumber: originalDeviceNumber
                };
                if (this.cameraEdit) applyCameraEdit(this.cameraEdit, deviceData, this.dataset.originalUniqueId, fields, valuesById, pickedCamera);
            }
        }

        const response = await fetch(API_BASE + '/management/v1/configuredevice', {
            method: 'POST',
            headers: {
                'Content-Type': 'application/json',
            },
            body: JSON.stringify(deviceData)
        });

        const result = await response.json();
        if (result.ErrorNumber === 0) {
            if (form === openForm) {
                const goOn = addPageIsOpen();
                resetDeviceForm();
                if (goOn) {
                    showTab('devices');
                }
            }
            showDeviceChange(isEditing ? 'Changes applied.' : 'Device added.', result.Value);
            loadDevices();
        } else {
            showNotSaved(`Not saved: ${result.ErrorMessage}`);
        }
    } catch (error) {
        showNotSaved(`No answer from this box: ${error.message}`);
    } finally {
        if (savingForm === form) {
            savingForm = 0;
            drawSubmitButton();
        }
    }
});

function addPageIsOpen() {
    return document.getElementById('configure-tab').classList.contains('active');
}

document.getElementById('device-form').addEventListener('reset', function() {
    setEditMode(false);
});

// Utility functions
function parseResponseValue(value) {
    if (value === undefined || value === null) {
        return null;
    }
    // The server returns the Alpaca "Value" as structured JSON, so an object or
    // array arrives ready to use. Only attempt to parse a string when it clearly
    // encodes a JSON object/array - this keeps backward compatibility with an
    // older server that double-encoded structured payloads as a string, while
    // never coercing a plain scalar string (e.g. a "12345" serial or "true"
    // text property) into a number/boolean.
    if (typeof value === 'string') {
        const trimmed = value.trim();
        if (trimmed.startsWith('{') || trimmed.startsWith('[')) {
            try {
                return JSON.parse(trimmed);
            } catch (e) {
                return value;
            }
        }
        return value;
    }
    return value;
}

// Label and value rows; `rows` holds [label, value] pairs, and a pair without a value is left out.
function deviceFactsHtml(rows) {
    const shown = rows.filter(([, value]) => value !== undefined && value !== null && value !== '');
    return shown.length === 0 ? '' : `<dl class="facts">${shown.map(([label, value]) =>
        `<div><dt>${escapeHtml(label)}</dt><dd>${escapeHtml(value)}</dd></div>`).join('')}</dl>`;
}

// A vendor as the Add form names it.
function vendorName(vendor) {
    const key = String(vendor || '').toLowerCase();
    const option = key && Array.from(document.getElementById('vendor').options).find(o => o.value === key);
    return option ? option.textContent : vendor;
}

// The saved settings of a device, first those that say how it is connected. The
// labels and the names of the choices are read off the vendor's part of the
// form, so the page and the form use the same words.
function renderDeviceSettings(config) {
    if (!config || typeof config !== 'object') {
        return '';
    }

    const first = ['connectionType', 'portPath', 'baudRate', 'host', 'tcpPort', 'synscanVersion', 'alignmentMode',
        'cameraIndex', 'cameraId', 'filterwheelIndex', 'filterwheelId', 'filterNames', 'focuserIndex', 'focuserId',
        'rotatorIndex', 'rotatorId', 'responseTimeoutMs'];
    const vendor = String(config.vendor || '').toLowerCase();
    const deviceType = normalizeDeviceType(config.deviceType);
    const fields = Array.from(document.querySelectorAll('#device-form [data-config-key]')).filter(element => {
        const vendorScope = element.closest('[data-vendor]');
        const typeScope = element.closest('[data-device-type]');
        return vendorScope && vendorScope.dataset.vendor === vendor && typeScope && typeScope.dataset.deviceType === deviceType;
    });
    // The iMate's saved ports carry no names; the list is by place.
    const portNames = vendor === 'ioptron' && deviceType === 'switch' ? IMATE_PORT_NAMES : [];
    const row = key => {
        const mapped = fields.filter(element => element.dataset.configKey === key);
        const label = mapped.map(element => element.labels && element.labels[0]).find(Boolean);
        const choice = mapped.flatMap(element => Array.from(element.options || [])).find(o => o.value === String(config[key]));
        return [settingLabel(label ? label.textContent : humanizeSettingKey(key)),
            key === 'filterNames' ? formatFilterNamesShort(config[key])
                : key === 'ports' && Array.isArray(config[key]) ? listSettingText(config[key], portNames)
                : SETTING_CHOICES[key + ' ' + config[key]]
                    || (choice && key !== 'baudRate' ? choice.textContent : formatConfigSettingValue(key, config[key]))];
    };

    // Optics are stored in metres (Alpaca/ASCOM units) but always shown in mm.
    const apertureDiameter = Number(config.apertureDiameter);
    const optics = [
        ['Aperture (mm)', opticsMetersToMm(config.apertureDiameter)],
        ['Focal length (mm)', opticsMetersToMm(config.focalLength)],
        ['Aperture area (m²)', apertureDiameter > 0 ? (Math.PI * (apertureDiameter / 2) ** 2).toFixed(6) : ''],
    ];
    const rest = Object.keys(config).filter(key => !first.includes(key) && deviceSettingShown(key)).sort();
    return deviceFactsHtml([...first.map(row), ...optics, ...rest.map(row)]);
}

// Short words for the choices whose form text also explains when to pick them.
const SETTING_CHOICES = {
    'connectionType auto': 'Auto-detect',
    'connectionType serial': 'Serial/USB',
    'connectionType network': 'Network/WiFi',
};

const SITE_COORDINATE_KEYS = new Set(['siteLatitude', 'siteLongitude']);

function formatConfigSettingValue(key, value) {
    if (SITE_COORDINATE_KEYS.has(key)) {
        const site = formatSiteCoordinate(value);
        if (site !== null) {
            return site;
        }
    }
    return formatSettingValue(value);
}

function formatSettingValue(value) {
    if (typeof value === 'boolean') {
        return value ? 'Yes' : 'No';
    }
    if (Array.isArray(value)) {
        return listSettingText(value);
    }
    if (value && typeof value === 'object') {
        try {
            return JSON.stringify(value);
        } catch (e) {
            return String(value);
        }
    }
    return value !== undefined && value !== null ? value.toString() : '';
}

function humanizeSettingKey(key) {
    return key
        .replace(/[_-]+/g, ' ')
        .replace(/([a-z0-9])([A-Z])/g, '$1 $2')
        .replace(/^\w/, match => match.toUpperCase());
}

// Escapes for BOTH element content and (quoted) attribute values: quotes are
// escaped too, so interpolating into a "..."/'...' HTML attribute cannot break
// out of it. Never interpolate untrusted text into an UNQUOTED attribute or an
// inline event handler regardless.
function escapeHtml(text) {
    return String(text)
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;')
        .replace(/"/g, '&quot;')
        .replace(/'/g, '&#39;');
}

// Issue #1764 item 6: the menu's Night button. The <head> script has
// already applied a stored choice; this keeps the button in step and saves a change.
function initThemeToggle() {
    const button = document.getElementById('theme-toggle');
    if (!button) {
        return;
    }
    const root = document.documentElement;
    let storage = null;
    try {
        storage = window.localStorage;
    } catch (e) {
        // Blocked site data: the toggle still works for this page.
    }
    button.setAttribute('aria-pressed', root.getAttribute('data-theme') === 'night' ? 'true' : 'false');
    button.addEventListener('click', () => {
        setNightTheme(root, button, storage, root.getAttribute('data-theme') !== 'night');
    });
}

// The rig's lines are the foot of the side menu, and on a narrow screen the foot
// of the page (style.css): there they follow the page in the markup too, so that
// Tab reaches a link in them last and does not jump down and up again.
const narrowPage = window.matchMedia('(max-width: 900px)');

function placeRigLines() {
    document.querySelector(narrowPage.matches ? '.shell' : '.side-foot').append(document.querySelector('.rig'));
}

// Initialize on page load
document.addEventListener('DOMContentLoaded', function() {
    placeRigLines();
    narrowPage.addEventListener('change', placeRigLines);
    initThemeToggle();
    initTabs();
    initDevicesPage();
    ensureCatalog();
    loadDevices();
    startDeviceStatusPoll();
    const serverClock = document.getElementById('server-clock');
    serverClock.addEventListener('click', showServerClockError);
    serverClock.addEventListener('keydown', showServerClockError);
    refreshServerClockOffset();
    setInterval(updateServerClock, 1000);
    setInterval(refreshServerClockOffset, 60000);
    initSettingFields();
    initChannelButtons();
    wifiInit();
    keepSectionInView(refreshServerInfo());
    // After the menu's own listeners, which have opened the page by then.
    boxPageOpen = document.getElementById('server-tab').classList.contains('active');
    document.addEventListener('click', noticeBoxPage);
    window.addEventListener('hashchange', noticeBoxPage);
    updateVendorOptions();

    new IntersectionObserver((entries, observer) => {
        if (entries.some(entry => entry.isIntersecting)) {
            observer.disconnect();
            logsSeen = true;
            openNewestLog();
        }
    }, { rootMargin: '0px 0px -25% 0px' }).observe(document.getElementById('logging-section'));
    document.getElementById('log-files-refresh').addEventListener('click', refreshLogs);
    document.getElementById('log-files-older').addEventListener('click', toggleOlderLogFiles);
    document.getElementById('log-files-delete-all').addEventListener('click', deleteAllLogFiles);
    document.getElementById('log-file-viewer-close').addEventListener('click', () => {
        const row = logFileRow(viewedLogFile);
        clearLogFileViewer();
        row?.querySelector('button').focus();
    });
});

// ---------------------------------------------------------------------------
// Info buttons + bottom info sheet (shared pattern with OpenAstro Ara).
// Markup-driven: any <button class="info-btn" data-info-title="..."
// data-info-text="..."> opens the sheet. One sheet instance for the page.

function ensureInfoSheet() {
    let sheet = document.getElementById('info-sheet');
    if (sheet) return sheet;
    sheet = document.createElement('div');
    sheet.id = 'info-sheet';
    sheet.className = 'info-sheet';
    sheet.tabIndex = -1;
    sheet.setAttribute('role', 'dialog');
    sheet.setAttribute('aria-labelledby', 'info-sheet-title');
    sheet.setAttribute('aria-describedby', 'info-sheet-body');
    sheet.innerHTML =
        '<div class="info-sheet-header">' +
        '<span class="info-sheet-icon">&#9432;</span>' +
        '<span class="info-sheet-title" id="info-sheet-title"></span>' +
        '<button class="info-sheet-close" type="button" aria-label="Close">&#10005;</button>' +
        '</div>' +
        '<div class="info-sheet-body" id="info-sheet-body"></div>';
    document.body.appendChild(sheet);
    sheet.querySelector('.info-sheet-close').addEventListener('click', closeInfoSheet);
    document.addEventListener('click', (e) => {
        if (sheet.classList.contains('open') && !sheet.contains(e.target) &&
            !e.target.closest('.info-btn')) {
            closeInfoSheet();
        }
    });
    document.addEventListener('keydown', (e) => {
        if (e.key === 'Escape') closeInfoSheet();
    });
    return sheet;
}

// The info button that opened the sheet, which takes the focus back when it closes.
let infoSheetButton = null;

function openInfoSheet(title, text, button) {
    const sheet = ensureInfoSheet();
    document.getElementById('info-sheet-title').textContent = title;
    document.getElementById('info-sheet-body').textContent = text;
    sheet.classList.add('open');
    infoSheetButton = button;
    // A screen reader then reads the sheet, and Tab goes to its Close button.
    sheet.focus({ preventScroll: true });
}

function closeInfoSheet() {
    const sheet = document.getElementById('info-sheet');
    if (!sheet || !sheet.classList.contains('open')) return;
    // Not after a press somewhere else, which has moved the focus there.
    if (sheet.contains(document.activeElement)) infoSheetButton.focus({ preventScroll: true });
    sheet.classList.remove('open');
}

document.addEventListener('click', (e) => {
    const btn = e.target.closest('.info-btn');
    if (btn) {
        openInfoSheet(btn.dataset.infoTitle || 'Info', btn.dataset.infoText || '', btn);
    }
});

// ---------------------------------------------------------------------------
// WiFi (see docs/wifi-manager-design.md). Apple-Settings-style interaction:
// toggles take effect immediately, the network list is tappable, and hotspot
// settings save themselves on change, asking first when the change can drop the browser connection.

const WIFI_BASE = '/management/v1/wifi';
const WIFI_COUNTRIES = ['', 'US', 'CA', 'MX', 'GB', 'IE', 'DE', 'FR', 'ES', 'IT', 'NL', 'BE', 'CH', 'AT', 'SE', 'NO', 'FI', 'DK', 'PL', 'CZ', 'PT', 'GR', 'AU', 'NZ', 'JP', 'KR', 'CN', 'TW', 'IN', 'BR', 'AR', 'CL', 'ZA'];

// The networks of the last good scan and when it was (0: none, scan first).
// Hearing the air takes the radio 1.5 s, so a visit to the page reuses a scan
// younger than WIFI_SCAN_FRESH_MS; Scan again and every change of the WiFi do not.
const WIFI_SCAN_FRESH_MS = 3 * 60000;

// A join is asked about this often, this many times: a wrong password takes
// NetworkManager up to half a minute, or 75 s for a network that worked before.
const WIFI_JOIN_POLL_MS = 5000;
const WIFI_JOIN_POLLS = 20;
const wifiSwitching = (status) => status.State === 'connecting' || status.State === 'deactivating';

// joinText: what wifi-message last said about a join, so only that is replaced.
let wifiState = { status: null, ap: null, profiles: [], networks: [], scannedAt: 0, busy: false, joinText: '' };

function wifiEl(id) { return document.getElementById(id); }

function wifiMessage(text, isError, id = 'wifi-message') {
    const el = wifiEl(id);
    if (!el) return;
    el.textContent = text || '';
    el.classList.toggle('error', !!isError);
}

// The same line under the hotspot's fields, which a phone shows far below the networks.
const wifiApMessage = (text, isError) => wifiMessage(text, isError, 'wifi-ap-message');

async function wifiApi(path, method, body) {
    const options = { method: method || 'GET' };
    if (body !== undefined) {
        options.headers = { 'Content-Type': 'application/json' };
        options.body = JSON.stringify(body);
    }
    const response = await fetch(WIFI_BASE + path, options);
    const result = await response.json();
    if (result.ErrorNumber !== 0) throw new Error(result.ErrorMessage || 'unknown error');
    return result.Value;
}

// Three bars, as many filled as the network is strong (style.css reads data-strength).
function wifiSignalIcon(percent) {
    return '<svg class="signal" data-strength="' + wifiSignalWord(percent) + '" viewBox="0 0 22 20" aria-hidden="true">' +
        '<rect x="1" y="13" width="4" height="6" rx="1"/><rect class="signal-2" x="9" y="7" width="4" height="12" rx="1"/>' +
        '<rect class="signal-3" x="17" y="1" width="4" height="18" rx="1"/></svg>';
}

// Without a WiFi adapter neither the section nor the menu's link to it is shown.
function wifiShow(available) {
    wifiEl('wifi-section').hidden = !available;
    document.querySelector('.tab[data-view="wifi"]').hidden = !available;
    if (!available && window.location.hash === '#wifi') {
        openView('box', { fromAddress: true, firstLoad: true });
    }
}

// Reads all of WiFi again. `scan: false` keeps the networks of a recent scan.
async function wifiRefresh({ scan = true } = {}) {
    try {
        const status = await wifiApi('/status');
        wifiState.status = status;
        setBoxState('wifi', status);
        wifiShow(status.Available);
        if (!status.Available) return;

        wifiEl('wifi-radio-toggle').checked = !!status.WirelessEnabled;
        wifiEl('wifi-scan').hidden = !status.WirelessEnabled;

        const line = wifiEl('wifi-status-line');
        if (!status.WirelessEnabled) {
            line.textContent = 'WiFi is off. The hotspot and network connections are unavailable.';
        } else if (wifiClientConnected(status)) {
            const band = status.FrequencyMhz > 5000 ? '5 GHz' : '2.4 GHz';
            line.textContent = 'Connected to ' + status.Ssid + ' (' + band +
                (status.Ip4Address ? ', ' + status.Ip4Address : '') + ').';
        } else {
            line.textContent = 'Not connected to any network.';
        }
        wifiShowJoin(status);
        wifiEl('wifi-ap-toggle').checked = !!status.ApActive;

        const has5 = (status.Capabilities || {}).Freq5GHz || status.ScanSees5GHz;
        document.querySelector('#wifi-ap-band button[data-band="a"]').hidden = !has5;

        if (status.Country !== undefined) wifiShowCountry(status.Country || '');
        wifiRenderAdapters(status);

        try {
            const ap = await wifiApi('/ap');
            wifiState.ap = ap;
            if (ap.Configured) {
                const ssidInput = wifiEl('wifi-ap-ssid');
                if (document.activeElement !== ssidInput) ssidInput.value = ap.Ssid || '';
                wifiSetBandUi(ap.Band || 'a');
            }
        } catch (e) { /* ap config is optional */ }
        wifiEl('wifi-ap-substate').textContent = wifiApStateText(status, wifiState.ap);

        wifiState.profiles = await wifiApi('/profiles');
        await wifiRenderNetworks(scan);
    } catch (e) {
        setBoxState('wifi', null, e);
        if (!wifiState.status) {
            wifiEl('wifi-networks').textContent = '';
            wifiEl('wifi-ap-substate').textContent = 'Hotspot status unavailable';
        }
        wifiEl('wifi-status-line').textContent = 'WiFi status unavailable: ' + e.message;
    }
}

function wifiJoinMessage(text, isError) {
    wifiState.joinText = text;
    wifiMessage(text, isError);
}

// How the last join ended. The phone that asked loses the page while a box with
// one radio switches, so the words come from the status reply of its next visit
// (issue #4415). Another message in that line stays.
function wifiShowJoin(status) {
    const shown = wifiEl('wifi-message').textContent;
    if (shown && shown !== wifiState.joinText) return;
    if (status.JoinFailure) wifiJoinMessage(wifiJoinFailureText(status.JoinFailure), true);
    else if (shown && !wifiSwitching(status)) wifiJoinMessage('');
}

// Reads the WiFi again once the join has ended. A request that fails means the
// box is switching networks, so it asks again.
async function wifiFollowJoin() {
    for (let i = 0; i < WIFI_JOIN_POLLS; i++) {
        await new Promise((resolve) => setTimeout(resolve, WIFI_JOIN_POLL_MS));
        try {
            const status = await wifiApi('/status');
            wifiShowJoin(status);
            if (!wifiSwitching(status)) break;  // a failed join ends when the box is back on a network
        } catch (e) { /* not back yet */ }
    }
    await wifiRefresh();
}

// Asks for the join and follows it. No answer (a TypeError from fetch) is no
// refusal: a box with one radio can leave the browser's network before it replies.
async function wifiStartJoin(uuid, text) {
    try {
        await wifiApi('/connect', 'PUT', { Uuid: uuid });
    } catch (e) {
        if (e.name !== 'TypeError') throw e;
    }
    wifiJoinMessage(text);
    wifiFollowJoin();
}

// Issue #856: the Client adapter select, rebuilt from the status reply. Left
// alone while the operator has it open.
function wifiRenderAdapters(status) {
    const sel = wifiEl('wifi-adapter');
    if (!sel || document.activeElement === sel) return;
    const { options, selected } = wifiAdapterOptions(status);
    sel.textContent = '';
    for (const o of options) {
        const opt = document.createElement('option');
        opt.value = o.value;
        opt.textContent = o.label;
        opt.disabled = o.disabled;
        sel.appendChild(opt);
    }
    sel.value = selected;
    wifiState.adapter = selected;
    // Shown when there is something to choose: two radios that can join a
    // network, or a stored choice that can be taken back.
    const field = wifiEl('wifi-adapter-field');
    if (field) field.hidden = options.filter((o) => o.value && !o.disabled).length < 2 && !status.PreferredMac;
}

// Changing the client adapter re-pins every saved network, so it asks first.
async function wifiApplyAdapter(sel) {
    const previous = wifiState.adapter || '';
    const mac = sel.value;
    const confirmed = await confirmDialog({
        title: 'Change the client adapter?',
        body: (mac ? 'The device will join networks with the adapter ' + mac
                   : 'The device will pick the adapter that joins networks itself') +
              '. Every saved network is pinned to it, and a network joined now may drop while it switches.',
        confirmLabel: 'Change' });
    if (!confirmed) {
        sel.value = previous;
        return;
    }
    try {
        await wifiApi('/adapter', 'PUT', { Mac: mac });
        wifiState.adapter = mac;
        wifiMessage(mac ? 'Client adapter set to ' + mac + '.' : 'Client adapter set to automatic.');
        setTimeout(wifiRefresh, 1000);
    } catch (e) {
        wifiMessage('Client adapter: ' + e.message, true);
        sel.value = previous;
    }
}

// One network: bars, name, facts, and its buttons (or "In use").
function wifiNetworkRow({ label, facts, percent, active, onJoin, onForget }) {
    const row = document.createElement('div');
    row.className = 'wifi-net-row' + (active ? ' active' : '');
    row.innerHTML = (percent === undefined ? '' : wifiSignalIcon(percent)) +
        '<span class="wifi-net-name"><strong>' + escapeHtml(label) + '</strong>' +
        (facts ? '<span class="dim">' + escapeHtml(facts) + '</span>' : '') + '</span>' +
        (active ? '<span class="wifi-net-used"><span class="status-dot status-connected" aria-hidden="true"></span>In use</span>' : '');
    for (const [word, action] of [['Join', onJoin], ['Forget', onForget]]) {
        if (!action) continue;
        const button = document.createElement('button');
        button.type = 'button';
        button.className = 'btn btn-small';
        button.textContent = word;
        button.setAttribute('aria-label', word + ' ' + label);
        button.addEventListener('click', action);
        row.appendChild(button);
    }
    return row;
}

// Render the network list from the last scan + saved profiles, after a new
// scan when asked for or when the last one is old.
async function wifiRenderNetworks(scan) {
    const list = wifiEl('wifi-networks');
    if (!list) return;
    const status = wifiState.status || {};
    if (!status.WirelessEnabled) {
        wifiState.scannedAt = 0;
        list.innerHTML = '<p class="wifi-substatus">Turn WiFi on to see nearby networks.</p>';
        return;
    }
    if (scan || Date.now() - wifiState.scannedAt > WIFI_SCAN_FRESH_MS) {
        try {
            wifiState.networks = await wifiApi('/scan');
            wifiState.scannedAt = Date.now();
        } catch (e) {
            wifiState.scannedAt = 0;
            list.innerHTML = '<p class="wifi-substatus">Scan failed: ' + escapeHtml(e.message) + '</p>';
            return;
        }
    }
    const networks = wifiState.networks;
    const focused = focusedButton(list);
    const profiles = wifiState.profiles || [];
    const savedBySsid = new Map();
    for (const p of profiles) {
        // The first of two for one network, as the server picks when it saves a password.
        if (p.Mode !== 'ap' && !savedBySsid.has(wifiSsidKey(p))) savedBySsid.set(wifiSsidKey(p), p);
    }
    const activeSsid = wifiClientConnected(status) ? wifiSsidKey(status) : null;

    list.innerHTML = '';
    const inRange = new Set();
    const displayKeys = new Map();
    for (const item of networks.concat(profiles)) {
        const keys = displayKeys.get(item.Ssid) || new Set();
        keys.add(wifiSsidKey(item));
        displayKeys.set(item.Ssid, keys);
    }
    for (const n of networks) {
        const key = wifiSsidKey(n);
        if (key === wifiSsidKey(wifiState.ap)) continue;  // own hotspot
        inRange.add(key);
        const saved = savedBySsid.get(key);
        const isActive = key === activeSsid;
        // The saved password may be the wrong one: ask again rather than fail again (issue #4415).
        const askAgain = saved && status.JoinFailure && n.Security !== 'Open' && wifiSsidKey(status.JoinFailure) === key;
        list.appendChild(wifiNetworkRow({
            label: wifiSsidLabel(n, displayKeys.get(n.Ssid).size),
            facts: (n.FrequencyMhz > 5000 ? '5' : '2.4') + ' GHz, ' + wifiSignalWord(n.SignalPercent) +
                (n.Security === 'Open' ? ', no password' : '') + (saved && !isActive ? ', saved' : ''),
            percent: n.SignalPercent,
            active: isActive,
            onJoin: isActive ? null : () => (saved && !askAgain ?
                wifiConnectSaved(saved, displayKeys.get(saved.Ssid).size) :
                wifiJoinNew(n, displayKeys.get(n.Ssid).size, saved)),
            onForget: saved ? () => wifiForget(saved, displayKeys.get(saved.Ssid).size) : null,
        }));
    }

    // Saved networks that are not in range right now: manageable (forget).
    const outOfRange = profiles.filter((p) => p.Mode !== 'ap' && !inRange.has(wifiSsidKey(p)));
    if (outOfRange.length) {
        const title = document.createElement('p');
        title.className = 'wifi-substatus';
        title.textContent = 'Saved, not in range:';
        list.appendChild(title);
        for (const p of outOfRange) {
            list.appendChild(wifiNetworkRow({
                label: wifiSsidLabel(p, displayKeys.get(p.Ssid).size),
                onForget: () => wifiForget(p, displayKeys.get(p.Ssid).size),
            }));
        }
    }
    if (!list.children.length) {
        list.innerHTML = '<p class="wifi-substatus">No networks found.</p>';
    }
    focusButton(list, focused);
}

// Reads the box's own state too: a network joined from another device shows as in use.
// The old list stays on the page until the new one is here, so nothing jumps under the finger.
async function wifiScanClicked() {
    const button = wifiEl('wifi-scan');
    if (button.getAttribute('aria-disabled') === 'true') return;
    const words = button.querySelector('span');
    button.setAttribute('aria-disabled', 'true');
    words.textContent = 'Scanning...';
    await wifiRefresh();
    words.textContent = 'Scan again';
    button.removeAttribute('aria-disabled');
}

// Also a saved network whose last join failed: `saved` is its profile, which takes the new password.
async function wifiJoinNew(network, displayCount, saved) {
    const label = wifiSsidLabel(network, displayCount);
    let passphrase = '';
    if (network.Security !== 'Open') {
        passphrase = await promptDialog({ title: 'Join "' + label + '"',
                                          body: saved ? 'The last try to join this network failed. Enter its password again, or leave it empty to try the saved one.' : '',
                                          input: { label: 'Password', type: 'password' }, confirmLabel: 'Join' });
        if (passphrase === null) return;
    }
    if (!(await wifiConfirmSwitch('join "' + label + '"'))) return;
    try {
        await wifiApi('/profiles', 'PUT', Object.assign(
            network.SsidHex ? { SsidHex: network.SsidHex } : { Ssid: network.Ssid },
            { Passphrase: passphrase, Autoconnect: saved ? saved.Autoconnect : true, Priority: saved ? saved.Priority : 0 }));
        const profiles = await wifiApi('/profiles');
        const match = profiles.find((p) => wifiSsidKey(p) === wifiSsidKey(network) && p.Mode !== 'ap');
        if (!match) throw new Error('the network was not saved');
        await wifiStartJoin(match.Uuid, 'Joining ' + label + '...');
    } catch (e) {
        wifiMessage('Could not join: ' + e.message, true);
    }
}

async function wifiConnectSaved(profile, displayCount) {
    const label = wifiSsidLabel(profile, displayCount);
    if (!(await wifiConfirmSwitch('switch to "' + label + '"'))) return;
    try {
        await wifiStartJoin(profile.Uuid, 'Connecting to ' + label + '...');
    } catch (e) {
        wifiMessage('Could not connect: ' + e.message, true);
    }
}

async function wifiForget(profile, displayCount) {
    const label = wifiSsidLabel(profile, displayCount);
    const connectedNow = wifiClientConnected(wifiState.status || {}) &&
        wifiSsidKey(wifiState.status || {}) === wifiSsidKey(profile);
    if (!(await confirmDialog({ title: 'Forget "' + label + '"?',
                                 body: connectedNow ? 'The device is connected to this network right now and will disconnect from it.' : '',
                                 confirmLabel: 'Forget', danger: true }))) return;
    try {
        await wifiApi('/profiles/' + encodeURIComponent(profile.Uuid), 'DELETE');
        await wifiRefresh({ scan: false });  // the status too: a failed join of this network is gone with it
    } catch (e) {
        wifiMessage('Could not forget: ' + e.message, true);
    }
}

// One shared "this may drop your connection" warning, only when it can.
// Resolves true to go ahead (the in-page dialog, issue #1764).
async function wifiConfirmSwitch(action) {
    const status = wifiState.status || {};
    // Dual-interface boards keep the hotspot up while the client interface
    // switches, so skip the warning only when the browser is provably ON the
    // hotspot: the page served from the fleet-wide AP address. A browser on
    // the client network still drops (PR #202 review).
    if (status.DeviceCount > 1 && status.ApActive && location.hostname === '172.24.1.1') return true;
    const onWifi = status.Ssid && location.hostname !== 'localhost';
    if (!onWifi) return true;
    return confirmDialog({ title: 'Change the WiFi connection?',
                           body: 'The device will ' + action + '. If you are connected to it over WiFi right now, this page will lose connection while it switches.',
                           confirmLabel: 'Continue' });
}

// Warning for changes that take the hotspot or the radio away (hotspot off,
// running-hotspot edit, radio off). Unlike wifiConfirmSwitch there is no
// on-the-hotspot skip: a browser on the hotspot address is exactly the one
// that loses the page. Ask whenever the page is not local and the hotspot is
// up or the client is associated, whatever the interface count or Ssid.
async function wifiConfirmDrop(action) {
    const status = wifiState.status || {};
    if (location.hostname === 'localhost') return true;
    if (!status.ApActive && !status.Ssid) return true;
    return confirmDialog({ title: 'Drop the WiFi connection?',
                           body: 'The device will ' + action + '. If you are connected to it over WiFi right now, this page will lose connection.',
                           confirmLabel: 'Continue' });
}

// 5 GHz needs a regulatory country: under the world domain most 5 GHz
// channels are blocked, so the AP can beacon on a channel clients refuse.
// The server rejects Band "a" too; this is the friendly front-end check.
function wifiCountryIsSet() {
    const sel = wifiEl('wifi-country');
    return !!(sel && sel.value);
}

// Shown inline under the country selector (issue #1764).
function wifiRequireCountryFor5GHz() {
    wifiApMessage('Set the regulatory country before using 5 GHz. Without it, most 5 GHz channels are blocked and the hotspot may not be visible to your devices.', true);
    const sel = wifiEl('wifi-country');
    if (sel) sel.focus();
}

function wifiSetBandUi(band) {
    document.querySelectorAll('#wifi-ap-band button').forEach((b) => {
        b.classList.toggle('active', b.dataset.band === band);
        b.setAttribute('aria-pressed', b.dataset.band === band ? 'true' : 'false');
    });
}

// The names are in the browser's language, in its alphabetical order; the code
// itself is the name in a browser that knows none.
function wifiCountryName(code) {
    try {
        return new Intl.DisplayNames(undefined, { type: 'region' }).of(code) || code;
    } catch (e) {
        return code;
    }
}

function wifiAddCountry(select, code) {
    const opt = document.createElement('option');
    opt.value = code;
    opt.textContent = code ? wifiCountryName(code) : 'Not set';
    select.appendChild(opt);
}

// A country that the list does not offer (set by another app) is added, so the select never reads as empty.
function wifiShowCountry(code) {
    const select = wifiEl('wifi-country');
    if (![...select.options].some((o) => o.value === code)) wifiAddCountry(select, code);
    select.value = code;
}

function wifiSelectedBand() {
    const active = document.querySelector('#wifi-ap-band button.active');
    return active ? active.dataset.band : 'a';
}

// Apply the hotspot config. Called by the toggle and by field changes; field
// changes keep whatever on/off state the toggle shows (auto-save), and whether
// the hotspot starts by itself: only the toggle changes that (issue #4414). Every
// change that can drop the browser's connection asks first: turning the
// hotspot on or off, and editing a running hotspot (it restarts). Editing a
// hotspot that is off cannot drop anything, so it saves without asking.
// `revert` puts a field back to its previous value when the user cancels or
// the apply returns early.
async function wifiApplyAp(enabled, fromToggle, revert) {
    // Every early return puts the edit back, like Cancel: nothing was saved.
    const undo = () => {
        if (fromToggle) { const t = wifiEl('wifi-ap-toggle'); if (t) t.checked = !enabled; }
        else if (revert) revert();
    };
    // Not read yet: the name and the band on the page are not the hotspot's, so saving would change them.
    if (!wifiState.ap) {
        undo();
        await wifiRefresh({ scan: false });
        wifiApMessage(wifiState.ap ? 'The hotspot settings were not loaded yet. Make the change again.' :
            'The hotspot settings could not be read. Try again later.', true);
        return;
    }
    // Nothing is configured yet: the setup fields are filled one at a time, so a
    // validation return keeps what was typed (reverting would clear the other field).
    const configured = wifiState.ap.Configured;
    const undoInvalid = () => { if (fromToggle || configured) undo(); };
    if (wifiState.busy) { undo(); return; }
    const ssid = (wifiEl('wifi-ap-ssid') || {}).value || '';
    const passphrase = (wifiEl('wifi-ap-pass') || {}).value || '';
    if (!ssid) { wifiApMessage('The hotspot needs a name.', true); undoInvalid(); return; }
    if (wifiSelectedBand() === 'a' && !wifiCountryIsSet()) {
        wifiRequireCountryFor5GHz();
        undoInvalid();
        return;
    }
    if (!configured && !passphrase) {
        wifiApMessage('Set a hotspot password first (8-63 characters).', true);
        undoInvalid();
        return;
    }
    if (fromToggle) {
        const ok = enabled ? await wifiConfirmSwitch('start the hotspot "' + ssid + '"')
            : await wifiConfirmDrop('turn off the hotspot');
        if (!ok) { undo(); return; }
    } else if (enabled && !(await wifiConfirmDrop('restart the hotspot "' + ssid + '" with the new settings'))) {
        undo();
        return;
    }
    wifiState.busy = true;
    try {
        // The page has no channel control: send the stored one back, or 0 (automatic) for another band (issue #4355).
        const band = wifiSelectedBand();
        const stored = wifiState.ap || {};
        const channel = stored.Band === band ? stored.Channel || 0 : 0;
        const autoconnect = fromToggle || !configured ? enabled : stored.Autoconnect;
        const apBody = { Ssid: ssid, Passphrase: passphrase, Band: band, Channel: channel, Enabled: enabled, Autoconnect: autoconnect };
        // Keep the exact configured bytes when the user leaves the displayed SSID text unchanged.
        if (wifiState.ap && wifiState.ap.Configured && ssid === wifiState.ap.Ssid && wifiState.ap.SsidHex) {
            apBody.SsidHex = wifiState.ap.SsidHex;
        }
        await wifiApi('/ap', 'PUT', apBody);
        stored.Autoconnect = autoconnect;  // an edit made before the next read of the hotspot sends this one
        const passInput = wifiEl('wifi-ap-pass');
        if (passInput) passInput.value = '';
        wifiApMessage(fromToggle ? (enabled ? 'Hotspot starting...' : 'Hotspot turned off. It stays off after a restart.') : 'Saved.');
        setTimeout(wifiRefresh, enabled && fromToggle ? 5000 : 2000);
    } catch (e) {
        wifiApMessage('Hotspot: ' + e.message, true);
        if (fromToggle) { const t = wifiEl('wifi-ap-toggle'); if (t) t.checked = !enabled; }
    } finally {
        wifiState.busy = false;
    }
}

function wifiInit() {
    const countrySel = wifiEl('wifi-country');
    if (countrySel && countrySel.options.length === 0) {
        const byName = WIFI_COUNTRIES.map((cc) => [cc && wifiCountryName(cc), cc]).sort((a, b) => a[0].localeCompare(b[0]));
        for (const [, cc] of byName) wifiAddCountry(countrySel, cc);
        countrySel.addEventListener('change', async () => {
            if (!countrySel.value) return;
            try {
                await wifiApi('/country', 'PUT', { Alpha2: countrySel.value });
                wifiApMessage('Country set to ' + wifiCountryName(countrySel.value) + '.');
            } catch (e) {
                wifiApMessage('Country: ' + e.message, true);
            }
        });
    }

    const adapterSel = wifiEl('wifi-adapter');
    if (adapterSel) adapterSel.addEventListener('change', () => wifiApplyAdapter(adapterSel));

    const radioToggle = wifiEl('wifi-radio-toggle');
    if (radioToggle) {
        radioToggle.addEventListener('change', async () => {
            // Turning the radio on cannot drop a connection; turning it off can.
            if (!radioToggle.checked && !(await wifiConfirmDrop('turn WiFi off'))) {
                radioToggle.checked = true;
                return;
            }
            try {
                await wifiApi('/radio', 'PUT', { Enabled: radioToggle.checked });
                setTimeout(wifiRefresh, 2000);
            } catch (e) {
                wifiMessage('WiFi: ' + e.message, true);
                radioToggle.checked = !radioToggle.checked;
            }
        });
    }

    const apToggle = wifiEl('wifi-ap-toggle');
    if (apToggle) {
        apToggle.addEventListener('change', () => wifiApplyAp(apToggle.checked, true));
    }
    for (const id of ['wifi-ap-ssid', 'wifi-ap-pass']) {
        const el = wifiEl(id);
        if (el) el.addEventListener('change', () => wifiApplyAp(
            (wifiEl('wifi-ap-toggle') || {}).checked || false, false,
            // The password is never shown back, so its previous value is empty.
            () => { el.value = id === 'wifi-ap-ssid' ? ((wifiState.ap && wifiState.ap.Ssid) || '') : ''; }));
    }
    document.querySelectorAll('#wifi-ap-band button').forEach((b) => {
        b.addEventListener('click', () => {
            if (b.dataset.band === 'a' && !wifiCountryIsSet()) {
                wifiRequireCountryFor5GHz();
                return;
            }
            const previousBand = wifiSelectedBand();
            wifiSetBandUi(b.dataset.band);
            wifiApplyAp((wifiEl('wifi-ap-toggle') || {}).checked || false, false,
                () => wifiSetBandUi(previousBand));
        });
    });
    const passToggle = wifiEl('wifi-ap-pass-toggle');
    if (passToggle) {
        passToggle.addEventListener('click', () => {
            const input = wifiEl('wifi-ap-pass');
            if (!input) return;
            const showing = input.type === 'text';
            input.type = showing ? 'password' : 'text';
            passToggle.textContent = showing ? 'Show' : 'Hide';
        });
    }
}
