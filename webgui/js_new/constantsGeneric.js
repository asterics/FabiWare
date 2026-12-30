import { TabStick } from "./ui/views/TabStick.js";
import { TabProfiles } from "./ui/views/TabProfiles.js";
import { TabActions } from "./ui/views/TabActions.js";
import { TabGeneral } from "./ui/views/TabGeneral.js";
import { TabTimings } from "./ui/views/TabTimings.js";
import { TabSipPuff } from "./ui/views/TabSipPuff.js";
import { TabVisualization } from "./ui/views/TabVisualization.js";
import { TabSensor } from "./ui/views/TabSensor.js";
import { ATDevice } from "./communication/ATDevice.js";

window.C = window.C || {};

C.CURRENT_DEVICE = C.CURRENT_DEVICE || null;   // is set in index.html based on the hostname and in ATDevice.js based on the device type

C.GUI_VERSION = 'development'; // replaced by date and short code in all copies of this page, see scripts/pack_webgui.py
C.UNIFIED_GUI_MIN_FIRMWARE_VERSION = '4.0.0'; // devices with older versions need a firmware update to be used with this GUI
C.LEGACY_GUI_MAX_FIRMWARE_VERSION = '3.7.0'; // devices with a version below have their own (legacy) GUI
C.MAX_NUMBER_PROFILES = 10;
C.MAX_LENGTH_PROFILENAME = 40; // characters
C.MAX_BYTES_PROFILENAME_FORMER = 13; // limit of devices which don't report a maximum length (UTF-8)
C.INVALID_PROFILENAME_CHARS = /[;\\\u0000-\u001f\u007f]|\/\//g; // separators of macros (see AT MA) and translations, control characters

// Device VID / PID filters for connection via USB (defines visible devices in connection dialog)
C.USB_DEVICE_FILTERS = [
    { usbVendorId: 0x2341, usbProductId: 0x8037 },  // Arduino Pro Micro for legacy FABI
    { usbVendorId: 0x16c0 },                        // Teensy for legacy FlipMouse 
    { usbVendorId: 0x2e8a },                        // Arduino Nano 2040 Connect (RP2040)
    { usbVendorId: 0x2341 },                        // Arduino Nano 2040 Connect (from 2023 on)
    { usbVendorId: 0x2E8A, usbProductId: 0xF10A },  // RaspberryPi PicoW
    { usbVendorId: 0x239A, usbProductId: 0xCAFE },  // RaspberryPi PicoW - Adafruit TinyUSB Stack
	{ usbVendorId: 0x2E8A, usbProductId: 0xF10F }   // RaspberryPi Pico2W
];

C.AT_DEVICE_FLIPMOUSE = 'FLipMouse';
C.AT_DEVICE_FLIPPAD = 'FLipPad';
C.AT_DEVICE_FABI = 'FABI';

// Sensors with own tabs, see ATDevice.getSensorInfo(). All other sensors use the generic tab "TabSensor".
C.PRESSURE_SENSOR = 'PRESSURE_SENSOR';
C.FORCE_SENSOR = 'FORCE_SENSOR';
C.SOURCE_TYPES_WITH_OWN_TAB = ['buttons', 'stick', 'pressure'];

// Labels of common inputs, used if a profile contains triggers for inputs which are not available on the connected device.
// Labels of available inputs are sent by the device (AT ID).
C.KNOWN_INPUT_LABELS = {
    bl: 'Button left // Taster links',
    br: 'Button right // Taster rechts',
    sip: 'Sip // Ansaugen',
    puff: 'Puff // Pusten',
    strongsip: 'Strong sip // Starkes Ansaugen',
    strongpuff: 'Strong puff // Starkes Pusten',
    up: 'Stick up // Stick rauf',
    down: 'Stick down // Stick runter',
    left: 'Stick left // Stick links',
    right: 'Stick right // Stick rechts'
};
for (let i = 1; i <= 8; i++) C.KNOWN_INPUT_LABELS['b' + i] = `Button ${i} // Taster ${i}`;

// Icons for the source types
C.SOURCE_TYPE_ICONS = {
    buttons: 'far dot-circle',
    stick: 'fas arrows-alt',
    pressure: 'fas wind'
};

// Constants for web URLs and WebSocket connections
// TBD: add dynamic links and labels for Flipmouse and Flippad
C.GUI_IS_HOSTED = window.location.href.indexOf('localhost') > -1 || window.location.href.indexOf('asterics.github.io') > -1 || window.location.href.indexOf('file://') > -1 || window.location.hostname.indexOf('asterics') > -1;
C.GUI_IS_ON_DEVICE = !C.GUI_IS_HOSTED;
C.GUI_IS_MOCKED_VERSION = window.location.href.indexOf('mock') > -1;
/** @return address of an image. All images are part of the page if it is hosted by the device, see scripts/pack_webgui.py */
C.getImage = path => (window.EMBEDDED_IMAGES || {})[path] || path;
C.IS_TOUCH_DEVICE = 'ontouchstart' in document.documentElement;


// User manuals: folder and files of the devices. The overview is used for all other devices and if the device is not known yet.
C.MANUAL_FOLDER_URL = 'https://github.com/asterics/FabiWare/blob/master/doc/UserManual/';
C.MANUAL_FILES = {
    [C.AT_DEVICE_FLIPMOUSE]: 'FLipMouseUserManual.md // FLipMouseAnwendungsanleitung.md',
    [C.AT_DEVICE_FABI]: 'FabiUserManual.md // FabiAnwendungsanleitung.md'
};

/**
 * @param helpHash optional, chapter of the manual, see "helpHash" of C.VIEWS
 * @return address of the user manual for the current device in the current language
 */
C.getManualUrl = function (helpHash) {
    let file = C.MANUAL_FILES[C.CURRENT_DEVICE];
    if (!file) return C.MANUAL_FOLDER_URL + 'README.md';
    let hash = helpHash && typeof helpHash === 'object' ? helpHash[C.CURRENT_DEVICE] : helpHash;
    return C.MANUAL_FOLDER_URL + L.translate(file) + L.translate(hash);
};

// Project page, GitHub repository, logo (start page) and icon (browser tab) of each device.
// Logos and icons are only needed for the public website: without folder, so that they do not become part of the page on the device (scripts/pack_webgui.py)
C.DEVICE_PAGES = {
    [C.AT_DEVICE_FABI]: {
        label: 'More information about FABI // Mehr Infos zu FABI',
        url: 'https://www.asterics-foundation.org/projects/fabi/ // https://www.asterics-foundation.org/projekte-2/fabi/',
        repository: 'https://github.com/asterics/FABI',
        logo: 'FABI_lowres.png', // better contrast in dark mode than the svg file
        icon: 'favicon_fabi.ico'
    },
    [C.AT_DEVICE_FLIPMOUSE]: {
        label: 'More information about the FLipMouse // Mehr Infos zur FLipMouse',
        url: 'https://www.asterics-foundation.org/projects/the-flipmouse/ // https://www.asterics-foundation.org/projekte-2/flipmouse/',
        repository: 'https://github.com/asterics/FLipMouse',
        logo: 'FLipMouse_logo.svg',
        icon: 'favicon_fm.ico'
    },
    [C.AT_DEVICE_FLIPPAD]: {
        label: 'More information about the FLipPad // Mehr Infos zum FLipPad',
        url: 'https://www.asterics-foundation.org/projects/flippad-2/ // https://www.asterics-foundation.org/projekte-2/flippad/',
        repository: 'https://github.com/asterics/FLipPad',
        logo: 'FLipPad_logo.svg',
        icon: 'favicon_pad.ico'
    }
};

/** @return pages of the current device. C.CURRENT_DEVICE depends on the subdomain (see index.html), later on the connected device. */
C.getDevicePages = () => C.DEVICE_PAGES[C.CURRENT_DEVICE] || {
    label: 'More information // Mehr Infos',
    url: 'https://www.asterics-foundation.org/',
    repository: 'https://github.com/asterics/FabiWare'
};

// Additional links for the start page and the footer of the app, they fit to the current device
C.ADDITIONAL_LINKS = [{
    get label() { return C.getDevicePages().label; },
    get url() { return C.getDevicePages().url; }
}, {
    label: 'User manual // Benutzerhandbuch',
    get url() { return C.getManualUrl(); }
}, {
    label: 'Licensing // Lizenzbestimmungen',
    get url() { return C.getDevicePages().repository + '/blob/HEAD/LICENSE'; }
}, {
    label: 'Legal Notice // Impressum',
    url: 'https://www.asterics-foundation.org/legal-notice/ // https://www.asterics-foundation.org/impressum/'
}]


C.LENGTH_AT_CMD_PREFIX = 6; //with space (e.g. "AT KW ")
C.MAX_LENGTH_VOICEMESSAGE = 100; // max length of voice message for profile change (in characters)


// List of views in the main view, with their labels, hashes and visibility functions
// helpHash: heading of the chapter in the user manuals (doc/UserManual), for each device if the headings are different
C.VIEWS = [{
    object: TabStick,
    hash: '#tabStick',
    label: 'Stick-Config',
    helpHash: {[C.AT_DEVICE_FLIPMOUSE]: '#tab-stick-config', [C.AT_DEVICE_FABI]: '#stick-tab-stick-config'},
    visibleFn: (ATDevice) => ATDevice.getSensorInfo()[C.FORCE_SENSOR]
}, {
    object: TabSipPuff,
    hash: '#tabPuff',
    label: 'Sip and Puff // Saug-Puste-Steuerung',
    helpHash: {
        [C.AT_DEVICE_FLIPMOUSE]: '#tab-sip-and-puff // #tab-saug-puste-steuerung',
        [C.AT_DEVICE_FABI]: '#sip-and-puff-tab-sip-and-puff // #saugen-und-pusten-tab-saug-puste-steuerung'
    },
    visibleFn: (ATDevice) => ATDevice.getSensorInfo()[C.PRESSURE_SENSOR]
}, {
    object: TabActions,
    hash: '#tabActions',
    label: 'Actions // Aktionen',
    helpHash: '#tab-actions // #tab-aktionen'
}, {
    object: TabProfiles,
    hash: '#tabProfiles',
    label: 'Profiles // Profile',
    helpHash: '#tab-profiles // #tab-profile'
}, {
    object: TabTimings,
    hash: '#tabTimings',
    label: 'Timings',
    helpHash: '#tab-timings'
}, {
    object: TabGeneral,
    hash: '#tabGeneral',
    label: 'General // Allgemein',
    helpHash: '#tab-general // #tab-allgemein'
}, {
    object: TabVisualization,
    hash: '#tabVis',
    label: 'Visualization // Visualisierung',
    helpHash: '#tab-visualization // #tab-visualisierung'
}];

// Default view to show when the app starts
C.VIEW_START_HASH = '#tabActions';

/**
 * @return views for the connected device: only sensors which are available, unknown sensors get a generic view.
 */
C.getViews = function () {
    let views = C.VIEWS.filter(view => view.visibleFn === undefined || view.visibleFn(ATDevice));
    let sensorViews = ATDevice.getSources()
        .filter(source => !C.SOURCE_TYPES_WITH_OWN_TAB.includes(source.type) && (source.channels.length > 0 || source.params.length > 0))
        .map(source => {
            return {object: TabSensor, hash: '#sensor-' + source.id, label: source.label, source: source};
        });
    let index = views.findIndex(view => view.object === TabActions);
    return views.slice(0, index).concat(sensorViews, views.slice(index));
}

// Modes for the stick input and their descriptions
C.STICK_MODE_ALT = {
    value: 0,
    label: 'Alternative actions // Alternative Aktionen',
};
C.STICK_MODE_MOUSE = {
    value: 1,
    label: 'Mouse movement // Mausbewegung'
};
C.STICK_MODE_JOYSTICK_1 = {
    value: 2,
    label: 'Joystick 1  // Joystick 1',
};
C.STICK_MODE_JOYSTICK_2 = {
    value: 3,
    label: 'Joystick 2 // Joystick 2'
};
C.STICK_MODE_JOYSTICK_3 = {
    value: 4,
    label: 'Joystick 3 // Joystick 3'
};
C.STICK_MODES = [C.STICK_MODE_MOUSE, C.STICK_MODE_ALT, C.STICK_MODE_JOYSTICK_1, C.STICK_MODE_JOYSTICK_2, C.STICK_MODE_JOYSTICK_3];

// Speed of the mouse cursor. "moderate" is also used by the firmware for new profiles (defaultProfileSettings in src/main.cpp)
// and by the setup wizard (MOUSE_REFERENCE in calibrationUtil.js).
// The deadzone is not included, because it depends on the user and not on the desired speed.
C.STICK_SPEED_PRESETS = [
    {id: 'slow', label: 'slow // langsam', sensitivity: 10, maxSpeed: 15, acceleration: 60},
    {id: 'moderate', label: 'moderate // mittel', sensitivity: 140, maxSpeed: 40, acceleration: 10},
    {id: 'fast', label: 'fast // schnell', sensitivity: 200, maxSpeed: 70, acceleration: 20}
];
C.MAX_DEADZONE = 500;


// Events for refreshing views / configuration changes
C.EVENT_CONFIG_CHANGED = "EVENT_CONFIG_CHANGED";
C.EVENT_REFRESH_MAIN = "EVENT_REFRESH_MAIN";

// keycode stuff
C.KEYCODE_MAPPING = [];
C.PRINTABLE_KEYCODES = [];
C.KEYCODE_PREFIX = 'KEY_';
C.JS_KEYCODE_SHIFT = 16;
C.JS_KEYCODE_CTRL = 17;
C.JS_KEYCODE_ALT = 18;
C.JS_KEYCODE_RIGHTALT = 225;
C.JS_KEYCODE_BACKSPACE = 8;
C.JS_KEYCODE_SPACE = 32;
C.JS_KEYCODE_TAB = 9;
C.JS_KEYCODE_GUI = 91; //Windows / Mac key
C.JS_KEYCODE_F5 = 116;

// A-Z
for (var code = 65; code <= 90; code++) {
    C.KEYCODE_MAPPING[code] = C.KEYCODE_PREFIX + String.fromCharCode(code);
    C.PRINTABLE_KEYCODES.push(code);
}

// 0-9
for (var code = 48; code <= 57; code++) {
    C.KEYCODE_MAPPING[code] = C.KEYCODE_PREFIX + String.fromCharCode(code);
    C.PRINTABLE_KEYCODES.push(code);
}

// F1-F24
for (var code = 112; code <= 135; code++) {
    C.KEYCODE_MAPPING[code] = C.KEYCODE_PREFIX + 'F' + (code - 111);
}

C.KEYCODE_MAPPING[37] = 'KEY_LEFT';
C.KEYCODE_MAPPING[38] = 'KEY_UP';
C.KEYCODE_MAPPING[39] = 'KEY_RIGHT';
C.KEYCODE_MAPPING[40] = 'KEY_DOWN';
C.KEYCODE_MAPPING[13] = 'KEY_ENTER';
C.KEYCODE_MAPPING[27] = 'KEY_ESC';
C.KEYCODE_MAPPING[C.JS_KEYCODE_BACKSPACE] = 'KEY_BACKSPACE';
C.KEYCODE_MAPPING[C.JS_KEYCODE_TAB] = 'KEY_TAB';
C.KEYCODE_MAPPING[36] = 'KEY_HOME'; //pos1
C.KEYCODE_MAPPING[33] = 'KEY_PAGE_UP';
C.KEYCODE_MAPPING[34] = 'KEY_PAGE_DOWN';
C.KEYCODE_MAPPING[46] = 'KEY_DELETE';
C.KEYCODE_MAPPING[45] = 'KEY_INSERT';
C.KEYCODE_MAPPING[35] = 'KEY_END';
C.KEYCODE_MAPPING[144] = 'KEY_NUM_LOCK';
C.KEYCODE_MAPPING[145] = 'KEY_SCROLL_LOCK';
C.KEYCODE_MAPPING[C.JS_KEYCODE_SPACE] = 'KEY_SPACE';
C.KEYCODE_MAPPING[20] = 'KEY_CAPS_LOCK';
C.KEYCODE_MAPPING[19] = 'KEY_PAUSE';
C.KEYCODE_MAPPING[C.JS_KEYCODE_SHIFT] = 'KEY_SHIFT';
C.KEYCODE_MAPPING[C.JS_KEYCODE_CTRL] = 'KEY_CTRL';
C.KEYCODE_MAPPING[C.JS_KEYCODE_ALT] = 'KEY_ALT';
C.KEYCODE_MAPPING[C.JS_KEYCODE_GUI] = 'KEY_GUI'; //Windows
C.KEYCODE_MAPPING[C.JS_KEYCODE_RIGHTALT] = 'KEY_RIGHT_ALT'; //Windows
C.KEYCODE_MAPPING[92] = 'KEY_RIGHT_GUI';
C.KEYCODE_MAPPING[187] = 'KEY_PLUS';
C.KEYCODE_MAPPING[189] = 'KEY_MINUS';
C.KEYCODE_MAPPING[300] = 'KEY_ASTERISK';
C.KEYCODE_MAPPING[301] = 'KEY_SLASH';
C.KEYCODE_MAPPING[190] = 'KEY_DOT';
C.KEYCODE_MAPPING[302] = 'KEY_COLON';
C.KEYCODE_MAPPING[303] = 'KEY_SEMICOLON';
C.KEYCODE_MAPPING[191] = 'KEY_HASH';
C.KEYCODE_MAPPING[107] = 'KEY_KP_PLUS';
C.KEYCODE_MAPPING[109] = 'KEY_KP_MINUS';
C.KEYCODE_MAPPING[106] = 'KEY_KP_ASTERISK';
C.KEYCODE_MAPPING[111] = 'KEY_KP_SLASH';

C.SUPPORTED_KEYCODES = [];
for (var i = 0; i < 400; i++) {
    if (C.KEYCODE_MAPPING[i]) {
        C.SUPPORTED_KEYCODES.push(i);
    }
}

C.ERROR_FIRMWARE_OUTDATED = 'ERROR_FIRMWARE_OUTDATED';
C.ERROR_LEGACY_FIRMWARE = 'ERROR_LEGACY_FIRMWARE';
C.ERROR_WRONG_DEVICE = 'ERROR_WRONG_DEVICE';
C.ERROR_SERIAL_DENIED = 'ERROR_SERIAL_DENIED';
C.ERROR_SERIAL_BUSY = 'ERROR_SERIAL_BUSY';
C.ERROR_CONNECTION_LOST = 'ERROR_CONNECTION_LOST';
C.ERROR_SERIAL_CONNECT_FAILED = 'ERROR_SERIAL_CONNECT_FAILED';
C.ERROR_SERIAL_NOT_SUPPORTED = 'ERROR_SERIAL_NOT_SUPPORTED';
C.ERROR_WIFI_CONNECT_FAILED = 'ERROR_WIFI_CONNECT_FAILED';
C.ERROR_CONNECTION_REPLACED = 'ERROR_CONNECTION_REPLACED';


// constants for live value reporting
C.LIVE_PRESSURE = 'LIVE_PRESSURE';
C.LIVE_PRESSURE_MIN = 'LIVE_PRESSURE_MIN';
C.LIVE_PRESSURE_MAX = 'LIVE_PRESSURE_MAX';

C.LIVE_UP = 'LIVE_UP';
C.LIVE_DOWN = 'LIVE_DOWN';
C.LIVE_LEFT = 'LIVE_LEFT';
C.LIVE_RIGHT = 'LIVE_RIGHT';
C.LIVE_MOV_X = 'LIVE_MOV_X';
C.LIVE_MOV_Y = 'LIVE_MOV_Y';
C.LIVE_MOV_X_MIN = 'LIVE_MOV_X_MIN';
C.LIVE_MOV_X_MAX = 'LIVE_MOV_X_MAX';
C.LIVE_MOV_Y_MIN = 'LIVE_MOV_Y_MIN';
C.LIVE_MOV_Y_MAX = 'LIVE_MOV_Y_MAX';
