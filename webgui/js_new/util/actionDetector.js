/**
 * Detects which action the user performs with a keyboard, a mouse or a gamepad and finds the matching AT command:
 *   short press of keys -> press keys, long press -> hold keys, several characters one after the other -> write text
 *   click, double click, long press of a mouse button -> click, double click, hold; mouse wheel -> scroll
 *   button, stick or direction pad of a gamepad -> joystick button, axis, hat position
 * This file must not use any browser functions, because it is also used by the tests (test/webgui). See ActionLearnPanel.js.
 */

const LONG_PRESS = 700; // ms, longer presses result in actions which are active as long as the input
const PAUSE = 700; // ms without any activity: finished
const PAUSE_TYPING = 1200; // ms, the user could type another character
const DOUBLE_CLICK = 400; // ms
const AXIS_THRESHOLD = 0.6; // necessary change of the value of a gamepad axis (-1 to 1)
const AXIS_COUNT = 6; // number of axes which are supported by the device

// key names of the firmware (see keymap1 and keymap2 in src/keys.cpp), by KeyboardEvent.code. Letters and digits: see getKeyName()
const KEY_NAMES = {
    ShiftLeft: 'KEY_SHIFT', ShiftRight: 'KEY_SHIFT', ControlLeft: 'KEY_CTRL', ControlRight: 'KEY_CTRL', AltLeft: 'KEY_ALT', AltRight: 'KEY_RIGHT_ALT',
    MetaLeft: 'KEY_GUI', MetaRight: 'KEY_RIGHT_GUI', OSLeft: 'KEY_GUI', OSRight: 'KEY_RIGHT_GUI', ContextMenu: 'KEY_MENU',
    ArrowUp: 'KEY_UP', ArrowDown: 'KEY_DOWN', ArrowLeft: 'KEY_LEFT', ArrowRight: 'KEY_RIGHT',
    Enter: 'KEY_ENTER', Space: 'KEY_SPACE', Escape: 'KEY_ESC', Backspace: 'KEY_BACKSPACE', Tab: 'KEY_TAB', CapsLock: 'KEY_CAPS_LOCK',
    Insert: 'KEY_INSERT', Home: 'KEY_HOME', PageUp: 'KEY_PAGE_UP', Delete: 'KEY_DELETE', End: 'KEY_END', PageDown: 'KEY_PAGE_DOWN',
    Pause: 'KEY_PAUSE', ScrollLock: 'KEY_SCROLL_LOCK', NumLock: 'KEY_NUM_LOCK', PrintScreen: 'KEY_PRINTSCREEN',
    NumpadDivide: 'KEYPAD_SLASH', NumpadMultiply: 'KEYPAD_ASTERIX', NumpadSubtract: 'KEYPAD_MINUS', NumpadAdd: 'KEYPAD_PLUS',
    NumpadEnter: 'KEYPAD_ENTER', NumpadDecimal: 'KEYPAD_PERIOD'
};
for (let i = 1; i <= 24; i++) KEY_NAMES['F' + i] = 'KEY_F' + i;
for (let i = 0; i <= 9; i++) KEY_NAMES['Numpad' + i] = 'KEYPAD_' + i;
const MODIFIERS = ['KEY_CTRL', 'KEY_ALT', 'KEY_GUI', 'KEY_RIGHT_GUI', 'KEY_RIGHT_ALT', 'KEY_SHIFT'];

const MOUSE_BUTTONS = {0: 'L', 1: 'M', 2: 'R'}; // MouseEvent.button
const HAT_ANGLES = {12: 0, 13: 180, 14: 270, 15: 90}; // buttons of the direction pad, "standard" mapping of the gamepad API

/**
 * @param key KeyboardEvent.key
 * @param code KeyboardEvent.code
 * @return name of the key which is known by the firmware, or null
 */
function getKeyName(key, code) {
    if (KEY_NAMES[code]) return KEY_NAMES[code];
    if (/^[a-z]$/i.test(key)) return 'KEY_' + key.toUpperCase(); // the character depends on the keyboard layout, the code does not
    let match = /^Digit(\d)$/.exec(code || '');
    if (match) return 'KEY_' + match[1];
    return /^\d$/.test(key) ? 'KEY_' + key : null;
}

class ActionDetector {

    constructor() {
        this.reset();
    }

    reset() {
        this.pressed = {}; // id of the key or button -> true
        this.keys = []; // names of all keys of the current combination
        this.text = ''; // typed characters, also of the former combinations
        this.isText = true; // false as soon as something was used which is not a character
        this.start = null; // time of the first press
        this.last = null; // time of the last activity
        this.duration = 0;
        this.mouse = null; // {button, clicks, down, duration}
        this.other = null; // AT command of mouse wheel or gamepad
        this.gamepads = {};
        this.unknown = false; // true if a key is not supported by the device
    }

    /** the kind of device was changed (e.g. key pressed after a click): start again */
    use(type) {
        if (this.type !== type) {
            let gamepads = this.gamepads;
            this.reset();
            this.gamepads = gamepads;
            this.type = type;
        }
    }

    isActive() {
        return Object.keys(this.pressed).length > 0;
    }

    /**
     * @param event {key, code, ctrlKey, altKey, metaKey, altGraph}: like KeyboardEvent, altGraph is true if AltGr is pressed
     * @param down true if the key was pressed, false if it was released
     */
    addKey(event, down, time) {
        let id = event.code || event.key;
        if (!down) {
            if (!this.pressed[id]) {
                if (event.key !== 'PrintScreen') return; // e.g. key which started the detection
                this.addKey(event, true, time); // browsers only report the release of this key
            }
            if (event.key === 'Meta') this.pressed = {}; // macOS: the release of other keys is not reported while this key is pressed
            delete this.pressed[id];
            this.last = time;
            if (!this.isActive()) this.duration = time - this.start;
            return;
        }
        if (this.pressed[id]) return; // automatic repetition
        this.use('keyboard');
        let isCharacter = Array.from(event.key || '').length === 1;
        let withModifier = (event.ctrlKey || event.altKey || event.metaKey) && !event.altGraph;
        let name = getKeyName(event.key, event.code);
        if (!this.isActive()) { // new combination
            this.start = time;
            this.keys = [];
            if (!(this.isText && (isCharacter || ['Shift', 'AltGraph', 'Control'].includes(event.key)))) { // no continuation of a text
                this.text = '';
                this.isText = true;
            }
            this.unknown = false;
        }
        if (event.key === 'AltGraph') this.keys = this.keys.filter(key => key !== 'KEY_CTRL'); // Windows reports Ctrl + AltGr
        this.pressed[id] = true;
        this.last = time;
        if (isCharacter && !withModifier) {
            this.text += event.key;
        } else if (!['Shift', 'AltGraph', 'Control'].includes(event.key)) {
            this.isText = false;
        }
        if (name && !this.keys.includes(name)) this.keys.push(name);
        if (!name && !(isCharacter && !withModifier)) this.unknown = true;
    }

    addMouseButton(button, down, time) {
        if (!MOUSE_BUTTONS[button]) return;
        let id = 'mouse' + button;
        if (!down) {
            if (!this.pressed[id]) return;
            delete this.pressed[id];
            this.last = time;
            this.mouse.duration = time - this.mouse.down;
            return;
        }
        this.use('mouse');
        let previous = this.mouse;
        let isDouble = previous && previous.button === button && time - this.last <= DOUBLE_CLICK && previous.duration < LONG_PRESS;
        this.mouse = {button: button, clicks: isDouble ? previous.clicks + 1 : 1, down: time, duration: 0};
        this.pressed = {[id]: true};
        this.other = null;
        this.last = time;
    }

    /** @param deltaY WheelEvent.deltaY, positive for scrolling down */
    addWheel(deltaY, time) {
        if (!deltaY) return;
        this.use('mouse');
        this.mouse = null;
        this.pressed = {};
        this.other = deltaY > 0 ? 'AT WU' : 'AT WD'; // "wheel up" scrolls down, see AT_CMDS_ACTIONS
        this.last = time;
    }

    /**
     * has to be called regularly with the current state of a gamepad
     * @param gamepad {index, mapping, buttons: array of true / false, axes: array of numbers}
     */
    addGamepad(gamepad, time) {
        let previous = this.gamepads[gamepad.index];
        this.gamepads[gamepad.index] = {buttons: gamepad.buttons.slice(), rest: previous ? previous.rest : gamepad.axes.slice()};
        let id = 'gamepad' + gamepad.index;
        let action = null;
        gamepad.buttons.forEach((active, i) => {
            if (!active || action) return;
            action = gamepad.mapping === 'standard' && HAT_ANGLES[i] !== undefined ? 'AT JH ' + HAT_ANGLES[i] : i < 32 ? 'AT JP ' + (i + 1) : null;
        });
        let strongest = 0;
        if (!action && previous) { // the first values are used as neutral position
            gamepad.axes.slice(0, AXIS_COUNT).forEach((value, i) => {
                let change = value - previous.rest[i];
                if (Math.abs(change) > Math.max(AXIS_THRESHOLD, strongest)) {
                    strongest = Math.abs(change);
                    action = `AT J${i} ${change > 0 ? 1023 : 0}`;
                }
            });
        }
        if (action) {
            this.use('gamepad');
            if (!this.pressed[id]) this.other = action; // keep the first one until everything was released
            this.pressed[id] = true;
            this.last = time;
        } else if (this.pressed[id]) {
            delete this.pressed[id];
            this.last = time;
        }
    }

    /** @return detected AT command, e.g. "AT KP KEY_CTRL KEY_C", or null */
    getAction(now) {
        if (this.last === null) return null;
        if (this.other) return this.other;
        if (this.mouse) {
            let letter = MOUSE_BUTTONS[this.mouse.button];
            let duration = this.isActive() ? now - this.mouse.down : this.mouse.duration;
            if (duration >= LONG_PRESS) return 'AT H' + letter;
            return this.mouse.clicks > 1 && letter === 'L' ? 'AT CD' : 'AT C' + letter;
        }
        let characters = Array.from(this.text);
        let onlyModifiers = this.keys.every(key => MODIFIERS.includes(key));
        if (this.isText && (characters.length > 1 || (characters.length === 1 && onlyModifiers))) return 'AT KW ' + this.text; // the second one: e.g. "ä", "@"
        if (this.keys.length === 0 || this.unknown) return null;
        let duration = this.isActive() ? now - this.start : this.duration;
        return (duration >= LONG_PRESS ? 'AT KH ' : 'AT KP ') + this.keys.join(' ');
    }

    /** @return 0 - 1: time until the detection is finished */
    getProgress(now) {
        if (this.last === null || this.isActive()) return 0;
        let typing = this.type === 'keyboard' && this.isText && this.text && this.duration < LONG_PRESS;
        return Math.min(1, (now - this.last) / (typing ? PAUSE_TYPING : PAUSE));
    }

    isFinished(now) {
        return this.getProgress(now) >= 1 && !!this.getAction(now);
    }
}

export {ActionDetector};
