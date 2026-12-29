// Tests for recording actions with keyboard, mouse and gamepad, see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import fs from 'node:fs';
import {ActionDetector} from '../../webgui/js_new/util/actionDetector.js';

const CODES = {Control: 'ControlLeft', Shift: 'ShiftLeft', AltGraph: 'AltRight', Alt: 'AltLeft', Meta: 'MetaLeft', ' ': 'Space'};
const toEvent = (key, pressed) => ({
    key: key, code: CODES[key] || (/^[a-z]$/i.test(key) ? 'Key' + key.toUpperCase() : /^\d$/.test(key) ? 'Digit' + key : key.length > 1 ? key : 'Other' + key),
    ctrlKey: pressed.includes('Control'), altKey: pressed.includes('Alt'), metaKey: pressed.includes('Meta'), altGraph: pressed.includes('AltGraph')
});

/** @param steps e.g. ['+Control', '+c', 100, '-c', '-Control']: + press, - release, number: time in ms */
function keys(...steps) {
    let detector = new ActionDetector();
    let time = 1000;
    let pressed = [];
    for (let step of steps) {
        if (typeof step === 'number') {
            time += step;
            continue;
        }
        let key = step.substring(1);
        pressed = step[0] === '+' ? pressed.concat(key) : pressed.filter(k => k !== key);
        detector.addKey(toEvent(key, pressed), step[0] === '+', time);
        time += 10;
        assert.ok(!detector.isFinished(time));
    }
    assert.ok(detector.isFinished(time + 1500) || !detector.getAction(time + 1500));
    return detector.getAction(time + 1500);
}
const type = text => Array.from(text).flatMap(c => ['+' + c, 50, '-' + c, 200]);

test('keyboard: combinations, holding and text', () => {
    assert.strictEqual(keys(...type('a')), 'AT KP KEY_A');
    assert.strictEqual(keys('+a', 900, '-a'), 'AT KH KEY_A');
    assert.strictEqual(keys('+ArrowUp', 100, '-ArrowUp'), 'AT KP KEY_UP');
    assert.strictEqual(keys('+Control', 200, '+c', 100, '-c', 50, '-Control'), 'AT KP KEY_CTRL KEY_C');
    assert.strictEqual(keys('+Control', '+Shift', 100, '-Control', '-Shift'), 'AT KP KEY_CTRL KEY_SHIFT');
    assert.strictEqual(keys('+Control', '+Alt', '+Delete', 900, '-Control', '-Alt', '-Delete'), 'AT KH KEY_CTRL KEY_ALT KEY_DELETE');
    assert.strictEqual(keys('+Shift', '+F5', 100, '-F5', '-Shift'), 'AT KP KEY_SHIFT KEY_F5');
    assert.strictEqual(keys(...type('hello 5')), 'AT KW hello 5');
    assert.strictEqual(keys('+h', 60, '+i', 20, '-h', 60, '-i'), 'AT KW hi'); // fast typing: keys overlap
    assert.strictEqual(keys('+Shift', '+H', 50, '-H', '-Shift', 200, ...type('i')), 'AT KW Hi');
    assert.strictEqual(keys(...type('ä')), 'AT KW ä');
    assert.strictEqual(keys('+Control', '+AltGraph', '+@', 50, '-@', '-AltGraph', '-Control'), 'AT KW @'); // Windows: AltGr = Ctrl + AltGr
    assert.strictEqual(keys(...type('a'), '+Control', '+c', 100, '-c', '-Control'), 'AT KP KEY_CTRL KEY_C'); // only the last combination
    assert.strictEqual(keys(...type('ab'), '+Enter', 50, '-Enter'), 'AT KP KEY_ENTER');
    assert.strictEqual(keys('-Enter', 100, ...type('x')), 'AT KP KEY_X'); // was pressed before the start
    assert.strictEqual(keys('-PrintScreen'), 'AT KP KEY_PRINTSCREEN'); // only the release is reported
    assert.strictEqual(keys('+Meta', '+c', 100, '-Meta'), 'AT KP KEY_GUI KEY_C'); // macOS does not report the release of C
    assert.strictEqual(keys('+LaunchMail', 50, '-LaunchMail'), null); // not supported by the device
});

test('mouse: clicks, holding and wheel', () => {
    let mouse = (...steps) => {
        let detector = new ActionDetector();
        let time = 1000;
        steps.forEach(([button, duration, pause]) => {
            detector.addMouseButton(button, true, time);
            detector.addMouseButton(button, false, time += duration);
            assert.ok(!detector.isFinished(time + 100));
            time += pause || 0;
        });
        assert.ok(detector.isFinished(time + 1000));
        return detector.getAction(time + 1000);
    };
    assert.deepStrictEqual([0, 1, 2].map(button => mouse([button, 100])), ['AT CL', 'AT CM', 'AT CR']);
    assert.deepStrictEqual([0, 1, 2].map(button => mouse([button, 900])), ['AT HL', 'AT HM', 'AT HR']);
    assert.strictEqual(mouse([0, 80, 150], [0, 80]), 'AT CD');
    assert.strictEqual(mouse([0, 80, 600], [0, 80]), 'AT CL');
    assert.strictEqual(mouse([0, 80, 150], [2, 80]), 'AT CR');
    let detector = new ActionDetector();
    detector.addMouseButton(0, false, 900); // click which started the detection
    assert.strictEqual(detector.getAction(1000), null);
    detector.addWheel(100, 1000);
    assert.strictEqual(detector.getAction(1000), 'AT WU');
    detector.addWheel(-100, 1100);
    assert.strictEqual(detector.getAction(1100), 'AT WD');
    assert.ok(detector.isFinished(2000));
});

test('gamepad: buttons, axes and direction pad', () => {
    let gamepad = (mapping, rest, pressed, axes) => {
        let detector = new ActionDetector();
        let state = (buttons, values) => ({index: 0, mapping: mapping, buttons: Array.from({length: 17}, (_, i) => buttons.includes(i)), axes: values});
        detector.addGamepad(state([], rest), 1000);
        detector.addGamepad(state(pressed, axes || rest), 1050);
        assert.ok(!detector.isFinished(5000)); // still active
        detector.addGamepad(state([], rest), 1100);
        assert.ok(detector.isFinished(2000) || !detector.getAction(2000));
        return detector.getAction(2000);
    };
    assert.strictEqual(gamepad('standard', [0, 0, 0, 0], [0]), 'AT JP 1');
    assert.strictEqual(gamepad('standard', [0, 0, 0, 0], [15]), 'AT JH 90');
    assert.strictEqual(gamepad('', [0, 0, 0, 0], [15]), 'AT JP 16');
    assert.strictEqual(gamepad('standard', [0.1, 0, 0, 0], [], [0.2, -1, 0.3, 0]), 'AT J1 0');
    assert.strictEqual(gamepad('', [0, 0, -1, 0], [], [0, 0, 1, 0]), 'AT J2 1023'); // trigger: neutral position is -1
    assert.strictEqual(gamepad('standard', [0, 0, 0, 0], [], [0.3, 0.2, 0, 0]), null);
});

test('all keys which can be selected or recorded are known by the firmware', () => {
    let read = file => fs.readFileSync(new URL('../../' + file, import.meta.url), 'utf8');
    let firmware = read('src/keys.cpp');
    let tokens = name => [...firmware.match(new RegExp(`keymap_struct ${name} \\[\\] = \\{([\\s\\S]*?)\\n\\};`))[1].matchAll(/\{"(\w+)",/g)].map(m => m[1]);
    let known = tokens('keymap1').map(t => 'KEY_' + t).concat(tokens('keymap2').map(t => 'KEYPAD_' + t));
    assert.ok(known.length > 70);
    let used = [...(read('webgui/js_new/constantsGeneric.js') + read('webgui/js_new/util/actionDetector.js')).matchAll(/'((KEY|KEYPAD)_[A-Z0-9_]{2,})'/g)].map(m => m[1]);
    used = used.filter(name => !['KEY_F'].includes(name) && !name.startsWith('KEY_TAB_'));
    assert.ok(used.length > 50);
    assert.deepStrictEqual(used.filter(name => !known.includes(name)), []);
});
