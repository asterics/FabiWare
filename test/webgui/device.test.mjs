// Tests the interaction of WebGUI functions and firmware: uses the firmware simulator (test/host/simulator.cpp), see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import {spawnSync} from 'node:child_process';
import {triggerUtil} from '../../webgui/js_new/util/triggerUtil.js';
import {LearnDetector} from '../../webgui/js_new/util/learnDetector.js';

const SIMULATOR = process.env.SIMULATOR;
const options = {skip: !SIMULATOR && 'no simulator'};

function run(script, ...args) {
    let result = spawnSync(SIMULATOR, args, {input: script.join('\n') + '\n', encoding: 'utf8'});
    assert.strictEqual(result.status, 0, result.stderr);
    return result.stdout.split('\r\n').filter(line => !!line);
}
const START = ['!ready', '!wait 600'];
const press = (input, ms, pause) => [`!press ${input}`, `!wait ${ms}`, `!release ${input}`, `!wait ${pause}`];
const json = line => JSON.parse(line.substring(line.indexOf('{')));
const events = lines => lines.filter(line => line.startsWith('EVENT ')).map(json);
const hid = lines => lines.filter(line => line.startsWith('HID ') && line !== 'HID mouse move').map(line => line.substring(4));
const getInfo = lines => json(lines.filter(line => line.startsWith('{')).pop());

test('AT ID describes the device', options, () => {
    let starting = json(run(['AT ID'])[1]); // first line: "Initializing flash!"
    assert.strictEqual(starting.ready, false);
    let info = getInfo(run([...START, 'AT ID']));
    assert.strictEqual(info.ready, true);
    assert.deepStrictEqual(info.profiles, {max: 10, maxNameLength: 40});
    assert.deepStrictEqual(info.sources.map(s => s.type), ['buttons', 'pressure', 'stick']);
    for (let source of info.sources) {
        for (let key of ['id', 'label', 'hw', 'inputs', 'channels', 'params']) assert.ok(source[key], key);
        source.inputs.forEach(input => assert.ok(triggerUtil.parse(`press(${input.id})`)));
    }
    assert.deepStrictEqual(getInfo(run([...START, 'AT ID'], 'nosensors')).sources.map(s => s.type), ['buttons']);
});

test('live reports', options, () => {
    let lines = run([...START, 'AT SR', '!press b1', '!press right', '!wait 300', '!release right', '!wait 2000', 'AT ER', '!wait 1000']);
    let live = lines.filter(line => line.startsWith('LIVE ')).map(json);
    assert.ok(live.some(report => report.in.includes('b1') && report.v.stick[0] === 400 && report.v.pressure[0] === 512));
    assert.ok(live.length < 15, 'reports are sent only if something changes: ' + live.length);
});

test('conditions are printed as expected by the GUI', options, () => {
    let conditions = ['press(b1)', 'press(b1,2) > press(strongsip) > long(b2,1500) > release(b3)', 'long(up)'];
    let lines = run([...START, 'AT TR clear', ...conditions.map(c => `AT TR ${c} : KW a > b : c`), 'AT SA test', 'AT TR clear', 'AT LO test', 'AT TR list']);
    assert.deepStrictEqual(lines.filter(l => l.startsWith('AT TR')), conditions.map(c => `AT TR ${triggerUtil.canonical(c)} : KW a > b : c`));
});

test('former AT BM commands are converted like in the GUI', options, () => {
    let script = [...START, 'AT TR clear'];
    let expected = [];
    for (let i = 1; i <= 21; i++) {
        script.push(`AT BM ${i}`, `AT KW ${i}`);
        expected.push(`AT TR ${triggerUtil.canonical(triggerUtil.fromLegacyButton(i, 5, false))} : KW ${i}`);
    }
    let lines = run([...script, 'AT TR list']).filter(l => l.startsWith('AT TR'));
    assert.deepStrictEqual(lines.sort(), expected.sort());
});

test('profiles stored by firmware versions < 4 can still be used', options, () => {
    let file = ['old', 'AT AX 55', 'AT MM 0', 'AT LP 0', 'AT BM 01', 'AT KP KEY_A', 'AT BM 02', 'AT NC', 'AT BM 06', 'AT KW up', 'AT BM 10', 'AT HL', 'AT BM 14', 'AT CR'].join('|');
    let lines = run([`!file /001/00 ${file}`, '!reboot', ...START, ...press('b1', 100, 900), ...press('up', 100, 900), ...press('sip', 300, 900),
        ...press('strongsip', 300, 200), ...press('up', 100, 900), 'AT TR list', 'AT SA old', 'AT LA']);
    assert.ok(lines.includes('Profile:old') && lines.includes('AT AX 55') && lines.includes('AT LP 1000'));
    let triggers = ['AT TR press(b1) : KP KEY_A', 'AT TR press(up) : KW up', 'AT TR press(sip) : HL', 'AT TR press(strongsip) > press(up) : CR'];
    assert.deepStrictEqual(lines.filter(l => l.startsWith('AT TR')).map(l => l.trim()), [...triggers, ...triggers]); // in memory and after saving
    assert.ok(!lines.some(l => l.startsWith('AT BM')));
    assert.deepStrictEqual(hid(lines), ['key press KEY_A', 'write up', 'mouse press 1', 'mouse release 1', 'mouse press 2', 'mouse release 2']);
});

// learn what the user does, assign an action, repeat the same activity: action has to be performed
const ACTIVITIES = {
    'press(b1)': press('b1', 100, 1500),
    'press(b1,2)': [...press('b1', 100, 150), ...press('b1', 100, 1500)],
    'press(b3,3)': [...press('b3', 80, 100), ...press('b3', 80, 100), ...press('b3', 80, 1500)],
    'long(b2)': press('b2', 1200, 1500),
    'press(strongsip)': press('strongsip', 300, 1500),
    'press(sip)': press('sip', 300, 1500),
    'press(strongsip) > press(up)': [...press('strongsip', 300, 200), ...press('up', 200, 1500)],
    'press(b1,2) > press(strongpuff)': [...press('b1', 100, 150), ...press('b1', 100, 300), ...press('strongpuff', 300, 1500)],
    'long(b2) > press(up)': [...press('b2', 1200, 300), ...press('up', 200, 1500)],
    'press(strongpuff) > press(left) > press(b1)': [...press('strongpuff', 300, 200), ...press('left', 200, 300), ...press('b1', 100, 1500)],
};
for (let [expected, activity] of Object.entries(ACTIVITIES)) {
    test('learn and perform: ' + expected, options, () => {
        let lines = run([...START, 'AT ID', 'AT SR', 'AT LM 10', ...activity]);
        assert.deepStrictEqual(hid(lines), [], 'no actions while learning');
        let supersedes = {};
        getInfo(lines).sources.flatMap(s => s.inputs).filter(i => i.supersedes).forEach(i => supersedes[i.id] = i.supersedes);
        let detector = new LearnDetector({supersedes: supersedes});
        let last = 0;
        events(lines).forEach(event => {
            assert.ok(!detector.isFinished(event.t), 'finished too early');
            detector.addEvent(event.in, event.s === 1, event.t);
            last = event.t;
        });
        let learned = triggerUtil.format(detector.getSteps(last + 1000));
        assert.strictEqual(learned, expected);

        // with all other activities as concurrent triggers, only the right one has to be performed
        let triggers = Object.keys(ACTIVITIES).map(conditions => `AT TR ${conditions} : KW ${conditions}`);
        assert.deepStrictEqual(hid(run([...START, 'AT TR clear', ...triggers, ...activity])), ['write ' + learned]);
    });
}

test('stick moves the mouse, but not while it is used for a trigger', options, () => {
    let moved = (...script) => run([...START, 'AT TR clear', 'AT TR strongsip > up : KW x', ...script]).filter(l => l === 'HID mouse move').length > 0;
    assert.ok(moved(...press('up', 300, 500)));
    assert.ok(!moved(...press('strongsip', 300, 200), ...press('up', 300, 500)));
});

test('mounting position: rotation is applied first, then flip x / y', options, () => {
    let directions = {up: [0, -1], down: [0, 1], left: [-1, 0], right: [1, 0]};
    let nameOf = ([x, y]) => Object.keys(directions).find(d => directions[d][0] === x && directions[d][1] === y);
    let rotate = {0: ([x, y]) => [x, y], 90: ([x, y]) => [0 - y, x], 180: ([x, y]) => [0 - x, 0 - y], 270: ([x, y]) => [y, 0 - x]};
    for (let ro of [0, 90, 180, 270]) {
        for (let [fx, fy] of [[0, 0], [1, 0], [0, 1], [1, 1]]) {
            let lines = run([...START, 'AT TR clear', 'AT MM 0', `AT RO ${ro}`, `AT FX ${fx}`, `AT FY ${fy}`, ...Object.keys(directions).map(d => `AT TR ${d} : KW ${d}`),
                ...Object.keys(directions).flatMap(d => press(d, 100, 500)), 'AT SA turned', 'AT NE', '!reboot', ...START, 'AT LO turned', 'AT LA']);
            let expected = Object.values(directions).map(rotate[ro]).map(([x, y]) => 'write ' + nameOf([(fx ? 0 - x : x) + 0, (fy ? 0 - y : y) + 0]));
            assert.deepStrictEqual(hid(lines), expected, `${ro} ${fx} ${fy}`);
            let stored = lines.slice(lines.lastIndexOf('Profile:turned'));
            assert.ok(stored.includes(`AT FX ${fx}`) && stored.includes(`AT FY ${fy}`));
        }
    }
    let params = getInfo(run([...START, 'AT ID'])).sources.find(s => s.id === 'stick').params.map(p => p.cmd);
    assert.ok(params.includes('FX') && params.includes('FY'));
});

test('hold actions are released', options, () => {
    let lines = hid(run([...START, 'AT TR clear', 'AT TR b1 : KH KEY_A', 'AT TR sip : HL', '!press b1', '!wait 500', '!press sip', '!wait 300', '!release b1', '!wait 300', '!release sip', '!wait 300']));
    assert.deepStrictEqual(lines, ['key hold KEY_A', 'mouse press 1', 'key release KEY_A', 'mouse release 1']);
});
