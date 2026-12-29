// Tests how the firmware stores profiles, using the firmware simulator (test/host/simulator.cpp), see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import {spawnSync} from 'node:child_process';

const SIMULATOR = process.env.SIMULATOR;
const options = {skip: !SIMULATOR && 'no simulator'};

function run(...script) {
    let result = spawnSync(SIMULATOR, [], {input: ['!ready', '!wait 600', ...script.flat()].join('\n') + '\n', encoding: 'utf8'});
    assert.strictEqual(result.status, 0, result.stderr);
    return result.stdout.split('\r\n').filter(line => !!line);
}
const names = lines => lines.filter(line => /^Profile\d+:/.test(line)).map(line => line.replace(/^Profile\d+:/, ''));
const last = lines => lines[lines.length - 1];
const save = (...list) => list.flatMap(name => ['AT TR clear', `AT TR press(b1) : KW ${name}`, `AT SA ${name}`]);
const ABCD = ['AT DE', ...save('a', 'b', 'c', 'd')];
const tap = ['!press b1', '!wait 100', '!release b1', '!wait 300'];
const active = lines => JSON.parse(lines.filter(line => line.startsWith('LIVE ')).pop().substring(5)).profile;

test('profiles can be moved', options, () => {
    for (let [from, to, expected] of [[0, 3, 'bcda'], [3, 0, 'dabc'], [1, 2, 'acbd'], [2, 1, 'acbd'], [1, 1, 'abcd']]) {
        let lines = run(ABCD, `AT MV ${from} ${to}`, 'AT LI');
        assert.strictEqual(names(lines).join(''), expected, `${from} -> ${to}`);
        assert.ok(!lines.some(line => line.startsWith('E:')));
        // every name still has its own content
        for (let name of 'abcd') assert.ok(run(ABCD, `AT MV ${from} ${to}`, `AT LO ${name}`, tap).includes('HID write ' + name));
    }
    for (let param of ['0 4', '4 0', '-1 0', '0', '', 'a b']) {
        let lines = run(ABCD, 'AT MV ' + param, 'AT LI');
        assert.ok(lines.includes('E: not found'), param);
        assert.strictEqual(names(lines).join(''), 'abcd');
    }
});

test('the active profile remains active when profiles are moved or deleted', options, () => {
    for (let name of 'abcd') {
        for (let cmd of ['AT MV 0 3', 'AT MV 3 0', 'AT MV 1 2', 'AT MV 2 1', 'AT DE b']) {
            if (cmd === 'AT DE b' && name === 'b') continue;
            let lines = run(ABCD, `AT LO ${name}`, cmd, 'AT LI', 'AT SR', '!wait 600', 'AT ER', tap);
            assert.strictEqual(names(lines)[active(lines)], name, `${name} / ${cmd}`);
            assert.strictEqual(last(lines), 'HID write ' + name);
        }
    }
});

test('deleting the active profile activates its successor', options, () => {
    for (let [name, successor] of [['a', 'b'], ['b', 'c'], ['d', 'c']]) {
        let lines = run(ABCD, `AT LO ${name}`, `AT DE ${name}`, 'AT LI', 'AT SR', '!wait 600', 'AT ER', tap);
        assert.strictEqual(names(lines)[active(lines)], successor);
        assert.strictEqual(last(lines), 'HID write ' + successor);
    }
    assert.deepStrictEqual(names(run(ABCD, 'AT LO d', 'AT RS', 'AT LI')), ['default']);
});

test('profiles can be renamed', options, () => {
    let lines = run(ABCD, 'AT RN 1 new name', 'AT LI', '!reboot', 'AT LO new name', tap);
    assert.deepStrictEqual(names(lines), ['a', 'new name', 'c', 'd']);
    assert.strictEqual(last(lines), 'HID write b');
    let errors = {'1 a': 'E: name already exists', '4 x': 'E: not found', '-1 x': 'E: not found', 'x': 'E: not found', '1': 'E: not found',
        '1 ': 'E: invalid name', ['1 ' + 'x'.repeat(41)]: 'E: invalid name', '1 a\tb': 'E: invalid name', '1  x': 'E: invalid name', '1 b': 'OK', ['1 ' + 'x'.repeat(40)]: 'OK', ['1 ' + 'ä€'.repeat(20)]: 'OK'};
    for (let param of Object.keys(errors)) assert.strictEqual(last(run(ABCD, 'AT RN ' + param)), errors[param], param);
});

test('names can be long and contain special characters', options, () => {
    let special = '.!-&+*: () "#$%/=?@_<>|~^,\'[]{}';
    for (let name of [special, 'Office & Games (TV): fast! 1+2*3 - v1.0.', 'ä€😀'.repeat(13) + 'x', ':', ': a', 'AT LO b', 'press(b1) : LO b']) {
        assert.ok(Array.from(name).length <= 40, name);
        let loading = profile => [`AT TR press(b1) : LO ${profile}`, `AT TR press(b2) : MA LO ${profile};KW x`];
        let load = loading(name);
        let lines = run(ABCD, 'AT TR clear', 'AT TR press(b1) : KW found', `AT SA ${name}`, 'AT LO a', load, 'AT SA a', '!reboot', 'AT LO a', 'AT TR list', 'AT LI', 'AT LA', tap, tap);
        assert.deepStrictEqual(names(lines), ['a', 'b', 'c', 'd', name]);
        assert.deepStrictEqual(lines.filter(line => line.startsWith('AT TR')).slice(0, 2), load);
        assert.ok(lines.includes('Profile:' + name));
        assert.strictEqual(last(lines), 'HID write found', name);
        // renamed: both directions
        lines = run(ABCD, loading('b'), 'AT SA a', `AT RN 1 ${name}`, 'AT TR list', `AT DE ${name}`, 'AT LI');
        assert.deepStrictEqual(lines.filter(line => line.startsWith('AT TR')), load);
        assert.deepStrictEqual(names(lines), ['a', 'c', 'd']);
    }
});

test('actions which load a renamed profile are adapted', options, () => {
    let actions = ['LO b', 'LO bb', 'KW LO b', 'MA CL;LO b;WA 5', 'MA  LO b', 'MA KW x\\;LO b;LO b', 'MA LO bb;KW b\\\\;CR'];
    let expected = ['LO n;\\w', 'LO bb', 'KW LO b', 'MA CL;LO n\\;\\\\w;WA 5', 'MA LO n\\;\\\\w', 'MA KW x\\;LO b;LO n\\;\\\\w', 'MA LO bb;KW b\\\\;CR'];
    let define = actions.map((action, i) => `AT TR press(b1,${i % 5 + 1})${i > 4 ? ' > press(b2)' : ''} : ${action}`);
    let result = lines => lines.filter(line => line.startsWith('AT TR')).map(line => line.substring(line.indexOf(':') + 2));
    // active profile (also in RAM), and another profile
    assert.deepStrictEqual(result(run(ABCD, 'AT TR clear', define, 'AT SA a', 'AT RN 1 n;\\w', 'AT TR list')), expected);
    assert.deepStrictEqual(result(run(ABCD, 'AT TR clear', define, 'AT SA a', 'AT LO d', 'AT RN 1 n;\\w', 'AT LO a', 'AT TR list')), expected);
    // changes which are not saved yet remain
    assert.deepStrictEqual(result(run(ABCD, 'AT TR clear', define, 'AT RN 3 z', 'AT TR list')), actions);
    let lines = run(ABCD, 'AT TR clear', 'AT TR press(b1) : MA CL;LO b', 'AT SA a', 'AT RN 1 n;\\w', tap, tap);
    assert.strictEqual(last(lines), 'HID write b');
    // profile of a former version
    lines = run(ABCD, '!file /001/02 old|AT BM 01|AT LO b|AT BM 02|AT KW LO b', 'AT RN 1 new', 'AT LO old', 'AT TR list');
    assert.deepStrictEqual(result(lines), ['LO new', 'KW LO b']);
});

test('no profile is overwritten if the storage is full', options, () => {
    let list = [...'0123456789'];
    let lines = run('AT DE', save(...list), 'AT SA more', 'AT LI');
    assert.deepStrictEqual(names(lines), list);
    assert.strictEqual(lines.filter(line => line === 'E: storage full').length, 1);
    lines = run('AT DE', save(...list), 'AT TR press(b1) : KW changed', 'AT SA 9', 'AT MV 9 0', 'AT DE 5', 'AT LI', 'AT LO 9', tap);
    assert.deepStrictEqual(names(lines), [...'901234678']);
    assert.strictEqual(last(lines), 'HID write changed');
});

test('invalid names are reported', options, () => {
    for (let name of ['', 'x'.repeat(41), 'ä'.repeat(41), ' x']) assert.strictEqual(last(run('AT SA ' + name)), 'E: invalid name');
    let lines = run(ABCD, 'AT LO c', 'AT LO unknown', tap);
    assert.ok(lines.includes('E: not found'));
    assert.strictEqual(last(lines), 'HID write c');
});

test('profiles are complete again after an interrupted move or a power failure while saving', options, () => {
    let file = (nr, name) => `!file /001/${nr} ${name}|AT TR press(b1) : KW ${name}`;
    let lines = run('AT DE', file('00', 'a'), file('02', 'c'), file('99', 'b'), file('new', 'incompl'), '!reboot', 'AT LI', 'AT LO b', tap);
    assert.deepStrictEqual(names(lines), ['a', 'c', 'b']);
    assert.strictEqual(last(lines), 'HID write b');
    assert.deepStrictEqual(names(run('AT DE', file('01', 'x'), file('09', 'y'), '!reboot', 'AT LI')), ['x', 'y']);
});

test('settings do not remain from the former profile', options, () => {
    let lines = run('AT AX 77', 'AT IT 5000', 'AT SA a', '!file /001/02 b|AT AY 33', 'AT LO a', 'AT LO b', 'AT SA b', 'AT LA');
    let b = lines.slice(lines.indexOf('Profile:b'));
    assert.ok(b.includes('AT AX 140') && b.includes('AT AY 33') && !b.some(line => line.startsWith('AT IT')));
    assert.ok(lines.includes('AT IT 5000'));
});

test('voice messages belong to their profile', options, () => {
    let sounds = ['!file /sounds/profile0 A', '!file /sounds/profile2 C'];
    let list = lines => lines.filter(line => /^profile\d/.test(line)).sort();
    assert.deepStrictEqual(list(run(ABCD, sounds, 'AT MV 0 3', 'AT AL')), ['profile1', 'profile3']);
    assert.deepStrictEqual(list(run(ABCD, sounds, 'AT DE a', 'AT AL')), ['profile1']);
    assert.deepStrictEqual(list(run(ABCD, sounds, 'AT DE b', 'AT AL')), ['profile0', 'profile1']);
});

test('files of versions which used the name "slot" are renamed', options, () => {
    let lines = run(ABCD, '!file /sounds/slot2 C', '!file /lastslot 1', '!reboot', 'AT AL', 'AT SR', '!wait 600');
    assert.ok(lines.includes('profile2') && !lines.includes('slot2'));
    assert.strictEqual(active(lines), 1);
});

test('numeric parameters are checked', options, () => {
    for (let param of ['32768', '99999999999', '-1', 'x', '']) assert.strictEqual(last(run('AT AX ' + param)), '???', param);
    assert.ok(!run('AT AX 100 ').includes('???'));
    assert.deepStrictEqual(run('AAT').concat(run('AAT AX x')).filter(line => line === 'OK' || line === '???'), ['OK', '???']);
    let lines = run('AT TR press(b1) : WA 40000');
    assert.strictEqual(last(lines), 'E: invalid action');
});
