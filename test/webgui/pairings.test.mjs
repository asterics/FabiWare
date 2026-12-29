// Tests the rules for paired Bluetooth devices (src/pairings.cpp), using the firmware simulator (test/host/simulator.cpp), see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import {spawnSync} from 'node:child_process';

const SIMULATOR = process.env.SIMULATOR;
const options = {skip: !SIMULATOR && 'no simulator'};

const PC = '0-A1B2C3D4E5F6';
const PHONE = '1-C0FFEE123456';
const TABLET = '1-D00000000001';

function run(...script) {
    let result = spawnSync(SIMULATOR, [], {input: ['!ready', '!wait 600', ...script.flat(Infinity)].join('\n') + '\n', encoding: 'utf8'});
    assert.strictEqual(result.status, 0, result.stderr);
    return result.stdout.split('\r\n').filter(line => !!line);
}
const lists = lines => lines.filter(line => line.startsWith('{"devices"')).map(line => JSON.parse(line));
const devices = lines => lists(lines).pop().devices;
const rules = lines => Object.fromEntries(devices(lines).map(d => [d.address, d.rule]));
const connected = lines => devices(lines).filter(d => d.connected).map(d => d.address);
const bt = lines => lines.filter(line => line.startsWith('BT ')).map(line => line.split(' ').slice(1, 3).join(' '));
const pair = (...list) => list.flatMap(address => [`!bt pair ${address}`, '!wait 50', '!bt disconnect', '!wait 50']);

test('paired devices are listed with the connected one', options, () => {
    assert.deepStrictEqual(lists(run('AT BP list')), [{devices: [], max: 16, pairing: false, oldKey: ''}]);
    let lines = run(pair(PC, PHONE), 'AT BP list', `!bt connect ${PC}`, 'AT BP');
    assert.deepStrictEqual(lists(lines)[0].devices.map(d => d.connected), [false, false]);
    assert.deepStrictEqual(connected(lines), [PC]);
    assert.deepStrictEqual(rules(lines), {[PC]: 'allow', [PHONE]: 'allow'});
});

test('the name of the host is read and kept', options, () => {
    let name = (text, ...more) => devices(run(`!bt name ${text}`, `!bt pair ${PC}`, '!wait 5000', ...more, 'AT BP list'))[0].name;
    assert.strictEqual(name('Büro-PC'), 'Büro-PC');
    assert.strictEqual(name('Büro-PC', '!bt disconnect', '!reboot'), 'Büro-PC');
    assert.strictEqual(name('Büro-PC', '!bt disconnect', '!wait 50', '!bt name neu', `!bt connect ${PC}`, '!wait 5000'), 'neu');
    assert.strictEqual(name('a "b" \\c'), "a 'b' /c"); // must not damage the JSON object
    for (let n = 55; n < 63; n++) { // too long, incomplete characters at the end
        let result = name('x'.repeat(n) + 'ü€😀');
        assert.ok(result.startsWith('x'.repeat(n)) && !result.includes('\ufffd'), result);
    }
    assert.strictEqual(devices(run(`!bt name PC`, `!bt pair ${PC}`, '!wait 1000', 'AT BP list'))[0].name, ''); // not immediately
});

test('a removed device is disconnected and has to be paired again', options, () => {
    let lines = run(pair(PC, PHONE), `!bt connect ${PC}`, '!wait 50', `AT BP remove ${PC}`, '!wait 50', 'AT BP list', `!bt connect ${PC}`, `!bt connect ${PHONE}`);
    assert.ok(lines.includes('OK'));
    assert.deepStrictEqual(rules(lines), {[PHONE]: 'allow'});
    assert.deepStrictEqual(bt(lines).slice(2), [`connected ${PC}`, `refused ${PC}`, `refused ${PC}`, `connected ${PHONE}`]);
    // it still has its old key after a restart
    lines = bt(run(pair(PC), `AT BP remove ${PC}`, '!reboot', '!wait 10000', `!bt connect ${PC}`));
    assert.deepStrictEqual(lines.slice(1), [`refused ${PC}`]);
    // former rules do not apply after pairing again
    lines = run(pair(PC), `AT BP block ${PC}`, `AT BP remove ${PC}`, '!reboot', pair(PC), 'AT BP list');
    assert.deepStrictEqual(rules(lines), {[PC]: 'allow'});
});

// worst case: a device which tries to connect with the old key and also to pair again by itself
test('a removed device can not pair again by itself, but another one can be paired', options, () => {
    let attempts = n => Array.from({length: n}, (_, i) => ['!wait 700', `!bt ${i % 3 ? 'pairtemp' : 'connect'} ${PC}`]);
    let start = [`!bt pair ${PC}`, '!wait 50', `AT BP remove ${PC}`, attempts(30)];
    let lines = bt(run(start)).slice(1);
    assert.strictEqual(lines.length, 31);
    assert.ok(lines.every(line => line === `refused ${PC}`));
    lines = run(start, `!bt pair ${PHONE}`, attempts(10), 'AT BP list');
    assert.deepStrictEqual(connected(lines), [PHONE]);
    // removed on both sides: the user can pair it again
    lines = run(start, '!wait 6000', `!bt pair ${PC}`, '!wait 5000', 'AT BP list');
    assert.deepStrictEqual(connected(lines), [PC]);
});

test('a device which does not store the pairing is listed while it is connected, and can be removed', options, () => {
    let lines = run('!bt name PC', `!bt pairtemp ${PC}`, '!wait 5000', 'AT BP list', '!bt disconnect', '!wait 50', 'AT BP list');
    assert.deepStrictEqual(lists(lines).map(l => l.devices), [[{address: PC, name: 'PC', rule: 'allow', connected: true, stored: false}], []]);
    lines = run(pair(PHONE), `!bt pairtemp ${PC}`, '!wait 2000', `AT BP remove ${PC}`, '!wait 50', 'AT BP list', '!wait 700', `!bt pairtemp ${PC}`);
    assert.deepStrictEqual(rules(lines), {[PHONE]: 'allow'});
    assert.deepStrictEqual(bt(lines).slice(1), [`connected ${PC}`, `refused ${PC}`, `refused ${PC}`]);
});

// e.g. flashing the firmware erases all pairings, but not the keys of the PCs and phones
test('a device with an old key is reported, and can pair again if it was not removed by the user', options, () => {
    let lines = run(`!bt connect ${PC}`, '!wait 50', 'AT BP list', '!wait 200', `!bt pair ${PC}`, '!wait 50', 'AT BP list');
    assert.deepStrictEqual(lists(lines).map(l => l.oldKey), [PC, '']);
    assert.deepStrictEqual(bt(lines), [`connected ${PC}`]);
    assert.deepStrictEqual(connected(lines), [PC]);
    lines = run(pair(PC), `AT BP remove ${PC}`, '!wait 1000', `!bt connect ${PC}`, 'AT BP list', '!wait 31000', 'AT BP list');
    assert.deepStrictEqual(lists(lines).map(l => l.oldKey), [PC, '']);
});

test('removed devices are remembered after a restart until they are paired again', options, () => {
    let start = [pair(PC, PHONE), `AT BP remove ${PC}`, `AT BP remove ${PHONE}`, '!reboot', '!wait 6000'];
    assert.deepStrictEqual(bt(run(start, `!bt connect ${PC}`, '!wait 700', `!bt pairtemp ${PC}`)).slice(2), [`refused ${PC}`, `refused ${PC}`]);
    let lines = run(start, `!bt pair ${PHONE}`, '!wait 100', '!bt disconnect', '!wait 100', `!bt pair ${PC}`, '!wait 100', '!bt disconnect', '!reboot',
        `!bt connect ${PC}`, '!wait 100', 'AT BP list');
    assert.deepStrictEqual(connected(lines), [PC]);
    assert.deepStrictEqual(rules(lines), {[PC]: 'allow', [PHONE]: 'allow'});
});

test('pairing mode: known devices are refused until a new one was paired', options, () => {
    let attempts = n => Array.from({length: n}, () => ['!wait 700', `!bt connect ${PC}`]);
    let start = [pair(TABLET), `!bt pair ${PC}`, '!wait 50', 'AT BP pair', '!wait 50', 'AT BP list', attempts(20), `!bt connect ${TABLET}`];
    let lines = run(start);
    assert.strictEqual(lists(lines)[0].pairing, true);
    assert.deepStrictEqual(connected(lines), []);
    assert.ok(bt(lines).slice(2).every(line => line.startsWith('refused')));
    // new device
    lines = run(start, `!bt pair ${PHONE}`, attempts(5), 'AT BP list');
    assert.strictEqual(lists(lines).pop().pairing, false);
    assert.deepStrictEqual(connected(lines), [PHONE]);
    assert.deepStrictEqual(rules(lines), {[TABLET]: 'allow', [PC]: 'allow', [PHONE]: 'allow'});
    lines = run(start, `!bt pair ${PHONE}`, '!wait 1000', '!bt disconnect', '!wait 50', `!bt connect ${PC}`, 'AT BP list');
    assert.deepStrictEqual(connected(lines), [PC]); // all devices are accepted again
    // a device which has lost its own pairing is still known here
    lines = run(pair(PC), 'AT BP pair', `!bt pair ${PC}`, 'AT BP list');
    assert.deepStrictEqual([connected(lines), lists(lines).pop().pairing], [[PC], false]);
});

test('pairing mode ends after some time or by a command', options, () => {
    let state = (...script) => lists(run(pair(PC, PHONE), script, 'AT BP list')).pop().pairing;
    assert.strictEqual(state('AT BP pair', '!wait 119000'), true);
    assert.strictEqual(state('AT BP pair', '!wait 121000'), false);
    assert.strictEqual(state('AT BP pair', 'AT BP pair stop'), false);
    assert.strictEqual(state('AT BP pair', `AT BP prefer ${PC}`), false);
    assert.deepStrictEqual(connected(run(pair(PC), 'AT BP pair', '!wait 1000', 'AT BP pair stop', `!bt connect ${PC}`, 'AT BP list')), [PC]);
    // a preferred device also has priority afterwards, but not during pairing mode
    let lines = bt(run(pair(PC, PHONE), `AT BP prefer ${PC}`, 'AT BP pair', `!bt connect ${PC}`, 'AT BP pair stop', `!bt connect ${PHONE}`, `!bt connect ${PC}`)).slice(2);
    assert.deepStrictEqual(lines, [`refused ${PC}`, `refused ${PHONE}`, `connected ${PC}`]);
});

test('a blocked device can not connect, not even after pairing again or a restart', options, () => {
    let lines = run(pair(PC, PHONE), `!bt connect ${PC}`, '!wait 50', `AT BP block ${PC}`, '!wait 50', 'AT BP list', `!bt connect ${PC}`, '!wait 50', '!reboot',
        '!wait 20000', `!bt pair ${PC}`, '!wait 50', `!bt connect ${PHONE}`, '!wait 50', '!bt disconnect', '!wait 50', `AT BP allow ${PC}`, `!bt connect ${PC}`);
    assert.deepStrictEqual(connected(lines), []);
    assert.deepStrictEqual(rules(lines), {[PC]: 'block', [PHONE]: 'allow'});
    assert.deepStrictEqual(bt(lines).slice(2), [`connected ${PC}`, `refused ${PC}`, `refused ${PC}`, `refused ${PC}`, `connected ${PHONE}`, `connected ${PC}`]);
});

test('other devices have to wait for the preferred one after the start', options, () => {
    let start = [pair(PC, PHONE), `AT BP prefer ${PHONE}`, '!reboot'];
    assert.deepStrictEqual(bt(run(start, `!bt connect ${PC}`, `!bt connect ${PHONE}`)).slice(2), [`refused ${PC}`, `connected ${PHONE}`]);
    // refused attempts do not extend the time
    let attempts = Array.from({length: 11}, () => ['!wait 1000', `!bt connect ${PC}`]);
    let lines = bt(run(start, attempts)).slice(2);
    assert.deepStrictEqual([...new Set(lines)], [`refused ${PC}`, `connected ${PC}`]);
    assert.strictEqual(lines.filter(line => line.startsWith('refused')).length, 9);
    // a new device can be paired at any time
    assert.deepStrictEqual(bt(run(start, `!bt pair ${TABLET}`, '!wait 500')).slice(2), [`connected ${TABLET}`]);
});

test('other devices have to wait for the preferred one after the end of a connection', options, () => {
    let lines = bt(run(pair(PC, PHONE), `AT BP prefer ${PHONE}`, `!bt connect ${PHONE}`, '!wait 30000', '!bt disconnect', '!wait 100', `!bt connect ${PC}`, '!wait 11000', `!bt connect ${PC}`, '!wait 30000')).slice(2);
    assert.deepStrictEqual(lines, [`connected ${PHONE}`, `refused ${PC}`, `connected ${PC}`]);
});

test('selecting a preferred device disconnects another one', options, () => {
    let lines = run(pair(PC, PHONE), `!bt connect ${PC}`, '!wait 50', `AT BP prefer ${PHONE}`, '!wait 50', `!bt connect ${PC}`, `!bt connect ${PHONE}`, 'AT BP list');
    assert.deepStrictEqual(bt(lines).slice(2), [`connected ${PC}`, `refused ${PC}`, `refused ${PC}`, `connected ${PHONE}`]);
    // it stays connected if it is the selected one
    lines = run(pair(PC, PHONE), `!bt connect ${PC}`, '!wait 50', `AT BP prefer ${PC}`, '!wait 20000', 'AT BP list');
    assert.deepStrictEqual(connected(lines), [PC]);
    // there is only one preferred device
    lines = run(pair(PC, PHONE), `AT BP prefer ${PC}`, `AT BP prefer ${PHONE}`, '!reboot', 'AT BP list');
    assert.deepStrictEqual(rules(lines), {[PC]: 'allow', [PHONE]: 'prefer'});
});

test('nobody has to wait if there is no preferred device any more', options, () => {
    for (let command of [`allow ${PHONE}`, `block ${PHONE}`, `remove ${PHONE}`]) {
        assert.deepStrictEqual(bt(run(pair(PC, PHONE), `AT BP prefer ${PHONE}`, `AT BP ${command}`, `!bt connect ${PC}`)).slice(2), [`connected ${PC}`], command);
    }
});

test('the oldest pairing is replaced if there are too many', options, () => {
    let list = Array.from({length: 17}, (_, i) => '1-C000000000' + (i + 10));
    let lines = run(pair(...list.slice(0, 16)), `AT BP prefer ${list[0]}`, pair(list[16]), '!wait 100', 'AT BP list');
    assert.deepStrictEqual(devices(lines).map(d => d.address), list.slice(1));
    assert.ok(devices(lines).every(d => d.rule === 'allow'));
});

test('pairings, names and rules are kept after a firmware update', options, () => {
    let start = ['!bt name PC', `!bt pair ${PC}`, '!wait 5000', '!bt disconnect', '!wait 50', pair(PHONE, TABLET), `AT BP prefer ${PC}`, `AT BP block ${TABLET}`, '!wait 8000'];
    let lines = run(start, 'AT BP list', '!flash', 'AT BP list', `!bt connect ${PC}`, '!wait 10000', 'AT BP list', '!flash', '!flash', '!wait 10000', 'AT BP list', `!bt connect ${TABLET}`);
    let [before, after, later, again] = lists(lines).map(l => l.devices);
    assert.strictEqual(before.length, 3);
    assert.deepStrictEqual(after, before);
    assert.deepStrictEqual(later, before.map(d => ({...d, connected: d.address === PC})));
    assert.deepStrictEqual(again, before);
    assert.deepStrictEqual(bt(lines).slice(3), [`connected ${PC}`, `refused ${TABLET}`]);
});

test('a removed pairing is not restored by a firmware update', options, () => {
    let lines = run(pair(PC, PHONE), '!wait 8000', `AT BP remove ${PC}`, '!flash', 'AT BP list', '!wait 6000', `!bt connect ${PC}`, `!bt connect ${PHONE}`);
    assert.deepStrictEqual(rules(lines), {[PHONE]: 'allow'});
    assert.deepStrictEqual(bt(lines).slice(2), [`refused ${PC}`, `connected ${PHONE}`]);
});

test('the copy of the keys is only written if they have changed', options, () => {
    let copies = (...script) => run(script, 'AT BP log').filter(line => line.includes('keys copied')).length;
    assert.strictEqual(copies('!wait 60000'), 1); // keys of the device itself
    assert.strictEqual(copies('!wait 10000', pair(PC), '!wait 60000', `!bt connect ${PC}`, '!wait 60000', '!reboot', '!wait 60000', '!flash', '!wait 60000'), 2);
    assert.strictEqual(copies('!wait 10000', pair(PC), '!wait 10000', pair(PHONE), '!wait 60000'), 3);
});

test('a missing or damaged copy of the keys is replaced', options, () => {
    for (let damage of ['!file /btkeys BT1xyz', '!file /btkeys x', '!file /btkeys BT1']) {
        let lines = run(pair(PC), '!wait 8000', damage, '!flash', 'AT BP list', pair(PHONE), '!wait 10000', '!flash', 'AT BP list');
        assert.deepStrictEqual(lists(lines).map(l => l.devices.map(d => d.address)), [[], [PHONE]], damage);
        // the keys of the library are not touched if they exist
        assert.deepStrictEqual(Object.keys(rules(run(pair(PC), '!wait 8000', damage, '!reboot', '!wait 10000', '!flash', 'AT BP list'))), [PC], damage);
    }
});

test('events are logged', options, () => {
    let lines = run(pair(PC), `AT BP remove ${PC}`, 'AT BP log');
    assert.ok(lines.some(line => /^\d+ removed, pairings in database: 0$/.test(line)));
    assert.strictEqual(lines.pop(), 'OK');
});

test('invalid parameters are refused', options, () => {
    for (let parameter of ['remove', 'remove ', 'block 1', `block ${PHONE}`, `block ${PC.replace('A', 'G')}`, 'block 0A1B2C3D4E5F6', 'x']) {
        assert.ok(run(pair(PC), 'AT BP ' + parameter).includes('E: not found'), parameter);
    }
    let lines = run(pair(PC), `AT BP forget ${PC}`, 'AT BP list');
    assert.ok(lines.includes('E: unknown parameter'));
    assert.deepStrictEqual(rules(lines), {[PC]: 'allow'});
});

test('buttons can switch between two devices', options, () => {
    let press = b => [`!press ${b}`, '!wait 100', `!release ${b}`, '!wait 300'];
    let lines = run(pair(PC, PHONE), 'AT TR clear', `AT TR press(b1) : BP prefer ${PC}`, `AT TR press(b2) : BP prefer ${PHONE}`,
        press('b1'), `!bt connect ${PC}`, press('b2'), `!bt connect ${PC}`, `!bt connect ${PHONE}`, press('b1'), `!bt connect ${PC}`, 'AT BP list');
    assert.deepStrictEqual(bt(lines).slice(2), [`connected ${PC}`, `refused ${PC}`, `refused ${PC}`, `connected ${PHONE}`, `refused ${PHONE}`, `connected ${PC}`]);
    assert.deepStrictEqual(rules(lines), {[PC]: 'prefer', [PHONE]: 'allow'});
});

test('next device is activated', options, () => {
    let preferred = (...script) => devices(run(script, 'AT BP list')).filter(d => d.rule === 'prefer').map(d => d.address);
    let start = pair(PC, PHONE, TABLET);
    assert.deepStrictEqual([0, 1, 2, 3, 4].map(n => preferred(start, Array(n).fill('AT BN'))), [[], [PC], [PHONE], [TABLET], [PC]]);
    // the connected device is replaced, also if the preferred one was not reachable
    assert.deepStrictEqual(preferred(start, `!bt connect ${PC}`, '!wait 50', 'AT BN'), [PHONE]);
    assert.deepStrictEqual(preferred(start, `AT BP prefer ${PC}`, '!wait 11000', `!bt connect ${PHONE}`, '!wait 50', 'AT BN'), [TABLET]);
    assert.deepStrictEqual(preferred(pair(PC, PHONE), `AT BP prefer ${PC}`, '!wait 11000', `!bt connect ${PHONE}`, '!wait 50', 'AT BN'), [PC]);
    // blocked devices are skipped
    assert.deepStrictEqual(preferred(start, `AT BP block ${PHONE}`, 'AT BN', 'AT BN'), [TABLET]);
    assert.deepStrictEqual(rules(run(start, `AT BP block ${PHONE}`, 'AT BN', 'AT BN', 'AT BP list'))[PHONE], 'block');
    // only one device, no device
    let lines = run(pair(PC), `!bt connect ${PC}`, '!wait 50', 'AT BN', '!wait 50', 'AT BP list');
    assert.ok(lines.includes('OK'));
    assert.deepStrictEqual(connected(lines), [PC]);
    assert.ok(run('AT BN').includes('E: not found'));
    assert.ok(run(pair(PC), `AT BP block ${PC}`, 'AT BN').includes('E: not found'));
});

test('device is activated by name or address', options, () => {
    let named = (address, name) => [`!bt name ${name}`, `!bt pair ${address}`, '!wait 5000', '!bt disconnect', '!wait 50'];
    let start = [named(PC, 'Büro PC: 1. (TV)'), named(PHONE, 'Phone'), named(TABLET, 'Phone')];
    let preferred = (...script) => devices(run(start, script, 'AT BP list')).filter(d => d.rule === 'prefer').map(d => d.address);
    assert.deepStrictEqual(preferred('AT BA Büro PC: 1. (TV)'), [PC]);
    assert.deepStrictEqual(preferred('AT BA Phone'), [PHONE]);
    assert.deepStrictEqual(preferred(`AT BP block ${PHONE}`, 'AT BA Phone'), [TABLET]);
    assert.deepStrictEqual(preferred(`AT BA ${TABLET}`), [TABLET]);
    for (let name of ['phone', 'Phon', 'Phone 2', '', ' ', '1-000000000000', 'x'.repeat(300)]) {
        let lines = run(start, `AT BP prefer ${PC}`, `AT BA ${name}`, 'AT BP list');
        assert.ok(lines.includes('E: not found'), name);
        assert.strictEqual(rules(lines)[PC], 'prefer');
    }
    assert.ok(run(start, `AT BP block ${PC}`, `AT BA ${PC}`).includes('E: blocked'));
});

test('buttons and macros can activate devices, the actions are kept after a restart', options, () => {
    let press = b => [`!press ${b}`, '!wait 100', `!release ${b}`, '!wait 300'];
    let start = ['!bt name Büro PC', `!bt pair ${PC}`, '!wait 5000', '!bt disconnect', '!wait 50', pair(PHONE), 'AT TR clear', 'AT TR press(b1) : BN', 'AT TR press(b2) : BA Büro PC',
        'AT TR press(b3) : MA WA 10;BA Büro PC;WA 10', 'AT SA mouse', '!reboot', '!wait 600', 'AT LO mouse'];
    let preferred = (...script) => devices(run(start, script, 'AT BP list')).filter(d => d.rule === 'prefer').map(d => d.address);
    assert.deepStrictEqual(preferred(press('b1')), [PC]);
    assert.deepStrictEqual(preferred(press('b1'), press('b1')), [PHONE]);
    assert.deepStrictEqual(preferred(press('b1'), press('b1'), press('b2')), [PC]);
    assert.deepStrictEqual(preferred(press('b1'), press('b1'), press('b3')), [PC]);
    let lines = run(start, `!bt connect ${PC}`, press('b1'), `!bt connect ${PC}`, `!bt connect ${PHONE}`, 'AT BP list');
    assert.deepStrictEqual(connected(lines), [PHONE]);
});

test('joystick via Bluetooth: off by default, the setting is stored', options, () => {
    let states = lines => lines.filter(line => line.startsWith('{"joystick"'));
    let changes = lines => lines.filter(line => line.startsWith('HID bluetooth joystick'));
    let [on, off] = ['{"joystick":true,"applied":true}', '{"joystick":false,"applied":true}'];
    let lines = run('AT BJ state', 'AT BJ on', 'AT BJ on', 'AT BJ', '!reboot', '!ready', '!wait 600', 'AT BJ', 'AT DE', 'AT BJ', 'AT BJ OFF', '!reboot', '!ready', '!wait 600', 'AT BJ');
    assert.deepStrictEqual(states(lines), [off, on, on, on, off]);
    assert.deepStrictEqual(changes(lines), ['HID bluetooth joystick 1', 'HID bluetooth joystick 0']);
    assert.ok(run('AT BJ 1').includes('E: unknown parameter'));
    assert.ok(JSON.parse(run('AT ID').find(line => line.startsWith('{"device"'))).features.includes('bt-joystick'));
});
