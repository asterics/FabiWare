// Tests the feedback of the buzzer for trigger sequences and long presses, using the firmware simulator (test/host/simulator.cpp), see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import {spawnSync} from 'node:child_process';

const SIMULATOR = process.env.SIMULATOR;
const options = {skip: !SIMULATOR && 'no simulator'};
const tap = (input, ms = 80, pause = 200) => [`!press ${input}`, `!wait ${ms}`, `!release ${input}`, `!wait ${pause}`];

/** @return tones as [frequency, duration], and the pauses between them */
function run(...script) {
    let input = ['!ready', '!wait 1500', '!tones', 'AT TR clear', ...script.flat(), '!wait 3000'].join('\n') + '\n';
    let output = spawnSync(SIMULATOR, [], {input: input, encoding: 'utf8'}).stdout;
    let tones = [...output.matchAll(/^TONE (\d+) Hz, (\d+) ms at (\d+)/gm)].map(m => m.slice(1).map(Number));
    return {tones: tones.map(t => [t[0], t[1]]), pauses: tones.slice(1).map((t, i) => t[2] - tones[i][2] - tones[i][1]), output: output};
}
const SIP_ENTER = [300, 200], DONE = [300, 100], CANCEL = [250, 60];
const SEQUENCE = 'AT TR b1 > b2 > b3 : KW x';

test('every step has a higher tone', options, () => {
    let result = run(SEQUENCE, tap('b1'), tap('b2'), tap('b3'));
    assert.deepStrictEqual(result.tones, [[784, 40], [880, 40], DONE]);
    assert.ok(result.output.includes('HID write x'));
});

test('sequence is not continued', options, () => {
    let result = run(SEQUENCE, tap('b1'));
    assert.deepStrictEqual(result.tones, [[784, 40], CANCEL, CANCEL]);
    assert.ok(result.pauses[0] >= 750 && result.pauses[0] < 850, `time is over after ${result.pauses[0]} ms`);
    assert.ok(result.pauses[1] >= 40 && result.pauses[1] < 90);
});

test('single presses and learn mode are silent', options, () => {
    assert.deepStrictEqual(run('AT TR b1 : KW x', tap('b1')).tones, []);
    assert.deepStrictEqual(run(SEQUENCE, 'AT LM 5', tap('b1'), tap('b2')).tones, []);
});

test('buzzer is disabled', options, () => {
    assert.deepStrictEqual(run('AT AB 0', SEQUENCE, tap('b1'), tap('b2')).tones, []);
});

test('tones for sequences are muted, profile changes and strong sip still have tones', options, () => {
    let result = run('AT TR strongsip > up : KW x', 'AT AS 0', 'AT SA one', 'AT SA two', 'AT AB 1',
        tap('strongsip', 300, 200), tap('up', 200, 500), tap('strongsip', 300, 1500), 'AT LO two');
    assert.ok(result.output.includes('HID write x'));
    let tones = result.tones.filter(t => t[1] !== 5); // without the click for saving a profile
    assert.deepStrictEqual(tones, [SIP_ENTER, SIP_ENTER, [659, 150]]); // last one: third profile
});

test('setting is stored, default is on', options, () => {
    for (let [stored, other] of [['0', '1'], ['2', '0'], ['3', '1']]) {
        let output = run(`AT AS ${stored}`, 'AT SA one', `AT AS ${other}`, '!reboot', 'AT LA').output;
        let values = [...output.matchAll(/^AT AS (\d)/gm)].map(m => m[1]);
        assert.ok(values.length > 0 && values.every(value => value === stored));
    }
    assert.match(run('AT SA one', 'AT LA').output, /^AT AS 1/m);
});

test('long presses: every time which has passed is indicated by a higher tone', options, () => {
    let long = [[1175, 60], [1397, 60], [1760, 60]];
    let triggers = ['AT TR b1 : KW a', 'AT TR long(b1) : KW b', 'AT TR long(b1,2000) : KW c', 'AT TR long(b1,3000) : KW d'];
    let result = run(triggers, 'AT AS 2', tap('b1', 2300));
    assert.deepStrictEqual(result.tones, long.slice(0, 2));
    assert.ok(result.output.includes('HID write c'));
    assert.ok(Math.abs(result.pauses[0] + 60 - 1000) <= 20, `pause ${result.pauses[0]}`);
    assert.deepStrictEqual(run(triggers, 'AT AS 2', tap('b1', 3500)).tones, long);
    assert.deepStrictEqual(run(triggers, 'AT AS 2', tap('b1', 500)).tones, []);
    assert.deepStrictEqual(run(triggers, 'AT AS 1', tap('b1', 3500)).tones, []);
    assert.deepStrictEqual(run(triggers, 'AT AS 0', tap('b1', 3500)).tones, []);
    assert.deepStrictEqual(run(triggers, 'AT AS 2', 'AT AB 0', tap('b1', 3500)).tones, []);
});

test('tones for sequences and long presses can be selected separately', options, () => {
    let triggers = ['AT TR b1 > b2 : KW x', 'AT TR long(b3) : KW y'];
    let input = [tap('b1'), tap('b2', 80, 500), tap('b3', 1500)].flat();
    let steps = [[784, 40], DONE], long = [[1175, 60]];
    [[0, []], [1, steps], [2, long], [3, steps.concat(long)]].forEach(([value, tones]) => assert.deepStrictEqual(run(triggers, `AT AS ${value}`, input).tones, tones, `AT AS ${value}`));
    assert.deepStrictEqual(run(triggers, 'AT AS 2', 'AT AS 4', 'AT AS -1', input).tones, long); // invalid values are ignored
    // the end of a sequence is only indicated once
    let sequence = 'AT TR b1 > long(b2) : KW x';
    assert.deepStrictEqual(run(sequence, 'AT AS 3', tap('b1'), tap('b2', 1500)).tones, steps);
    assert.deepStrictEqual(run(sequence, 'AT AS 2', tap('b1'), tap('b2', 1500)).tones, long);
});

test('strong sip has its own tone, the tone for the step follows', options, () => {
    let script = 'AT TR strongsip > up : KW x';
    let result = run(script, tap('strongsip', 300, 200), tap('up', 200, 500));
    assert.deepStrictEqual(result.tones, [SIP_ENTER, [784, 40], DONE]);
    assert.ok(result.pauses[0] >= 40 && result.pauses[0] < 60);
    assert.deepStrictEqual(run(script, tap('strongsip', 300, 200)).tones, [SIP_ENTER, [784, 40], CANCEL, CANCEL]);
    assert.deepStrictEqual(run('AT TR strongsip : KW x', tap('strongsip', 300, 200)).tones, [SIP_ENTER]);
});

test('fast input: outdated tones are not played, tones are not cut off by previous ones', options, () => {
    let result = run('AT TR strongsip > b1 : KW x', '!press strongsip', '!wait 150', ...tap('b1', 60), '!release strongsip');
    assert.strictEqual(result.tones[0][0], 300);
    assert.ok(result.tones[0][1] < 200); // replaced by the next tone ...
    assert.deepStrictEqual(result.tones.slice(1), [DONE]); // ... which has its full length
});
