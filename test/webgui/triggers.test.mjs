// Tests for the trigger functions and the learn function of the WebGUI, see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import fs from 'node:fs';
import {triggerUtil} from '../../webgui/js_new/util/triggerUtil.js';
import {LearnDetector} from '../../webgui/js_new/util/learnDetector.js';

test('notation is identical to the firmware', () => {
    let lines = fs.readFileSync(new URL('../conditions.txt', import.meta.url), 'utf8').split('\n').filter(l => l && !l.startsWith('#'));
    assert.ok(lines.length > 20);
    for (let line of lines) {
        let [text, expected] = line.split('|');
        assert.strictEqual(triggerUtil.canonical(text) || '', expected, text);
    }
});

const tr = (text, param) => text.split(' // ')[0].replace('{?}', param);
const s = text => triggerUtil.parse(text);

test('readable text', () => {
    let describe = text => triggerUtil.describe(s(text), id => id.toUpperCase(), tr);
    assert.strictEqual(describe('press(b1,2) > press(up)'), 'B1 twice, then UP');
    assert.strictEqual(describe('long(b1,1500) > press(b2,3) > release(b2)'), 'B1 long (1.5 s), then B2 3 times, then B2 released');
});

test('tree', () => {
    let list = ['press(b2)', 'press(x) > b1', 'strongsip > up', 'press(b1,2)', 'strongsip', 'b1', 'strongsip > up > b1'].map(t => ({steps: s(t)}));
    let tree = triggerUtil.toTree(list, ['b1', 'b2', 'up', 'strongsip']);
    assert.deepStrictEqual(tree.map(t => t.depth + ' ' + triggerUtil.format(t.steps)), ['0 press(b1)', '0 press(b1,2)', '0 press(b2)',
        '0 press(strongsip)', '1 press(strongsip) > press(up)', '2 press(strongsip) > press(up) > press(b1)', '0 press(x) > press(b1)']);
    let all = list.map(l => l.steps);
    assert.strictEqual(triggerUtil.getDelayReason(s('b1'), all), 'multi');
    assert.strictEqual(triggerUtil.getDelayReason(s('press(b1,2)'), all), null);
    assert.strictEqual(triggerUtil.getDelayReason(s('strongsip'), all), 'sequence');
    assert.strictEqual(triggerUtil.getDelayReason(s('b2'), all.concat([s('long(b2) > up')])), 'long');
});

test('former button numbers', () => {
    assert.strictEqual(triggerUtil.fromLegacyButton(3, 3), 'press(b3)');
    assert.strictEqual(triggerUtil.fromLegacyButton(4, 3), 'press(up)');
    assert.strictEqual(triggerUtil.fromLegacyButton(10, 5), 'press(sip)');
    assert.strictEqual(triggerUtil.fromLegacyButton(10, 5, true), 'press(bl)');
    assert.strictEqual(triggerUtil.fromLegacyButton(14, 5), 'press(strongsip) > press(up)');
    assert.strictEqual(triggerUtil.fromLegacyButton(21, 5), 'press(strongpuff) > press(right)');
    assert.strictEqual(triggerUtil.fromLegacyButton(22, 5), null);
});

function learn(...events) { // [input, press at, release at]
    let d = new LearnDetector({supersedes: {strongsip: 'sip', strongpuff: 'puff'}});
    let edges = events.flatMap(([input, down, up]) => [[down, input, true], [up, input, false]]).sort((a, b) => a[0] - b[0]);
    for (let [t, input, active] of edges) {
        assert.ok(!d.isFinished(t - 1), 'finished too early');
        d.addEvent(input, active, t);
    }
    let end = edges[edges.length - 1][0];
    assert.ok(!d.isFinished(end + 700));
    assert.ok(d.isFinished(end + 1000));
    return triggerUtil.format(d.getSteps(end + 1000));
}

test('learn function', () => {
    assert.strictEqual(learn(['b1', 0, 100]), 'press(b1)');
    assert.strictEqual(learn(['b1', 0, 100], ['b1', 250, 350]), 'press(b1,2)');
    assert.strictEqual(learn(['b1', 0, 100], ['b1', 250, 350], ['b1', 500, 600]), 'press(b1,3)');
    assert.strictEqual(learn(['b1', 0, 100], ['b1', 600, 700]), 'press(b1) > press(b1)');
    assert.strictEqual(learn(['b1', 0, 700]), 'press(b1)');
    assert.strictEqual(learn(['b1', 0, 1100], ['up', 1500, 1600]), 'long(b1) > press(up)');
    assert.strictEqual(learn(['sip', 0, 60], ['strongsip', 60, 500], ['up', 900, 1000]), 'press(strongsip) > press(up)');
    assert.strictEqual(learn(['b1', 0, 100], ['b1', 250, 350], ['sip', 700, 750], ['strongsip', 750, 1200]), 'press(b1,2) > press(strongsip)');
    assert.strictEqual(learn(['b1', 0, 2000], ['b2', 1500, 1600]), 'press(b1) > press(b2)');
    assert.strictEqual(learn(['b1', 0, 100], ['b1', 200, 300], ['b1', 400, 500], ['b1', 600, 700], ['b1', 800, 900], ['b1', 1000, 1100]), 'press(b1,5) > press(b1)');
});

test('learn: input which was already active is ignored', () => {
    let d = new LearnDetector();
    d.addEvent('b1', false, 10);
    assert.strictEqual(d.getProgress(5000), 0);
    assert.deepStrictEqual(d.getSteps(5000), []);
});
