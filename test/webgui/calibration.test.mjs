// Tests of the setup wizard: simulated users with different abilities, the firmware has to detect what they do, see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import {spawnSync} from 'node:child_process';
import {calibrationUtil, EffortDetector, DirectionDetector, PressDetector} from '../../webgui/js_new/util/calibrationUtil.js';

const SIMULATOR = process.env.SIMULATOR;
const options = {skip: !SIMULATOR && 'no simulator'};

function random(seed) { // reproducible
    return () => (seed = (seed * 16807) % 2147483647) / 2147483647;
}

/** @return pressure values every 5 ms: rising, holding and falling pressure for all efforts, with pauses, noise and overshoot */
function getCurve(user, efforts, rand) {
    let values = [];
    let add = (ms, fn) => { for (let t = 0; t < ms; t += 5) values.push(Math.max(0, Math.min(1023, Math.round(512 + user.offset + fn(t / ms) + (rand() * 2 - 1) * user.noise)))); };
    add(400, () => 0);
    for (let effort of efforts) {
        let peak = effort * (0.88 + rand() * 0.24); // never exactly the same
        add(user.rise || 120, p => peak * p);
        add(user.hold, () => peak * (0.95 + rand() * 0.05));
        add(100, p => peak * (1 - p));
        add(150, p => -peak * 0.08 * Math.sin(p * Math.PI));
        add(900, () => 0);
    }
    return values;
}

/** same procedure as in SetupWizard.js: live values arrive every 50 ms */
function measure(user, rand) {
    let rest = calibrationUtil.getRest(getCurve(user, [], rand));
    let run = (sign, strength, minPeak) => {
        let detector = new EffortDetector({sign: sign, rest: rest, minPeak: minPeak});
        getCurve(user, [strength, strength, strength].map(s => s * sign), rand).forEach((value, i) => i % 10 === 0 && detector.add(value, i * 5));
        assert.ok(!detector.wrongDirection);
        return detector.peaks;
    };
    let result = {};
    for (let [name, sign, current] of [['sip', -1, 10], ['puff', 1, 800]]) {
        let gentle = run(sign, user[name], 0);
        assert.strictEqual(gentle.length, 3, name);
        let strong = user['strong' + name] ? run(sign, user['strong' + name], Math.max(...gentle) * calibrationUtil.STRONG_FACTOR) : [];
        assert.strictEqual(strong.length, user['strong' + name] ? 3 : 0, 'strong' + name);
        result[name] = calibrationUtil.getPressureThresholds(sign, rest, gentle, strong, current);
    }
    return result;
}

const USERS = {
    'average': {noise: 2, offset: 0, hold: 300, sip: 150, strongsip: 420, puff: 130, strongpuff: 400},
    'very weak': {noise: 2, offset: 0, hold: 300, sip: 25, strongsip: 60, puff: 22, strongpuff: 50},
    'strong, sensor at its limit': {noise: 3, offset: 0, hold: 250, sip: 260, strongsip: 700, puff: 280, strongpuff: 700},
    'trembling, permanent pressure': {noise: 12, offset: 15, hold: 500, sip: 90, strongsip: 240, puff: 100, strongpuff: 260},
    'slow': {noise: 2, offset: 0, rise: 400, hold: 500, sip: 100, strongsip: 300, puff: 90, strongpuff: 280},
    'gentle only': {noise: 2, offset: 0, hold: 300, sip: 60, puff: 50}
};

for (let [name, user] of Object.entries(USERS)) {
    test('sip and puff of a simulated user: ' + name, options, () => {
        for (let seed = 1; seed <= 25; seed++) {
            let rand = random(seed * 7919);
            let settings = measure(user, rand);
            let activities = ['sip', 'strongsip', 'puff', 'strongpuff', 'puff', 'sip', 'strongpuff', 'strongsip'].filter(a => user[a]);
            let script = ['!ready', '!wait 600', 'AT TR clear', 'AT TR sip : KW sip', 'AT TR puff : KW puff', 'AT TR strongsip : KW strongsip', 'AT TR strongpuff : KW strongpuff',
                `AT TS ${settings.sip.normal}`, `AT SS ${settings.sip.strong}`, `AT TP ${settings.puff.normal}`, `AT SP ${settings.puff.strong}`];
            for (let value of getCurve(user, activities.map(a => user[a] * (a.includes('sip') ? -1 : 1)), rand)) script.push(`!pressure ${value}`, '!wait 5');
            let lines = spawnSync(SIMULATOR, [], {input: script.join('\n') + '\n', encoding: 'utf8'}).stdout.split('\r\n');
            assert.deepStrictEqual(lines.filter(l => l.startsWith('HID write')).map(l => l.substring(10)), activities, JSON.stringify({seed, settings}));
        }
    });
}

test('default settings are not suitable for a very weak user', options, () => { // makes sure that the test above is meaningful
    let user = USERS['very weak'];
    let script = ['!ready', '!wait 600', 'AT TR clear', 'AT TR sip : KW sip'];
    for (let value of getCurve(user, [-user.sip, -user.strongsip], random(1))) script.push(`!pressure ${value}`, '!wait 5');
    let output = spawnSync(SIMULATOR, [], {input: script.join('\n') + '\n', encoding: 'utf8'}).stdout;
    assert.ok(!output.includes('HID write'));
});

test('efforts: weak ones, wrong direction and short bumps', () => {
    let rest = {baseline: 512, noise: 2};
    let time = 0;
    let hold = (detector, value, ms) => { for (let end = time + ms; time < end; time += 25) detector.add(value, time); };
    let sip = new EffortDetector({sign: -1, rest: rest, minPeak: 100});
    hold(sip, 512, 500); hold(sip, 450, 300); hold(sip, 512, 1000);
    assert.deepStrictEqual([sip.peaks, sip.tooWeak], [[], true]);
    hold(sip, 300, 50); hold(sip, 512, 1000);
    assert.deepStrictEqual(sip.peaks, []);
    hold(sip, 600, 400);
    assert.ok(sip.wrongDirection);
    hold(sip, 512, 500); hold(sip, 350, 300);
    assert.ok(sip.isActive());
    hold(sip, 512, 500);
    assert.deepStrictEqual([sip.peaks, sip.tooWeak, sip.wrongDirection], [[162], false, false]);
    assert.strictEqual(calibrationUtil.getPressureThresholds(-1, {baseline: 512, noise: 10}, [21, 25, 30], [], 10).warning, 'weak');
});

test('stick: deadzone is between trembling and intended movements', options, () => {
    let rest = calibrationUtil.getStickRest([{x: 3, y: -8}, {x: -14, y: 12}, {x: 9, y: 2}]);
    assert.deepStrictEqual(rest, {x: 14, y: 12});
    let detector = new DirectionDetector(rest);
    for (let [x, y] of [[5, 5], [10, -90], [260, 20], [0, 0], [0, 240], [12, 3], [-250, -40]]) detector.add(x, y);
    assert.ok(!detector.isFinished()); // stick is still at the left
    detector.add(0, 0);
    assert.ok(detector.isFinished());
    let deadzones = calibrationUtil.getDeadzones(rest, detector.peaks);
    assert.deepStrictEqual(deadzones, {x: 22, y: 19, warning: 'sequence'});
    assert.strictEqual(calibrationUtil.getDeadzones(rest, {up: 300, down: 300, left: 300, right: 300}).warning, '');
    assert.strictEqual(calibrationUtil.getDeadzones({x: 40, y: 40}, {up: 60, down: 60, left: 60, right: 60}).warning, 'weak');
    assert.strictEqual(calibrationUtil.getDeadzones(rest).x, 22); // movements were skipped

    let run = (dx, dy) => spawnSync(SIMULATOR, [], {input: ['!ready', '!wait 600', 'AT MM 0', 'AT TR clear', 'AT TR up : KW up', 'AT TR left : KW left', `AT DX ${dx}`, `AT DY ${dy}`,
        '!stick -14 -12', '!wait 900', '!stick 0 0', '!wait 900', '!stick 5 -90', '!wait 300', '!stick 0 0', '!wait 900'].join('\n') + '\n', encoding: 'utf8'}).stdout.split('\r\n').filter(l => l.startsWith('HID write'));
    assert.deepStrictEqual(run(deadzones.x, deadzones.y), ['HID write up']);
    assert.ok(run(5, 5).length > 1); // too small: trembling performs actions
});

test('press times of slow users', options, () => {
    let single = new PressDetector({ignored: ['strongsip']});
    [['strongsip', 0, 100], ['b2', 200, 900], ['b1', 1000, 1100], ['b2', 2000, 2950]].forEach(([input, down, up]) => { single.addEvent(input, true, down); single.addEvent(input, false, up); });
    assert.deepStrictEqual(single.presses, [700, 950]);
    let longPress = calibrationUtil.getLongPressTime(single.presses);
    assert.strictEqual(longPress, 1600);

    let double = new PressDetector({double: true});
    [[0, 300], [900, 1200], [4000, 4350], [4900, 5200], [9000, 9300], [15000, 15200], [15800, 16000]].forEach(([down, up]) => { double.addEvent('b1', true, down); double.addEvent('b1', false, up); });
    assert.deepStrictEqual(double.presses, [{gap: 600, duration: 300}, {gap: 550, duration: 350}, {gap: 600, duration: 200}]); // press at 9000 was single
    let multiPress = calibrationUtil.getMultiPressTime(double.presses);
    assert.strictEqual(multiPress, 750);

    let run = (mp, lp) => spawnSync(SIMULATOR, [], {input: ['!ready', '!wait 600', 'AT TR clear', 'AT TR b1 : KW single', 'AT TR double(b1) : KW double', 'AT TR b2 : KW short', 'AT TR long(b2) : KW long', `AT MP ${mp}`, `AT LP ${lp}`,
        '!press b1', '!wait 300', '!release b1', '!wait 600', '!press b1', '!wait 300', '!release b1', '!wait 1500', '!press b2', '!wait 950', '!release b2', '!wait 1500'].join('\n') + '\n', encoding: 'utf8'}).stdout.split('\r\n').filter(l => l.startsWith('HID write')).map(l => l.substring(10));
    assert.deepStrictEqual(run(multiPress, longPress), ['double', 'short']);
    assert.deepStrictEqual(run(400, 800), ['single', 'single', 'long']);
});
