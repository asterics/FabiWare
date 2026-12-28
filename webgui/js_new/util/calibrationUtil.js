/**
 * Calculations of the setup wizard: finds suitable settings by observing what a user is able to do.
 * This file must not use any browser functions, because it is also used by the tests (test/webgui)
 */
let calibrationUtil = {};

calibrationUtil.PRESSURE_MIN = 0;
calibrationUtil.PRESSURE_MAX = 1023;
calibrationUtil.STRONG_FACTOR = 1.4; // a strong sip / puff has to be at least that much stronger than the gentle ones
calibrationUtil.STICK_SEQUENCE_THRESHOLD = 200; // see STICK_TRIGGER_THRESHOLD in src/input/sources.cpp

let clamp = (value, min, max) => Math.min(max, Math.max(min, Math.round(value)));
let roundUp = (value, step) => Math.ceil(value / step) * step;

/**
 * Values while the user is relaxed
 * @param values array of numbers
 * @return {baseline, noise} median and maximum distance from it
 */
calibrationUtil.getRest = function (values) {
    let sorted = values.slice().sort((a, b) => a - b);
    let baseline = sorted[Math.floor(sorted.length / 2)];
    return {baseline: baseline, noise: Math.max(baseline - sorted[0], sorted[sorted.length - 1] - baseline)};
};

/** Detects single efforts (e.g. sips) of a user and how strong they were */
class EffortDetector {
    /**
     * @param options.sign -1 if the value gets smaller (sip), 1 if it gets bigger (puff)
     * @param options.rest see getRest()
     * @param options.minPeak (optional) weaker efforts are not accepted
     */
    constructor(options) {
        this.options = Object.assign({minPeak: 0}, options);
        this.start = calibrationUtil.getMinimumEffort(options.rest);
        this.peaks = []; // accepted efforts
        this.tooWeak = false; // last effort was not accepted
        this.wrongDirection = false;
        this.current = null;
        this.lastEnd = -Infinity;
        this.wrongSince = null;
    }

    /** has to be called regularly, also if the value did not change */
    add(value, time) {
        let level = (value - this.options.rest.baseline) * this.options.sign;
        this.level = level;
        if (this.current) {
            let current = this.current;
            current.peak = Math.max(current.peak, level);
            if (level > Math.max(this.start * 0.7, current.peak * 0.25)) {
                current.lowSince = null;
            } else if (current.lowSince === null) {
                current.lowSince = time;
            }
            if (current.lowSince !== null && time - current.lowSince >= 200) {
                this.current = null;
                this.lastEnd = time;
                if (current.lowSince - current.since < 80) return; // too short, e.g. a bump
                this.tooWeak = current.peak < this.options.minPeak;
                if (!this.tooWeak) this.peaks.push(current.peak);
            }
        } else if (level > this.start) {
            this.current = {peak: level, since: time, lowSince: null};
            this.wrongDirection = false;
            this.wrongSince = null;
        } else if (level < -this.start && time - this.lastEnd > 800) { // directly after an effort the value can overshoot
            if (this.wrongSince === null) this.wrongSince = time;
            if (time - this.wrongSince >= 250) this.wrongDirection = true;
        } else {
            this.wrongSince = null;
        }
    }

    isActive() {
        return !!this.current;
    }
}

/** @return minimum distance from the baseline which can be distinguished from being relaxed */
calibrationUtil.getMinimumEffort = function (rest) {
    return Math.max(8, rest.noise * 2);
};

/**
 * Thresholds for sip or puff
 * @param sign -1 for sip, 1 for puff
 * @param rest see getRest()
 * @param gentle strengths of gentle efforts, see EffortDetector
 * @param strong strengths of strong efforts, empty if the user doesn't use them
 * @param currentStrong current threshold for strong sip / puff
 * @return {normal, strong, warning} new thresholds (absolute values), warning is 'weak' if detection could be unreliable
 */
calibrationUtil.getPressureThresholds = function (sign, rest, gentle, strong, currentStrong) {
    let limit = sign < 0 ? rest.baseline - calibrationUtil.PRESSURE_MIN : calibrationUtil.PRESSURE_MAX - rest.baseline;
    let weakest = Math.min(...gentle);
    let strongest = Math.max(...gentle);
    let minimum = rest.noise * 1.5 + 4;
    let normal = Math.max(minimum, weakest / 2);
    let strongLevel;
    if (strong && strong.length > 0) {
        strongLevel = Math.sqrt(strongest * Math.min(...strong)); // same relative distance to both
    } else { // not used: must not be reached by accident
        strongLevel = Math.max((currentStrong - rest.baseline) * sign, strongest * 1.5);
    }
    let toValue = (level) => clamp(rest.baseline + sign * Math.min(level, limit), calibrationUtil.PRESSURE_MIN, calibrationUtil.PRESSURE_MAX);
    return {
        normal: toValue(normal),
        strong: toValue(Math.max(strongLevel, normal + 5)),
        warning: normal > weakest * 0.75 ? 'weak' : ''
    };
};

/** Detects movements of the stick in all 4 directions */
class DirectionDetector {
    /** @param rest maximum movement {x, y} while the user is relaxed */
    constructor(rest) {
        this.minimum = Math.max(10, Math.max(rest.x, rest.y) * 1.5);
        this.peaks = {up: 0, down: 0, left: 0, right: 0};
        this.done = {up: false, down: false, left: false, right: false};
        this.current = null;
    }

    add(x, y) {
        let direction = Math.abs(x) > Math.abs(y) ? (x > 0 ? 'right' : 'left') : (y > 0 ? 'down' : 'up');
        let level = Math.max(Math.abs(x), Math.abs(y));
        this.current = level > this.minimum ? direction : null;
        if (this.current) this.peaks[direction] = Math.max(this.peaks[direction], level);
        // finished as soon as the stick moves back
        Object.keys(this.peaks).forEach(d => {
            if (this.peaks[d] > 0 && (d !== direction || level < this.peaks[d] * 0.5)) this.done[d] = true;
        });
    }

    isFinished() {
        return Object.values(this.done).every(done => done);
    }
}

/** @return maximum movement {x, y} of all given samples ({x, y}) */
calibrationUtil.getStickRest = function (samples) {
    return {x: Math.max(...samples.map(s => Math.abs(s.x))), y: Math.max(...samples.map(s => Math.abs(s.y)))};
};

/**
 * Deadzone: bigger than unintended movements, but smaller than the weakest intended one
 * @param rest see getStickRest()
 * @param peaks (optional) see DirectionDetector
 * @return {x, y, warning}: warning is 'weak' if intended movements are hardly stronger than unintended ones,
 *         'sequence' if they are too weak for combinations like "strong sip, then up" while the stick controls the mouse
 */
calibrationUtil.getDeadzones = function (rest, peaks) {
    let warning = '';
    let get = (restValue, directions) => {
        let deadzone = Math.max(5, restValue * 1.3 + 3);
        let used = directions.map(d => peaks ? peaks[d] : 0).filter(peak => peak > 0);
        if (used.length > 0) {
            let weakest = Math.min(...used);
            if (deadzone > weakest / 2) {
                deadzone = Math.max(weakest / 2, restValue + 1);
                warning = 'weak';
            }
            if (!warning && weakest - deadzone <= calibrationUtil.STICK_SEQUENCE_THRESHOLD) warning = 'sequence';
        }
        return clamp(Math.ceil(deadzone), 0, 1000);
    };
    let x = get(rest.x, ['left', 'right']);
    let y = get(rest.y, ['up', 'down']);
    return {x: x, y: y, warning: warning};
};

/** Measures how long the user presses and how fast he or she can press twice. Only the input which was used first is observed. */
class PressDetector {
    /**
     * @param options.double if true, two presses in succession are expected
     * @param options.ignored names of inputs which can't be used
     */
    constructor(options) {
        this.options = Object.assign({double: false, ignored: []}, options);
        this.input = null;
        this.down = null;
        this.previous = null; // first press of a double press
        this.presses = []; // durations, or {gap, duration} (longer one of both presses)
    }

    addEvent(input, active, time) {
        if (this.options.ignored.includes(input) || (this.input && this.input !== input)) return;
        if (active) {
            this.input = input;
            this.down = time;
            return;
        }
        if (this.down === null) return;
        let press = {down: this.down, up: time, duration: time - this.down};
        this.down = null;
        if (!this.options.double) {
            this.presses.push(press.duration);
        } else if (this.previous && press.down - this.previous.up < PressDetector.MAX_GAP) {
            this.presses.push({gap: press.down - this.previous.up, duration: Math.max(press.duration, this.previous.duration)});
            this.previous = null;
        } else {
            this.previous = press;
        }
    }
}
PressDetector.MAX_GAP = 1600;

/** @return time for long presses (AT LP): clearly longer than normal ones. In steps of 100 ms. */
calibrationUtil.getLongPressTime = function (durations) {
    return clamp(roundUp(Math.max(...durations) * 1.6, 100), 500, 5000);
};

/** @return maximum time between multiple presses (AT MP). The firmware uses it for the pause and for the duration of the presses. */
calibrationUtil.getMultiPressTime = function (doublePresses) {
    let longest = Math.max(...doublePresses.map(press => Math.max(press.gap, press.duration)));
    return clamp(roundUp(longest * 1.25, 50), 200, 2000);
};

export {calibrationUtil, EffortDetector, DirectionDetector, PressDetector};
