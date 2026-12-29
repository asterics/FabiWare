/**
 * Calculations of the setup wizard: finds suitable settings by observing what a user is able to do.
 * This file must not use any browser functions, because it is also used by the tests (test/webgui)
 */
let calibrationUtil = {};

calibrationUtil.PRESSURE_MIN = 0;
calibrationUtil.PRESSURE_MAX = 1023;
calibrationUtil.STRONG_FACTOR = 1.4; // a strong sip / puff has to be at least that much stronger than the gentle ones
calibrationUtil.STICK_SEQUENCE_THRESHOLD = 200; // see STICK_TRIGGER_THRESHOLD in src/input/sources.cpp
calibrationUtil.MAX_DEADZONE = 500;
calibrationUtil.STICK_FOR_ACTIONS = 'actions'; // purposes of the stick, see getStickSettings()
calibrationUtil.STICK_FOR_MOUSE = 'mouse';
calibrationUtil.STICK_FOR_JOYSTICK = 'joystick';
// The cursor should be as fast as with the preset "moderate" (see C.STICK_SPEED_PRESETS) which is suitable for moving the stick that far (reach):
const MOUSE_REFERENCE = {reach: 250, sensitivity: 140, maxSpeed: 40, acceleration: 10};
const MAX_SENSITIVITY = 255;
const JOYSTICK_FULL_DEFLECTION = 512 * 50; // see scaleJoystickAxis() in src/modes.cpp

let clamp = (value, min, max) => Math.min(max, Math.max(min, Math.round(value)));
let roundUp = (value, step) => Math.ceil(value / step) * step;
let mapValues = (object, fn) => Object.fromEntries(Object.entries(object).map(([key, value]) => [key, fn(value, key)]));
let getMedian = (values) => {
    let sorted = values.slice().sort((a, b) => a - b);
    let middle = sorted.length >> 1;
    return sorted.length === 0 ? 0 : sorted.length % 2 ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2;
};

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

/**
 * Detects movements of the stick in all 4 directions. As single movements can be weaker or stronger by accident, every
 * direction has to be used several times. The order doesn't matter.
 */
class DirectionDetector {
    /**
     * @param rest maximum movement {x, y} while the user is relaxed
     * @param count number of movements which are needed for each direction
     */
    constructor(rest, count) {
        this.minimum = Math.max(10, Math.max(rest.x, rest.y) * 1.5);
        this.count = count;
        this.movements = {up: [], down: [], left: [], right: []}; // strengths of all movements
        this.current = null; // current direction, or null
        this.peak = 0; // maximum of the current movement
        this.startLevel = this.minimum;
    }

    /** has to be called regularly */
    add(x, y) {
        let levels = {up: -y, down: y, left: -x, right: x};
        let direction = Math.abs(x) > Math.abs(y) ? (x > 0 ? 'right' : 'left') : (y > 0 ? 'down' : 'up');
        let level = levels[direction];
        if (this.current) {
            if (levels[this.current] < Math.max(this.minimum, this.peak * 0.25)) {
                let onlyBeginning = this.peak < this.minimum * 2 && level > this.peak * 2; // of a movement in another direction
                if (!onlyBeginning) this.movements[this.current].push(this.peak);
                this.current = null;
                this.startLevel = Math.max(this.minimum, this.peak * 0.5); // way back to the center is no new movement
            } else if (level > this.peak) { // the direction at the farthest point counts
                this.current = direction;
                this.peak = level;
            }
        }
        if (level <= this.minimum) this.startLevel = this.minimum;
        if (!this.current && level > this.startLevel) {
            this.current = direction;
            this.peak = level;
        }
    }

    /**
     * @return strengths of the movements in a direction, without those which are much weaker than the others (e.g. bumps).
     *   A single movement which was exceptionally strong must not make all others invalid, therefore they are compared with
     *   the strongest one that is similar to enough others.
     */
    getValid(direction) {
        let sorted = this.movements[direction].slice().sort((a, b) => b - a);
        let similar = sorted.findIndex((peak, i) => peak >= sorted[0] * 0.2 && sorted[i + this.count - 1] >= peak * 0.4);
        return sorted.filter(peak => peak >= sorted[Math.max(0, similar)] * 0.4);
    }

    /** @return {up, down, left, right}: number of movements, not more than needed */
    getCounts() {
        return mapValues(this.movements, (_, direction) => Math.min(this.count, this.getValid(direction).length));
    }

    /** @return {up, down, left, right}: typical strength (median) of the movements, 0 if a direction was not used */
    getPeaks() {
        return mapValues(this.movements, (_, direction) => getMedian(this.getValid(direction)));
    }

    isFinished() {
        return !this.current && Object.values(this.getCounts()).every(count => count >= this.count);
    }
}

/** @return maximum movement {x, y} of all given samples ({x, y}) */
calibrationUtil.getStickRest = function (samples) {
    return {x: Math.max(...samples.map(s => Math.abs(s.x))), y: Math.max(...samples.map(s => Math.abs(s.y)))};
};

/**
 * Deadzone: bigger than unintended movements, but smaller than the weakest intended one
 * @param rest see getStickRest()
 * @param peaks (optional) see DirectionDetector.getPeaks()
 * @param forActions true if the directions perform actions: deadzone is half of the usual movement, the weaker one of both directions counts
 * @return {x, y, warning}: warning is 'weak' if intended movements are hardly stronger than unintended ones,
 *         'sequence' if they are too weak for combinations like "strong sip, then up" while the stick controls the mouse
 */
calibrationUtil.getDeadzones = function (rest, peaks, forActions) {
    let warning = '';
    let get = (restValue, directions) => {
        let deadzone = Math.max(5, restValue * 1.3 + 3);
        let used = directions.map(d => peaks ? peaks[d] : 0).filter(peak => peak > 0);
        if (used.length > 0) {
            let weakest = Math.min(...used);
            if (deadzone > weakest / 2) {
                deadzone = Math.max(weakest / 2, restValue + 1);
                warning = 'weak';
            } else if (forActions) {
                deadzone = weakest / 2;
            }
            if (!warning && !forActions && weakest - deadzone <= calibrationUtil.STICK_SEQUENCE_THRESHOLD) warning = 'sequence';
        }
        return clamp(Math.ceil(deadzone), 0, calibrationUtil.MAX_DEADZONE);
    };
    let x = get(rest.x, ['left', 'right']);
    let y = get(rest.y, ['up', 'down']);
    return {x: x, y: y, warning: warning};
};

/**
 * All settings of the stick
 * @param purpose what the stick is used for, see calibrationUtil.STICK_FOR_...
 * @param rest see getStickRest()
 * @param peaks (optional) see DirectionDetector.getPeaks()
 * @return {deadzoneX, deadzoneY, sensitivityX, sensitivityY, maxSpeed, acceleration, warning}: values which don't matter or can't be calculated are missing.
 *   sensitivity: the less the user is able to move the stick, the higher it is (separate values for both axes)
 *   acceleration: slower if there are many unintended movements in comparison to the intended ones
 */
calibrationUtil.getStickSettings = function (purpose, rest, peaks) {
    let forActions = purpose === calibrationUtil.STICK_FOR_ACTIONS;
    let deadzones = calibrationUtil.getDeadzones(rest, peaks, forActions);
    let settings = {deadzoneX: deadzones.x, deadzoneY: deadzones.y, warning: deadzones.warning};
    let getReach = (directions, deadzone) => { // movement outside of the deadzone, the weaker one of both directions counts
        let used = directions.map(d => peaks ? peaks[d] : 0).filter(peak => peak > 0);
        return used.length > 0 ? Math.max(5, Math.min(...used) - deadzone) : null;
    };
    let reachX = getReach(['left', 'right'], deadzones.x);
    let reachY = getReach(['up', 'down'], deadzones.y);
    if (forActions || (!reachX && !reachY)) return settings;

    let isMouse = purpose === calibrationUtil.STICK_FOR_MOUSE;
    let getSensitivity = (reach) => {
        let sensitivity = (isMouse ? MOUSE_REFERENCE.sensitivity * MOUSE_REFERENCE.reach : JOYSTICK_FULL_DEFLECTION) / reach;
        return clamp(Math.round(sensitivity / 5) * 5, 10, MAX_SENSITIVITY);
    };
    settings.sensitivityX = getSensitivity(reachX || reachY);
    settings.sensitivityY = getSensitivity(reachY || reachX);
    if (isMouse) {
        let unsteadiness = Math.max(rest.x, rest.y) / Math.min(...Object.values(peaks).filter(peak => peak > 0));
        settings.maxSpeed = MOUSE_REFERENCE.maxSpeed;
        settings.acceleration = clamp(MOUSE_REFERENCE.acceleration * (1.25 - 2.5 * unsteadiness), MOUSE_REFERENCE.acceleration / 2, MOUSE_REFERENCE.acceleration * 1.25);
    }
    return settings;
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
