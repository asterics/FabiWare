/**
 * Functions for trigger conditions as used by the command "AT TR <conditions> : <action>".
 * The notation has to be identical to src/input/triggers.cpp of the firmware, see doc/protocol.md
 *
 * A trigger consists of 1-5 steps: {gesture: 'press' | 'long' | 'release', input: 'b1', count: 1-5 (press), ms: 0 = default (long)}
 *
 * This file must not use any browser functions, because it is also used by the tests (test/webgui)
 */
let triggerUtil = {};

triggerUtil.MAX_STEPS = 5;
triggerUtil.MAX_COUNT = 5;
triggerUtil.MAX_MS = 30000;
const MAX_INPUT_LENGTH = 15;

const ALIASES = {
    press: {gesture: 'press', count: 1},
    tap: {gesture: 'press', count: 1},
    double: {gesture: 'press', count: 2},
    triple: {gesture: 'press', count: 3},
    long: {gesture: 'long'},
    release: {gesture: 'release'}
};

/**
 * @param text conditions, e.g. "press(b1,2) > press(up)"
 * @return array of steps or null if the conditions are invalid
 */
triggerUtil.parse = function (text) {
    let steps = (text || '').toLowerCase().split('>').map(parseStep);
    return steps.length <= triggerUtil.MAX_STEPS && steps.every(step => !!step) ? steps : null;
};

function parseStep(text) {
    text = text.trim();
    let match = text.match(/^([a-z]+)\s*\(\s*([a-z0-9_-]+)\s*(?:,\s*(\d+)\s*)?\)$/);
    if (!match && /^[a-z0-9_-]+$/.test(text)) {
        match = [text, 'press', text]; // only name of an input
    }
    if (!match || match[2].length > MAX_INPUT_LENGTH) return null;
    let alias = ALIASES[match[1]];
    if (!alias) return null;
    let step = {gesture: alias.gesture, input: match[2], count: alias.count || 1, ms: 0};
    if (match[3] !== undefined) {
        let number = parseInt(match[3]);
        if (step.gesture === 'press' && alias.count === 1 && number >= 1 && number <= triggerUtil.MAX_COUNT) {
            step.count = number;
        } else if (step.gesture === 'long' && number >= 1 && number <= triggerUtil.MAX_MS) {
            step.ms = number;
        } else {
            return null;
        }
    }
    return step;
}

/** @return conditions as canonical text, identical to the output of the firmware */
triggerUtil.format = function (steps) {
    return steps.map(step => {
        let param = '';
        if (step.gesture === 'press' && step.count > 1) param = ',' + step.count;
        if (step.gesture === 'long' && step.ms) param = ',' + step.ms;
        return `${step.gesture}(${step.input}${param})`;
    }).join(' > ');
};

triggerUtil.canonical = function (text) {
    let steps = triggerUtil.parse(text);
    return steps ? triggerUtil.format(steps) : null;
};

/**
 * readable text for the user
 * @param steps
 * @param getLabel function returning the (translated) label of an input
 * @param translate function for translating texts "english // german"
 */
triggerUtil.describe = function (steps, getLabel, translate) {
    return steps.map(step => triggerUtil.describeStep(step, getLabel, translate)).join(translate(', then // , dann') + ' ');
};

triggerUtil.describeStep = function (step, getLabel, translate) {
    let label = getLabel(step.input);
    if (step.gesture === 'long') return label + ' ' + translate('long // lang') + (step.ms ? ` (${step.ms / 1000} s)` : '');
    if (step.gesture === 'release') return label + ' ' + translate('released // losgelassen');
    if (step.count === 2) return label + ' ' + translate('twice // zweimal');
    if (step.count > 2) return label + ' ' + translate('{?} times // {?} mal', step.count);
    return label;
};

/** @return true if the conditions "short" are the beginning of the conditions "long" */
triggerUtil.isPrefix = function (shorter, longer) {
    return longer.length > shorter.length && shorter.every((step, i) => triggerUtil.format([step]) === triggerUtil.format([longer[i]]));
};

/**
 * Finds out why the action of a trigger can't be performed immediately
 * @param steps the trigger
 * @param others steps of all triggers of the profile
 * @return 'sequence' if a longer sequence starts the same way, 'multi' if the last input can also be pressed more often,
 *         'long' if there is also a long press, null if there is no delay
 */
triggerUtil.getDelayReason = function (steps, others) {
    if (others.some(other => triggerUtil.isPrefix(steps, other))) return 'sequence';
    let last = steps[steps.length - 1];
    if (last.gesture !== 'press') return null;
    let siblings = others.filter(other => other.length >= steps.length
        && triggerUtil.format(other.slice(0, steps.length - 1)) === triggerUtil.format(steps.slice(0, -1))
        && other[steps.length - 1].input === last.input).map(other => other[steps.length - 1]);
    if (siblings.some(step => step.gesture === 'press' && step.count > last.count)) return 'multi';
    if (siblings.some(step => step.gesture === 'long')) return 'long';
    return null;
};

/**
 * Sorts triggers like a tree: triggers which start with the same steps follow each other.
 * @param triggers array of objects with property "steps"
 * @param inputIds all input names in the desired order
 * @return new array, each element has an additional property "depth" (number of shorter triggers it is based on)
 */
triggerUtil.toTree = function (triggers, inputIds) {
    let gestures = ['press', 'long', 'release'];
    let keyOf = step => {
        let index = inputIds.indexOf(step.input);
        return [index < 0 ? 999 : index, index < 0 ? step.input : '', gestures.indexOf(step.gesture), step.count, step.ms];
    };
    let compare = (a, b) => {
        for (let i = 0; i < Math.min(a.steps.length, b.steps.length); i++) {
            let keyA = keyOf(a.steps[i]);
            let keyB = keyOf(b.steps[i]);
            for (let k = 0; k < keyA.length; k++) {
                if (keyA[k] !== keyB[k]) return keyA[k] < keyB[k] ? -1 : 1;
            }
        }
        return a.steps.length - b.steps.length;
    };
    return triggers.slice().sort(compare).map(trigger => Object.assign({}, trigger, {
        depth: triggers.filter(other => triggerUtil.isPrefix(other.steps, trigger.steps)).length
    }));
};

/**
 * Converts a button number of the former command "AT BM" to trigger conditions
 * @param buttonNumber starting with 1
 * @param physicalButtons number of physical buttons of the device
 * @param hasSideButtons true if the device uses the buttons "bl" and "br" (FABI joystick module), which had the numbers of sip and puff
 * @return conditions or null if the number is invalid
 */
triggerUtil.fromLegacyButton = function (buttonNumber, physicalButtons, hasSideButtons) {
    if (buttonNumber >= 1 && buttonNumber <= physicalButtons) return `press(b${buttonNumber})`;
    let directions = ['up', 'down', 'left', 'right'];
    let functions = directions.concat(hasSideButtons ? ['bl', 'br'] : ['sip', 'puff'], ['strongsip', 'strongpuff']).map(id => `press(${id})`);
    functions = functions.concat(directions.map(dir => `press(strongsip) > press(${dir})`), directions.map(dir => `press(strongpuff) > press(${dir})`));
    return functions[buttonNumber - physicalButtons - 1] || null;
};

export {triggerUtil};
