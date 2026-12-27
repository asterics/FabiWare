import {triggerUtil} from "./triggerUtil.js";

/**
 * Detects trigger conditions from live user activity ("learn event" function), e.g.
 * two short presses of b1, then strong sip -> press(b1,2) > press(strongsip)
 *
 * This file must not use any browser functions, because it is also used by the tests (test/webgui)
 */
class LearnDetector {

    /**
     * @param options.longPress, options.multiPress, options.sequence: time settings of the device in ms (AT LP, AT MP, AT TO)
     * @param options.supersedes object: name of strong input -> name of the weaker input which occurs on the way to it,
     *        e.g. {strongsip: 'sip'}
     */
    constructor(options) {
        this.options = Object.assign({longPress: 1000, multiPress: 400, sequence: 750, supersedes: {}}, options);
        this.reset();
    }

    reset() {
        this.presses = []; // {input, down, up}, "up" is null as long as the input is active
        this.lastActivity = null;
    }

    /**
     * @param input name of input
     * @param active true if pressed, false if released
     * @param time in ms
     */
    addEvent(input, active, time) {
        if (active) {
            let weaker = this.options.supersedes[input];
            let last = this.presses[this.presses.length - 1];
            if (last && weaker && last.input === weaker && (last.up === null || time - last.up < this.options.multiPress)) {
                this.presses.pop(); // was only the beginning of the current input
            }
            this.presses.push({input: input, down: time, up: null});
        } else {
            let press = this.presses.filter(p => p.input === input && p.up === null)[0];
            if (!press) return; // was already pressed when learning was started
            press.up = time;
        }
        this.lastActivity = time;
    }

    /** @return steps which were detected up to now, see triggerUtil.js */
    getSteps(now) {
        let steps = [];
        let previous = null;
        this.presses.forEach((press, index) => {
            let next = this.presses[index + 1];
            let duration = (press.up === null ? now : press.up) - press.down;
            let usedAsModifier = next && (press.up === null || next.down < press.up); // next input was pressed while this one was held
            let isLong = !usedAsModifier && duration >= this.options.longPress;
            let isShort = !usedAsModifier && duration < this.options.multiPress;
            let step = steps[steps.length - 1];
            if (previous && previous.isShort && previous.press.input === press.input && !isLong && isShort
                && press.down - previous.press.up < this.options.multiPress && step.count < triggerUtil.MAX_COUNT) {
                step.count++;
            } else {
                steps.push({gesture: isLong ? 'long' : 'press', input: press.input, count: 1, ms: 0});
            }
            previous = {press: press, isShort: isShort};
        });
        return steps.slice(0, triggerUtil.MAX_STEPS);
    }

    /** @return true as soon as the user did not continue in time */
    isFinished(now) {
        return this.getProgress(now) >= 1;
    }

    /** @return number between 0 and 1: how much of the waiting time is over (0 = waiting for activity or input is still active) */
    getProgress(now) {
        if (this.presses.length === 0 || this.presses.some(press => press.up === null)) return 0;
        let waitingTime = Math.max(this.options.sequence, this.options.multiPress) + 150;
        return Math.min(1, Math.max(0, now - this.lastActivity) / waitingTime);
    }
}

export {LearnDetector};
