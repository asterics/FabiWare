import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import {ATDevice} from "../../communication/ATDevice.js";

const html = htm.bind(h);

const MIN_RANGE = 50; // the view never shows a smaller range, otherwise noise of the sensor would look like movements
const MARGIN = 1.15; // free space around the biggest value

/**
 * Live view of the stick position. It is scaled automatically, so that the deadzone and all positions since the last reset are visible.
 * props.showAnalogBars: true for showing the values of all 4 directions as bars
 */
class PositionVisualization extends Component {

    constructor() {
        super();

        PositionVisualization.instance = this;
        this.state = {x: 0, y: 0, max: {up: 0, down: 0, left: 0, right: 0}, bars: {}};
    }

    componentWillUnmount() {
        if (PositionVisualization.instance === this) {
            PositionVisualization.instance = null;
        }
    }

    /** called for every live report, see TabStick.valueHandler */
    updateData(data) {
        this.setState({
            x: data[C.LIVE_MOV_X] || 0,
            y: data[C.LIVE_MOV_Y] || 0,
            max: { // positive numbers, minimum values are > 0 directly after a reset
                up: Math.max(0, -data[C.LIVE_MOV_Y_MIN]) || 0,
                down: Math.max(0, data[C.LIVE_MOV_Y_MAX]) || 0,
                left: Math.max(0, -data[C.LIVE_MOV_X_MIN]) || 0,
                right: Math.max(0, data[C.LIVE_MOV_X_MAX]) || 0
            },
            bars: {up: data[C.LIVE_UP], down: data[C.LIVE_DOWN], left: data[C.LIVE_LEFT], right: data[C.LIVE_RIGHT]}
        });
    }

    reset() {
        ATDevice.resetMinMaxLiveValues();
        this.setState({max: {up: 0, down: 0, left: 0, right: 0}});
    }

    /** the values are different afterwards, so former maximum values are not valid any more */
    calibrate() {
        ATDevice.calibrate();
        this.reset();
    }

    render(props) {
        let {x, y, max, bars} = this.state;
        let deadzoneX = ATDevice.getConfig(C.AT_CMD_DEADZONE_X) || 0;
        let deadzoneY = ATDevice.getConfig(C.AT_CMD_DEADZONE_Y) || 0;
        let usedForActions = ATDevice.getConfig(C.AT_CMD_STICK_MODE) === C.STICK_MODE_ALT.value;
        let range = Math.max(MIN_RANGE, deadzoneX, deadzoneY, ...Object.values(max)) * MARGIN;
        let inDeadzone = usedForActions ? Math.abs(x) <= deadzoneX && Math.abs(y) <= deadzoneY
            : Math.pow(x / (deadzoneX || 1), 2) + Math.pow(y / (deadzoneY || 1), 2) < 1;
        let scale = (value) => Math.round(L.limitValue(value / range, -1, 1) * 1000) / 10; // the view reaches from -100 to 100
        let [up, down, left, right] = [max.up, max.down, max.left, max.right].map(scale);
        let bar = (value) => Math.min(100, (value || 0) / 1024 * 100);
        let flip = (atCmd) => ATDevice.getConfig(atCmd) === 1 ? -1 : 1;
        let orientation = `scale(${flip(C.AT_CMD_FLIP_X)} ${flip(C.AT_CMD_FLIP_Y)}) rotate(${(ATDevice.getConfig(C.AT_CMD_ORIENTATION_ANGLE) || 0) % 360})`; // same order as in the firmware
        return html`
            <div id="posVis">
                <div class="pos-legend">
                    <span class="pos-legend-color"></span>${L.translate('Maximum:')}
                    ${' '}<span title="${L.translate('left // links')}">← ${max.left}</span>
                    ${' '}<span title="${L.translate('right // rechts')}">→ ${max.right}</span>
                    ${' '}<span title="${L.translate('up // oben')}">↑ ${max.up}</span>
                    ${' '}<span title="${L.translate('down // unten')}">↓ ${max.down}</span>
                </div>
                <svg viewBox="-110 -110 220 220" aria-hidden="true">
                    <path class="pos-orientation" d="M -30 100 h 60 v 9 h -60 z" transform="${orientation}"/>
                    <rect class="pos-background" x="-100" y="-100" width="200" height="200"/>
                    <path class="pos-max" d="M 0 ${-up} A ${right} ${up} 0 0 1 ${right} 0 A ${right} ${down} 0 0 1 0 ${down} A ${left} ${down} 0 0 1 ${-left} 0 A ${left} ${up} 0 0 1 0 ${-up} Z"/>
                    ${usedForActions
                        ? html`<rect class="pos-deadzone ${inDeadzone ? 'active' : ''}" x="${-scale(deadzoneX)}" y="${-scale(deadzoneY)}" width="${2 * scale(deadzoneX)}" height="${2 * scale(deadzoneY)}"/>`
                        : html`<ellipse class="pos-deadzone ${inDeadzone ? 'active' : ''}" rx="${scale(deadzoneX)}" ry="${scale(deadzoneY)}"/>`}
                    ${!props.showAnalogBars ? '' : html`
                        <g class="pos-bars">
                            <rect x="-3" y="${-bar(bars.up)}" width="6" height="${bar(bars.up)}"/>
                            <rect x="-3" y="0" width="6" height="${bar(bars.down)}"/>
                            <rect x="${-bar(bars.left)}" y="-3" width="${bar(bars.left)}" height="6"/>
                            <rect x="0" y="-3" width="${bar(bars.right)}" height="6"/>
                        </g>`}
                    <path class="pos-axes" d="M -100 0 H 100 M 0 -100 V 100"/>
                    <circle class="pos-current" cx="${scale(x)}" cy="${scale(y)}" r="5"/>
                </svg>
                <div class="pos-buttons">
                    <button class="small-button" title="${L.translate('Calibrate middle position // Mittelposition kalibrieren')}" onclick="${() => this.calibrate()}">${L.translate('Calibrate // Kalibrieren')}</button>
                    <button class="small-button" title="${L.translate('Reset the maximum values // Maximalwerte zurücksetzen')}" onclick="${() => this.reset()}">${L.translate('Reset // Zurücksetzen')}</button>
                </div>
            </div>`;
    }
}

export {PositionVisualization};
