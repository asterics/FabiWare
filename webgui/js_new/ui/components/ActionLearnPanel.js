import { h, Component, createRef } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ActionDetector } from "../../util/actionDetector.js";
import { FaIcon } from "./FaIcon.js";

const html = htm.bind(h);

const INTERVAL = 40; // ms
const TIMEOUT = 20000; // ms without input; keyboard users can't leave the panel in another way, because all keys are recorded

/**
 * Records what the user does with keyboard, mouse or gamepad and converts it to an action.
 * props.onresult: function called with the detected action, e.g. "AT KP KEY_CTRL KEY_C"
 * props.oncancel: function called if the user cancels or does nothing
 */
class ActionLearnPanel extends Component {

    panelRef = createRef();

    constructor() {
        super();
        this.state = { action: null, progress: 0, secondsLeft: null };
        this.detector = new ActionDetector();
        this.onKey = (event) => {
            event.preventDefault();
            event.stopPropagation();
            this.detector.addKey({
                key: event.key, code: event.code, ctrlKey: event.ctrlKey, altKey: event.altKey, metaKey: event.metaKey,
                altGraph: event.key === 'AltGraph' || event.getModifierState('AltGraph')
            }, event.type === 'keydown', performance.now());
            this.update();
        };
        this.onMouse = (event) => {
            let isInside = this.panelRef.current.contains(event.target) && !event.target.closest('button');
            if (event.type === 'mousedown' && !isInside) return;
            if (isInside) event.preventDefault();
            this.detector.addMouseButton(event.button, event.type === 'mousedown', performance.now());
            this.update();
        };
        this.onWheel = (event) => {
            event.preventDefault();
            this.detector.addWheel(event.deltaY, performance.now());
            this.update();
        };
        this.onBlur = () => this.detector.reset(); // e.g. Alt+Tab: the release of the keys is not reported
        this.ignore = (event) => event.preventDefault();
    }

    componentDidMount() {
        this.startedAt = performance.now();
        let panel = this.panelRef.current;
        ['keydown', 'keyup'].forEach(type => window.addEventListener(type, this.onKey, true));
        ['mousedown', 'mouseup'].forEach(type => window.addEventListener(type, this.onMouse, true));
        window.addEventListener('blur', this.onBlur);
        panel.addEventListener('wheel', this.onWheel, { passive: false });
        ['contextmenu', 'auxclick'].forEach(type => panel.addEventListener(type, this.ignore));
        panel.focus();
        this.intervalHandler = setInterval(() => {
            this.checkGamepads();
            this.update();
        }, INTERVAL);
    }

    componentWillUnmount() {
        clearInterval(this.intervalHandler);
        ['keydown', 'keyup'].forEach(type => window.removeEventListener(type, this.onKey, true));
        ['mousedown', 'mouseup'].forEach(type => window.removeEventListener(type, this.onMouse, true));
        window.removeEventListener('blur', this.onBlur);
    }

    checkGamepads() {
        let gamepads = navigator.getGamepads ? Array.from(navigator.getGamepads()) : [];
        gamepads.filter(gamepad => gamepad && gamepad.connected).forEach(gamepad => this.detector.addGamepad({
            index: gamepad.index, mapping: gamepad.mapping, buttons: gamepad.buttons.map(button => button.pressed), axes: Array.from(gamepad.axes)
        }, performance.now()));
    }

    update() {
        if (this.finished) return;
        let now = performance.now();
        if (this.detector.isFinished(now)) {
            this.finished = true;
            this.props.onresult(this.detector.getAction(now));
            return;
        }
        let idle = now - (this.detector.last || this.startedAt);
        if (idle > TIMEOUT) {
            this.finished = true;
            this.props.oncancel();
            return;
        }
        this.setState({
            action: this.detector.getAction(now), progress: this.detector.getProgress(now), unknown: this.detector.unknown,
            secondsLeft: idle > TIMEOUT - 10000 ? Math.ceil((TIMEOUT - idle) / 1000) : null
        });
    }

    render(props) {
        let state = this.state;
        return html`
            <div class="learn-panel record-panel" ref="${this.panelRef}" tabindex="-1">
                <div role="status" aria-live="polite">
                    <div class="learn-title"><${FaIcon} icon="far dot-circle"/>${L.translate('Perform your input now with keyboard, mouse or gamepad! // Jetzt die Eingabe mit Tastatur, Maus oder Gamepad ausführen!')}</div>
                    ${state.action ? html`
                        <div class="learn-result">${L.getReadableATCMD(state.action)} <strong>${state.action.substring(C.LENGTH_AT_CMD_PREFIX)}</strong></div>
                        <div class="learn-progress"><div style="width: ${100 - state.progress * 100}%"></div></div>` : html`
                        <div>${L.translate('Press a key or a key combination, type a text, or click, double-click or scroll inside this box. Hold longer for actions which last as long as the input. // Eine Taste oder Tastenkombination drücken, einen Text tippen, oder in diesem Feld klicken, doppelklicken oder scrollen. Länger halten für Aktionen, die so lange dauern wie die Eingabe.')}</div>
                        ${state.unknown ? html`<div class="hint">${L.translate('The device does not support this key. // Diese Taste wird vom Gerät nicht unterstützt.')}</div>` : ''}`}
                </div>
                <button class="small-button mt-2" onclick="${() => props.oncancel()}">
                    ${L.translate('Stop Auto-Learn mode // Auto-Lernmodus beenden')}${state.secondsLeft !== null ? ` (${state.secondsLeft})` : ''}
                </button>
            </div>`;
    }
}

export { ActionLearnPanel };
