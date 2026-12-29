import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { LearnDetector } from "../../util/learnDetector.js";
import { triggerUtil } from "../../util/triggerUtil.js";
import { FaIcon } from "./FaIcon.js";

const html = htm.bind(h);

/**
 * Detects what the user is doing with the device. As long as this component is visible, the device doesn't perform any actions.
 * props.onresult: function called with the detected steps
 * props.oncancel: function called if the user cancels
 * props.ignoredFirst: array of input names which can't be used as first step
 */
class LearnPanel extends Component {

    constructor(props) {
        super();
        this.state = { steps: [], progress: 0, ignored: false };
        let supersedes = {};
        ATDevice.getInputs().filter(input => input.supersedes).forEach(input => supersedes[input.id] = input.supersedes);
        this.detector = new LearnDetector({
            longPress: ATDevice.getConfig(C.AT_CMD_THRESHOLD_LONGPRESS) || undefined,
            multiPress: ATDevice.getConfig(C.AT_CMD_THRESHOLD_MULTIPRESS) || undefined,
            sequence: ATDevice.getConfig(C.AT_CMD_THRESHOLD_SEQUENCE) || undefined,
            supersedes: supersedes
        });
        this.deviceTimeOffset = 0;
        this.onEvent = (event) => {
            if (event.in === undefined) return;
            this.deviceTimeOffset = event.t - performance.now(); // times are measured by the device, so delays of the connection don't matter
            if (event.s && this.detector.presses.length === 0 && (props.ignoredFirst || []).includes(event.in)) {
                this.setState({ ignored: true });
                return;
            }
            this.detector.addEvent(event.in, !!event.s, event.t);
            this.update();
        };
    }

    componentDidMount() {
        ATDevice.addEventListener(this.onEvent);
        ATDevice.startLearnMode();
        this.intervalHandler = setInterval(() => this.update(), 50);
    }

    componentWillUnmount() {
        clearInterval(this.intervalHandler);
        ATDevice.removeEventListener(this.onEvent);
        ATDevice.stopLearnMode();
    }

    update() {
        if (this.finished) return;
        let now = performance.now() + this.deviceTimeOffset;
        if (this.detector.isFinished(now)) {
            this.finished = true;
            this.props.onresult(this.detector.getSteps(now));
            return;
        }
        let steps = this.detector.getSteps(now);
        let progress = this.detector.getProgress(now);
        if (steps.length > 0 || this.state.steps.length > 0) {
            this.setState({ steps: steps, progress: progress });
        }
    }

    render(props) {
        let state = this.state;
        return html`
            <div class="learn-panel" role="status" aria-live="polite">
                <div class="learn-title">
                    <${FaIcon} icon="far dot-circle"/>
                    ${L.translate('Perform your input now! // Jetzt die Eingabe ausführen!')}
                </div>
                ${state.steps.length === 0 ? html`
                    <div>
                        ${L.translate('Press a button, press it twice, hold it or combine several inputs one after the other. Meanwhile, the device performs no actions. // Einen Taster drücken, zweimal drücken, halten oder mehrere Eingaben nacheinander kombinieren. Das Gerät führt währenddessen keine Aktionen aus.')}
                    </div>` : html`
                    <div class="learn-result">${triggerUtil.describe(state.steps, ATDevice.getInputLabel, L.translate)}</div>
                    <div class="learn-progress"><div style="width: ${100 - state.progress * 100}%"></div></div>`}
                ${state.ignored && state.steps.length === 0 ? html`
                    <div class="mt-3">${L.translate('The stick currently moves the mouse cursor or a joystick. Therefore its directions can only be used after another input, e.g. "Strong sip, then stick up". // Der Stick bewegt derzeit den Mauszeiger oder einen Joystick. Deshalb können seine Richtungen nur nach einer anderen Eingabe verwendet werden, z.B. "Starkes Ansaugen, dann Stick rauf".')}
                        ${' '}<a href="javascript:;" onclick="${() => props.onusestick()}">${L.translate('Use stick for actions instead // Stick stattdessen für Aktionen verwenden')}</a>
                    </div>` : ''}
                <button class="small-button mt-3" onclick="${() => props.oncancel()}">${L.translate('Stop Auto-Learn mode // Auto-Lernmodus beenden')}</button>
            </div>`;
    }
}

export { LearnPanel };
