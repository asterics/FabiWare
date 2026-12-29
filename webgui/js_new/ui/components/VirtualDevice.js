import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { FaIcon } from "./FaIcon.js";

const html = htm.bind(h);

/** On-screen device for the test mode without hardware (see mockcomm.js) */
class VirtualDevice extends Component {

    constructor() {
        super();
        this.state = { minimized: false };
    }

    set(input, active) {
        if (!window.mock.device) return;
        if (input.supersedes && active && window.mock.device.isLearning()) { // on the way to a strong sip the device can detect a sip first
            window.mock.device.setInput(input.supersedes, true);
            this.strongTimeout = setTimeout(() => {
                window.mock.device.setInput(input.supersedes, false);
                window.mock.device.setInput(input.id, true);
            }, 60);
            return;
        }
        if (input.supersedes) {
            clearTimeout(this.strongTimeout);
            window.mock.device.setInput(input.supersedes, false);
        }
        window.mock.device.setInput(input.id, active);
    }

    render() {
        let state = this.state;
        let isKey = (event) => (event.key === ' ' || event.key === 'Enter') && !event.repeat;
        return html`
            <aside class="virtual-device">
                <a href="javascript:;" onclick="${() => this.setState({ minimized: !state.minimized })}">
                    <strong>${L.translate('Simulated device // Simuliertes Gerät')}</strong><${FaIcon} icon="${state.minimized ? 'fas chevron-up' : 'fas chevron-down'}\" height="0.9em"/>
                </a>
                <div class="${state.minimized ? 'd-none' : ''}">
                    ${ATDevice.getSources().map(source => html`
                        <div>${source.inputs.map(input => html`
                            <button class="small-button" onpointerdown="${() => this.set(input, true)}" onpointerup="${() => this.set(input, false)}" onpointerleave="${() => this.set(input, false)}"
                                onkeydown="${(event) => isKey(event) && this.set(input, true)}" onkeyup="${(event) => isKey(event) && this.set(input, false)}">${L.translate(input.label)}</button>`)}
                        </div>`)}
                </div>
            </aside>`;
    }
}

export { VirtualDevice };
