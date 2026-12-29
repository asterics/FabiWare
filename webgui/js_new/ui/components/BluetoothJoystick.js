import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { dialogUtil } from "../../util/dialogUtil.js";
import { HelpButton } from "./HelpButton.js";
import { L } from "../../lquery.js";

const html = htm.bind(h);

const UPDATE_INTERVAL = 5000; // ms, only while the device has not applied the setting yet

const JOYSTICK = 'Joystick via Bluetooth: // Joystick über Bluetooth:';
const HELP = 'Necessary for using joystick actions and the joystick modes of the stick via Bluetooth, e.g. for games. The joystick via USB cable is always available.\nIt is switched off by default, because iPhones and iPads can have problems with Bluetooth devices which contain a joystick.\nComputers, phones and tablets only notice a change when they are paired: afterwards, remove the pairing on both sides (here in the list and in the Bluetooth settings of the computer, phone or tablet) and pair again.'
    + ' // Notwendig, um Joystick-Aktionen und die Joystick-Modi des Sticks über Bluetooth zu verwenden, z.B. für Spiele. Der Joystick über USB-Kabel ist immer verfügbar.\nStandardmäßig ist er ausgeschaltet, weil iPhones und iPads Probleme mit Bluetooth-Geräten haben können, die einen Joystick enthalten.\nComputer, Handys und Tablets bemerken eine Änderung nur beim Koppeln: entfernen Sie danach die Kopplung auf beiden Seiten (hier in der Liste und in den Bluetooth-Einstellungen des Computers, Handys oder Tablets) und koppeln Sie erneut.';

/**
 * Switches the joystick via Bluetooth on or off. Only for devices with the feature "bt-joystick".
 */
class BluetoothJoystick extends Component {

    constructor() {
        super();
        this.state = { joystick: null, applied: true, busy: false, changed: false, error: '' }; // joystick, applied: see ATDevice.getBluetoothJoystick()
    }

    componentDidMount() {
        this.update();
        this.timer = setInterval(() => (this.state.joystick === null || !this.state.applied) && !this.state.busy && this.update(true), UPDATE_INTERVAL);
    }

    componentWillUnmount() {
        clearInterval(this.timer);
        this.unmounted = true;
    }

    async update(onlyIfNotBusy) {
        let result = await ATDevice.getBluetoothJoystick(onlyIfNotBusy);
        if (result && !this.unmounted) this.setState(result);
    }

    async toggle() {
        let active = !this.state.joystick;
        let question = active ? 'Do you want to switch on the joystick via Bluetooth? // Möchten Sie den Joystick über Bluetooth einschalten?'
            : 'Do you want to switch off the joystick via Bluetooth? // Möchten Sie den Joystick über Bluetooth ausschalten?';
        if (!await dialogUtil.confirm(L.translate(question) + ' ' + L.translate('Bluetooth connections are interrupted, and all computers, phones and tablets have to be paired again afterwards. // Bluetooth-Verbindungen werden unterbrochen, und alle Computer, Handys und Tablets müssen danach neu gekoppelt werden.'))) {
            return;
        }
        this.setState({ busy: true, error: '' });
        let error = '';
        try {
            error = await ATDevice.setBluetoothJoystick(active);
            await this.update();
        } finally {
            this.setState({ busy: false, error: error, changed: this.state.changed || !error });
        }
    }

    getStatus() {
        let state = this.state;
        if (state.error) return state.error;
        if (!state.applied) return L.translate('The change becomes effective as soon as Wi-Fi access is switched off. Afterwards, please pair your computers, phones and tablets again. // Die Änderung wird wirksam, sobald der WLAN-Zugang ausgeschaltet ist. Bitte koppeln Sie danach Ihre Computer, Handys und Tablets neu.');
        if (state.changed) return L.translate('Please pair your computers, phones and tablets again: remove the pairing on both sides before. // Bitte koppeln Sie Ihre Computer, Handys und Tablets neu: entfernen Sie davor die Kopplung auf beiden Seiten.');
        return '';
    }

    render() {
        let state = this.state;
        return html`
            <div class="settings-row">
                <div>
                    <span class="font-weight-bold">${L.translate(JOYSTICK)}</span>
                    <${HelpButton} text="${HELP}" topic="${JOYSTICK}"/>
                </div>
                <div>
                    ${state.joystick === null ? '' : html`
                    <button class="${state.joystick ? 'selected' : ''}" disabled="${state.busy}" onclick="${() => this.toggle()}">
                        ${state.joystick ? L.translate('Switch off joystick // Joystick ausschalten') : L.translate('Switch on joystick // Joystick einschalten')}
                    </button>`}
                </div>
            </div>
            <div role="status">${this.getStatus()}</div>`;
    }
}

export { BluetoothJoystick };
