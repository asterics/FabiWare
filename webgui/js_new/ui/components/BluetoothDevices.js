import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { dialogUtil } from "../../util/dialogUtil.js";
import { FaIcon } from "./FaIcon.js";
import { HelpButton } from "./HelpButton.js";
import { L } from "../../lquery.js";

const html = htm.bind(h);

const UPDATE_INTERVAL = 3000; // ms, devices can connect or disconnect at any time

const RULES = [
    { value: 'allow', label: 'Normal' },
    { value: 'prefer', label: 'Preferred // Bevorzugt' },
    { value: 'block', label: 'Blocked // Gesperrt' }
];

const PAIRED_DEVICES = 'Paired devices: // Gekoppelte Geräte:';
const HELP = 'Computers, phones and tablets which are paired with this device. Only one of them can be connected at a time.\nPreferred: after switching on and after the end of a connection, all other devices have to wait 10 seconds, so that the preferred one can connect first. If another device is connected when you select this, it is disconnected.\nBlocked: the device can\'t connect any more, until you select another option.\nNot stored: the pairing is only valid until the device disconnects. Remove the pairing on both sides and pair again to store it.\nIf you remove a device, please also remove the pairing in its own Bluetooth settings. Otherwise it keeps trying to connect, and it can\'t be paired again.'
    + ' // Computer, Handys und Tablets, die mit diesem Gerät gekoppelt sind. Es kann immer nur eines davon verbunden sein.\nBevorzugt: nach dem Einschalten und nach dem Ende einer Verbindung müssen alle anderen Geräte 10 Sekunden warten, damit sich das bevorzugte zuerst verbinden kann. Ist beim Auswählen ein anderes Gerät verbunden, wird es getrennt.\nGesperrt: das Gerät kann sich nicht mehr verbinden, bis Sie eine andere Option auswählen.\nNicht gespeichert: die Kopplung gilt nur, bis das Gerät die Verbindung trennt. Entfernen Sie die Kopplung auf beiden Seiten und koppeln Sie erneut, um sie zu speichern.\nWenn Sie ein Gerät entfernen, entfernen Sie bitte auch die Kopplung in dessen eigenen Bluetooth-Einstellungen. Es versucht sonst weiterhin, sich zu verbinden, und kann nicht wieder gekoppelt werden.';

// devices with a separate Bluetooth module (FLipMouse)
const HELP_MODULE = 'Computers, phones and tablets which are paired with this device. Up to 3 of them can be connected at the same time. Without a preferred device, mouse and keyboard actions are sent to all of them.\nPreferred: while it is connected, only this device receives mouse and keyboard actions. All others are shown as "inactive" then.\nBlocked: the device can\'t connect any more, until you select another option.\nNot stored: the pairing is only valid until the device disconnects. Remove the pairing on both sides and pair again to store it.\nIf you remove a device, please also remove the pairing in its own Bluetooth settings. Otherwise it keeps trying to connect, and it can\'t be paired again.'
    + ' // Computer, Handys und Tablets, die mit diesem Gerät gekoppelt sind. Bis zu 3 davon können gleichzeitig verbunden sein. Ohne bevorzugtes Gerät werden Maus- und Tastaturaktionen an alle gesendet.\nBevorzugt: solange es verbunden ist, erhält nur dieses Gerät Maus- und Tastaturaktionen. Alle anderen werden dann als "inaktiv" angezeigt.\nGesperrt: das Gerät kann sich nicht mehr verbinden, bis Sie eine andere Option auswählen.\nNicht gespeichert: die Kopplung gilt nur, bis das Gerät die Verbindung trennt. Entfernen Sie die Kopplung auf beiden Seiten und koppeln Sie erneut, um sie zu speichern.\nWenn Sie ein Gerät entfernen, entfernen Sie bitte auch die Kopplung in dessen eigenen Bluetooth-Einstellungen. Es versucht sonst weiterhin, sich zu verbinden, und kann nicht wieder gekoppelt werden.';

const NEW_DEVICE = 'New device: // Neues Gerät:';
const NEW_DEVICE_HELP = 'Computers and phones which are already paired connect again immediately, so that there is no chance for a new one. "Pair a new device" disconnects the current device and keeps all paired devices away for up to 2 minutes. During this time, search for Bluetooth devices on the new computer, phone or tablet and connect it. Afterwards, the other devices can connect again if none is connected.'
    + ' // Computer und Handys, die bereits gekoppelt sind, verbinden sich sofort wieder, sodass ein neues Gerät keine Gelegenheit dazu hat. "Neues Gerät koppeln" trennt das aktuelle Gerät und hält alle gekoppelten Geräte bis zu 2 Minuten lang fern. Suchen Sie währenddessen am neuen Computer, Handy oder Tablet nach Bluetooth-Geräten und verbinden Sie es. Danach können sich die anderen Geräte wieder verbinden, wenn keines verbunden ist.';

const NEW_DEVICE_HELP_MODULE = 'Search for Bluetooth devices on the new computer, phone or tablet and connect it. This is possible at any time if less than 3 devices are connected. Otherwise, use "Pair a new device" first: it disconnects one of them and keeps a connection free for a new device for up to 2 minutes.'
    + ' // Suchen Sie am neuen Computer, Handy oder Tablet nach Bluetooth-Geräten und verbinden Sie es. Das ist jederzeit möglich, wenn weniger als 3 Geräte verbunden sind. Verwenden Sie andernfalls zuerst "Neues Gerät koppeln": dadurch wird eines davon getrennt und eine Verbindung bis zu 2 Minuten lang für ein neues Gerät freigehalten.';

/**
 * List of the computers, phones etc. which are paired with the device: shows which one is connected, and allows to prefer, block or remove them.
 * Only for devices with the feature "bt-pairings".
 */
class BluetoothDevices extends Component {

    constructor() {
        super();
        this.state = { devices: null, max: 0, pairing: false, oldKey: '', busy: false, error: '' };
    }

    componentDidMount() {
        this.update();
        this.timer = setInterval(() => this.update(true), UPDATE_INTERVAL);
    }

    componentWillUnmount() {
        clearInterval(this.timer);
        this.unmounted = true;
    }

    async update(onlyIfNotBusy) {
        if (onlyIfNotBusy && this.state.busy) return;
        let result = await ATDevice.getBluetoothDevices(onlyIfNotBusy);
        if (result && !this.unmounted) this.setState(result);
    }

    async change(fn) {
        this.setState({ busy: true, error: '' });
        let error = '';
        try {
            error = await fn();
            await this.update();
        } finally {
            this.setState({ busy: false, error: error });
        }
    }

    formatAddress(address) {
        return address.substring(2).match(/../g).join(':');
    }

    getStatus() {
        let state = this.state;
        if (state.error) return state.error;
        if (state.oldKey) {
            return L.translate('A device ({?}) can\'t connect because its pairing is not valid any more. Please remove "{?}" in the Bluetooth settings of that device, wait a few seconds and pair it again. // Ein Gerät ({?}) kann sich nicht verbinden, weil seine Kopplung nicht mehr gültig ist. Bitte entfernen Sie "{?}" in den Bluetooth-Einstellungen dieses Geräts, warten Sie einige Sekunden und koppeln Sie es erneut.',
                this.formatAddress(state.oldKey), C.CURRENT_DEVICE);
        }
        if (state.pairing) return L.translate('Waiting for a new device. Please connect it in its own Bluetooth settings now. // Warte auf ein neues Gerät. Bitte verbinden Sie es jetzt in dessen eigenen Bluetooth-Einstellungen.');
        return '';
    }

    getName(device) {
        return device.name || L.translate('Unknown device // Unbekanntes Gerät');
    }

    getConnectionText(device) {
        if (!device.connected) return '';
        if (!device.stored) return L.translate('(connected, not stored) // (verbunden, nicht gespeichert)');
        if (device.active === false) return L.translate('(connected, inactive) // (verbunden, inaktiv)'); // actions are sent to another one
        return L.translate('(connected) // (verbunden)');
    }

    async setRule(device, event) {
        let select = event.target;
        let rule = select.value;
        if (rule === 'block' && device.connected && !await dialogUtil.confirm(L.translate('"{?}" is currently connected. Do you really want to block it? // "{?}" ist gerade verbunden. Möchten Sie es wirklich sperren?', this.getName(device)))) {
            select.value = device.rule;
            return;
        }
        this.change(() => ATDevice.setBluetoothDeviceRule(device.address, rule));
    }

    async remove(device) {
        if (!await dialogUtil.confirm(L.translate('Do you really want to remove the pairing with "{?}"? // Möchten Sie die Kopplung mit "{?}" wirklich entfernen?', this.getName(device)))) {
            return;
        }
        this.change(() => ATDevice.removeBluetoothDevice(device.address));
    }

    renderDevice(device) {
        let id = 'bluetooth-' + device.address;
        return html`
            <li key="${device.address}" class="settings-row">
                <div class="bluetooth-name">
                    <label for="${id}">${this.getName(device)}</label>
                    ${device.connected ? html`<em> ${this.getConnectionText(device)}</em>` : ''}
                    <small>${this.formatAddress(device.address)}</small>
                </div>
                <div class="bluetooth-settings">
                    <select id="${id}" value="${device.rule}" disabled="${this.state.busy || !device.stored}" onchange="${(event) => this.setRule(device, event)}">
                        ${RULES.map(rule => html`<option value="${rule.value}">${L.translate(rule.label)}</option>`)}
                    </select>
                    <button disabled="${this.state.busy}" onclick="${() => this.remove(device)}" title="${L.translate('Remove pairing with "{?}" // Kopplung mit "{?}" entfernen', this.getName(device))}">
                        <${FaIcon} icon="fas trash-alt"/>
                    </button>
                </div>
            </li>`;
    }

    render() {
        let state = this.state;
        let count = '';
        let module = ATDevice.hasFeature('bt-addon');
        if (state.devices) count = state.devices.length ? L.translate('{?} of {?} possible // {?} von {?} möglichen', state.devices.length, state.max) : L.translate('none // keine');
        return html`
            <div class="settings-row">
                <div>
                    <span class="font-weight-bold">${L.translate(PAIRED_DEVICES)}</span>
                    <${HelpButton} text="${module ? HELP_MODULE : HELP}" topic="${PAIRED_DEVICES}"/>
                </div>
                <div>${count}</div>
            </div>
            <ul class="bluetooth-devices">${(state.devices || []).map(device => this.renderDevice(device))}</ul>
            <div class="settings-row">
                <div>
                    <span class="font-weight-bold">${L.translate(NEW_DEVICE)}</span>
                    <${HelpButton} text="${module ? NEW_DEVICE_HELP_MODULE : NEW_DEVICE_HELP}" topic="${NEW_DEVICE}"/>
                </div>
                <div>
                    <button disabled="${state.busy}" onclick="${() => this.change(() => ATDevice.setBluetoothPairingMode(!state.pairing))}">
                        ${state.pairing ? L.translate('Stop pairing // Koppeln beenden') : L.translate('Pair a new device // Neues Gerät koppeln')}
                    </button>
                </div>
            </div>
            <div role="status">${this.getStatus()}</div>`;
    }
}

export { BluetoothDevices };
