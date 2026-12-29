import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { dialogUtil } from "../../util/dialogUtil.js";
import { HelpButton } from "./HelpButton.js";
import { L } from "../../lquery.js";

const html = htm.bind(h);

const UPDATE_INTERVAL = 5000; // ms, the device switches Wi-Fi off itself, or by an action of a button

const ACCESS = 'Wi-Fi access: // WLAN-Zugang:';
const ACCESS_HELP = 'Allows to use this page on a tablet, phone or computer without USB cable. The device creates its own Wi-Fi network for this purpose:\n1. Switch on Wi-Fi access here. Without this page: keep button 1 pressed while switching on the device, until two rising tones are played.\n2. Connect the tablet or phone with the network shown here, there is no password. This page opens automatically after some seconds. If not: open the shown address in a browser, and stay connected if there is a warning about the missing internet connection. On phones, switch off mobile data before, otherwise the browser does not use the Wi-Fi.\nWi-Fi is switched off automatically after 10 minutes if this page is not opened that way. While it is active, everybody nearby can change the settings. But only one device can be connected at the same time, others are refused until this one leaves the Wi-Fi. Mouse and keyboard keep working via Bluetooth, but the battery is used up faster.\nIn the actions tab, Wi-Fi access can also be assigned to a button.'
    + ' // Ermöglicht es, diese Seite ohne USB-Kabel auf einem Tablet, Handy oder Computer zu verwenden. Das Gerät erzeugt dafür ein eigenes WLAN:\n1. WLAN-Zugang hier einschalten. Ohne diese Seite: Taster 1 beim Einschalten des Geräts gedrückt halten, bis zwei ansteigende Töne zu hören sind.\n2. Tablet oder Handy mit dem hier angezeigten Netzwerk verbinden, es gibt kein Passwort. Diese Seite öffnet sich nach einigen Sekunden automatisch. Falls nicht: die angezeigte Adresse in einem Browser öffnen, und verbunden bleiben, wenn vor der fehlenden Internetverbindung gewarnt wird. Am Handy davor die mobilen Daten ausschalten, sonst verwendet der Browser das WLAN nicht.\nDas WLAN wird nach 10 Minuten automatisch ausgeschaltet, wenn diese Seite nicht auf diesem Weg geöffnet ist. Solange es aktiv ist, kann jeder in der Nähe die Einstellungen ändern. Es kann aber immer nur ein Gerät verbunden sein, weitere werden abgelehnt, bis dieses das WLAN verlässt. Maus und Tastatur funktionieren über Bluetooth weiterhin, der Akku wird aber schneller leer.\nIm Aktionen-Tab kann der WLAN-Zugang auch einem Taster zugewiesen werden.';

/**
 * Switches the Wi-Fi access point of the device on or off and shows how to connect. Only for devices with the feature "wifi".
 */
class WifiAccess extends Component {

    constructor() {
        super();
        this.state = { wifi: null, busy: false, error: '' }; // wifi: see ATDevice.getWifiState()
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
        let wifi = await ATDevice.getWifiState(onlyIfNotBusy);
        if (wifi && !this.unmounted) this.setState({ wifi: wifi });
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

    async toggle() {
        let active = this.state.wifi.wifi;
        if (active && C.GUI_IS_ON_DEVICE && !await dialogUtil.confirm(L.translate('This page is connected via Wi-Fi. Do you really want to switch it off and end the connection? // Diese Seite ist über WLAN verbunden. Möchten Sie es wirklich ausschalten und die Verbindung beenden?'))) {
            return;
        }
        this.change(() => ATDevice.setWifiActive(!active));
    }

    getStatus() {
        let wifi = this.state.wifi;
        if (this.state.error) return this.state.error;
        if (!wifi.wifi) return L.translate('switched off // ausgeschaltet');
        if (wifi.connected) return L.translate('switched on, connected // eingeschaltet, verbunden');
        return L.translate('switched on, will be switched off in {?} min. // eingeschaltet, wird in {?} Min. ausgeschaltet', Math.ceil(wifi.timeout / 60));
    }

    renderRow(label, content, help) {
        return html`
            <div class="settings-row">
                <div>
                    <span class="font-weight-bold">${L.translate(label)}</span>
                    ${help ? html`<${HelpButton} text="${help}" topic="${label}"/>` : ''}
                </div>
                <div>${content}</div>
            </div>`;
    }

    render() {
        let state = this.state;
        if (!state.wifi) return html`<div class="settings-row"><div>${L.translate(ACCESS)}</div></div>`;
        return html`
            ${this.renderRow(ACCESS, html`
                <button disabled="${state.busy}" onclick="${() => this.toggle()}">
                    ${state.wifi.wifi ? L.translate('Switch off Wi-Fi // WLAN ausschalten') : L.translate('Switch on Wi-Fi // WLAN einschalten')}
                </button>
                <div role="status">${this.getStatus()}</div>`, ACCESS_HELP)}
            ${this.renderRow('Network name: // Name des Netzwerks:', html`<span class="wifi-value">${state.wifi.name}</span> (${L.translate('no password // kein Passwort')})`)}
            ${this.renderRow('Address, if this page does not open automatically: // Adresse, falls sich diese Seite nicht automatisch öffnet:', html`<span class="wifi-value">${state.wifi.address}</span>`)}`;
    }
}

export { WifiAccess };
