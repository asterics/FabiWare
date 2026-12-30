import { h, Component, render } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { FaIcon } from "../components/FaIcon.js";
import { firmwareUtil } from "../../util/firmwareUtil.js";
import { helpUtil } from "../../util/helpUtil.js";
import { dialogUtil } from "../../util/dialogUtil.js";
import { ProfileTestModeDialog } from "../components/ProfileTestModeDialog.js";
import { FirmwareUpdateModal } from "../modals/FirmwareUpdateModal.js";
import { VirtualDevice } from "../components/VirtualDevice.js";

const html = htm.bind(h);

const RETRY_INTERVAL = 2000; // ms, if this page is hosted by the device and can't connect to it
const SCREENS = {
    CONNECTION: 'CONNECTION',
    MAIN: 'MAIN',
    FIRMWARE_UPDATE: 'FIRMWARE_UPDATE'
}

class MainView extends Component {

    constructor() {
        super();
        MainView.instance = this;
        MainView.lastViewHash = '';
        this.state = {
            currentView: {},
            showScreen: SCREENS.CONNECTION,
            currentProfile: null,
            profiles: [],
            connected: true,
            menuOpen: false,
            errorCode: null,
            wifiOff: false // Wi-Fi of the device, which hosts this page, was switched off by the user
        }

        L('html')[0].lang = L.getLang();
        if (C.GUI_IS_MOCKED_VERSION || C.GUI_IS_ON_DEVICE) {
            this.initATDevice();
        } else {
            this.setState({
                showScreen: SCREENS.CONNECTION,
            });
        }

        window.addEventListener(C.EVENT_REFRESH_MAIN, () => {
            this.setState({});
            this.refreshCurrentView();
        });
    }

    componentDidMount() {
        this.updateBrowserTab();
    }

    componentDidUpdate() {
        this.updateBrowserTab();
    }

    /** title and icon of the browser tab fit to the current device */
    updateBrowserTab() {
        document.title = L.translate('{?} Configuration // {?} Konfiguration', C.CURRENT_DEVICE || 'FABI / FLipMouse');
        let icon = document.querySelector('link[rel~="icon"]');
        let file = C.getDevicePages().icon;
        if (icon && file && !C.GUI_IS_ON_DEVICE && icon.getAttribute('href') !== file) icon.setAttribute('href', file);
    }

    /** settings were changed: views with an own state have to read them again */
    refreshCurrentView() {
        let view = this.state.currentView;
        if (view && view.object && view.object.profileChangeHandler) {
            view.object.profileChangeHandler();
        }
    }

    toConnectionScreen(errorCode) {
        this.setState({
            showScreen: SCREENS.CONNECTION,
            errorCode: errorCode || C.ERROR_CONNECTION_LOST,
            currentView: {}
        });
    }

    testMode() {
        C.GUI_IS_MOCKED_VERSION = true;
        this.initATDevice();
    }

    initATDevice() {
        if (this.switchingOffWifi) return;
        let thiz = this;
        if (!C.GUI_IS_ON_DEVICE || this.state.errorCode === C.ERROR_CONNECTION_REPLACED) {
            this.setState({
                errorCode: null
            });
        }
        let formerHash = this.state.showScreen === SCREENS.MAIN && this.state.currentView && this.state.currentView.hash;
        ATDevice.init().then(function () {
            thiz.toView(formerHash, !!formerHash);
            thiz.setState({
                showScreen: SCREENS.MAIN,
                connected: true,
                currentProfile: ATDevice.getCurrentProfile(),
                profiles: ATDevice.getProfiles()
            });
            ATDevice.setProfileChangeHandler(() => {
                thiz.setState({
                    currentProfile: ATDevice.getCurrentProfile(),
                    profiles: ATDevice.getProfiles()
                });
                thiz.refreshCurrentView();
            });
            ATDevice.addConnectionTestHandler((isConnected) => {
                if (isConnected !== thiz.state.connected) {
                    thiz.setState({
                        connected: isConnected
                    });
                }
            });
        }).catch(error => {
            if (error === C.ERROR_LEGACY_FIRMWARE) {
                let url = window.location.origin + '/legacy/';
                window.location.replace(url);
            } else if (error === C.ERROR_FIRMWARE_OUTDATED) {
                this.setState({
                    showScreen: SCREENS.FIRMWARE_UPDATE
                });
            } else {
                this.setState({
                    errorCode: error
                });
                if (C.GUI_IS_ON_DEVICE && !C.GUI_IS_MOCKED_VERSION) { // there is nothing the user could do except waiting
                    setTimeout(() => this.initATDevice(), RETRY_INTERVAL);
                }
            }
        });
    }

    /** the connection will be established again automatically */
    connectionLost() {
        this.setState({ connected: false });
    }

    /** @param reconnected true if the connection was only interrupted: the user can continue at the same position */
    toView(viewHash, reconnected) {
        MainView.lastViewHash = this.state.currentView ? this.state.currentView.hash : '';
        let views = C.getViews(); // only views which are supported by the current device
        viewHash = viewHash || window.location.hash;
        let view = views.filter(el => el.hash === viewHash)[0] || views.filter(el => el.hash === C.VIEW_START_HASH)[0];

        helpUtil.setHash(view.helpHash);

        this.setState({
            currentView: view,
            menuOpen: !!reconnected && this.state.menuOpen
        });

        if (view.object.valueHandler && ATDevice.startLiveValueListener) {
            ATDevice.startLiveValueListener(view.object.valueHandler);
        } else if (ATDevice.stopLiveValueListener) {
            ATDevice.stopLiveValueListener();
        }

        if (reconnected) return;
        window.location.hash = view.hash;
        document.body.scrollTop = 0;
        document.documentElement.scrollTop = 0;
    }

    toLastView() {
        if (MainView.lastViewHash) {
            this.toView(MainView.lastViewHash);
        }
    }

    startFirmwareUpdate() {
        firmwareUtil.getDeviceFWInfo().then(info => {
            this.setState({ fwInfo: info });
        }).catch(() => {
            alert(L.translate('Could not get information about new firmware versions, please check your internet connection. // Informationen über neue Firmware-Versionen konnten nicht abgerufen werden, bitte überprüfen Sie die Internetverbindung.'));
        });
    }

    async disconnect() {
        if (!MainView.isConnectedViaWifi()) {
            window.location.reload();
            return;
        }
        if (!await dialogUtil.confirm(L.translate('Do you really want to switch off the Wi-Fi of the device and end the connection? To open this page again later, keep button 1 pressed while switching on the device, until two rising tones are played. // Möchten Sie das WLAN des Geräts wirklich ausschalten und die Verbindung beenden? Um diese Seite später wieder zu öffnen, Taster 1 beim Einschalten des Geräts gedrückt halten, bis zwei ansteigende Töne zu hören sind.'))) {
            return;
        }
        this.switchingOffWifi = true; // the connection must not be established again
        let error = await ATDevice.switchOffOwnWifi().catch(e => e + '');
        this.switchingOffWifi = false;
        if (error) {
            if (!this.state.connected) this.initATDevice(); // could have been lost meanwhile
            dialogUtil.alert(error);
            return;
        }
        this.setState({
            showScreen: SCREENS.CONNECTION,
            wifiOff: true,
            errorCode: null,
            currentView: {}
        });
    }

    connectAgain() {
        this.setState({ wifiOff: false });
        this.initATDevice();
    }

    /** this page is hosted by the device: connects automatically, except if another browser is used now */
    renderWifiConnection() {
        if (this.state.wifiOff) return html`
            <div class="row mb-4" role="status">
                <strong class="col-12">${L.translate('The Wi-Fi of the device is switched off. // Das WLAN des Geräts ist ausgeschaltet.')}</strong>
                <span class="col-12">${L.translate('You can close this page now. To use it again, keep button 1 pressed while switching on the device, until two rising tones are played. Then connect with the Wi-Fi of the device. // Sie können diese Seite jetzt schließen. Um sie wieder zu verwenden, Taster 1 beim Einschalten des Geräts gedrückt halten, bis zwei ansteigende Töne zu hören sind. Danach mit dem WLAN des Geräts verbinden.')}</span>
            </div>
            <div class="row">
                <div class="col-12 col-md-8 offset-md-2 col-xl-6 offset-xl-3"><button onclick="${() => this.connectAgain()}">${L.translate('Connect again // Wieder verbinden')}</button></div>
            </div>`;
        return this.state.errorCode === C.ERROR_CONNECTION_REPLACED ? html`
            <div class="row">
                <div class="col-12 col-md-8 offset-md-2 col-xl-6 offset-xl-3"><button onclick="${() => this.initATDevice()}">${L.translate('Continue here // Hier weitermachen')}</button></div>
            </div>` : html`
            <div class="row" role="status"><strong class="col-12">${L.translate('Connecting with the device ... // Verbindung mit dem Gerät wird hergestellt ...')}</strong></div>`;
    }

    render() {
        let state = this.state;
        let profileColor = (ATDevice.getConfig(C.AT_CMD_SET_COLOR) + '').replace('0x', '#');
        let devicePages = C.getDevicePages();
        let links = C.GUI_IS_ON_DEVICE ? [] : C.ADDITIONAL_LINKS || []; // no internet connection
        let disconnectLabel = MainView.isConnectedViaWifi() ? L.translate('Switch off Wi-Fi and disconnect // WLAN ausschalten und Verbindung trennen') : L.translate('disconnect // Verbindung trennen');
        let connectionLabel = state.connected ? L.translate('connected // verbunden') : L.translate('not connected // nicht verbunden');

        return html`
        <div class="top-layer-center ${state.showScreen === SCREENS.FIRMWARE_UPDATE ? '' : 'd-none'}">
            <div class="container-fluid top-layer-content">
                <h1>${L.translate('{?} Configuration // {?} Konfiguration', C.CURRENT_DEVICE)}</h1>
                <div class="row mb-5">
                    <div class="col-12 col-md-8 offset-md-2 col-xl-6 offset-xl-3">
                        ${html`<${FaIcon} icon="fas exclamation-triangle"/>`}
                        <span>${L.translate('The firmware of your device (version {?}) is outdated. Please update it to version {?} or newer to be able to use this web-based configuration. Your profiles are kept. // Die Firmware des Geräts (Version {?}) ist veraltet. Bitte auf Version {?} oder neuer aktualisieren, um die web-basierte Konfiguration verwenden zu können. Ihre Profile bleiben erhalten.', L.formatVersion(ATDevice.getDeviceInfo().version), C.UNIFIED_GUI_MIN_FIRMWARE_VERSION)}</span>
                    </div>
                </div>
                <div class="row">
                    <div class="col-12 col-md-8 offset-md-2 col-xl-6 offset-xl-3">
                        <button onclick="${() => this.startFirmwareUpdate()}">
                            <span><span class="sr-only">${C.CURRENT_DEVICE}: </span>${L.translate('Update firmware // Firmware aktualisieren')}</span>
                        </button>
                    </div>
                </div>
                <div class="row">
                    <a class="col-12 col-md-8 offset-md-2 col-xl-6 offset-xl-3 mt-3" href="javascript:;" onclick="${() => this.disconnect()}">
                        ${L.translate('Cancel // Abbrechen')}
                    </a>
                </div>
            </div>
        </div>
        <div class="top-layer-center ${state.showScreen === SCREENS.CONNECTION ? '' : 'd-none'}">
            <div class="container-fluid top-layer-content">
                <h1 class="sr-only">
                    <span >${L.translate('{?} Configuration // {?} Konfiguration', C.CURRENT_DEVICE)}</span>
                </h1>

                <div class="row mb-5" aria-hidden="true">
                ${C.GUI_IS_ON_DEVICE || !devicePages.logo ? html`<h2 class="col-12">FABI / FLipMouse</h2>` : html`
                    <img class="col-10 offset-1 col-md-6 offset-md-3 col-xl-4 offset-xl-4" src="./img/${devicePages.logo}" />`}
                </div>
                ${C.GUI_IS_ON_DEVICE ? this.renderWifiConnection() : html`
                <div class="row">
                    <div class="col-12 col-md-8 offset-md-2 col-xl-6 offset-xl-3"><button onclick="${() => this.initATDevice()}">${L.translate("Connect to {?} via USB // Verbinden zu {?} (über USB angeschlossen)", C.CURRENT_DEVICE || 'device // Gerät')}</button></div>
                </div>
                <div class="row">
                    <div class="col-12 col-md-8 offset-md-2 col-xl-6 offset-xl-3"><button onclick="${() => this.testMode()}">${L.translate("Use Test mode without real {?} // Test-Modus ohne {?} verwenden", C.CURRENT_DEVICE || 'device // Gerät')}</button></div>
                </div>`}
                <div class="row ${state.errorCode ? '' : 'd-none'}" style="color: darkred">
                    <strong>${L.translate('Error: // Fehler:')}</strong><span> </span>
                    ${(() => {
                switch (state.errorCode) {
                    case C.ERROR_SERIAL_DENIED:
                        return html`<span>${L.translate('Connecting to device not allowed by user, please try again! // Verbindung zum Gerät nicht zugelassen, bitte erneut versuchen!')}</span>`;
                    case C.ERROR_SERIAL_BUSY:
                        return html`<span>${L.translate("Connecting to device not possible, maybe it's used by another program?! // Verbindung zum Gerät nicht möglich, vielleicht wird es von einem anderen Programm verwendet?!")}</span>`;
                    case C.ERROR_SERIAL_NOT_SUPPORTED:
                        return html`
                                    <span>${L.translate("Connecting to real device not supported by current browser! // Verbindung zu echtem Gerät wird von akuellem Browser nicht unterstützt!")}</span>
                                    <div>
                                        <span>${L.translate('Please try  // Bitte verwenden Sie den ')}</span>
                                        <a rel="noreferrer" href="https://www.google.com/intl/de/chrome/" target="_blank">${L.translate('Chrome browser // Chrome-Browser')}</a>
                                        <span>${L.translate(' or use the offline configuration tool from: //  oder verwenden Sie das offline Konfigurations-Tool von:')}</span>
                                    </div>
                                    <div><a rel="noreferrer" href="${devicePages.repository}/releases/latest" target="_blank">${devicePages.repository}/releases/latest</a></div>
                                `;
                    case C.ERROR_CONNECTION_LOST:
                        return html`<span>${L.translate('Connection to device lost! Please try to reconnect. // Verbindung zum Gerät verloren! Bitte versuchen Sie sich wieder zu verbinden.')}</span>`;
                    case C.ERROR_SERIAL_CONNECT_FAILED:
                        return html`<span>${L.translate('Couldn\'t connect to device! Please try to disconnect and reconnect the device to your computer. // Verbindung zum Gerät nicht möglich! Bitte trennen Sie das Gerät vom PC und verbinden Sie es danach erneut.')}</span>`;
                    case C.ERROR_WIFI_CONNECT_FAILED:
                        return html`<span>${L.translate('Couldn\'t connect to device! Please check if this tablet, phone or computer is still connected with the Wi-Fi network of the device. // Verbindung zum Gerät nicht möglich! Bitte prüfen Sie, ob dieses Tablet, Handy oder dieser Computer noch mit dem WLAN des Geräts verbunden ist.')}</span>`;
                    case C.ERROR_CONNECTION_REPLACED:
                        return html`<span>${L.translate('The device is now configured by another browser window or another tablet, phone or computer. // Das Gerät wird jetzt in einem anderen Browser-Fenster oder von einem anderen Tablet, Handy oder Computer konfiguriert.')}</span>`;
                    case C.ERROR_WRONG_DEVICE:
                        return html`
                                    <span>${L.translate("Detected wrong device! // Falsches Gerät erkannt!")}</span>
                                    <div>
                                        <span>${L.translate('Try to use the  // Bitte verwenden Sie stattdessen den ')}</span>
                                        <a rel="noreferrer" href="${C.DEVICE_IS_FM ? 'https://flippad.asterics.eu/' : 'https://flipmouse.asterics.eu/'}">${L.translate('{?} config manager // {?} Config-Manager', C.DEVICE_IS_FM ? 'FLipPad' : 'FLipMouse')}</a>
                                    </div>
                                `;
                    default:
                        return html`<span>${C.CURRENT_DEVICE} ${L.translate('Unknown Error! // Unbekannter Fehler!')} ${state.errorCode} </span>`;
                }
            })()}
                </div>
                <div style="margin-top: 6em">
                    ${links.map(link => html`
                        <div><a rel="noreferrer" href="${L.translate(link.url)}" target="_blank">${L.translate(link.label)}</a></div>
                    `)}
                </div>
            </div>
        </div>
        
        <header class="container-fluid p-0 mt-4 ${state.showScreen === SCREENS.MAIN ? '' : 'd-none'}">
            <div class="page-header">
                <h1 id="mainHeading" tabindex="-1">${L.translate('{?} Configuration // {?} Konfiguration', C.CURRENT_DEVICE)}</h1>
                <div class="active-profile">
                    <label for="selectProfiles">${L.translate('Active profile: // Aktives Profil:')}</label>
                    <select id="selectProfiles" title="${state.currentProfile}" value="${state.currentProfile}" onchange="${(event) => ATDevice.setProfile(event.target.value)}">
                        ${state.profiles.map((profile) => html`
                            <option value="${profile}">${profile}</option>
                         `)}
                    </select>
                    <span class="profile-color ${profileColor ? '' : 'd-none'}" style="background-color: ${profileColor}" title="${L.translate('Color of the active profile // Farbe des aktiven Profils')}"></span>
                    <img class="${ATDevice.getConfig(C.AT_CMD_DEVICE_MODE) !== 1 ? '' : 'd-none'}" src="${C.getImage('img/bt.svg')}" title="${L.translate('Current profile uses Bluetooth // Aktuelles Profil verwendet Bluetooth')}"/>
                </div>
                <div class="connection-state">
                    <span class="sr-only">${L.translate('connection status // Verbindungsstatus')}</span>
                    <span class="connection-icon ${state.connected ? 'connected' : ''}" aria-hidden="true" title="${connectionLabel}"></span>
                    <span class="connection-label" aria-live="assertive" role="status">${connectionLabel}</span>
                    <button onclick="${() => { this.disconnect() }}" title="${disconnectLabel}" aria-label="${disconnectLabel}">
                        ${html`<${FaIcon} icon="fas unlink"/>`}
                    </button>
                </div>
            </div>
            <div class="container-fluid">
                <nav class="row mb-5" id="tabMenu" role="tablist" tabindex="-1" accesskey="0">
                    <button id="toNavLink" onclick="${() => this.setState({ menuOpen: !state.menuOpen })}" class="col d-md-none button button-primary">${L.translate('\u2630 Menu // \u2630 Menü')}</button>
                    ${(state.showScreen === SCREENS.MAIN ? C.getViews() : []).map(view => {
                        return html`
                            <button role="tab" onclick="${() => this.toView(view.hash)}"
                                    class="col-md m-1 d-md-block menubutton button-primary ${state.menuOpen ? '' : 'd-none'} ${state.currentView.hash === view.hash ? 'selected' : ''}"
                                    aria-selected="${state.currentView.hash === view.hash}">
                                ${L.translate(view.label)}
                            </button>`;
                    })}
                </nav>
            </div>
        </header>
        
        <main role="main" class="${state.showScreen === SCREENS.MAIN ? '' : 'd-none'}" style="flex-grow: 1">
            <div id="viewContainer" style="margin-bottom: 15em;">
                ${this.state.currentView ? html`<${this.state.currentView.object} key="${this.state.currentView.hash}" source="${this.state.currentView.source}"/>` : ''}
            </div>
        </main>
        <footer class="container-fluid p-0 mb-4 ${state.showScreen === SCREENS.MAIN ? '' : 'd-none'}" style="border-top: 2px solid #0D5F77">
            <div class="d-flex justify-content-md-around flex-column flex-md-row">
                ${links.map(link => html`
                        <a rel="noreferrer" href="${L.translate(link.url)}" target="_blank" style="padding-top: 1em">${L.translate(link.label)}</a>
                    `)}
            </div>
        </footer>
        ${state.fwInfo ? html`<${FirmwareUpdateModal} close="${() => this.setState({ fwInfo: null })}" fwInfo="${state.fwInfo}" currentFwVersion="${L.formatVersion(ATDevice.getDeviceInfo().version)}"/>` : ''}
        ${C.GUI_IS_MOCKED_VERSION && state.showScreen === SCREENS.MAIN ? html`<${VirtualDevice}/>` : ''}
        ${ATDevice.isProfileTestMode() && state.showScreen === SCREENS.MAIN ? html`<${ProfileTestModeDialog}/>` : ''}
        ${MainView.style}`;
    }
}

/** @return {boolean} true if this page was opened via the access point of the device */
MainView.isConnectedViaWifi = function () {
    return C.GUI_IS_ON_DEVICE && !C.GUI_IS_MOCKED_VERSION;
};

MainView.init = function () {
    render(html`<${MainView}/>`, document.getElementById('content'));
};

MainView.style = html`<style>
</style>`

export { MainView };