import { h, Component, render } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { dialogUtil } from "../../util/dialogUtil.js";
import { FaIcon } from "../components/FaIcon.js";
import { BluetoothDevices } from "../components/BluetoothDevices.js";
import { WifiAccess } from "../components/WifiAccess.js";
import { HelpButton } from "../components/HelpButton.js";
import { L } from "../../lquery.js";
import { firmwareUtil } from "../../util/firmwareUtil.js";
import { FirmwareUpdateModal } from "../modals/FirmwareUpdateModal.js";
import { Slider } from "../components/Slider.js";

const html = htm.bind(h);
let unknown = L.translate('(unknown) // (unbekannt)')

const SENSOR_GAINS = ['high // hoch', 'medium // mittel', 'low // gering']; // index is the value of AT SB
const OTHER_SENSOR_GAINS = { // can't be selected, only shown if the device already uses one of them
    3: 'very low // sehr gering', 4: 'high (SMD) // hoch (SMD)', 5: 'medium (SMD) // mittel (SMD)', 6: 'low (SMD) // gering (SMD)', 7: 'very low (SMD) // sehr gering (SMD)'
};

const GUIDE_TONES = [ // index is the value of AT AS
    'None // Keine', 'Tones for combinations // Töne bei Kombinationen',
    'Tones for indicating long press times // Töne zum Anzeigen der Zeiten für langes Drücken', 'Both // Beide'
];
const GUIDE_TONES_HELP = 'Tones for combinations guide through inputs like "Button 1, then button 2": a short tone for each step, another one if the combination is complete, two low tones if it was not continued in time. // Töne bei Kombinationen führen durch Eingaben wie "Taster 1, dann Taster 2": ein kurzer Ton für jeden Schritt, ein weiterer, wenn die Kombination vollständig ist, und zwei tiefe Töne, falls sie nicht rechtzeitig fortgesetzt wurde.'.split(' // ');
const LONG_PRESS_TONES_HELP = 'Tones for long press times: a tone as soon as an input was pressed long enough for its action. If there are several times for the same input, every further one has a higher tone. // Töne für langes Drücken: ein Ton, sobald eine Eingabe lange genug für ihre Aktion gedrückt wurde. Gibt es für dieselbe Eingabe mehrere Zeiten, ist der Ton bei jeder weiteren höher.'.split(' // ');

const SENSOR_GAIN_HELP = 'Determines how strongly the stick reacts to force. High: small forces are sufficient, suitable for weak movements. Low: more force is needed, suitable for strong movements.\nThe stick is calibrated after every change, so please don\'t touch it for a moment. Afterwards the other stick settings should be checked, e.g. with the setup wizard in the stick tab.'
    + ' // Legt fest, wie stark der Stick auf Kraft reagiert. Hoch: geringe Kraft reicht aus, geeignet für schwache Bewegungen. Gering: mehr Kraft ist nötig, geeignet für starke Bewegungen.\nNach jeder Änderung wird der Stick kalibriert, daher bitte kurz nicht berühren. Danach sollten die anderen Einstellungen des Sticks überprüft werden, z.B. mit dem Assistenten im Stick-Tab.';
const GUI_VERSION_HELP = 'Date and code of this web page. The page exists several times: on the website, and in the devices with Wi-Fi access. The same code means that the pages are identical. The page in a device is updated together with its firmware.'
    + ' // Datum und Code dieser Webseite. Die Seite gibt es mehrfach: auf der Website und in den Geräten mit WLAN-Zugang. Der gleiche Code bedeutet, dass die Seiten identisch sind. Die Seite in einem Gerät wird gemeinsam mit dessen Firmware aktualisiert.';
const TEST_MODE_HELP = 'Useful if you operate this page with the device itself: changed settings are not applied immediately, so an unsuitable setting can\'t make the device unusable.\nA bar at the bottom of the page allows you to test the changed profile: the test starts after the countdown, and when the test duration is over, the former settings are active again. Changes are only kept if you save them there.'
    + ' // Nützlich, wenn Sie diese Seite mit dem Gerät selbst bedienen: geänderte Einstellungen werden nicht sofort übernommen, daher kann eine unpassende Einstellung das Gerät nicht unbenutzbar machen.\nIn einer Leiste am unteren Rand der Seite kann das geänderte Profil getestet werden: der Test startet nach dem Countdown, und nach Ablauf der Test-Dauer sind wieder die bisherigen Einstellungen aktiv. Änderungen bleiben nur erhalten, wenn Sie sie dort speichern.';

class TabGeneral extends Component {

    constructor() {
        super();

        TabGeneral.instance = this;

        this.state = {
            mainVersion: unknown,
            versionSuffix: null,
            newMainVersion: unknown,
            mainVersionFWInfo: null,
            newMainVersionUrl: '',
            btVersion: unknown,
            keyboardLayout: ATDevice.getConfig(C.AT_CMD_KEYBOARD_LAYOUT),
            buzzerMode: ATDevice.getConfig(C.AT_CMD_BUZZER_MODE),
            guideTones: ATDevice.getConfig(C.AT_CMD_GUIDE_TONES),
            audioVolume: ATDevice.getConfig(C.AT_CMD_AUDIO_VOLUME),
            changing: null, // AT command of the setting which is currently applied to all profiles
            newBtVersion: unknown,
            newBtVersionUrl: '',
            btUpgradeProgress: null,
            showFirmwareModal: false
        }

        this.getVersions();

        // TBD: maybe a beter variant to prevent frequent calls to ATDevice (serial transfer) when slider is moved
        this.debouncedSetAudioVolume = this.debounce((volume) => {
            ATDevice.setAudioVolume(volume);
        }, 200); // 200ms debounce delay

    }


    // Debounce utility function
    debounce(func, wait) {
        let timeout;
        return function(...args) {
            clearTimeout(timeout);
            timeout = setTimeout(() => func.apply(this, args), wait);
        };
    }
    

    getVersions() {
        this.getDeviceVersions();
        if (C.GUI_IS_ON_DEVICE) return; // no internet connection
        firmwareUtil.getDeviceFWInfo().then(result => {
            this.setState({
                mainVersionFWInfo: result,
                newMainVersion: result.version,
                newMainVersionUrl: result.infoUrl
            });
        });
        /* 
        firmwareUtil.getBTFWInfo().then(result => {
            this.setState({
                newBtVersion: result.version,
                newBtVersionUrl: result.infoUrl,
                newBtVersionDownloadUrl: result.downloadUrl
            });
        });
        */ 
    }

    getDeviceVersions() {
        console.log('TabGeneral.getDeviceVersions()');
        ATDevice.getVersion().then(result => {
            this.setState({
                mainVersion: result
            });
        })
        let result = ATDevice.getVersionSuffix();
        this.setState({
            versionSuffix: result
        });

        /* The Flipmouse BT firmware update is currently disabled
        ATDevice.getBTVersion().then(result => {
            this.setState({
                btVersion: result || unknown
            });
        })        
        */
    }

    /* The Flipmouse BT firmware update is currently disabled because the update process for the Nano 2040 Connect's ESP32 module can brick the ESP32.
    updateBTFirmware() {
        let thiz = this;
        if (!confirm(L.translate('Do you want to update the Bluetooth firmware to version {?}? Hint: keep this tab open and in foreground while updating! // Möchten Sie die Bluetooth Firmware auf Version {?} aktualisieren? Hinweis: lassen Sie diesen Tab während dem Update im Vordergrund geöffnet!', this.state.newBtVersion))) {
            return;
        }
        L.HTTPRequest(this.state.newBtVersionDownloadUrl, 'GET', 'arraybuffer', 'BT_FIRMWARE').then(result => {
            thiz.setState({ btUpgradeProgress: 1 });
            ATDevice.upgradeBTAddon(result, (progress) => {
                thiz.setState({ btUpgradeProgress: progress || 1 });
            }).then(() => {
                thiz.setState({ btUpgradeProgress: null });
                setTimeout(() => {
                    thiz.getDeviceVersions();
                }, 1000);
            }).catch(() => {
                alert(L.translate('Update of Bluetooth firmware failed! Please try again and keep tab in foreground while updating. // Aktualisierung der Firmware der Bluetooth Firmware fehlgeschlagen! Bitte erneut versuchen und Tab während dem Vorgang im Vordergund geöffnet lassen.'));
                thiz.setState({
                    btVersion: unknown,
                    btUpgradeProgress: null
                });
            });
        });
    }
    */

    updateFirmware() {
        this.setState({
            showFirmwareModal: true
        });
    }

    async resetConfig() {
        let confirmMessage = L.translate('Do you really want to reset the device to the default configuration? All profiles will be deleted. // Möchten Sie das Gerät wirklich auf die Standardeinstellungen zurücksetzen? Alle Profile werden gelöscht.');
        if (!await dialogUtil.confirm(confirmMessage)) {
            return;
        }
        ATDevice.restoreDefaultConfiguration();
    };

    async changeAllProfiles(atCmd, value) {
        this.setState({ changing: atCmd });
        try {
            await ATDevice.setConfigOfAllProfiles(atCmd, value);
        } finally {
            this.setState({ changing: null });
        }
    }

    /**
     * One line: name of the setting on the left, the element for changing it on the right
     * @param id of the element which changes the setting, empty if it is only shown
     * @param help (optional) see HelpButton
     */
    renderRow(id, label, content, help) {
        return html`
            <div class="settings-row">
                <div>
                    ${id ? html`<label for="${id}">${L.translate(label)}</label>` : html`<span>${L.translate(label)}</span>`}
                    ${help ? html`<${HelpButton} text="${help}" topic="${label}"/>` : ''}
                </div>
                <div>${content}</div>
            </div>`;
    }

    /** @param atCmd a setting which is stored separately for each profile, but always changed for all of them */
    renderProgress(atCmd) {
        return html`<div role="status">${this.state.changing === atCmd ? html`<small>${L.translate('Applying to all profiles... // Anwenden auf alle Profile...')}</small>` : ''}</div>`;
    }

    /** the gain depends on the hardware of the stick, therefore it is the same for all profiles */
    renderSensorGain() {
        if (!ATDevice.getSources('stick').some(source => source.hw === 'NAU7802')) return '';
        let gain = ATDevice.getConfig(C.AT_CMD_SENSORBOARD);
        return this.renderRow('selectSensorGain', 'Sensor gain setting: // Sensor-Verstärkung:', html`
            <select id="selectSensorGain" value="${gain}" disabled="${!!this.state.changing}" onchange="${(event) => this.changeAllProfiles(C.AT_CMD_SENSORBOARD, event.target.value)}">
                ${SENSOR_GAINS.map((label, value) => html`<option value="${value}">${L.translate(label)}</option>`)}
                ${OTHER_SENSOR_GAINS[gain] ? html`<option value="${gain}">${L.translate(OTHER_SENSOR_GAINS[gain])}</option>` : ''}
            </select>
            ${this.renderProgress(C.AT_CMD_SENSORBOARD)}`, SENSOR_GAIN_HELP);
    }

    renderGuideTones() {
        let state = this.state;
        let longPress = ATDevice.hasFeature('longpress-tones'); // not supported by older firmware versions
        let help = [0, 1].map(lang => GUIDE_TONES_HELP[lang] + (longPress ? '\n' + LONG_PRESS_TONES_HELP[lang] : '')).join(' // ');
        return this.renderRow('selectGuideTones', 'Additional tones: // Zusätzliche Töne:', html`
            <select id="selectGuideTones" value="${state.guideTones + ''}" disabled="${state.buzzerMode + '' === '0'}"
                onchange="${(event) => {
                    this.setState({ guideTones: event.target.value });
                    ATDevice.setConfig(C.AT_CMD_GUIDE_TONES, event.target.value);
                }}">
                ${GUIDE_TONES.slice(0, longPress ? 4 : 2).map((label, value) => html`<option value="${value}">${L.translate(label)}</option>`)}
            </select>`, help);
    }

    render() {
        let state = this.state;

        return html`
        
        <h2 class="sr-only">${L.translate('Global settings // Allgemeine Einstellungen')}</h2>
        <p>${L.translate('These settings are valid for all profiles. // Diese Einstellungen gelten für alle Profile.')}</p>
        ${this.renderRow('keyboard-language-layout', 'Keyboard layout selection: // Keyboardlayout Auswahl:', html`
            <select
                id="keyboard-language-layout"
                value="${state.keyboardLayout || ''}"
                disabled="${!!state.changing}"
                onchange="${(event) => {
                    const newLayout = event.target.value;
                    this.setState({ keyboardLayout: newLayout });
                    this.changeAllProfiles(C.AT_CMD_KEYBOARD_LAYOUT, newLayout);
                }}">
                <option value="es_ES">${L.translate('Spanish // Spanisch')}</option>
                <option value="en_US">${L.translate('English // Englisch')}</option>
                <option value="de_DE">${L.translate('German // Deutsch')}</option>
                <option value="fr_FR">${L.translate('French // Französisch')}</option>
                <option value="it_IT">${L.translate('Italian // Italienisch')}</option>
                <option value="sv_SE">${L.translate('Swedish // Schwedisch')}</option>
                <option value="da_DK">${L.translate('Danish // Dänisch')}</option>
            </select>
            ${this.renderProgress(C.AT_CMD_KEYBOARD_LAYOUT)}`)}
        ${this.renderSensorGain()}
        ${this.renderRow('buzzer-mode-selection', 'Audio-Buzzer mode: // Funktion des Summers (Buzzer):', html`
            <select
                id="buzzer-mode-selection"
                value="${state.buzzerMode + ''}"
                onchange="${(event) => {
                    const newBuzzerMode = event.target.value;
                    this.setState({ buzzerMode: newBuzzerMode });
                    ATDevice.setConfig(C.AT_CMD_BUZZER_MODE, newBuzzerMode);
                }}">
                <option value="0">${L.translate('Disabled // Nicht verwendet')}</option>
                <option value="1">${L.translate('Tone height // Tonhöhe')}</option>
                <option value="2">${L.translate('Tone height and count // Tonhöhe und Anzahl')}</option>
            </select>`, 'The tone height (and count) indicates the current profile. // Die Tonhöhe (und Anzahl) zeigt das aktuelle Profil an.')}
        ${this.renderGuideTones()}
        ${!ATDevice.hasFeature('audio') ? '' : this.renderRow('audio-volume-slider', 'Audio volume for voice messages: // Lautstärke für Sprachnachrichten:', html`
            <${Slider} id="audio-volume-slider" min="0" max="200" value="${state.audioVolume}"
                oninput="${(volume) => { this.setState({ audioVolume: volume }); this.debouncedSetAudioVolume(volume); }}"/>`)}

        ${!ATDevice.hasFeature('bt-pairings') ? '' : html`
            <h2 class="mt-5">${L.translate('Bluetooth devices // Bluetooth-Geräte')}</h2>
            <${BluetoothDevices}/>`}

        ${!ATDevice.hasFeature('wifi') ? '' : html`
            <h2 class="mt-5">${L.translate('Wi-Fi access for tablets and phones // WLAN-Zugang für Tablets und Handys')}</h2>
            <${WifiAccess}/>`}

        <h2 class="mt-5">${L.translate('Profile test mode // Profil-Testmodus')}</h2>
        ${this.renderRow('safeMode', 'Enable profile test mode: // Profil-Testmodus aktivieren:', html`
            <input id="safeMode" type="checkbox" onchange="${(event) => ATDevice.setProfileTestModeOptions({ enabled: event.target.checked })}" checked="${ATDevice.isProfileTestMode()}"/>`, TEST_MODE_HELP)}
        ${this.renderRow('testCountdown', 'Countdown before test [s]: // Countdown vor Test [s]:', html`
            <${Slider} id="testCountdown" oninput="${(value) => ATDevice.setProfileTestModeOptions({ countdownSeconds: parseInt(value) })}"
                min="1" max="120" value="${ATDevice.getProfileTestModeOptions().countdownSeconds}"/>`)}
        ${this.renderRow('testDuration', 'Test duration [s]: // Test-Dauer [s]:', html`
            <${Slider} id="testDuration" oninput="${(value) => ATDevice.setProfileTestModeOptions({ testSeconds: parseInt(value) })}"
                min="1" max="600" value="${ATDevice.getProfileTestModeOptions().testSeconds}"/>`)}

        <h2 class="mt-5">${L.translate('Firmware Update and Device Features // Firmware Aktualisierung und Gerätefunktionen ')}</h2>
        <div class="container-fluid p-0">
            ${this.renderRow('', 'Detected device: // Erkanntes Gerät:', C.CURRENT_DEVICE)}
            ${this.renderRow('', 'Features and sensors: // Funktionen und Sensoren:', state.versionSuffix || '')}
            ${this.renderRow('', 'Installed device firmware version: // Installierte Geräte-Firmware Version:', state.mainVersion)}
            ${this.renderRow('', 'Version of this web page: // Version dieser Webseite:', html`<span id="guiVersion">${C.GUI_VERSION === 'development' ? L.translate('development version (local files) // Entwicklungsversion (lokale Dateien)') : C.GUI_VERSION}</span>`, GUI_VERSION_HELP)}
            ${C.GUI_IS_ON_DEVICE ? html`<p class="mt-3">${L.translate('The firmware can only be updated if the device is connected to a computer via USB. // Die Firmware kann nur aktualisiert werden, wenn das Gerät über USB an einen Computer angeschlossen ist.')}</p>`
                : this.renderRow('', 'Available device firmware version: // Verfügbare Geräte-Firmware Version:', html`
                <a rel="noreferrer" href="${state.newMainVersionUrl}" target="_blank">${state.newMainVersion}</a>`)}
            <div class="row mt-3 ${C.GUI_IS_ON_DEVICE ? 'd-none' : ''}">
                <div class="col-12 col-md-4">
                    <button class="col-12" onclick="${() => this.updateFirmware()}">
                        <span>
                            <span class="sr-only">${C.CURRENT_DEVICE}: </span>
                            ${L.isVersionNewer(this.state.mainVersion, this.state.newMainVersion) ? L.translate('Update device firmware // Geräte-Firmware aktualisieren') : L.translate('Overwrite device firmware // Geräte-Firmware überschreiben')}
                        </span>
                    </button>   
                </div>
            </div>
        </div>
        <div class="${state.showFirmwareModal ? '' : 'd-none'}">
            ${html`<${FirmwareUpdateModal} close="${() => this.setState({ showFirmwareModal: false })}" fwInfo="${state.mainVersionFWInfo}" currentFwVersion="${this.state.mainVersion}"/>`}
        </div> 
        
    <!-- The section for the FlipMouse BT firmware udpates is currently disabled because the update process for the Nano 2040 Connect's ESP32 module can brick the ESP32. 
        <h3 class="mt-5 ${C.DEVICE_IS_FABI ? 'd-none' : ''}"> </h3>
        <div class="container-fluid p-0 ${C.DEVICE_IS_FABI ? 'd-none' : ''}">
            <div class="row">
                <span class="col col-md-3">${L.translate('Installed Bluetooth firmware version: // Installierte Bluetooth-Firmware-Version:')}</span>   
                <span class="col col-md-3"> ${this.state.btVersion}</span>   
            </div>
            <div class="row">
                <span class="col col-md-3">${L.translate('Available Bluetooth firmware version: // Verfügbare Bluetooth-Firmware-Version:')}</span>   
                <a rel="noreferrer" href="${this.state.newBtVersionUrl}" target="_blank" class="col col-md-3"> ${this.state.newBtVersion}</a>   
            </div>
            <div class="row mt-3">
                <div class="col-12 col-md-4 mt-3 mt-md-0">
                    <button class="col-12" onclick="${() => this.updateBTFirmware()}" disabled="${this.state.btUpgradeProgress}">    
                        <span class="${this.state.btUpgradeProgress ? 'd-none' : ''}">
                            <span class="sr-only">Bluetooth-Firmware: </span>
                                ${L.isVersionNewer(this.state.btVersion, this.state.newBtVersion) ? L.translate('Update bluetooth firmware // Bluetooth-Firmware aktualisieren') : L.translate('Overwrite bluetooth firmware // Bluetooth-Firmware überschreiben')}
                        </span>
                            <span class="${this.state.btUpgradeProgress ? '' : 'd-none'}"><span class="sr-only">Bluetooth-Firmware: </span>
                                ${L.translate('Updating... {?}% // Aktualisiere... {?}%', state.btUpgradeProgress)}
                            </span>
                    </button>   
                </div>
            </div>
        </div> 
    -->

        <h2 class="mt-5">${L.translate('Reset to default configuration // Rücksetzen auf Defaulteinstellungen')}</h2>
        <div class="row mt-2">
            <div class="col-12 col-md-4">
                <button onclick="${() => this.resetConfig()}">
                    ${html`<${FaIcon} icon="fas star-of-life"/>`}
                    <span>${L.translate('Reset device // Gerät zurücksetzen')}</span>
                </button>
            </div>
        </div>
        <h2 class="mt-5">${L.translate('Keyboard shortcuts // Tastenkombinationen')}</h2>
        <div class="row mt-2">
            <div class="col-12">
                <span>${L.translate('The following keyboard shortcuts can be used on this page: // Die folgenden Tastenkombinationen können auf dieser Seite verwendet werden:')}</span>
                <ul>
                    <li class="${ATDevice.getSensorInfo()[C.FORCE_SENSOR] ? '' : 'd-none'}"><b>${L.translate('Ctrl + C // Strg + C')}:</b> <span>${L.translate('Calibrate middle position // Mittelposition kalibrieren')}</span></li>
                    <li><b>${L.translate('F1')}:</b> <span>${L.translate('Open manual section for the currently active tab // Benutzerhandbuch-Abschnitt zum aktuell geöffneten Tab öffnen')}</span></li>
                    <li><b>${L.translate('Ctrl + [1-{?}] // Strg + [1-{?}]', C.getViews().length)}:</b> <span>${L.translate('Jump to tab with the chosen number // Springe zu Tab mit der gewählten Nummer')}</span></li>
                    <li><b>${L.translate('Ctrl + Space // Strg + Leertaste')}:</b> <span>${L.translate('Jump to last tab // Springe zu vorherigem Tab')}</span></li>
                    <li class="${ATDevice.getSensorInfo()[C.FORCE_SENSOR] ? '' : 'd-none'}"><b>${L.translate('Ctrl + B // Strg + B')}:</b> <span>${L.translate('Show / hide analog values in visualization // Zeigen / Verstecken der analogen Werte in der Visualisierung')}</span></li>
                </ul>
            </div>
        </div>
        `;
    }
}

export { TabGeneral };