import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { dialogUtil } from "../../util/dialogUtil.js";
import { firmwareUtil } from "../../util/firmwareUtil.js";
import { moduleFirmware } from "../../util/moduleFirmware.js";
import { FaIcon } from "./FaIcon.js";
import { MainView } from "../views/MainView.js";
import { L } from "../../lquery.js";

const html = htm.bind(h);

/** No shortcuts during the update, e.g. for changing the tab: the progress and the result would not be visible any more. Handled before all other listeners. */
function blockKey(event) {
    event.preventDefault();
    event.stopImmediatePropagation();
}

const HELP = 'The Bluetooth module has its own firmware. If an update fails or is interrupted, it can be repeated at any time, even if Bluetooth does not work any more. Paired devices are kept.'
    + ' // Das Bluetooth-Modul hat eine eigene Firmware. Falls eine Aktualisierung fehlschlägt oder unterbrochen wird, kann sie jederzeit wiederholt werden, auch wenn Bluetooth nicht mehr funktioniert. Gekoppelte Geräte bleiben erhalten.';

/**
 * Shows the firmware version of the Bluetooth module (ESP32) and updates it, either to the released version or with a file.
 * Only for devices with the feature "bt-update" which are connected via USB.
 */
class ModuleUpdate extends Component {

    constructor() {
        super();
        this.state = { version: null, release: null, showModal: false, progress: null, message: '', failed: false };
    }

    componentDidUpdate(props, state) {
        if (state.progress === null && this.state.progress !== null) document.querySelector('#moduleProgress').parentElement.focus(); // no input elsewhere
    }

    componentDidMount() {
        this.readVersion();
        firmwareUtil.getBTFWInfo().then(release => this.setState({ release }), () => {}); // e.g. no internet connection
    }

    async readVersion() {
        this.setState({ version: await ATDevice.getBTVersion() });
    }

    async download() {
        let release = this.state.release;
        this.update(async () => new Uint8Array(await L.HTTPRequest(release.downloadUrl, 'GET', 'arraybuffer')));
    }

    async openFile(event) {
        let input = event.target;
        let file = input.files[0];
        if (!file) return;
        await this.update(async () => new Uint8Array(await file.arrayBuffer()));
        input.value = ''; // the same file can be chosen again
    }

    /** @param getData returns the content of the firmware file */
    async update(getData) {
        let data, version;
        this.setState({ message: '', failed: false });
        try {
            data = await getData().catch(() => {
                throw new Error('file not available');
            });
            version = await moduleFirmware.check(data);
        } catch (error) {
            log.warn(error);
            this.setState({ failed: true, message: error.message === 'file not available' ? L.translate('The firmware file could not be loaded. // Die Firmware-Datei konnte nicht geladen werden.') : moduleFirmware.getErrorText(error) });
            return;
        }
        let question = L.translate('Do you want to install version {?} in the Bluetooth module? This takes about 2 minutes. Bluetooth and Wi-Fi are not available meanwhile. Please keep this page open and don\'t disconnect the device. // Möchten Sie die Version {?} im Bluetooth-Modul installieren? Das dauert etwa 2 Minuten. Bluetooth und WLAN sind währenddessen nicht verfügbar. Bitte lassen Sie diese Seite geöffnet und trennen Sie das Gerät nicht.', version);
        if (this.state.version && L.isVersionNewer(version, this.state.version)) {
            question = L.translate('Attention: version {?} is older than the installed version {?}. Some functions can be missing afterwards, e.g. the Wi-Fi access. // Achtung: Version {?} ist älter als die installierte Version {?}. Danach können Funktionen fehlen, z.B. der WLAN-Zugang.', version, this.state.version) + '\n\n' + question;
        }
        if (!await dialogUtil.confirm(question)) return;

        this.setState({ progress: 0 });
        try {
            window.addEventListener('keydown', blockKey, true);
            let installed = await ATDevice.updateBTModule(data, progress => this.setState({ progress })).finally(() => window.removeEventListener('keydown', blockKey, true));
            this.setState({ version: installed, message: installed === version
                ? L.translate('Version {?} was installed. // Version {?} wurde installiert.', version)
                : L.translate('The firmware was written completely, but the Bluetooth module does not answer as expected. Please disconnect the device from the computer and connect it again. If this doesn\'t help, repeat the update or install a different version. // Die Firmware wurde vollständig geschrieben, aber das Bluetooth-Modul antwortet nicht wie erwartet. Bitte trennen Sie das Gerät vom Computer und verbinden Sie es erneut. Falls das nicht hilft, wiederholen Sie die Aktualisierung oder installieren Sie eine andere Version.'),
                failed: installed !== version });
        } catch (error) {
            log.warn('update of the Bluetooth module failed', error);
            if (error.connectionLost) {
                await dialogUtil.alert(L.translate('The connection to the device was lost. Please connect again and repeat the update of the Bluetooth firmware. // Die Verbindung zum Gerät ist verloren gegangen. Bitte verbinden Sie es erneut und wiederholen Sie die Aktualisierung der Bluetooth-Firmware.'));
                MainView.instance.toConnectionScreen();
                return;
            }
            this.setState({ failed: true, message: moduleFirmware.getErrorText(error) + ' ' + L.translate('The update can be repeated at any time. // Die Aktualisierung kann jederzeit wiederholt werden.') });
        } finally {
            this.setState({ progress: null });
        }
        this.readVersion();
        this.props.onUpdate(); // other functions can be available now
    }

    renderProgress() {
        let progress = this.state.progress;
        if (progress === null) return '';
        let text = progress ? L.translate('Writing the firmware... {?}% // Firmware wird geschrieben... {?}%', progress) : L.translate('Preparing the Bluetooth module... // Das Bluetooth-Modul wird vorbereitet...');
        if (progress === 100) text = L.translate('Checking and starting the Bluetooth module... // Das Bluetooth-Modul wird überprüft und gestartet...');
        // covers the page: the device can't process anything else meanwhile
        return html`
            <div class="message-mask">
                <div class="message-dialog" role="alertdialog" aria-modal="true" aria-labelledby="moduleProgress" tabindex="-1">
                    <p id="moduleProgress">${text}</p>
                    <progress max="100" value="${progress || undefined}" style="width: 100%" aria-labelledby="moduleProgress"></progress>
                    <p>${L.translate('Please keep this page open and don\'t disconnect the device. // Bitte lassen Sie diese Seite geöffnet und trennen Sie das Gerät nicht.')}</p>
                </div>
            </div>`;
    }

    renderModal() {
        let state = this.state;
        let release = state.release;
        let busy = state.progress !== null;
        let close = () => this.setState({ showModal: false });
        return html`
            <div class="modal-mask text-modal">
                <div class="modal-wrapper">
                    <div class="modal-container" role="dialog" aria-modal="true" aria-labelledby="moduleUpdateHeader">
                        <div class="modal-header">
                            <h1 id="moduleUpdateHeader">${L.translate('Bluetooth firmware update // Aktualisierung der Bluetooth-Firmware')}</h1>
                            <a class="close-button" href="javascript:void(0);" onclick="${close}" title="${L.translate('Close // Schließen')}">X</a>
                        </div>
                        <div class="modal-body container-fluid p-0">
                            <div>${L.translate('Installed version: // Installierte Version:')} ${this.getVersionText()}</div>
                            <div>${L.translate('Available version: // Verfügbare Version:')} ${this.renderRelease()}</div>
                            <div class="button-row mt-3">
                                <button id="updateModule" disabled="${!release || busy}" onclick="${() => this.download()}">
                                    <${FaIcon} icon="fas download"/>
                                    ${release ? L.translate('Download and install version {?} // Version {?} herunterladen und installieren', release.version) : L.translate('Download and install // Herunterladen und installieren')}
                                </button>
                                <button disabled="${busy}" onclick="${() => document.querySelector('#moduleFile').click()}">
                                    <${FaIcon} icon="fas file"/>
                                    ${L.translate('Choose a local file (.fm3) // Lokale Datei auswählen (.fm3)')}
                                </button>
                                <input id="moduleFile" class="d-none" type="file" accept=".fm3,.bin" onchange="${event => this.openFile(event)}"/>
                            </div>
                            <div class="mt-3" role="${state.failed ? 'alert' : 'status'}">${state.message}</div>
                        </div>
                        <div class="modal-footer mt-3">
                            <button class="button-primary" onclick="${close}">
                                <${FaIcon} icon="fas times" invert="true"/>
                                ${L.translate('Close // Schließen')}
                            </button>
                        </div>
                    </div>
                </div>
            </div>`;
    }

    getVersionText() {
        let version = this.state.version;
        return version === null ? '...' : version || L.translate('no answer // keine Antwort');
    }

    renderRelease() {
        let release = this.state.release;
        return release ? html`<a rel="noreferrer" href="${release.infoUrl}" target="_blank">${release.version}</a>` : L.translate('(unknown) // (unbekannt)');
    }

    render(props, state) {
        return html`
            ${props.renderRow('', L.translate('Installed Bluetooth firmware version ({?}): // Installierte Bluetooth-Firmware Version ({?}):', this.getVersionText()), html`
                <button id="showModuleUpdate" aria-label="${L.translate('Update Bluetooth firmware // Bluetooth-Firmware aktualisieren')}" onclick="${() => this.setState({ showModal: true, message: '', failed: false })}">
                    ${L.translate('Update // Aktualisieren')}
                </button>`, HELP)}
            ${state.showModal ? this.renderModal() : ''}
            ${this.renderProgress()}`;
    }
}

export { ModuleUpdate };
