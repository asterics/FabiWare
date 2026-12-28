import { h, Component, render } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js'
import { ATDevice } from "../../communication/ATDevice.js";
import { FaIcon } from "../components/FaIcon.js";
import { ActionButton } from "../components/ActionButton.js";
import { TextModal } from "../modals/TextModal.js";
import { secretsUtil } from "../../util/secretsUtil.js";

const html = htm.bind(h);
class TabSlots extends Component {

    constructor() {
        super();

        TabSlots.instance = this;
        this.state = {
            newSlotName: '',
            renamedSlot: null, // name of the slot which is currently renamed
            renamedSlotName: '',
            error: '',
            message: '', // for screenreaders
            slots: ATDevice.getSlots(),
            uploadedSlots: [],
            uploadProgress: 0,
            selectedUploadSlots: [],
            demoSettingSlots: [],
            demoSettingSelected: {},
            demoSettingSelectedText: {},
            demoSettings: [],
            showDemoDescription: false,
            selectedFileValid: undefined,
            showWaitingPopup: false, 
            voiceMessage: '',
            voiceKey: undefined, // API key for text-to-speech, empty if there is none
            voiceLanguage: 'en-US',
            voiceGender: 'male'
        }

        secretsUtil.get('RESPONSIVEVOICE_KEY').then(key => this.setState({ voiceKey: key }));

        let url;
        url = `https://api.github.com/repos/asterics/${C.CURRENT_DEVICE}/contents/Settings`;  // URL to get the settings from the GitHub repository. TBD: update for unified GUI version

        L.HTTPRequest(url, 'GET', 'json').then(result => {
            this.setState({
                demoSettings: result
            })
        })
    }

    /** shows the result of a function which changed the list of slots */
    showResult(error, state) {
        this.setState(Object.assign({
            slots: ATDevice.getSlots(),
            error: error,
            message: ''
        }, error ? {} : state));
    }

    async createSlot() {
        let error = await ATDevice.createSlot(this.state.newSlotName);
        this.showResult(error, { newSlotName: '' });
    }

    async deleteSlot(slot) {
        let confirmMessage = L.translate('Do you really want to delete the slot "{?}"? // Möchten Sie den Slot "{?}" wirklich löschen?', slot);
        if (!window.confirm(confirmMessage)) {
            return;
        }
        this.showResult(await ATDevice.deleteSlot(slot));
    };

    async moveSlot(slot, offset) {
        let error = await ATDevice.moveSlot(slot, offset);
        let position = ATDevice.getSlots().indexOf(slot) + 1;
        this.showResult(error, { message: L.translate('Slot "{?}" is now at position {?}. // Slot "{?}" ist jetzt an Position {?}.', slot, position) });
        setTimeout(() => { // keep the focus at the moved slot in order to be able to move it several times
            let buttons = [offset < 0 ? 'moveUp' : 'moveDown', offset < 0 ? 'moveDown' : 'moveUp'].map(id => document.getElementById(id + slot));
            let button = buttons.filter(b => b && !b.disabled)[0];
            if (button) button.focus();
        });
    }

    startRenaming(slot) {
        this.setState({ renamedSlot: slot, renamedSlotName: slot, error: '', message: '' });
        setTimeout(() => {
            let input = document.getElementById('renameInput');
            if (input) input.select();
        });
    }

    async finishRenaming(event) {
        event.preventDefault();
        let slot = this.state.renamedSlot;
        let name = this.state.renamedSlotName.trim();
        let error = ATDevice.checkSlotName(name, slot) || await ATDevice.renameSlot(slot, name);
        this.showResult(error);
        if (!error) this.stopRenaming(name);
    }

    stopRenaming(slot) {
        this.setState({ renamedSlot: null, error: '' });
        setTimeout(() => {
            let button = document.getElementById('rename' + slot);
            if (button) button.focus();
        });
    }

    fileUploadChanged(target) {
        let thiz = this;
        if (!target.files[0]) {
            return thiz.setState({
                uploadedSlots: [],
                selectedUploadSlots: [],
                selectedFile: ''
            })
        }
        let reader = new FileReader();
        reader.readAsText(target.files[0]);
        reader.onloadend = function (e) {
            let parsedSlots = ATDevice.parseConfig(e.target.result);
            let validConfig = parsedSlots.length > 0;
            validConfig = validConfig && Object.keys(parsedSlots[0].config).length > Object.keys(C.DEFAULT_TIMES).length;
            let usedNames = ATDevice.getSlots();
            parsedSlots.forEach(slot => { //prevent duplicated names
                slot.dedupedName = ATDevice.getFreeSlotName(slot.name, usedNames);
                usedNames.push(slot.dedupedName);
            })
            thiz.setState({
                uploadedSlots: parsedSlots,
                selectedFile: target.files[0].name,
                selectedFileValid: validConfig
            })
        };
    }

    async uploadSlots() {
        let slots = this.state.selectedUploadSlots.slice(0, C.MAX_NUMBER_SLOTS - this.state.slots.length);
        this.setState({
            uploading: true
        })
        let error = await ATDevice.uploadSlots(slots.map(slot => Object.assign({}, slot, { name: slot.dedupedName })), (progress) => {
            this.setState({ uploadProgress: progress })
        });
        this.showResult(error);
        this.resetUploadFile();
    };

    /** deletes all slots of the device and uploads new ones */
    async replaceAllSlots(slots) {
        ATDevice.deleteAllSlots();
        let error = await ATDevice.uploadSlots(slots.slice(0, C.MAX_NUMBER_SLOTS), (progress) => {
            this.setState({ uploadProgress: progress })
        });
        if (slots.length > C.MAX_NUMBER_SLOTS && !error) {
            error = L.translate('Only the first {?} slots were uploaded. // Es wurden nur die ersten {?} Slots hochgeladen.', C.MAX_NUMBER_SLOTS);
        }
        this.showResult(error);
    }

    async uploadAllSlots() {
        let confirmMsg = L.translate('Do you want to upload and replace all slots from file "{?}"? This will delete all existing slots on the device. // Möchten Sie alle Slots aus der Datei "{?}" hochladen und ersetzen? Dadurch werden alle bestehenden Slots gelöscht.', this.state.selectedFile);
        if (!confirm(confirmMsg)) {
            return;
        }
        await this.replaceAllSlots(this.state.uploadedSlots);
        this.resetUploadFile();
    }

    resetUploadFile() {
        this.setState({
            slots: ATDevice.getSlots(),
            selectedUploadSlots: [],
            uploadedSlots: [],
            uploading: false,
            selectedFile: '',
            selectedFileValid: undefined,
            showAdvancedUpload: false
        });
        L('#fileInputSlotUpload').value = null;
    }

    downloadSlot(slot) {
        let datestr = new Date().toISOString().substr(0, 10);
        L.downloadasTextFile(`${C.CURRENT_DEVICE}-slot-${slot}-${datestr}.set`, ATDevice.getSlotConfigText(slot));
    };

    downloadAllSlots() {
        let configstr = "";
        ATDevice.getSlots().forEach(function (item) {
            configstr = configstr + ATDevice.getSlotConfigText(item) + "\n";
        });
        let d = new Date();
        let datestr = new Date().toISOString().substr(0, 10);
        L.downloadasTextFile(`${C.CURRENT_DEVICE}-config-${datestr}.set`, configstr);
    };


    // Function to convert PCM data to WAV format (22050Hz, mono, 16-bit)
    convertToWav(audioBuffer) {
        const numChannels = 1; // Mono
        const sampleRate = 22050;
        const bitsPerSample = 16;
        const format = 1; // PCM

        const numFrames = audioBuffer.length;
        const buffer = new ArrayBuffer(44 + numFrames * 2);
        const view = new DataView(buffer);

        // WAV Header
        const writeString = (offset, str) => {
            for (let i = 0; i < str.length; i++) {
                view.setUint8(offset + i, str.charCodeAt(i));
            }
        };

        writeString(0, "RIFF");
        view.setUint32(4, 36 + numFrames * 2, true);
        writeString(8, "WAVE");
        writeString(12, "fmt ");
        view.setUint32(16, 16, true);
        view.setUint16(20, format, true);
        view.setUint16(22, numChannels, true);
        view.setUint32(24, sampleRate, true);
        view.setUint32(28, sampleRate * numChannels * (bitsPerSample / 8), true);
        view.setUint16(32, numChannels * (bitsPerSample / 8), true);
        view.setUint16(34, bitsPerSample, true);
        writeString(36, "data");
        view.setUint32(40, numFrames * 2, true);

        // Write PCM data
        const pcmData = audioBuffer.getChannelData(0);
        let offset = 44;
        for (let i = 0; i < numFrames; i++) {
            const sample = Math.max(-1, Math.min(1, pcmData[i]));
            view.setInt16(offset, sample * 0x7FFF, true);
            offset += 2;
        }

        return new Uint8Array(buffer);
    }


    async createVoiceMessage() {
        let message = this.state.voiceMessage.replaceAll(' ','-');

        // TBD: find out why encoding of special characters doesn't work (http error 400)
        message = message.replaceAll('ä','ae'); message = message.replaceAll('Ä','Ae');
        message = message.replaceAll('ö','oe'); message = message.replaceAll('Ö','Oe');
        message = message.replaceAll('ü','ue'); message = message.replaceAll('Ü','Ue');
        message = message.replaceAll('ß','ss');
        
        const lang = this.state.voiceLanguage;
        const gender = this.state.voiceGender;
        console.log(`Generate Voice Message: ${message}, Voice: ${lang},${gender}`);

        const apiUrl = `https://texttospeech.responsivevoice.org/v1/text:synthesize?lang=${lang}&engine=g1&name=&pitch=0.5&rate=0.5&volume=1&key=${encodeURIComponent(this.state.voiceKey)}&gender=${gender}&text=${message}`;


        try {
            // Show the waiting popup  
            this.setState({ showWaitingPopup: true });

            // Fetch the MP3 file
            console.log("Fetching Audio ...");
            const response = await fetch(apiUrl);
            if (!response.ok) throw new Error(`HTTP error! status: ${response.status}`);
            const mp3ArrayBuffer = await response.arrayBuffer();

            // Decode MP3 to PCM using Web Audio API
            const audioContext = new (window.AudioContext || window.webkitAudioContext)({ sampleRate: 22050 });
            const audioBuffer = await audioContext.decodeAudioData(mp3ArrayBuffer);

            // Convert PCM buffer to WAV format
            const wavBuffer = this.convertToWav(audioBuffer);
            
            // Send WAV data over Web Serial API
            await  ATDevice.sendAudio(wavBuffer);

            // Play the WAV buffer
            this.playWavBuffer(wavBuffer);


        } catch (error) {
            console.error("Error processing audio:", error);
        } finally {
            // Hide the waiting popup
            this.setState({ showWaitingPopup: false });
        }
    }

    playWavBuffer(wavBuffer) {
        const audioContext = new (window.AudioContext || window.webkitAudioContext)();
        const wavArrayBuffer = wavBuffer.buffer; // Convert Uint8Array to ArrayBuffer
    
        // Decode the WAV buffer and play it
        audioContext.decodeAudioData(wavArrayBuffer, (decodedData) => {
            const source = audioContext.createBufferSource();
            source.buffer = decodedData;
            source.connect(audioContext.destination);
            source.start(0);
        }, (error) => {
            console.error("Error decoding WAV buffer:", error);
        });
    }

    uploadCheckboxChanged(slot, selected) {
        let currentList = this.state.selectedUploadSlots;
        if (selected) {
            currentList.push(slot);
        } else {
            currentList = currentList.filter(elem => elem !== slot);
        }
        this.setState({
            selectedUploadSlots: [...new Set(currentList)]
        });
    }

    async colorChanged(slot, event) {
        let colorValue = event.target.value.replace('#', '0x');
        await ATDevice.setConfigForSlot(C.AT_CMD_SET_COLOR, colorValue, slot, 500);
        this.forceUpdate();
    }

    demoSettingChanged(settingSha) {
        let setting = this.state.demoSettings.filter(s => s.sha === settingSha)[0]; // [0], meaning that the first element that fits that description will be chosen.
        let settingText = this.state.demoSettings.filter(s => L.equalIgnoreCase(setting.name.replace('.set', ''), s.name.replace('.md', '')))[0]; // equalIgnoreCase = Compares two strings in which the cases (lower case, upper case) are ignored. '' is here, so that only the extact part of the word, that is being searched for is being looked for.
        L.HTTPRequest(setting.download_url, 'GET', 'text').then(result => {
            let parsedSlots = ATDevice.parseConfig(result);
            this.setState({
                demoSettingSlots: parsedSlots,
                demoSettingSelected: setting,
                demoSettingSelectedText: settingText || {}
            });
        });
    }

    async applyDemoSettings() {
        let confirmMsg = L.translate('Do you want to apply demo setting "{?}"? This will delete all existing slots on the device. // Möchten Sie die Voreinstellung "{?}" anwenden? Dadurch werden alle bestehenden Slots gelöscht.', this.state.demoSettingSelected.name);
        if (!confirm(confirmMsg)) {
            return;
        }
        await this.replaceAllSlots(this.state.demoSettingSlots);
    }

    async toggleConnectionMode(slot) {
        let currentMode = ATDevice.getConfig(C.AT_CMD_DEVICE_MODE, slot);
        let newMode = currentMode === C.DEVICE_MODE_USB ? C.DEVICE_MODE_BT : C.DEVICE_MODE_USB;
        await ATDevice.setConfigForSlot(C.AT_CMD_DEVICE_MODE, newMode, slot);
        this.forceUpdate();
        window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
    }

    renderEditButtons(slot, index, disabled) {
        let button = (id, icon, title, fn, isDisabled) => html`
            <button id="${id + slot}" onclick="${fn}" disabled="${disabled || isDisabled}" class="p-1 p-md-0 mx-2 mb-0" title="${disabled ? this.getDeactivatedText() : title}">
                <${FaIcon} icon="${icon}"/>
            </button>`;
        return html`
            ${button('moveUp', 'fas arrow-up', L.translate('Move slot "{?}" up // Slot "{?}" nach oben verschieben', slot), () => this.moveSlot(slot, -1), index === 0)}
            ${button('moveDown', 'fas arrow-down', L.translate('Move slot "{?}" down // Slot "{?}" nach unten verschieben', slot), () => this.moveSlot(slot, 1), index === this.state.slots.length - 1)}
            ${button('rename', 'fas pencil-alt', L.translate('Rename slot "{?}" // Slot "{?}" umbenennen', slot), () => this.startRenaming(slot))}`;
    }

    renderRenameForm(slot) {
        return html`
            <form class="d-flex align-items-center mb-0" style="flex: 1; min-width: 0" onsubmit="${(event) => this.finishRenaming(event)}" onkeydown="${(event) => { if (event.key === 'Escape') this.stopRenaming(slot); }}">
                <input id="renameInput" class="mb-0 px-1" style="min-width: 0; width: 0; flex: 1; height: 2.4em" type="text" autocomplete="off" maxlength="${C.MAX_LENGTH_SLOTNAME}" value="${this.state.renamedSlotName}"
                    aria-label="${L.translate('New name for slot "{?}" // Neuer Name für Slot "{?}"', slot)}" oninput="${(event) => this.setState({ renamedSlotName: event.target.value })}"/>
                <button type="submit" class="p-1 p-md-0 ml-1 mb-0" title="${L.translate('Save name // Namen speichern')}"><${FaIcon} icon="fas check"/></button>
                <button type="button" class="p-1 p-md-0 ml-1 mb-0" onclick="${() => this.stopRenaming(slot)}" title="${L.translate('Cancel // Abbrechen')}"><${FaIcon} icon="fas times"/></button>
            </form>`;
    }

    getDeactivatedText() {
        return L.translate('Deactivated in Slot-Test-Modus // Deaktiviert im Slot-Test-Modus');
    }

    render() {
        let state = this.state;
        let slots = state.slots;
        let maxSlotsReached = this.state.slots.length >= C.MAX_NUMBER_SLOTS;
        let isSlotTestMode = ATDevice.isSlotTestMode();
        let audioAvailable = C.CURRENT_DEVICE === 'FABI' ? true : false;  // TBD: dynamically read this property from device!

        return html`
            <h2>${L.translate('Slot configuration // Slot-Konfiguration')}</h2>
            <div class="container-fluid px-0 tab-slots">
                ${this.state.showWaitingPopup ? html`
                <div class="popup-overlay">
                    <div class="popup-content">
                        <div class="spinner"></div>
                        <p>${L.translate('Sending audio... Please wait. // Audio wird gesendet... Bitte warten.')}</p>
                    </div>
                </div>
                ` : ''}
            
                <h3>${L.translate('Current slots // Aktuelle slots')}</h3>
                <div class="row table d-none d-md-block">
                    <div class="col-sm-12 col-lg-10">
                        <div class="row d-flex align-items-center" style="font-style: italic">
                            <div class="col-3">
                                Name
                            </div>
                            <div class="col-2">
                                ${L.translate('Color // Farbe')}
                            </div>
                            <div class="col-2">
                                ${L.translate('Connection // Verbindung')}
                            </div>
                            <div class="col-5">
                                ${L.translate('Actions // Aktionen')}
                            </div>
                        </div>
                    </div>
                </div>
                <div class="row mb-2 table">
                    <ol class="col-md-12 col-lg-10">
                        ${slots.map((slot, index) => html`
                            <li key="${slot}" class="p-2" style="${ATDevice.getCurrentSlot() === slot ? 'background-color: #cdf8d0' : index % 2 === 0 ? 'background-color: whitesmoke' : ''}; border: 1px solid lightgray;">
                                <div class="row d-flex align-items-center">
                                    <div class="col-12 col-md-3 d-flex mb-4 mb-md-0">
                                        <span class="d-md-none col-5 col-sm-4 font-weight-bold">${L.translate('Slot: // Slot:')}</span>
                                        <span class="sr-only">${L.translate('Slot: // Slot:')}</span>
                                        ${state.renamedSlot === slot ? this.renderRenameForm(slot) : html`
                                        <span style="${slot === ATDevice.getCurrentSlot() ? 'font-weight: bold' : ''}">
                                            <span style="font-weight: normal">${index + 1}. </span>
                                            <a class="${slot !== ATDevice.getCurrentSlot() ? '' : 'd-none'}" href="javascript:" onclick="${() => { ATDevice.setSlot(slot) }}" title="${L.translate('Activate slot "{?}" // Slot "{?}" aktivieren', slot)}">${slot}</a>
                                            <span class="${slot === ATDevice.getCurrentSlot() ? '' : 'd-none'}">${slot}</span><span> </span>
                                            <em style="font-weight: normal" class="${slot === ATDevice.getCurrentSlot() ? '' : 'd-none'}">${L.translate('(active) // (aktiv)')}</em>
                                        </span>`}
                                    </div>
                                    <div class="col-12 col-md-2 mb-2 mb-md-0 d-flex">
                                        <span class="d-md-none col-5 col-sm-4">${L.translate('Color: // Farbe:')}</span>
                                        <input id="colorinput${slot}" class="p-0 mb-0" type="color" oninput="${(event) => this.colorChanged(slot, event)}" value="${ATDevice.getConfig(C.AT_CMD_SET_COLOR, slot).replace('0x', '#')}"/>
                                    </div>
                                    <div class="col-12 col-md-2 d-flex mb-2 mb-md-0">
                                        <span class="d-md-none col-5 col-sm-4">${L.translate('Connection: // Verbindung:')}</span>
                                        <div>
                                            <button onclick="${() => this.toggleConnectionMode(slot)}" class="p-1 p-md-0 mr-2 mb-0" title="${L.translate('Change connection mode // Verbindungsmodus ändern')}">
                                                ${html`<${FaIcon} icon="fas arrows-alt-h"/>`}
                                                <span class="d-none d-md-inline">${L.translate('')}</span>
                                            </button>
                                            <span class="${ATDevice.getConfig(C.AT_CMD_DEVICE_MODE, slot) === C.DEVICE_MODE_USB ? 'd-inline-flex' : 'd-none'}">USB</span>
                                            <span class="${[C.DEVICE_MODE_BT, C.DEVICE_MODE_USB_BT].includes(ATDevice.getConfig(C.AT_CMD_DEVICE_MODE, slot)) ? 'd-inline-flex' : 'd-none'}" title="${L.translate('Slot uses Bluetooth // Slot verwendet Bluetooth')}">
                                                BT <img class="mx-2" width="15" src="img/bt.svg"/>
                                            </span>
                                        </div>
                                    </div>
                                    <div class="col-12 col-md-5 d-flex mb-2 mb-md-0">
                                        <span class="d-md-none col-5 col-sm-4">${L.translate('Actions: // Aktionen:')}</span>
                                        <div>
                                            ${ATDevice.canEditSlotList() ? this.renderEditButtons(slot, index, isSlotTestMode) : ''}
                                            <button onclick="${() => this.deleteSlot(slot)}" disabled="${isSlotTestMode}" class="p-1 p-md-0 mx-2 mb-0" title="${isSlotTestMode ? this.getDeactivatedText() : L.translate('Delete slot // Slot löschen')}">
                                                ${html`<${FaIcon} icon="fas trash-alt"/>`}
                                            </button>
                                            <button onclick="${() => this.downloadSlot(slot)}" class="p-1 p-md-0 mx-2 mb-0" title="${L.translate('Download slot // Slot herunterladen')}">
                                                ${html`<${FaIcon} icon="fas download"/>`}
                                            </button>
                                        </div>
                                    </div>
                                 </div>
                            </li>`)}
                    </ol>
                </div>
                <div role="alert">${state.error ? html`<${FaIcon} icon="fas exclamation-triangle"/>${state.error}` : ''}</div>
                <div role="status" class="sr-only">${state.message}</div>
            
                <div class="row mt-4">
                    <div class="col-12">
                        <label for="newSlotLabel">${L.translate('Create new slot // Neuen Slot anlegen')}</label>
                    </div>
                </div>
                
                <div class="row">
                    <div class="col-sm-6 col-lg-5">
                        <input disabled="${maxSlotsReached}" id="newSlotLabel" class="col-12" value="${state.newSlotName}" oninput="${(event) => this.setState({ newSlotName: event.target.value })}" type="text" 
                               placeholder="${!maxSlotsReached ? L.translate('insert name for new slot // Namen für neuen Slot eingeben') : L.translate('Storage full, no space for more slots. // Speicher voll, kein Platz für weitere Slots.')}" maxlength="${C.MAX_LENGTH_SLOTNAME}"/>
                    </div>
                    <div class="col-sm-6 col-lg-5">
                        <button disabled="${!!ATDevice.checkSlotName(state.newSlotName) || maxSlotsReached}" onclick="${() => this.createSlot()}">
                            ${html`<${FaIcon} icon="fas plus-circle"/>`}
                            <span>${L.translate('Create Slot // Slot anlegen')}</span>
                        </button>
                    </div>
                </div>

                <div class=${`row mt-4${ATDevice.hasFeature('audio') ? '' : ' d-none'}`}>
                    <div class="col-12">
                        <label for="newSlotLabel">${L.translate('Create voice message for active slot // Sprachausgabe für aktuellen Slot erzeugen')}</label>
                    </div>
                </div>
                
                <div class=${`row mt-4${ATDevice.hasFeature('audio') ? '' : ' d-none'}`}>
                    <div class="col-sm-3 col-lg-3">
                        <input disabled="${!audioAvailable}" id="voiceMessage" class="col-12" oninput="${(event) => this.setState({voiceMessage: event.target.value })}" type="text" autocomplete="off"
                               placeholder="${audioAvailable ? L.translate('Enter message // Nachricht eingeben') : L.translate('Audio output not supported // Audioausgabe nicht unterstützt')}" maxlength="${C.MAX_LENGTH_VOICEMESSAGE}"/>
                    </div>
                    <div class="col-sm-2 col-lg-2">
                        <select class="form-control" style="width: 100%;" value="${state.voiceLanguage}" onchange="${(event) => this.setState({voiceLanguage: event.target.value })}">
                                <option value="en-US">${L.translate('English // Englisch')}</option>
                                <option value="de-DE">${L.translate('German // Deutsch')}</option>
                        </select>
                    </div>
                   <div class="col-sm-2 col-lg-2">
                        <select class="form-control" style="width: 100%;" value="${state.voiceGender}" onchange="${(event) => this.setState({voiceGender: event.target.value })}">
                            <option value="male">${L.translate('Male // Männlich')}</option>
                            <option value="female">${L.translate('Female // Weiblich')}</option>
                        </select>
                    </div>
                    <div class="col-sm-3 col-lg-3">
                        <button disabled="${!state.voiceMessage || !audioAvailable || !state.voiceKey}" onclick="${() => this.createVoiceMessage()}">
                            ${html`<${FaIcon} icon="fas plus-circle"/>`}
                            <span>${L.translate('Generate // Erzeugen ')}</span>
                        </button>
                    </div>

                    <!-- TBD: Add Button to delete current Voice Message! -->

                </div>
                <div class="${ATDevice.hasFeature('audio') && state.voiceKey === '' ? '' : 'd-none'}">
                    <${FaIcon} icon="fas info-circle"/>
                    <span>${L.translate('An API key is needed for generating voice messages, see the instructions in the file "webgui/secrets.template.txt". // Für das Erzeugen von Sprachausgaben wird ein API-Schlüssel benötigt, siehe Anleitung in der Datei "webgui/secrets.template.txt".')}</span>
                </div>

                <h2 class="mt-5">${L.translate('Upload slots to device // Slots auf Gerät hochladen')}</h2>
                <h3 class="mt-3">${L.translate('Upload slots from file // Slots aus Datei hochladen')}</h3>
                <div class="row mt-4">
                    <div class="col-sm-6 col-lg-5">
                        <label for="fileInputSlotUpload" class="button ${isSlotTestMode ? 'disabled' : ''}" title="${isSlotTestMode ? this.getDeactivatedText() : ''}">${html`<${FaIcon} icon="fas file"/>`} ${L.translate('Select file // Datei auswählen')}</label>
                        <input class="sr-only" disabled="${isSlotTestMode}" type=file id="fileInputSlotUpload" accept=".set" onchange="${(event) => this.fileUploadChanged(event.target)}"/>
                    </div>
                    <div class="col-sm-6 col-lg-5">
                        <span>${L.translate('Selected file: // Gewählte Datei:')}</span> <span>${this.state.selectedFile || L.translate('(none) // (keine)')}</span><br/>
                        <span class="${this.state.selectedFile ? '' : 'd-none'}">${this.state.uploadedSlots.length} Slots: ${JSON.stringify(this.state.uploadedSlots.map(slot => slot.name)).replaceAll(',', ', ')}</span>
                    </div>
                    <div class="col-sm-6 col-lg-5 ${state.selectedFile && !state.selectedFileValid ? '' : 'd-none'}">
                        <span style="color: darkred">${L.translate('Selected file does not contain valid config for {?}! // Gewählte Datei beinhaltet keine gültige Konfiguration für {?}!', C.CURRENT_DEVICE)}</span>
                    </div>
                </div>
                <div class="row mt-3 ${!state.selectedFileValid ? 'd-none' : ''}">
                    <div class="col-sm-6 col-lg-5">
                        ${html`<${ActionButton} onclick="${() => this.uploadAllSlots()}"
                                            label="Upload and replace all Slots // Alle Slots hochladen und ersetzen"
                                            disabled="${state.uploadedSlots.length === 0}"
                                            progressLabel="${L.translate('Uploading slots {?}% ... // Slots hochladen {?}% ...', state.uploadProgress)}" faIcon="fas upload"/>`}
                    </div>
                </div>
                <div class="row mt-3 ${!state.selectedFileValid || maxSlotsReached ? 'd-none' : ''}">
                    <div class="col-12">
                        <a href="javascript:;" onclick="${() => { this.setState({ showAdvancedUpload: !state.showAdvancedUpload }) }}">
                            <span class="${!state.showAdvancedUpload ? '' : 'd-none'}">${L.translate("Show advanced options to upload single slots // Zeige erweiterte Optionen zum Hochladen einzelner Slots")}</span>
                            <span class="${state.showAdvancedUpload ? '' : 'd-none'}">${L.translate("Hide advanced options to upload single slots // Verstecke erweiterte Optionen zum Hochladen einzelner Slots")}</span>
                        </a>
                    </div>
                </div>
                
                <div class="mt-3 ${!state.selectedFileValid || !state.showAdvancedUpload ? 'd-none' : ''}">
                    <div class="row">
                        <fieldset class="mt-3 col-12">
                            <legend>${L.translate('Choose slots to upload // Wähle Slots zum Hochladen')}</legend>
                            ${state.uploadedSlots.map(slot => {
                                let disabled = !state.selectedUploadSlots.includes(slot) && state.selectedUploadSlots.length + state.slots.length >= C.MAX_NUMBER_SLOTS;
                                return html`
                                    <div>
                                        <input disabled="${disabled}" id="${slot.dedupedName + 'checkbox'}"
                                               type="checkbox" class="mr-2"
                                               onchange="${(event) => this.uploadCheckboxChanged(slot, event.target.checked)}"/>
                                        <label for="${slot.dedupedName + 'checkbox'}">${'Slot "' + slot.dedupedName + '"'}</label>
                                    </div>`
                            })}
                        </fieldset>
                    </div>
                    <div class="row mb-5 ${state.selectedUploadSlots.length + state.slots.length >= C.MAX_NUMBER_SLOTS ? '' : 'd-none'}">
                        <div class="col-12">
                            ${html`<${FaIcon} icon="fas exclamation-triangle"/>`}
                            <span>${L.translate("Maximum number of slots reached! // Maximale Anzahl an Slots erreicht!")}</span>
                        </div>
                    </div>
                    <div class="row">
                        <div class="col-sm-6 col-lg-5">
                            <button disabled="${state.selectedUploadSlots.length === 0 || state.uploading}" onclick="${() => this.uploadSlots()}">
                                ${html`<${FaIcon} icon="fas upload"/>`}
                                ${state.uploading ? L.translate('Uploading slot(s) {?}% ... // Slot(s) hochladen {?}% ...', state.uploadProgress) : L.translate('Upload selected Slot(s) // Gewählte Slot(s) hochladen')}
                            </button>
                        </div>
                    </div>
                </div>
                
                <div class="${state.demoSettings.length > 0 ? '' : 'd-none'}">
                    <h3 class="mt-5">${L.translate('Upload demo settings // Demo-Einstellungen hochladen')}</h3>
                    <div class="row mt-4">
                        <div class="col-12">
                            <label for="selectDemoSettings">${L.translate('Select settings // Wähle Demo-Einstellung')}</label>
                        </div>
                    </div>
                    <div class="row">
                        <div class="col-sm-6 col-lg-5">
                            <select id="selectDemoSettings" class="col-12" required onchange="${(event) => this.demoSettingChanged(event.target.value)}">
                                <option value="" disabled selected hidden>${L.translate('(select setting preset) // (Demo-Einstellung auswählen)')}</option>
                                ${state.demoSettings.filter(s => s.name.indexOf('.set') > -1).map(setting => html`<option value="${setting.sha}">${setting.name}</option>`)}
                            </select>
                        </div>
                        <div class="col-sm-6 col-lg-5 mb-4 ${state.demoSettingSlots.length > 0 ? '' : 'd-none'}">
                            <span>${state.demoSettingSlots.length} Slots: </span>
                            <ol class="d-inline">
                                ${state.demoSettingSlots.map((slot, index) => html`
                                <li class="d-inline">
                                    <span>${slot.name}</span>
                                    <span class="${index < state.demoSettingSlots.length - 1 ? '' : 'd-none'}">, </span>
                                </li>
                            `)}
                            </ol>
                        </div>
                    </div>
                    <div class="row ${state.demoSettingSelectedText.name ? '' : 'd-none'}">
                        <div class="col mb-4">
                            <a href="javascript:;" onclick="${() => this.setState({ showDemoDescription: true })}">${L.translate('Show description for "{?}" // Zeige Beschreibung für "{?}"', state.demoSettingSelected.name)}</a>
                            <div class="${state.showDemoDescription ? '' : 'd-none'}">
                                ${html`<${TextModal} close="${() => this.setState({ showDemoDescription: false })}" header="${L.translate('Details for "{?}" // Details für "{?}"', state.demoSettingSelected.name)}" textUrl="${state.demoSettingSelectedText.download_url}"/>`}
                            </div>
                        </div>
                    </div>
                    <div class="row">
                        <div class="col-sm-6 col-lg-5">
                            ${html`<${ActionButton} onclick="${() => this.applyDemoSettings()}"
                                            label="Apply settings preset // Demo-Einstellungen anwenden"
                                            title="${isSlotTestMode ? this.getDeactivatedText() : ''}"
                                            disabled="${state.demoSettingSlots.length === 0 || isSlotTestMode}"
                                            progressLabel="${L.translate('Uploading slots {?}% ... // Slots hochladen {?}% ...', state.uploadProgress)}" faIcon="fas upload"/>`}
                        </div>
                    </div>
                </div>

                <h2 class="mt-5">${L.translate('Create backup // Sicherung erstellen')}</h2>
                <div class="row mt-4">
                    <div class="col-sm-6 col-lg-5">
                        <button onclick="${() => this.downloadAllSlots()}">
                            ${html`<${FaIcon} icon="fas download"/>`}
                            ${L.translate('Download all slots // Alle Slots herunterladen')}
                        </button>
                    </div>
                </div>
            </div>
            ${TabSlots.style}`;
    }
}

TabSlots.style = html`<style>
    .small-button {
        display: inline-block;
        padding: 0 5px;
        line-height: unset;
        width: 100%;
        text-transform: none;
        margin: 0 !important;
    }
    
    .tab-slots .table button {
        width: unset;
    }

   .popup-overlay {
        position: fixed;
        top: 0;
        left: 0;
        width: 100%;
        height: 100%;
        background-color: rgba(0, 0, 0, 0.5);
        display: flex;
        justify-content: center;
        align-items: center;
        z-index: 1000;
    }

    .popup-content {
        background: white;
        padding: 20px;
        border-radius: 8px;
        text-align: center;
        box-shadow: 0 4px 8px rgba(0, 0, 0, 0.2);
    }

    .spinner {
        width: 40px;
        height: 40px;
        border: 4px solid rgba(0, 0, 0, 0.1);
        border-top: 4px solid #3498db;
        border-radius: 50%;
        animation: spin 1s linear infinite;
        margin: 0 auto 10px;
    }

    @keyframes spin {
        0% { transform: rotate(0deg); }
        100% { transform: rotate(360deg); }
    }

    ol {
       list-style-type: none; 
    }
</style>`;

TabSlots.slotChangeHandler = function () {
    if (TabSlots.instance) {
        TabSlots.instance.setState({ slots: ATDevice.getSlots() });
    }
};

export { TabSlots };