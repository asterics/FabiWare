import { h, Component, render } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js'
import { ATDevice } from "../../communication/ATDevice.js";
import { dialogUtil } from "../../util/dialogUtil.js";
import { FaIcon } from "../components/FaIcon.js";
import { ActionButton } from "../components/ActionButton.js";
import { HelpButton } from "../components/HelpButton.js";
import { TextModal } from "../modals/TextModal.js";
import { secretsUtil } from "../../util/secretsUtil.js";

const html = htm.bind(h);
const VOICE_KEY = 'RESPONSIVEVOICE_KEY';
class TabProfiles extends Component {

    constructor() {
        super();

        TabProfiles.instance = this;
        this.state = {
            newProfileName: '',
            renamedProfile: null, // name of the profile which is currently renamed
            renamedProfileName: '',
            error: '',
            message: '', // for screenreaders
            profiles: ATDevice.getProfiles(),
            uploadedProfiles: [],
            uploadProgress: 0,
            selectedUploadProfiles: [],
            demoSettingProfiles: [],
            demoSettingSelected: {},
            demoSettingSelectedText: {},
            demoSettings: [],
            showDemoDescription: false,
            selectedFileValid: undefined,
            showWaitingPopup: false, 
            voiceMessage: '',
            voiceKey: undefined, // API key for text-to-speech, empty if there is none
            voiceKeyInput: '',
            editVoiceKey: false,
            voiceError: '',
            voiceLanguage: 'en-US',
            voiceGender: 'male'
        }

        if (C.GUI_IS_ON_DEVICE) return; // no internet connection

        secretsUtil.get(VOICE_KEY).then(key => this.setState({ voiceKey: key }));

        let url;
        url = `https://api.github.com/repos/asterics/${C.CURRENT_DEVICE}/contents/Settings`;  // URL to get the settings from the GitHub repository. TBD: update for unified GUI version

        L.HTTPRequest(url, 'GET', 'json').then(result => {
            this.setState({
                demoSettings: result
            })
        })
    }

    /** shows the result of a function which changed the list of profiles */
    showResult(error, state) {
        this.setState(Object.assign({
            profiles: ATDevice.getProfiles(),
            error: error,
            message: ''
        }, error ? {} : state));
    }

    async createProfile() {
        let error = await ATDevice.createProfile(this.state.newProfileName);
        this.showResult(error, { newProfileName: '' });
    }

    async deleteProfile(profile) {
        let confirmMessage = L.translate('Do you really want to delete the profile "{?}"? // Möchten Sie das Profil "{?}" wirklich löschen?', profile);
        if (!await dialogUtil.confirm(confirmMessage)) {
            return;
        }
        this.showResult(await ATDevice.deleteProfile(profile));
    };

    async moveProfile(profile, offset) {
        let error = await ATDevice.moveProfile(profile, offset);
        let position = ATDevice.getProfiles().indexOf(profile) + 1;
        this.showResult(error, { message: L.translate('Profile "{?}" is now at position {?}. // Profil "{?}" ist jetzt an Position {?}.', profile, position) });
        setTimeout(() => { // keep the focus at the moved profile in order to be able to move it several times
            let buttons = [offset < 0 ? 'moveUp' : 'moveDown', offset < 0 ? 'moveDown' : 'moveUp'].map(id => document.getElementById(id + profile));
            let button = buttons.filter(b => b && !b.disabled)[0];
            if (button) button.focus();
        });
    }

    startRenaming(profile) {
        this.setState({ renamedProfile: profile, renamedProfileName: profile, error: '', message: '' });
        setTimeout(() => {
            let input = document.getElementById('renameInput');
            if (input) input.select();
        });
    }

    async finishRenaming(event) {
        event.preventDefault();
        let profile = this.state.renamedProfile;
        let name = this.state.renamedProfileName.trim();
        let error = ATDevice.checkProfileName(name, profile) || await ATDevice.renameProfile(profile, name);
        this.showResult(error);
        if (!error) this.stopRenaming(name);
    }

    stopRenaming(profile) {
        this.setState({ renamedProfile: null, error: '' });
        setTimeout(() => {
            let button = document.getElementById('rename' + profile);
            if (button) button.focus();
        });
    }

    fileUploadChanged(target) {
        let thiz = this;
        if (!target.files[0]) {
            return thiz.setState({
                uploadedProfiles: [],
                selectedUploadProfiles: [],
                selectedFile: ''
            })
        }
        let reader = new FileReader();
        reader.readAsText(target.files[0]);
        reader.onloadend = function (e) {
            let parsedProfiles = ATDevice.parseConfig(e.target.result);
            let validConfig = parsedProfiles.length > 0;
            validConfig = validConfig && Object.keys(parsedProfiles[0].config).length > Object.keys(C.DEFAULT_TIMES).length;
            let usedNames = ATDevice.getProfiles();
            parsedProfiles.forEach(profile => { //prevent duplicated names
                profile.dedupedName = ATDevice.getFreeProfileName(profile.name, usedNames);
                usedNames.push(profile.dedupedName);
            })
            thiz.setState({
                uploadedProfiles: parsedProfiles,
                selectedFile: target.files[0].name,
                selectedFileValid: validConfig
            })
        };
    }

    async uploadProfiles() {
        let profiles = this.state.selectedUploadProfiles.slice(0, C.MAX_NUMBER_PROFILES - this.state.profiles.length);
        this.setState({
            uploading: true
        })
        let error = await ATDevice.uploadProfiles(profiles.map(profile => Object.assign({}, profile, { name: profile.dedupedName })), (progress) => {
            this.setState({ uploadProgress: progress })
        });
        this.showResult(error);
        this.resetUploadFile();
    };

    /** deletes all profiles of the device and uploads new ones */
    async replaceAllProfiles(profiles) {
        ATDevice.deleteAllProfiles();
        let error = await ATDevice.uploadProfiles(profiles.slice(0, C.MAX_NUMBER_PROFILES), (progress) => {
            this.setState({ uploadProgress: progress })
        });
        if (profiles.length > C.MAX_NUMBER_PROFILES && !error) {
            error = L.translate('Only the first {?} profiles were uploaded. // Es wurden nur die ersten {?} Profile hochgeladen.', C.MAX_NUMBER_PROFILES);
        }
        this.showResult(error);
    }

    async uploadAllProfiles() {
        let confirmMsg = L.translate('Do you want to upload and replace all profiles from file "{?}"? This will delete all existing profiles on the device. // Möchten Sie alle Profile aus der Datei "{?}" hochladen und ersetzen? Dadurch werden alle bestehenden Profile gelöscht.', this.state.selectedFile);
        if (!await dialogUtil.confirm(confirmMsg)) {
            return;
        }
        await this.replaceAllProfiles(this.state.uploadedProfiles);
        this.resetUploadFile();
    }

    resetUploadFile() {
        this.setState({
            profiles: ATDevice.getProfiles(),
            selectedUploadProfiles: [],
            uploadedProfiles: [],
            uploading: false,
            selectedFile: '',
            selectedFileValid: undefined,
            showAdvancedUpload: false
        });
        L('#fileInputProfileUpload').value = null;
    }

    downloadProfile(profile) {
        let datestr = new Date().toISOString().substr(0, 10);
        L.downloadasTextFile(`${C.CURRENT_DEVICE}-profile-${profile}-${datestr}.set`, ATDevice.getProfileConfigText(profile));
    };

    downloadAllProfiles() {
        let configstr = "";
        ATDevice.getProfiles().forEach(function (item) {
            configstr = configstr + ATDevice.getProfileConfigText(item) + "\n";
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


    /** @param key an empty key removes the stored one */
    async saveVoiceKey(key) {
        key = key.trim();
        secretsUtil.set(VOICE_KEY, key);
        this.setState({ voiceKey: key || await secretsUtil.get(VOICE_KEY), voiceKeyInput: '', editVoiceKey: false, voiceError: '' });
    }

    renderVoiceKey() {
        let state = this.state;
        if (state.voiceKey === undefined) return ''; // not loaded yet
        let error = html`<div role="alert">${state.voiceError ? html`<${FaIcon} icon="fas exclamation-triangle"/>${state.voiceError}` : ''}</div>`;
        if (state.voiceKey && !state.editVoiceKey) {
            return html`${error}
                <a href="javascript:;" onclick="${() => this.setState({ editVoiceKey: true })}">${L.translate('Change API key for voice messages // API-Schlüssel für Sprachausgaben ändern')}</a>`;
        }
        return html`${error}
            <form class="mb-0" onsubmit="${(event) => { event.preventDefault(); this.saveVoiceKey(state.voiceKeyInput); }}">
                <label for="voiceKey">${L.translate('API key for voice messages // API-Schlüssel für Sprachausgaben')}</label>
                <div class="row">
                    <div class="col-sm-6 col-lg-5">
                        <input id="voiceKey" class="col-12" type="password" autocomplete="off" value="${state.voiceKeyInput}" aria-describedby="voiceKeyHint"
                            placeholder="${L.translate('Enter API key // API-Schlüssel eingeben')}" oninput="${(event) => this.setState({ voiceKeyInput: event.target.value })}"/>
                    </div>
                    <div class="col-sm-6 col-lg-5">
                        <button type="submit" disabled="${!state.voiceKeyInput.trim()}"><${FaIcon} icon="fas check"/><span>${L.translate('Save API key // API-Schlüssel speichern')}</span></button>
                    </div>
                </div>
                ${state.voiceKey ? html`
                <div class="row">
                    <div class="col-sm-6 col-lg-5">
                        <button type="button" onclick="${() => this.setState({ editVoiceKey: false, voiceKeyInput: '' })}"><${FaIcon} icon="fas times"/><span>${L.translate('Cancel // Abbrechen')}</span></button>
                    </div>
                    ${secretsUtil.isStored(VOICE_KEY) ? html`
                    <div class="col-sm-6 col-lg-5">
                        <button type="button" onclick="${() => this.saveVoiceKey('')}"><${FaIcon} icon="fas trash-alt"/><span>${L.translate('Remove API key // API-Schlüssel entfernen')}</span></button>
                    </div>` : ''}
                </div>` : ''}
                <p id="voiceKeyHint">
                    ${L.translate('Voice messages are generated by the service ResponsiveVoice, which needs an API key. The key is only stored in this browser. // Sprachausgaben werden vom Dienst ResponsiveVoice erzeugt, der einen API-Schlüssel benötigt. Der Schlüssel wird nur in diesem Browser gespeichert.')}
                    <span> </span><a href="https://responsivevoice.org" target="_blank" rel="noreferrer">${L.translate('Get an API key // API-Schlüssel anfordern')}</a>
                </p>
            </form>`;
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
            this.setState({ showWaitingPopup: true, voiceError: '' });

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
            this.setState({ voiceError: L.translate('The voice message could not be generated. Please check the API key and the internet connection. // Die Sprachausgabe konnte nicht erzeugt werden. Bitte den API-Schlüssel und die Internetverbindung überprüfen.') });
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

    uploadCheckboxChanged(profile, selected) {
        let currentList = this.state.selectedUploadProfiles;
        if (selected) {
            currentList.push(profile);
        } else {
            currentList = currentList.filter(elem => elem !== profile);
        }
        this.setState({
            selectedUploadProfiles: [...new Set(currentList)]
        });
    }

    async colorChanged(profile, event) {
        let colorValue = event.target.value.replace('#', '0x');
        await ATDevice.setConfigForProfile(C.AT_CMD_SET_COLOR, colorValue, profile, 500);
        window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN)); // also shown in the header of the page
    }

    demoSettingChanged(settingSha) {
        let setting = this.state.demoSettings.filter(s => s.sha === settingSha)[0]; // [0], meaning that the first element that fits that description will be chosen.
        let settingText = this.state.demoSettings.filter(s => L.equalIgnoreCase(setting.name.replace('.set', ''), s.name.replace('.md', '')))[0]; // equalIgnoreCase = Compares two strings in which the cases (lower case, upper case) are ignored. '' is here, so that only the extact part of the word, that is being searched for is being looked for.
        L.HTTPRequest(setting.download_url, 'GET', 'text').then(result => {
            let parsedProfiles = ATDevice.parseConfig(result);
            this.setState({
                demoSettingProfiles: parsedProfiles,
                demoSettingSelected: setting,
                demoSettingSelectedText: settingText || {}
            });
        });
    }

    async applyDemoSettings() {
        let confirmMsg = L.translate('Do you want to apply demo setting "{?}"? This will delete all existing profiles on the device. // Möchten Sie die Voreinstellung "{?}" anwenden? Dadurch werden alle bestehenden Profile gelöscht.', this.state.demoSettingSelected.name);
        if (!await dialogUtil.confirm(confirmMsg)) {
            return;
        }
        await this.replaceAllProfiles(this.state.demoSettingProfiles);
    }

    async toggleConnectionMode(profile) {
        let currentMode = ATDevice.getConfig(C.AT_CMD_DEVICE_MODE, profile);
        let newMode = currentMode === C.DEVICE_MODE_USB ? C.DEVICE_MODE_BT : C.DEVICE_MODE_USB;
        await ATDevice.setConfigForProfile(C.AT_CMD_DEVICE_MODE, newMode, profile);
        this.forceUpdate();
        window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
    }

    renderEditButtons(profile, index, disabled) {
        let button = (id, icon, title, fn, isDisabled) => html`
            <button id="${id + profile}" onclick="${fn}" disabled="${disabled || isDisabled}" class="p-1 p-md-0 mx-2 mb-0" title="${disabled ? this.getDeactivatedText() : title}">
                <${FaIcon} icon="${icon}"/>
            </button>`;
        return html`
            ${button('moveUp', 'fas arrow-up', L.translate('Move profile "{?}" up // Profil "{?}" nach oben verschieben', profile), () => this.moveProfile(profile, -1), index === 0)}
            ${button('moveDown', 'fas arrow-down', L.translate('Move profile "{?}" down // Profil "{?}" nach unten verschieben', profile), () => this.moveProfile(profile, 1), index === this.state.profiles.length - 1)}
            ${button('rename', 'fas pencil-alt', L.translate('Rename profile "{?}" // Profil "{?}" umbenennen', profile), () => this.startRenaming(profile))}`;
    }

    renderRenameForm(profile) {
        return html`
            <form class="d-flex align-items-center mb-0" style="flex: 1; min-width: 0" onsubmit="${(event) => this.finishRenaming(event)}" onkeydown="${(event) => { if (event.key === 'Escape') this.stopRenaming(profile); }}">
                <input id="renameInput" class="mb-0 px-1" style="min-width: 0; width: 0; flex: 1; height: 2.4em" type="text" autocomplete="off" maxlength="${ATDevice.getMaxProfileNameLength()}" value="${this.state.renamedProfileName}"
                    aria-label="${L.translate('New name for profile "{?}" // Neuer Name für Profil "{?}"', profile)}" oninput="${(event) => this.setState({ renamedProfileName: event.target.value, error: event.target.value.trim() ? ATDevice.checkProfileName(event.target.value, profile) : '' })}"/>
                <button type="submit" class="p-1 p-md-0 ml-1 mb-0" title="${L.translate('Save name // Namen speichern')}"><${FaIcon} icon="fas check"/></button>
                <button type="button" class="p-1 p-md-0 ml-1 mb-0" onclick="${() => this.stopRenaming(profile)}" title="${L.translate('Cancel // Abbrechen')}"><${FaIcon} icon="fas times"/></button>
            </form>`;
    }

    getDeactivatedText() {
        return L.translate('Deactivated in profile test mode // Deaktiviert im Profil-Testmodus');
    }

    render() {
        let state = this.state;
        let profiles = state.profiles;
        let maxProfilesReached = this.state.profiles.length >= C.MAX_NUMBER_PROFILES;
        let newNameError = state.newProfileName.trim() ? ATDevice.checkProfileName(state.newProfileName) : '';
        let isProfileTestMode = ATDevice.isProfileTestMode();
        let audioAvailable = C.CURRENT_DEVICE === 'FABI' ? true : false;  // TBD: dynamically read this property from device!
        let voiceMessages = ATDevice.hasFeature('audio') && !C.GUI_IS_ON_DEVICE; // created by an online service

        return html`
            <h2 class="sr-only">${L.translate('Profile configuration // Profil-Konfiguration')}</h2>
            <div class="container-fluid px-0 tab-profiles">
                ${this.state.showWaitingPopup ? html`
                <div class="popup-overlay">
                    <div class="popup-content">
                        <div class="spinner"></div>
                        <p>${L.translate('Sending audio... Please wait. // Audio wird gesendet... Bitte warten.')}</p>
                    </div>
                </div>
                ` : ''}
            
                <div class="row table d-none d-md-block">
                    <div class="col-sm-12 col-lg-10">
                        <div class="row d-flex align-items-center font-weight-bold">
                            <div class="col-3 col-lg-4">
                                Name
                            </div>
                            <div class="col-2">
                                ${L.translate('Color // Farbe')}
                            </div>
                            <div class="col-2">
                                ${L.translate('Connection // Verbindung')}
                            </div>
                            <div class="col-5 col-lg-4">
                                ${L.translate('Actions // Aktionen')}
                            </div>
                        </div>
                    </div>
                </div>
                <div class="row mb-2 table">
                    <ol class="col-md-12 col-lg-10">
                        ${profiles.map((profile, index) => html`
                            <li key="${profile}" class="p-2" style="${ATDevice.getCurrentProfile() === profile ? 'background-color: #cdf8d0' : index % 2 === 0 ? 'background-color: whitesmoke' : ''}; border: 1px solid lightgray;">
                                <div class="row d-flex align-items-center">
                                    <div class="col-12 col-md-3 col-lg-4 d-flex mb-4 mb-md-0">
                                        <span class="d-md-none col-5 col-sm-4 font-weight-bold">${L.translate('Profile: // Profil:')}</span>
                                        <span class="sr-only">${L.translate('Profile: // Profil:')}</span>
                                        ${state.renamedProfile === profile ? this.renderRenameForm(profile) : html`
                                        <span style="min-width: 0; overflow-wrap: anywhere; ${profile === ATDevice.getCurrentProfile() ? 'font-weight: bold' : ''}">
                                            <span style="font-weight: normal">${index + 1}. </span>
                                            <a class="${profile !== ATDevice.getCurrentProfile() ? '' : 'd-none'}" href="javascript:" onclick="${() => { ATDevice.setProfile(profile) }}" title="${L.translate('Activate profile "{?}" // Profil "{?}" aktivieren', profile)}">${profile}</a>
                                            <span class="${profile === ATDevice.getCurrentProfile() ? '' : 'd-none'}">${profile}</span><span> </span>
                                            <em style="font-weight: normal" class="${profile === ATDevice.getCurrentProfile() ? '' : 'd-none'}">${L.translate('(active) // (aktiv)')}</em>
                                        </span>`}
                                    </div>
                                    <div class="col-12 col-md-2 mb-2 mb-md-0 d-flex">
                                        <span class="d-md-none col-5 col-sm-4">${L.translate('Color: // Farbe:')}</span>
                                        <input id="colorinput${profile}" class="p-0 mb-0" type="color" oninput="${(event) => this.colorChanged(profile, event)}" value="${ATDevice.getConfig(C.AT_CMD_SET_COLOR, profile).replace('0x', '#')}"/>
                                    </div>
                                    <div class="col-12 col-md-2 d-flex mb-2 mb-md-0">
                                        <span class="d-md-none col-5 col-sm-4">${L.translate('Connection: // Verbindung:')}</span>
                                        <div>
                                            <button onclick="${() => this.toggleConnectionMode(profile)}" class="p-1 p-md-0 mr-2 mb-0" title="${L.translate('Change connection mode // Verbindungsmodus ändern')}">
                                                ${html`<${FaIcon} icon="fas arrows-alt-h"/>`}
                                                <span class="d-none d-md-inline">${L.translate('')}</span>
                                            </button>
                                            <span class="${ATDevice.getConfig(C.AT_CMD_DEVICE_MODE, profile) === C.DEVICE_MODE_USB ? 'd-inline-flex' : 'd-none'}">USB</span>
                                            <span class="${[C.DEVICE_MODE_BT, C.DEVICE_MODE_USB_BT].includes(ATDevice.getConfig(C.AT_CMD_DEVICE_MODE, profile)) ? 'd-inline-flex' : 'd-none'}" title="${L.translate('Profile uses Bluetooth // Profil verwendet Bluetooth')}">
                                                BT <img class="mx-2" width="15" src="${C.getImage('img/bt.svg')}"/>
                                            </span>
                                        </div>
                                    </div>
                                    <div class="col-12 col-md-5 col-lg-4 d-flex mb-2 mb-md-0">
                                        <span class="d-md-none col-5 col-sm-4">${L.translate('Actions: // Aktionen:')}</span>
                                        <div>
                                            ${ATDevice.canEditProfileList() ? this.renderEditButtons(profile, index, isProfileTestMode) : ''}
                                            <button onclick="${() => this.deleteProfile(profile)}" disabled="${isProfileTestMode}" class="p-1 p-md-0 mx-2 mb-0" title="${isProfileTestMode ? this.getDeactivatedText() : L.translate('Delete profile // Profil löschen')}">
                                                ${html`<${FaIcon} icon="fas trash-alt"/>`}
                                            </button>
                                            <button onclick="${() => this.downloadProfile(profile)}" class="p-1 p-md-0 mx-2 mb-0" title="${L.translate('Download profile // Profil herunterladen')}">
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
                        <label for="newProfileLabel">${L.translate('Add new profile: // Neues Profil hinzufügen:')}</label>
                        <${HelpButton} topic="Add new profile: // Neues Profil hinzufügen:"
                            text="The currently active profile is duplicated and stored under the new name. The new profile is added at the end of the list and becomes the active one. // Das derzeit aktive Profil wird dupliziert und unter dem neuen Namen gespeichert. Das neue Profil wird am Ende der Liste hinzugefügt und ist danach aktiv."/>
                    </div>
                </div>
                
                <div class="row">
                    <div class="col-sm-6 col-lg-5">
                        <input disabled="${maxProfilesReached}" id="newProfileLabel" class="col-12" value="${state.newProfileName}" oninput="${(event) => this.setState({ newProfileName: event.target.value })}" type="text" 
                               placeholder="${!maxProfilesReached ? L.translate('insert name for new profile // Namen für neues Profil eingeben') : L.translate('Storage full, no space for more profiles. // Speicher voll, kein Platz für weitere Profile.')}" maxlength="${ATDevice.getMaxProfileNameLength()}" aria-describedby="newProfileError"/>
                        <div id="newProfileError" role="alert">${newNameError ? html`<${FaIcon} icon="fas exclamation-triangle"/> ${newNameError}` : ''}</div>
                    </div>
                    <div class="col-sm-6 col-lg-5">
                        <button disabled="${!!ATDevice.checkProfileName(state.newProfileName) || maxProfilesReached}" onclick="${() => this.createProfile()}">
                            ${html`<${FaIcon} icon="fas plus-circle"/>`}
                            <span>${L.translate('Create Profile // Profil anlegen')}</span>
                        </button>
                    </div>
                </div>

                <div class=${`row mt-4${voiceMessages ? '' : ' d-none'}`}>
                    <div class="col-12">
                        <label for="newProfileLabel">${L.translate('Create voice message for active profile // Sprachausgabe für aktuelles Profil erzeugen')}</label>
                    </div>
                </div>
                
                <div class=${`row mt-4${voiceMessages ? '' : ' d-none'}`}>
                    <div class="col-sm-3 col-lg-3">
                        <input disabled="${!audioAvailable}" id="voiceMessage" class="col-12" value="${state.voiceMessage}" oninput="${(event) => this.setState({voiceMessage: event.target.value })}" type="text" autocomplete="off"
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
                ${audioAvailable && voiceMessages ? this.renderVoiceKey() : ''}

                <h2 class="mt-5">${L.translate('Profile backups // Sicherung der Profile')}</h2>
                ${C.GUI_IS_ON_DEVICE ? html`<p>${L.translate('Saving and selecting files is not possible in the window which opens automatically after connecting to the Wi-Fi network. In this case, open the address {?} in a browser. // In dem Fenster, das sich nach dem Verbinden mit dem WLAN automatisch öffnet, können keine Dateien gespeichert oder ausgewählt werden. Öffnen Sie in diesem Fall die Adresse {?} in einem Browser.', window.location.origin)}</p>` : ''}
                <h3 class="mt-3">${L.translate('Save backup to file // Sicherung in Datei speichern')}</h3>
                <div class="row mt-4">
                    <div class="col-sm-6 col-lg-5">
                        <button onclick="${() => this.downloadAllProfiles()}">
                            ${html`<${FaIcon} icon="fas download"/>`}
                            ${L.translate('Download backup // Sicherung herunterladen')}
                        </button>
                    </div>
                </div>
                <h3 class="mt-4">${L.translate('Restore backup from file // Sicherung aus Datei wiederherstellen')}</h3>
                <div class="row mt-4">
                    <div class="col-sm-6 col-lg-5">
                        <label for="fileInputProfileUpload" class="button ${isProfileTestMode ? 'disabled' : ''}" title="${isProfileTestMode ? this.getDeactivatedText() : ''}">${html`<${FaIcon} icon="fas file"/>`} ${L.translate('Select file // Datei auswählen')}</label>
                        <input class="sr-only" disabled="${isProfileTestMode}" type=file id="fileInputProfileUpload" accept=".set" onchange="${(event) => this.fileUploadChanged(event.target)}"/>
                    </div>
                    <div class="col-sm-6 col-lg-5">
                        <span>${L.translate('Selected file: // Gewählte Datei:')}</span> <span>${this.state.selectedFile || L.translate('(none) // (keine)')}</span><br/>
                        <span class="${this.state.selectedFile ? '' : 'd-none'}">${this.state.uploadedProfiles.length} ${L.translate('Profiles: // Profile:')} ${JSON.stringify(this.state.uploadedProfiles.map(profile => profile.name)).replaceAll(',', ', ')}</span>
                    </div>
                    <div class="col-sm-6 col-lg-5 ${state.selectedFile && !state.selectedFileValid ? '' : 'd-none'}">
                        <span style="color: darkred">${L.translate('Selected file does not contain valid config for {?}! // Gewählte Datei beinhaltet keine gültige Konfiguration für {?}!', C.CURRENT_DEVICE)}</span>
                    </div>
                </div>
                <div class="row mt-3 ${!state.selectedFileValid ? 'd-none' : ''}">
                    <div class="col-sm-6 col-lg-5">
                        ${html`<${ActionButton} onclick="${() => this.uploadAllProfiles()}"
                                            label="Upload and replace all Profiles // Alle Profile hochladen und ersetzen"
                                            disabled="${state.uploadedProfiles.length === 0}"
                                            progressLabel="${L.translate('Uploading profiles {?}% ... // Profile hochladen {?}% ...', state.uploadProgress)}" faIcon="fas upload"/>`}
                    </div>
                </div>
                <div class="row mt-3 ${!state.selectedFileValid || maxProfilesReached ? 'd-none' : ''}">
                    <div class="col-12">
                        <a href="javascript:;" onclick="${() => { this.setState({ showAdvancedUpload: !state.showAdvancedUpload }) }}">
                            <span class="${!state.showAdvancedUpload ? '' : 'd-none'}">${L.translate("Show advanced options to upload single profiles // Zeige erweiterte Optionen zum Hochladen einzelner Profile")}</span>
                            <span class="${state.showAdvancedUpload ? '' : 'd-none'}">${L.translate("Hide advanced options to upload single profiles // Verstecke erweiterte Optionen zum Hochladen einzelner Profile")}</span>
                        </a>
                    </div>
                </div>
                
                <div class="mt-3 ${!state.selectedFileValid || !state.showAdvancedUpload ? 'd-none' : ''}">
                    <div class="row">
                        <fieldset class="mt-3 col-12">
                            <legend>${L.translate('Choose profiles to upload // Wähle Profile zum Hochladen')}</legend>
                            ${state.uploadedProfiles.map(profile => {
                                let disabled = !state.selectedUploadProfiles.includes(profile) && state.selectedUploadProfiles.length + state.profiles.length >= C.MAX_NUMBER_PROFILES;
                                return html`
                                    <div>
                                        <input disabled="${disabled}" id="${profile.dedupedName + 'checkbox'}"
                                               type="checkbox" class="mr-2"
                                               onchange="${(event) => this.uploadCheckboxChanged(profile, event.target.checked)}"/>
                                        <label for="${profile.dedupedName + 'checkbox'}">${L.translate('Profile "{?}" // Profil "{?}"', profile.dedupedName)}</label>
                                    </div>`
                            })}
                        </fieldset>
                    </div>
                    <div class="row mb-5 ${state.selectedUploadProfiles.length + state.profiles.length >= C.MAX_NUMBER_PROFILES ? '' : 'd-none'}">
                        <div class="col-12">
                            ${html`<${FaIcon} icon="fas exclamation-triangle"/>`}
                            <span>${L.translate("Maximum number of profiles reached! // Maximale Anzahl an Profilen erreicht!")}</span>
                        </div>
                    </div>
                    <div class="row">
                        <div class="col-sm-6 col-lg-5">
                            <button disabled="${state.selectedUploadProfiles.length === 0 || state.uploading}" onclick="${() => this.uploadProfiles()}">
                                ${html`<${FaIcon} icon="fas upload"/>`}
                                ${state.uploading ? L.translate('Uploading profile(s) {?}% ... // Profile hochladen {?}% ...', state.uploadProgress) : L.translate('Upload selected Profile(s) // Gewählte Profile hochladen')}
                            </button>
                        </div>
                    </div>
                </div>
                
                <div class="${state.demoSettings.length > 0 ? '' : 'd-none'}">
                    <h2 class="mt-5">${L.translate('Demo profiles // Demo-Profile')}</h2>
                    <div class="row mt-4">
                        <div class="col-sm-6 col-lg-5">
                            <select id="selectDemoSettings" class="col-12" required aria-label="${L.translate('Demo profiles // Demo-Profile')}" onchange="${(event) => this.demoSettingChanged(event.target.value)}">
                                <option value="" disabled selected hidden>${L.translate('(select demo profiles) // (Demo-Profile auswählen)')}</option>
                                ${state.demoSettings.filter(s => s.name.indexOf('.set') > -1).map(setting => html`<option value="${setting.sha}">${setting.name}</option>`)}
                            </select>
                        </div>
                        <div class="col-sm-6 col-lg-5 mb-4 ${state.demoSettingProfiles.length > 0 ? '' : 'd-none'}">
                            <span>${state.demoSettingProfiles.length} ${L.translate('Profiles: // Profile:')} </span>
                            <ol class="d-inline">
                                ${state.demoSettingProfiles.map((profile, index) => html`
                                <li class="d-inline">
                                    <span>${profile.name}</span>
                                    <span class="${index < state.demoSettingProfiles.length - 1 ? '' : 'd-none'}">, </span>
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
                                            label="Apply demo profiles // Demo-Profile anwenden"
                                            title="${isProfileTestMode ? this.getDeactivatedText() : ''}"
                                            disabled="${state.demoSettingProfiles.length === 0 || isProfileTestMode}"
                                            progressLabel="${L.translate('Uploading profiles {?}% ... // Profile hochladen {?}% ...', state.uploadProgress)}" faIcon="fas upload"/>`}
                        </div>
                    </div>
                </div>
            </div>
            ${TabProfiles.style}`;
    }
}

TabProfiles.style = html`<style>
    .small-button {
        display: inline-block;
        padding: 0 5px;
        line-height: unset;
        width: 100%;
        text-transform: none;
        margin: 0 !important;
    }
    
    .tab-profiles .table button {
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

TabProfiles.profileChangeHandler = function () {
    if (TabProfiles.instance) {
        TabProfiles.instance.setState({ profiles: ATDevice.getProfiles() });
    }
};

export { TabProfiles };