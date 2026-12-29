/**
 * ATDevice implements all functionality that is generic for FLipMouse, FABI and FlipPad devices.
 */
import {SerialCommunicator} from "../adapter/sercomm.js";
import {WebSocketCommunicator} from "../adapter/wscomm.js";
import {MockCommunicator} from "../adapter/mockcomm.js";
import {localStorageService} from "../localStorageService.js";
import {triggerUtil} from "../util/triggerUtil.js";
import {moduleFirmware} from "../util/moduleFirmware.js";

let ATDevice = {};
ATDevice.parseLiveData = true;

// TBD: seperate array for global settings (not profile specific) ?
let _profiles = [];
let _profilesBackup = [];
let _currentProfile = null;
let _profileChangeHandler = null;
let _lastProfileChangeTime = 0;
const PROFILE_HEADER = /^(Profile|Slot)\s*\d*:/; // beginning of a profile in the answer of AT LA and in files ("Slot": older firmware and files)
const TRIGGER_PREFIX = 'AT TR '; // config key of a trigger: prefix + conditions, value: AT command
let _valueHandler = null;
let _liveValueLastUpdate = 0;
let _deviceInfo = null; // answer of AT ID, see doc/protocol.md
let _eventListeners = [];
let _learnIntervalHandler = null;

let _communicator;
let _isInitialized = false;
let _inRawMode = false;
let _updatingBTModule = false;
let _busyMethods = {};

let _atCmdQueue = [];
let _sendingAtCmds = false;
let _timestampLastAtCmd = new Date().getTime();

let _connectionTestIntervalHandler = null;
let _connectionTestCallbacks = [];
let _connected = true;

let _AT_CMD_BUSY_RESPONSE = 'BUSY';
let _AT_CMD_IR_TIMEOUT_RESPONSE = 'IR_TIMEOUT';
let _liveData = {};
let _liveValueHandler = null;

let _autoSaveTimeout = 750;
let _savingPlanned = false;
let _dontGetLiveValues = false;



const TEST_MODE_OPTIONS = "TEST_MODE_OPTIONS";
let _testModeOptions = localStorageService.get(TEST_MODE_OPTIONS) || {
    enabled: false,
    countdownSeconds: 10,
    testSeconds: 90
};

localStorageService.save(TEST_MODE_OPTIONS, _testModeOptions);
let _currentlyTestingProfile = '';
let _currentDeviceProfile = '';
let _profileBeforeTest = '';


/**
 * initializes the instance of the device
 * @param dontGetLiveValues if true, live values are not requested by default
 * @return {Promise<* | void>} promise resolving with config of the current profile
 */
ATDevice.init = function (dontGetLiveValues) {
    _dontGetLiveValues = dontGetLiveValues;
    return Promise.resolve().then(() => {
        if (C.GUI_IS_MOCKED_VERSION) {
            _communicator = new MockCommunicator();
            return Promise.resolve();
        } else if (C.GUI_IS_HOSTED) {
            _communicator = new SerialCommunicator();
            return _communicator.init();
        } else if (C.GUI_IS_ON_DEVICE) {
            _communicator = new WebSocketCommunicator();
            return _communicator.init();
        }
    }).then(function () {
        _isInitialized = true;
        return requestDeviceInfo();
    }).then((info) => {
        console.log("device info: ", info);
        if (!info.device) { // no answer at all
            if (_communicator.close) _communicator.close();
            return Promise.reject(C.ERROR_SERIAL_CONNECT_FAILED);
        }
        C.CURRENT_DEVICE = getKnownDevice(info);
        C.DEVICE_IS_FABI = C.CURRENT_DEVICE === C.AT_DEVICE_FABI;
        C.DEVICE_IS_FM = C.CURRENT_DEVICE === C.AT_DEVICE_FLIPMOUSE;
        C.DEVICE_IS_FLIPPAD = C.CURRENT_DEVICE === C.AT_DEVICE_FLIPPAD;
        if (!C.CURRENT_DEVICE) {
            C.CURRENT_DEVICE = info.device;
            if (_communicator.close) _communicator.close();
            return Promise.reject(C.ERROR_WRONG_DEVICE);
        }
        if (L.isVersionNewer(info.version, C.UNIFIED_GUI_MIN_FIRMWARE_VERSION)) {
            if (L.isVersionNewer(info.version, C.LEGACY_GUI_MAX_FIRMWARE_VERSION)) { // has its own (legacy) GUI
                if (_communicator.close) _communicator.close();
                alert(L.translate("You connected a device using a firmware older than version " + C.LEGACY_GUI_MAX_FIRMWARE_VERSION + ". For switching to the legacy WebGUI, please press Connect again. // Sie haben ein Gerät mit einer Firmware verbunden, die älter ist als Version " + C.LEGACY_GUI_MAX_FIRMWARE_VERSION + ". Um zur Legacy-WebGUI zu wechseln, bitte erneut Verbinden drücken."));
                return Promise.reject(C.ERROR_LEGACY_FIRMWARE);
            }
            return Promise.reject(C.ERROR_FIRMWARE_OUTDATED);
        }
        return ATDevice.refreshConfig();
    }).then(() => {
        if (!_dontGetLiveValues) {
            ATDevice.sendAtCmdForce(C.AT_CMD_START_REPORTING_LIVE);
            _communicator.setValueHandler((data) => {
                _liveValueLastUpdate = new Date().getTime();
                if (_valueHandler) {
                    _valueHandler(data);
                }
            });
        }
        startTestingConnection();
        return Promise.resolve();
    }).catch((error) => {
        console.warn(error);
        return Promise.reject(error);
    });
}

ATDevice.isInitialized = function () {
    return _isInitialized;
}

function getKnownDevice(info) {
    let device = info.device.toLowerCase();
    return [C.AT_DEVICE_FABI, C.AT_DEVICE_FLIPMOUSE, C.AT_DEVICE_FLIPPAD].filter(name => device.includes(name.toLowerCase()))[0];
}

/**
 * asks the device for its description. Repeated if the device was just started and the detection of sensors is not finished yet.
 * @return {Promise<Object>} see doc/protocol.md, "AT ID". For firmware versions < 4 only the properties device, version and board are available.
 */
async function requestDeviceInfo() {
    for (let tries = 0; tries < 15; tries++) {
        let result = await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_VERSION);
        _deviceInfo = parseDeviceInfo(result);
        let received = !!getKnownDevice(_deviceInfo); // first answer can be incomplete or something else if the device was already sending when it was connected
        if ((received && _deviceInfo.ready !== false) || (!received && tries >= 2)) break;
        await new Promise(resolve => setTimeout(resolve, 300));
    }
    return _deviceInfo;
}

function parseDeviceInfo(text) {
    text = text || '';
    let json = text.split('\n').filter(line => line.trim().startsWith('{'))[0];
    if (json) {
        try {
            return JSON.parse(json);
        } catch (e) {
            log.warn('invalid device info', json);
            return {device: '', version: '', board: '', sources: []};
        }
    }
    // firmware before v4, e.g. "FABI v3.7.2, PressureSensor=DSP310, ForceSensor=None, Board=Raspberry_Pi_Pico_2W, ..."
    let board = text.match(/Board=([^\s,]+)/);
    return {device: text.trim().split(' ')[0], version: text.split(',')[0], board: board ? board[1] : '', sources: []};
}

ATDevice.getDeviceInfo = function () {
    return _deviceInfo || {device: '', version: '', board: '', sources: []};
}

/** all input sources of the device (buttons, stick, ...) */
ATDevice.getSources = function (type) {
    return (ATDevice.getDeviceInfo().sources || []).filter(source => !type || source.type === type);
}

/** all inputs which can be used in triggers: {id, label, supersedes (optional), source} */
ATDevice.getInputs = function () {
    return ATDevice.getSources().flatMap(source => source.inputs.map(input => Object.assign({source: source}, input)));
}

/** translated label of an input. Also for inputs which are currently not available. */
ATDevice.getInputLabel = function (inputId) {
    let input = ATDevice.getInputs().filter(i => i.id === inputId)[0];
    return L.translate(input ? input.label : (C.KNOWN_INPUT_LABELS[inputId] || inputId));
}

ATDevice.hasFeature = function (feature) {
    return (ATDevice.getDeviceInfo().features || []).includes(feature);
}

ATDevice.getVersion = function () {
    return requestDeviceInfo().then(info => L.formatVersion(info.version));
}

ATDevice.getVersionSuffix = function () {
    let info = ATDevice.getDeviceInfo();
    let parts = info.board ? ['Board=' + info.board] : [];
    parts = parts.concat(info.sources.map(source => L.translate(source.label) + '=' + source.hw));
    if (info.storage) {
        parts.push('MemoryUsed=' + Math.round(info.storage.used / info.storage.total * 100) + '%');
    }
    return parts.join(', ');
}

ATDevice.getSensorInfo = function () {
    let info = {};
    info[C.FORCE_SENSOR] = ATDevice.getSources('stick').length > 0;
    info[C.PRESSURE_SENSOR] = ATDevice.getSources('pressure').length > 0;
    return info;
}

/** @return {Promise<string>} firmware version of the Bluetooth module, empty if it does not answer */
ATDevice.getBTVersion = function () {
    ATDevice.sendAtCmdForce(C.AT_CMD_STOP_REPORTING_LIVE);
    return ATDevice.sendAtCmdWithResultForce(C.AT_CMD_ADDON_COMMAND, '$ID').then(result => {
        let version = (result || '').match(/ESP32miniBT_v(\d+\.\d+(\.\d+)?)/); // there can be other lines, e.g. if its firmware does not work
        return version ? L.formatVersion(version[1]) : '';
    }).finally(() => {
        if (!_dontGetLiveValues) ATDevice.sendAtCmdForce(C.AT_CMD_START_REPORTING_LIVE);
    });
}

/**
 * Sends the given AT command to the device. If sending of the last command is not completed yet, the given AT command
 * is added to a queue and will be sent later.
 * The order of sending the commands is always equal to the order of calls to this function.
 *
 * @param atCmd the AT command to send
 * @param param an optional parameter that is appended to the AT command
 * @param options.timeout maximum time after the returned promise resolves, regardless if data was received or not. Default 0ms.
 * @param options.onlyIfNotBusy if set to true, the command is sent only if no other AT command is currently waiting for a response
 * @param options.dontLog if set to true, there are no logs to console for this command
 * @param options.forceSend if set to true, AT command is send also in safe mode
 * @param options.close if set to true, the communicator is closed after sending the command
 * @return {Promise} which resolves to the result of the command or '' if no result was received.
 */
ATDevice.sendATCmd = function (atCmd, param, options) {
    options = options || {};
    if (_testModeOptions.enabled && !options.forceSend) {
        log.info(`not sending command ${atCmd} command because of safe mode.`);
        return Promise.resolve();
    }
    if (!ATDevice.isInitialized()) {
        return Promise.reject('cannot send AT command if not initialized.');
    }
    if (_inRawMode) {
        log.warn('not sending AT command because in raw mode.');
        return Promise.reject(new Error('not sent during the firmware update: ' + atCmd));
    }
    if ((options.onlyIfNotBusy && _atCmdQueue.length > 0)) {
        if (!options.dontLog) console.log('did not send cmd: "' + atCmd + "' because another command is executing.");
        return Promise.resolve(_AT_CMD_BUSY_RESPONSE);
    }
    if (_atCmdQueue.length > 0) {
        if (!options.dontLog) log.debug("adding cmd to queue: " + atCmd);
    }
    let queueElem = null;
    let cmd = param !== undefined ? atCmd + ' ' + param : atCmd;
    let promise = new Promise(function (resolve, reject) {
        queueElem = {
            timeout: options.timeout || 0,
            dontLog: options.dontLog,
            cmd: cmd.trim(),
            resolveFn: resolve,
            rejectFn: reject,
            options: options
        };
    });
    queueElem.promise = promise;
    _atCmdQueue.push(queueElem);

    if (!_sendingAtCmds) {
        sendNext();
    }

    function sendNext() {
        _sendingAtCmds = true;
        if (_atCmdQueue.length === 0) {
            _sendingAtCmds = false;
            return;
        }
        let nextQueueElem = _atCmdQueue.shift();
        let waitTimeMs = C.GUI_IS_HOSTED ? 25 : 20;
        let timeoutSend = Math.max(0, waitTimeMs - (new Date().getTime() - _timestampLastAtCmd));
        setTimeout(function () {
            if (!nextQueueElem.dontLog) console.log("sending to device: " + nextQueueElem.cmd);
            _timestampLastAtCmd = new Date().getTime();
            _communicator.sendData(nextQueueElem.cmd, nextQueueElem.timeout, nextQueueElem.dontLog).then(nextQueueElem.resolveFn, nextQueueElem.rejectFn);
            nextQueueElem.promise.finally(() => {
                if (nextQueueElem.options.close) {
                    let communicator = ATDevice.getCommunicator();
                    if (communicator.close) {
                        log.info("closing communicator...");
                        communicator.close();
                    }
                } else {
                    sendNext();
                }
            });
        }, timeoutSend);
    }

    return promise;
};

ATDevice.sendAtCmdForce = function (atCmd, param, options) {
    options = options || {};
    options.forceSend = true;
    return ATDevice.sendATCmd(atCmd, param, options);
}

window.sendATCmd = (cmd) => {
    ATDevice.sendAtCmdWithResultForce(cmd);
}

window.sendATCmdNoResult = (cmd) => {
    ATDevice.sendAtCmdForce(cmd);
}

/**
 * Sends the given AT command to the device and waits for a response, details @see sendATCmd()
 *
 * @param atCmd
 * @param param
 * @param options.timeout the timeout to wait for a response, default: 3000ms
 * @return {Promise}
 */
ATDevice.sendAtCmdWithResult = function (atCmd, param, options) {
    options = options || {};
    options.timeout = options.timeout || 3000;
    let promise = ATDevice.sendATCmd(atCmd, param, options);
    return promise;
}

ATDevice.sendAtCmdWithResultForce = function (atCmd, param, options) {
    options = options || {};
    options.forceSend = true;
    return ATDevice.sendAtCmdWithResult(atCmd, param, options);
}

/**
 * Installs a firmware in the Bluetooth module of the FLipMouse. Only for devices with the feature "bt-update" which are connected via USB.
 * @param data {Uint8Array} content of a file which was checked before, see moduleFirmware.check()
 * @param onProgress is called with the progress in percent
 * @return {Promise<string>} version which is reported by the module afterwards, empty if it doesn't answer. Rejected if the update failed: it can be
 *         repeated. In this case error.connectionLost is set if the connection to the device could not be established again
 */
ATDevice.updateBTModule = async function (data, onProgress) {
    _updatingBTModule = true; // the browser asks before closing the page
    try {
        return await updateBTModule(data, onProgress);
    } finally {
        _updatingBTModule = false;
    }
}

async function updateBTModule(data, onProgress) {
    let wait = ms => new Promise(resolve => setTimeout(resolve, ms));
    await wait(_autoSaveTimeout); // changed settings are sent with a delay
    if (_savingPlanned) await ATDevice.save();
    await ATDevice.sendAtCmdForce(C.AT_CMD_STOP_REPORTING_LIVE);
    let port = _communicator.getSerialPort();
    let ready = _communicator.waitForReceiving('ESP32 boot loader ready', 6000);
    ATDevice.sendAtCmdForce(C.AT_CMD_RESET_ADDON, C.ADDON_BOOTLOADER);
    _inRawMode = true; // nothing else can be sent from now on
    stopTestingConnection();
    let closed = false;
    try {
        await ready;
        await _communicator.close(); // the port is used by esptool-js now
        closed = true;
        await moduleFirmware.write(port, data, onProgress);
    } finally {
        await wait(4000); // the device starts the module and accepts commands again when the port was closed for 3 seconds
        await reconnect();
        _inRawMode = false;
        _liveValueLastUpdate = 0;
        if (!_dontGetLiveValues) ATDevice.sendAtCmdForce(C.AT_CMD_START_REPORTING_LIVE);
        startTestingConnection();
    }
    for (let end = Date.now() + 15000; Date.now() < end; await wait(500)) { // starting the module takes some time
        let version = await ATDevice.getBTVersion();
        if (version) return version;
    }
    return '';

    async function reconnect() {
        if (!closed) await _communicator.close();
        for (let tries = 1; ; tries++) {
            try {
                return await _communicator.init();
            } catch (error) {
                if (tries === 3) throw Object.assign(new Error('could not connect again: ' + error), {connectionLost: true});
                await wait(1000);
            }
        }
    }
}

ATDevice.addConnectionTestHandler = function (fn) {
    _connectionTestCallbacks.push(fn);
    _connectionTestCallbacks.forEach(fn => fn(_connected));
}

ATDevice.setProfileChangeHandler = function (fn) {
    _profileChangeHandler = fn;
}

ATDevice.setLiveValueHandler = function (handler) {
    _valueHandler = handler;
};


ATDevice.getConfig = function (constant, profileName) {
    let profileConfig = ATDevice.getProfileConfig(profileName || _currentProfile);
    if (profileConfig[constant] !== undefined) {
        let value = profileConfig[constant] + '';
        let intValue = parseInt(value);
        return intValue + '' === value.trim() ? intValue : value;
    }
    return '';
};

ATDevice.setConfig = async function (atCmd, value, debounceTimeout, profile) {
    value = value + '';
    setConfigInternal(atCmd, value, [profile]);
    return new Promise(resolve => {
        debounceTimeout = debounceTimeout === undefined ? 300 : debounceTimeout;
        L.debounce(async function () {
            if (_busyMethods['setConfig']) {
                log.warn("not doing command because device is busy.");
                return;
            }
            _busyMethods['setConfig'] = true;
            if (profile && profile !== _currentProfile) {
                await ATDevice.setProfile(profile);
            }
            _busyMethods['setConfig'] = false;
            if (!profile || profile === _currentProfile) { // otherwise the profile doesn't exist any more
                ATDevice.sendATCmd(atCmd, value);
                ATDevice.planSaving();
            }
            resolve();
        }, debounceTimeout, atCmd);
    });
};

ATDevice.setConfigForProfile = async function(atCmd, value, profile, debounceTimeout) {
    debounceTimeout = debounceTimeout || 0;
    return ATDevice.setConfig(atCmd, value, debounceTimeout, profile);
}

/**
 * copies config values from one profile to all other profiles
 * @param configConstants an array of config constants which values should be copied to all profiles
 * @param sourceProfile (optional) the source profile to copy the values from, default: current profile
 * @param skipInitialSave if true the current profile is not saved (because already saved)
 */
ATDevice.copyConfigToAllProfiles = async function (configConstants, sourceProfile, skipInitialSave) {
    if (!configConstants || configConstants.length === 0) {
        return;
    }
    sourceProfile = sourceProfile || ATDevice.getCurrentProfile();
    let sourceConfig = ATDevice.getProfileConfig(sourceProfile);
    let values = {};
    configConstants.forEach(constant => values[constant] = sourceConfig[constant]);
    return ATDevice.setConfigOfOtherProfiles(() => values, sourceProfile, skipInitialSave);
}

/** changes and saves a setting of all profiles, which is stored by the device separately for each profile */
ATDevice.setConfigOfAllProfiles = async function (atCmd, value) {
    setConfigInternal(atCmd, value + '');
    await ATDevice.sendATCmd(atCmd, value);
    return ATDevice.copyConfigToAllProfiles([atCmd]);
}

/**
 * changes and saves settings of all profiles except one
 * @param getValues function which gets the name of a profile and returns its new values {AT command: value}
 * @param excludedProfile name of the profile which is not changed
 * @param skipInitialSave if true, unsaved changes of the current profile are not saved before
 */
ATDevice.setConfigOfOtherProfiles = async function (getValues, excludedProfile, skipInitialSave) {
    let originalProfile = ATDevice.getCurrentProfile();
    if (!skipInitialSave) {
        ATDevice.save();
    }
    ATDevice.parseLiveData = false;
    for (let profileObject of _profiles) {
        if (profileObject.name !== excludedProfile) {
            let values = getValues(profileObject.name);
            await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_PROFILE, profileObject.name);
            let profileChanged = false;
            for (let constant of Object.keys(values)) {
                if (profileObject.config[constant] !== values[constant]) {
                    profileChanged = true;
                    setConfigValue(profileObject.config, constant, values[constant]);
                    await sendConfig(constant, values[constant]);
                }
            }
            if (profileChanged) {
                emitConfigChange();
                await ATDevice.save(profileObject.name);
            }
        }
    }
    await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_PROFILE, originalProfile);
    ATDevice.parseLiveData = true;
    return Promise.resolve();
}

ATDevice.refreshConfig = function () {
    return new Promise(function (resolve, reject) {
        ATDevice.sendAtCmdForce(C.AT_CMD_STOP_REPORTING_LIVE);
        ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_ALL).then(function (response) {
            _profiles = ATDevice.parseConfig(response);
            _profilesBackup = JSON.parse(JSON.stringify(_profiles));
            if (!ATDevice.getProfiles().includes(_currentProfile)) {
                _currentProfile = ATDevice.getProfileName(0);
            }
            _currentDeviceProfile = _currentProfile;
            emitConfigChange();
            resolve();
        }, function () {
            console.log("could not get config!");
            reject();
        }).finally(() => {
            if (!_dontGetLiveValues) ATDevice.sendAtCmdForce(C.AT_CMD_START_REPORTING_LIVE);
        });
    });
};

/**
 * @return all triggers of a profile: array of {key, conditions, steps, action}, e.g.
 * {key: 'AT TR press(b1)', conditions: 'press(b1)', steps: [{gesture: 'press', ...}], action: 'AT CL'}
 */
ATDevice.getTriggers = function (profile) {
    let config = ATDevice.getProfileConfig(profile || _currentProfile);
    return Object.keys(config).filter(ATDevice.isTriggerKey).map(key => {
        let conditions = key.substring(TRIGGER_PREFIX.length);
        return {key: key, conditions: conditions, steps: triggerUtil.parse(conditions) || [], action: config[key]};
    });
}

ATDevice.isTriggerKey = function (key) {
    return key.startsWith(TRIGGER_PREFIX);
}

/** @return config key of a trigger, e.g. for copyConfigToAllProfiles() */
ATDevice.getTriggerKey = function (conditions) {
    return TRIGGER_PREFIX + triggerUtil.canonical(conditions);
}

ATDevice.getTriggerAction = function (conditions, profile) {
    return ATDevice.getProfileConfig(profile || _currentProfile)[ATDevice.getTriggerKey(conditions)];
}

/**
 * Defines the action of a trigger in the current profile and saves it.
 * @param conditions e.g. 'press(b1,2)'
 * @param atCmd action, e.g. 'AT CL'. If empty the trigger is deleted.
 * @param oldConditions (optional) conditions which are replaced by the new ones
 * @return {Promise<string>} resolves to an error message, or to an empty string if successful
 */
ATDevice.setTrigger = async function (conditions, atCmd, oldConditions) {
    let config = ATDevice.getProfileConfig(_currentProfile);
    let key = ATDevice.getTriggerKey(conditions);
    let oldKey = oldConditions ? ATDevice.getTriggerKey(oldConditions) : key;
    let oldValue = config[key];
    atCmd = atCmd && atCmd !== C.AT_CMD_NO_CMD ? atCmd : undefined;

    let answer = await sendConfig(key, atCmd);
    if (answer && answer.trim().startsWith('E:') && atCmd) {
        log.warn('trigger was not accepted', key, atCmd, answer);
        return answer.includes('full')
            ? L.translate('The memory for actions of this profile is full. // Der Speicher für Aktionen dieses Profils ist voll.')
            : L.translate('The device did not accept this action. // Das Gerät hat diese Aktion nicht akzeptiert.') + ' (' + answer.trim() + ')';
    }
    setConfigValue(config, key, atCmd);
    if (oldKey !== key) {
        await sendConfig(oldKey, undefined);
        setConfigValue(config, oldKey, undefined);
    }
    if (oldValue !== atCmd || oldKey !== key) {
        emitConfigChange();
    }
    ATDevice.save();
    return '';
};

ATDevice.deleteTrigger = function (conditions) {
    return ATDevice.setTrigger(conditions, undefined);
}

/** changes a value of a profile config object; undefined removes it */
function setConfigValue(config, key, value) {
    if (value === undefined) {
        delete config[key];
    } else {
        config[key] = value;
    }
}

/** @return the AT command for setting a config value. For triggers, undefined deletes the trigger */
function toATCommand(key, value) {
    if (!ATDevice.isTriggerKey(key)) return key + ' ' + value;
    if (value === undefined) return TRIGGER_PREFIX + 'delete ' + key.substring(TRIGGER_PREFIX.length);
    return key + ' : ' + value.replace(/^AT /i, '');
}

function sendConfig(key, value) {
    if (ATDevice.isTriggerKey(key)) {
        return ATDevice.sendAtCmdWithResult(toATCommand(key, value));
    }
    return value === undefined ? Promise.resolve() : ATDevice.sendATCmd(toATCommand(key, value));
}

/**
 * Starts the learn mode: inputs are reported to the event listeners, but don't perform actions.
 * The device ends this mode automatically after some seconds without contact to this GUI.
 */
ATDevice.startLearnMode = function () {
    ATDevice.stopLearnMode();
    let send = () => ATDevice.sendAtCmdForce(C.AT_CMD_LEARN_MODE, 10, {dontLog: true});
    _learnIntervalHandler = setInterval(send, 4000);
    return send();
}

ATDevice.stopLearnMode = function () {
    if (_learnIntervalHandler) {
        clearInterval(_learnIntervalHandler);
        _learnIntervalHandler = null;
        ATDevice.sendAtCmdForce(C.AT_CMD_LEARN_MODE, 0);
    }
}

/**
 * @param fn is called for every live event of the device: {t: time, in: input name, s: 0 or 1} or {t: time, tr: conditions of performed trigger}
 */
ATDevice.addEventListener = function (fn) {
    _eventListeners.push(fn);
}

ATDevice.removeEventListener = function (fn) {
    _eventListeners = _eventListeners.filter(f => f !== fn);
}

ATDevice.save = async function (profile, force) {
    profile = profile || _currentProfile;
    if (!profile) {
        return;
    }
    ATDevice.abortAutoSaving();
    return ATDevice.sendAtCmdWithResult(C.AT_CMD_SAVE_PROFILE, profile, {
        forceSend: force
    });
};

ATDevice.planSaving = function () {
    _savingPlanned = true;
    L.debounce(() => {
        ATDevice.save();
    }, _autoSaveTimeout, 'ATDEVICE_SAVE');
}

ATDevice.abortAutoSaving = function () {
    _savingPlanned = false;
    L.clearDebounce('ATDEVICE_SAVE');
}

ATDevice.getProfiles = function () {
    return _profiles.map(profileObject => profileObject.name);
};

ATDevice.getProfileConfig = function (profileName) {
    let object = _profiles.filter(profile => profile.name === profileName)[0];
    return object && object.config ? object.config : {};
}

ATDevice.getProfileName = function (id) {
    id = id || 0;
    return _profiles[id] ? _profiles[id].name : '';
}

ATDevice.getCurrentProfile = function () {
    return _currentProfile;
};

ATDevice.getProfileConfigText = function (profileName) {
    let config = ATDevice.getProfileConfig(profileName);
    let ret = "Profile:" + profileName + "\n";

    Object.keys(config).forEach(function (key) {
        ret = ret + toATCommand(key, config[key]) + "\n";
    });

    return ret;
}

ATDevice.handleProfileChangeFromDevice = function (deviceProfile) {
    if (!deviceProfile) {
        return;
    }
    if (ATDevice.isProfileTestMode() && ATDevice.isTesting()) {
        if (deviceProfile === _currentlyTestingProfile && _currentDeviceProfile !== deviceProfile) { // switched back to current testing profile on device
            applyProfileChangesToDevice();
        }
    }
    _currentDeviceProfile = deviceProfile;
    if (!ATDevice.isProfileTestMode()) {
        ATDevice.setProfile(deviceProfile, true);
    }
}

ATDevice.setProfile = async function (profile, dontSendToDevice) {
    let promise = Promise.resolve();
    if (profile === _currentProfile) {
        return Promise.resolve();
    }
    if (_busyMethods['setProfile']) {
        log.warn("not doing command because device is busy.");
        return;
    }
    _busyMethods['setProfile'] = true;
    if (ATDevice.getProfiles().includes(profile)) {
        if (!dontSendToDevice) {
            ATDevice.parseLiveData = false; //prevent to parse old profile from live values before new profile applied on device
            await ATDevice.save();
            promise = ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_PROFILE, profile);
            ATDevice.sendATCmd(C.AT_CMD_CALIBRATION);
        }
        _currentProfile = profile;
    }
    promise.finally(() => {
        ATDevice.parseLiveData = true;
        _busyMethods['setProfile'] = false;
    });
    emitProfileChange();
    return promise;
};

/** @return {number} maximum number of characters of a profile name */
ATDevice.getMaxProfileNameLength = function () {
    let info = ATDevice.getDeviceInfo().profiles;
    return info ? Math.min(info.maxNameLength, C.MAX_LENGTH_PROFILENAME) : C.MAX_BYTES_PROFILENAME_FORMER;
}

function isProfileNameTooLong(name) {
    return Array.from(name).length > ATDevice.getMaxProfileNameLength()
        || (!ATDevice.getDeviceInfo().profiles && new TextEncoder().encode(name).length > C.MAX_BYTES_PROFILENAME_FORMER);
}

/** @return {string} the given name, or a similar one if it is already used, too long or contains invalid characters */
ATDevice.getFreeProfileName = function (name, usedNames) {
    let chars = Array.from((name || '').replace(C.INVALID_PROFILENAME_CHARS, ' ').trim() || 'profile');
    for (let i = 0; ; i++) {
        let postfix = i ? ` (${i})` : '';
        let length = chars.length;
        let result;
        do {
            result = chars.slice(0, length--).join('').trim() + postfix;
        } while (isProfileNameTooLong(result));
        if (!usedNames.includes(result)) return result;
    }
}

/**
 * @param name new name for a profile
 * @param currentName (optional) current name of the profile, if it is renamed
 * @return {string} the reason why this name can't be used, or an empty string
 */
ATDevice.checkProfileName = function (name, currentName) {
    name = (name || '').trim();
    if (!name) return L.translate('Please enter a name. // Bitte einen Namen eingeben.');
    if (name === currentName) return '';
    let invalid = name.match(C.INVALID_PROFILENAME_CHARS);
    if (invalid) {
        let list = Array.from(new Set(invalid)).map(c => c < ' ' || c === '\u007f' ? L.translate('control characters // Steuerzeichen') : c).join('  ');
        return L.translate('Not allowed in names: // In Namen nicht erlaubt:') + ' ' + list;
    }
    if (isProfileNameTooLong(name)) return L.translate('This name is too long (maximum: {?} characters). // Dieser Name ist zu lang (maximal {?} Zeichen).', ATDevice.getMaxProfileNameLength());
    if (ATDevice.getProfiles().includes(name)) return L.translate('This name is already used by another profile. // Dieser Name wird bereits von einem anderen Profil verwendet.');
    return '';
}

/**
 * Paired computers, phones etc. Only for devices with the feature "bt-pairings".
 * These settings do not belong to a profile, therefore they are also changed immediately in profile test mode.
 * @param onlyIfNotBusy if true, nothing is requested while other commands are waiting
 * @return {Promise<Object>} {devices: [{address, name, rule: 'allow' | 'prefer' | 'block', connected, stored: false if it is only known until it disconnects,
 *         active: only if several devices can be connected, false if mouse and keyboard actions are sent to another one}],
 *         max, pairing: true if the pairing mode is active, oldKey: address of a device which could not connect because of an old key}, or null if there is no valid answer
 */
ATDevice.getBluetoothDevices = async function (onlyIfNotBusy) {
    let answer = await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_PAIRINGS, 'list', {onlyIfNotBusy: onlyIfNotBusy, dontLog: true}).catch(() => '');
    let json = (answer || '').split('\n').filter(line => line.trim().startsWith('{"devices"'))[0];
    try {
        return json ? JSON.parse(json) : null;
    } catch (e) {
        log.warn('invalid list of Bluetooth devices', json);
        return null;
    }
}

/**
 * Paired devices as parameter of the action "AT BA". A device is identified by its name if possible, otherwise by its address.
 * @return {Promise<Object[]>} [{value, label, disabled: true if the device is blocked}], or null if there is no valid answer
 */
ATDevice.getBluetoothDeviceOptions = async function () {
    let result = await ATDevice.getBluetoothDevices();
    if (!result) return null;
    let devices = result.devices.filter(device => device.stored);
    return devices.map(device => {
        let name = device.name.trim();
        let unique = !!name && devices.filter(other => other.name.trim() === name).length === 1;
        let label = name || L.translate('Unknown device // Unbekanntes Gerät');
        if (!unique) label += ` (${device.address.substring(2).match(/../g).join(':')})`;
        if (device.rule === 'block') label += ' ' + L.translate('(blocked) // (gesperrt)');
        return {value: unique && name.replace(C.INVALID_PROFILENAME_CHARS, '') === name ? name : device.address, label: label, disabled: device.rule === 'block'};
    });
}

/** @return {Promise<string>} error message, empty if successful */
ATDevice.setBluetoothDeviceRule = async function (address, rule) {
    return getErrorText(await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_PAIRINGS, `${rule} ${address}`));
}

/**
 * In pairing mode all known devices are refused, so that a new one can be paired. It ends automatically.
 * @return {Promise<string>} error message, empty if successful
 */
ATDevice.setBluetoothPairingMode = async function (active) {
    return getErrorText(await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_PAIRINGS, active ? 'pair' : 'pair stop'));
}

/** @return {Promise<string>} error message, empty if successful */
ATDevice.removeBluetoothDevice = async function (address) {
    return getErrorText(await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_PAIRINGS, `remove ${address}`));
}

/**
 * Joystick via Bluetooth, only for devices with the feature "bt-joystick"
 * @return {Promise<Object>} {joystick: true if it is switched on, applied: false if the device uses this setting later}, or null if there is no valid answer
 */
ATDevice.getBluetoothJoystick = async function (onlyIfNotBusy) {
    let answer = await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_BLUETOOTH_JOYSTICK, 'state', {onlyIfNotBusy: onlyIfNotBusy, dontLog: true}).catch(() => '');
    let json = (answer || '').split('\n').filter(line => line.trim().startsWith('{"joystick"'))[0];
    try {
        return json ? JSON.parse(json) : null;
    } catch (e) {
        log.warn('invalid joystick state', json);
        return null;
    }
}

/** @return {Promise<string>} error message, empty if successful */
ATDevice.setBluetoothJoystick = async function (active) {
    return getErrorText(await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_BLUETOOTH_JOYSTICK, active ? 'on' : 'off'));
}

/**
 * Wi-Fi access point of the device, which hosts this GUI e.g. for tablets
 * @return {Promise<Object>} see doc/protocol.md, "AT WF". null if there was no valid answer.
 */
ATDevice.getWifiState = async function (onlyIfNotBusy) {
    let answer = await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_WIFI, 'state', {onlyIfNotBusy: onlyIfNotBusy, dontLog: true}).catch(() => '');
    let json = (answer || '').split('\n').filter(line => line.trim().startsWith('{"wifi"'))[0];
    try {
        return json ? JSON.parse(json) : null;
    } catch (e) {
        log.warn('invalid Wi-Fi state', json);
        return null;
    }
}

/** @return {Promise<string>} error message, empty if successful */
ATDevice.setWifiActive = async function (active) {
    return getErrorText(await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_WIFI, active ? 'on' : 'off'));
}

/**
 * Switches the access point off which hosts this page. Afterwards the device is not connected any more.
 * @return {Promise<string>} error message, empty if successful
 */
ATDevice.switchOffOwnWifi = async function () {
    let failed = L.translate('The Wi-Fi could not be switched off, because there is no connection to the device. It is switched off automatically after 10 minutes without connection. // Das WLAN konnte nicht ausgeschaltet werden, weil keine Verbindung zum Gerät besteht. Es wird nach 10 Minuten ohne Verbindung automatisch ausgeschaltet.');
    if (!_connected || !_communicator.isOpen()) return failed;
    if (_savingPlanned) await ATDevice.save(); // last change of the user
    let error = getErrorText(await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_WIFI, 'off', {timeout: 1500})); // no answer: the connection has already ended
    if (error) return error;
    stopTestingConnection();
    await _communicator.close();
    return '';
}

/** @return {string} error message for the user if the device refused a command, otherwise an empty string */
function getErrorText(answer) {
    answer = (answer || '').trim();
    if (!answer.startsWith('E:')) return '';
    log.warn('not accepted by device:', answer);
    return answer.includes('full')
        ? L.translate('The memory of the device is full. // Der Speicher des Geräts ist voll.')
        : L.translate('The device did not accept this change. // Das Gerät hat diese Änderung nicht akzeptiert.') + ` (${answer})`;
}

/**
 * Performs a change of the list of profiles. Live reports are ignored meanwhile, because they contain the number of the current profile.
 * Several changes are done one after the other.
 */
let _lastListChange = Promise.resolve();
function changeProfileList(fn) {
    let change = async () => {
        ATDevice.parseLiveData = false;
        try {
            return await fn();
        } finally {
            ATDevice.parseLiveData = true;
        }
    };
    let result = _lastListChange.then(change);
    _lastListChange = result.catch(() => {});
    return result;
}

/**
 * creates a new profile with the settings of the current one
 * @return {Promise<string>} error message, or an empty string if successful. This also applies to the following functions.
 */
ATDevice.createProfile = function (profileName) {
    return changeProfileList(async () => {
        profileName = (profileName || '').trim();
        let error = ATDevice.checkProfileName(profileName);
        if (error) return error;
        let profileConfig = L.deepCopy(ATDevice.getProfileConfig(_currentProfile));
        ATDevice.save();
        error = getErrorText(await ATDevice.save(profileName, true)); //create new profile also in test mode
        if (error) return error;
        _profiles.push({
            name: profileName,
            config: profileConfig
        });
        await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_PROFILE, profileName);
        if (!ATDevice.isProfileTestMode()) {
            _currentProfile = profileName;
            _currentDeviceProfile = profileName;
        }
        emitProfileChange();
        return '';
    });
};

ATDevice.deleteProfile = function (profileName) {
    return changeProfileList(async () => {
        let index = ATDevice.getProfiles().indexOf(profileName);
        if (index < 0) return '';
        let isCurrent = profileName === _currentProfile;
        if (isCurrent) ATDevice.abortAutoSaving();
        _profiles.splice(index, 1);
        if (isCurrent) { // the next profile becomes active
            _currentProfile = ATDevice.getProfileName(Math.min(index, _profiles.length - 1));
        }
        let error = getErrorText(await ATDevice.sendAtCmdWithResult(C.AT_CMD_DELETE_PROFILE, profileName));
        if (isCurrent && _currentProfile) {
            await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_PROFILE, _currentProfile);
        }
        emitProfileChange();
        return error;
    });
};

/** @return true if the firmware supports moveProfile() and renameProfile() */
ATDevice.canEditProfileList = function () {
    return (ATDevice.getDeviceInfo().protocol || 0) >= 3;
}

/** @param offset e.g. -1 for moving the profile one position to the front */
ATDevice.moveProfile = function (profileName, offset) {
    return changeProfileList(async () => {
        let from = ATDevice.getProfiles().indexOf(profileName);
        let to = Math.max(0, Math.min(from + offset, _profiles.length - 1));
        if (from < 0 || from === to) return '';
        let error = getErrorText(await ATDevice.sendAtCmdWithResult(C.AT_CMD_MOVE_PROFILE, `${from} ${to}`));
        if (error) return error;
        _profiles.splice(to, 0, _profiles.splice(from, 1)[0]);
        emitProfileChange();
        return '';
    });
}

ATDevice.renameProfile = function (profileName, newName) {
    return changeProfileList(async () => {
        newName = (newName || '').trim();
        let index = ATDevice.getProfiles().indexOf(profileName);
        if (index < 0 || newName === profileName) return '';
        let error = ATDevice.checkProfileName(newName, profileName);
        if (error) return error;
        await ATDevice.save(); // uses the current name
        error = getErrorText(await ATDevice.sendAtCmdWithResult(C.AT_CMD_RENAME_PROFILE, `${index} ${newName}`));
        if (error) return error;
        if (_currentProfile === profileName) _currentProfile = newName;
        await ATDevice.refreshConfig(); // the device also adapted actions which load the renamed profile
        emitProfileChange();
        return '';
    });
}

ATDevice.deleteAllProfiles = function () {
    ATDevice.sendAtCmdWithResult(C.AT_CMD_DELETE_PROFILE);
    _profiles = [];
    _currentProfile = '';
    emitProfileChange();
}

ATDevice.sendAudio =  async function(wavBuffer) {

    let serialCommunicator = ATDevice.getCommunicator();
    let failed = false;
    if (!serialCommunicator.sendAudioData) {
        log.warn('audio upload not supported by communicator!')
        return;
    }

    try {
        console.log("Sending Wav File to FABI");
        await serialCommunicator.sendAudioData(wavBuffer);
        console.log("Done");
    } catch (error) {
        console.error("Error sending data to serial device:", error);
    }
}



/**
 * adds profiles and activates the first of them
 * @param profileObjects see parseConfig(). Names which are already used are changed.
 * @param progressHandler (optional) is called with the progress in percent
 * @return {Promise<string>} error message, or an empty string if successful
 */
ATDevice.uploadProfiles = function (profileObjects, progressHandler) {
    return changeProfileList(async () => {
        if (_currentProfile) { // otherwise all profiles were just deleted
            await ATDevice.save();
        }
        ATDevice.abortAutoSaving();
        progressHandler = progressHandler || (() => {});
        progressHandler(1);
        let error = '';
        let uploaded = [];
        for (let profileObject of profileObjects) {
            profileObject = {name: ATDevice.getFreeProfileName(profileObject.name, ATDevice.getProfiles()), config: Object.assign({}, profileObject.config)};
            await ATDevice.sendAtCmdWithResult(C.AT_CMD_TRIGGER, 'clear'); // otherwise triggers of the current profile would remain
            for (let key of Object.keys(profileObject.config)) {
                let answer = await sendConfig(key, profileObject.config[key]);
                if (answer && answer.trim().startsWith('E:')) {
                    log.warn('not accepted by device:', key, profileObject.config[key], answer);
                    delete profileObject.config[key];
                }
            }
            error = getErrorText(await ATDevice.save(profileObject.name, true));
            if (error) break;
            uploaded.push(profileObject);
            _profiles.push(profileObject);
            progressHandler(Math.round(uploaded.length / profileObjects.length * 100));
        }
        progressHandler(100);
        if (_profiles.length > 0) {
            _currentProfile = (uploaded[0] || _profiles[0]).name;
            await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_PROFILE, _currentProfile);
            emitProfileChange();
        }
        return error;
    });
}

ATDevice.restoreDefaultConfiguration = function () {
    ATDevice.sendAtCmdWithResultForce(C.AT_CMD_RESET_DEVICE);
    _currentProfile = null;
    _profiles = [];
    let promise = ATDevice.refreshConfig();
    promise.then(() => {
        emitProfileChange();
        ATDevice.calibrate();
    })
    return promise;
};

/**
 * parses profiles, either from the device (AT LA) or from a file
 * @return {Array} array of {name, config}, config contains the AT command as key (or 'AT TR <conditions>' for triggers)
 */
ATDevice.parseConfig = function(atCmdsString) {
    let elements = atCmdsString.split('\n').map(line => line.trimStart().replace(/\r$/, '')).filter(line => !!line.trim());
    let settings = C.AT_CMDS_SETTINGS.concat(ATDevice.getSources().flatMap(source => source.params).map(param => 'AT ' + param.cmd));
    let parsedProfiles = [];
    let currentParsedProfile = null;
    for (let i = 0; i < elements.length; i++) {
        let currentElement = elements[i];
        if (PROFILE_HEADER.test(currentElement)) {
            currentParsedProfile = {
                name: currentElement.substring(currentElement.indexOf(':') + 1).trim(),
                config: {}
            };
            parsedProfiles.push(currentParsedProfile);
            continue;
        }
        if (!currentParsedProfile) continue;

        let currentAtCmd = currentElement.substring(0, C.LENGTH_AT_CMD_PREFIX - 1).trim();
        let param = currentElement.substring(C.LENGTH_AT_CMD_PREFIX - 1).trim();
        if (currentAtCmd === C.AT_CMD_TRIGGER) {
            let index = param.indexOf(':');
            let conditions = triggerUtil.canonical(param.substring(0, index));
            if (index > 0 && conditions) {
                currentParsedProfile.config[TRIGGER_PREFIX + conditions] = 'AT ' + param.substring(index + 1).trim().replace(/^AT /i, '');
            }
        } else if (currentAtCmd === C.AT_CMD_BTN_MODE) { // profile was saved with a firmware version < 4
            let conditions = convertLegacyButton(parseInt(param));
            let action = (elements[++i] || '').trim();
            if (conditions && action && action !== C.AT_CMD_NO_CMD) {
                currentParsedProfile.config[TRIGGER_PREFIX + conditions] = action;
            }
        } else if (settings.includes(currentAtCmd)) {
            currentParsedProfile.config[currentAtCmd] = param;
        }
    }
    parsedProfiles.forEach(profile => { // times were not used by firmware versions < 4, therefore 0 means default
        Object.keys(C.DEFAULT_TIMES).forEach(cmd => {
            profile.config[cmd] = parseInt(profile.config[cmd]) ? profile.config[cmd] : C.DEFAULT_TIMES[cmd] + '';
        });
    });
    return parsedProfiles;
}

function convertLegacyButton(buttonNumber) {
    let info = ATDevice.getDeviceInfo();
    let physicalButtons = info.trigger ? info.trigger.bmButtons : (C.DEVICE_IS_FABI ? 5 : 3);
    let hasSideButtons = ATDevice.getInputs().some(input => input.id === 'bl');
    let conditions = triggerUtil.fromLegacyButton(buttonNumber, physicalButtons, hasSideButtons);
    return conditions ? triggerUtil.canonical(conditions) : null;
}

ATDevice.getCommunicator = function () {
    return _communicator;
}

ATDevice.isProfileTestMode = function () {
    return _testModeOptions.enabled;
}

ATDevice.setProfileTestModeOptions = function (options) {
    options = options || {};
    if (!_testModeOptions.enabled && options.enabled) {
        _profilesBackup = JSON.parse(JSON.stringify(_profiles));
    }
    _testModeOptions = Object.assign(_testModeOptions, options);
    localStorageService.save(TEST_MODE_OPTIONS, _testModeOptions);
    if (_profileChangeHandler) { // repaint MainView
        _profileChangeHandler();
    }
}

ATDevice.getProfileTestModeOptions = function () {
    return JSON.parse(JSON.stringify(_testModeOptions));
}

ATDevice.revertCurrentProfile = function () {
    if (!_testModeOptions.enabled) {
        return;
    }
    ATDevice.stopTestingCurrentProfile();
    let backupProfileNames = _profilesBackup.map(profile => profile.name);
    let deviceProfile = _profilesBackup.filter(profile => profile.name === _currentProfile)[0];
    let guiProfile = _profiles.filter(profile => profile.name === _currentProfile)[0];
    if (backupProfileNames.includes(_currentProfile)) {
        _profiles[_profiles.indexOf((guiProfile))] = JSON.parse(JSON.stringify(deviceProfile));
        emitProfileChange();
    }
    window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
}

ATDevice.testCurrentProfile = function () {
    _profileBeforeTest = _currentDeviceProfile;
    _currentlyTestingProfile = _currentProfile;
    if (_currentProfile !== _currentDeviceProfile) {
        ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_PROFILE, _currentProfile);
    }
    applyProfileChangesToDevice();
    window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
}

ATDevice.isTesting = function () {
    return !!_currentlyTestingProfile;
}

ATDevice.stopTestingCurrentProfile = function () {
    if (_currentlyTestingProfile) {
        _currentlyTestingProfile = '';
        ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_PROFILE, _profileBeforeTest);
        window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
    }
}

ATDevice.approveCurrentProfile = function () {
    let originalProfile = _currentDeviceProfile;
    if (_currentProfile !== _currentDeviceProfile) {
        ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_PROFILE, _currentProfile);
    }
    applyProfileChangesToDevice();
    ATDevice.sendAtCmdWithResultForce(C.AT_CMD_SAVE_PROFILE, _currentProfile);
    ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_PROFILE, originalProfile);
    let backupProfileNames = _profilesBackup.map(profile => profile.name);
    let deviceProfile = _profilesBackup.filter(profile => profile.name === _currentProfile)[0];
    let guiProfile = _profiles.filter(profile => profile.name === _currentProfile)[0];
    if (backupProfileNames.includes(_currentProfile)) {
        _profilesBackup[_profilesBackup.indexOf((deviceProfile))] = JSON.parse(JSON.stringify(guiProfile));
    } else {
        _profilesBackup.push(JSON.parse(JSON.stringify(guiProfile)));
    }
    window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
}

ATDevice.hasUnsavedChanges = function () {
    let guiProfileConfig = _profiles.filter(profile => profile.name === _currentProfile)[0].config;
    let deviceProfile = _profilesBackup.filter(profile => profile.name === _currentProfile)[0];
    let deviceProfileConfig = deviceProfile ? deviceProfile.config : {};
    let toText = config => Object.keys(config).sort().map(key => key + ' ' + config[key]).join('\n'); // order of triggers is not relevant
    return toText(guiProfileConfig) !== toText(deviceProfileConfig) || _currentDeviceProfile !== _currentProfile;
}

function applyProfileChangesToDevice() {
    let guiProfileConfig = _profiles.filter(profile => profile.name === _currentProfile)[0].config;
    let deviceProfile = _profilesBackup.filter(profile => profile.name === _currentProfile)[0];
    let deviceProfileConfig = deviceProfile ? deviceProfile.config : {};
    let allKeys = Object.keys(deviceProfileConfig).concat(Object.keys(guiProfileConfig)).filter((key, index, list) => list.indexOf(key) === index);
    let cmds = allKeys.filter(key => deviceProfileConfig[key] !== guiProfileConfig[key])
        .filter(key => guiProfileConfig[key] !== undefined || ATDevice.isTriggerKey(key))
        .map(key => toATCommand(key, guiProfileConfig[key]));
    if (cmds.length > 0) {
        ATDevice.sendAtCmdWithResultForce(cmds.join('\n'));
    }
}

function emitProfileChange() {
    emitConfigChange();
    if (!_profileChangeHandler) return;
    let wait = _lastProfileChangeTime + 200 - new Date().getTime(); // not more often than every 200ms
    L.debounce(() => {
        _lastProfileChangeTime = new Date().getTime();
        _profileChangeHandler();
    }, Math.max(wait, 0), 'ATDEVICE_PROFILE_CHANGE');
}

function emitConfigChange() {
    window.dispatchEvent(new CustomEvent(C.EVENT_CONFIG_CHANGED));
}

function setConfigInternal(constant, value, profiles) {
    profiles = profiles && profiles[0] ? profiles : [_currentProfile];
    if (C.AT_CMDS_GLOBAL.includes(constant)) { // the device stores these settings only once for all profiles
        profiles = ATDevice.getProfiles();
    }
    profiles.forEach(profile => {
        let profileConfig = ATDevice.getProfileConfig(profile);
        if (profileConfig) {
            profileConfig[constant] = value;
        }
    });
    emitConfigChange();
}

ATDevice.getIRCommands = function () {
    return ATDevice.sendAtCmdWithResult(C.AT_CMD_IR_LIST).then(result => {
        return Promise.resolve(result.split('\n').map(elem => elem.split(':')[1]).filter(elem => !!elem).map(e => e.trim()));
    });
};

ATDevice.recordIrCommand = function (name) {
    return ATDevice.sendAtCmdWithResult(C.AT_CMD_IR_RECORD, name, {timeout: 11000}).then(result => {
        let success = result && result.indexOf(_AT_CMD_IR_TIMEOUT_RESPONSE) === -1;
        return Promise.resolve(success);
    });
};

ATDevice.rotate = function () {
    let currentOrientation = ATDevice.getConfig(C.AT_CMD_ORIENTATION_ANGLE);
    ATDevice.setConfig(C.AT_CMD_ORIENTATION_ANGLE, (currentOrientation + 90) % 360, 0);
    ATDevice.sendATCmd('AT CA');
    ATDevice.planSaving();
};

/** @return true if the device can swap left / right and up / down (not supported by older firmware) */
ATDevice.canFlipStick = function () {
    return ATDevice.getSources('stick').some(source => source.params.some(param => 'AT ' + param.cmd === C.AT_CMD_FLIP_X));
};

/** @param atCmd C.AT_CMD_FLIP_X or C.AT_CMD_FLIP_Y */
ATDevice.toggleFlip = function (atCmd) {
    return ATDevice.setConfig(atCmd, ATDevice.getConfig(atCmd) === 1 ? 0 : 1, 0);
};

ATDevice.calibrate = function () {
    ATDevice.sendAtCmdForce('AT CA');
};

/** @return what the stick is used for in the given profile (default: current one), see C.STICK_MODES */
ATDevice.getStickMode = function (profile) {
    let value = ATDevice.getConfig(C.AT_CMD_STICK_MODE, profile);
    return C.STICK_MODES.filter(mode => mode.value === value)[0] || C.STICK_MODE_MOUSE;
};

ATDevice.setStickMode = function (index) {
    index = parseInt(index);
    if (!C.STICK_MODES.map(mode => mode.value).includes(index)) {
        return;
    }
    ATDevice.planSaving();
    return ATDevice.setConfig(C.AT_CMD_STICK_MODE, index, 0);
};

ATDevice.setAudioVolume = function (volume) {
    let vol = parseInt(volume);
    ATDevice.planSaving();
    return ATDevice.setConfig(C.AT_CMD_AUDIO_VOLUME, vol, 0);
};

ATDevice.startLiveValueListener = function (handler) {
    _liveValueHandler = handler;
};

ATDevice.stopLiveValueListener = function () {
    _liveValueHandler = null;
};

ATDevice.getLiveData = function (constant) {
    if (constant) {
        return _liveData[constant];
    }
    return _liveData;
};

ATDevice.resetMinMaxLiveValues = function () {
    _liveData[C.LIVE_PRESSURE_MIN] = 1024;
    _liveData[C.LIVE_MOV_X_MIN] = 1024;
    _liveData[C.LIVE_MOV_Y_MIN] = 1024;
    _liveData[C.LIVE_PRESSURE_MAX] = -1;
    _liveData[C.LIVE_MOV_X_MAX] = -1;
    _liveData[C.LIVE_MOV_Y_MAX] = -1;
};



/** restarts the device in download mode for a firmware update: this happens when the port is opened with 1200 baud and closed again */
ATDevice.enterFwDownloadMode = async function () {
    let port = _communicator.getSerialPort();
    await _communicator.close();
    await port.open({baudRate: 1200});
    await new Promise(resolve => setTimeout(resolve, 500));
    await port.close();
}

/**
 * handles live reports of the device:
 * LIVE {"t":12345,"profile":0,"in":["b1"],"v":{"stick":[12,-3],"pressure":[512]}}
 * EVENT {"t":12345,"in":"b1","s":1}
 * EVENT {"t":12345,"tr":"press(b1)"}
 */
function parseLiveData(data) {
    if (!data) {
        return;
    }
    let isEvent = data.startsWith(C.LIVE_EVENT_CONSTANT);
    let report = null;
    try {
        report = JSON.parse(data.substring(data.indexOf('{')));
    } catch (e) {
        log.warn('invalid live data', data);
        return;
    }
    if (isEvent) {
        _eventListeners.forEach(fn => fn(report));
        return;
    }
    if (!ATDevice.parseLiveData) {
        return;
    }
    if (Object.keys(_liveData).length === 0) {
        ATDevice.resetMinMaxLiveValues()
    }

    _liveData.inputs = report.in || []; // names of active inputs
    _liveData.values = report.v || {}; // name of source -> array of channel values
    _liveData.battery = report.bat;
    let pressure = _liveData.values.pressure;
    if (pressure) {
        _liveData[C.LIVE_PRESSURE] = pressure[0];
        _liveData[C.LIVE_PRESSURE_MIN] = L.robustMin(_liveData[C.LIVE_PRESSURE_MIN], pressure[0]);
        _liveData[C.LIVE_PRESSURE_MAX] = L.robustMax(_liveData[C.LIVE_PRESSURE_MAX], pressure[0]);
    }
    let stick = _liveData.values.stick;
    if (stick) {
        let [x, y] = stick;
        _liveData[C.LIVE_DOWN] = 512 + y;
        _liveData[C.LIVE_UP] = 512 - y;
        _liveData[C.LIVE_RIGHT] = 512 + x;
        _liveData[C.LIVE_LEFT] = 512 - x;
        _liveData[C.LIVE_MOV_X] = x;
        _liveData[C.LIVE_MOV_Y] = y;
        _liveData[C.LIVE_MOV_X_MIN] = L.robustMin(_liveData[C.LIVE_MOV_X_MIN], x);
        _liveData[C.LIVE_MOV_Y_MIN] = L.robustMin(_liveData[C.LIVE_MOV_Y_MIN], y);
        _liveData[C.LIVE_MOV_X_MAX] = L.robustMax(_liveData[C.LIVE_MOV_X_MAX], x);
        _liveData[C.LIVE_MOV_Y_MAX] = L.robustMax(_liveData[C.LIVE_MOV_Y_MAX], y);
    }
    let nr = report.profile !== undefined ? report.profile : report.slot; // "slot": older firmware
    if (nr !== undefined) {
        ATDevice.handleProfileChangeFromDevice(ATDevice.getProfileName(nr));
    }
    if (_liveValueHandler) {
        _liveValueHandler(_liveData);
    }
}


function startTestingConnection() {
    if (_connectionTestIntervalHandler) {
        return;
    }

    function doTest() {
        _connected = !_liveValueLastUpdate || new Date().getTime() - _liveValueLastUpdate < 1000;
        _connectionTestCallbacks.forEach(fn => fn(_connected));
    }

    doTest();
    _connectionTestIntervalHandler = setInterval(doTest, 500);
}

function stopTestingConnection() {
    clearInterval(_connectionTestIntervalHandler);
    _connectionTestIntervalHandler = null; // can be started again
}

window.addEventListener('beforeunload', event => {
    if (_updatingBTModule) { // the user is asked. Nothing is sent: the port must stay open if the page isn't closed
        event.preventDefault();
        event.returnValue = true; // for older browsers
        return;
    }
    if (ATDevice.isInitialized() && _currentProfile) {
        log.info('saving config before closing...');
        //sending in one command because two are not possible in beforeunload
        let cmd = C.AT_CMD_SAVE_PROFILE + ' ' + _currentProfile + '\n' + C.AT_CMD_STOP_REPORTING_LIVE;
        if (_testModeOptions.enabled) {
            cmd = C.AT_CMD_LOAD_PROFILE + ' ' + _currentDeviceProfile + '\n' + C.AT_CMD_STOP_REPORTING_LIVE;
        }
        ATDevice.sendAtCmdForce(cmd, "", {
            close: true
        });
    }
});


ATDevice.setLiveValueHandler(parseLiveData);

export {ATDevice};
