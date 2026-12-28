/**
 * ATDevice implements all functionality that is generic for FLipMouse, FABI and FlipPad devices.
 */
import {SerialCommunicator} from "../adapter/sercomm.js";
import {MockCommunicator} from "../adapter/mockcomm.js";
import {localStorageService} from "../localStorageService.js";
import {triggerUtil} from "../util/triggerUtil.js";

let ATDevice = {};
ATDevice.parseLiveData = true;

// TBD: seperate array for global settings (not slot specific) ?
let _slots = [];
let _slotsBackup = [];
let _currentSlot = null;
let _slotChangeHandler = null;
let _lastSlotChangeTime = 0;
const SLOT_HEADER = /^Slot\s*\d*:/; // beginning of a slot in the answer of AT LA and in files
const TRIGGER_PREFIX = 'AT TR '; // config key of a trigger: prefix + conditions, value: AT command
let _valueHandler = null;
let _liveValueLastUpdate = 0;
let _deviceInfo = null; // answer of AT ID, see doc/protocol.md
let _eventListeners = [];
let _learnIntervalHandler = null;

let _communicator;
let _isInitialized = false;
let _inRawMode = false;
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
let _dontGetLiveValues = false;



const TEST_MODE_OPTIONS = "TEST_MODE_OPTIONS";
let _testModeOptions = localStorageService.get(TEST_MODE_OPTIONS) || {
    enabled: false,
    countdownSeconds: 10,
    testSeconds: 90
};

localStorageService.save(TEST_MODE_OPTIONS, _testModeOptions);
let _currentlyTestingSlot = '';
let _currentDeviceSlot = '';
let _slotBeforeTest = '';


/**
 * initializes the instance of the device
 * @param dontGetLiveValues if true, live values are not requested by default
 * @return {Promise<* | void>} promise resolving with config of the current slot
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
            return ws.initWebsocket(C.FLIP_WEBSOCKET_URL).then(function (socket) {
                _communicator = new WsCommunicator(C.FLIP_WEBSOCKET_URL, socket);
                return Promise.resolve();
            });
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
        let device = info.device.toLowerCase();
        C.CURRENT_DEVICE = [C.AT_DEVICE_FABI, C.AT_DEVICE_FLIPMOUSE, C.AT_DEVICE_FLIPPAD].filter(name => device.includes(name.toLowerCase()))[0];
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

/**
 * asks the device for its description. Repeated if the device was just started and the detection of sensors is not finished yet.
 * @return {Promise<Object>} see doc/protocol.md, "AT ID". For firmware versions < 4 only the properties device, version and board are available.
 */
async function requestDeviceInfo() {
    for (let tries = 0; tries < 15; tries++) {
        let result = await ATDevice.sendAtCmdWithResultForce(C.AT_CMD_VERSION);
        _deviceInfo = parseDeviceInfo(result);
        let received = !!_deviceInfo.device; // first answer can be incomplete if the device was already sending when it was connected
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

ATDevice.getBTVersion = function () {
    ATDevice.sendAtCmdForce(C.AT_CMD_STOP_REPORTING_LIVE);
    return ATDevice.sendAtCmdWithResultForce(C.AT_CMD_ADDON_COMMAND, '$ID').then(result => {
        result = result || '';
        return Promise.resolve(result.trim() ? L.formatVersion(result) : '');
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
        return Promise.reject();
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

ATDevice.upgradeBTAddon = async function (firmwareArrayBuffer, progressCallback) {
    if (!_communicator.sendRawData) {
        log.warn('upgrade not supported by communicator!')
        return;
    }    
    stopTestingConnection();
    ATDevice.sendAtCmdForce(C.AT_CMD_STOP_REPORTING_LIVE);
    ATDevice.sendAtCmdForce(C.AT_CMD_UPGRADE_ADDON);
    _inRawMode = true;
    return _communicator.waitForReceiving('OTA:ready', 15000).then(() => {
        log.info('starting sending raw data');
        return _communicator.sendRawData(firmwareArrayBuffer, progressCallback);
    }).then(() => {
        return _communicator.waitForReceiving('OTA:$FIN', 20000);
    }).then(() => {
        log.info('bluetooth upgrade successful!');
        return Promise.resolve();
    }).catch((error) => {
        log.warn('BT addon update failed because: ' + error);
        return Promise.reject();
    }).finally(() => {
        _inRawMode = false;
        if (!_dontGetLiveValues) ATDevice.sendAtCmdForce(C.AT_CMD_START_REPORTING_LIVE);
        startTestingConnection();
    });
}

ATDevice.addConnectionTestHandler = function (fn) {
    _connectionTestCallbacks.push(fn);
    _connectionTestCallbacks.forEach(fn => fn(_connected));
}

ATDevice.setSlotChangeHandler = function (fn) {
    _slotChangeHandler = fn;
}

ATDevice.setLiveValueHandler = function (handler) {
    _valueHandler = handler;
};


ATDevice.getConfig = function (constant, slotName) {
    let slotConfig = ATDevice.getSlotConfig(slotName || _currentSlot);
    if (slotConfig[constant] !== undefined) {
        let value = slotConfig[constant] + '';
        let intValue = parseInt(value);
        return intValue + '' === value.trim() ? intValue : value;
    }
    return '';
};

ATDevice.setConfig = async function (atCmd, value, debounceTimeout, slot) {
    value = value + '';
    setConfigInternal(atCmd, value, [slot]);
    return new Promise(resolve => {
        debounceTimeout = debounceTimeout === undefined ? 300 : debounceTimeout;
        L.debounce(async function () {
            if (_busyMethods['setConfig']) {
                log.warn("not doing command because device is busy.");
                return;
            }
            _busyMethods['setConfig'] = true;
            if (slot && slot !== _currentSlot) {
                await ATDevice.setSlot(slot);
            }
            _busyMethods['setConfig'] = false;
            if (!slot || slot === _currentSlot) { // otherwise the slot doesn't exist any more
                ATDevice.sendATCmd(atCmd, value);
                ATDevice.planSaving();
            }
            resolve();
        }, debounceTimeout, atCmd);
    });
};

ATDevice.setConfigForSlot = async function(atCmd, value, slot, debounceTimeout) {
    debounceTimeout = debounceTimeout || 0;
    return ATDevice.setConfig(atCmd, value, debounceTimeout, slot);
}

/**
 * copies config values from one slot to all other slots
 * @param configConstants an array of config constants which values should be copied to all slots
 * @param sourceSlot (optional) the source slot to copy the values from, default: current slot
 * @param skipInitialSave if true the current slot is not saved (because already saved)
 */
ATDevice.copyConfigToAllSlots = async function (configConstants, sourceSlot, skipInitialSave) {
    if (!configConstants || configConstants.length === 0) {
        return;
    }
    let originalSlot = ATDevice.getCurrentSlot();
    sourceSlot = sourceSlot || ATDevice.getCurrentSlot();
    let sourceSlotObject = _slots.filter(slotObject => slotObject.name === sourceSlot)[0];
    if (!skipInitialSave) {
        ATDevice.save();
    }
    ATDevice.parseLiveData = false;
    for (let slotObject of _slots) {
        if (slotObject.name !== sourceSlot) {
            await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_SLOT, slotObject.name);
            let slotChanged = false;
            for (let constant of configConstants) {
                if (slotObject.config[constant] !== sourceSlotObject.config[constant]) {
                    slotChanged = true;
                    setConfigValue(slotObject.config, constant, sourceSlotObject.config[constant]);
                    await sendConfig(constant, sourceSlotObject.config[constant]);
                }
            }
            if (slotChanged) {
                emitConfigChange();
                await ATDevice.save(slotObject.name);
            }
        }
    }
    await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_SLOT, originalSlot);
    ATDevice.parseLiveData = true;
    return Promise.resolve();
}

ATDevice.refreshConfig = function () {
    return new Promise(function (resolve, reject) {
        ATDevice.sendAtCmdForce(C.AT_CMD_STOP_REPORTING_LIVE);
        ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_ALL).then(function (response) {
            _slots = ATDevice.parseConfig(response);
            _slotsBackup = JSON.parse(JSON.stringify(_slots));
            if (!ATDevice.getSlots().includes(_currentSlot)) {
                _currentSlot = ATDevice.getSlotName(0);
            }
            _currentDeviceSlot = _currentSlot;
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
 * @return all triggers of a slot: array of {key, conditions, steps, action}, e.g.
 * {key: 'AT TR press(b1)', conditions: 'press(b1)', steps: [{gesture: 'press', ...}], action: 'AT CL'}
 */
ATDevice.getTriggers = function (slot) {
    let config = ATDevice.getSlotConfig(slot || _currentSlot);
    return Object.keys(config).filter(ATDevice.isTriggerKey).map(key => {
        let conditions = key.substring(TRIGGER_PREFIX.length);
        return {key: key, conditions: conditions, steps: triggerUtil.parse(conditions) || [], action: config[key]};
    });
}

ATDevice.isTriggerKey = function (key) {
    return key.startsWith(TRIGGER_PREFIX);
}

/** @return config key of a trigger, e.g. for copyConfigToAllSlots() */
ATDevice.getTriggerKey = function (conditions) {
    return TRIGGER_PREFIX + triggerUtil.canonical(conditions);
}

ATDevice.getTriggerAction = function (conditions, slot) {
    return ATDevice.getSlotConfig(slot || _currentSlot)[ATDevice.getTriggerKey(conditions)];
}

/**
 * Defines the action of a trigger in the current slot and saves it.
 * @param conditions e.g. 'press(b1,2)'
 * @param atCmd action, e.g. 'AT CL'. If empty the trigger is deleted.
 * @param oldConditions (optional) conditions which are replaced by the new ones
 * @return {Promise<string>} resolves to an error message, or to an empty string if successful
 */
ATDevice.setTrigger = async function (conditions, atCmd, oldConditions) {
    let config = ATDevice.getSlotConfig(_currentSlot);
    let key = ATDevice.getTriggerKey(conditions);
    let oldKey = oldConditions ? ATDevice.getTriggerKey(oldConditions) : key;
    let oldValue = config[key];
    atCmd = atCmd && atCmd !== C.AT_CMD_NO_CMD ? atCmd : undefined;

    let answer = await sendConfig(key, atCmd);
    if (answer && answer.trim().startsWith('E:') && atCmd) {
        log.warn('trigger was not accepted', key, atCmd, answer);
        return answer.includes('full')
            ? L.translate('The memory for actions of this slot is full. // Der Speicher für Aktionen dieses Slots ist voll.')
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

/** changes a value of a slot config object; undefined removes it */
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

ATDevice.save = async function (slot, force) {
    slot = slot || _currentSlot;
    if (!slot) {
        return;
    }
    ATDevice.abortAutoSaving();
    return ATDevice.sendAtCmdWithResult(C.AT_CMD_SAVE_SLOT, slot, {
        forceSend: force
    });
};

ATDevice.planSaving = function () {
    L.debounce(() => {
        ATDevice.save();
    }, _autoSaveTimeout, 'ATDEVICE_SAVE');
}

ATDevice.abortAutoSaving = function () {
    L.clearDebounce('ATDEVICE_SAVE');
}

ATDevice.getSlots = function () {
    return _slots.map(slotObject => slotObject.name);
};

ATDevice.getSlotConfig = function (slotName) {
    let object = _slots.filter(slot => slot.name === slotName)[0];
    return object && object.config ? object.config : {};
}

ATDevice.getSlotName = function (id) {
    id = id || 0;
    return _slots[id] ? _slots[id].name : '';
}

ATDevice.getCurrentSlot = function () {
    return _currentSlot;
};

ATDevice.getSlotConfigText = function (slotName) {
    let config = ATDevice.getSlotConfig(slotName);
    let ret = "Slot:" + slotName + "\n";

    Object.keys(config).forEach(function (key) {
        ret = ret + toATCommand(key, config[key]) + "\n";
    });

    return ret;
}

ATDevice.handleSlotChangeFromDevice = function (deviceSlot) {
    if (!deviceSlot) {
        return;
    }
    if (ATDevice.isSlotTestMode() && ATDevice.isTesting()) {
        if (deviceSlot === _currentlyTestingSlot && _currentDeviceSlot !== deviceSlot) { // switched back to current testing slot on device
            applySlotChangesToDevice();
        }
    }
    _currentDeviceSlot = deviceSlot;
    if (!ATDevice.isSlotTestMode()) {
        ATDevice.setSlot(deviceSlot, true);
    }
}

ATDevice.setSlot = async function (slot, dontSendToDevice) {
    let promise = Promise.resolve();
    if (slot === _currentSlot) {
        return Promise.resolve();
    }
    if (_busyMethods['setSlot']) {
        log.warn("not doing command because device is busy.");
        return;
    }
    _busyMethods['setSlot'] = true;
    if (ATDevice.getSlots().includes(slot)) {
        if (!dontSendToDevice) {
            ATDevice.parseLiveData = false; //prevent to parse old slot from live values before new slot applied on device
            await ATDevice.save();
            promise = ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_SLOT, slot);
            ATDevice.sendATCmd(C.AT_CMD_CALIBRATION);
        }
        _currentSlot = slot;
    }
    promise.finally(() => {
        ATDevice.parseLiveData = true;
        _busyMethods['setSlot'] = false;
    });
    emitSlotChange();
    return promise;
};

/** @return the beginning of the text which can be stored on the device as name of a slot */
function limitSlotName(text, maxLength) {
    let chars = Array.from(text.trim()).slice(0, maxLength || C.MAX_LENGTH_SLOTNAME);
    while (new TextEncoder().encode(chars.join('')).length > C.MAX_BYTES_SLOTNAME) {
        chars.pop();
    }
    return chars.join('').trim();
}

/** @return {string} the given name, or a similar one if it is already used or too long */
ATDevice.getFreeSlotName = function (name, usedNames) {
    let result = limitSlotName(name) || 'slot';
    for (let i = 1; usedNames.includes(result); i++) {
        let postfix = ` (${i})`;
        result = limitSlotName(name || 'slot', C.MAX_LENGTH_SLOTNAME - postfix.length) + postfix;
        while (new TextEncoder().encode(result).length > C.MAX_BYTES_SLOTNAME) {
            result = Array.from(result.slice(0, -postfix.length)).slice(0, -1).join('') + postfix;
        }
    }
    return result;
}

/**
 * @param name new name for a slot
 * @param currentName (optional) current name of the slot, if it is renamed
 * @return {string} the reason why this name can't be used, or an empty string
 */
ATDevice.checkSlotName = function (name, currentName) {
    name = (name || '').trim();
    if (!name) return L.translate('Please enter a name. // Bitte einen Namen eingeben.');
    if (name !== limitSlotName(name)) return L.translate('This name is too long. // Dieser Name ist zu lang.');
    if (name !== currentName && ATDevice.getSlots().includes(name)) return L.translate('This name is already used by another slot. // Dieser Name wird bereits von einem anderen Slot verwendet.');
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
 * Performs a change of the list of slots. Live reports are ignored meanwhile, because they contain the number of the current slot.
 * Several changes are done one after the other.
 */
let _lastListChange = Promise.resolve();
function changeSlotList(fn) {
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
 * creates a new slot with the settings of the current one
 * @return {Promise<string>} error message, or an empty string if successful. This also applies to the following functions.
 */
ATDevice.createSlot = function (slotName) {
    return changeSlotList(async () => {
        slotName = (slotName || '').trim();
        let error = ATDevice.checkSlotName(slotName);
        if (error) return error;
        let slotConfig = L.deepCopy(ATDevice.getSlotConfig(_currentSlot));
        ATDevice.save();
        error = getErrorText(await ATDevice.save(slotName, true)); //create new slot also in test mode
        if (error) return error;
        _slots.push({
            name: slotName,
            config: slotConfig
        });
        await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_SLOT, slotName);
        if (!ATDevice.isSlotTestMode()) {
            _currentSlot = slotName;
            _currentDeviceSlot = slotName;
        }
        emitSlotChange();
        return '';
    });
};

ATDevice.deleteSlot = function (slotName) {
    return changeSlotList(async () => {
        let index = ATDevice.getSlots().indexOf(slotName);
        if (index < 0) return '';
        let isCurrent = slotName === _currentSlot;
        if (isCurrent) ATDevice.abortAutoSaving();
        _slots.splice(index, 1);
        if (isCurrent) { // the next slot becomes active
            _currentSlot = ATDevice.getSlotName(Math.min(index, _slots.length - 1));
        }
        let error = getErrorText(await ATDevice.sendAtCmdWithResult(C.AT_CMD_DELETE_SLOT, slotName));
        if (isCurrent && _currentSlot) {
            await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_SLOT, _currentSlot);
        }
        emitSlotChange();
        return error;
    });
};

/** @return true if the firmware supports moveSlot() and renameSlot() */
ATDevice.canEditSlotList = function () {
    return (ATDevice.getDeviceInfo().protocol || 0) >= 3;
}

/** @param offset e.g. -1 for moving the slot one position to the front */
ATDevice.moveSlot = function (slotName, offset) {
    return changeSlotList(async () => {
        let from = ATDevice.getSlots().indexOf(slotName);
        let to = Math.max(0, Math.min(from + offset, _slots.length - 1));
        if (from < 0 || from === to) return '';
        let error = getErrorText(await ATDevice.sendAtCmdWithResult(C.AT_CMD_MOVE_SLOT, `${from} ${to}`));
        if (error) return error;
        _slots.splice(to, 0, _slots.splice(from, 1)[0]);
        emitSlotChange();
        return '';
    });
}

ATDevice.renameSlot = function (slotName, newName) {
    return changeSlotList(async () => {
        newName = (newName || '').trim();
        let index = ATDevice.getSlots().indexOf(slotName);
        if (index < 0 || newName === slotName) return '';
        let error = ATDevice.checkSlotName(newName, slotName);
        if (error) return error;
        await ATDevice.save(); // uses the current name
        error = getErrorText(await ATDevice.sendAtCmdWithResult(C.AT_CMD_RENAME_SLOT, `${index} ${newName}`));
        if (error) return error;
        if (_currentSlot === slotName) _currentSlot = newName;
        await ATDevice.refreshConfig(); // the device also adapted actions which load the renamed slot
        emitSlotChange();
        return '';
    });
}

ATDevice.deleteAllSlots = function () {
    ATDevice.sendAtCmdWithResult(C.AT_CMD_DELETE_SLOT);
    _slots = [];
    _currentSlot = '';
    emitSlotChange();
}

ATDevice.sendAudio =  async function(wavBuffer) {

    let serialCommunicator = ATDevice.getCommunicator();
    let failed = false;
    if (!serialCommunicator.sendRawData) {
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
 * adds slots and activates the first of them
 * @param slotObjects see parseConfig(). Names which are already used are changed.
 * @param progressHandler (optional) is called with the progress in percent
 * @return {Promise<string>} error message, or an empty string if successful
 */
ATDevice.uploadSlots = function (slotObjects, progressHandler) {
    return changeSlotList(async () => {
        if (_currentSlot) { // otherwise all slots were just deleted
            await ATDevice.save();
        }
        ATDevice.abortAutoSaving();
        progressHandler = progressHandler || (() => {});
        progressHandler(1);
        let error = '';
        let uploaded = [];
        for (let slotObject of slotObjects) {
            slotObject = {name: ATDevice.getFreeSlotName(slotObject.name, ATDevice.getSlots()), config: Object.assign({}, slotObject.config)};
            await ATDevice.sendAtCmdWithResult(C.AT_CMD_TRIGGER, 'clear'); // otherwise triggers of the current slot would remain
            for (let key of Object.keys(slotObject.config)) {
                let answer = await sendConfig(key, slotObject.config[key]);
                if (answer && answer.trim().startsWith('E:')) {
                    log.warn('not accepted by device:', key, slotObject.config[key], answer);
                    delete slotObject.config[key];
                }
            }
            error = getErrorText(await ATDevice.save(slotObject.name, true));
            if (error) break;
            uploaded.push(slotObject);
            _slots.push(slotObject);
            progressHandler(Math.round(uploaded.length / slotObjects.length * 100));
        }
        progressHandler(100);
        if (_slots.length > 0) {
            _currentSlot = (uploaded[0] || _slots[0]).name;
            await ATDevice.sendAtCmdWithResult(C.AT_CMD_LOAD_SLOT, _currentSlot);
            emitSlotChange();
        }
        return error;
    });
}

ATDevice.restoreDefaultConfiguration = function () {
    ATDevice.sendAtCmdWithResultForce(C.AT_CMD_RESET_DEVICE);
    _currentSlot = null;
    _slots = [];
    let promise = ATDevice.refreshConfig();
    promise.then(() => {
        emitSlotChange();
        ATDevice.calibrate();
    })
    return promise;
};

/**
 * parses slots, either from the device (AT LA) or from a file
 * @return {Array} array of {name, config}, config contains the AT command as key (or 'AT TR <conditions>' for triggers)
 */
ATDevice.parseConfig = function(atCmdsString) {
    let elements = atCmdsString.split('\n').map(line => line.trimStart().replace(/\r$/, '')).filter(line => !!line.trim());
    let settings = C.AT_CMDS_SETTINGS.concat(ATDevice.getSources().flatMap(source => source.params).map(param => 'AT ' + param.cmd));
    let parsedSlots = [];
    let currentParsedSlot = null;
    for (let i = 0; i < elements.length; i++) {
        let currentElement = elements[i];
        if (SLOT_HEADER.test(currentElement)) {
            currentParsedSlot = {
                name: currentElement.substring(currentElement.indexOf(':') + 1).trim(),
                config: {}
            };
            parsedSlots.push(currentParsedSlot);
            continue;
        }
        if (!currentParsedSlot) continue;

        let currentAtCmd = currentElement.substring(0, C.LENGTH_AT_CMD_PREFIX - 1).trim();
        let param = currentElement.substring(C.LENGTH_AT_CMD_PREFIX - 1).trim();
        if (currentAtCmd === C.AT_CMD_TRIGGER) {
            let index = param.indexOf(':');
            let conditions = triggerUtil.canonical(param.substring(0, index));
            if (index > 0 && conditions) {
                currentParsedSlot.config[TRIGGER_PREFIX + conditions] = 'AT ' + param.substring(index + 1).trim().replace(/^AT /i, '');
            }
        } else if (currentAtCmd === C.AT_CMD_BTN_MODE) { // slot was saved with a firmware version < 4
            let conditions = convertLegacyButton(parseInt(param));
            let action = (elements[++i] || '').trim();
            if (conditions && action && action !== C.AT_CMD_NO_CMD) {
                currentParsedSlot.config[TRIGGER_PREFIX + conditions] = action;
            }
        } else if (settings.includes(currentAtCmd)) {
            currentParsedSlot.config[currentAtCmd] = param;
        }
    }
    parsedSlots.forEach(slot => { // times were not used by firmware versions < 4, therefore 0 means default
        Object.keys(C.DEFAULT_TIMES).forEach(cmd => {
            slot.config[cmd] = parseInt(slot.config[cmd]) ? slot.config[cmd] : C.DEFAULT_TIMES[cmd] + '';
        });
    });
    return parsedSlots;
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

ATDevice.isSlotTestMode = function () {
    return _testModeOptions.enabled;
}

ATDevice.setSlotTestModeOptions = function (options) {
    options = options || {};
    if (!_testModeOptions.enabled && options.enabled) {
        _slotsBackup = JSON.parse(JSON.stringify(_slots));
    }
    _testModeOptions = Object.assign(_testModeOptions, options);
    localStorageService.save(TEST_MODE_OPTIONS, _testModeOptions);
    if (_slotChangeHandler) { // repaint MainView
        _slotChangeHandler();
    }
}

ATDevice.getSlotTestModeOptions = function () {
    return JSON.parse(JSON.stringify(_testModeOptions));
}

ATDevice.revertCurrentSlot = function () {
    if (!_testModeOptions.enabled) {
        return;
    }
    ATDevice.stopTestingCurrentSlot();
    let backupSlotNames = _slotsBackup.map(slot => slot.name);
    let deviceSlot = _slotsBackup.filter(slot => slot.name === _currentSlot)[0];
    let guiSlot = _slots.filter(slot => slot.name === _currentSlot)[0];
    if (backupSlotNames.includes(_currentSlot)) {
        _slots[_slots.indexOf((guiSlot))] = JSON.parse(JSON.stringify(deviceSlot));
        emitSlotChange();
    }
    window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
}

ATDevice.testCurrentSlot = function () {
    _slotBeforeTest = _currentDeviceSlot;
    _currentlyTestingSlot = _currentSlot;
    if (_currentSlot !== _currentDeviceSlot) {
        ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_SLOT, _currentSlot);
    }
    applySlotChangesToDevice();
    window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
}

ATDevice.isTesting = function () {
    return !!_currentlyTestingSlot;
}

ATDevice.stopTestingCurrentSlot = function () {
    if (_currentlyTestingSlot) {
        _currentlyTestingSlot = '';
        ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_SLOT, _slotBeforeTest);
        window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
    }
}

ATDevice.approveCurrentSlot = function () {
    let originalSlot = _currentDeviceSlot;
    if (_currentSlot !== _currentDeviceSlot) {
        ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_SLOT, _currentSlot);
    }
    applySlotChangesToDevice();
    ATDevice.sendAtCmdWithResultForce(C.AT_CMD_SAVE_SLOT, _currentSlot);
    ATDevice.sendAtCmdWithResultForce(C.AT_CMD_LOAD_SLOT, originalSlot);
    let backupSlotNames = _slotsBackup.map(slot => slot.name);
    let deviceSlot = _slotsBackup.filter(slot => slot.name === _currentSlot)[0];
    let guiSlot = _slots.filter(slot => slot.name === _currentSlot)[0];
    if (backupSlotNames.includes(_currentSlot)) {
        _slotsBackup[_slotsBackup.indexOf((deviceSlot))] = JSON.parse(JSON.stringify(guiSlot));
    } else {
        _slotsBackup.push(JSON.parse(JSON.stringify(guiSlot)));
    }
    window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
}

ATDevice.hasUnsavedChanges = function () {
    let guiSlotConfig = _slots.filter(slot => slot.name === _currentSlot)[0].config;
    let deviceSlot = _slotsBackup.filter(slot => slot.name === _currentSlot)[0];
    let deviceSlotConfig = deviceSlot ? deviceSlot.config : {};
    let toText = config => Object.keys(config).sort().map(key => key + ' ' + config[key]).join('\n'); // order of triggers is not relevant
    return toText(guiSlotConfig) !== toText(deviceSlotConfig) || _currentDeviceSlot !== _currentSlot;
}

function applySlotChangesToDevice() {
    let guiSlotConfig = _slots.filter(slot => slot.name === _currentSlot)[0].config;
    let deviceSlot = _slotsBackup.filter(slot => slot.name === _currentSlot)[0];
    let deviceSlotConfig = deviceSlot ? deviceSlot.config : {};
    let allKeys = Object.keys(deviceSlotConfig).concat(Object.keys(guiSlotConfig)).filter((key, index, list) => list.indexOf(key) === index);
    let cmds = allKeys.filter(key => deviceSlotConfig[key] !== guiSlotConfig[key])
        .filter(key => guiSlotConfig[key] !== undefined || ATDevice.isTriggerKey(key))
        .map(key => toATCommand(key, guiSlotConfig[key]));
    if (cmds.length > 0) {
        ATDevice.sendAtCmdWithResultForce(cmds.join('\n'));
    }
}

function emitSlotChange() {
    emitConfigChange();
    if (!_slotChangeHandler) return;
    let wait = _lastSlotChangeTime + 200 - new Date().getTime(); // not more often than every 200ms
    L.debounce(() => {
        _lastSlotChangeTime = new Date().getTime();
        _slotChangeHandler();
    }, Math.max(wait, 0), 'ATDEVICE_SLOT_CHANGE');
}

function emitConfigChange() {
    window.dispatchEvent(new CustomEvent(C.EVENT_CONFIG_CHANGED));
}

function setConfigInternal(constant, value, slots) {
    slots = slots && slots[0] ? slots : [_currentSlot];
    if (C.AT_CMDS_GLOBAL.includes(constant)) { // the device stores these settings only once for all slots
        slots = ATDevice.getSlots();
    }
    slots.forEach(slot => {
        let slotConfig = ATDevice.getSlotConfig(slot);
        if (slotConfig) {
            slotConfig[constant] = value;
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

ATDevice.calibrate = function () {
    ATDevice.sendAtCmdForce('AT CA');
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
 * LIVE {"t":12345,"slot":0,"in":["b1"],"v":{"stick":[12,-3],"pressure":[512]}}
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
    if (report.slot !== undefined) {
        ATDevice.handleSlotChangeFromDevice(ATDevice.getSlotName(report.slot));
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
}

window.addEventListener('beforeunload', () => {
    if (ATDevice.isInitialized() && _currentSlot) {
        log.info('saving config before closing...');
        //sending in one command because two are not possible in beforeunload
        let cmd = C.AT_CMD_SAVE_SLOT + ' ' + _currentSlot + '\n' + C.AT_CMD_STOP_REPORTING_LIVE;
        if (_testModeOptions.enabled) {
            cmd = C.AT_CMD_LOAD_SLOT + ' ' + _currentDeviceSlot + '\n' + C.AT_CMD_STOP_REPORTING_LIVE;
        }
        ATDevice.sendAtCmdForce(cmd, "", {
            close: true
        });
    }
});


ATDevice.setLiveValueHandler(parseLiveData);

export {ATDevice};
