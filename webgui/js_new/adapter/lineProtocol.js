/**
 * Exchange of AT commands and answers as text lines. Independent of the kind of connection, see sercomm.js and wscomm.js
 */
function LineProtocol() {
    let _line = '';
    let _valueHandler = null; // for live reports
    let _answerHandler = null; // for all other lines
    let _stringToReceive = null;
    let _stringToReceiveResolve = null;

    this.setValueHandler = function (handler) {
        _valueHandler = handler;
    };

    /**
     * waits for a specific string to be received
     * @param stringToReceive the string to wait for
     * @param timeout timeout how long to wait
     * @return {Promise<unknown>} Promise is resolved if string is received, otherwise rejected after given timeout
     */
    this.waitForReceiving = function (stringToReceive, timeout) {
        timeout = timeout || 5000;
        _stringToReceive = stringToReceive;
        return new Promise((resolve, reject) => {
            _stringToReceiveResolve = resolve;
            setTimeout(() => {
                _stringToReceive = null;
                _stringToReceiveResolve = null;
                reject(stringToReceive + ' not received.');
            }, timeout);
        });
    };

    /** to be called with every received text, which can contain several lines or parts of them */
    this.receive = function (text) {
        if (window.logReceived) {
            log.info(text);
        }
        for (let char of text) {
            _line += char;
            if (_stringToReceive && _line.indexOf(_stringToReceive.trim()) > -1) {
                _stringToReceiveResolve();
                _stringToReceive = null;
            }
            if (char === '\n') {
                let line = _line;
                _line = '';
                if (C.isLiveReport(line)) {
                    if (L.isFunction(_valueHandler)) _valueHandler(line);
                } else if (_answerHandler) {
                    _answerHandler(line);
                }
            }
        }
    };

    /**
     * waits for the answer to a command
     * @param timeout maximum time until the first line of the answer
     * @return {Promise<string>} resolves to all lines of the answer, or to an empty string if there was none
     */
    this.waitForAnswer = function (command, timeout, dontLog) {
        return new Promise(function (resolve) {
            let result = '';
            let timeoutHandler = setTimeout(function () {
                if (!dontLog) {
                    console.log("timeout of command: " + command);
                }
                resolve(result);
            }, timeout);
            _answerHandler = function (line) {
                clearTimeout(timeoutHandler);
                result += line;
                if (isLastLine(command, line)) { // no need to wait for further data
                    _answerHandler = null;
                    resolve(result);
                    return;
                }
                timeoutHandler = setTimeout(function () {
                    if (!dontLog) {
                        console.log("got result: " + result);
                    }
                    resolve(result);
                    _answerHandler = null;
                }, 200);
            };
        });
    };

    /** @return true if the line is known to be the end of the answer to the given command */
    function isLastLine(command, line) {
        line = line.trim();
        if (command.includes('\n')) return false;
        if ([C.AT_CMD_TRIGGER, C.AT_CMD_MOVE_PROFILE, C.AT_CMD_RENAME_PROFILE].some(cmd => command.startsWith(cmd))) return line === 'OK' || line.startsWith('E:');
        if (command.startsWith(C.AT_CMD_PAIRINGS)) return line === 'OK' || line.startsWith('E:') || line.startsWith('{"devices"');
        if (command.startsWith(C.AT_CMD_BLUETOOTH_JOYSTICK)) return line === 'OK' || line.startsWith('E:') || line.startsWith('{"joystick"');
        if (command.startsWith(C.AT_CMD_WIFI)) return line === 'OK' || line.startsWith('E:') || line.startsWith('{"wifi"');
        if (command === C.AT_CMD_LOAD_ALL) return line === 'END';
        if (command === C.AT_CMD_VERSION) return line.startsWith('{"device"');
        return false;
    }
}

export { LineProtocol };
