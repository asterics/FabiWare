//very lightweight replacement for jquery,
//see https://blog.garstasio.com/you-dont-need-jquery/selectors/#multiple-selectors
import {localStorageService} from "./localStorageService.js";

let L = function (selector) {
    if (selector instanceof Node) {
        return selector;
    }
    var selectorType = 'querySelectorAll';

    if (selector.indexOf('#') === 0 && selector.indexOf(' ') === -1) {
        selectorType = 'getElementById';
        selector = selector.substr(1, selector.length);
    }

    return document[selectorType](selector);
};

L.toggle = function () {
    var args = Array.prototype.slice.call(arguments);
    args.unshift("block");
    toggleInternal(args);
};

function toggleInternal(args) {
    var displayModeShown = args[0];
    if (!args || args.length < 2) {
        return;
    }
    for (var i = 1; i < args.length; i++) {
        var selector = args[i];
        var elems = L.selectAsList(selector);
        elems.forEach(function (x) {
            if (x.style && x.style.display === "none") {
                x.style.display = displayModeShown;
            } else {
                x.style.display = "none";
            }
        });
    }
}

L.selectAsList = function (selector) {
    var result = L(selector);
    if (result && result.length > 0) {
        return result;
    }
    return result && !(result instanceof NodeList) ? [result] : [];
};

L.addClass = function (selector, className) {
    L.toggleClass(selector, className, false, true);
};

L.removeClass = function (selector, className) {
    L.toggleClass(selector, className, true, false);
};

L.toggleClass = function (selector, className, dontAdd, dontRemove) {
    let list = L.selectAsList(selector);
    list.forEach(function (elem) {
        let classes = elem.className.split(' ');
        if (classes.indexOf(className) === -1) {
            if (!dontAdd) {
                elem.className += ' ' + className;
                elem.className = elem.className.trim();
            }
        } else if (!dontRemove) {
            classes = classes.filter(c => c.trim() !== className);
            elem.className = classes.join(' ');
        }
    });
}

L.isFunction = function (functionToCheck) {
    var getType = {};
    return functionToCheck && getType.toString.call(functionToCheck) === '[object Function]';
};

L.getPercentage = function (value, minRange, maxRange) {
    return (Math.round(((value - minRange) / (maxRange - minRange) * 100) * 1000) / 1000)
};

L.limitValue = function (value, min, max) {
    return Math.max(Math.min(value, max), min);
}

L.deepCopy = function (object) {
    return JSON.parse(JSON.stringify(object));
};

L.createElement = function (tagName, className, inner, style) {
    var e = document.createElement(tagName);
    e.className = className;
    e.style.cssText = style || '';
    if (inner) {
        inner = inner instanceof Array ? inner : [inner];
        inner.forEach(function (innerElem) {
            if (typeof innerElem === 'string') {
                e.innerHTML += innerElem;
            } else {
                e.appendChild(innerElem);
            }
        });
    }

    return e;
};

window.lang = '';
window.customLang = '';
L.getLang = function () {
    var lang = window.customLang || window.navigator.userLanguage || window.navigator.language;
    return window.lang || lang.substring(0, 2);
};

/**
 * translates an translation key. More arguments can be passed in order to replace placeholders ("{?}") in the translated texts.
 * e.g.
 * var key = 'SAY_HELLO_KEY'
 * translation: 'SAY_HELLO_KEY' -> 'Hello {?} {?}'
 * L.translate(key, 'Tom', 'Mayer') == 'Hello Tom Mayer'
 *
 * @param translationKey the key to translate
 * @return {*}
 */
L.translate = function (translationKey) {
    if (translationKey === null || translationKey === undefined) {
        return '';
    }
    translationKey = translationKey + '';
    let translated = '';
    if (translationKey.indexOf(' // ') > -1) {
        let translations = translationKey.split(' // ');
        translated = 'de'.toUpperCase() === L.getLang().toUpperCase() ? translations[1] : translations[0];
    } else {
        translated = translationKey;
    }
    for (let i = 1; i < arguments.length; i++) {
        let argument = L.translate(arguments[i]);
        translated = translated.replace('{?}', () => argument); // function: "$" has no special meaning
    }
    return translated;
};

L.replaceAll = function (string, search, replace) {
    return string.replace(new RegExp(search, 'g'), replace);
};

L.equalIgnoreCase = function (str1, str2) {
    return str1.toUpperCase() === str2.toUpperCase();
};

L.loadScript = function (source, fallbackSource) {
    console.log("loading script: " + source);
    var script = document.createElement('script');
    return new Promise(function (resolve) {
        script.onload = function () {
            console.log("loaded: " + source);
            resolve(true);
        };
        script.onerror = function () {
            console.log("error loading: " + source);
            if (fallbackSource) {
                L.loadScript(fallbackSource).then(resolve);
            } else {
                resolve(false);
            }
        };
        script.src = source;
        document.head.appendChild(script);
    });
};

//THX: https://phpcoder.tech/wp-content/cache/all/create-dynamically-generated-text-file-and-download-using-javascript/index.html
L.downloadasTextFile = function (filename, text) {
    let element = document.createElement('a');
    element.setAttribute('href', 'data:text/plain;charset=utf-8,' + encodeURIComponent(text));
    element.setAttribute('download', filename.replace(/[\\/:*?"<>|]/g, '_')); // not allowed in file names

    element.style.display = 'none';
    document.body.appendChild(element);
    element.click();
    document.body.removeChild(element);
}

L.getReadableATCMD = function (atCmd) {
    if (!atCmd) {
        return L.translate(C.AT_CMD_NO_CMD);
    }
    let prefix = atCmd.substring(0, C.LENGTH_AT_CMD_PREFIX - 1).trim();
    let cmdObject = C.AT_CMDS_ACTIONS.filter(elem => elem.cmd === prefix)[0];
    let label = cmdObject ? (cmdObject.shortLabel || cmdObject.label) : atCmd;
    return L.translate(label);
}

L.HTTPRequest = function (url, method, responseType) {
    let xhr = new XMLHttpRequest();
    xhr.open(method, url, true);
    xhr.responseType = responseType;
    return new Promise((resolve, reject) => {
        xhr.onload = function () {
            if (xhr.status === 200) {
                resolve(xhr.response);
            } else {
                reject();
            }
        };
        xhr.onerror = () => reject(); // e.g. no internet connection
        xhr.send();
    });
}

L.parseVersion = function (versionString) {
    versionString = versionString || '';
    let items = versionString.split(/[ \n:_]/g).map(e => e.replace(/[^0-9.]/g, '')).filter(e => !!e && e.includes('.')); //only parts with numbers and dots
    versionString = items[0]; // assume first part with numbers and dots is version string
    if (!versionString) {
        return {};
    }
    let versions = versionString.split('.');
    return {
        major: parseInt(versions[0]) || 0,
        minor: parseInt(versions[1]) || 0,
        patch: parseInt(versions[2]) || 0
    }
}

L.formatVersion = function (versionString) {
    let version = L.parseVersion(versionString);
    return `${version.major}.${version.minor}.${version.patch}`;
}

L.isVersionNewer = function (oldVersion, newVersion) {
    let vOld = L.parseVersion(oldVersion);
    let vNew = L.parseVersion(newVersion);
    if (vOld.major !== vNew.major) return vNew.major > vOld.major;
    if (vOld.minor !== vNew.minor) return vNew.minor > vOld.minor;
    if (vOld.patch !== vNew.patch) return vNew.patch > vOld.patch;
    return false;
}

/**
 * Calls the given function after a specified timeout. Another subsequent call cancels and restarts the timeout.
 *
 * @param fn the function to call
 * @param timeout
 * @param key for identifying the called function. If several functions are debounced at the same time, different keys
 *        have to be specified for identifying them
 */
L.timeoutHandlers = {}
L.debounce = function (fn, timeout, key) {
    key = key || 'DEFAULT';
    if (!fn && !timeout) {
        log.warn('called util.debounce() without needed parameters. aborting.');
        return;
    }
    if (L.timeoutHandlers[key]) {
        clearTimeout(L.timeoutHandlers[key]);
    }
    L.timeoutHandlers[key] = setTimeout(function () {
        fn();
    }, timeout);
};

/**
 * clears any existing timeout created by "debounce()" before by given key
 * @param key
 */
L.clearDebounce = function (key) {
    key = key || 'DEFAULT';
    if (L.timeoutHandlers[key]) {
        clearTimeout(L.timeoutHandlers[key]);
    }
};

/**
 * returns minimum of both values, or the non-NaN value of one value is NaN
 * @param val1
 * @param val2
 * @return {*|number}
 */
L.robustMin = function (val1, val2) {
    return robustExtremeFn(Math.min, val1, val2);
}

/**
 * returns maximum of both values, or the non-NaN value of one value is NaN
 * @param val1
 * @param val2
 * @return {*|number}
 */
L.robustMax = function (val1, val2) {
    return robustExtremeFn(Math.max, val1, val2);
}

function robustExtremeFn(extremeFn, val1, val2) {
    val1 = parseInt(val1);
    val2 = parseInt(val2);
    if (!isNaN(val1) && !isNaN(val2)) {
        return extremeFn(val1, val2);
    }
    return isNaN(val1) ? val2 : val1;
}

window.L = L;

export {L}