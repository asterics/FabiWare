import { localStorageService } from "../localStorageService.js";

/**
 * API keys which are needed for some functions of the GUI. They are entered by the user and remembered in this browser.
 * The optional file webgui/secrets.txt can contain keys for a local installation (see webgui/secrets.template.txt).
 */
let secretsUtil = {};

/** @return {Object} name -> value, for lines like NAME=value. Empty values and lines starting with # are ignored. */
secretsUtil.parse = function (text) {
    let secrets = {};
    for (let line of (text || '').split('\n')) {
        let match = line.match(/^\s*(\w+)\s*=\s*(\S+)\s*$/);
        if (match) secrets[match[1]] = match[2];
    }
    return secrets;
}

/** remembers a key in this browser. An empty value removes it. */
secretsUtil.set = function (name, value) {
    localStorageService.save(name, (value || '').trim());
}

/** @return true if a key was entered by the user */
secretsUtil.isStored = function (name) {
    return !!localStorageService.get(name);
}

/** @return {Promise<string>} key entered by the user, otherwise the one of secrets.txt, or an empty string if there is none */
secretsUtil.get = async function (name) {
    if (secretsUtil.isStored(name)) return localStorageService.get(name);
    try {
        let response = await fetch('./secrets.txt', { cache: 'no-store' });
        return response.ok ? secretsUtil.parse(await response.text())[name] || '' : '';
    } catch (e) {
        return '';
    }
}

export { secretsUtil };
