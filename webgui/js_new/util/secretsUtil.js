/** Reads API keys from the file webgui/secrets.txt, which is not part of the repository (see webgui/secrets.template.txt) */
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

/** @return {Promise<string>} value from secrets.txt, or an empty string if the file or the value doesn't exist */
secretsUtil.get = async function (name) {
    try {
        let response = await fetch('./secrets.txt', { cache: 'no-store' });
        return response.ok ? secretsUtil.parse(await response.text())[name] || '' : '';
    } catch (e) {
        return '';
    }
}

export { secretsUtil };
