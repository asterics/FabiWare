import { L } from "../lquery.js";
import { ATDevice } from "../communication/ATDevice.js";


let firmwareUtil = {};

firmwareUtil.extractBoardValue = function (versionSuffix) {
    const match = versionSuffix.match(/Board=([^\s,]+)/);
    return match ? match[1].trim() : null;
}


/** Firmware of the Bluetooth module (ESP32) of the FLipMouse 3. The file with the extension .bin is made for the separate module of older devices. */
firmwareUtil.getBTFWInfo = function () {
    return getFWInfo('https://api.github.com/repos/asterics/esp32_mouse_keyboard/releases/latest', '.fm3');
}

firmwareUtil.getDeviceFWInfo = function () {

    let assetPostfix = C.CURRENT_DEVICE;
    let fwURL = 'https://api.github.com/repos/asterics/FabiWare/releases/latest';
    let boardValue = firmwareUtil.extractBoardValue(ATDevice.getVersionSuffix());
    if (boardValue === 'Raspberry_Pi_Pico_2W' || boardValue === 'Raspberry_Pi_Pico_2') {
        assetPostfix += '_RP2350.uf2';
    } else if (boardValue === 'Raspberry_Pi_Pico_W' || boardValue === 'Raspberry_Pi_Pico') {
        assetPostfix += '_RP2040.uf2';
    } else if (boardValue === 'ARDUINO_NANO_RP2040_CONNECT') {
        assetPostfix = 'FLIPMOUSE.uf2';
    }
    console.log('Microcontroller board=', boardValue );
    console.log('Release asset API URL='+ fwURL + ', Asset filter=' + assetPostfix);
 
    return getFWInfo(fwURL, assetPostfix);
}

function getFWInfo(apiUrl, binaryStringFilter) {
    return L.HTTPRequest(apiUrl, 'GET', 'json').then(result => {
        let binaryAssets = result.assets;
        let filteredAsset= binaryAssets.filter(asset => asset.name.indexOf(binaryStringFilter) > -1)[0];
        console.log('Firmware assets:', binaryAssets);        
        console.log('Filtered asset:', filteredAsset);

        return {
            version: L.formatVersion(result['tag_name']),
            infoUrl: result['html_url'],
            downloadUrl: 'https://proxy.asterics-foundation.org/proxybase64url.php?csurl=' + encodeURIComponent(btoa(filteredAsset.browser_download_url)),
            originalDownloadUrl: filteredAsset.browser_download_url
        };
    });
}

export { firmwareUtil };