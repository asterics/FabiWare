import { L } from "../lquery.js";

/**
 * Firmware of the Bluetooth module (ESP32) of the FLipMouse: checks the file and writes it to the module.
 *
 * Uses the boot loader in the ESP32 chip, which can't be overwritten: therefore a failed update can always be repeated. Only the program and the
 * selection of the program which is started are replaced. Everything else is kept: paired devices, partition table and the updater for AT UG.
 */
let moduleFirmware = {};

const PARTITION_TABLE = 0x8000;
const PROGRAM_TYPES = { program: [0, 0x10], selection: [1, 0] }; // type and subtype in the partition table: "ota_0" and "otadata"
const FLASH_SIZE = 2 * 1024 * 1024;
const PROJECT_NAME = 'esp32_mouse_keyboard';
const TEXT_OTHER_MODULE = 'no HID action'; // only part of the firmware for the separate module of older devices (miniBT), from its console

// commands of the boot loader which are not available as functions of esptool-js
const CMD_WRITE_BEGIN = 0x02;
const CMD_WRITE_BLOCK = 0x03;
const CMD_SET_FLASH_PARAMETERS = 0x0b;
const CMD_ATTACH_FLASH = 0x0d;
const CMD_READ_FLASH = 0x0e;
const READ_LENGTH = 64; // always, in bytes

/** an error with a text for the user */
class ModuleFirmwareError extends Error {}

function fail(text) {
    throw new ModuleFirmwareError(L.translate(text));
}

function numbers(...values) {
    return new Uint8Array(new Uint32Array(values).buffer); // little endian, like all computers with a browser
}

function readText(data, start, length) {
    return new TextDecoder('latin1').decode(data.subarray(start, start + length)).split('\0')[0];
}

/** @return text for the user */
moduleFirmware.getErrorText = function (error) {
    if (error instanceof ModuleFirmwareError) return error.message;
    return L.translate('The connection to the Bluetooth module failed or was interrupted. // Die Verbindung zum Bluetooth-Modul ist fehlgeschlagen oder wurde unterbrochen.');
};

/**
 * Checks if the file is complete and made for the Bluetooth module of the FLipMouse
 * @param data {Uint8Array} content of the file
 * @return {Promise<string>} version of the firmware. Rejected with an error if the file must not be used, see getErrorText()
 */
moduleFirmware.check = async function (data) {
    let view = new DataView(data.buffer, data.byteOffset, data.byteLength);
    let valid = data.length > 1000 && data[0] === 0xE9 && view.getUint16(12, true) === 0 && view.getUint32(32, true) === 0xABCD5432;
    if (!valid || readText(data, 80, 32) !== PROJECT_NAME) {
        fail('This file is no firmware for the Bluetooth module. // Diese Datei ist keine Firmware für das Bluetooth-Modul.');
    }
    // the last 32 bytes are the checksum of the rest
    let checksum = new Uint8Array(await crypto.subtle.digest('SHA-256', data.slice(0, -32)));
    if (data[23] !== 1 || !checksum.every((value, i) => value === data[data.length - 32 + i])) {
        fail('The firmware file is incomplete or damaged. // Die Firmware-Datei ist unvollständig oder beschädigt.');
    }
    let text = new TextDecoder('latin1').decode(data);
    if (text.includes(TEXT_OTHER_MODULE)) {
        fail('This firmware is made for a different Bluetooth module (file extension .bin). The FLipMouse 3 needs the file with the extension .fm3. // Diese Firmware ist für ein anderes Bluetooth-Modul bestimmt (Dateiendung .bin). Die FLipMouse 3 benötigt die Datei mit der Endung .fm3.');
    }
    let version = text.match(/ESP32miniBT_v(\d+\.\d+(\.\d+)?)/);
    if (!version) {
        fail('This file is no firmware for the Bluetooth module. // Diese Datei ist keine Firmware für das Bluetooth-Modul.');
    }
    return L.formatVersion(version[1]);
};

/** @return {program: {address, size}, selection: {address, size}} */
async function readPartitions(loader) {
    let found = {};
    for (let offset = 0; offset < 0xC00; offset += READ_LENGTH) {
        let data = await loader.checkCommand('read flash', CMD_READ_FLASH, numbers(PARTITION_TABLE + offset, READ_LENGTH), 0, READ_LENGTH);
        let view = new DataView(data.buffer, data.byteOffset, data.byteLength);
        for (let entry = 0; entry < READ_LENGTH; entry += 32) {
            if (view.getUint16(entry, true) !== 0x50AA) return found; // end of the table
            for (let name of Object.keys(PROGRAM_TYPES)) {
                if (data[entry + 2] !== PROGRAM_TYPES[name][0] || data[entry + 3] !== PROGRAM_TYPES[name][1]) continue;
                found[name] = { address: view.getUint32(entry + 4, true), size: view.getUint32(entry + 8, true) };
            }
        }
    }
    return found;
}

/**
 * Writes the partition "otadata": the program in "ota_0" is started, and not the updater.
 * Must not be compressed: then, the boot loader always writes multiples of 32 KB and would damage the following partitions, e.g. the updater.
 */
async function writeSelection(loader, partition) {
    const BLOCK_SIZE = loader.FLASH_WRITE_SIZE;
    let blocks = partition.size / BLOCK_SIZE;
    await loader.checkCommand('begin writing', CMD_WRITE_BEGIN, numbers(partition.size, blocks, BLOCK_SIZE, partition.address));
    let selection = new Uint8Array(32).fill(0xFF);
    selection.set(numbers(1), 0);           // number of the update
    selection.set(numbers(0x4743989A), 28); // checksum of this number
    for (let i = 0; i < blocks; i++) {
        let command = new Uint8Array(16 + BLOCK_SIZE).fill(0xFF);
        command.set(numbers(BLOCK_SIZE, i, 0, 0), 0);
        if (i === 0) command.set(selection, 16);
        await loader.checkCommand('write block', CMD_WRITE_BLOCK, command, loader.checksum(command.subarray(16)));
    }
    let written = await loader.checkCommand('read flash', CMD_READ_FLASH, numbers(partition.address, READ_LENGTH), 0, READ_LENGTH);
    if (!selection.every((value, i) => value === written[i])) throw new Error('selection of the program was not stored');
}

/**
 * Writes the firmware. The boot loader of the module must have been started and connected with the serial port before (AT BR 2).
 * @param port the serial port, must be closed. It is also closed afterwards, even if there was an error
 * @param data {Uint8Array} content of a file which was checked before
 * @param onProgress is called with the progress in percent. 0 for the first seconds, while the former firmware is deleted
 */
moduleFirmware.write = async function (port, data, onProgress) {
    const { ESPLoader, Transport } = await import('../../lib/esptool-js-0.8.1.min.js'); // loaded here, because it is large and rarely needed
    let transport = new Transport(port, false);
    let logLine = text => log.debug('esptool-js: ' + text);
    let loader = new ESPLoader({ transport, baudrate: 115200, romBaudrate: 115200, terminal: { clean() {}, write: logLine, writeLine: logLine } });
    let connect = transport.connect.bind(transport);
    transport.connect = async (...args) => {
        await connect(...args);
        await port.setSignals({dataTerminalReady: true, requestToSend: true}); // necessary for receiving data, see sercomm.js
    };
    try {
        await loader.detectChip('no_reset'); // was already done by the FLipMouse
        if (loader.chip.CHIP_NAME !== 'ESP32') throw new Error('unexpected chip ' + loader.chip.CHIP_NAME);
        // esptool-js would use a helper program in the memory of the chip for that. It is not necessary, the boot loader can do everything itself,
        // but only accepts smaller blocks
        loader.FLASH_WRITE_SIZE = loader.chip.FLASH_WRITE_SIZE;
        await loader.checkCommand('attach flash', CMD_ATTACH_FLASH, numbers(0, 0));
        await loader.checkCommand('set flash parameters', CMD_SET_FLASH_PARAMETERS, numbers(0, FLASH_SIZE, 0x10000, 0x1000, 0x100, 0xFFFF));

        let { program, selection } = await readPartitions(loader);
        if (!program || !selection) {
            fail('The memory of the Bluetooth module is divided in an unknown way, therefore nothing was changed. // Der Speicher des Bluetooth-Moduls ist auf unbekannte Weise aufgeteilt, daher wurde nichts geändert.');
        }
        if (data.length > program.size) {
            fail('The firmware is too large for the Bluetooth module, nothing was changed. // Die Firmware ist zu groß für das Bluetooth-Modul, es wurde nichts geändert.');
        }
        if (program.size % 0x8000) throw new Error('size of the partition'); // necessary for compressed data, see writeSelection()
        await loader.writeFlash({ // also compares the checksums at the end
            fileArray: [{ data, address: program.address }],
            flashSize: 'keep', flashMode: 'keep', flashFreq: 'keep', eraseAll: false, compress: true,
            reportProgress: (file, written, total) => onProgress(Math.floor(written / total * 100))
        });
        await writeSelection(loader, selection); // last step: an incomplete program is never selected for the first time
    } finally {
        await transport.disconnect().catch(error => log.warn('closing the port failed', error));
    }
};

export { moduleFirmware };
