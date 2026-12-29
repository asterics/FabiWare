// Simulated Bluetooth module (ESP32) for testing firmware updates: its boot loader, flash memory and the start of the program
import crypto from 'node:crypto';
import zlib from 'node:zlib';

const PROGRAM = 0x50000;
const SELECTION = 0xd000;
const SELECTION_CONTENT = '01000000' + 'ff'.repeat(24) + '9a984347'; // written by the updater of the module (AT UG) in the same way
export const PARTITIONS = [['nvs', 1, 2, 0x9000, 0x4000], ['otadata', 1, 0, SELECTION, 0x2000], ['phy_init', 1, 1, 0xf000, 0x1000], ['factory', 0, 0, 0x10000, 0x40000], ['ota_0', 0, 0x10, PROGRAM, 0x1B0000]];

/** @return {Uint8Array} content of a firmware file */
export function createImage({version = '0.6.0', project = 'esp32_mouse_keyboard', text = '', size = 60000} = {}) {
    let data = crypto.randomBytes(size);
    data.fill(0, 0, 288);
    data.write('e9060210d8150840ee0000000000000000000000000000010000000000000000', 0, 'hex');
    data.writeUInt32LE(0xABCD5432, 32);
    data.write(project, 80);
    data.writeUInt32LE(size, 284); // only for this simulation
    data.write(`\0ESP32miniBT_v${version}\0${text}\0`, 1000);
    return new Uint8Array(Buffer.concat([data, crypto.createHash('sha256').update(data).digest()]));
}

export class FakeEsp32 {
    /** @param send is called with everything the module sends */
    constructor(send, partitions = PARTITIONS) {
        this.send = send;
        this.flash = Buffer.alloc(0x200000, 0xff);
        partitions.forEach(([name, type, subtype, address, size], i) => {
            let entry = Buffer.alloc(32);
            entry.set([0xaa, 0x50, type, subtype]);
            entry.writeUInt32LE(address, 4);
            entry.writeUInt32LE(size, 8);
            entry.write(name, 12);
            entry.copy(this.flash, 0x8000 + i * 32);
        });
        this.fail = null; // function (command, number of the block), @return true: answers with an error. 'silent': no answer
        this.reset(false);
    }

    install(image) {
        this.flash.set(image, PROGRAM);
        this.flash.write(SELECTION_CONTENT, SELECTION, 'hex');
    }

    reset(bootloader) {
        this.bootloader = bootloader;
        this.input = [];
        this.line = '';
    }

    /** version of the program which is started, null: there is no valid one, or the updater is selected */
    get version() {
        if (this.flash.toString('hex', SELECTION, SELECTION + 32) !== SELECTION_CONTENT) return null;
        let size = this.flash.readUInt32LE(PROGRAM + 284);
        if (size > 0x1B0000) return null;
        let program = this.flash.subarray(PROGRAM, PROGRAM + size + 32);
        if (!crypto.createHash('sha256').update(program.subarray(0, -32)).digest().equals(program.subarray(-32))) return null;
        return program.toString('latin1').match(/ESP32miniBT_v([\d.]+)/)[1];
    }

    receive(data) {
        if (!this.bootloader) {
            for (let char of Buffer.from(data).toString('latin1')) {
                if (char === '\n') {
                    if (this.line.trim() === '$ID' && this.version) this.send(Buffer.from(`ESP32miniBT_v${this.version}\r\n`));
                    this.line = '';
                } else this.line += char;
            }
            return;
        }
        for (let byte of data) {
            if (byte !== 0xc0) { this.input.push(byte); continue; }
            let packet = Buffer.from(this.input.map((value, i, all) => value === 0xdb ? (all[i + 1] === 0xdc ? 0xc0 : 0xdb) : (all[i - 1] === 0xdb ? -1 : value)).filter(value => value >= 0));
            this.input = [];
            if (packet.length >= 8 && packet[0] === 0) this.command(packet[1], packet.subarray(8), packet.readUInt32LE(4));
        }
    }

    answer(command, value = 0, data = Buffer.alloc(0), error = 0) {
        let packet = Buffer.concat([Buffer.alloc(8), data, Buffer.from([error ? 1 : 0, error, 0, 0])]);
        packet[0] = 1; packet[1] = command;
        packet.writeUInt16LE(packet.length - 8, 2);
        packet.writeUInt32LE(value, 4);
        this.send(Buffer.from([0xc0, ...[...packet].flatMap(byte => byte === 0xc0 ? [0xdb, 0xdc] : byte === 0xdb ? [0xdb, 0xdd] : [byte]), 0xc0]));
    }

    command(command, data, checksum) {
        let failed = this.fail && this.fail(command, data.length > 8 ? data.readUInt32LE(4) : 0);
        if (failed === 'silent') return;
        if (failed) return this.answer(command, 0, undefined, 6);
        let word = i => data.readUInt32LE(i * 4);
        switch (command) {
            case 0x08: for (let i = 0; i < 8; i++) this.answer(command, 0x20120707); return;
            case 0x0a: return this.answer(command, word(0) === 0x40001000 ? 0x00f01d83 : 0);
            case 0x0b: return this.answer(command, 0, undefined, data.length === 24 && word(1) === 0x200000 ? 0 : 5);
            case 0x0d: this.attached = true; return this.answer(command, 0, undefined, data.length === 8 ? 0 : 5);
            case 0x0e: return this.answer(command, 0, Buffer.from(this.flash.subarray(word(0), word(0) + word(1))));
            case 0x10: // erases the memory
                if (!this.attached || data.length !== 16) return this.answer(command, 0, undefined, 5);
                this.flash.fill(0xff, word(3), word(3) + Math.ceil(word(0) / 4096) * 4096);
                this.write = {address: word(3), blocks: word(1), data: []};
                return this.answer(command);
            case 0x11: {
                let block = data.subarray(16, 16 + word(0));
                let valid = block.length <= 0x400 && block.reduce((a, b) => a ^ b, 0xef) === checksum && word(1) === this.write.data.length;
                if (!valid) return this.answer(command, 0, undefined, 7);
                this.write.data.push(Buffer.from(block));
                if (this.write.data.length === this.write.blocks) {
                    let content = zlib.inflateSync(Buffer.concat(this.write.data));
                    content.copy(this.flash, this.write.address);
                    // like the real one: always writes multiples of 32 KB, the rest is something else which is still in its memory
                    for (let i = content.length; i % 0x8000; i++) this.flash[this.write.address + i] &= 0x55;
                }
                return this.answer(command);
            }
            case 0x02:
                if (!this.attached || data.length !== 16 || word(2) !== 0x400) return this.answer(command, 0, undefined, 5);
                this.flash.fill(0xff, word(3), word(3) + Math.ceil(word(0) / 4096) * 4096);
                this.write = {address: word(3)};
                return this.answer(command);
            case 0x03: {
                let block = data.subarray(16);
                if (block.length !== 0x400 || block.reduce((a, b) => a ^ b, 0xef) !== checksum) return this.answer(command, 0, undefined, 7);
                block.copy(this.flash, this.write.address + word(1) * 0x400);
                return this.answer(command);
            }
            case 0x13: return this.answer(command, 0, Buffer.from(crypto.createHash('md5').update(this.flash.subarray(word(0), word(0) + word(1))).digest('hex')));
            default: return this.answer(command, 0, undefined, 5); // unknown
        }
    }
}
