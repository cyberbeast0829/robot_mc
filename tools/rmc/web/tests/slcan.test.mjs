// WebSerial 胶水层：用一对内存流模拟串口，验证 SLCAN 命令握手与帧收发。
import test from 'node:test';
import assert from 'node:assert/strict';

import { SlcanPort } from '../js/core/slcan.js';

function makeFakeSerial(handler) {
	const encoder = new TextEncoder();
	const decoder = new TextDecoder();
	const written = [];
	let controller = null;
	const serial = {
		written,
		opened: false,
		closed: false,
		readable: null,
		writable: null,
		// 真实的 SerialPort 关闭后重新 open 会给出**新的** readable/writable；
		// 这里照做，否则第二次 open 会读到已经 cancel 掉的流。
		_build() {
			serial.readable = new ReadableStream({ start(c) { controller = c; } });
			serial.writable = new WritableStream({
				write(chunk) {
					const text = decoder.decode(chunk);
					written.push(text);
					const reply = handler(text, written);
					if (reply) controller.enqueue(encoder.encode(reply));
				},
			});
		},
		async open() {
			this.opened = true;
			this.closed = false;
			this._build();
		},
		async close() { this.closed = true; },
		push(text) { controller.enqueue(encoder.encode(text)); },
		fail(error) { controller.error(error); },
	};
	serial._build();
	return serial;
}

test('打开：V → S8 → O 握手，close 发 C', async () => {
	const serial = makeFakeSerial((text) => (text.trim() === 'V' ? 'V1013\r' : '\r'));
	const port = new SlcanPort(serial);
	await port.open({ bitrate: 1000000 });
	assert.equal(serial.opened, true);
	assert.deepEqual(serial.written.map((t) => t.trim()), ['V', 'S8', 'O']);
	assert.equal(port.describe(), 'SLCAN Classic 1000kbit/s');
	await port.close();
	assert.ok(serial.written.some((t) => t.trim() === 'C'));
	assert.equal(serial.closed, true);
});

test('发帧走 T 扩展帧，收帧交给订阅者', async () => {
	const serial = makeFakeSerial((text) => ({ V: 'V1013\r', S8: '\r', O: '\r' })[text.trim()] || null);
	const port = new SlcanPort(serial);
	const frames = [];
	port.subscribe((frame) => frames.push(frame));
	await port.open({ bitrate: 1000000 });

	await port.sendFrame(0x1093f806, Uint8Array.of(1, 2, 3));
	assert.equal(serial.written[serial.written.length - 1], 'T1093F8063010203\r');

	serial.push('T1093F8063010203\r');
	await new Promise((resolve) => setTimeout(resolve, 10));
	assert.equal(frames.length, 1);
	assert.equal(frames[0].id, 0x1093f806);
	assert.deepEqual([...frames[0].data], [1, 2, 3]);
	await port.close();
});

test('速率不匹配：BEL 让 open 抛错，且串口被释放（可再次打开）', async () => {
	const serial = makeFakeSerial((text) => {
		const cmd = text.trim();
		if (cmd === 'V') return 'V1013\r';
		if (cmd === 'S6') return '\x07';
		return '\r';
	});
	const port = new SlcanPort(serial);
	await assert.rejects(() => port.open({ bitrate: 500000 }), /BEL/);
	// setup 失败必须把串口还回去：否则 open_ 卡住、端口占用，用户改好速率也重连不上
	assert.equal(port.isOpen, false);
	assert.equal(serial.closed, true);
	// 同一个 SerialPort 上重新打开（换对的速率）应当真的重发 V/S/O 并成功
	serial.closed = false;
	serial.written.length = 0;
	await port.open({ bitrate: 1000000 });
	assert.equal(port.isOpen, true);
	assert.deepEqual(serial.written.map((t) => t.trim()), ['V', 'S8', 'O']);
	await port.close();
});

test('只回 V 的适配器（canable2-fw）也能打开：S/O/C 无应答不算失败', async () => {
	const serial = makeFakeSerial((text) => {
		const cmd = text.trim();
		if (cmd === 'V') {
			return 'fbe82a6-dirty https://example.invalid/canable2-fw.git\r';
		}
		return null; // S8 / Y / O / C 一个字节都不回
	});
	const port = new SlcanPort(serial);
	await port.open({ bitrate: 1000000 });
	assert.equal(port.isOpen, true);
	assert.equal(port.channelAck, false);
	assert.deepEqual(serial.written.map((t) => t.trim()), ['V', 'S8', 'O']);
	// OTA 切速率同理
	await port.setBitrate(500000);
	assert.equal(port.bitrate, 500000);
	assert.ok(serial.written.map((t) => t.trim()).includes('S6'));
	await port.close();
});

test('断线触发 onDisconnect', async () => {
	const serial = makeFakeSerial((text) => (text.trim() === 'V' ? 'V1013\r' : '\r'));
	const port = new SlcanPort(serial);
	await port.open({ bitrate: 1000000 });
	let dropped = false;
	port.onDisconnect = () => { dropped = true; };
	serial.fail(new Error('device gone'));
	await new Promise((resolve) => setTimeout(resolve, 30));
	assert.equal(dropped, true);
	assert.equal(port.isOpen, false);
});

test('FD 打开时补 Y 命令', async () => {
	const serial = makeFakeSerial((text) => (text.trim() === 'V' ? 'V1013\r' : '\r'));
	const port = new SlcanPort(serial);
	await port.open({ bitrate: 1000000, fd: true, dataBitrate: 5000000 });
	assert.deepEqual(serial.written.map((t) => t.trim()), ['V', 'S8', 'Y5', 'O']);
	assert.equal(port.describe(), 'SLCAN FD 1000k / 5M');
	await port.close();
});
