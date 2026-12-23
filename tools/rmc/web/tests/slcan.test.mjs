// WebSerial 胶水层：用一对内存流模拟串口，验证 SLCAN 命令握手与帧收发。
import test from 'node:test';
import assert from 'node:assert/strict';

import { SlcanPort, reopenSlcan } from '../js/core/slcan.js';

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

test('掉线后设备重新枚举：同一个 SerialPort 重开，前几次 open 失败会重试', async () => {
	const serial = makeFakeSerial((text) => (text.trim() === 'V' ? 'V1013\r' : '\r'));
	const port = new SlcanPort(serial);
	let drops = 0;
	port.subscribeDrop(() => { drops++; });
	await port.open({ bitrate: 1000000 });
	serial.fail(new Error('device reset'));
	await new Promise((resolve) => setTimeout(resolve, 30));
	assert.equal(port.isOpen, false);
	assert.equal(drops, 1);

	// 模拟 USB 还在枚举：前两次 open 抛错，第三次才出现。
	let absent = 2;
	const realOpen = serial.open.bind(serial);
	serial.open = async function openWhenPresent() {
		if (absent-- > 0) throw new Error('device not enumerated yet');
		return realOpen();
	};
	const retries = [];
	await reopenSlcan(port, { bitrate: 500000, fd: false }, {
		timeoutMs: 2000, intervalMs: 10, onRetry: (attempt) => retries.push(attempt),
	});
	assert.equal(port.isOpen, true);
	assert.deepEqual(retries, [1, 2]);
	assert.equal(port.bitrate, 500000);
	assert.deepEqual(serial.written.slice(-3).map((t) => t.trim()), ['V', 'S6', 'O']);
	await port.close();
});

test('Chrome 重枚举：旧句柄永远 open 失败时，用 navigator.serial.getPorts() 的新句柄', async () => {
	const info = { usbVendorId: 0x16d0, usbProductId: 0x117e };
	const cached = makeFakeSerial((text) => (text.trim() === 'V' ? 'V1013\r' : '\r'));
	cached.getInfo = () => info;
	const fresh = makeFakeSerial((text) => (text.trim() === 'V' ? 'V1013\r' : '\r'));
	fresh.getInfo = () => info;
	const port = new SlcanPort(cached);
	await port.open({ bitrate: 1000000 });
	cached.fail(new Error('The device has been lost.'));
	await new Promise((resolve) => setTimeout(resolve, 30));
	assert.equal(port.isOpen, false);

	// Chrome：重新枚举后旧 SerialPort 句柄的 open() 抛 NetworkError 并且永远失败。
	cached.open = async () => { throw new Error('Failed to execute open: Failed to open serial port.'); };
	globalThis.navigator.serial = { getPorts: async () => [cached, fresh] };
	try {
		await reopenSlcan(port, { bitrate: 500000, fd: false }, { timeoutMs: 1000, intervalMs: 10 });
		assert.equal(port.isOpen, true);
		assert.equal(port.serial, fresh, '必须换到 getPorts() 返回的新句柄');
		assert.equal(port.bitrate, 500000);
		assert.deepEqual(fresh.written.slice(-3).map((t) => t.trim()), ['V', 'S6', 'O']);
		await port.close();
	} finally {
		delete globalThis.navigator.serial;
	}
});

test('健康缓存句柄优先：getPorts() 里另一个同 VID/PID 的已授权端口不会被误选', async () => {
	const info = { usbVendorId: 0x16d0, usbProductId: 0x117e };
	const cached = makeFakeSerial((text) => (text.trim() === 'V' ? 'V1013\r' : '\r'));
	cached.getInfo = () => info;
	const other = makeFakeSerial((text) => (text.trim() === 'V' ? 'V1013\r' : '\r'));
	other.getInfo = () => info;
	const port = new SlcanPort(cached);
	await port.open({ bitrate: 1000000 });
	await port.close(); // 独立适配器路径：设备没复位，同一个句柄还能直接重开
	globalThis.navigator.serial = { getPorts: async () => [other, cached] };
	try {
		await reopenSlcan(port, { bitrate: 1000000, fd: false }, { timeoutMs: 1000, intervalMs: 10 });
		assert.equal(port.serial, cached);
		assert.equal(port.isOpen, true);
		assert.equal(other.written.length, 0, '另一个同 VID/PID 的已授权端口不应被打开');
		await port.close();
	} finally {
		delete globalThis.navigator.serial;
	}
});
