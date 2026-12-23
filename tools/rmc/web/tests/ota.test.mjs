// OTA：镜像解析 / 页计算 / 范围校验 / 对假 bootloader 的完整升级流程。
import test from 'node:test';
import assert from 'node:assert/strict';

import {
	APP_BASE, APP_END, Bootloader, CMD, OtaError, PAGE_SIZE, loadFirmware, pagesFor,
	parseIntelHex, recoverLoop, upgradeFirmware, validateImage, validatePages,
} from '../js/core/ota.js';
import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { DEMO_PARAMS, MockDevicePort } from '../js/core/mock.js';

function makeHex(records) {
	// records: [{address, data:[...]}] → Intel HEX 文本
	const lines = [];
	for (const record of records) {
		const bytes = [
			record.data.length,
			(record.address >> 8) & 0xff, record.address & 0xff, 0x00,
			...record.data,
		];
		const checksum = (-bytes.reduce((a, b) => a + b, 0)) & 0xff;
		lines.push(':' + [...bytes, checksum].map((b) => b.toString(16).toUpperCase().padStart(2, '0')).join(''));
	}
	lines.push(':00000001FF');
	return lines.join('\n');
}

test('Intel HEX 解析：地址、数据、校验', () => {
	const text = makeHex([{ address: 0, data: [1, 2, 3] }, { address: 8, data: [4, 5] }]);
	const segments = parseIntelHex(text);
	assert.equal(segments.length, 2);
	assert.deepEqual([...segments[0].data], [1, 2, 3]);
	assert.deepEqual([...segments[1].data], [4, 5]);
	assert.equal(segments[1].address, 8);
	assert.throws(() => parseIntelHex(':0300000001020304FE'), /校验/);
});

test('镜像加载：.bin 落在 App 基址，.hex 用文件里的地址', () => {
	const bin = loadFirmware('robot_mc.bin', new Uint8Array([1, 2, 3, 4]));
	assert.equal(bin.length, 1);
	assert.equal(bin[0].address, APP_BASE);
	assert.deepEqual([...bin[0].data], [1, 2, 3, 4]);
	const base = 0x08010000;
	const hex = loadFirmware('x.hex', new TextEncoder().encode(makeHex([{ address: 0, data: [9] }])));
	assert.equal(hex[0].address, 0);
	assert.throws(() => loadFirmware('empty.bin', new Uint8Array(0)), /空/);
});

test('页计算与范围校验', () => {
	const segments = [{ address: APP_BASE, data: new Uint8Array(PAGE_SIZE * 2) }];
	assert.deepEqual(pagesFor(segments), [4, 5]);
	assert.throws(
		() => validateImage([{ address: 0x08000000, data: new Uint8Array(16) }]), /bootloader/i);
	assert.throws(
		() => validateImage([{ address: APP_END - 8, data: new Uint8Array(16) }]), /配置页/);
	assert.throws(() => validatePages([0], {}), /App 区/);
	assert.throws(() => validatePages([63]), /App 区/);
	assert.doesNotThrow(() => validateImage([{ address: APP_BASE, data: new Uint8Array(16) }]));
});

async function bootPort(params = DEMO_PARAMS) {
	const port = new MockDevicePort({ node: 1, params });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	return { port, bus, device };
}

test('完整升级：进 bootloader → 擦除 → 写入 → 回读校验 → GO', async () => {
	const { port, bus, device } = await bootPort();
	const image = new Uint8Array(600);
	for (let i = 0; i < image.length; i++) image[i] = (i * 7) & 0xff;
	const segments = [{ address: APP_BASE, data: image }];

	await device.call('action.enter_bootloader_mode');
	await new Promise((resolve) => setTimeout(resolve, 120));
	assert.equal(port.mode, 'bootloader');

	const logs = [];
	const result = await upgradeFirmware({
		port, segments, chunkSize: 256, verify: true,
		onLog: (kind, text) => logs.push(`${kind}: ${text}`),
	});
	assert.equal(result.bytes, 600);
	assert.deepEqual(port.erasedPages.has(4), true);
	assert.deepEqual(port.readMemory(APP_BASE, 600), image);
	assert.ok(logs.some((line) => line.includes('回读校验通过')));
	await bus.close();
});

test('校验失败会报错并指出地址', async () => {
	const { device, bus } = await bootPort();
	class CorruptPort extends MockDevicePort {
		_bootData(id, data) {
			super._bootData(id, data);
			if (id === 0x31 && !this.bootCmd) this.memory.set(APP_BASE + 3, 0x00);
		}
	}
	const corrupt = new CorruptPort({ node: 1, params: DEMO_PARAMS });
	await device.call('action.enter_bootloader_mode');
	await new Promise((resolve) => setTimeout(resolve, 120));
	const image = Uint8Array.from({ length: 32 }, (_, i) => i + 1);
	await assert.rejects(
		() => upgradeFirmware({ port: corrupt, segments: [{ address: APP_BASE, data: image }] }),
		/校验失败 @0x08008003/);
	await bus.close();
});

test('擦除超时会重新握手再重试（台架实测第一次 erase 常超时掉出升级模式）', async () => {
	class FlakyErasePort extends MockDevicePort {
		constructor(options) {
			super(options);
			this.eraseFailuresLeft = 1;
			this.syncCount = 0;
			const original = this._bootloader.bind(this);
			this._bootloader = (frame) => {
				if (frame.id === 0x128) this.syncCount++;
				return original(frame);
			};
		}

		_bootData(id, data) {
			const state = this.bootCmd;
			if (this.eraseFailuresLeft > 0 && id === CMD.ERASE_MEMORY && state && state.phase === 'list') {
				// 只吞掉 erase:end 的 ACK：客户端会超时，然后重新 SYNC
				this.eraseFailuresLeft--;
				this.bootCmd = null;
				return;
			}
			return super._bootData(id, data);
		}
	}

	const port = new FlakyErasePort({ node: 1, params: DEMO_PARAMS });
	port.mode = 'bootloader';
	const image = Uint8Array.from({ length: 64 }, (_, i) => (i * 3) & 0xff);
	const logs = [];
	const result = await upgradeFirmware({
		port, segments: [{ address: APP_BASE, data: image }],
		eraseTimeout: 300, eraseAttempts: 2,
		onLog: (kind, text) => logs.push(`${kind}: ${text}`),
	});
	assert.equal(result.bytes, 64);
	assert.equal(port.eraseFailuresLeft, 0, '第一次擦除必须失败过');
	assert.ok(port.syncCount >= 2, '擦除失败后必须重新握手（SYNC 次数 ' + port.syncCount + '）');
	assert.ok(logs.some((line) => line.includes('重新握手后重试擦除')));
	assert.deepEqual(port.readMemory(APP_BASE, 64), image);
});

test('bootloader 不在线时报可读错误', async () => {
	const port = new MockDevicePort({ node: 1, params: DEMO_PARAMS });
	// 停在 app 模式：11-bit SYNC 没有应答
	port.mode = 'app';
	port._bootloader = () => {};
	await assert.rejects(
		() => upgradeFirmware({ port, segments: [{ address: APP_BASE, data: new Uint8Array(16) }] }),
		/连不上 bootloader/);
});

test('变砖恢复：SYNC 循环能命中', async () => {
	const port = new MockDevicePort({ node: 1, params: DEMO_PARAMS });
	port.mode = 'bootloader';
	const ok = await recoverLoop({ port, seconds: 2, onLog: () => {} });
	assert.equal(ok, true);
});

test('bootloader 帧走 11-bit 标准帧', async () => {
	const { Bootloader } = await import('../js/core/ota.js');
	const port = new MockDevicePort({ node: 1, params: DEMO_PARAMS });
	const seen = [];
	port.subscribe((frame) => seen.push({ id: frame.id, extended: frame.extended }));
	const boot = new Bootloader(port);
	assert.equal(await boot.ping(500), true);
	assert.equal(seen[0].id, 0x128);
	assert.equal(seen[0].extended, false);
	boot.close();
});

test('GO 后控制器 USB CDC 断开按已跳转处理；独立适配器超时仍报错', async () => {
	const closed = {
		isOpen: true,
		sent: [],
		subscribe() { return () => {}; },
		sendFrame(id, data) {
			this.sent.push({ id, data: [...data] });
			this.isOpen = false; // bootloader 发完 ACK 就断开 D+
			return Promise.resolve();
		},
	};
	const boot = new Bootloader(closed, { timeout: 30 });
	await boot.go(APP_BASE); // 不抛错
	assert.equal(closed.sent[0].id, CMD.GO);
	boot.close();

	const staysOpen = {
		isOpen: true,
		subscribe() { return () => {}; },
		sendFrame() { return Promise.resolve(); },
	};
	const boot2 = new Bootloader(staysOpen, { timeout: 20 });
	await assert.rejects(() => boot2.go(APP_BASE), /超时/);
	boot2.close();
});
