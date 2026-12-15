// 端到端：假设备 → SLCAN 帧 → CyberBus → EndpointClient → Device / scan / motion。
import test from 'node:test';
import assert from 'node:assert/strict';

import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { MockDevicePort } from '../js/core/mock.js';
import { scanBus } from '../js/core/scan.js';
import { MotionSession } from '../js/core/motion.js';

// 与 tools/rmc/tests/fake_device.py 的 PARAMS 对齐（含 8 字节端点与只写端点）
const TEST_PARAMS = [
	{ id: 10, name: 'config.f', type: 'float', access: 'rw', value: 3.5, persist: true },
	{ id: 11, name: 'config.u64', type: 'uint64', access: 'rw', value: 0x0102030405060708n },
	{ id: 12, name: 'config.i8', type: 'int8', access: 'rw', value: -7 },
	{ id: 13, name: 'config.b', type: 'bool', access: 'rw', value: true, persist: true },
	{ id: 14, name: 'config.wo', type: 'float', access: 'w', value: 0 },
	{ id: 15, name: 'telemetry.t', type: 'float', access: 'r', value: 1.25 },
	{ id: 16, name: 'system.prefs_loaded', type: 'bool', access: 'r', value: true },
	{ id: 17, name: 'system.prefs_sequence', type: 'uint32', access: 'r', value: 5 },
	{ id: 30, name: 'system.serial_number', type: 'uint64', access: 'r', value: 0x0123456789abcdefn },
	{ id: 20, name: 'action.save', type: 'function', access: 'w' },
	{ id: 21, name: 'action.reset_config', type: 'function', access: 'w' },
	{ id: 22, name: 'action.erase_config', type: 'function', access: 'w' },
];

async function openDevice(options = {}) {
	const { connect = true, ...mockOptions } = options;
	const port = new MockDevicePort({ node: 1, params: TEST_PARAMS, ...mockOptions });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	if (connect) await device.connect();
	return { port, bus, device };
}

test('描述符下载与 CRC 校验', async () => {
	const { bus, device, port } = await openDevice();
	assert.equal(device.endpoints.length, TEST_PARAMS.length);
	assert.equal(device.crc, port.descriptorCrc);
	assert.equal(device.byName.get('config.u64').type, 'uint64');
	assert.ok(device.byName.get('action.save').type === 'function');
	await bus.close();
});

test('描述符分片丢失会重试；重复帧被忽略', async () => {
	const { bus, device } = await openDevice({ duplicateChunk: 2 });
	assert.equal(device.endpoints.length, TEST_PARAMS.length);
	await bus.close();

	// dropChunk 会让第一遍失败，重试（每次仍丢）最终报错
	const broken = await openDevice({ connect: false, dropChunk: 3 });
	await assert.rejects(() => broken.device.fetchDescriptor(), /描述符/);
	await broken.bus.close();
});

test('标量读写：float / 8 字节 / bool / 限幅', async () => {
	const { bus, device } = await openDevice();
	assert.equal(await device.read('config.f'), 3.5);
	assert.equal(await device.read('config.u64'), 0x0102030405060708n);
	assert.equal(await device.read('config.i8'), -7);

	assert.equal(await device.write('config.f', 4.25), 4.25);
	assert.equal(await device.read('config.f'), 4.25);

	// uint64 在 Classic 下必须分两帧写（>4 字节）
	const big = 0x1122334455667788n;
	assert.equal(await device.write('config.u64', big), big);

	assert.equal(await device.write('config.b', false), false);
	assert.equal(await device.read('config.b'), false);

	// 只写端点：读要报错
	await assert.rejects(() => device.read('config.wo'), /只写/);
	// 只读端点：写要报错
	await assert.rejects(() => device.write('telemetry.t', 1), /只读/);
	await bus.close();
});

test('限幅由设备执行，写回值反映真实结果', async () => {
	const { bus, device } = await openDevice({
		params: [{ id: 1, name: 'config.i_max', type: 'float', access: 'rw', value: 6, min: 0, max: 12 }],
	});
	assert.equal(await device.write('config.i_max', 99), 12);
	assert.equal(await device.write('config.i_max', -5), 0);
	await bus.close();
});

test('动作端点：call 执行，读参数不会误触发', async () => {
	const { bus, device } = await openDevice();
	assert.equal(await device.read('system.prefs_sequence'), 5);
	await device.call('action.save');
	assert.equal(await device.read('system.prefs_sequence'), 6);
	await assert.rejects(() => device.read('action.save'), /动作端点/);
	await assert.rejects(() => device.call('config.f'), /不是动作端点/);
	await bus.close();
});

test('并发读走同一条事务队列，应答不会串台', async () => {
	const { bus, device } = await openDevice();
	const names = ['config.f', 'config.u64', 'config.i8', 'telemetry.t', 'system.serial_number'];
	const expected = new Map([
		['config.f', 3.5], ['config.u64', 0x0102030405060708n], ['config.i8', -7],
		['telemetry.t', 1.25], ['system.serial_number', 0x0123456789abcdefn],
	]);
	const results = await Promise.all(
		Array.from({ length: 20 }, (_, i) => device.read(names[i % names.length])));
	for (let i = 0; i < results.length; i++) {
		assert.deepEqual(results[i], expected.get(names[i % names.length]), names[i % names.length]);
	}
	await bus.close();
});

test('备份 / 恢复（dry-run 与真写）', async () => {
	const { bus, device } = await openDevice();
	assert.equal(await device.write('config.f', 1.5), 1.5);
	const backup = await device.backup();
	assert.equal(backup.format, 'rmc-backup');
	assert.equal(backup.values['config.f'], 1.5);
	assert.equal(backup.values['config.b'], true);
	assert.ok(!('telemetry.t' in backup.values));

	await device.write('config.f', 9.75);
	await device.write('config.b', false);
	const diff = await device.restore(backup, { dryRun: true });
	assert.equal(diff.find((r) => r.name === 'config.f').status, '将写入');

	const results = await device.restore(backup);
	assert.equal(results.find((r) => r.name === 'config.f').status, '已写入');
	assert.equal(await device.read('config.f'), 1.5);
	assert.equal(await device.read('config.b'), true);

	// 恢复一份当前值：全部“相同”
	const again = await device.restore(backup);
	assert.ok(again.every((r) => r.status === '相同'));
	await bus.close();
});

test('描述符整块投递（一个串口块里几十帧）不会丢帧', async () => {
	const { bus, device } = await openDevice({ burst: true });
	assert.equal(device.endpoints.length, TEST_PARAMS.length);
	assert.deepEqual(await device.read('config.u64'), 0x0102030405060708n);
	await bus.close();
});

test('CSP 位置是绝对的：软限位 0/0 时报告“不限位”', async () => {
	const params = TEST_PARAMS.concat([
		{ id: 2, name: 'config.p_max', type: 'float', access: 'rw', value: 0 },
		{ id: 3, name: 'config.v_max', type: 'float', access: 'rw', value: 30 },
		{ id: 4, name: 'config.gr', type: 'float', access: 'rw', value: 9 },
		{ id: 1, name: 'config.i_max', type: 'float', access: 'rw', value: 12 },
		{ id: 5, name: 'config.p_min', type: 'float', access: 'rw', value: 0 },
	]);
	const port = new MockDevicePort({ node: 1, params });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	const motion = new MotionSession(bus, 1);
	const ranges = await motion.loadRanges(device);
	assert.equal(ranges.posLimited, false, 'p_max/p_min 都是 0 → 不限位');
	assert.equal(ranges.iMax, 12);
	assert.equal(ranges.gr, 9);

	// 配了真实软限位时按实测报告
	await device.write('config.p_max', 6.28);
	await device.write('config.p_min', -6.28);
	const limited = await motion.loadRanges(device);
	assert.equal(limited.posLimited, true);
	assert.ok(Math.abs(limited.posMin - -6.28) < 1e-5);
	motion.dispose();
	await bus.close();
});

test('总线扫描：发现节点与心跳', async () => {
	const port = new MockDevicePort({ node: 3, params: TEST_PARAMS, heartbeatMs: 20 });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const nodes = await scanBus(bus, 0.3);
	assert.ok(nodes.has(3));
	const node = nodes.get(3);
	assert.ok(node.total > 0);
	assert.ok(node.heartbeat);
	assert.equal(node.heartbeat.axisState, 1);
	await bus.close();
});

test('运动：使能 + CSP 帧会回 MIT 响应', async () => {
	const params = TEST_PARAMS.concat([
		{ id: 2, name: 'config.p_max', type: 'float', access: 'rw', value: 0 },
		{ id: 3, name: 'config.v_max', type: 'float', access: 'rw', value: 30 },
		{ id: 4, name: 'config.gr', type: 'float', access: 'rw', value: 9 },
		{ id: 1, name: 'config.i_max', type: 'float', access: 'rw', value: 12 },
	]);
	const port = new MockDevicePort({ node: 1, params, heartbeatMs: 20 });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	const motion = new MotionSession(bus, 1);
	await motion.loadRanges(device);
	assert.equal(motion.ranges.curMax, 108);

	motion.startMotor();
	await new Promise((r) => setTimeout(r, 60));
	assert.equal(port.axisState, 8);

	motion.startLoop({ mode: 'csp', positionRev: 0.5, velLimitRpm: 30, curLimitA: 4 }, 100);
	await new Promise((r) => setTimeout(r, 120));
	motion.stopLoop();
	const status = motion.status();
	assert.ok(status.alive);
	assert.ok(Math.abs(status.posRad - Math.PI) < 0.05, 'pos=' + status.posRad);
	assert.equal(status.mode, 'position');
	motion.dispose();
	await bus.close();
});

test('停止与急停', async () => {
	const port = new MockDevicePort({ node: 1, params: TEST_PARAMS, heartbeatMs: 20 });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const motion = new MotionSession(bus, 1);
	await motion.startMotor();
	await new Promise((r) => setTimeout(r, 30));
	assert.equal(port.axisState, 8);
	await motion.stopMotor();
	await new Promise((r) => setTimeout(r, 30));
	assert.equal(port.axisState, 1);
	await motion.estop();
	await new Promise((r) => setTimeout(r, 30));
	assert.equal(port.err, 1);
	motion.dispose();
	await bus.close();
});
