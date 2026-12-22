// 参数页常用动作（校准 / 保存到 flash）的判定逻辑：
// 成败靠读状态（telemetry.mode + config.pre_calibrated / system.prefs_sequence），
// 不依赖 action 的应答。
import test from 'node:test';
import assert from 'node:assert/strict';

import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { MockDevicePort } from '../js/core/mock.js';
import { runCalibration, runSaveFlash } from '../js/core/quick.js';

const PARAMS = [
	{ id: 1, name: 'telemetry.mode', type: 'uint8', access: 'r', value: 0 },
	{ id: 2, name: 'telemetry.gate_drive', type: 'bool', access: 'r', value: false },
	{ id: 3, name: 'telemetry.fault', type: 'uint32', access: 'r', value: 0 },
	{ id: 4, name: 'config.pre_calibrated', type: 'bool', access: 'rw', value: false },
	{ id: 5, name: 'system.prefs_sequence', type: 'uint32', access: 'r', value: 7 },
	{ id: 6, name: 'system.save_status', type: 'uint8', access: 'r', value: 0 },
	{ id: 10, name: 'action.calibrate', type: 'function', access: 'w' },
	{ id: 11, name: 'action.save', type: 'function', access: 'w' },
];

async function open(options = {}) {
	const port = new MockDevicePort({ node: 1, params: PARAMS, ...options });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	return { port, bus, device };
}

test('校准：模拟设备进入 CALIBRATION_MODE → 置 pre_calibrated → 报告成功', async () => {
	const { bus, device } = await open({ calibrationMs: 300 });
	const steps = [];
	const result = await runCalibration(device, {
		pollMs: 50, timeoutMs: 5000, startTimeoutMs: 2000,
		onProgress: (text) => steps.push(text),
	});
	assert.equal(result.ok, true, result.message);
	assert.match(result.message, /标定完成/);
	assert.ok(steps.some((s) => s.includes('标定中')), '进度里应出现"标定中"：' + steps.join(' | '));
	assert.equal(await device.read('config.pre_calibrated'), true);
	assert.equal(await device.read('system.prefs_sequence'), 8, '标定收尾会自动写 flash');
	await bus.close();
});

test('校准：不是 MENU_MODE 时不发动作', async () => {
	const { port, bus, device } = await open();
	port.values.set(1, 2);      // telemetry.mode = MOTOR_MODE
	const result = await runCalibration(device, { pollMs: 20, timeoutMs: 500 });
	assert.equal(result.ok, false);
	assert.match(result.message, /不是 MENU_MODE/);
	assert.equal(await device.read('config.pre_calibrated'), false, '不该启动标定');
	await bus.close();
});

test('校准：一直不启动（设备没进 CALIBRATION_MODE）会提前失败', async () => {
	const port = new MockDevicePort({ node: 1, params: PARAMS });
	// 复现"action 收下了但 FSM 没进标定"：动作不改变 telemetry.mode
	port._runAction = () => {};
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	try {
		const result = await runCalibration(device, {
			pollMs: 20, timeoutMs: 5000, startTimeoutMs: 300,
		});
		assert.equal(result.ok, false);
		assert.match(result.message, /等不到标定启动/);
	} finally {
		await bus.close();
	}
});

test('保存：prefs_sequence 递增才算成功', async () => {
	const { bus, device } = await open();
	const result = await runSaveFlash(device, { pollMs: 20, timeoutMs: 2000 });
	assert.equal(result.ok, true, result.message);
	assert.match(result.message, /序列号 7 → 8/);
	await bus.close();
});

test('保存：门极使能时直接拒绝（固件会跳过写 flash）', async () => {
	const { port, bus, device } = await open();
	port.values.set(2, true);   // telemetry.gate_drive = true
	const result = await runSaveFlash(device, { pollMs: 20, timeoutMs: 500 });
	assert.equal(result.ok, false);
	assert.match(result.message, /门极还在使能/);
	await bus.close();
});
