// 运动层：控制模式 ↔ 输入整形的配套规则、运行中实时改目标、闭环反馈判定。
import test from 'node:test';
import assert from 'node:assert/strict';

import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { MockDevicePort } from '../js/core/mock.js';
import { MotionSession, INPUT_MODE_RULES, pickInputMode } from '../js/core/motion.js';

const PARAMS = [
	{ id: 1, name: 'config.i_max', type: 'float', access: 'rw', value: 12 },
	{ id: 2, name: 'config.p_max', type: 'float', access: 'rw', value: 0 },
	{ id: 3, name: 'config.v_max', type: 'float', access: 'rw', value: 30 },
	{ id: 4, name: 'config.gr', type: 'float', access: 'rw', value: 9 },
];

test('输入整形规则：每种控制模式只接受配套的编号', () => {
	assert.deepEqual(INPUT_MODE_RULES.csp.allow, [1, 3, 5, 10]);
	assert.deepEqual(INPUT_MODE_RULES.csv.allow, [1, 2]);
	assert.deepEqual(INPUT_MODE_RULES.torque.allow, [1, 6]);
	assert.deepEqual(INPUT_MODE_RULES.current.allow, [1, 6]);

	// CSV + 位置滤波(3) → 自动改 2
	assert.deepEqual(pickInputMode('csv', 3), { value: 2, changed: true, allow: [1, 2] });
	// CSP + 速度斜坡(2) → 自动改 3
	assert.deepEqual(pickInputMode('csp', 2), { value: 3, changed: true, allow: [1, 3, 5, 10] });
	// CSP + S 曲线(10) → 保持 10
	assert.deepEqual(pickInputMode('csp', 10), { value: 10, changed: false, allow: [1, 3, 5, 10] });
	// 转矩 + 直线(1) → 保持 1（1 是公共的"直通"）
	assert.deepEqual(pickInputMode('torque', 1), { value: 1, changed: false, allow: [1, 6] });
	// 电流 + 梯形轨迹(5) → 自动改 6
	assert.deepEqual(pickInputMode('current', 5), { value: 6, changed: true, allow: [1, 6] });
	// 未知模式不动
	assert.equal(pickInputMode('nope', 2), null);
});

test('运行中改目标立即生效（target 传函数，不用重启循环）', async () => {
	const port = new MockDevicePort({ node: 1, params: PARAMS, heartbeatMs: 20 });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	const motion = new MotionSession(bus, 1);
	await motion.loadRanges(device);

	await motion.startMotor();
	await new Promise((r) => setTimeout(r, 60));

	let wantedRpm = 30;
	motion.startLoop(() => ({ mode: 'csv', velocityRpm: wantedRpm, curLimitA: 4 }), 200);
	await new Promise((r) => setTimeout(r, 120));
	const firstVel = port.vel;
	assert.ok(Math.abs(firstVel - (30 * 2 * Math.PI / 60)) < 1e-3, 'vel=' + firstVel);

	// 循环还在跑，只改"界面上的"值
	wantedRpm = -120;
	await new Promise((r) => setTimeout(r, 120));
	const secondVel = port.vel;
	assert.ok(Math.abs(secondVel - (-120 * 2 * Math.PI / 60)) < 1e-3, 'vel=' + secondVel);
	assert.equal(motion.lastSent.velocityRpm, -120);
	motion.stopLoop();
	motion.dispose();
	await bus.close();
});

test('闭环反馈判定：优先心跳，失能后立刻变 false', async () => {
	const port = new MockDevicePort({ node: 1, params: PARAMS, heartbeatMs: 20 });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	const motion = new MotionSession(bus, 1);
	await motion.loadRanges(device);

	// 菜单态：心跳 axisState=1 → 未闭环
	await new Promise((r) => setTimeout(r, 60));
	assert.equal(motion.enabledFeedback(), false);
	assert.equal(motion.loopActive(), false);

	await motion.startMotor();
	await new Promise((r) => setTimeout(r, 60));
	assert.equal(motion.enabledFeedback(), true);
	assert.equal(motion.loopActive(), true);

	motion.startLoop({ mode: 'csv', velocityRpm: 10, curLimitA: 2 }, 100);
	await new Promise((r) => setTimeout(r, 120));
	assert.equal(motion.enabledFeedback(), true);

	// 失能：最后一帧 MIT 响应还在 1.5 s 有效期内，但心跳已经说 axisState=1
	await motion.stopMotor();
	motion.stopLoop();
	await new Promise((r) => setTimeout(r, 80));
	assert.equal(motion.enabledFeedback(), false);
	assert.equal(motion.loopActive(), false, '失能后 loopActive 必须立刻变 false');
	motion.dispose();
	await bus.close();
});
