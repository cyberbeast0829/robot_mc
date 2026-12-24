// 运动层：控制模式 ↔ 输入整形的配套规则、运行中实时改目标、闭环反馈判定。
import test from 'node:test';
import assert from 'node:assert/strict';

import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { MockDevicePort, DEMO_PARAMS } from '../js/core/mock.js';
import {
	MotionSession, INPUT_MODE_RULES, pickInputMode, isMitPositionInRange,
} from '../js/core/motion.js';

const PARAMS = [
	{ id: 1, name: 'config.i_max', type: 'float', access: 'rw', value: 12 },
	{ id: 2, name: 'config.p_max', type: 'float', access: 'rw', value: 0 },
	{ id: 3, name: 'config.v_max', type: 'float', access: 'rw', value: 30 },
	{ id: 4, name: 'config.gr', type: 'float', access: 'rw', value: 9 },
	{ id: 5, name: 'config.kt', type: 'float', access: 'r', value: 0.0334 },
];

test('输入整形规则：每种控制模式只接受配套的编号', () => {
	assert.deepEqual(INPUT_MODE_RULES.csp.allow, [1, 3, 5, 10]);
	assert.deepEqual(INPUT_MODE_RULES.csv.allow, [1, 2]);
	assert.deepEqual(INPUT_MODE_RULES.torque.allow, [1, 6]);
	assert.deepEqual(INPUT_MODE_RULES.current.allow, [1, 6]);
	assert.deepEqual(INPUT_MODE_RULES.mit.allow, [1, 6, 9]);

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
	// MIT + 位置滤波(3) → 自动改 9；保留力矩斜坡 6（可配 torque_ramp_rate）
	assert.deepEqual(pickInputMode('mit', 3), { value: 9, changed: true, allow: [1, 6, 9] });
	assert.deepEqual(pickInputMode('mit', 6), { value: 6, changed: false, allow: [1, 6, 9] });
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
	assert.ok(Math.abs(motion.ranges.kt - 0.0334) < 1e-6);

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

test('MIT 命令走 0x00 帧并按线上量程编码', async () => {
	const port = new MockDevicePort({ node: 1, params: DEMO_PARAMS });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const motion = new MotionSession(bus, 1);
	motion.startLoop({
		mode: 'mit', positionRev: 0.1, mitVelocityRad: 0.5,
		mitKp: 20, mitKd: 0.2, mitTorqueNm: 0.3,
	}, 100);
	await new Promise((r) => setTimeout(r, 120));
	motion.stopLoop();
	assert.equal(port.target.mode, 'mit');
	assert.equal(port.controlMode, 4);
	assert.ok(Math.abs(port.pos - 0.2 * Math.PI) < 0.01, 'pos=' + port.pos);
	assert.ok(Math.abs(port.vel - 0.5) < 0.03, 'vel=' + port.vel);
	const status = motion.status();
	assert.equal(status.mode, 'mit');
	assert.ok(status.alive);
	motion.dispose();
	await bus.close();
});

test('MIT 线上量程：v_max / kp_max / kd_max / mit_tau_max 为 0 时按固件回退', async () => {
	const params = [
		{ id: 1, name: 'config.i_max', type: 'float', access: 'rw', value: 6 },
		{ id: 2, name: 'config.p_max', type: 'float', access: 'rw', value: 0 },
		{ id: 3, name: 'config.v_max', type: 'float', access: 'rw', value: 0 },
		{ id: 4, name: 'config.gr', type: 'float', access: 'rw', value: 9 },
		{ id: 5, name: 'config.kt', type: 'float', access: 'r', value: 0.0334 },
		{ id: 6, name: 'config.kp_max', type: 'float', access: 'rw', value: 0 },
		{ id: 7, name: 'config.kd_max', type: 'float', access: 'rw', value: 0 },
		{ id: 8, name: 'config.mit_tau_max', type: 'float', access: 'rw', value: 0 },
	];
	const port = new MockDevicePort({ node: 1, params });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	const motion = new MotionSession(bus, 1);
	const ranges = await motion.loadRanges(device);
	assert.equal(ranges.velMax, 30, 'CSV/UI 仍用保守回退量程');
	assert.equal(ranges.mitVelMax, 1, 'MIT 帧速度满量程按固件回退 1 rad/s');
	assert.equal(ranges.kpMax, 1);
	assert.equal(ranges.kdMax, 1);
	assert.ok(Math.abs(ranges.tauMax - 6 * 0.0334 * 9) < 1e-3);
	motion.dispose();
	await bus.close();
});

test('ranges 加载前的心跳缓存按 GR 修正前会污染位置；loadRanges 之后必须清掉', async () => {
	const port = new MockDevicePort({ node: 1, params: DEMO_PARAMS, heartbeatMs: 20 });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	const motion = new MotionSession(bus, 1);
	// 此时 ranges.gr 还没读回来（默认 1），mock 发的是电机端 turns，会被放大 GR 倍。
	await new Promise((r) => setTimeout(r, 80));
	const before = motion.status();
	assert.ok(Math.abs(before.posRad - 0.42 * 9) < 0.2, 'before=' + before.posRad);
	const ranges = await motion.loadRanges(device);
	assert.equal(ranges.gr, 9);
	assert.equal(motion.status().alive, false, '旧量程解出来的缓存不能留给 seedTarget');
	await new Promise((r) => setTimeout(r, 80));
	const after = motion.status();
	assert.ok(after.alive);
	assert.ok(Math.abs(after.posRad - 0.42) < 0.05, 'after=' + after.posRad);
	motion.dispose();
	await bus.close();
});

test('MIT 定位量程校验：超范围必须拒绝而不是交给编码器夹紧', () => {
	assert.equal(isMitPositionInRange(12.5, 12.5), true);
	assert.equal(isMitPositionInRange(-12.5, 12.5), true);
	assert.equal(isMitPositionInRange(18.8495, 12.5), false);
	assert.equal(isMitPositionInRange(12.500001, 12.5), false);
	assert.equal(isMitPositionInRange(NaN, 12.5), false);
	assert.equal(isMitPositionInRange(0, 0), false);
});

test('MIT 响应的位置在边界像素是真饱和：无新鲜实测时不能当真实多圈位置', () => {
	const bus = { subscribe: () => () => {} };
	const motion = new MotionSession(bus, 1);
	// p_max=0 → posMax=12.5 rad = 1.98944 圈；转出这个范围后 16 位字段只能停在边界。
	motion.last.rsp = {
		mode: 5, pos: 12.5, posClipped: true, vel: 0, current: 0, errName: 'none', motTemp: 30, mosTemp: 30,
	};
	motion.last.ts = Date.now();
	let status = motion.status();
	assert.ok(Number.isNaN(status.posRad));
	assert.equal(status.posStale, true);
	// telemetry.position 是无饱和的 float32 输出轴 rad，界面每 100 ms 读一次。
	motion.setMeasuredPosition(123.456);
	assert.equal(motion.status().posRad, 123.456);
	// 过期实测不能继续当当前位置（安全逻辑用它生成停稳 p_des）。
	motion.measuredPosition.ts = Date.now() - 1000;
	status = motion.status();
	assert.ok(Number.isNaN(status.posRad));
	assert.equal(status.posStale, true);
	assert.ok(Number.isNaN(motion.getMeasuredPosition()));
	// 非边界像素仍可解码（不超过饱和边界）。
	motion.last.rsp = { ...motion.last.rsp, pos: 1.25, posClipped: false };
	assert.equal(motion.status().posRad, 1.25);
	motion.dispose();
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
