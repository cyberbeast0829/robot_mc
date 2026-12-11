// 只读探测：把运动相关的配置读出来（不改任何状态）。
//   node tools/rmc/web/tests/probe_config.mjs COM7
import { spawn } from 'node:child_process';
import { SlcanPort } from '../js/core/slcan.js';
import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';

const COM = process.argv[2] || 'COM7';
const PYTHON = process.env.PYTHON || '.venv/Scripts/python.exe';
const child = spawn(PYTHON, ['tools/rmc/web/tests/bridge.py', COM], { cwd: process.cwd() });
let controller;
const readable = new ReadableStream({ start(c) { controller = c; } });
child.stdout.on('data', (d) => { try { controller.enqueue(new Uint8Array(d)); } catch { /* */ } });
const writable = new WritableStream({ write(c) { child.stdin.write(Buffer.from(c)); } });
const serial = { readable, writable, open: async () => {}, close: async () => { child.stdin.end(); child.kill(); } };

const port = new SlcanPort(serial, { log: () => {} });
const NAMES = [
	'config.input_mode', 'command.mode', 'config.pos_gain', 'config.vel_gain',
	'config.vel_integrator_gain', 'config.vel_loop_prescaler', 'config.pos_loop_prescaler',
	'config.p_max', 'config.p_min', 'config.v_max', 'config.enable_vel_limit',
	'config.pre_calibrated', 'config.i_max', 'config.can_timeout', 'config.torque_lim',
	'config.enable_mtpa', 'config.dwell', 'config.loop_count', 'config.kt', 'config.gr',
	'aggregate', 'telemetry.position', 'telemetry.velocity', 'telemetry.gate_drive',
	'telemetry.calibration_state', 'telemetry.pos_err', 'telemetry.v_target',
	'telemetry.i_q_des', 'telemetry.ctrl_mode',
];
try {
	await port.open({ bitrate: 1000000 });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	for (const name of NAMES) {
		if (!device.byName.has(name)) { console.log(`${name.padEnd(32)} —（无此端点）`); continue; }
		try {
			const value = await device.read(name);
			console.log(`${name.padEnd(32)} ${typeof value === 'bigint' ? value : value}`);
		} catch (error) {
			console.log(`${name.padEnd(32)} ! ${error.message}`);
		}
	}
	await bus.close();
} finally {
	await serial.close();
	setTimeout(() => process.exit(0), 200);
}
