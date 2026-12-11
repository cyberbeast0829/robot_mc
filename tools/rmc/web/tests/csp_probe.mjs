// CSP 受控实验（会动电机！）：
//   node tools/rmc/web/tests/csp_probe.mjs COM7 [delta_turns] [vel_rpm] [amps]
// 目标 = 当前实测位置 + delta（默认 0.05 圈），速度限 10 RPM、电流 2 A，1.2 s 后 STOP。
import { spawn } from 'node:child_process';
import { SlcanPort } from '../js/core/slcan.js';
import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { MotionSession } from '../js/core/motion.js';

const COM = process.argv[2] || 'COM7';
const DELTA = Number(process.argv[3] ?? 0.05);
const RPM = Number(process.argv[4] ?? 10);
const AMPS = Number(process.argv[5] ?? 2);
const PYTHON = process.env.PYTHON || '.venv/Scripts/python.exe';

const child = spawn(PYTHON, ['tools/rmc/web/tests/bridge.py', COM], { cwd: process.cwd() });
let ctrl;
const readable = new ReadableStream({ start(c) { ctrl = c; } });
child.stdout.on('data', (d) => { try { ctrl.enqueue(new Uint8Array(d)); } catch { /* */ } });
const writable = new WritableStream({ write(c) { child.stdin.write(Buffer.from(c)); } });
const serial = { readable, writable, open: async () => {}, close: async () => { child.stdin.end(); child.kill(); } };

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const port = new SlcanPort(serial, { log: (k, t) => { if (k === 'err' || k === 'warn') console.log(`[${k}] ${t}`); } });

try {
	await port.open({ bitrate: 1000000 });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	const motion = new MotionSession(bus, 1, { log: (k, t) => console.log(`[${k}] ${t}`) });
	const ranges = await motion.loadRanges(device);
	console.log('ranges', JSON.stringify(ranges));

	const read = async (name) => {
		try { return await device.read(name); } catch { return NaN; }
	};
	const state = async () => ({
		pos: await read('telemetry.position'),
		mode: await read('telemetry.mode'),
		p_des: await read('telemetry.p_des'),
		cmd_p_des: await read('command.p_des'),
		pos_err: await read('telemetry.pos_err'),
		v_setpoint: await read('telemetry.v_setpoint'),
		vel_integral: await read('telemetry.vel_integral'),
		i_q: await read('telemetry.i_q'),
		fault: await read('telemetry.fault'),
		gate: await read('telemetry.gate_drive'),
	});

	const before = await state();
	console.log('BEFORE', JSON.stringify(before));
	const targetRev = before.pos / (2 * Math.PI) + DELTA;
	console.log(`目标 ${targetRev.toFixed(4)} 输出圈（= ${(targetRev * 360).toFixed(1)}°）`);

	motion.startLoop({ mode: 'csp', positionRev: targetRev, velLimitRpm: RPM, curLimitA: AMPS }, 20);
	for (let i = 0; i < 6; i++) {
		await sleep(200);
		const s = await state();
		console.log(`t=${((i + 1) * 0.2).toFixed(1)}s pos=${s.pos.toFixed(4)} p_des=${s.p_des.toFixed(4)} `
			+ `pos_err=${s.pos_err.toFixed(4)} v_set=${s.v_setpoint.toFixed(4)} i_q=${s.i_q.toFixed(3)} mode=${s.mode}`);
	}
	motion.stopLoop();
	await motion.stopMotor();
	await sleep(300);
	console.log('AFTER ', JSON.stringify(await state()));
	motion.dispose();
	await bus.close();
} finally {
	await serial.close();
	setTimeout(() => process.exit(0), 200);
}
