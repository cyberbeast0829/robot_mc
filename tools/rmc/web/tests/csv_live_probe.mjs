// 真机验证：CSV 运行中改目标速度是否立即生效（不经浏览器，直接下发帧）。
//
//   node tools/rmc/web/tests/csv_live_probe.mjs COM7
//
// 流程：使能 → CSV 20 RPM 跑 1.2 s → 改成 -20 RPM 再跑 1.2 s → 停止 → 失能。
// 全程只读 telemetry.velocity，不写 flash、不进 bootloader。
import { spawn } from 'node:child_process';
import { SlcanPort } from '../js/core/slcan.js';
import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { MotionSession } from '../js/core/motion.js';

const COM = process.argv[2] || 'COM7';
const PYTHON = process.env.PYTHON || '.venv/Scripts/python.exe';

function makeSerial() {
	const child = spawn(PYTHON, ['tools/rmc/web/tests/bridge.py', COM], { cwd: process.cwd() });
	child.stderr.on('data', (d) => process.stderr.write('[bridge] ' + d));
	let controller;
	const readable = new ReadableStream({ start(c) { controller = c; } });
	child.stdout.on('data', (d) => {
		try { controller.enqueue(new Uint8Array(d)); } catch { /* closed */ }
	});
	const writable = new WritableStream({ write(chunk) { child.stdin.write(Buffer.from(chunk)); } });
	return {
		readable, writable,
		async open() {},
		async close() { child.stdin.end(); child.kill(); },
	};
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

const serial = makeSerial();
const port = new SlcanPort(serial, { log: (kind, text) => console.log(`[${kind}] ${text}`) });
let motion;
let bus;
try {
	await port.open({ bitrate: 1000000 });
	bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	console.log(`描述符 OK：${device.endpoints.length} 个 endpoint`);
	motion = new MotionSession(bus, 1);
	await motion.loadRanges(device);
	console.log('ranges:', JSON.stringify(motion.ranges));

	const en = await motion.enable();
	console.log('使能:', en.ok, en.message);
	if (!en.ok) throw new Error('使能失败');

	const mode = Number(await device.write('config.input_mode', 2));
	console.log('config.input_mode =', mode);

	// 目标用函数给出：与网页版 "readTarget" 一样，每拍重新读
	let wanted = 20;
	motion.startLoop(() => ({ mode: 'csv', velocityRpm: wanted, curLimitA: 3 }), 50);
	await sleep(1300);
	const v1 = motion.status().velRpm;
	wanted = -20;
	await sleep(1300);
	const v2 = motion.status().velRpm;
	motion.stopLoop();
	console.log(`20 RPM → 实测 ${v1.toFixed(2)} RPM；-20 RPM → 实测 ${v2.toFixed(2)} RPM`);
	console.log(Math.sign(v1) > 0 && Math.sign(v2) < 0 ? 'PASS：运行中改目标立即生效' : 'FAIL：目标没有跟着变');
} catch (error) {
	console.error('ERR', error.message);
	process.exitCode = 1;
} finally {
	try { await motion?.stopMotor(); } catch { /* ignore */ }
	try { await bus?.close(); } catch { /* ignore */ }
	await sleep(200);
}
