// 真机自检：用真实 COM 口跑一遍 SlcanPort / CyberBus / Device（不需要浏览器）。
//
//   node tools/rmc/web/tests/real_device_smoke.mjs COM7
//
// 桥接件是 tests/bridge.py（pyserial 把 COM 口接到 stdin/stdout），本脚本 spawn 它，
// 再用一个 WebSerial 形状的对象喂给浏览器端同一份代码。
//
// 只做读和"把 config.i_max 写回原值"：不改设备状态、不写 flash、不进 bootloader。
import { spawn } from 'node:child_process';
import { SlcanPort } from '../js/core/slcan.js';
import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { scanBus } from '../js/core/scan.js';
import { cbMsgName } from '../js/core/cb.js';

const COM = process.argv[2] || 'COM7';
const PYTHON = process.env.PYTHON || '.venv/Scripts/python.exe';

function makeSerial() {
	const child = spawn(PYTHON, ['tools/rmc/web/tests/bridge.py', COM], { cwd: process.cwd() });
	child.stderr.on('data', (d) => process.stderr.write('[bridge] ' + d));
	let controller;
	const readable = new ReadableStream({ start(c) { controller = c; } });
	child.stdout.on('data', (d) => {
		if (process.env.RAW) process.stdout.write('[raw] ' + JSON.stringify(d.toString('latin1')) + '\n');
		try { controller.enqueue(new Uint8Array(d)); } catch { /* closed */ }
	});
	const writable = new WritableStream({ write(chunk) { child.stdin.write(Buffer.from(chunk)); } });
	return {
		readable, writable,
		async open() {},
		async close() { child.stdin.end(); child.kill(); },
	};
}

const serial = makeSerial();
const port = new SlcanPort(serial, { log: (kind, text) => console.log(`[${kind}] ${text}`) });
const t0 = Date.now();
try {
	await port.open({ bitrate: 1000000 });
	console.log(`打开成功：${port.describe()}（${Date.now() - t0} ms，命令应答=${port.channelAck ? '有' : '无'}）`);

	const bus = new CyberBus(port, { masterId: 0xfe });
	if (process.env.RAW) {
		bus.subscribe((fields, data) => {
			if (bus.rxFrames < 12) console.log('[rx]', cbMsgName(fields.msgtype), 'src', fields.src, 'dest', fields.dest, data.length);
		});
	}
	const device = new Device(bus, 1);
	await device.connect();
	console.log(`描述符 OK：${device.endpoints.length} 个 endpoint，CRC 0x${(device.crc & 0xffff).toString(16).toUpperCase()}`);

	const info = await device.info();
	console.log('device.info():', JSON.stringify(info));

	const before = await device.read('config.i_max');
	const after = await device.write('config.i_max', before);
	console.log(`config.i_max ${before} → 写回 ${after}`);

	const nodes = await scanBus(bus, 2.0);
	for (const [src, node] of nodes) {
		const hb = node.heartbeat;
		console.log(`节点 ${src}：${node.total} 帧，心跳 ${hb ? `state=${hb.axisState} mode=${hb.controlMode} ${hb.motTemp.toFixed(1)}C` : '无'}`);
	}
	await bus.close();
	console.log('全流程通过');
} catch (error) {
	console.log(`失败（${Date.now() - t0} ms）：${error.message}`);
	process.exitCode = 1;
} finally {
	await serial.close();
	setTimeout(() => process.exit(process.exitCode || 0), 200);
}
