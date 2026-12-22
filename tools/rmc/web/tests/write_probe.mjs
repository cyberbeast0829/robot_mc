// 真机诊断：写任意端点，打印 0x21/0x24/0x25 的收发帧。
//
//   node tools/rmc/web/tests/write_probe.mjs COM7 config.p_max 6
//   node tools/rmc/web/tests/write_probe.mjs COM7 config.input_mode 3
import { spawn } from 'node:child_process';
import { SlcanPort } from '../js/core/slcan.js';
import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { cbIdFields } from '../js/core/cb.js';

const COM = process.argv[2] || 'COM7';
const EPNAME = process.argv[3] || 'config.input_mode';
const VALUE = process.argv[4];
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

const hex = (u8) => [...u8].map((b) => b.toString(16).padStart(2, '0')).join(' ');
const port = new SlcanPort(makeSerial(), { log: (k, t) => { if (k === 'err') console.log(`[${k}] ${t}`); } });
let bus;
try {
	await port.open({ bitrate: 1000000 });
	bus = new CyberBus(port, { masterId: 0xfe });
	const device = new Device(bus, 1);
	await device.connect();
	const ep = device.byName.get(EPNAME);
	console.log(`${EPNAME}: id=${ep.id} type=${ep.type} access=${ep.access}`);

	const before = await device.read(EPNAME);
	console.log('读 =', before);
	const target = VALUE === undefined ? before : Number(VALUE);

	const interesting = new Set([0x21, 0x24, 0x25]);
	let on = false;
	const t0 = Date.now();
	port.subscribe((frame) => {
		if (!on) return;
		const f = cbIdFields(frame.id);
		if (!interesting.has(f.msgtype)) return;
		console.log(`[rx t+${String(Date.now() - t0).padStart(4)}] 0x${(frame.id >>> 0).toString(16)}`
			+ ` mt0x${f.msgtype.toString(16)} ${f.src}->${f.dest} seq${f.seq} [${hex(frame.data)}]`);
	});
	const origSendFrame = port.sendFrame.bind(port);
	port.sendFrame = (id, data, opts) => {
		if (on) {
			const f = cbIdFields(id);
			if (interesting.has(f.msgtype)) {
				console.log(`[tx t+${Date.now() - t0}] 0x${(id >>> 0).toString(16)}`
					+ ` mt0x${f.msgtype.toString(16)} ${f.src}->${f.dest} seq${f.seq} [${hex(data)}]`);
			}
		}
		return origSendFrame(id, data, opts);
	};
	// 原始 SLCAN 行（判断是固件发错、还是适配器/编解码错）
	const origOnLine = port._onLine.bind(port);
	port._onLine = (line) => {
		if (on && line.length > 10) console.log(`[line t+${String(Date.now() - t0).padStart(4)}] ${JSON.stringify(line)}`);
		return origOnLine(line);
	};

	on = true;
	try {
		await device.write(EPNAME, target, { verify: false });
		console.log(`写 ${target}：ACK 到了`);
	} catch (error) {
		console.log(`写 ${target} 失败：${error.message}`);
	}
	await new Promise((r) => setTimeout(r, 500));
	on = false;
	console.log('读回 =', await device.read(EPNAME));
	if (before !== target) {
		try { await device.write(EPNAME, before); } catch (e) { console.log('还原失败：', e.message); }
		console.log('已还原 =', await device.read(EPNAME));
	}
} catch (error) {
	console.error('ERR', error.message);
	process.exitCode = 1;
} finally {
	try { await bus?.close(); } catch { /* ignore */ }
	await new Promise((r) => setTimeout(r, 200));
}
