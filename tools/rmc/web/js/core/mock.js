// 假设备：在 SLCAN 帧层面复刻固件行为（CYBERBEAST + OpenBootloader）。
// 用途：
//   1) 网页「演示」模式，无硬件也能走通全部界面；
//   2) node 单测的端到端设备（和 tools/rmc/tests/fake_device.py 对齐）。

import { crc16 } from './crc.js';
import {
	CB_MSG, CB_PRI, CB_READ_MORE, CB_WRITE_MORE, cbId, cbIdFields,
	decodeValue, encodeValue, floatToUint, typeSize, unpackMitCmd,
} from './cb.js';
import { APP_BASE, ACK, CMD, NACK, SYNC_BYTE, SYNC_ID } from './ota.js';

const DEFAULT_RANGES = { posMax: 12.5, velMax: 30, curMax: 108, tauMax: 5 };

export function packMitRsp(ranges, { pos = 0, vel = 0, current = 0, err = 0, mode = 2, motTemp = 25, mosTemp = 25 } = {}) {
	const p = floatToUint(pos, -ranges.posMax, ranges.posMax, 16);
	const velMax = ranges.mitVelMax > 0 ? ranges.mitVelMax : ranges.velMax;
	const v = floatToUint(vel, -velMax, velMax, 12);
	const c = floatToUint(current, -ranges.curMax, ranges.curMax, 12);
	const mt = Math.max(0, Math.min(255, Math.round(motTemp + 50)));
	const ft = Math.max(0, Math.min(255, Math.round(mosTemp + 50)));
	return new Uint8Array([
		(p >> 8) & 0xff, p & 0xff,
		(v >> 4) & 0xff, ((v & 0x0f) << 4) | (err & 0x0f),
		(c >> 4) & 0xff, ((c & 0x0f) << 4) | (mode & 0x0f),
		mt, ft,
	]);
}

// 演示用的参数表（够覆盖界面：可写/只读/动作/单位/范围/持久化）。
export const DEMO_PARAMS = [
	{ id: 1, name: 'config.i_max', type: 'float', access: 'rw', value: 6.0, unit: 'A', min: 0, max: 12, persist: true },
	{ id: 2, name: 'config.p_max', type: 'float', access: 'rw', value: 0, unit: 'rad', min: 0, max: 1e9, persist: true },
	{ id: 3, name: 'config.v_max', type: 'float', access: 'rw', value: 30, unit: 'rad/s', min: 0, max: 200, persist: true },
	{ id: 4, name: 'config.gr', type: 'float', access: 'rw', value: 9, min: 0.01, max: 100, persist: true },
	{ id: 5, name: 'config.kt', type: 'float', access: 'r', value: 0.0334, unit: 'N-m/A' },
	{ id: 6, name: 'config.can_id', type: 'int32', access: 'rw', value: 1, min: 1, max: 127, persist: true },
	{ id: 7, name: 'config.can_baud', type: 'int32', access: 'rw', value: 1000000, persist: true },
	{ id: 8, name: 'config.can_prot', type: 'int32', access: 'rw', value: 1, min: 0, max: 2, persist: true },
	{ id: 9, name: 'config.usb_proto', type: 'uint8', access: 'rw', value: 1, min: 0, max: 1, persist: true },
	{ id: 10, name: 'config.p_min', type: 'float', access: 'rw', value: 0, max: 0, persist: true },
	{ id: 11, name: 'config.pos_gain', type: 'float', access: 'rw', value: 20, min: 0, max: 1000, persist: true },
	{ id: 12, name: 'config.vel_gain', type: 'float', access: 'rw', value: 1.397, min: 0, max: 2000, persist: true },
	{ id: 13, name: 'config.vel_integrator_gain', type: 'float', access: 'rw', value: 25.152, min: 0, max: 200000, persist: true },
	{ id: 14, name: 'config.pos_ff_gain', type: 'float', access: 'rw', value: 1, min: 0, max: 2, persist: true },
	{ id: 15, name: 'config.vel_ramp_rate', type: 'float', access: 'rw', value: 0, min: 0, max: 100000, persist: true },
	{ id: 16, name: 'config.accel_limit', type: 'float', access: 'rw', value: 100, min: 0, max: 100000, persist: true },
	{ id: 17, name: 'config.decel_limit', type: 'float', access: 'rw', value: 100, min: 0, max: 100000, persist: true },
	{ id: 18, name: 'config.can_timeout', type: 'int32', access: 'rw', value: 100, min: 0, max: 100000, persist: true },
	{ id: 19, name: 'config.input_mode', type: 'int32', access: 'rw', value: 2, min: 0, max: 9, persist: true },
	{ id: 20, name: 'telemetry.position', type: 'float', access: 'r', value: 0.42, unit: 'rad' },
	{ id: 21, name: 'telemetry.velocity', type: 'float', access: 'r', value: 0.0, unit: 'rad/s' },
	{ id: 22, name: 'telemetry.i_q', type: 'float', access: 'r', value: 0.0, unit: 'A' },
	{ id: 23, name: 'telemetry.i_d', type: 'float', access: 'r', value: 0.0, unit: 'A' },
	{ id: 24, name: 'telemetry.v_bus', type: 'float', access: 'r', value: 24.4, unit: 'V' },
	{ id: 25, name: 'telemetry.mot_temp', type: 'float', access: 'r', value: 31.5, unit: 'degC' },
	{ id: 26, name: 'telemetry.mos_temp', type: 'float', access: 'r', value: 29.0, unit: 'degC' },
	{ id: 27, name: 'telemetry.gate_drive', type: 'bool', access: 'r', value: false },
	{ id: 28, name: 'telemetry.loop_count', type: 'uint32', access: 'r', value: 123456 },
	{ id: 29, name: 'telemetry.can_tec', type: 'uint8', access: 'r', value: 0 },
	{ id: 30, name: 'telemetry.mode', type: 'uint8', access: 'r', value: 0 },
	{ id: 90, name: 'system.serial_number', type: 'uint64', access: 'r', value: 0x0123456789abcdefn },
	{ id: 91, name: 'system.fw_version_major', type: 'uint8', access: 'r', value: 1 },
	{ id: 92, name: 'system.fw_version_minor', type: 'uint8', access: 'r', value: 0 },
	{ id: 93, name: 'system.fw_version_revision', type: 'uint8', access: 'r', value: 6 },
	{ id: 94, name: 'system.fw_version_unreleased', type: 'uint8', access: 'r', value: 2 },
	{ id: 95, name: 'system.hw_version_major', type: 'uint8', access: 'r', value: 4 },
	{ id: 96, name: 'system.hw_version_minor', type: 'uint8', access: 'r', value: 2 },
	{ id: 97, name: 'system.hw_version_variant', type: 'uint8', access: 'r', value: 89 },
	{ id: 98, name: 'system.prefs_loaded', type: 'bool', access: 'r', value: true },
	{ id: 99, name: 'system.prefs_sequence', type: 'uint32', access: 'r', value: 5 },
	{ id: 100, name: 'system.config_schema', type: 'uint16', access: 'r', value: 3 },
	{ id: 101, name: 'system.save_status', type: 'uint8', access: 'r', value: 0 },
	{ id: 102, name: 'config.pre_calibrated', type: 'bool', access: 'rw', value: false, persist: true },
	{ id: 200, name: 'action.save', type: 'function', access: 'w' },
	{ id: 201, name: 'action.reset_config', type: 'function', access: 'w' },
	{ id: 202, name: 'action.erase_config', type: 'function', access: 'w' },
	{ id: 203, name: 'action.calibrate', type: 'function', access: 'w' },
	{ id: 204, name: 'action.enter_bootloader_mode', type: 'function', access: 'w' },
	{ id: 205, name: 'action.reboot', type: 'function', access: 'w' },
];

export function buildDescriptor(params) {
	const entries = [...params].sort((a, b) => a.id - b.id).map((param) => {
		const entry = { name: param.name, id: param.id, type: param.type, access: param.access };
		if (param.type === 'function') {
			entry.inputs = [];
			entry.outputs = [];
		} else {
			for (const key of ['unit', 'min', 'max']) {
				if (param[key] !== undefined) entry[key] = param[key];
			}
		}
		if (param.persist) entry.persist = true;
		return entry;
	});
	const text = JSON.stringify(entries);
	return { bytes: new TextEncoder().encode(text), text };
}

export class MockDevicePort {
	constructor({
		node = 1, masterId = 0xfe, params = DEMO_PARAMS,
		descriptorDelayMs = 0, heartbeatMs = 0, latencyMs = 0,
		dropChunk = -1, duplicateChunk = -1, burst = false,
		calibrationMs = 1200,
	} = {}) {
		this.node = node;
		this.masterId = masterId;
		this.fd = false;
		this.listeners = new Set();
		this.pending = [];
		this.params = params.map((p) => ({ ...p }));
		this.byName = new Map(this.params.map((p) => [p.name, p]));
		this.byId = new Map(this.params.map((p) => [p.id, p]));
		this.values = new Map();
		for (const param of this.params) {
			if (param.type !== 'function') this.values.set(param.id, param.value);
		}
		const descriptor = buildDescriptor(this.params);
		this.descriptor = descriptor.bytes;
		this.descriptorText = descriptor.text;
		this.descriptorCrc = crc16(descriptor.bytes);
		this.descriptorDelayMs = descriptorDelayMs;
		this.latencyMs = latencyMs;
		this.dropChunk = dropChunk;
		this.duplicateChunk = duplicateChunk;
		this.burst = burst;
		this.calibrationMs = calibrationMs;
		this._calTimer = null;

		this.mode = 'app';
		this.axisState = 1;
		this.controlMode = 0;
		this.err = 0;
		this.pos = 0.42;
		this.vel = 0;
		this.current = 0;
		this.target = { mode: 'csp', deg: 0, rpm: 0, amps: 0, torque: 0 };
		this.writeSeg = null;
		this.memory = new Map();
		this.erasedPages = new Set();
		this.closed = false;
		this.txCount = 0;
		this.txQueue = [];
		this.flushTimer = null;
		this.heartbeatTimer = null;
		if (heartbeatMs > 0) {
			this.heartbeatTimer = setInterval(() => this._emitHeartbeat(), heartbeatMs);
		}
	}

	describe() {
		return `演示设备（节点 ${this.node}，无硬件）`;
	}

	get isOpen() {
		return !this.closed;
	}

	async setBitrate() {
		/* 演示设备不关心位速率 */
	}

	subscribe(fn) {
		this.listeners.add(fn);
		return () => this.listeners.delete(fn);
	}

	async sendFrame(id, data, { extended = true } = {}) {
		if (this.closed) throw new Error('演示设备已关闭');
		const frame = { id, data: new Uint8Array(data), extended };
		await this._delay(this.latencyMs);
		if (!extended) return this._bootloader(frame);
		if (this.mode !== 'app') return;
		const fields = cbIdFields(id);
		return this._app(fields, frame.data);
	}

	close() {
		this.closed = true;
		if (this.heartbeatTimer) clearInterval(this.heartbeatTimer);
		if (this.flushTimer) clearTimeout(this.flushTimer);
		if (this._calTimer) clearTimeout(this._calTimer);
		this.flushTimer = null;
		this.txQueue.length = 0;
		this.pending.splice(0).forEach((item) => item.resolve(false));
		return Promise.resolve();
	}	// -- 内部 ---------------------------------------------------------------

	_delay(ms) {
		if (!ms) return Promise.resolve();
		return new Promise((resolve) => setTimeout(resolve, ms));
	}

	_emit(msgtype, payload, { dest = this.masterId, seq = 0, pri = CB_PRI.CONFIG } = {}) {
		const id = cbId(pri, msgtype, dest, this.node, seq);
		const frame = { id, data: new Uint8Array(payload), extended: true };
		this._queueFrame(frame);
	}

	_emitRaw(id, data) {
		this._queueFrame({ id, data: new Uint8Array(data), extended: false });
	}

	// 帧必须异步、逐帧投递：主机侧先注册等待器、再发送；整批同步回调会让
	// 消费端来不及注册下一个等待器（真实总线也是一帧一个包）。
	// 一个"突发"的第一帧用定时器（保证调用方的 await 已经恢复），其余用微任务链。
	_queueFrame(frame) {
		const startBurst = this.txQueue.length === 0;
		this.txQueue.push(frame);
		if (startBurst) this._startBurst();
	}

	_startBurst() {
		if (this.flushTimer) return;
		this.flushTimer = setTimeout(() => {
			this.flushTimer = null;
			this._deliverLoop();
		}, 0);
	}

	_deliverLoop() {
		const item = this.txQueue.shift();
		if (item) {
			this.txCount++;
			for (const fn of this.listeners) fn(item);
		}
		if (this.txQueue.length) queueMicrotask(() => this._deliverLoop());
	}

	_clamp(param, value) {
		if (param.type === 'bool') return !!value;
		if (typeof value === 'bigint') return value;
		let out = Number(value);
		if (!Number.isFinite(out)) return this.values.get(param.id);
		if (param.min !== undefined && out < param.min) out = param.min;
		if (param.max !== undefined && out > param.max) out = param.max;
		return out;
	}

	async _app(fields, data) {
		const src = fields.src;
		const seq = fields.seq;
		switch (fields.msgtype) {
		case CB_MSG.PARAM_READ:
			return this._paramRead(src, seq, data);
		case CB_MSG.PARAM_WRITE:
			return this._paramWrite(src, data);
		case CB_MSG.DESC_READ:
			// 固件也是"登记请求后在主循环流式发送"，写完成不等于发完
			this._descriptor(src);
			return undefined;
		case CB_MSG.CSP:
		case CB_MSG.CSV:
		case CB_MSG.TORQUE:
		case CB_MSG.CURRENT:
		case CB_MSG.MIT:
			return this._control(fields.msgtype, src, seq, data);
		case CB_MSG.START:
			this.axisState = 8;
			return undefined;
		case CB_MSG.STOP:
			this.axisState = 1;
			this.vel = 0;
			return undefined;
		case CB_MSG.CLEAR_ERRORS:
			this.err = 0;
			return undefined;
		case CB_MSG.ESTOP:
			this.err = 1;
			this.axisState = 1;
			this.vel = 0;
			return undefined;
		case CB_MSG.QUERY_POS_VEL: {
			const dv = new DataView(new ArrayBuffer(8));
			dv.setFloat32(0, this.pos / (2 * Math.PI), false);
			dv.setFloat32(4, this.vel / (2 * Math.PI), false);
			this._emit(CB_MSG.QUERY_POS_VEL, new Uint8Array(dv.buffer), { dest: src, seq, pri: CB_PRI.QUERY });
			return undefined;
		}
		default:
			return undefined;
		}
	}

	_paramRead(dest, seq, data) {
		if (data.length < 4) return;
		const ep = (data[1] << 8) | data[2];
		const want = data[3] || 0;
		const offset = data.length >= 8 ? new DataView(data.buffer, data.byteOffset).getUint32(4, false) : 0;
		const param = this.byId.get(ep);
		if (!param) {
			this._emit(CB_MSG.PARAM_READ, [0, (ep >> 8) & 0xff, ep & 0xff, 0], { dest, seq });
			return;
		}
		if (param.type === 'function') {
			this._runAction(param);
			this._emit(CB_MSG.PARAM_READ, [0, (ep >> 8) & 0xff, ep & 0xff, 0], { dest, seq });
			return;
		}
		const bytes = encodeValue(param.type, this.values.get(ep));
		const chunk = Math.min(want || 4, 4, bytes.length - offset);
		if (chunk <= 0) {
			this._emit(CB_MSG.PARAM_READ, [0, (ep >> 8) & 0xff, ep & 0xff, 0], { dest, seq });
			return;
		}
		const flags = (offset + chunk < bytes.length) ? CB_READ_MORE : 0;
		const payload = [flags, (ep >> 8) & 0xff, ep & 0xff, chunk, ...bytes.subarray(offset, offset + chunk)];
		this._emit(CB_MSG.PARAM_READ, payload, { dest, seq });
	}

	_paramWrite(dest, data) {
		if (data.length < 4) return;
		const flags = data[0];
		const ep = (data[1] << 8) | data[2];
		const total = data[3];
		const param = this.byId.get(ep);
		if (!param || param.type === 'function') return;

		if (total > 4) {
			const seg = this.writeSeg && this.writeSeg.ep === ep && this.writeSeg.total === total
				? this.writeSeg
				: { ep, total, buf: new Uint8Array(total), offset: 0 };
			this.writeSeg = seg;
			const n = Math.min(4, total - seg.offset);
			seg.buf.set(data.subarray(4, 4 + n), seg.offset);
			seg.offset += n;
			if (flags & CB_WRITE_MORE) return;
			if (seg.offset !== total) return;
			this.writeSeg = null;
			this._commitWrite(param, seg.buf);
		} else {
			this.writeSeg = null;
			this._commitWrite(param, data.subarray(4, 4 + total));
		}
		this._emit(CB_MSG.PARAM_WRITE, [flags, (ep >> 8) & 0xff, ep & 0xff, 0], { dest: dest });
	}

	_commitWrite(param, bytes) {
		try {
			const value = decodeValue(param.type, bytes.slice(0, typeSize(param.type)));
			this.values.set(param.id, this._clamp(param, value));
		} catch {
			/* 长度不对就当没写 */
		}
	}

	_runAction(param) {
		if (param.name === 'action.save') {
			this._bumpPrefs(1);
			this._setValue('system.save_status', 1);
		} else if (param.name === 'action.calibrate') {
			// 模拟标定：短暂进入 CALIBRATION_MODE，收尾置 PRE_CALIBRATED 并写 flash
			this._setValue('telemetry.mode', 1);
			clearTimeout(this._calTimer);
			this._calTimer = setTimeout(() => {
				this._setValue('telemetry.mode', 0);
				this._setValue('config.pre_calibrated', true);
				this._setValue('system.save_status', 1);
				this._bumpPrefs(1);
			}, this.calibrationMs);
		} else if (param.name === 'action.reboot') {
			// 模拟重启：回到菜单态，参数保持（真实设备会从 flash 重新加载）
			this.axisState = 1;
			this.err = 0;
			this._setValue('telemetry.mode', 0);
		} else if (param.name === 'action.enter_bootloader_mode') {
			setTimeout(() => {
				this.mode = 'bootloader';
				this.axisState = 1;
				this.err = 0;
			}, 50);
		}
	}

	_setValue(name, value) {
		const param = this.byName.get(name);
		if (param) this.values.set(param.id, value);
	}

	_bumpPrefs(delta) {
		const param = this.byName.get('system.prefs_sequence');
		if (param) this.values.set(param.id, (Number(this.values.get(param.id)) || 0) + delta);
	}

	async _descriptor(dest) {
		const frames = [];
		frames.push({
			id: cbId(CB_PRI.CONFIG, CB_MSG.DESC_DATA, dest, this.node, 0),
			data: new Uint8Array([0, 0, this.descriptor.length & 0xff, (this.descriptor.length >> 8) & 0xff,
				(this.descriptor.length >>> 16) & 0xff, (this.descriptor.length >>> 24) & 0xff,
				this.descriptorCrc & 0xff, (this.descriptorCrc >> 8) & 0xff]),
			extended: true,
		});
		let offset = 0;
		let index = 0;
		while (offset < this.descriptor.length) {
			const chunk = this.descriptor.subarray(offset, offset + 6);
			const data = new Uint8Array(2 + chunk.length);
			data[0] = offset & 0xff;
			data[1] = (offset >> 8) & 0xff;
			data.set(chunk, 2);
			const dropped = index === this.dropChunk;
			const duplicated = index === this.duplicateChunk;
			index++;
			offset += chunk.length;
			if (dropped) continue;
			const frame = {
				id: cbId(CB_PRI.CONFIG, CB_MSG.DESC_DATA, dest, this.node, 0),
				data, extended: true,
			};
			frames.push(frame);
			if (duplicated) frames.push(frame);
		}
		if (this.burst) {
			// 整个描述符一次性投递：模拟真实串口把同一块里的几十帧一起交给上层
			this.txCount += frames.length;
			for (const frame of frames) {
				for (const fn of this.listeners) fn(frame);
			}
			return;
		}
		for (const frame of frames) {
			this._queueFrame(frame);
			if (this.descriptorDelayMs) await this._delay(this.descriptorDelayMs);
		}
	}

	_control(msgtype, dest, seq, data) {
		const raw = (name, fallback) => {
			const param = this.byName.get(name);
			if (!param) return fallback;
			const value = Number(this.values.get(param.id));
			return Number.isFinite(value) ? value : fallback;
		};
		const vMaxRaw = raw('config.v_max', 30);
		const kpMaxRaw = raw('config.kp_max', 500);
		const kdMaxRaw = raw('config.kd_max', 5);
		const tauMaxRaw = raw('config.mit_tau_max', 5);
		const iMax = raw('config.i_max', 6);
		const gr = raw('config.gr', 9);
		const kt = raw('config.kt', 0.0334);
		const tauFallback = iMax * kt * gr;
		const posMax = raw('config.p_max', 0);
		const ranges = {
			posMax: posMax > 0 ? posMax : DEFAULT_RANGES.posMax,
			velMax: vMaxRaw > 0 ? vMaxRaw : DEFAULT_RANGES.velMax,
			mitVelMax: vMaxRaw > 0 ? vMaxRaw : 1,
			kpMax: kpMaxRaw > 0 ? kpMaxRaw : 1,
			kdMax: kdMaxRaw > 0 ? kdMaxRaw : 1,
			tauMax: tauMaxRaw > 0 ? tauMaxRaw : (tauFallback > 0 ? tauFallback : 1),
			curMax: iMax * gr,
		};
		if (msgtype === CB_MSG.CSP && data.length >= 8) {
			const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
			this.target.deg = dv.getFloat32(0, false);
			this.target.mode = 'csp';
			this.pos = this.target.deg * Math.PI / 180;
			this.controlMode = 5;
		} else if (msgtype === CB_MSG.CSV && data.length >= 8) {
			const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
			this.vel = dv.getFloat32(0, false) * 2 * Math.PI / 60;
			this.target.mode = 'csv';
			this.controlMode = 6;
		} else if (msgtype === CB_MSG.TORQUE && data.length >= 4) {
			const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
			this.current = dv.getFloat32(0, false) / 0.0334;
			this.target.mode = 'torque';
			this.controlMode = 7;
		} else if (msgtype === CB_MSG.CURRENT && data.length >= 4) {
			const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
			this.current = dv.getFloat32(0, false);
			this.target.mode = 'current';
			this.controlMode = 7;
			return; // 0x04 按协议不回
		} else if (msgtype === CB_MSG.MIT && data.length >= 8) {
			const cmd = unpackMitCmd(data, ranges);
			this.target.mode = 'mit';
			this.pos = cmd.pos;
			this.vel = cmd.vel;
			this.current = kt > 0 && gr > 0 ? cmd.tau / (kt * gr) : 0;
			this.controlMode = 4;
		}
		if (this.axisState === 8) {
			this.axisState = 8;
		}
		// 演示模式的遥测端点跟随控制帧更新，目标播种/位置读数在 demo 中才是活的。
		this._setValue('telemetry.position', this.pos);
		this._setValue('telemetry.velocity', this.vel);
		const rsp = packMitRsp(ranges, {
			pos: this.pos, vel: this.vel, current: this.current, err: this.err,
			mode: this.controlMode || 2,
			motTemp: Number(this.values.get(25) || 31),
			mosTemp: Number(this.values.get(26) || 29),
		});
		this._emit(CB_MSG.MIT, rsp, { dest, seq, pri: CB_PRI.HIGH_CTRL });
	}

	_emitHeartbeat() {
		if (this.mode !== 'app') return;
		const dv = new DataView(new ArrayBuffer(8));
		const life = (Date.now() / 100) & 7;
		const gr = Number(this.values.get(4)) || 1;
		// 心跳里的 pos/vel 是**电机端**圈（固件 angle_multiturn/2π），主机按 GR 折算
		const posTurns = (this.pos * gr) / (2 * Math.PI);
		const velTurns = (this.vel * gr) / (2 * Math.PI);
		dv.setUint8(0, ((life & 7) << 5) | (this.err & 0x1f));
		dv.setUint8(1, ((this.axisState & 0x0f) << 4) | (this.controlMode & 0x0f));
		dv.setUint8(2, Math.max(0, Math.min(255, Math.round(Number(this.values.get(25) || 31) + 50))));
		dv.setInt16(3, Math.max(-32768, Math.min(32767, Math.round(posTurns * 100))), false);
		dv.setInt16(5, Math.max(-32768, Math.min(32767, Math.round(velTurns * 100))), false);
		dv.setInt8(7, Math.max(-128, Math.min(127, Math.round(this.current * 2))));
		this._emit(CB_MSG.HEARTBEAT, new Uint8Array(dv.buffer), { pri: CB_PRI.STATUS });
	}

	// -- bootloader ---------------------------------------------------------

	_bootloader(frame) {
		const { id, data } = frame;
		if (id === SYNC_ID) {
			if (data.length && data[0] === SYNC_BYTE) this._emitRaw(id, [ACK]);
			return;
		}
		if (!this.bootCmd) {
			if (data.length === 0) {
				this.bootCmd = { id, data: new Uint8Array(0), started: true };
			} else {
				this.bootCmd = { id, data: new Uint8Array(data), started: true };
			}
			this._bootStart(id, data);
			return;
		}
		this._bootData(id, data);
	}

	_bootStart(id, data) {
		switch (id) {
		case CMD.GET_ID:
			this._emitRaw(id, [ACK]);
			this._emitRaw(id, [0x04, 0x73]);
			this._emitRaw(id, [ACK]);
			this.bootCmd = null;
			break;
		case CMD.GET_VERSION:
			this._emitRaw(id, [ACK]);
			this._emitRaw(id, [0x10]);
			this._emitRaw(id, [0x00, 0x00]);
			this._emitRaw(id, [ACK]);
			this.bootCmd = null;
			break;
		case CMD.ERASE_MEMORY:
			this.bootCmd = {
				id, phase: 'list',
				count: data.length >= 2 ? ((data[0] << 8) | data[1]) : 0,
			};
			this._emitRaw(id, [ACK]);
			this._emitRaw(id, [ACK]);
			break;
		case CMD.WRITE_MEMORY: {
			const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
			const address = dv.getUint32(0, false);
			const total = data[4] + 1;
			this.bootCmd = { id, phase: 'data', address, total, buf: new Uint8Array(0) };
			this._emitRaw(id, [ACK]);
			break;
		}
		case CMD.READ_MEMORY: {
			const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
			const address = dv.getUint32(0, false);
			const size = data[4] + 1;
			this._emitRaw(id, [ACK]);
			for (let offset = 0; offset < size; offset += 8) {
				const chunk = new Uint8Array(8);
				for (let i = 0; i < 8; i++) {
					chunk[i] = this.memory.get(address + offset + i) ?? 0xff;
				}
				this._emitRaw(id, chunk);
			}
			this._emitRaw(id, [ACK]);
			this.bootCmd = null;
			break;
		}
		case CMD.GO:
			this._emitRaw(id, [ACK]);
			this._emitRaw(id, [ACK]);
			this.bootCmd = null;
			break;
		default:
			this._emitRaw(id, [NACK]);
			this.bootCmd = null;
		}
	}

	_bootData(id, data) {
		const state = this.bootCmd;
		if (!state || state.id !== id) return;
		if (id === CMD.ERASE_MEMORY && state.phase === 'list') {
			const pages = [];
			const count = state.count || 4;
			for (let i = 0; i < count && i * 2 + 1 < data.length; i++) {
				const page = (data[i * 2] << 8) | data[i * 2 + 1];
				pages.push(page);
				this.erasedPages.add(page);
			}
			this.bootCmd = null;
			this._emitRaw(id, [ACK]);
			return;
		}
		if (id === CMD.WRITE_MEMORY && state.phase === 'data') {
			const merged = new Uint8Array(state.buf.length + data.length);
			merged.set(state.buf, 0);
			merged.set(data, state.buf.length);
			state.buf = merged;
			if (state.buf.length >= state.total) {
				for (let i = 0; i < state.total; i++) {
					this.memory.set(state.address + i, state.buf[i]);
				}
				this.bootCmd = null;
				this._emitRaw(id, [ACK]);
			}
		}
	}

	// 测试辅助：直接读设备里的内存（校验 OTA 真的写进去了）
	readMemory(address, size) {
		const out = new Uint8Array(size);
		for (let i = 0; i < size; i++) out[i] = this.memory.get(address + i) ?? 0xff;
		return out;
	}
}

export { APP_BASE };
