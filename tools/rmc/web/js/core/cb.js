// CYBERBEAST 协议的常量与编解码。
// 真源：Core/Src/can_cyberbeast.c、Core/Inc/endpoint.h、tools/rmc/rmc/protocol.py。

export const CB_PRI = {
	CRITICAL: 0,
	EMERGENCY: 1,
	HIGH_CTRL: 2,
	CTRL: 3,
	CONFIG: 4,
	QUERY: 5,
	STATUS: 6,
};

export const CB_MSG = {
	MIT: 0x00,
	CSP: 0x01,
	CSV: 0x02,
	TORQUE: 0x03,
	CURRENT: 0x04,
	PARAM_READ: 0x20,
	PARAM_WRITE: 0x21,
	CONFIG_SAVE: 0x22,
	CONFIG_RESET: 0x23,
	DESC_READ: 0x24,
	DESC_DATA: 0x25,
	QUERY_STATUS: 0x40,
	QUERY_POS_VEL: 0x41,
	QUERY_CURRENT: 0x42,
	QUERY_TEMPERATURE: 0x43,
	QUERY_BUS: 0x44,
	QUERY_ERROR: 0x45,
	QUERY_DEVICE_INFO: 0x46,
	QUERY_POWER: 0x47,
	HEARTBEAT: 0x48,
	STATUS_FEEDBACK: 0x49,
	SET_NODE_ID: 0x60,
	SET_ZERO: 0x61,
	START: 0x62,
	STOP: 0x63,
	RESET: 0x64,
	CLEAR_ERRORS: 0x65,
	MIT_BCAST: 0x80,
	POS_BCAST: 0x81,
	VEL_BCAST: 0x82,
	TORQUE_BCAST: 0x83,
	ESTOP: 0xc0,
	FAULT_ALERT: 0xc1,
};

export const CB_MSG_NAMES = {
	0x00: 'MIT', 0x01: 'CSP', 0x02: 'CSV', 0x03: 'TORQUE', 0x04: 'CURRENT',
	0x20: 'PARAM_READ', 0x21: 'PARAM_WRITE', 0x22: 'CONFIG_SAVE', 0x23: 'CONFIG_RESET',
	0x24: 'DESC_READ', 0x25: 'DESC_DATA',
	0x40: 'QUERY_STATUS', 0x41: 'QUERY_POS_VEL', 0x42: 'QUERY_CURRENT',
	0x43: 'QUERY_TEMP', 0x44: 'QUERY_BUS', 0x45: 'QUERY_ERROR',
	0x46: 'QUERY_DEV', 0x47: 'QUERY_POWER', 0x48: 'HEARTBEAT', 0x49: 'STATUS_FEEDBACK',
	0x60: 'SET_NODE_ID', 0x61: 'SET_ZERO', 0x62: 'START', 0x63: 'STOP',
	0x64: 'RESET', 0x65: 'CLEAR_ERRORS',
	0x80: 'MIT_BCAST', 0x81: 'POS_BCAST', 0x82: 'VEL_BCAST', 0x83: 'TORQUE_BCAST',
	0xc0: 'ESTOP', 0xc1: 'FAULT_ALERT',
};

export const CB_READ_MORE = 0x80;
export const CB_WRITE_MORE = 0x80;
export const DEFAULT_MASTER_ID = 0xfe;

export const MODE_NAMES = {
	0: 'none', 1: 'calibrating', 2: 'idle', 3: 'closed_loop',
	4: 'mit', 5: 'position', 6: 'velocity', 7: 'torque',
};

export const ERR_NAMES = {
	0x0: 'none', 0x3: 'controller', 0x4: 'voltage',
	0x6: 'over_current', 0x9: 'can_timeout', 0xf: 'multiple',
};

export const HEARTBEAT_ERR_FLAGS = {
	0x01: 'AXIS', 0x02: 'MOTOR', 0x08: 'CONTROLLER', 0x10: 'BOARD',
};

// MIT 位置位域满量程：config.p_max = 0（关软限位）时用它，与固件 CB_MIT_POS_MAX 一致。
export const CB_MIT_POS_MAX = 12.5;

// ---- 29-bit ID ------------------------------------------------------------

export function cbId(pri, msgtype, dest, src, seq = 0) {
	return ((pri & 7) << 26) | ((msgtype & 0xff) << 18) | ((dest & 0xff) << 10)
		| ((src & 0xff) << 2) | (seq & 3);
}

export function cbIdFields(value) {
	return {
		pri: (value >>> 26) & 7,
		msgtype: (value >>> 18) & 0xff,
		dest: (value >>> 10) & 0xff,
		src: (value >>> 2) & 0xff,
		seq: value & 3,
	};
}

export function cbMsgName(msgtype) {
	return CB_MSG_NAMES[msgtype] || ('0x' + msgtype.toString(16).toUpperCase());
}

// ---- 参数值编解码（PARAM_READ/WRITE 的 data 字段，小端）--------------------

const TYPE_CODES = {
	bool: [1, (dv) => dv.getUint8(0) !== 0, (dv, v) => dv.setUint8(0, v ? 1 : 0)],
	int8: [1, (dv) => dv.getInt8(0), (dv, v) => dv.setInt8(0, v)],
	uint8: [1, (dv) => dv.getUint8(0), (dv, v) => dv.setUint8(0, v)],
	int16: [2, (dv) => dv.getInt16(0, true), (dv, v) => dv.setInt16(0, v, true)],
	uint16: [2, (dv) => dv.getUint16(0, true), (dv, v) => dv.setUint16(0, v, true)],
	int32: [4, (dv) => dv.getInt32(0, true), (dv, v) => dv.setInt32(0, v, true)],
	uint32: [4, (dv) => dv.getUint32(0, true), (dv, v) => dv.setUint32(0, v, true)],
	int64: [8, (dv) => dv.getBigInt64(0, true), (dv, v) => dv.setBigInt64(0, BigInt(v), true)],
	uint64: [8, (dv) => dv.getBigUint64(0, true), (dv, v) => dv.setBigUint64(0, BigInt(v), true)],
	float: [4, (dv) => dv.getFloat32(0, true), (dv, v) => dv.setFloat32(0, v, true)],
	double: [8, (dv) => dv.getFloat64(0, true), (dv, v) => dv.setFloat64(0, v, true)],
};

export const ACTION_TYPES = new Set(['void', 'function']);
export const NUMERIC_TYPES = new Set(Object.keys(TYPE_CODES));

export function isAction(ep) {
	return ACTION_TYPES.has(ep.type);
}

export function isReadable(ep) {
	return !isAction(ep) && (ep.access === 'r' || ep.access === 'rw');
}

export function isWritable(ep) {
	return !isAction(ep) && (ep.access === 'w' || ep.access === 'rw');
}

export function typeSize(type) {
	const entry = TYPE_CODES[type];
	if (!entry) throw new Error('不支持的参数类型: ' + type);
	return entry[0];
}

export function decodeValue(type, bytes) {
	const entry = TYPE_CODES[type];
	if (!entry) throw new Error('不支持的参数类型: ' + type);
	if (bytes.length !== entry[0]) {
		throw new Error(`类型 ${type} 需要 ${entry[0]} 字节，收到 ${bytes.length}`);
	}
	return entry[1](new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength));
}

export function encodeValue(type, value) {
	const entry = TYPE_CODES[type];
	if (!entry) throw new Error('不支持的参数类型: ' + type);
	const buf = new ArrayBuffer(entry[0]);
	const dv = new DataView(buf);
	if (type === 'bool') {
		if (typeof value === 'string') value = parseBool(value);
		entry[2](dv, !!value);
	} else if (type === 'float' || type === 'double') {
		const num = Number(value);
		if (!Number.isFinite(num)) throw new Error('不接受 NaN/Inf');
		entry[2](dv, num);
	} else if (type === 'int64' || type === 'uint64') {
		entry[2](dv, BigInt(String(value)));
	} else {
		entry[2](dv, Number(value));
	}
	return new Uint8Array(buf);
}

export function parseBool(text) {
	const t = String(text).trim().toLowerCase();
	if (['1', 'true', 'on', 'yes', '是', '开'].includes(t)) return true;
	if (['0', 'false', 'off', 'no', '否', '关'].includes(t)) return false;
	throw new Error('bool 只接受 0/1、true/false、on/off、yes/no');
}

/** JSON 往返：BigInt 变字符串，避免 JSON.stringify 报错。 */
export function toJsonValue(value) {
	return typeof value === 'bigint' ? value.toString() : value;
}

export function sameValue(a, b) {
	if (typeof a === 'boolean' || typeof b === 'boolean') return !!a === !!b;
	if (typeof a === 'bigint' || typeof b === 'bigint') {
		try { return BigInt(a) === BigInt(b); } catch { return false; }
	}
	if (typeof a === 'number' || typeof b === 'number') {
		const x = Number(a);
		const y = Number(b);
		if (!Number.isFinite(x) || !Number.isFinite(y)) return false;
		return Math.abs(x - y) <= Math.max(1e-9, 1e-6 * Math.abs(x));
	}
	return a === b;
}

// ---- CSP / CSV / TORQUE / CURRENT ---------------------------------------

function dvBE(len) {
	const buf = new ArrayBuffer(len);
	return new DataView(buf);
}

export function packCsp(deg, rpm = 0, amps = 0, fd = false) {
	if (!Number.isFinite(deg)) throw new Error('CSP 目标位置非法');
	if (fd) {
		const dv = dvBE(12);
		dv.setFloat32(0, deg);
		dv.setFloat32(4, Number(rpm) || 0);
		dv.setFloat32(8, Number.isFinite(amps) ? amps : NaN);
		return new Uint8Array(dv.buffer);
	}
	const dv = dvBE(8);
	const rpmI = Math.max(-32768, Math.min(32767, Math.round(Number(rpm) || 0)));
	const ampI = Math.max(-32768, Math.min(32767, Math.round((Number(amps) || 0) * 10)));
	dv.setFloat32(0, deg);
	dv.setInt16(4, rpmI);
	dv.setInt16(6, ampI);
	return new Uint8Array(dv.buffer);
}

export function packCsv(rpm, amps) {
	const dv = dvBE(8);
	dv.setFloat32(0, Number(rpm) || 0);
	dv.setFloat32(4, Number.isFinite(amps) ? amps : 0);
	return new Uint8Array(dv.buffer);
}

export function packTorque(torqueMotorNm) {
	const dv = dvBE(4);
	dv.setFloat32(0, Number(torqueMotorNm) || 0);
	return new Uint8Array(dv.buffer);
}

export function packCurrent(ampsMotor) {
	const dv = dvBE(4);
	dv.setFloat32(0, Number(ampsMotor) || 0);
	return new Uint8Array(dv.buffer);
}

/**
 * MIT 帧的量程归一化。`config.v_max` 为 0 时固件 cb_mit_range 用 1.0 而不是
 * CSV/位置模式那套回退 30；`mitVelMax` 由 loadRanges 单独保留这个线上量程。
 */
function mitRanges(ranges) {
	const num = (value, fallback) => {
		const n = Number(value);
		return Number.isFinite(n) && n > 0 ? n : fallback;
	};
	const vel = ranges && ranges.mitVelMax !== undefined ? ranges.mitVelMax : ranges?.velMax;
	return {
		posMax: num(ranges?.posMax, CB_MIT_POS_MAX),
		velMax: num(vel, 1),
		kpMax: num(ranges?.kpMax, 1),
		kdMax: num(ranges?.kdMax, 1),
		tauMax: num(ranges?.tauMax, 1),
		curMax: num(ranges?.curMax, 1),
	};
}

/** MIT 8 字节命令（大端位域）；与固件 cb_mit_unpack_cmd 逐位对齐。 */
export function packMitCmd(ranges, pos, vel = 0, kp = 0, kd = 0, tau = 0) {
	const r = mitRanges(ranges);
	const values = [pos, vel, kp, kd, tau].map(Number);
	if (!values.every(Number.isFinite)) throw new Error('MIT 命令包含 NaN/Inf');
	const [p, v, kpVal, kdVal, t] = values;
	const p_i = floatToUint(p, -r.posMax, r.posMax, 16);
	const v_i = floatToUint(v, -r.velMax, r.velMax, 12);
	const kp_i = floatToUint(kpVal, 0, r.kpMax, 12);
	const kd_i = floatToUint(kdVal, 0, r.kdMax, 12);
	const t_i = floatToUint(t, -r.tauMax, r.tauMax, 12);
	return Uint8Array.of(
		(p_i >> 8) & 0xff, p_i & 0xff,
		(v_i >> 4) & 0xff, ((v_i & 0x0f) << 4) | ((kp_i >> 8) & 0x0f),
		kp_i & 0xff,
		(kd_i >> 4) & 0xff, ((kd_i & 0x0f) << 4) | ((t_i >> 8) & 0x0f),
		t_i & 0xff,
	);
}

/** MIT 命令解码（假设备及位级测试用；与 Python unpack_mit_cmd 对应）。 */
export function unpackMitCmd(data, ranges) {
	if (!data || data.length < 8) throw new Error('MIT 命令需要 8 字节');
	const r = mitRanges(ranges);
	const p_i = (data[0] << 8) | data[1];
	const v_i = (data[2] << 4) | (data[3] >> 4);
	const kp_i = ((data[3] & 0x0f) << 8) | data[4];
	const kd_i = (data[5] << 4) | (data[6] >> 4);
	const t_i = ((data[6] & 0x0f) << 8) | data[7];
	return {
		pos: uintToFloat(p_i, -r.posMax, r.posMax, 16),
		vel: uintToFloat(v_i, -r.velMax, r.velMax, 12),
		kp: uintToFloat(kp_i, 0, r.kpMax, 12),
		kd: uintToFloat(kd_i, 0, r.kdMax, 12),
		tau: uintToFloat(t_i, -r.tauMax, r.tauMax, 12),
	};
}

// ---- 无符号/有符号定标（与固件 cb_float_to_uint 同式）----------------------

export function floatToUint(value, low, high, bits) {
	if (!(high > low)) return 0;
	if (!Number.isFinite(value)) return 0;
	let v = value;
	if (v < low) v = low;
	else if (v > high) v = high;
	return Math.trunc((v - low) * ((1 << bits) - 1) / (high - low));
}

export function uintToFloat(raw, low, high, bits) {
	if (!(high > low)) return low;
	return raw * (high - low) / ((1 << bits) - 1) + low;
}

export function unpackMitRsp(data, ranges) {
	if (data.length < 8) throw new Error('MIT 响应需要 8 字节');
	const r = mitRanges(ranges);
	const posRaw = (data[0] << 8) | data[1];
	const velRaw = (data[2] << 4) | (data[3] >> 4);
	const err = data[3] & 0x0f;
	const curRaw = (data[4] << 4) | (data[5] >> 4);
	const mode = data[5] & 0x0f;
	return {
		pos: uintToFloat(posRaw, -r.posMax, r.posMax, 16),
		// 16 位端点只表示"在边界上"，不一定是真实位置就在边界：多圈位置超过
		// ±posMax 后该字段就会饱和。上层不能用它当绝对多圈位置。
		posClipped: posRaw === 0 || posRaw === 0xffff,
		vel: uintToFloat(velRaw, -r.velMax, r.velMax, 12),
		current: uintToFloat(curRaw, -r.curMax, r.curMax, 12),
		err,
		errName: ERR_NAMES[err] || ('0x' + err.toString(16)),
		mode,
		modeName: MODE_NAMES[mode] || ('0x' + mode.toString(16)),
		motTemp: data[6] - 50,
		mosTemp: data[7] - 50,
	};
}

export function unpackHeartbeat(data, gearRatio = 1) {
	if (data.length < 8) throw new Error('心跳至少 8 字节');
	const out = {
		life: (data[0] >> 5) & 7,
		errFlags: data[0] & 0x1f,
		axisState: (data[1] >> 4) & 0x0f,
		controlMode: data[1] & 0x0f,
		motTemp: data[2] - 50,
		fd: data.length >= 19,
	};
	const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
	const invGr = gearRatio ? 1 / gearRatio : 1;
	let posTurns;
	let velTurns;
	if (out.fd) {
		out.mosTemp = data[3] - 50;
		out.vBus = ((data[4] << 8) | data[5]) * 0.1;
		out.iBus = dv.getInt16(6) * 0.01;
		const posRaw = dv.getInt32(8);
		posTurns = posRaw * 1e-4;
		out.posClipped = posRaw === 0x7fffffff || posRaw === -0x80000000;
		velTurns = dv.getInt32(12) * 1e-4;
		out.current = dv.getInt16(16) * 0.01;
		out.axisStateFull = data[18];
	} else {
		const posRaw = dv.getInt16(3);
		posTurns = posRaw * 0.01;
		out.posClipped = posRaw === 32767 || posRaw === -32768;
		velTurns = dv.getInt16(5) * 0.01;
		out.current = dv.getInt8(7) * 0.5;
	}
	out.posTurns = posTurns * invGr;
	out.velTurns = velTurns * invGr;
	out.pos = out.posTurns * 2 * Math.PI;
	out.vel = out.velTurns * 2 * Math.PI;
	return out;
}

export function errorFlagsText(flags) {
	const names = [];
	for (const [bit, name] of Object.entries(HEARTBEAT_ERR_FLAGS)) {
		if (flags & Number(bit)) names.push(name);
	}
	return names.join('|') || 'none';
}

export const AXIS_STATE_NAMES = {
	0: 'undefined', 1: 'IDLE', 2: 'STARTUP', 3: 'FULL_RESET',
	4: 'ENCODER_CALIB', 7: 'MOTOR_CALIB', 8: 'CLOSED_LOOP',
};
