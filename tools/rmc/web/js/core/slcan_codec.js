// SLCAN（LAWICEL）文本帧编解码 —— 与 Core/Src/slcan_codec.c 的子集一致。
// 纯函数，不碰 WebSerial，便于 node 测试。

export const SLCAN_BITRATES = {
	10000: 'S0', 20000: 'S1', 50000: 'S2', 100000: 'S3', 125000: 'S4',
	250000: 'S5', 500000: 'S6', 750000: 'S7', 1000000: 'S8',
};

export const SLCAN_DATA_BITRATES = { 2000000: 'Y2', 5000000: 'Y5' };

export const SLCAN_DLC_LEN = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];
const LEN_TO_DLC = new Map(SLCAN_DLC_LEN.map((len, code) => [len, code]));

export class SlcanCodecError extends Error {}

export function bitrateCode(bitrate) {
	const code = SLCAN_BITRATES[Number(bitrate)];
	if (!code) throw new SlcanCodecError('不支持的速率: ' + bitrate + ' bit/s');
	return code;
}

export function dataBitrateCode(bitrate) {
	const code = SLCAN_DATA_BITRATES[Number(bitrate)];
	if (!code) throw new SlcanCodecError('不支持的 FD 数据域速率: ' + bitrate);
	return code;
}

function hex(value, digits) {
	return value.toString(16).toUpperCase().padStart(digits, '0');
}

/** 一帧 → 一行 SLCAN 命令（不含结尾的 \r）。 */
export function encodeFrame(id, data, { extended = true, fd = false, brs = false } = {}) {
	const bytes = data || new Uint8Array(0);
	let letter;
	if (fd) letter = brs ? (extended ? 'B' : 'b') : (extended ? 'D' : 'd');
	else letter = extended ? 'T' : 't';

	let out = letter + hex(id, extended ? 8 : 3);
	if (fd) {
		const code = LEN_TO_DLC.get(bytes.length);
		if (code === undefined) throw new SlcanCodecError('FD 长度不支持: ' + bytes.length);
		out += hex(code, 1);
	} else {
		if (bytes.length > 8) throw new SlcanCodecError('Classic 帧最多 8 字节');
		out += hex(bytes.length, 1);
	}
	for (const b of bytes) out += hex(b, 2);
	return out;
}

function nibble(ch) {
	if (ch >= '0' && ch <= '9') return ch.charCodeAt(0) - 48;
	if (ch >= 'a' && ch <= 'f') return ch.charCodeAt(0) - 87;
	if (ch >= 'A' && ch <= 'F') return ch.charCodeAt(0) - 55;
	return -1;
}

function parseHex(text) {
	let value = 0;
	for (let i = 0; i < text.length; i++) {
		const n = nibble(text[i]);
		if (n < 0) throw new SlcanCodecError('非法十六进制: ' + text);
		value = value * 16 + n;
	}
	return value;
}

/**
 * 一行 SLCAN 回复 → {kind:'frame'|'bell'|'text', ...}。
 * 帧：{id, data:Uint8Array, extended, fd, brs}
 */
export function parseLine(line) {
	const text = String(line).replace(/[\r\n]+$/g, '');
	if (!text.trim()) return null;
	const head = text[0];
	if (head === '\x07') return { kind: 'bell', text };
	const lower = head.toLowerCase();
	if (!'trdb'.includes(lower)) return { kind: 'text', text };

	const extended = head === head.toUpperCase();
	const fd = lower === 'd' || lower === 'b';
	const brs = lower === 'b';
	const idDigits = extended ? 8 : 3;
	if (text.length < 1 + idDigits + 1) throw new SlcanCodecError('帧太短: ' + text);

	const id = parseHex(text.slice(1, 1 + idDigits));
	const code = parseInt(text[1 + idDigits], 16);
	if (Number.isNaN(code)) throw new SlcanCodecError('DLC 非十六进制: ' + text);

	let len;
	if (fd) {
		len = SLCAN_DLC_LEN[code];
		if (len === undefined) throw new SlcanCodecError('FD DLC 非法: ' + text);
	} else {
		if (code > 8) throw new SlcanCodecError('Classic DLC 非法: ' + text);
		len = code;
	}

	const isRemote = lower === 'r';
	if (isRemote && text.length !== 1 + idDigits + 1) {
		throw new SlcanCodecError('远程帧不应带数据: ' + text);
	}
	const payload = text.slice(2 + idDigits);
	if (!isRemote && payload.length !== len * 2) {
		throw new SlcanCodecError('数据长度与 DLC 不符: ' + text);
	}
	const data = new Uint8Array(isRemote ? 0 : len);
	for (let i = 0; i < data.length; i++) {
		data[i] = parseHex(payload.slice(i * 2, i * 2 + 2));
	}
	return { kind: 'frame', id, data, extended, fd, brs, remote: isRemote };
}
