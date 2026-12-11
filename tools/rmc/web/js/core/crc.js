// 与 Core/Src/endpoint.c、tools/rmc/rmc/protocol.py 一致的 CRC16（描述符校验 / 接口版本）。
// 多项式 0x3D65，初值 0x1337，不取反、不异或输出。
export const CRC16_POLY = 0x3d65;
export const CRC16_INIT = 0x1337;

export function crc16(bytes, remainder = CRC16_INIT) {
	let r = remainder & 0xffff;
	for (let i = 0; i < bytes.length; i++) {
		r ^= (bytes[i] & 0xff) << 8;
		for (let bit = 0; bit < 8; bit++) {
			r = (r & 0x8000) ? ((r << 1) ^ CRC16_POLY) & 0xffff : (r << 1) & 0xffff;
		}
	}
	return r;
}

export function crc16Hex(bytes) {
	return '0x' + crc16(bytes).toString(16).toUpperCase().padStart(4, '0');
}
