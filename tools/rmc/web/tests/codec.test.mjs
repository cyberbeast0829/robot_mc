// CRC / 29-bit ID / SLCAN 行 / 参数编解码的纯函数测试。
import test from 'node:test';
import assert from 'node:assert/strict';

import { crc16 } from '../js/core/crc.js';
import {
	cbId, cbIdFields, decodeValue, encodeValue, floatToUint, uintToFloat,
	packCsp, packCsv, packMitCmd, unpackMitCmd, unpackMitRsp, unpackHeartbeat,
} from '../js/core/cb.js';
import { encodeFrame, parseLine } from '../js/core/slcan_codec.js';

const hex = (bytes) => Buffer.from(bytes).toString('hex');

test('crc16 与 Python rmc 的固定向量一致', () => {
	assert.equal(crc16(new Uint8Array(0)), 0x1337);
	assert.equal(crc16(new TextEncoder().encode('[]')), 0x3c09);
	assert.equal(crc16(new TextEncoder().encode('hello')), 0xe3e7);
	assert.equal(crc16(Uint8Array.from({ length: 16 }, (_, i) => i)), 0xf678);
});

test('29-bit ID 编解码往返', () => {
	assert.equal(cbId(4, 0x24, 0xfe, 0x01, 2), 0x1093f806);
	assert.deepEqual(cbIdFields(0x1093f806), { pri: 4, msgtype: 0x24, dest: 0xfe, src: 1, seq: 2 });
	for (const pri of [0, 4, 6]) {
		for (const msgtype of [0x00, 0x20, 0x25, 0xc0]) {
			const id = cbId(pri, msgtype, 3, 7, 1);
			assert.deepEqual(cbIdFields(id), { pri, msgtype, dest: 3, src: 7, seq: 1 });
		}
	}
});

test('参数值编解码（小端）', () => {
	assert.equal(hex(encodeValue('uint64', 0x0102030405060708n)), '0807060504030201');
	assert.equal(hex(encodeValue('float', 1.5)), '0000c03f');
	assert.equal(hex(encodeValue('bool', true)), '01');
	assert.equal(hex(encodeValue('int16', -2)), 'feff');
	for (const [type, value] of [
		['uint64', 0x0123456789abcdefn], ['int64', -1234567890123n],
		['float', -3.25], ['double', 1e-9], ['bool', false], ['uint8', 255],
		['int32', -2147483648], ['uint32', 4294967295], ['int16', -32768],
	]) {
		assert.deepEqual(decodeValue(type, encodeValue(type, value)), value, type);
	}
	assert.throws(() => encodeValue('float', NaN), /NaN/);
});

test('SLCAN 帧格式化：扩展/标准/FD', () => {
	assert.equal(encodeFrame(0x1093f806, Uint8Array.of(1, 2, 3), { extended: true }), 'T1093F8063010203');
	assert.equal(encodeFrame(0x128, Uint8Array.of(0x7f), { extended: false }), 't12817F');
	assert.equal(
		encodeFrame(0x1fffffff, Uint8Array.from({ length: 12 }, () => 0), { extended: true, fd: true }),
		'D1FFFFFFF9' + '00'.repeat(12));
	assert.throws(() => encodeFrame(1, new Uint8Array(9), { extended: false }), /8 字节/);
	assert.throws(() => encodeFrame(1, new Uint8Array(9), { extended: true, fd: true }), /FD/);
});

test('SLCAN 行解析：帧、BEL、文本、非法', () => {
	assert.deepEqual(parseLine('T1093F8063010203\r'), {
		kind: 'frame', id: 0x1093f806, data: Uint8Array.of(1, 2, 3),
		extended: true, fd: false, brs: false, remote: false,
	});
	const std = parseLine('t12817F');
	assert.equal(std.kind, 'frame');
	assert.equal(std.extended, false);
	assert.deepEqual([...std.data], [0x7f]);
	assert.equal(parseLine('\x07').kind, 'bell');
	assert.equal(parseLine('V1013').kind, 'text');
	assert.equal(parseLine('   '), null);
	assert.throws(() => parseLine('T1093F806301'), /长度/);
	assert.throws(() => parseLine('T1093F8060G01'), /DLC/);
});

test('MIT 响应的定标与固件同式', () => {
	assert.equal(floatToUint(0, -12.5, 12.5, 16), 32767);
	assert.ok(Math.abs(uintToFloat(32767, -12.5, 12.5, 16)) < 1e-3);
	assert.equal(uintToFloat(0, -12.5, 12.5, 16), -12.5);
	const ranges = { posMax: 12.5, velMax: 30, curMax: 108, tauMax: 5 };
	const rsp = unpackMitRsp(Uint8Array.of(
		0x7f, 0xff, // pos ≈ 0
		0x80, 0x03, // vel = 0, err = 3
		0x80, 0x05, // current = 0, mode = 5
		100, 80, // 50 °C, 30 °C
	), ranges);
	assert.ok(Math.abs(rsp.pos) < 1e-3);
	assert.ok(Math.abs(rsp.vel) < 0.02);
	assert.ok(Math.abs(rsp.current) < 0.06);
	assert.equal(rsp.err, 3);
	assert.equal(rsp.errName, 'controller');
	assert.equal(rsp.mode, 5);
	assert.equal(rsp.modeName, 'position');
	assert.equal(rsp.motTemp, 50);
	assert.equal(rsp.mosTemp, 30);
	assert.equal(rsp.posClipped, false);
	// 0xFFFF / 0x0000 是 16 位位置字段的饱和边界；多圈绝对位置超出范围时停在这里。
	const top = unpackMitRsp(Uint8Array.of(0xff, 0xff, 0, 0, 0, 0, 0, 0), ranges);
	const bottom = unpackMitRsp(Uint8Array.of(0, 0, 0, 0, 0, 0, 0, 0), ranges);
	assert.equal(top.pos, 12.5);
	assert.equal(bottom.pos, -12.5);
	assert.equal(top.posClipped, true);
	assert.equal(bottom.posClipped, true);
});

test('MIT 命令帧与 Python rmc 位级一致；NaN 不得变成满量程指令', () => {
	const ranges = {
		posMax: 12.5, mitVelMax: 65, velMax: 30, kpMax: 500, kdMax: 5, tauMax: 5, curMax: 108,
	};
	const frame = packMitCmd(ranges, 1.25, -2.5, 20, 0.2, 0.5);
	// tools.rmc.rmc.realtime.pack_mit_cmd 的固定向量。
	assert.equal(hex(frame), '8ccc7b00a30a38cc');
	const cmd = unpackMitCmd(frame, ranges);
	assert.ok(Math.abs(cmd.pos - 1.25) < 0.001);
	assert.ok(Math.abs(cmd.vel - -2.5) < 0.03);
	assert.ok(Math.abs(cmd.kp - 20) < 0.15);
	assert.ok(Math.abs(cmd.kd - 0.2) < 0.002);
	assert.ok(Math.abs(cmd.tau - 0.5) < 0.003);
	assert.throws(() => packMitCmd(ranges, 0, 0, 0, 0, NaN), /NaN/);
	assert.throws(() => packMitCmd(ranges, NaN, 0, 0, 0, 0), /NaN/);

	// config.v_max=0 时固件 MIT 线上量程回退 1 rad/s，而不是 CSV 用的 30。
	const zeroVel = { posMax: 12.5, velMax: 30, mitVelMax: 1, curMax: 108 };
	const bound = packMitCmd(zeroVel, 0, 2, 0, 0, 0);
	assert.ok(unpackMitCmd(bound, zeroVel).vel <= 1.001);
});

test('CSP/CSV 帧布局（大端）', () => {
	// Classic CSP：f32 deg + int16 rpm + int16 0.1A
	const frame = packCsp(90, 30, 4.5, false);
	const dv = new DataView(frame.buffer);
	assert.equal(dv.getFloat32(0, false), 90);
	assert.equal(dv.getInt16(4, false), 30);
	assert.equal(dv.getInt16(6, false), 45);
	// FD CSP：三个 f32
	const fd = packCsp(90, 30, 4.5, true);
	const fdv = new DataView(fd.buffer);
	assert.equal(fdv.getFloat32(0, false), 90);
	assert.equal(fdv.getFloat32(4, false), 30);
	assert.equal(fdv.getFloat32(8, false), 4.5);
	// CSV：两个 f32
	const csv = packCsv(60, 2);
	assert.equal(new DataView(csv.buffer).getFloat32(0, false), 60);
	assert.equal(new DataView(csv.buffer).getFloat32(4, false), 2);
});

test('心跳解码（Classic 8 字节）', () => {
	const data = Uint8Array.of(
		(2 << 5) | 0x02,
		(8 << 4) | 5,
		80,
		0x00, 100, // pos = 1.00 turn
		0x00, 50, // vel = 0.50 turn/s
		4, // 2 A
	);
	const hb = unpackHeartbeat(data, 1);
	assert.equal(hb.life, 2);
	assert.equal(hb.errFlags, 0x02);
	assert.equal(hb.axisState, 8);
	assert.equal(hb.controlMode, 5);
	assert.equal(hb.motTemp, 30);
	assert.equal(hb.posTurns, 1);
	assert.ok(Math.abs(hb.velTurns - 0.5) < 1e-9);
	assert.equal(hb.current, 2);
	assert.equal(hb.posClipped, false);
	const clipped = unpackHeartbeat(Uint8Array.of(0, 8, 80, 0x7f, 0xff, 0, 0, 4), 9);
	assert.equal(clipped.posClipped, true);
	const clippedLow = unpackHeartbeat(Uint8Array.of(0, 8, 80, 0x80, 0x00, 0, 0, 4), 9);
	assert.equal(clippedLow.posClipped, true);
});
