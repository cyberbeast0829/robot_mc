// 写路径的健壮性：设备不回 PARAM_WRITE ACK 时（台架实测 fw 1.1.4.1 就是这样）
// 以读回值判定成功，并且只提醒一次；verify=false 时仍然报错。
import test from 'node:test';
import assert from 'node:assert/strict';

import { CyberBus } from '../js/core/bus.js';
import { Device } from '../js/core/device.js';
import { MockDevicePort } from '../js/core/mock.js';

const PARAMS = [
	{ id: 1, name: 'config.input_mode', type: 'int32', access: 'rw', value: 2 },
	{ id: 2, name: 'config.i_max', type: 'float', access: 'rw', value: 12 },
];

/** 不回写应答的假设备（ACK 帧丢掉），但写入本身生效。 */
class NoWriteAckPort extends MockDevicePort {
	_emit(msgtype, data, opts) {
		if (msgtype === 0x21) return;      // 吞掉 PARAM_WRITE 应答
		return super._emit(msgtype, data, opts);
	}
}

async function open(Cls = NoWriteAckPort) {
	const port = new Cls({ node: 1, params: PARAMS });
	const bus = new CyberBus(port, { masterId: 0xfe });
	const warns = [];
	const device = new Device(bus, 1, { onWarn: (kind, text) => warns.push(`${kind}: ${text}`) });
	await device.connect();
	return { port, bus, device, warns };
}

test('设备不回写 ACK：以读回值判定成功，并且只提醒一次', async () => {
	const { device, bus, warns } = await open();
	const first = await device.write('config.input_mode', 3);
	assert.equal(first, 3, '读回值就是写入结果');
	assert.equal(warns.length, 1, '只提醒一次');
	assert.match(warns[0], /没有回写应答/);

	const second = await device.write('config.input_mode', 1);
	assert.equal(second, 1);
	assert.equal(warns.length, 1, '第二次不再刷屏');

	const float = await device.write('config.i_max', 7.5);
	assert.equal(float, 7.5);
	await bus.close();
});

test('设备不回写 ACK 且 verify=false：仍然报"写没有应答"', async () => {
	const { device, bus } = await open();
	await assert.rejects(
		() => device.write('config.input_mode', 3, { verify: false }),
		/写没有应答/);
	await bus.close();
});

test('正常设备（会回 ACK）：不产生提醒，也照常读回校验', async () => {
	const { device, bus, warns } = await open(MockDevicePort);
	assert.equal(await device.write('config.input_mode', 3), 3);
	assert.equal(warns.length, 0);
	await bus.close();
});
