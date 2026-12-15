// 总线扫描：只听不发，按 (source, msgtype) 计数，并解出心跳。

import { CB_MSG, cbMsgName, errorFlagsText, unpackHeartbeat, AXIS_STATE_NAMES } from './cb.js';

/**
 * @returns {Promise<Map<number, {counts: Map<number, number>, total: number, heartbeat: object|null, firstSeen: number}>>}
 */
export async function scanBus(bus, seconds = 2.0, { gearRatio = 1 } = {}) {
	const nodes = new Map();
	const off = bus.subscribe((fields, data) => {
		if (fields.src === 0 || fields.src === bus.masterId) return;
		let node = nodes.get(fields.src);
		if (!node) {
			node = { counts: new Map(), total: 0, heartbeat: null, firstSeen: Date.now() };
			nodes.set(fields.src, node);
		}
		node.total++;
		node.counts.set(fields.msgtype, (node.counts.get(fields.msgtype) || 0) + 1);
		if (fields.msgtype === CB_MSG.HEARTBEAT) {
			try {
				node.heartbeat = unpackHeartbeat(data, gearRatio);
			} catch {
				node.heartbeat = null;
			}
		}
	});
	await new Promise((resolve) => setTimeout(resolve, Math.max(0.2, seconds) * 1000));
	off();
	return nodes;
}

export function describeScan(nodes) {
	const lines = [];
	for (const [src, node] of [...nodes].sort((a, b) => a[0] - b[0])) {
		const parts = [...node.counts]
			.sort((a, b) => b[1] - a[1])
			.map(([msgtype, count]) => `${cbMsgName(msgtype)}×${count}`);
		lines.push(`节点 ${src}：共 ${node.total} 帧 — ${parts.join('  ')}`);
		if (node.heartbeat) {
			lines.push(`  心跳：状态 ${AXIS_STATE_NAMES[node.heartbeat.axisState] || node.heartbeat.axisState}`
				+ `，模式 ${node.heartbeat.controlMode}，错误 ${errorFlagsText(node.heartbeat.errFlags)}`
				+ `，位置 ${(node.heartbeat.pos / (2 * Math.PI)).toFixed(3)} 转`
				+ `，速度 ${(node.heartbeat.vel / (2 * Math.PI) * 60).toFixed(1)} RPM`
				+ `，温度 ${node.heartbeat.motTemp.toFixed(1)} °C`);
		}
	}
	return lines;
}
