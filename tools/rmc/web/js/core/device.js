// 单节点设备对象：描述符树、参数读写、信息、备份/恢复。
// 用法与 rmc 的 Device 对齐：dev.read("config.i_max") / dev.write(...) / dev.call(...)

import { EndpointClient, EpError } from './endpoint.js';
import { isAction, isReadable, isWritable, sameValue, toJsonValue } from './cb.js';

export class Device {
	constructor(bus, nodeId, { onWarn = null } = {}) {
		this.bus = bus;
		this.node = nodeId;
		this.client = new EndpointClient(bus, nodeId, { onWarn });
		this.descriptor = [];
		this.byName = new Map();
		this.byId = new Map();
		this.crc = 0;
		this.serial = null;
	}

	async connect(onProgress) {
		await this.fetchDescriptor(onProgress);
		return this;
	}

	async fetchDescriptor(onProgress) {
		const raw = await this.client.fetchDescriptor(onProgress);
		const text = new TextDecoder('utf-8').decode(raw);
		let parsed;
		try {
			parsed = JSON.parse(text);
		} catch (error) {
			throw new EpError('描述符不是合法 JSON：' + error.message, 'descriptor');
		}
		if (!Array.isArray(parsed)) throw new EpError('描述符不是数组', 'descriptor');
		this.descriptor = parsed;
		this.byName = new Map(parsed.map((ep) => [ep.name, ep]));
		this.byId = new Map(parsed.map((ep) => [ep.id, ep]));
		this.crc = this.client.crc;
		return parsed;
	}

	get endpoints() {
		return this.descriptor;
	}

	entry(name) {
		const ep = this.byName.get(String(name));
		if (!ep) throw new EpError('没有这个 endpoint: ' + name, 'missing');
		return ep;
	}

	groups() {
		const order = [];
		const map = new Map();
		for (const ep of this.descriptor) {
			const prefix = ep.name.includes('.') ? ep.name.split('.')[0] : '(root)';
			if (!map.has(prefix)) {
				map.set(prefix, []);
				order.push(prefix);
			}
			map.get(prefix).push(ep);
		}
		const rank = (name) => ['config', 'telemetry', 'timing', 'system', 'action']
			.indexOf(name) === -1 ? 99 : ['config', 'telemetry', 'timing', 'system', 'action'].indexOf(name);
		order.sort((a, b) => rank(a) - rank(b) || a.localeCompare(b));
		return order.map((name) => ({ name, endpoints: map.get(name) }));
	}

	async read(name) {
		const ep = this.entry(name);
		if (isAction(ep)) throw new EpError(`${ep.name} 是动作端点，请用 call`, 'action');
		if (!isReadable(ep)) throw new EpError(`${ep.name} 是只写端点`, 'writeonly');
		return this.client.read(ep);
	}

	async write(name, value, { verify = true } = {}) {
		const ep = this.entry(name);
		if (isAction(ep)) throw new EpError(`${ep.name} 是动作端点，请用 call`, 'action');
		if (!isWritable(ep)) throw new EpError(`${ep.name} 是只读端点`, 'readonly');
		const result = await this.client.write(ep, value, { verify });
		return result;
	}

	async call(name) {
		const ep = this.entry(name);
		if (!isAction(ep)) throw new EpError(`${ep.name} 不是动作端点`, 'notaction');
		await this.client.call(ep);
	}

	async readSerialNumber() {
		if (this.serial !== null) return this.serial;
		if (!this.byName.has('system.serial_number')) return null;
		try {
			const value = await this.read('system.serial_number');
			this.serial = typeof value === 'bigint' ? value : BigInt(value);
		} catch {
			this.serial = null;
		}
		return this.serial;
	}

	get serialHex() {
		return this.serial === null ? null : '0x' + this.serial.toString(16).toUpperCase().padStart(16, '0');
	}

	async readOptional(name) {
		if (!this.byName.has(name)) return undefined;
		try {
			return await this.read(name);
		} catch {
			return undefined;
		}
	}

	async info() {
		const info = {
			node: this.node,
			transport: this.bus.port.describe ? this.bus.port.describe() : 'CAN',
			descriptor_crc: '0x' + (this.crc & 0xffff).toString(16).toUpperCase().padStart(4, '0'),
			endpoints: this.descriptor.length,
		};
		const serial = await this.readSerialNumber();
		info.serial_number = this.serialHex || 'unknown';
		info.can_id = await this.readOptional('config.can_id');
		for (const key of ['major', 'minor', 'revision', 'unreleased']) {
			const value = await this.readOptional('system.fw_version_' + key);
			if (value !== undefined) info['fw_' + key] = value;
		}
		for (const key of ['major', 'minor', 'variant']) {
			const value = await this.readOptional('system.hw_version_' + key);
			if (value !== undefined) info['hw_' + key] = value;
		}
		info.config_schema = await this.readOptional('system.config_schema');
		info.prefs_loaded = await this.readOptional('system.prefs_loaded');
		info.prefs_sequence = await this.readOptional('system.prefs_sequence');
		return info;
	}

	persistEndpoints() {
		return this.descriptor.filter((ep) => ep.persist && isReadable(ep));
	}

	async backup(onProgress) {
		const values = {};
		const errors = {};
		const list = this.persistEndpoints();
		let index = 0;
		for (const ep of list) {
			index++;
			try {
				values[ep.name] = toJsonValue(await this.read(ep.name));
			} catch (error) {
				errors[ep.name] = error.message;
			}
			onProgress?.(index, list.length, ep.name);
		}
		const data = {
			format: 'rmc-backup',
			version: 1,
			created: new Date().toISOString(),
			transport: this.bus.port.describe ? this.bus.port.describe() : 'CAN',
			node: this.node,
			descriptor_crc: '0x' + (this.crc & 0xffff).toString(16).toUpperCase().padStart(4, '0'),
			values,
		};
		if (Object.keys(errors).length) data.errors = errors;
		return data;
	}

	async restore(data, { dryRun = false, onProgress } = {}) {
		const values = (data && data.values) || data || {};
		const results = [];
		const names = Object.keys(values).sort();
		let index = 0;
		for (const name of names) {
			index++;
			const value = values[name];
			const record = { name, before: null, after: null, status: '', error: '' };
			const ep = this.byName.get(name);
			if (!ep) {
				record.status = '跳过';
				record.error = '本固件没有这个 endpoint';
				results.push(record);
				continue;
			}
			if (!isWritable(ep)) {
				record.status = '跳过';
				record.error = '只读端点';
				results.push(record);
				continue;
			}
			try {
				if (isReadable(ep)) record.before = toJsonValue(await this.read(name));
			} catch {
				record.before = null;
			}
			if (record.before !== null && sameValue(record.before, value)) {
				record.status = '相同';
				record.after = record.before;
				results.push(record);
				onProgress?.(index, names.length, record);
				continue;
			}
			if (dryRun) {
				record.status = '将写入';
				record.after = value;
				results.push(record);
				onProgress?.(index, names.length, record);
				continue;
			}
			try {
				const readBack = await this.write(name, value);
				record.after = toJsonValue(readBack);
				record.status = readBack === null || sameValue(readBack, value) ? '已写入' : '被限幅/拒绝';
			} catch (error) {
				record.status = '失败';
				record.error = error.message;
			}
			results.push(record);
			onProgress?.(index, names.length, record);
		}
		return results;
	}
}
