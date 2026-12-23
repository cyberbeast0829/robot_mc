// CAN OTA：OpenBootloader 协议（11-bit 标准帧、500 kbit/s、SYNC ID 0x128）。
// 真源：tools/rmc/rmc/ota.py、tools/blcan.py。
//
// 两种拓扑都走这里：
//   ① 控制器自带的 USB CDC SLCAN（新 OpenBootloader 也枚举 CDC-SLCAN）：进 bootloader
//      和 GO 回 App 时串口会断线重枚举，由调用方（firmware.js/main.js）用同一个
//      SerialPort 重新 open；
//   ② 独立 CANable/适配器：始终在 CAN 总线上，端口不断。

export const FLASH_BASE = 0x08000000;
export const APP_BASE = 0x08008000;
export const APP_END = 0x0807c000;
export const PAGE_SIZE = 0x2000;
export const BOOTLOADER_BITRATE = 500000;
export const SYNC_ID = 0x128;
export const SYNC_BYTE = 0x7f;
export const ACK = 0x79;
export const NACK = 0x1f;

export const CMD = {
	GET: 0x00,
	GET_VERSION: 0x01,
	GET_ID: 0x02,
	READ_MEMORY: 0x11,
	GO: 0x21,
	WRITE_MEMORY: 0x31,
	ERASE_MEMORY: 0x44,
};

export class OtaError extends Error {
	constructor(message, code = 'ota') {
		super(message);
		this.code = code;
	}
}

function u32be(value) {
	const bytes = new Uint8Array(4);
	new DataView(bytes.buffer).setUint32(0, value >>> 0, false);
	return bytes;
}

function hex8(value) {
	return '0x' + (value >>> 0).toString(16).toUpperCase().padStart(8, '0');
}

function concat(...parts) {
	const total = parts.reduce((n, p) => n + p.length, 0);
	const out = new Uint8Array(total);
	let offset = 0;
	for (const part of parts) {
		out.set(part, offset);
		offset += part.length;
	}
	return out;
}

// ---- 镜像解析 -------------------------------------------------------------

export function parseIntelHex(text) {
	const segments = [];
	let base = 0;
	let current = null;
	const lines = String(text).split(/\r?\n/);
	for (const raw of lines) {
		const line = raw.trim();
		if (!line) continue;
		if (line[0] !== ':') throw new OtaError('Intel HEX 行必须以 ":" 开头：' + line);
		const bytes = new Uint8Array((line.length - 1) / 2);
		for (let i = 0; i < bytes.length; i++) {
			bytes[i] = parseInt(line.substr(1 + i * 2, 2), 16);
		}
		const check = bytes.reduce((sum, b) => (sum + b) & 0xff, 0);
		if (check !== 0) throw new OtaError('Intel HEX 校验失败：' + line);
		const len = bytes[0];
		const address = (bytes[1] << 8) | bytes[2];
		const type = bytes[3];
		const payload = bytes.subarray(4, 4 + len);
		if (type === 0x00) {
			const abs = (base + address) >>> 0;
			if (current && current.address + current.data.length === abs) {
				const merged = new Uint8Array(current.data.length + payload.length);
				merged.set(current.data, 0);
				merged.set(payload, current.data.length);
				current.data = merged;
			} else {
				current = { address: abs, data: new Uint8Array(payload) };
				segments.push(current);
			}
		} else if (type === 0x01) {
			break;
		} else if (type === 0x02) {
			base = (((payload[0] << 8) | payload[1]) << 4) >>> 0;
		} else if (type === 0x04) {
			base = (((payload[0] << 8) | payload[1]) << 16) >>> 0;
		}
	}
	return segments.filter((segment) => segment.data.length);
}

export function loadFirmware(name, bytes, { base = APP_BASE } = {}) {
	const lower = String(name || '').toLowerCase();
	const isHex = lower.endsWith('.hex') || lower.endsWith('.ihx');
	if (isHex) {
		const text = new TextDecoder().decode(bytes);
		const segments = parseIntelHex(text);
		if (!segments.length) throw new OtaError('HEX 文件里没有数据段');
		return segments;
	}
	if (!bytes || !bytes.length) throw new OtaError('固件文件是空的');
	return [{ address: base, data: new Uint8Array(bytes) }];
}

export function pagesFor(segments, { flashBase = FLASH_BASE, pageSize = PAGE_SIZE } = {}) {
	const pages = new Set();
	for (const segment of segments) {
		if (!segment.data.length) continue;
		if (segment.address < flashBase) {
			throw new OtaError(`段地址 ${hex8(segment.address)} 低于 flash 基址`);
		}
		const first = Math.floor((segment.address - flashBase) / pageSize);
		const last = Math.floor((segment.address + segment.data.length - 1 - flashBase) / pageSize);
		for (let page = first; page <= last; page++) pages.add(page);
	}
	return [...pages].sort((a, b) => a - b);
}

export function validateImage(segments, { appBase = APP_BASE, appEnd = APP_END } = {}) {
	for (const segment of segments) {
		if (!segment.data.length) continue;
		const start = segment.address;
		const end = start + segment.data.length;
		if (start < appBase) {
			throw new OtaError(
				`镜像从 ${hex8(start)} 开始，低于 App 区 ${hex8(appBase)}：`
				+ ' 0x08000000..0x08007FFF 是 OpenBootloader，写进去就再也进不了升级模式。');
		}
		if (end > appEnd) {
			throw new OtaError(
				`镜像结束于 ${hex8(end)}，超过 App 区上限 ${hex8(appEnd)}：`
				+ ' 0x0807C000 之后是配置页（参数/零点/标定 LUT），不能擦。');
		}
	}
}

export function validatePages(pages, { appBase = APP_BASE, appEnd = APP_END, flashBase = FLASH_BASE, pageSize = PAGE_SIZE } = {}) {
	const first = Math.floor((appBase - flashBase) / pageSize);
	const last = Math.floor((appEnd - flashBase) / pageSize);
	const bad = pages.filter((page) => page < first || page >= last);
	if (bad.length) {
		throw new OtaError(`页 ${bad.join(',')} 不在 App 区（只允许 ${first}..${last - 1}）：`
			+ ' 低页是 bootloader，高页是配置，擦掉只能用 J-Link 重烧。');
	}
}

// ---- bootloader 客户端 ----------------------------------------------------

export class Bootloader {
	constructor(port, { syncId = SYNC_ID, timeout = 1000, log = () => {} } = {}) {
		this.port = port;
		this.syncId = syncId;
		this.timeout = timeout;
		this.log = log;
		this.pending = null;
		this.queue = [];
		this.off = port.subscribe((frame) => this._onFrame(frame));
	}

	close() {
		this.off?.();
		this.off = null;
		this.queue.length = 0;
	}

	_onFrame(frame) {
		if (frame.extended) return;
		const waiter = this.pending;
		if (waiter && waiter.ids.has(frame.id)) {
			clearTimeout(waiter.timer);
			this.pending = null;
			waiter.resolve(frame);
			return;
		}
		this.queue.push(frame);
		if (this.queue.length > 512) this.queue.shift();
	}

	_expect(ids, timeout = this.timeout) {
		const wanted = ids instanceof Set ? ids : new Set(ids);
		const index = this.queue.findIndex((frame) => wanted.has(frame.id));
		if (index >= 0) {
			const [frame] = this.queue.splice(index, 1);
			return Promise.resolve(frame);
		}
		if (this.pending) throw new OtaError('上一帧还没收到', 'busy');
		return new Promise((resolve, reject) => {
			const waiter = { ids: wanted, resolve, reject, timer: null };
			waiter.timer = setTimeout(() => {
				this.pending = null;
				reject(new OtaError(
					`等待 ${[...wanted].map((v) => '0x' + v.toString(16).toUpperCase()).join('/')} 超时`,
					'timeout'));
			}, timeout);
			this.pending = waiter;
		});
	}

	flush() {
		this.queue.length = 0;
	}

	/** 发一帧 SYNC 并等 ACK；recover 循环用。 */
	async ping(timeout = 300) {
		this.flush();
		const waiter = this._expect([this.syncId, 0x000], timeout);
		await this._send(this.syncId, new Uint8Array([SYNC_BYTE]));
		const frame = await waiter;
		return !!frame.data.length && frame.data[0] === ACK;
	}

	_send(id, data) {
		return this.port.sendFrame(id, data, { extended: false, fd: false });
	}

	async _expectAck(id, stage, { timeout = this.timeout, allowId0 = false } = {}) {
		const frame = await this._expect(allowId0 ? [id, 0x000] : [id], timeout);
		if (!frame.data.length) throw new OtaError(`${stage}: 收到的帧没有数据`);
		const value = frame.data[0];
		if (value === ACK) return;
		if (value === NACK) throw new OtaError(`${stage}: 设备返回 NACK`);
		throw new OtaError(`${stage}: 期望 ACK/NACK，收到 0x${value.toString(16)}`);
	}

	async sync(timeout = this.timeout) {
		this.queue.length = 0;
		const waiter = this._expect([this.syncId, 0x000], timeout);
		await this._send(this.syncId, new Uint8Array([SYNC_BYTE]));
		const frame = await waiter;
		if (!frame.data.length || frame.data[0] !== ACK) {
			throw new OtaError('SYNC 没有拿到 ACK');
		}
		this.log('info', 'SYNC ok（已停在 bootloader）');
	}

	async getVersion() {
		this.flush();
		await this._send(CMD.GET_VERSION, new Uint8Array(0));
		await this._expectAck(CMD.GET_VERSION, 'get_version:start');
		const version = await this._expect([CMD.GET_VERSION]);
		const extra = await this._expect([CMD.GET_VERSION]);
		await this._expectAck(CMD.GET_VERSION, 'get_version:end');
		return { version: version.data[0], extra: extra.data };
	}

	async getId() {
		this.flush();
		await this._send(CMD.GET_ID, new Uint8Array(0));
		await this._expectAck(CMD.GET_ID, 'get_id:start');
		const frame = await this._expect([CMD.GET_ID]);
		await this._expectAck(CMD.GET_ID, 'get_id:end');
		if (frame.data.length < 2) throw new OtaError('GET ID 应答长度 < 2');
		return (frame.data[0] << 8) | frame.data[1];
	}

	async readMemory(address, size) {
		if (size < 1 || size > 256) throw new OtaError('读取长度必须是 1..256');
		this.flush();
		await this._send(CMD.READ_MEMORY, concat(u32be(address), new Uint8Array([size - 1])));
		await this._expectAck(CMD.READ_MEMORY, 'read:start', { allowId0: true });
		const out = new Uint8Array(size);
		let got = 0;
		const frames = Math.ceil(size / 8);
		for (let i = 0; i < frames; i++) {
			const frame = await this._expect([CMD.READ_MEMORY, 0x000]);
			const n = Math.min(frame.data.length, size - got);
			out.set(frame.data.subarray(0, n), got);
			got += n;
		}
		await this._expectAck(CMD.READ_MEMORY, 'read:end', { allowId0: true });
		return out;
	}

	async writeMemory(address, data) {
		if (data.length < 1 || data.length > 256) throw new OtaError('写入长度必须是 1..256');
		this.flush();
		await this._send(CMD.WRITE_MEMORY, concat(u32be(address), new Uint8Array([data.length - 1])));
		await this._expectAck(CMD.WRITE_MEMORY, 'write:start');
		for (let offset = 0; offset < data.length; offset += 8) {
			let part = data.subarray(offset, offset + 8);
			if (part.length < 8) {
				const padded = new Uint8Array(8).fill(0xff);
				padded.set(part, 0);
				part = padded;
			}
			await this._send(CMD.WRITE_MEMORY, part);
		}
		await this._expectAck(CMD.WRITE_MEMORY, 'write:end');
	}

	async erasePages(pages, { timeout = 30000 } = {}) {
		if (!pages.length) throw new OtaError('页号列表为空');
		if (pages.length > 4) throw new OtaError('一条擦除命令最多 4 页（8 字节帧）');
		this.flush();
		await this._send(CMD.ERASE_MEMORY, new Uint8Array([(pages.length >> 8) & 0xff, pages.length & 0xff]));
		await this._expectAck(CMD.ERASE_MEMORY, 'erase:start');
		await this._expectAck(CMD.ERASE_MEMORY, 'erase:list');
		const payload = new Uint8Array(8);
		pages.forEach((page, index) => {
			payload[index * 2] = (page >> 8) & 0xff;
			payload[index * 2 + 1] = page & 0xff;
		});
		await this._send(CMD.ERASE_MEMORY, payload);
		await this._expectAck(CMD.ERASE_MEMORY, 'erase:end', { timeout });
	}

	async erasePagesBatched(pages, { timeout = 30000, onLog = this.log } = {}) {
		const total = Math.ceil(pages.length / 4);
		for (let index = 0; index < pages.length; index += 4) {
			const batch = pages.slice(index, index + 4);
			onLog('info', `擦除 ${Math.floor(index / 4) + 1}/${total} 页：${batch.join(',')}`);
			await this.erasePages(batch, { timeout });
		}
	}

	async go(address) {
		this.flush();
		try {
			await this._send(CMD.GO, u32be(address));
			await this._expectAck(CMD.GO, 'go:start');
			await this._expectAck(CMD.GO, 'go:end');
		} catch (error) {
			// 控制器自带 USB-CDC 的 bootloader：把 GO 的两帧 ACK 发出去后马上断开 D+、
			// App 重新枚举，最后一帧 ACK 可能在断开窗口里丢掉（Python rmc 对应处理是
			// SlcanDisconnected 容忍）。只有端口已经关了才按“已跳转”处理；独立适配器
			// 不会断，超时/NACK 仍然抛错。
			if (this.port.isOpen === false) {
				this.log('info', 'GO 后串口已断开（设备重新枚举，视为已跳转）');
				return;
			}
			throw error;
		}
	}
}

// ---- 升级流程 -------------------------------------------------------------
//
// ⚠ 台架实测（docs/DEV.md）：刚进 bootloader 后的**第一个 erase 经常 ACK 超时**，
// bootloader 会掉出升级模式；重新 SYNC 把它拉回来再擦就必成功。写/回读也会偶发
// 超时。所以擦除/写/校验都要能"重新握手 + 重试"，与 `rmc/ota.py` 的
// `_erase_with_retry` / `_write_chunk` / `_verify_chunk` 对齐——只重试首次 SYNC 是不够的。

const LEFT_BOOTLOADER_HINT = '（设备可能已离开升级模式：断电重进 bootloader 后重试）';

/** 写入/校验出错后重新握手；设备已经离开升级模式时返回 false。 */
async function resyncBoot(boot, onLog, attempts = 2) {
	for (let i = 0; i < Math.max(1, attempts); i++) {
		try {
			await boot.sync(1000);
			onLog('info', '重新握手成功，继续 …');
			return true;
		} catch {
			await new Promise((resolve) => setTimeout(resolve, 50));
		}
	}
	return false;
}

/** 握手，失败按次数重试（第一次进 bootloader 时用）。 */
async function syncWithRetry(boot, attempts, onLog, timeout = 1000) {
	let last = null;
	for (let i = 0; i < Math.max(1, attempts); i++) {
		try {
			onLog('dim', `SYNC 握手（第 ${i + 1}/${Math.max(1, attempts)} 次）…`);
			await boot.sync(timeout);
			return;
		} catch (error) {
			last = error;
			onLog('warn', `SYNC 失败（第 ${i + 1}/${Math.max(1, attempts)} 次）：${error.message}`);
			await new Promise((resolve) => setTimeout(resolve, 100));
		}
	}
	throw new OtaError('连不上 bootloader：' + (last ? last.message : '无应答')
		+ '（确认适配器 500 kbit/s、接线/终端电阻、板子是否真的进了升级模式）');
}

/** 擦除：失败就重新握手再试。 */
async function eraseWithRetry(boot, pageList, { timeout, attempts, onLog }) {
	let last = null;
	for (let i = 0; i < Math.max(1, attempts); i++) {
		try {
			await boot.erasePagesBatched(pageList, { timeout, onLog });
			return;
		} catch (error) {
			last = error;
			onLog('warn', `擦除失败（第 ${i + 1}/${Math.max(1, attempts)} 次）：${error.message}`);
			if (i + 1 >= Math.max(1, attempts)) break;
			onLog('info', '重新握手后重试擦除 …');
			await syncWithRetry(boot, 1, onLog);
		}
	}
	throw new OtaError('擦除始终失败：' + (last ? last.message : '未知错误') + LEFT_BOOTLOADER_HINT);
}

async function writeChunk(boot, address, part, onLog) {
	for (let attempt = 0; attempt < 2; attempt++) {
		try {
			await boot.writeMemory(address, part);
			return;
		} catch (error) {
			if (attempt > 0 || !(await resyncBoot(boot, onLog))) {
				throw new OtaError(`写入 ${hex8(address)} 失败：${error.message}${LEFT_BOOTLOADER_HINT}`);
			}
			onLog('warn', `重试写入 ${hex8(address)} …`);
		}
	}
}

async function verifyChunk(boot, address, expected, onLog) {
	let detail = '读回数据不一致';
	let failAt = address;
	for (let attempt = 0; attempt < 2; attempt++) {
		let actual = null;
		try {
			actual = await boot.readMemory(address, expected.length);
		} catch (error) {
			detail = `读取超时（${error.message}）`;
		}
		if (actual) {
			let same = actual.length === expected.length;
			for (let i = 0; same && i < expected.length; i++) {
				if (actual[i] !== expected[i]) {
					same = false;
					failAt = address + i;
					detail = `读到 0x${actual[i].toString(16)}，期望 0x${expected[i].toString(16)}`;
				}
			}
			if (same) return;
		}
		onLog('warn', `校验 ${hex8(address)} 失败（${detail}）${attempt === 0 ? '，重新握手后重试 …' : ''}`);
		if (attempt === 0 && !(await resyncBoot(boot, onLog))) break;
	}
	throw new OtaError(`校验失败 @${hex8(failAt)}：${detail}${LEFT_BOOTLOADER_HINT}`);
}

export async function upgradeFirmware({
	port, segments, pages, chunkSize = 256, verify = true, verifyBlock = 64,
	goAddr = APP_BASE, syncAttempts = 3, eraseAttempts = 3, eraseTimeout = 120000,
	onLog = () => {}, onProgress = () => {},
}) {
	validateImage(segments);
	const pageList = pages && pages.length ? pages : pagesFor(segments);
	validatePages(pageList);
	if (!(chunkSize >= 1 && chunkSize <= 256)) throw new OtaError('chunkSize 必须是 1..256');
	if (!(verifyBlock >= 1 && verifyBlock <= 256)) throw new OtaError('verifyBlock 必须是 1..256');

	const boot = new Bootloader(port, { log: onLog });
	try {
		await syncWithRetry(boot, syncAttempts, onLog);

		const devId = await boot.getId();
		onLog('info', `bootloader 在线，设备 ID 0x${devId.toString(16).toUpperCase()}`);

		await eraseWithRetry(boot, pageList, { timeout: eraseTimeout, attempts: eraseAttempts, onLog });
		onLog('ok', `已擦除 ${pageList.length} 页`);

		const totalBytes = segments.reduce((n, s) => n + s.data.length, 0);
		let written = 0;
		for (const segment of segments) {
			for (let offset = 0; offset < segment.data.length; offset += chunkSize) {
				const part = segment.data.subarray(offset, offset + chunkSize);
				await writeChunk(boot, segment.address + offset, part, onLog);
				written += part.length;
				onProgress(written, totalBytes);
			}
			onLog('dim', `段 ${hex8(segment.address)}（${segment.data.length} B）写完`);
		}
		onLog('ok', `写入完成：${totalBytes} 字节`);

		if (verify) {
			onLog('info', `回读校验（${verifyBlock} 字节/块）…`);
			let checked = 0;
			for (const segment of segments) {
				for (let offset = 0; offset < segment.data.length; offset += verifyBlock) {
					const expected = segment.data.subarray(offset, offset + verifyBlock);
					await verifyChunk(boot, segment.address + offset, expected, onLog);
					checked += expected.length;
				}
			}
			onLog('ok', `回读校验通过（${checked} 字节）`);
		}

		await boot.go(goAddr);
		onLog('ok', `已跳转到 ${hex8(goAddr)}`);
		return { pages: pageList, bytes: totalBytes };
	} finally {
		boot.close();
	}
}

/** 变砖恢复：500 kbit/s 上持续发 SYNC，等用户给板子上电（bootloader 200 ms 窗口）。 */
export async function recoverLoop({ port, seconds = 60, onLog = () => {} }) {
	const boot = new Bootloader(port, { log: onLog });
	try {
		const deadline = Date.now() + seconds * 1000;
		while (Date.now() < deadline) {
			try {
				if (await boot.ping(300)) {
					onLog('ok', 'bootloader 已应答（SYNC ACK）');
					return true;
				}
			} catch {
				// 继续等
			}
			await new Promise((resolve) => setTimeout(resolve, 100));
		}
		return false;
	} finally {
		boot.close();
	}
}
