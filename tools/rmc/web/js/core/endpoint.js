// Endpoint 层：描述符下载 + 参数读写 + 动作调用。
// 与 tools/rmc/rmc/transport/can.py 的 CanLink 逐位对齐。

import { crc16 } from './crc.js';
import {
	CB_MSG, CB_PRI, CB_READ_MORE, CB_WRITE_MORE,
	decodeValue, encodeValue, typeSize,
} from './cb.js';

const DESC_STALL_MS = 3000;

export class EpError extends Error {
	constructor(message, code = 'ep') {
		super(message);
		this.code = code;
	}
}

export class EndpointClient {
	constructor(bus, node, { onWarn = null } = {}) {
		this.bus = bus;
		this.node = node;
		this.crc = 0;
		this.onWarn = onWarn;
		this.ackWarned = false;
		this.ackBroken = false;
	}

	/** 下载并校验描述符，返回 Uint8Array（ASCII JSON）。 */
	async fetchDescriptor(onProgress) {
		let lastError = null;
		for (let attempt = 0; attempt < 3; attempt++) {
			try {
				return await this._fetchDescriptorOnce(onProgress);
			} catch (error) {
				if (error.code === 'no_reply') throw error;
				lastError = error;
			}
		}
		throw lastError;
	}

	_fetchDescriptorOnce(onProgress) {
		return this.bus.exclusive(async () => {
			// 上一次被中断的下载会让固件继续往后推（cb_desc_active 一直有效），
			// 所以发请求前先清掉收件箱里的旧帧，再发新请求让固件从偏移 0 重来。
			this.bus.purge({ msgtype: CB_MSG.DESC_DATA, node: this.node });
			const mk = () => this.bus.waitFor({
				msgtype: CB_MSG.DESC_DATA, node: this.node, timeout: DESC_STALL_MS,
			});
			// 先登记等待器再发请求：设备的应答可能在 USB 写完成之前就开始了
			let waiter = mk();
			try {
				const req = new Uint8Array(4); // offset u32 LE = 0
				await this.bus.sendNow(CB_MSG.DESC_READ, this.node, req, { priority: CB_PRI.CONFIG });

				let total = null;
				let jsonCrc = 0;
				let data = new Uint8Array(0);

				for (;;) {
					let rsp;
					try {
						rsp = await waiter;
					} catch (error) {
						if (total === null) {
							throw new EpError(
								`节点 ${this.node} 没有回应描述符请求：检查 config.can_prot=1（CYBERBEAST）、`
								+ '速率（Classic 下要等于 config.can_baud）、节点号与接线/终端电阻；'
								+ '如果刚才是 native 模式（config.usb_proto=0），CDC 口不是 SLCAN。',
								'no_reply');
						}
						throw new EpError(`描述符下载中断（${data.length}/${total} 字节）`, 'partial');
					}
					waiter = mk(); // 立刻补下一个，避免帧间空窗
					const chunk = rsp.data;
					if (total === null) {
						// 上一次被中断的下载会留下最多 2 KB 残留帧（固件 TX 环），
						// 它们先于新会话的元数据到达。元数据帧的判据是
						// [00 00][total u32 LE][crc u16 LE] 且 total 合理；
						// 其它帧一律当残留丢掉，否则会把 JSON 文本当成长度。
						if (chunk.length < 8 || chunk[0] !== 0 || chunk[1] !== 0) continue;
						const dv = new DataView(chunk.buffer, chunk.byteOffset, chunk.byteLength);
						const candidate = dv.getUint32(2, true);
						if (!(candidate > 16 && candidate <= 0x10000)) continue;
						total = candidate;
						jsonCrc = dv.getUint16(6, true);
						onProgress?.(0, total);
						continue;
					}
					if (chunk.length < 2) continue;
					const offset = chunk[0] | (chunk[1] << 8);
					if (offset < data.length) continue; // 重复帧
					if (offset !== data.length) {
						throw new EpError(`描述符分片丢失（收到偏移 ${offset}，期望 ${data.length}）`, 'gap');
					}
					const payload = chunk.subarray(2);
					const next = new Uint8Array(Math.min(total, data.length + payload.length));
					next.set(data, 0);
					next.set(payload.subarray(0, next.length - data.length), data.length);
					data = next;
					onProgress?.(data.length, total);
					if (data.length >= total) break;
				}

				if (crc16(data) !== jsonCrc) {
					throw new EpError('描述符 CRC 校验失败（可能有上一次请求的残留帧）', 'crc');
				}
				this.crc = jsonCrc;
				return data;
			} finally {
				this.bus.cancelWaiter(waiter);
			}
		});
	}

	read(ep) {
		return this.bus.exclusive(() => this._readLocked(ep));
	}

	async _readLocked(ep) {
		const size = typeSize(ep.type);
		const out = new Uint8Array(size);
		let got = 0;
		while (got < size) {
			const want = Math.min(this.bus.chunkMax, size - got);
			const seq = this.bus.nextSeq();
			const req = new Uint8Array(8);
			req[0] = 0;
			req[1] = (ep.id >> 8) & 0xff;
			req[2] = ep.id & 0xff;
			req[3] = want;
			new DataView(req.buffer).setUint32(4, got, false);

			this.bus.purge({ msgtype: CB_MSG.PARAM_READ, node: this.node });
			const waiter = this.bus.waitFor({
				msgtype: CB_MSG.PARAM_READ, node: this.node, seq, timeout: 1500,
			});
			try {
				await this.bus.sendNow(CB_MSG.PARAM_READ, this.node, req, {
					priority: CB_PRI.CONFIG, seq,
				});
			} catch (error) {
				this.bus.cancelWaiter(waiter);
				throw error;
			}
			let rsp;
			try {
				rsp = await waiter;
			} catch (error) {
				throw new EpError(`${ep.name}: 读超时（设备没应答）`, 'timeout');
			}
			const data = rsp.data;
			if (data.length < 4) throw new EpError(`${ep.name}: 应答太短（${data.length} 字节）`, 'short');
			const rspEp = (data[1] << 8) | data[2];
			const n = data[3];
			if (rspEp !== ep.id || data.length < 4 + n) {
				throw new EpError(`${ep.name}: 应答格式不对（ep=${rspEp} n=${n}）`, 'format');
			}
			if (n === 0) {
				throw new EpError(`${ep.name}: 没有返回数据（只写端点，或当前状态不允许读）`, 'empty');
			}
			out.set(data.subarray(4, 4 + n), got);
			got += n;
			if (got < size && !(data[0] & CB_READ_MORE)) {
				throw new EpError(`${ep.name}: 只回了 ${got}/${size} 字节`, 'short');
			}
		}
		return decodeValue(ep.type, out);
	}

	/**
	 * 写端点。
	 *
	 * ⚠ 台架实测（fw 1.1.4.1，2026-12-12）：这台设备的 **PARAM_WRITE 应答帧是坏的**
	 * （ID 的 src 字段和载荷都不对，`rmc` 的 Python 实现同样报"写没有应答"），
	 * 但**写入本身是生效的**。所以这里不把 ACK 当成败依据：
	 *   - ACK 只等 `ackTimeout`（默认 400 ms；确认过"这台设备不回 ACK"之后降到 60 ms）；
	 *   - `verify` 时以**读回值**为准（协议本身也是这么要求的：ACK 不带成败位）；
	 *   - 只在第一次提醒一句，别每次写都刷屏。
	 */
	write(ep, value, { verify = true, ackTimeout = 400 } = {}) {
		let bytes;
		try {
			bytes = encodeValue(ep.type, value);
		} catch (error) {
			return Promise.reject(new EpError(`${ep.name}: ${error.message}`, 'encode'));
		}
		const frames = [];
		const head = (flags, len) => [flags, (ep.id >> 8) & 0xff, ep.id & 0xff, len];
		if (this.bus.fd || bytes.length <= 4) {
			frames.push(new Uint8Array([...head(0, bytes.length), ...bytes]));
		} else {
			if (bytes.length > 8) {
				return Promise.reject(new EpError('Classic CAN 只能写 ≤8 字节', 'length'));
			}
			frames.push(new Uint8Array([...head(CB_WRITE_MORE, bytes.length), ...bytes.subarray(0, 4)]));
			frames.push(new Uint8Array([...head(0, bytes.length), ...bytes.subarray(4)]));
		}

		return this.bus.exclusive(async () => {
			this.bus.purge({ msgtype: CB_MSG.PARAM_WRITE, node: this.node });
			// 已知不回 ACK 的设备不用每次等满超时
			const timeout = this.ackBroken ? 60 : ackTimeout;
			const waiter = this.bus.waitFor({
				msgtype: CB_MSG.PARAM_WRITE, node: this.node, timeout,
				match: (fields, frame) => frame.data.length >= 3
					&& (((frame.data[1] << 8) | frame.data[2]) === ep.id),
			});
			try {
				for (const frame of frames) {
					await this.bus.sendNow(CB_MSG.PARAM_WRITE, this.node, frame, { priority: CB_PRI.CONFIG });
				}
			} catch (error) {
				this.bus.cancelWaiter(waiter);
				throw error;
			}
			let ackMissing = false;
			try {
				await waiter;
			} catch {
				ackMissing = true;
			}
			if (!ackMissing) {
				// ACK 不带成败位 ⇒ 读回才知道是被限幅、被拒绝还是真写进去了
				return verify ? this._readLocked(ep) : null;
			}
			if (!verify) {
				throw new EpError(`${ep.name}: 写没有应答（长度/分段不匹配，或总线丢帧）`, 'timeout');
			}
			// 没有 ACK：以读回值为准（写入本身通常已经生效）
			const readBack = await this._readLocked(ep);
			this.ackBroken = true;
			if (!this.ackWarned) {
				this.ackWarned = true;
				this.onWarn?.('warn', '设备没有回写应答（PARAM_WRITE ACK 帧异常），已改为读回校验写入结果；'
					+ '这是该固件的已知问题，不影响读写');
			}
			return readBack;
		});
	}

	call(ep) {
		return this.bus.exclusive(async () => {
			const seq = this.bus.nextSeq();
			const req = new Uint8Array([0, (ep.id >> 8) & 0xff, ep.id & 0xff, 0]);
			this.bus.purge({ msgtype: CB_MSG.PARAM_READ, node: this.node });
			const waiter = this.bus.waitFor({
				msgtype: CB_MSG.PARAM_READ, node: this.node, seq, timeout: 1500,
			});
			try {
				await this.bus.sendNow(CB_MSG.PARAM_READ, this.node, req, {
					priority: CB_PRI.CONFIG, seq,
				});
			} catch (error) {
				this.bus.cancelWaiter(waiter);
				throw error;
			}
			let rsp;
			try {
				rsp = await waiter;
			} catch (error) {
				throw new EpError(`${ep.name}: 动作没有应答（超时）`, 'timeout');
			}
			const data = rsp.data;
			if (data.length < 4 || (((data[1] << 8) | data[2]) !== ep.id)) {
				throw new EpError(`${ep.name}: 动作应答格式不对`, 'format');
			}
			return null;
		});
	}
}
