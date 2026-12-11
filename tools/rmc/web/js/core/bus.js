// CYBERBEAST 总线事务层：29-bit 帧 + 单队列串行化 + 应答匹配。
//
// 为什么要单队列：SLCAN 没有逐帧应答，固件的 USB TX 环只有 2048 字节，
// 描述符下载更要独占总线约 2 s。所有"发请求-等应答"必须串行，否则
// 应答会互相吃掉（固件按 src/seq 过滤，但主机侧只有一条接收流）。

import { CB_PRI, cbId, cbIdFields } from './cb.js';

const EMPTY = new Uint8Array(0);

export class BusError extends Error {
	constructor(message, code = 'bus') {
		super(message);
		this.code = code;
	}
}

export class CyberBus {
	constructor(port, { masterId = 0xfe } = {}) {
		this.port = port;
		this.masterId = masterId & 0xff;
		this.waiters = new Set();
		this.listeners = new Set();
		this.chain = Promise.resolve();
		this.seq = 0;
		this.rxFrames = 0;
		this.txFrames = 0;
		this.lastError = null;
		// 等待器只认第一帧匹配；可描述符下载是一串连续帧，同一个串口块里
		// 常常一次到 2~100 帧。不能匹配上的必须留着（收件箱），否则
		// "等第一帧 → 注册第二个等待器"之间的空窗会把后续帧全丢掉。
		this.inbox = [];
		this.inboxMax = 512;
		this._unsubscribe = port.subscribe((frame) => this._onFrame(frame));
	}

	get fd() {
		return !!this.port.fd;
	}

	/** Classic 下 PARAM_READ 一帧最多带回 4 字节，FD 是 8。 */
	get chunkMax() {
		return this.fd ? 8 : 4;
	}

	setMasterId(id) {
		this.masterId = Number(id) & 0xff;
	}

	nextSeq() {
		this.seq = (this.seq + 1) & 3;
		return this.seq;
	}

	/**
	 * 立即发一帧，不排队、不等待。急停/控制帧用它（不能被描述符下载卡住）。
	 */
	sendNow(msgtype, node, payload = EMPTY, { priority = CB_PRI.CTRL, seq = null, dest = null } = {}) {
		const s = seq === null ? 0 : seq & 3;
		const id = cbId(priority, msgtype, dest === null ? node : dest, this.masterId, s);
		this.txFrames++;
		return this.port.sendFrame(id, payload, { extended: true });
	}

	_match(waiter, entry) {
		const { fields } = entry;
		if (waiter.msgtype !== fields.msgtype) return false;
		if (waiter.node !== null && fields.src !== waiter.node) return false;
		if (fields.dest !== this.masterId) return false;
		if (waiter.seq !== null && fields.seq !== waiter.seq) return false;
		if (waiter.match && !waiter.match(fields, entry.frame)) return false;
		return true;
	}

	/** 丢掉收件箱里某类帧（发新请求前调用，等价 rmc 的 _drain）。 */
	purge({ msgtype = null, node = null } = {}) {
		this.inbox = this.inbox.filter((entry) => {
			if (msgtype !== null && entry.fields.msgtype !== msgtype) return true;
			if (node !== null && entry.fields.src !== node) return true;
			return false;
		});
	}

	/** 注册一个应答等待器；收件箱里已有匹配帧时立即返回。 */
	waitFor({ msgtype, node, seq = null, timeout = 1200, match = null }) {
		const probe = { msgtype, node, seq, match };
		const index = this.inbox.findIndex((entry) => this._match(probe, entry));
		if (index >= 0) {
			const [entry] = this.inbox.splice(index, 1);
			const immediate = Promise.resolve({ fields: entry.fields, data: entry.data });
			immediate.cancel = () => {};
			return immediate;
		}
		const waiter = { msgtype, node, seq, match, resolve: null, reject: null, timer: null };
		const promise = new Promise((resolve, reject) => {
			waiter.resolve = resolve;
			waiter.reject = reject;
			waiter.timer = setTimeout(() => {
				this.waiters.delete(waiter);
				const what = '0x' + msgtype.toString(16).toUpperCase().padStart(2, '0');
				reject(new BusError(`等节点 ${node} 的 ${what} 应答超时（${timeout} ms）`, 'timeout'));
			}, timeout);
		});
		promise.cancel = () => this.cancelWaiter(waiter);
		this.waiters.add(waiter);
		return promise;
	}

	cancelWaiter(waiter) {
		if (!waiter) return;
		if (typeof waiter.cancel === 'function') {
			waiter.cancel();
			return;
		}
		clearTimeout(waiter.timer);
		this.waiters.delete(waiter);
	}

	/** 把任意一段总线操作串起来（同一时刻只有一个）。 */
	exclusive(fn) {
		const run = this.chain.then(() => fn(), () => fn());
		this.chain = run.then(() => undefined, () => undefined);
		return run;
	}

	/** 发请求并等应答，整段在队列里。 */
	transact(msgtype, node, payload, opts = {}) {
		const expect = opts.expect === undefined ? msgtype : opts.expect;
		const timeout = opts.timeout || 1200;
		return this.exclusive(async () => {
			const seq = opts.seq === undefined ? this.nextSeq() : opts.seq;
			const waiter = this.waitFor({
				msgtype: expect, node,
				seq: opts.strictSeq ? seq : null,
				timeout,
				match: opts.match || null,
			});
			try {
				await this.sendNow(msgtype, node, payload, {
					priority: opts.priority === undefined ? CB_PRI.CONFIG : opts.priority,
					seq,
				});
			} catch (error) {
				this.cancelWaiter(waiter);
				throw error;
			}
			return waiter;
		});
	}

	subscribe(fn) {
		this.listeners.add(fn);
		return () => this.listeners.delete(fn);
	}

	/** 被动监听固定时长，收集所有扩展帧。 */
	async snoop(seconds) {
		const frames = [];
		const off = this.subscribe((fields, data) => frames.push({ fields, data }));
		await new Promise((resolve) => setTimeout(resolve, Math.max(0, seconds) * 1000));
		off();
		return frames;
	}

	_onFrame(frame) {
		if (!frame.extended) return; // 11-bit 是 bootloader 的
		this.rxFrames++;
		const fields = cbIdFields(frame.id);
		const entry = { fields, data: frame.data, frame };
		let consumed = false;
		for (const waiter of [...this.waiters]) {
			if (!this._match(waiter, entry)) continue;
			this.cancelWaiter(waiter);
			waiter.resolve({ fields, data: frame.data });
			consumed = true;
			break;
		}
		if (!consumed) {
			this.inbox.push(entry);
			if (this.inbox.length > this.inboxMax) this.inbox.shift();
		}
		for (const fn of this.listeners) {
			try { fn(fields, frame.data, frame); } catch (error) { this.lastError = error; }
		}
	}

	async close() {
		this._unsubscribe?.();
		for (const waiter of this.waiters) {
			clearTimeout(waiter.timer);
			waiter.reject(new BusError('总线已关闭', 'closed'));
		}
		this.waiters.clear();
		this.inbox.length = 0;
		await this.port.close();
	}
}
