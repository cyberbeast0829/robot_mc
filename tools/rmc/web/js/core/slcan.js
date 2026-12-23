// WebSerial → SLCAN 串口驱动。
// 只负责字节流与命令行；协议语义在 bus.js / endpoint.js。
//
// 注意：固件自带的 SLCAN 桥（config.usb_proto=1）只接受与
// config.can_baud / config.can_prot 匹配的 S 码，不匹配时对 O 回 BEL。

import { bitrateCode, dataBitrateCode, encodeFrame, parseLine } from './slcan_codec.js';

export class SlcanError extends Error {
	constructor(message, code = 'slcan') {
		super(message);
		this.code = code;
	}
}

export class SlcanPort {
	constructor(serialPort, { log = () => {} } = {}) {
		this.serial = serialPort;
		this.log = log;
		this.listeners = new Set();
		this.waiters = [];
		this.writeChain = Promise.resolve();
		this.reader = null;
		this.writer = null;
		this.reading = false;
		this.open_ = false;
		this.dropListeners = new Set();
		this.fd = false;
		this.bitrate = 1000000;
		this.dataBitrate = 5000000;
		this.framesRx = 0;
		this.framesTx = 0;
		this.onDisconnect = null;
		this.quiet = false;
		this.channelAck = false;
		this._rxBytes = 0;
		this._closing = false;
	}

	get isOpen() {
		return this.open_;
	}

	static get supported() {
		return typeof navigator !== 'undefined' && !!navigator.serial;
	}

	static async requestPort() {
		if (!SlcanPort.supported) {
			throw new SlcanError('这个浏览器没有 WebSerial：请用 Chrome/Edge，并确保页面是 https 或 localhost');
		}
		return navigator.serial.requestPort();
	}

	async open({ bitrate = 1000000, fd = false, dataBitrate = 5000000, baudRate = 115200 } = {}) {
		if (this.open_) return;
		await this.serial.open({ baudRate, bufferSize: 65536 });
		this.open_ = true;
		this._startReadLoop();
		// ⚠ 各家 SLCAN 固件对"命令应答"的做法不一致：本工程固件（slcan.c）对
		// V/S/Y/M/A/O/C 都回 CR，而 canable2-fw 只对 V 回一行 git 横幅、S/O/C
		// 一个字节都不回。所以这里一律按"可选应答"处理：有就记下，BEL 一定上报，
		// 超时不报错；真正的连通性验证交给描述符下载（设备必须应答 0x24/0x25）。
		try {
			await this._command('V', { label: 'version', timeout: 400 });
			this.bitrate = bitrate;
			this.fd = !!fd;
			this.dataBitrate = dataBitrate;
			await this._applyBitrate();
			await this._openChannel();
		} catch (error) {
			// setup 失败（最常见：速率/协议不匹配 → BEL）必须把串口还回去，
			// 否则 open_ 卡在 true、串口仍被占用，用户改好设置后重连也永远失败。
			await this._release({ message: '打开失败', notify: false });
			throw error;
		}
		this.log('info', `SLCAN 已打开：${this.describe()}`);
	}

	describe() {
		const nominal = (this.bitrate / 1000).toFixed(0) + 'k';
		if (this.fd) return `SLCAN FD ${nominal} / ${(this.dataBitrate / 1e6).toFixed(0)}M`;
		return `SLCAN Classic ${nominal}bit/s`;
	}

	async _applyBitrate() {
		await this._command(bitrateCode(this.bitrate), { label: 'bitrate', timeout: 200 });
		if (this.fd) {
			await this._command(dataBitrateCode(this.dataBitrate), { label: 'data bitrate', timeout: 200 });
		}
	}

	async _openChannel() {
		const reply = await this._command('O', { label: 'open', timeout: 600 });
		this.channelAck = reply !== null;
	}

	/** 切换速率（OTA 需要 500 kbit/s）。 */
	async setBitrate(bitrate, { fd = this.fd, dataBitrate = this.dataBitrate } = {}) {
		if (this.open_) {
			await this._command('C', { timeout: 200 });
		}
		this.bitrate = bitrate;
		this.fd = !!fd;
		this.dataBitrate = dataBitrate;
		await this._applyBitrate();
		await this._openChannel();
	}

	async close() {
		if (!this.open_) return;
		try { await this._command('C', { timeout: 200 }); } catch { /* ignore */ }
		await this._release({ message: 'SLCAN 已关闭', notify: false });
		this.log('info', 'SLCAN 已关闭');
	}

	/**
	 * 释放串口和 reader/writer 并复位状态。`open()` 失败、`close()`、掉线都走这里，
	 * 保证"关掉之后一定还能重新打开"（writer 不释放会让下次 getWriter() 抛错）。
	 */
	async _release({ message = '串口已关闭', notify = true } = {}) {
		const wasOpen = this.open_;
		this._closing = true;
		this.open_ = false;
		this.reading = false;
		for (const waiter of this.waiters.splice(0)) {
			clearTimeout(waiter.timer);
			waiter.reject(new SlcanError(message, 'closed'));
		}
		try { await this.reader?.cancel(); } catch { /* ignore */ }
		try { this.reader?.releaseLock(); } catch { /* ignore */ }
		this.reader = null;
		try { this.writer?.releaseLock(); } catch { /* ignore */ }
		this.writer = null;
		this.channelAck = false;
		try { await this.serial.close(); } catch { /* ignore */ }
		this._closing = false;
		if (notify && wasOpen) {
			if (this.onDisconnect) this.onDisconnect();
			for (const fn of [...this.dropListeners]) {
				try { fn(); } catch { /* ignore */ }
			}
		}
	}

	subscribe(fn) {
		this.listeners.add(fn);
		return () => this.listeners.delete(fn);
	}

	/**
	 * 订阅「非主动 close」的串口断开（USB CDC 重新枚举）。
	 * 与 main 使用的单个 onDisconnect 不同，可以多个订阅；OTA 用它等
	 * bootloader 出现/串口消失（main 仍通过 onDisconnect 清正常 UI）。
	 */
	subscribeDrop(fn) {
		this.dropListeners.add(fn);
		return () => this.dropListeners.delete(fn);
	}

	/** 发一帧。写入本身排队（USB 全速 ~1 ms/包），异常向上抛。 */
	sendFrame(id, data, { extended = true, fd = this.fd, brs = false } = {}) {
		const line = encodeFrame(id, data, { extended, fd, brs });
		this.framesTx++;
		return this._write(line + '\r');
	}

	_write(text) {
		const task = this.writeChain.then(async () => {
			if (!this.open_) throw new SlcanError('串口已关闭', 'closed');
			if (!this.writer) this.writer = this.serial.writable.getWriter();
			await this.writer.write(new TextEncoder().encode(text));
		});
		this.writeChain = task.catch(() => {});
		return task;
	}

	/**
	 * 发一条 SLCAN 命令并等可选应答。
	 * - 收到 BEL：一定抛错（速率/协议不匹配）
	 * - 收到一行文本：返回该行（V 的横幅、固件的 CR）
	 * - 超时：返回 null（canable2-fw 对 S/O/C 不回任何字节）
	 */
	async _command(text, { label = '', timeout = 400 } = {}) {
		// 认准"这台适配器不回非 V 命令"之后，就不用每次都等满超时；
		// 仍留 80 ms 窗口以捕捉 BEL（速率/协议被拒时是立刻回的）。
		const effective = this.quiet ? Math.min(timeout, 80) : timeout;
		const waiter = this._waitLine(effective, text);
		let reply = null;
		try {
			await this._write(text + '\r');
			reply = await waiter;
			if (label) this.log('dim', `SLCAN ${text} → ${JSON.stringify(reply)}`);
		} catch (error) {
			if (error.code === 'rejected') throw error;
			if (!this.quiet) {
				this.quiet = true;
				this.log('dim', '适配器不回 S/O/C 应答（canable2-fw 这类），后续按无应答处理');
			}
			if (label) this.log('dim', `SLCAN ${text}（无应答，按可选处理）`);
			reply = null;
		}
		return reply;
	}

	_waitLine(timeoutMs, command) {
		return new Promise((resolve, reject) => {
			const waiter = { resolve, reject, timer: null };
			waiter.timer = setTimeout(() => {
				this.waiters = this.waiters.filter((w) => w !== waiter);
				reject(new SlcanError(`SLCAN 命令 ${command} 没有回应`, 'timeout'));
			}, timeoutMs);
			this.waiters.push(waiter);
		});
	}

	_startReadLoop() {
		this.reading = true;
		const port = this.serial;
		const pump = async () => {
			const decoder = new TextDecoder();
			let buffer = '';
			let ended = false;
			try {
				while (this.reading && port.readable && !ended) {
					this.reader = port.readable.getReader();
					try {
						for (;;) {
							const { value, done } = await this.reader.read();
							if (done) { ended = true; break; }
							if (!value) continue;
							this._rxBytes += value.length;
							buffer += decoder.decode(value, { stream: true });
							for (;;) {
								const cr = buffer.indexOf('\r');
								const bell = buffer.indexOf('\x07');
								let index;
								if (cr < 0) index = bell;
								else if (bell < 0) index = cr;
								else index = Math.min(cr, bell);
								if (index < 0) break;
								const isBell = buffer[index] === '\x07';
								const line = buffer.slice(0, index);
								buffer = buffer.slice(index + 1);
								if (isBell) this._onBell(line);
								else this._onLine(line);
							}
							if (buffer.length > 4096) buffer = ''; // 垃圾流保护
						}
					} finally {
						try { this.reader.releaseLock(); } catch { /* ignore */ }
						this.reader = null;
					}
				}
			} catch (error) {
				if (!this._closing) {
					this.log('err', '串口读失败：' + error.message);
					this._handleDrop();
				}
			}
			// 流自己结束了（拔线/适配器复位）也要当成掉线，不能静默退出
			if (ended && !this._closing) {
				this.log('err', '串口数据流已结束');
				this._handleDrop();
			}
		};
		pump();
	}

	_onBell(prefix) {
		const waiter = this.waiters.shift();
		if (waiter) {
			clearTimeout(waiter.timer);
			waiter.reject(new SlcanError(
				`SLCAN 命令被拒绝（BEL）：速率/协议不匹配？${prefix ? ' [' + prefix + ']' : ''}`,
				'rejected'));
		} else {
			this.log('warn', 'SLCAN BEL（命令被拒绝）');
		}
	}

	_onLine(line) {
		let parsed;
		try {
			parsed = parseLine(line);
		} catch (error) {
			this.log('warn', 'SLCAN 行解析失败：' + error.message + ' | ' + line);
			return;
		}
		if (!parsed) {
			// 裸 CR：O/C/S/Y/M/A 的成功应答就是一行空
			const waiter = this.waiters.shift();
			if (waiter) {
				clearTimeout(waiter.timer);
				waiter.resolve('');
			}
			return;
		}

		if (parsed.kind === 'frame') {
			this.framesRx++;
			for (const fn of this.listeners) {
				try { fn(parsed); } catch (error) { this.log('err', '帧处理异常：' + error.message); }
			}
			return;
		}
		if (parsed.kind === 'bell') {
			this._onBell('');
			return;
		}
		// 文本行：命令的 CR 回复
		const waiter = this.waiters.shift();
		if (waiter) {
			clearTimeout(waiter.timer);
			waiter.resolve(parsed.text);
		} else if (parsed.text.trim()) {
			this.log('dim', 'SLCAN: ' + parsed.text);
		}
	}

	_handleDrop() {
		if (!this.open_ && !this.reading) return;
		this._release({ message: '串口已断开' }).catch(() => {});
	}
}

/** 两个 SerialPort 是否同一 USB 设备（Web Serial 只暴露 VID/PID，没有序列号）。 */
function sameUsbDevice(a, b) {
	return !!a && !!b
		&& a.usbVendorId !== undefined && a.usbProductId !== undefined
		&& a.usbVendorId === b.usbVendorId && a.usbProductId === b.usbProductId;
}

/**
 * 找「重新枚举后」的新 SerialPort 对象。
 *
 * Chrome 的坑：设备断开并重新枚举后，旧 SerialPort 句柄的 open() 会永远抛
 * NetworkError（"Failed to open serial port"）。即使 VID/PID 相同、Windows 还
 * 分到同一个 COM 号，也必须从 navigator.serial.getPorts() 拿一个新的、已授权
 * 的句柄再用；Firefox/普通 USB-UART 可以继续用旧句柄，所以调用方把旧句柄
 * 作为最后的候选保留。
 */
async function freshSerialHandles(cached) {
	let want = null;
	try { want = cached.getInfo ? cached.getInfo() : null; } catch { /* ignore */ }
	if (!sameUsbDevice(want, want)) return [];
	const serial = globalThis.navigator?.serial;
	if (!serial || typeof serial.getPorts !== 'function') return [];
	let granted = [];
	try { granted = await serial.getPorts(); } catch { return []; }
	return granted.filter((candidate) => candidate !== cached && sameUsbDevice(candidate.getInfo?.(), want));
}

/**
 * 设备复位/USB CDC 重新枚举后重新打开 SLCAN。
 *
 * 顺序：第一轮先试原来的句柄——独立 CANable 等健康句柄直接重开成功，不会被
 * getPorts() 里同 VID/PID 的其它已授权端口（控制器 CDC、另一块板）抢走。
 * 原句柄失败（Chrome 重新枚举后的旧句柄会永久 open 失败）后，优先尝试
 * navigator.serial.getPorts() 里同 VID/PID 的新句柄；没有新句柄时仍重试原句柄
 * （Firefox / 不重枚举的 UART 适配器）。设备重新枚举需要时间，按 timeoutMs
 * 循环直到 V/S/O 成功。
 */
export async function reopenSlcan(port, options, { timeoutMs = 8000, intervalMs = 200, onRetry = () => {} } = {}) {
	const deadline = Date.now() + timeoutMs;
	let attempt = 0;
	let lastError = null;
	let cachedFailed = false;
	while (Date.now() < deadline) {
		attempt += 1;
		const cached = port.serial;
		const fresh = await freshSerialHandles(cached);
		// 第一轮先试健康缓存句柄；它一旦失败，后续轮次只有 fresh 存在时就
		// 只试 fresh，避免每轮都在 Chrome 的坏句柄上白等一次超时。
		let candidates;
		if (!cachedFailed) candidates = [cached, ...fresh];
		else if (fresh.length) candidates = fresh;
		else candidates = [cached];
		for (const candidate of candidates) {
			try {
				if (port.isOpen) await port.close();
				port.serial = candidate;
				await port.open(options);
				if (candidate !== cached) port.log('info', 'USB CDC 重新枚举：已换用 navigator.serial.getPorts() 的新 SerialPort 句柄');
				return;
			} catch (error) {
				lastError = error;
				port.serial = cached;
				if (candidate === cached) cachedFailed = true;
			}
		}
		onRetry(attempt, lastError);
		await new Promise((resolve) => setTimeout(resolve, intervalMs));
	}
	throw new SlcanError(
		`等待串口重新枚举超时（${Math.round(timeoutMs / 1000)} s）：`
		+ `${lastError ? lastError.message : '串口未出现'}（已检查已授权端口的重新枚举）`,
		'timeout');
}
