// 极简应用状态：连接/总线/设备 + 日志环。视图通过 store.on() 订阅。

export class Store {
	constructor() {
		this.state = {
			mode: 'idle', // idle | connecting | connected | demo | error
			status: '未连接',
			port: null,
			bus: null,
			device: null,
			node: null,
			masterId: 0xfe,
			bitrate: 1000000,
			fd: false,
			info: null,
			nodes: new Map(), // src -> { total, counts, heartbeat }
		};
		this.listeners = new Set();
		this.logListeners = new Set();
		this.logs = [];
		// 允许把 store.log 直接当回调传出去（日志器、SLCAN 驱动、运动会话都这么用）
		this.log = this.log.bind(this);
	}

	get device() {
		return this.state.device;
	}

	get bus() {
		return this.state.bus;
	}

	get connected() {
		return !!this.state.bus;
	}

	set(patch) {
		Object.assign(this.state, patch);
		this.emit();
	}

	on(fn) {
		this.listeners.add(fn);
		return () => this.listeners.delete(fn);
	}

	emit() {
		for (const fn of [...this.listeners]) {
			try {
				fn(this.state);
			} catch (error) {
				console.error(error);
				this.log('err', '界面渲染失败：' + (error && error.message ? error.message : String(error)));
			}
		}
	}

	onLog(fn) {
		this.logListeners.add(fn);
		return () => this.logListeners.delete(fn);
	}

	log(kind, text) {
		const entry = {
			ts: new Date(),
			kind: kind || 'info',
			text: String(text ?? ''),
		};
		this.logs.push(entry);
		if (this.logs.length > 500) this.logs.shift();
		for (const fn of [...this.logListeners]) {
			try { fn(entry, this.logs); } catch (error) { console.error(error); }
		}
	}
}
