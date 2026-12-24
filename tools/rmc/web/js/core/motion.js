// 运动控制：CYBERBEAST 的 MIT / CSP / CSV / TORQUE / CURRENT 帧 + 使能/急停 + 反馈解码。
// 单位（与固件、rmc 一致）：
//   位置 deg（输出轴）、速度 RPM（输出轴）、转矩 N·m（输出轴）、电流 A（电机端）

import {
	CB_MSG, CB_PRI, CB_MIT_POS_MAX, MODE_NAMES,
	packCsp, packCsv, packCurrent, packMitCmd, packTorque, unpackHeartbeat, unpackMitRsp,
	errorFlagsText,
} from './cb.js';

/** 输入整形（`config.input_mode`，编号同 ODrive 的 InputMode）。 */
export const INPUT_MODES = [
	[0, '0 忽略'], [1, '1 直通'], [2, '2 速度斜坡（默认）'], [3, '3 位置滤波'],
	[5, '5 梯形轨迹'], [6, '6 力矩斜坡'], [9, '9 MIT'], [10, '10 S 曲线'],
];

/**
 * 每种控制模式可用的输入整形，以及当前值不在允许集里时自动切到的默认值。
 *
 * CSP 只接受 1/3/5/10（直通/位置滤波/梯形轨迹/S 曲线），默认 3；
 * CSV 只接受 1/2（直通/速度斜坡），默认 2；
 * 转矩/电流只接受 1/6（直通/力矩斜坡），默认 6。
 * MIT（0x00）只接受 1/6/9（直通 / 力矩斜坡 / MIT 直通），默认 9；在阻抗模式下
 * 位置/速度设定由帧直接写入 controller，input_mode 只影响 t_ff 的斜坡，所以 6
 *（配 torque_ramp_rate）也保留可用。
 *
 * 理由：CSP 的设定值必须经位置环（滤波/轨迹）才有意义；CSV 靠 VEL_RAMP 做斜率；
 * 力矩/电流没有位置/速度设定值，配 VEL_RAMP / POS_FILTER 只会让指令滞后一拍。
 */
export const INPUT_MODE_RULES = {
	csp: { allow: [1, 3, 5, 10], fallback: 3 },
	csv: { allow: [1, 2], fallback: 2 },
	torque: { allow: [1, 6], fallback: 6 },
	current: { allow: [1, 6], fallback: 6 },
	mit: { allow: [1, 6, 9], fallback: 9 },
};

export const INPUT_MODE_LABEL = Object.fromEntries(INPUT_MODES.map(([value, text]) => [value, text]));

/**
 * 控制模式与输入整形必须配套。
 * @returns {{value:number, changed:boolean, allow:number[]}|null} 模式未知时返回 null
 */
export function pickInputMode(controlMode, currentInputMode) {
	const rule = INPUT_MODE_RULES[controlMode];
	if (!rule) return null;
	const current = Number(currentInputMode);
	if (rule.allow.includes(current)) return { value: current, changed: false, allow: rule.allow };
	return { value: rule.fallback, changed: true, allow: rule.allow };
}

const EMPTY = new Uint8Array(0);
const MEASURED_POSITION_TTL_MS = 300;

/** MIT 0x00 的 p_des 只能表示 ±posMax；超范围的绝对值会被 16 位编码静默夹紧。 */
export function isMitPositionInRange(posRad, posMaxRad) {
	const p = Number(posRad);
	const max = Number(posMaxRad);
	return Number.isFinite(p) && Number.isFinite(max) && max > 0 && Math.abs(p) <= max + 1e-9;
}

export class MotionSession {
	constructor(bus, node, { log = () => {} } = {}) {
		this.bus = bus;
		this.node = node;
		this.log = log;
		this.ranges = {
			posMax: CB_MIT_POS_MAX, velMax: 30, mitVelMax: 30,
			kpMax: 500, kdMax: 5, tauMax: 5, curMax: 12,
		};
		this.last = { rsp: null, heartbeat: null, ts: 0, rspTs: 0, hbTs: 0 };
		// 无饱和的绝对位置（输出轴 rad）。MIT 0x00 响应的 16 位位置字段只有
		// ±posMax（p_max=0 时 ±12.5 rad），转几圈就会饱和；telemetry.position
		// 是 float32 多圈位置，由界面以 100 ms 频率读到后覆盖这里。
		this.measuredPosition = { rad: NaN, ts: 0 };
		this.timer = null;
		this.enabled = false;
		this.off = bus.subscribe((fields, data) => this._onFrame(fields, data));
	}

	_onFrame(fields, data) {
		if (fields.src !== this.node) return;
		if (fields.msgtype === CB_MSG.MIT && data.length >= 8) {
			try {
				this.last.rsp = unpackMitRsp(data, this.ranges);
				this.last.rspTs = Date.now();
				this.last.ts = this.last.rspTs;
			} catch { /* ignore */ }
		} else if (fields.msgtype === CB_MSG.HEARTBEAT) {
			try {
				this.last.heartbeat = unpackHeartbeat(data, this.ranges.gr || 1);
				this.last.hbTs = Date.now();
				this.last.ts = this.last.hbTs;
			} catch { /* ignore */ }
		}
	}

	async loadRanges(device) {
		const readRaw = async (name, fallback) => {
			if (!device.byName.has(name)) return fallback;
			try {
				const value = Number(await device.read(name));
				return Number.isFinite(value) ? value : fallback;
			} catch {
				return fallback;
			}
		};
		const pMax = await readRaw('config.p_max', 0);
		const pMin = await readRaw('config.p_min', 0);
		const vMaxRaw = await readRaw('config.v_max', 30);
		const iMaxRaw = await readRaw('config.i_max', 12);
		const grRaw = await readRaw('config.gr', 1);
		const ktRaw = await readRaw('config.kt', 0);
		const kpMaxRaw = await readRaw('config.kp_max', 500);
		const kdMaxRaw = await readRaw('config.kd_max', 5);
		const tauMaxRaw = await readRaw('config.mit_tau_max', 5);
		const iMax = iMaxRaw > 0 ? iMaxRaw : 12;
		const gr = grRaw > 0 ? grRaw : 1;
		const kt = ktRaw > 0 ? ktRaw : 0;
		const vMax = vMaxRaw > 0 ? vMaxRaw : 30;
		const kpMax = kpMaxRaw > 0 ? kpMaxRaw : 1;
		const kdMax = kdMaxRaw > 0 ? kdMaxRaw : 1;
		// config.mit_tau_max = 0 时固件 TORQUE_FS 退回 I_MAX*KT*GR，不能拿 5 当满量程。
		const tauFallback = iMax * kt * gr;
		const tauMax = tauMaxRaw > 0 ? tauMaxRaw : (tauFallback > 0 ? tauFallback : 1);
		this.ranges = {
			posMax: pMax > 0 ? pMax : CB_MIT_POS_MAX,
			posMin: pMin,
			posLimited: pMax > pMin,
			velMax: vMax > 0 ? vMax : 30,
			mitVelMax: vMaxRaw > 0 ? vMaxRaw : 1,
			kpMax,
			kdMax,
			tauMax,
			curMax: iMax * gr,
			iMax,
			gr,
			kt,
		};
		this.ranges.gr = gr;
		// 读配置前到达的心跳/MIT 响应是用旧的（可能还没读到 gr 的）量程解的；
		// 不保留这些缓存，否则紧接着的 seedTarget 会把“未除 GR 的电机端圈数”
		// 当成输出轴位置（例如 GR=9 时 0.6 圈而不是 0.0667 圈）。
		this.last = { rsp: null, heartbeat: null, ts: 0, rspTs: 0, hbTs: 0 };
		// 位置量程：p_max/p_min 都是 0（或 p_max <= p_min）表示**不限位**，
		// 这里不能拿 CB_MIT_POS_MAX 冒充行程（那会让用户以为 ±1.99 圈是限位）。
		const posText = this.ranges.posLimited
			? `位置 ${pMin.toFixed(2)}..${pMax.toFixed(2)} rad`
			: '软限位关闭（行程不限）';
		this.log('info', `${posText}；速度上限 ${this.ranges.velMax} rad/s；`
			+ `电流 ${this.ranges.iMax} A（电机端）；GR=${gr}`);
		return this.ranges;
	}

	setMeasuredPosition(posRad) {
		const value = Number(posRad);
		if (Number.isFinite(value)) {
			this.measuredPosition = { rad: value, ts: Date.now() };
		}
	}

	/** 新鲜的无饱和绝对位置；超时返回 NaN，安全路径不得拿过期位置当当前位置。 */
	getMeasuredPosition(maxAgeMs = MEASURED_POSITION_TTL_MS) {
		const age = Date.now() - this.measuredPosition.ts;
		return age >= 0 && age <= maxAgeMs ? this.measuredPosition.rad : NaN;
	}

	status() {
		const rsp = this.last.rsp;
		const hb = this.last.heartbeat;
		const age = this.last.ts ? (Date.now() - this.last.ts) / 1000 : Infinity;
		const measured = this.getMeasuredPosition();
		if (rsp && age < 1) {
			const posStale = !Number.isFinite(measured) && !!rsp.posClipped;
			return {
				alive: true, mode: MODE_NAMES[rsp.mode] || rsp.mode,
				posRad: Number.isFinite(measured) ? measured : (rsp.posClipped ? NaN : rsp.pos),
				posStale,
				velRpm: rsp.vel * 60 / (2 * Math.PI),
				current: rsp.current, err: rsp.errName, motTemp: rsp.motTemp, mosTemp: rsp.mosTemp,
			};
		}
		if (hb && age < 2) {
			// ODrive AxisState：8 = 闭环，4 = 标定中，1 = 空闲；控制模式另有编号
			const axis = hb.axisState === 8 ? 'closed_loop'
				: hb.axisState === 4 ? 'calibrating' : 'idle';
			const ctrl = MODE_NAMES[hb.controlMode];
			const posStale = !Number.isFinite(measured) && !!hb.posClipped;
			return {
				alive: true,
				mode: ctrl && axis === 'closed_loop' ? ctrl : axis,
				posRad: Number.isFinite(measured) ? measured : (hb.posClipped ? NaN : hb.pos),
				posStale,
				velRpm: hb.vel * 60 / (2 * Math.PI),
				current: hb.current, err: errorFlagsText(hb.errFlags),
				motTemp: hb.motTemp, mosTemp: hb.mosTemp ?? NaN, axisState: hb.axisState,
			};
		}
		return { alive: false, mode: '—', posRad: NaN, posStale: false, velRpm: NaN, current: NaN, err: '—' };
	}

	async clearErrors() {
		await this.bus.sendNow(CB_MSG.CLEAR_ERRORS, this.node, EMPTY, { priority: CB_PRI.CRITICAL });
	}

	async startMotor() {
		await this.bus.sendNow(CB_MSG.START, this.node, EMPTY, { priority: CB_PRI.CRITICAL });
	}

	async stopMotor() {
		await this.bus.sendNow(CB_MSG.STOP, this.node, EMPTY, { priority: CB_PRI.CRITICAL });
		this.enabled = false;
	}

	/** 所有节点立即急停（0xC0 广播）。 */
	async estop() {
		this.stopLoop();
		this.enabled = false;
		await this.bus.sendNow(CB_MSG.ESTOP, 0xff, EMPTY, {
			priority: CB_PRI.EMERGENCY, dest: 0xff,
		});
		this.log('warn', '已广播急停（0xC0）');
	}

	/** 使能序列：CLEAR_ERRORS → 等待 → START → 等状态到 CLOSED_LOOP/控制模式。 */
	async enable(timeoutMs = 2500) {
		this.last.ts = 0;
		await this.clearErrors();
		await new Promise((resolve) => setTimeout(resolve, 120));
		await this.startMotor();
		const deadline = Date.now() + timeoutMs;
		while (Date.now() < deadline) {
			await new Promise((resolve) => setTimeout(resolve, 80));
			const rsp = this.last.rsp;
			const hb = this.last.heartbeat;
			const inLoop = (rsp && rsp.mode >= 4 && rsp.mode <= 7)
				|| (hb && hb.axisState === 8);
			if (inLoop) {
				this.enabled = true;
				return { ok: true, message: '已进入闭环（MOTOR_MODE）' };
			}
		}
		this.enabled = false;
		return {
			ok: false,
			message: '状态没有进入闭环：检查 action.calibrate 是否完成（pre_calibrated=1）、'
				+ '有没有锁存故障、config.can_timeout 是否太短。',
		};
	}

	/**
	 * 开始按频率下发控制帧。
	 * target 可以是对象，也可以是**函数**（每拍重新求值）—— 后者才能让
	 * "电机转着的时候改目标/限幅"立刻生效；返回 null 表示这一拍跳过（输入非法）。
	 */
	startLoop(target, rateHz = 50) {
		this.stopLoop();
		const period = Math.max(5, Math.round(1000 / Math.max(1, rateHz)));
		this.loopRateHz = rateHz;
		const send = () => {
			let value = target;
			if (typeof target === 'function') {
				try {
					value = target();
				} catch (error) {
					this.log('err', '目标读取失败：' + error.message);
					return;
				}
			}
			if (!value) return;
			// sendOnce 返回的发送 promise 写入失败时会 reject，必须自己兜住：
			// 同步 try/catch 接不到异步 rejection，会变成 unhandled rejection。
			try {
				const sent = this.sendOnce(value);
				this.lastSent = { ...value, at: Date.now() };
				if (sent && typeof sent.catch === 'function') {
					sent.catch((error) => this.log('err', '控制帧发送失败：' + error.message));
				}
			} catch (error) {
				this.log('err', '控制帧发送失败：' + error.message);
			}
		};
		send();
		this.timer = setInterval(send, period);
		this.log('info', `控制帧已开始：${typeof target === 'function' ? 'live' : 'fixed'} @ ${rateHz} Hz`);
	}

	/** 改下发频率时用（保留 lastSent，不清状态）。 */
	get running() {
		return !!this.timer;
	}

	/**
	 * 反馈里看到的"是否在闭环"（比本地 enabled 标志更可信，用于按钮状态）。
	 * 心跳 axisState 8 = CLOSED_LOOP，是周期性信号，优先用它；MIT 响应里的
	 * mode 4..7 是"上一帧控制帧生效的模式"，只在没有心跳时兜底——否则失能后
	 * 最后一帧响应还能让按钮亮 1.5 s。
	 */
	enabledFeedback() {
		const now = Date.now();
		const hb = this.last.heartbeat;
		if (hb && now - this.last.hbTs < 2500) return hb.axisState === 8;
		const rsp = this.last.rsp;
		if (rsp && now - this.last.rspTs < 1500) return rsp.mode >= 4 && rsp.mode <= 7;
		return false;
	}

	/**
	 * 控制是否真的在闭环：有新鲜反馈时**以反馈为准**（设备可能已故障回菜单，
	 * 而本地 enabled 标志还停在 true）；完全没有反馈时才退回本地标志。
	 */
	loopActive() {
		const now = Date.now();
		const hasFrames = (this.last.rsp && now - this.last.rspTs < 1500)
			|| (this.last.heartbeat && now - this.last.hbTs < 2500);
		return hasFrames ? this.enabledFeedback() : this.enabled;
	}

	stopLoop() {
		if (this.timer) clearInterval(this.timer);
		this.timer = null;
	}

	sendOnce(target) {
		const amps = Number.isFinite(target.curLimitA) ? target.curLimitA : this.ranges.iMax;
		const fd = this.bus.fd;
		switch (target.mode) {
		case 'csp': {
			const deg = (Number(target.positionRev) || 0) * 360;
			const rpm = Math.max(0, Number(target.velLimitRpm) || 0);
			return this.bus.sendNow(CB_MSG.CSP, this.node, packCsp(deg, rpm, amps, fd), {
				priority: CB_PRI.CTRL,
			});
		}
		case 'csv':
			return this.bus.sendNow(CB_MSG.CSV, this.node, packCsv(Number(target.velocityRpm) || 0, amps), {
				priority: CB_PRI.CTRL,
			});
		case 'torque': {
			const gr = this.ranges.gr || 1;
			return this.bus.sendNow(CB_MSG.TORQUE, this.node, packTorque((Number(target.torqueOut) || 0) / gr), {
				priority: CB_PRI.CTRL,
			});
		}
		case 'current':
			return this.bus.sendNow(CB_MSG.CURRENT, this.node, packCurrent(Number(target.currentA) || 0), {
				priority: CB_PRI.CTRL,
			});
		case 'mit': {
			const posRad = (target.positionRev === undefined ? 0 : Number(target.positionRev)) * 2 * Math.PI;
			return this.bus.sendNow(CB_MSG.MIT, this.node, packMitCmd(
				this.ranges,
				posRad,
				target.mitVelocityRad ?? 0,
				target.mitKp ?? 0,
				target.mitKd ?? 0,
				target.mitTorqueNm ?? 0,
			), { priority: CB_PRI.CTRL });
		}
		default:
			throw new Error('未知模式 ' + target.mode);
		}
	}

	dispose() {
		this.stopLoop();
		this.off?.();
	}
}
