// 运动页（控制台左栏）：CSP / CSV / 转矩 / 电流 + 实时参数 + 反馈。
//
// ⚠ 位置是**绝对**量：输出轴转，原点由 action.zero 决定。实测这台关节的绝对
// 位置可以离零很远（例如 70 圈），所以：
//   - 一使能 / 一连上就把目标播种到实测位置，避免"一按运行就狂转"；
//   - 提供相对点动（±1° / ±10° / ±1 圈），按当前目标递增；
//   - 软限位 p_max/p_min 都为 0 时**不限位**，不要再显示假的"±1.99 圈"。

import { el, toast, confirmDanger } from './dom.js';
import { MotionSession, INPUT_MODES, INPUT_MODE_LABEL, INPUT_MODE_RULES, pickInputMode } from '../core/motion.js';

// 输入整形（config.input_mode）的编号表、每种控制模式的允许集/默认值，都在
// core/motion.js 里（纯逻辑，host 测试覆盖；见 tests/motion.test.mjs）。

const LIVE_PARAMS = [
	{ name: 'config.pos_gain', label: '位置环 kp', unit: '(rad/s)/rad' },
	{ name: 'config.vel_gain', label: '速度环 kp', unit: 'A/(rad/s)' },
	{ name: 'config.vel_integrator_gain', label: '速度环 ki', unit: 'A/(rad/s)/s' },
	{ name: 'config.pos_ff_gain', label: '位置前馈', unit: '' },
	{ name: 'config.i_max', label: '电流上限', unit: 'A' },
	{ name: 'config.v_max', label: '速度上限', unit: 'rad/s' },
	{ name: 'config.vel_ramp_rate', label: '速度斜坡', unit: 'rad/s²' },
	{ name: 'config.accel_limit', label: '加速度限', unit: 'rad/s²' },
	{ name: 'config.decel_limit', label: '减速度限', unit: 'rad/s²' },
	{ name: 'config.can_timeout', label: 'CAN 超时', unit: 'ms' },
];

const TURNS = (rad) => rad / (2 * Math.PI);
const RAD = (turns) => turns * 2 * Math.PI;

export function mountMotion(ctx, root) {
	const { store } = ctx;
	let device = null;
	let session = null;
	let pollTimer = null;
	let rangesLoaded = false;
	let running = false;
	let liveRows = new Map();
	let lastLoopOnAt = 0;

	// ---- 控制卡 ------------------------------------------------------------
	// id 给浏览器自动化/真机验收脚本用（tests/*.mjs 按 id 定位），不要随意改名。
	const modeSelect = el('select', { id: 'mv-mode' },
		el('option', { value: 'csp', selected: true }, 'CSP 位置（绝对）'),
		el('option', { value: 'csv' }, 'CSV 速度'),
		el('option', { value: 'torque' }, '转矩（输出轴 N·m）'),
		el('option', { value: 'current' }, '电流（电机端 A）'));
	const inPosition = el('input', { id: 'mv-position', type: 'number', value: '0', step: '0.001' });
	const inVelLimit = el('input', { id: 'mv-vel-limit', type: 'number', value: '30', step: '1', min: '0' });
	const inVelocity = el('input', { id: 'mv-velocity', type: 'number', value: '30', step: '1' });
	const inTorque = el('input', { id: 'mv-torque', type: 'number', value: '0.2', step: '0.05' });
	const inCurrent = el('input', { id: 'mv-current', type: 'number', value: '1', step: '0.1' });
	const inLimit = el('input', { id: 'mv-cur-limit', type: 'number', value: '4', step: '0.5', min: '0' });
	const inRate = el('input', { id: 'mv-rate', type: 'number', value: '50', min: '10', max: '200' });
	const posHint = el('span', { class: 'hint' });
	const sentHint = el('div', { id: 'mv-sent', class: 'hint' });

	const btnLoad = el('button', { id: 'mv-load', text: '读配置', onclick: () => load() });
	const btnHere = el('button', { id: 'mv-here', text: '目标=当前位置', onclick: () => seedTarget(true) });
	const btnEnable = el('button', { id: 'mv-enable', class: 'primary', text: '使能', onclick: () => enable() });
	const btnDisable = el('button', { id: 'mv-disable', text: '失能', onclick: () => disable() });
	const btnRun = el('button', { id: 'mv-run', class: 'primary', text: '运行', disabled: true, onclick: () => run() });
	const btnStop = el('button', { id: 'mv-stop', text: '停止下发', disabled: true, onclick: () => stop() });
	const btnEstop = el('button', { id: 'mv-estop', class: 'estop', text: '急停', onclick: () => estop() });

	const jog = (label, delta) => el('button', {
		text: label,
		onclick: () => {
			const current = Number(inPosition.value) || 0;
			inPosition.value = (current + delta).toFixed(4);
			updateTargetHint();
		},
	});
	const jogRows = el('div', { class: 'jog' },
		jog('-1 圈', -1), jog('-10°', -1 / 36), jog('-1°', -1 / 360),
		jog('+1°', 1 / 360), jog('+10°', 1 / 36), jog('+1 圈', 1));

	const fields = {
		pos: el('div', { class: 'row' }, el('label', {}, '目标位置'), inPosition,
			el('span', { class: 'hint' }, '输出轴转'), posHint),
		jog: el('div', { class: 'row' }, el('label', {}, '点动'), jogRows),
		velLimit: el('div', { class: 'row' }, el('label', {}, '速度限幅'), inVelLimit,
			el('span', { class: 'hint' }, 'RPM（输出轴）')),
		velocity: el('div', { class: 'row' }, el('label', {}, '目标速度'), inVelocity,
			el('span', { class: 'hint' }, 'RPM（输出轴）')),
		torque: el('div', { class: 'row' }, el('label', {}, '目标转矩'), inTorque,
			el('span', { class: 'hint' }, 'N·m（输出轴）')),
		current: el('div', { class: 'row' }, el('label', {}, '目标电流'), inCurrent,
			el('span', { class: 'hint' }, 'A（电机端）')),
		limit: el('div', { class: 'row' }, el('label', {}, '电流限幅'), inLimit,
			el('span', { class: 'hint' }, 'A（电机端）')),
	};

	const rangeLabel = el('div', { class: 'hint', text: '尚未读取配置。' });
	const cardControl = el('div', { class: 'card' },
		el('h3', {}, '控制 ', rangeLabel),
		el('div', { class: 'row' }, el('label', {}, '模式'), modeSelect),
		fields.pos, fields.jog, fields.velLimit, fields.velocity, fields.torque,
		fields.current, fields.limit,
		el('div', { class: 'row' }, el('label', {}, '下发频率'), inRate,
			el('span', { class: 'hint' }, 'Hz')),
		el('div', { class: 'row' }, btnLoad, btnHere),
		el('div', { class: 'row' }, btnEnable, btnDisable),
		el('div', { class: 'row' }, btnRun, btnStop, btnEstop),
		sentHint);

	// ---- 实时参数卡 --------------------------------------------------------
	const liveGrid = el('div', { class: 'liveparam' });
	const modeInput = el('select', { id: 'mv-input-mode' },
		...INPUT_MODES.map(([v, text]) => el('option', { value: String(v), selected: v === 2 }, text)));
	const modeState = el('span', { id: 'mv-input-state', class: 'state' });
	const btnSave = el('button', { id: 'mv-save', text: '保存到 flash', onclick: () => save() });
	const cardLive = el('div', { class: 'card' },
		el('h3', {}, '实时参数 ', el('span', { class: 'hint' }, '改完立即生效（无需失能）')),
		liveGrid,
		el('div', { class: 'row' }, el('label', {}, '输入整形'), modeInput, modeState),
		el('div', { class: 'row' }, btnSave));

	// ---- 反馈卡 ------------------------------------------------------------
	const readout = el('div', { class: 'readouts' });
	const METRICS = ['位置 转', '速度 RPM', '电流 A', '模式', '错误', '电机 °C', 'MOS °C'];
	const metricNodes = {};
	readout.append(...METRICS.map((name) => {
		const value = el('b', { text: '—' });
		metricNodes[name] = value;
		return el('div', {}, el('span', { text: name }), value);
	}));
	const cardOut = el('div', { class: 'card' }, el('h3', {}, '反馈'), readout);

	root.append(el('div', { class: 'motion-stack' }, cardControl, cardLive, cardOut));

	function updateFields() {
		const mode = modeSelect.value;
		const csp = mode === 'csp';
		fields.pos.style.display = csp ? '' : 'none';
		fields.jog.style.display = csp ? '' : 'none';
		fields.velLimit.style.display = csp ? '' : 'none';
		fields.velocity.style.display = mode === 'csv' ? '' : 'none';
		fields.torque.style.display = mode === 'torque' ? '' : 'none';
		fields.current.style.display = mode === 'current' ? '' : 'none';
		fields.limit.style.display = (mode === 'csp' || mode === 'csv') ? '' : 'none';
		updateTargetHint();
	}
	modeSelect.addEventListener('change', () => {
		updateFields();
		ensureInputMode(modeSelect.value);
	});
	inPosition.addEventListener('input', () => updateTargetHint());
	// 运行中改任何输入都立即生效：下发循环每拍调用 readTarget() 重新读界面
	inRate.addEventListener('change', () => {
		if (running && session) session.startLoop(readTarget, Number(inRate.value) || 50);
	});
	updateFields();

	function numOf(input, fallback = 0) {
		const value = Number(input.value);
		return Number.isFinite(value) ? value : fallback;
	}

	/** 从界面读当前目标；下发循环每拍调用 → 转着也能改目标/限幅。 */
	function readTarget() {
		const mode = modeSelect.value;
		if (mode === 'csp' && !Number.isFinite(Number(inPosition.value))) return null;
		return {
			mode,
			positionRev: numOf(inPosition),
			velLimitRpm: Math.max(0, numOf(inVelLimit, 30)),
			velocityRpm: numOf(inVelocity),
			torqueOut: numOf(inTorque),
			currentA: numOf(inCurrent),
			curLimitA: Math.max(0, numOf(inLimit, 4)),
		};
	}

	/** 控制模式与输入整形必须配套：不配套时自动改成该模式的默认值。 */
	async function ensureInputMode(mode) {
		const pick = pickInputMode(mode, modeInput.value);
		if (!pick || !pick.changed) return true;
		const wanted = pick.value;
		if (!device) {
			modeInput.value = String(wanted);
			return true;
		}
		try {
			const readBack = Number(await device.write('config.input_mode', wanted));
			modeInput.value = String(readBack);
			modeState.textContent = '已自动改为 ' + readBack;
			modeState.className = 'state ok';
			const text = `${mode.toUpperCase()} 模式下输入整形只能是 ${pick.allow.join('/')}，`
				+ `已自动改为 ${readBack}（${INPUT_MODE_LABEL[readBack] || readBack}）`;
			store.log('warn', text);
			toast(text, '', 6000);
			return true;
		} catch (error) {
			modeState.textContent = error.message.slice(0, 24);
			modeState.className = 'state err';
			toast('自动设置输入整形失败：' + error.message, 'err', 8000);
			return false;
		}
	}

	function updateTargetHint() {
		const status = session ? session.status() : null;
		const target = Number(inPosition.value);
		if (!status || !Number.isFinite(status.posRad)) {
			posHint.textContent = '';
			return;
		}
		const here = TURNS(status.posRad);
		const deltaRad = RAD(target - here);
		if (!Number.isFinite(target)) {
			posHint.textContent = '目标非法';
			return;
		}
		posHint.textContent = `当前 ${here.toFixed(4)} 圈，差 ${deltaRad >= 0 ? '+' : ''}${deltaRad.toFixed(3)} rad`
			+ `（${(deltaRad * 180 / Math.PI).toFixed(1)}°）`;
		posHint.className = Math.abs(deltaRad) > RAD(5) ? 'warn' : 'hint';
	}

	// ---- 生命周期 ----------------------------------------------------------
	function teardown() {
		if (pollTimer) clearInterval(pollTimer);
		pollTimer = null;
		session?.dispose();
		session = null;
		if (ctx.motionSession) ctx.motionSession = null;
		rangesLoaded = false;
		liveRows = new Map();
		liveGrid.innerHTML = '';
		running = false;
		setRunning(false);
		setEnableUi(false);
		lastLoopOnAt = 0;
		sentHint.textContent = '';
		for (const node of Object.values(metricNodes)) node.textContent = '—';
		rangeLabel.textContent = '尚未读取配置。';
	}

	function setup() {
		device = store.device;
		if (!device) return;
		session = new MotionSession(store.bus, device.node, { log: store.log });
		// 顶栏的全局急停在 main.js 里，需要能停掉本地控制循环（否则按了急停
		// 50 Hz 帧还在往总线上灌）。
		ctx.motionSession = session;
		pollTimer = setInterval(() => {
			updateReadout();
			updateTargetHint();
		}, 150);
		load();
		buildLiveParams();
	}

	async function load() {
		if (!session || !device) {
			toast('先选择节点', 'err');
			return;
		}
		try {
			const ranges = await session.loadRanges(device);
			rangesLoaded = true;
			inLimit.value = String(Math.min(Number(inLimit.value) || 4, ranges.iMax || 12));
			const softMax = Number(await device.readOptional('config.p_max'));
			const softMin = Number(await device.readOptional('config.p_min'));
			const limited = Number.isFinite(softMax) && Number.isFinite(softMin) && softMax > softMin;
			rangeLabel.textContent = limited
				? `软限位 ${Number.isFinite(softMin) ? softMin.toFixed(2) : '?'}..${softMax.toFixed(2)} rad`
					+ `（${TURNS(softMin).toFixed(2)}..${TURNS(softMax).toFixed(2)} 圈）；`
					+ `速度上限 ${ranges.iMax} A / ${ranges.velMax} rad/s`
				: `软限位关闭（p_max/p_min = 0，行程不限）；电流 ${ranges.iMax} A，GR=${ranges.gr}`;
			rangeLabel.className = limited ? 'hint' : 'hint warn';
			seedTarget(false);
			await readLiveParams();
		} catch (error) {
			toast('读取配置失败：' + error.message, 'err');
		}
	}

	/** 把目标填成实测位置（绝对位置模式下避免"一按运行就狂转"）。 */
	function seedTarget(notify) {
		const status = session?.status();
		if (!status || !Number.isFinite(status.posRad)) {
			if (notify) toast('还没有反馈位置（先使能或等心跳）', 'err');
			return;
		}
		inPosition.value = TURNS(status.posRad).toFixed(4);
		if (notify) toast('目标已设为当前位置', 'ok', 2500);
		updateTargetHint();
	}

	function setRunning(on) {
		running = on;
		btnRun.classList.toggle('primary', !on);
		refreshRunButtons();
	}

	/** 使能/失能 + 运行/停止的按钮状态，全部由"设备是否在闭环"驱动。 */
	function setEnableUi(enabled) {
		btnEnable.disabled = !!enabled;
		btnDisable.disabled = !enabled;
		// 亮的那一个是"下一步该按的"：未使能时亮「使能」，已使能时亮「失能」
		btnEnable.classList.toggle('primary', !enabled);
		btnDisable.classList.toggle('primary', !!enabled);
		refreshRunButtons(enabled);
	}

	function refreshRunButtons(enabled = null) {
		const loopOn = enabled === null
			? (session ? session.loopActive() : false)
			: enabled;
		btnRun.disabled = running || !loopOn;
		btnStop.disabled = !running;
	}

	async function enable() {
		if (!session) return;
		if (!rangesLoaded) await load();
		btnEnable.disabled = true;
		btnDisable.disabled = true;
		try {
			const result = await session.enable();
			toast(result.message, result.ok ? 'ok' : 'err', result.ok ? 3500 : 9000);
			store.log(result.ok ? 'info' : 'warn', '使能：' + result.message);
			setEnableUi(result.ok);
			if (result.ok) {
				seedTarget(false);
				await ensureInputMode(modeSelect.value);
			}
		} finally {
			if (!session.enabled) setEnableUi(session.enabledFeedback());
		}
	}

	async function disable() {
		stop();
		if (!session) return;
		await session.stopMotor();
		setEnableUi(false);
		toast('已请求失能（STOP → MENU_MODE）', 'ok');
	}

	async function run() {
		if (!session) return;
		if (!session.loopActive()) {
			toast('先使能再运行', 'err');
			return;
		}
		const mode = modeSelect.value;
		const target = readTarget();
		if (!target) {
			toast('目标位置不是数字', 'err');
			return;
		}
		if (mode === 'csp') {
			const status = session.status();
			if (Number.isFinite(status.posRad)) {
				const delta = RAD(target.positionRev - TURNS(status.posRad));
				if (Math.abs(delta) > RAD(20)) {
					const ok = confirmDanger(`目标离当前位置 ${delta.toFixed(1)} rad（${(delta * 180 / Math.PI).toFixed(0)}°），`
						+ `按 ${target.velLimitRpm} RPM 要跑很久。\n\n位置是绝对的（原点由 action.zero 决定）。\n继续？`);
					if (!ok) return;
				}
			}
		}
		if (!(await ensureInputMode(mode))) return;
		// 传函数而不是快照：运行中改目标/限幅，下一拍就生效
		session.startLoop(readTarget, Number(inRate.value) || 50);
		// 自动停的计时基准：设备在第一次轮询前就掉出闭环时也要能算满 2.5 s
		lastLoopOnAt = Date.now();
		setRunning(true);
		store.log('warn', `开始下发 ${mode} 控制帧（目标随界面实时更新）`);
	}

	function stop() {
		session?.stopLoop();
		setRunning(false);
	}

	async function estop() {
		if (!session) return;
		await session.estop();
		setRunning(false);
		toast('已广播急停（0xC0）', 'err', 8000);
	}

	function updateReadout() {
		if (!session) return;
		const status = session.status();
		const turns = Number.isFinite(status.posRad) ? TURNS(status.posRad) : NaN;
		metricNodes['位置 转'].textContent = Number.isFinite(turns) ? turns.toFixed(4) : '—';
		metricNodes['速度 RPM'].textContent = Number.isFinite(status.velRpm) ? status.velRpm.toFixed(2) : '—';
		metricNodes['电流 A'].textContent = Number.isFinite(status.current) ? status.current.toFixed(3) : '—';
		metricNodes['模式'].textContent = status.mode;
		metricNodes['错误'].textContent = status.err;
		metricNodes['电机 °C'].textContent = Number.isFinite(status.motTemp) ? status.motTemp.toFixed(1) : '—';
		metricNodes['MOS °C'].textContent = Number.isFinite(status.mosTemp) ? status.mosTemp.toFixed(1) : '—';

		// 按钮状态跟着设备的真实状态走（闭环反馈优先，本地标志只在没有反馈时兜底）
		const loopOn = session.loopActive();
		if (loopOn) lastLoopOnAt = Date.now();
		setEnableUi(loopOn);
		// 循环可能被别人停掉（顶栏全局急停、断线、本模块 dispose）——本地标志跟着 session 走
		if (running && !session.running) {
			running = false;
			setRunning(false);
		}
		if (running && !loopOn && lastLoopOnAt && Date.now() - lastLoopOnAt > 2500) {
			running = false;
			session.stopLoop();
			session.enabled = false;
			setRunning(false);
			store.log('warn', '设备已离开闭环（回菜单/故障），控制帧已停止');
			toast('设备已离开闭环，已停止下发', 'err', 6000);
		}
		if (session.lastSent && running) {
			const sent = session.lastSent;
			sentHint.textContent = sent.mode === 'csp'
				? `已下发：目标 ${sent.positionRev.toFixed(4)} 圈 / ${sent.velLimitRpm} RPM / ${sent.curLimitA} A`
				: sent.mode === 'csv'
					? `已下发：${sent.velocityRpm} RPM / ${sent.curLimitA} A`
					: sent.mode === 'torque'
						? `已下发：${sent.torqueOut} N·m`
						: `已下发：${sent.currentA} A`;
		} else if (!running) {
			sentHint.textContent = '';
		}
	}

	// ---- 实时参数 ----------------------------------------------------------
	function buildLiveParams() {
		liveGrid.innerHTML = '';
		liveRows = new Map();
		for (const def of LIVE_PARAMS) {
			if (device && !device.byName.has(def.name)) continue;
			const input = el('input', { type: 'text', spellcheck: false });
			const state = el('span', { class: 'state' });
			const commit = async () => {
				const raw = input.value.trim();
				if (!raw) return;
				state.textContent = '写…';
				state.className = 'state';
				try {
					const readBack = await device.write(def.name, raw);
					input.value = String(readBack);
					state.textContent = '已生效';
					state.className = 'state ok';
					store.log('info', `${def.name} = ${readBack}`);
				} catch (error) {
					state.textContent = error.message.slice(0, 24);
					state.className = 'state err';
					toast(`${def.name}：${error.message}`, 'err');
				}
			};
			input.addEventListener('change', commit);
			input.addEventListener('keydown', (event) => { if (event.key === 'Enter') commit(); });
			const label = el('label', { title: def.name + (def.unit ? ' [' + def.unit + ']' : '') },
				def.label + (def.unit ? ` (${def.unit})` : ''));
			liveGrid.append(label, input, state);
			liveRows.set(def.name, { input, state });
		}
		readLiveParams();
	}

	// 输入整形的写入只挂一次（元素在 mount 时创建、跨重连复用；挂在
	// buildLiveParams 里会在每次 setup() 叠加一个监听器，一次改动写 N 遍）。
	modeInput.addEventListener('change', async () => {
		if (!device) return;
		const value = Number(modeInput.value);
		try {
			const readBack = await device.write('config.input_mode', value);
			modeState.textContent = '已生效';
			modeState.className = 'state ok';
			store.log('info', `config.input_mode = ${readBack}`);
			const rule = INPUT_MODE_RULES[modeSelect.value];
			if (rule && !rule.allow.includes(Number(readBack))) {
				const text = `注意：${modeSelect.value.toUpperCase()} 模式只用 ${rule.allow.join('/')}，`
					+ `点「运行」时会自动改成 ${rule.fallback}`;
				modeState.textContent = '不匹配 ' + readBack;
				modeState.className = 'state err';
				toast(text, '', 6000);
			}
		} catch (error) {
			modeState.textContent = error.message.slice(0, 24);
			modeState.className = 'state err';
		}
	});

	async function readLiveParams() {
		if (!device) return;
		for (const [name, row] of liveRows) {
			try {
				const value = await device.read(name);
				row.input.value = typeof value === 'number' ? String(Number(value.toPrecision(6))) : String(value);
				row.state.textContent = '';
				row.state.className = 'state';
			} catch (error) {
				row.state.textContent = '读失败';
				row.state.className = 'state err';
			}
		}
		const mode = await device.readOptional('config.input_mode');
		if (mode !== undefined) modeInput.value = String(Number(mode));
	}

	async function save() {
		if (!device) return;
		if (!device.byName.has('action.save')) {
			toast('本固件没有 action.save', 'err');
			return;
		}
		try {
			await device.call('action.save');
			toast('已请求保存到 flash（读 system.save_status 确认）', 'ok', 5000);
			store.log('info', 'action.save 已受理');
		} catch (error) {
			toast('保存失败：' + error.message, 'err');
		}
	}

	store.on(() => {
		if (store.device !== device) {
			teardown();
			device = store.device;
			setup();
		}
	});
	setup();
}
