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
			commitAll();      // 点动是一次完整操作，立即生效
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

	// 目标值的"提交"语义：见 bindTarget()。
	const pendingHint = el('div', { class: 'hint', text: '目标/限幅输入框：回车或点别处（失焦）后生效' });

	// 输入整形（config.input_mode）跟着"模式"放在一起：它与控制模式必须配套，
	// 放在实时参数卡里离得太远，用户改模式时根本注意不到。
	const modeInput = el('select', { id: 'mv-input-mode', title: '输入整形（config.input_mode）：必须与控制模式配套' },
		...INPUT_MODES.map(([v, text]) => el('option', { value: String(v), selected: v === 2 }, text)));
	const modeState = el('span', { id: 'mv-input-state', class: 'state' });
	// 输入整形的"当前值"（界面 select 与它同步，避免两边分叉）
	let appliedInputMode = 2;

	const rangeLabel = el('div', { class: 'hint', text: '尚未读取配置。' });
	const cardControl = el('div', { class: 'card' },
		el('h3', {}, '控制 ', rangeLabel),
		el('div', { class: 'row' }, el('label', {}, '模式'), modeSelect),
		el('div', { class: 'row' }, el('label', {}, '输入整形'), modeInput, modeState),
		fields.pos, fields.jog, fields.velLimit, fields.velocity, fields.torque,
		fields.current, fields.limit, pendingHint,
		el('div', { class: 'row' }, el('label', {}, '下发频率'), inRate,
			el('span', { class: 'hint' }, 'Hz')),
		el('div', { class: 'row' }, btnLoad, btnHere),
		el('div', { class: 'row' }, btnEnable, btnDisable),
		el('div', { class: 'row' }, btnRun, btnStop, btnEstop),
		sentHint);

	// ---- 实时参数卡 --------------------------------------------------------
	const liveGrid = el('div', { class: 'liveparam' });
	const btnSave = el('button', { id: 'mv-save', text: '保存到 flash', onclick: () => save() });
	const cardLive = el('div', { class: 'card' },
		el('h3', {}, '实时参数 ', el('span', { class: 'hint' }, '改完立即生效（无需失能）')),
		liveGrid,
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
		// 只让用户选当前模式允许的输入整形（与 ensureInputMode 的硬约束一致）
		const rule = INPUT_MODE_RULES[mode];
		for (const option of modeInput.options) {
			option.disabled = !!rule && !rule.allow.includes(Number(option.value));
		}
		updateTargetHint();
	}
	// 控制模式 ↔ 输入整形必须配套：切模式时先把它改成该模式的合法值，改不动就**回退模式**
	// （宁可不让切，也不能出现"CSP 配着速度斜坡"这种"目标给了环不跟"的状态）。
	let appliedMode = modeSelect.value;
	modeSelect.addEventListener('change', async () => {
		const wanted = modeSelect.value;
		if (wanted === appliedMode) return;
		updateFields();                       // 先让字段跟着切，失败再退回去
		modeSelect.disabled = true;
		let ok = false;
		try {
			ok = await ensureInputMode(wanted, { strict: true });
		} finally {
			modeSelect.disabled = false;
		}
		if (!ok) {
			modeSelect.value = appliedMode;
			updateFields();
			return;
		}
		appliedMode = wanted;
	});
	inPosition.addEventListener('input', () => updateTargetHint());
	// 运行中改任何输入都立即生效：下发循环每拍调用 readTarget() 重新读界面
	inRate.addEventListener('change', () => {
		if (running && session) session.startLoop(readTarget, Number(inRate.value) || 50);
	});
	updateFields();
	// 还没连设备时也先把输入整形对齐到当前模式（默认 CSP → 3 位置滤波），
	// 免得界面上停着一个"不允许"的值。
	ensureInputMode(modeSelect.value);

	// ---- 目标值的提交语义 --------------------------------------------------
	//
	// 用户输入 100 时会依次经过 1 / 10 / 100。如果每拍都拿输入框的当前值当目标，
	// 电机会真的按 1 → 10 → 100 RPM 走一遍。所以输入框只写 committed，**回车或失焦**
	// （number/text 输入的 change 事件）才提交；下发循环只读 committed。
	// 点动按钮、微调箭头（spinner）本身是一次完整操作，提交即生效。
	const committed = {
		positionRev: 0, velLimitRpm: 30, velocityRpm: 30,
		torqueOut: 0.2, currentA: 1, curLimitA: 4,
	};
	const bindings = [];

	/** 空串/非数字 → NaN（Number('') 是 0，会把清空当成"目标 0"）。 */
	function parseNum(text, { min = null } = {}) {
		const raw = String(text ?? '').trim();
		if (!raw) return NaN;
		const value = Number(raw);
		if (!Number.isFinite(value)) return NaN;
		return min === null ? value : Math.max(min, value);
	}

	function refreshPending() {
		let pending = 0;
		for (const bind of bindings) {
			const value = bind.parse(bind.input.value);
			const differs = !(Number.isFinite(value) && value === committed[bind.key]);
			bind.input.classList.toggle('pending', differs);
			if (differs) pending++;
		}
		pendingHint.textContent = pending
			? `${pending} 个输入框还没生效：按回车或点别处（失焦）后下发`
			: '目标/限幅输入框：回车或点别处（失焦）后生效';
		pendingHint.className = pending ? 'hint warn' : 'hint';
	}

	/** 把输入框绑到 committed：input 只标"待生效"，change（回车/失焦）才提交。 */
	function bindTarget(input, key, parse) {
		const bind = { input, key, parse };
		bindings.push(bind);
		const commit = () => {
			const value = parse(input.value);
			if (!Number.isFinite(value)) {
				// 非法/空输入不做提交，并回退到上一个已生效的值（否则界面和目标会不一致）
				if (Number.isFinite(committed[key])) input.value = String(committed[key]);
				refreshPending();
				return;
			}
			const changed = value !== committed[key];
			committed[key] = value;
			if (String(input.value).trim() !== String(value)) input.value = String(value);
			refreshPending();
			if (changed && running) store.log('info', `${key} → ${value}（已生效）`);
		};
		input.addEventListener('input', refreshPending);
		input.addEventListener('change', commit);  // number 输入：回车 / 失焦 / 点 spinner
		input.addEventListener('keydown', (event) => {
			if (event.key !== 'Enter') return;
			event.preventDefault();
			commit();
			input.blur();
		});
		return bind;
	}

	bindTarget(inPosition, 'positionRev', (text) => parseNum(text));
	bindTarget(inVelLimit, 'velLimitRpm', (text) => parseNum(text, { min: 0 }));
	bindTarget(inVelocity, 'velocityRpm', (text) => parseNum(text));
	bindTarget(inTorque, 'torqueOut', (text) => parseNum(text));
	bindTarget(inCurrent, 'currentA', (text) => parseNum(text));
	bindTarget(inLimit, 'curLimitA', (text) => parseNum(text, { min: 0 }));
	refreshPending();

	/** 程序改过输入框（读配置 / 目标=当前位置 / 点动）后，把 committed 同步过来。 */
	function commitAll({ log = false } = {}) {
		let changed = false;
		for (const bind of bindings) {
			const value = bind.parse(bind.input.value);
			if (!Number.isFinite(value) || value === committed[bind.key]) continue;
			committed[bind.key] = value;
			changed = true;
		}
		refreshPending();
		if (log && changed && running) store.log('info', '目标已更新（随界面输入生效）');
		return changed;
	}

	/** 下发循环每拍调用：只返回**已提交**的目标（回车/失焦之后的值）。 */
	function readTarget() {
		const mode = modeSelect.value;
		if (mode === 'csp' && !Number.isFinite(committed.positionRev)) return null;
		return { mode, ...committed };
	}

	/**
	 * 控制模式与输入整形必须配套：不配套时改成该模式的默认合法值。
	 * `strict` 时要求**设备真的接受**了这个值（读回也在允许集里），否则返回 false，
	 * 调用方（切模式）据此回退模式——宁可不让切，也不留下不匹配的组合。
	 */
	async function ensureInputMode(mode, { strict = false } = {}) {
		const rule = INPUT_MODE_RULES[mode];
		if (!rule) return true;
		const pick = pickInputMode(mode, appliedInputMode);
		if (!pick || !pick.changed) return true;
		const wanted = pick.value;
		if (!device) {
			// 还没连设备：只能改界面。这是能做到的全部，算成功（真正的配对检查在
			// enable()/run() 里，那时一定已经有 device）。
			setInputModeValue(wanted);
			return true;
		}
		try {
			const readBack = Number(await device.write('config.input_mode', wanted));
			if (!rule.allow.includes(readBack)) {
				throw new Error(`设备回报 ${readBack}，不在 ${rule.allow.join('/')} 之内`);
			}
			setInputModeValue(readBack);
			modeState.textContent = `已自动改为 ${readBack}`;
			modeState.className = 'state ok';
			const text = `${mode.toUpperCase()} 模式下输入整形只能是 ${rule.allow.join('/')}，`
				+ `已自动改为 ${readBack}（${INPUT_MODE_LABEL[readBack] || readBack}）`;
			store.log('warn', text);
			toast(text, '', 6000);
			return true;
		} catch (error) {
			modeState.textContent = error.message.slice(0, 24);
			modeState.className = 'state err';
			toast(`没法把输入整形切到 ${rule.allow.join('/')}：${error.message}`
				+ (strict ? `\n已保持原模式（${appliedMode.toUpperCase()}）。` : ''), 'err', 9000);
			return false;
		}
	}

	/** 输入整形的当前值（界面 + 变量一起改，保证两边不分叉）。 */
	function setInputModeValue(value) {
		const number = Number(value);
		if (Number.isFinite(number)) appliedInputMode = number;
		modeInput.value = String(appliedInputMode);
	}

	function updateTargetHint() {
		const status = session ? session.status() : null;
		const target = parseNum(inPosition.value, { min: null });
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
			commitAll();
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
		commitAll();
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
		// 点「运行」会把焦点从输入框移走（change 已提交），这里再兜一次：
		// 键盘触发/程序化点击时也保证用的是界面上看到的值。
		commitAll();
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
	//
	// 反方向的约束也在这里：手动改输入整形时，值必须在**当前控制模式**的允许集里，
	// 否则回退（不许用一次点击把设备留在"CSP + 速度斜坡"这种不匹配状态）。
	modeInput.addEventListener('change', async () => {
		const wanted = Number(modeInput.value);
		const rule = INPUT_MODE_RULES[modeSelect.value];
		if (rule && !rule.allow.includes(wanted)) {
			setInputModeValue(appliedInputMode);
			modeState.textContent = `不匹配 ${wanted}`;
			modeState.className = 'state err';
			toast(`${modeSelect.value.toUpperCase()} 模式的输入整形只能是 ${rule.allow.join('/')}。`
				+ `要保持 ${wanted} 请先换成支持它的控制模式。`, 'err', 9000);
			return;
		}
		if (!device) {
			setInputModeValue(wanted);
			return;
		}
		try {
			const readBack = Number(await device.write('config.input_mode', wanted));
			if (rule && !rule.allow.includes(readBack)) {
				throw new Error(`设备回报 ${readBack}，不在 ${rule.allow.join('/')} 之内`);
			}
			setInputModeValue(readBack);
			modeState.textContent = '已生效';
			modeState.className = 'state ok';
			store.log('info', `config.input_mode = ${readBack}`);
		} catch (error) {
			setInputModeValue(appliedInputMode);
			modeState.textContent = error.message.slice(0, 24);
			modeState.className = 'state err';
			toast('写入输入整形失败：' + error.message, 'err', 8000);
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
		if (mode !== undefined) setInputModeValue(mode);
		// 设备里的值可能跟当前控制模式不配套（换过模式、别的工具改过）：对齐它，
		// 保证"CSP 配位置滤波 / CSV 配速度斜坡"这类配套关系始终成立。
		await ensureInputMode(modeSelect.value);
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
