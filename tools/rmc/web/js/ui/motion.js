// 运动页（控制台左栏）：MIT / CSP / CSV / 转矩 / 电流 + 实时参数 + 反馈。
//
// ⚠ 位置是**绝对**量：输出轴转，原点由 action.zero 决定。实测这台关节的绝对
// 位置可以离零很远（例如 70 圈），所以：
//   - 连上 / 首次拿到反馈或切到位置模式时，把尚未编辑的目标播种到实测位置；
//   - 提供相对点动（±1° / ±10° / ±1 圈），按当前目标递增；
//   - 软限位 p_max/p_min 都为 0 时**不限位**，不要再显示假的"±1.99 圈"。

import { el, toast, confirmDanger } from './dom.js';
import {
	MotionSession, INPUT_MODES, INPUT_MODE_LABEL, INPUT_MODE_RULES, pickInputMode,
	isMitPositionInRange,
} from '../core/motion.js';
import { Gauge, clamp, niceCeil, ratioFor, wrapSignedDeg } from './gauges.js';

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
	{ name: 'config.torque_ramp_rate', label: '力矩斜坡', unit: 'N·m/s' },
	{ name: 'config.accel_limit', label: '加速度限', unit: 'rad/s²' },
	{ name: 'config.decel_limit', label: '减速度限', unit: 'rad/s²' },
	{ name: 'config.can_timeout', label: 'CAN 超时', unit: 'ms' },
];

const TURNS = (rad) => rad / (2 * Math.PI);
const RAD = (turns) => turns * 2 * Math.PI;

const SVG_OPEN = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">';
const MODE_VIEW = {
	csv: {
		label: '速度控制',
		short: '速度',
		icon: SVG_OPEN + '<path d="M4.5 17a8 8 0 1 1 15 0"/><path d="M12 13l4-4"/><circle cx="12" cy="13" r="1.4" fill="currentColor" stroke="none"/></svg>',
	},
	torque: {
		label: '力矩控制',
		short: '力矩',
		icon: SVG_OPEN + '<path d="M4 15a8 8 0 0 1 16 0"/><path d="M12 4v4"/><path d="M9.5 6.5 12 4l2.5 2.5"/></svg>',
	},
	csp: {
		label: '位置控制',
		short: '位置',
		icon: SVG_OPEN + '<circle cx="12" cy="12" r="6"/><circle cx="12" cy="12" r="1.5" fill="currentColor" stroke="none"/><path d="M12 2v4M12 18v4M2 12h4M18 12h4"/></svg>',
	},
	current: {
		label: '电流控制',
		short: '电流',
		icon: SVG_OPEN + '<path d="M13 2 5 13h6l-1 9 9-12h-6z"/></svg>',
	},
	mit: {
		label: 'MIT 模式',
		short: 'MIT',
		icon: SVG_OPEN + '<path d="M4 14c2-8 4 8 6 0s4 8 6 0 2 2 4 0"/></svg>',
	},
};
const MODE_TABS = ['csv', 'torque', 'csp', 'mit', 'current'];
const STATUS_MODE_LABELS = {
	none: '无', idle: '空闲', calibrating: '校准', closed_loop: '闭环',
	mit: 'MIT', position: '位置', velocity: '速度', torque: '力矩', current: '电流',
};

export function mountMotion(ctx, root) {
	const { store } = ctx;
	const ctrlLayout = root.closest('.ctrl-layout');
	let monitorOpen = !(typeof window.matchMedia === 'function'
		&& window.matchMedia('(max-width: 1240px)').matches);
	let device = null;
	let session = null;
	let pollTimer = null;
	let rangesLoaded = false;
	let defaultsPending = false;
	let running = false;
	let liveRows = new Map();
	let lastLoopOnAt = 0;
	let changingMode = false;
	let primaryBusy = false;
	let aux = { vbus: NaN, power: NaN, torque: NaN };
	let auxTimer = null;
	let auxBusy = false;
	let posTimer = null;
	let posBusy = false;
	let gaugeDrag = null;
	let gaugeDragRange = { min: -180, max: 180 };
	let pendingPositionSeed = false;
	let positionTargetTouched = false;
	let positionEditVersion = 0;
	let stopTarget = null;
	let targetError = '';
	let loadPromise = null;
	let sessionGen = 0;
	let controlsHidden = false;
	try {
		controlsHidden = localStorage.getItem('rmc.web.controlsHidden') === '1';
	} catch { /* 默认保留目标设置 */ }
	const GAUGE_CENTER_Y = 0.456;
	const GAUGE_SWEEP = Math.PI * 1.5;

	// ---- 仪表台 ------------------------------------------------------------
	// id 给浏览器自动化/真机验收脚本用（tests/*.mjs 按 id 定位），不要随意改名。
	const modeSelect = el('select', {
		id: 'mv-mode', class: 'sr-only', tabIndex: -1, 'aria-hidden': 'true',
	},
		el('option', { value: 'csp', selected: true }, 'CSP 位置（绝对）'),
		el('option', { value: 'csv' }, 'CSV 速度'),
		el('option', { value: 'torque' }, '转矩（输出轴 N·m）'),
		el('option', { value: 'mit' }, 'MIT / 阻抗（输出轴）'),
		el('option', { value: 'current' }, '电流（电机端 A）'));
	// MIT 的其它四个量单独放输入框；位置沿用 inPosition，单位仍是输出轴圈。
	const inMitVelocity = el('input', { id: 'mv-mit-velocity', type: 'number', value: '0', step: '0.1' });
	const inMitTorque = el('input', { id: 'mv-mit-torque', type: 'number', value: '0', step: '0.05' });
	const inMitKp = el('input', { id: 'mv-mit-kp', type: 'number', value: '20', step: '1', min: '0' });
	const inMitKd = el('input', { id: 'mv-mit-kd', type: 'number', value: '0.2', step: '0.01', min: '0' });
	const inPosition = el('input', { id: 'mv-position', type: 'number', value: '0', step: '0.001' });
	const inVelLimit = el('input', { id: 'mv-vel-limit', type: 'number', value: '30', step: '1', min: '0' });
	const inVelocity = el('input', { id: 'mv-velocity', type: 'number', value: '0', step: '1' });
	const inTorque = el('input', { id: 'mv-torque', type: 'number', value: '0', step: '0.05' });
	const inCurrent = el('input', { id: 'mv-current', type: 'number', value: '0', step: '0.1' });
	const inLimit = el('input', { id: 'mv-cur-limit', type: 'number', value: '4', step: '0.5', min: '0' });
	const inRate = el('input', { id: 'mv-rate', type: 'number', value: '50', min: '10', max: '200' });
	const posHint = el('span', { id: 'mv-position-hint', class: 'hint' });
	const sentHint = el('div', { id: 'mv-sent', class: 'hint' });

	const btnLoad = el('button', { id: 'mv-load', text: '读配置', onclick: () => load() });
	const btnHere = el('button', {
		id: 'mv-here', text: '把目标设为当前位置',
		title: '读取当前反馈位置（telemetry.position），只改目标输入，不移动电机',
		onclick: () => { void seedTarget(true); },
	});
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
		pos: el('div', { class: 'control-field field-stack' },
			el('div', { class: 'row' }, el('label', { for: 'mv-position', title: '目标设定值（不是实时反馈）' }, '目标位置'), inPosition,
				el('span', { class: 'unit' }, '圈（输出轴）')),
			posHint),
		jog: el('div', { class: 'control-field' }, el('span', { class: 'field-label' }, '点动'), jogRows),
		velLimit: el('div', { class: 'control-field' }, el('label', { for: 'mv-vel-limit' }, '速度限幅'),
			inVelLimit, el('span', { class: 'unit' }, 'RPM（输出轴）')),
		velocity: el('div', { class: 'control-field' }, el('label', { for: 'mv-velocity' }, '目标速度'),
			inVelocity, el('span', { class: 'unit' }, 'RPM（输出轴）')),
		torque: el('div', { class: 'control-field' }, el('label', { for: 'mv-torque' }, '目标转矩'),
			inTorque, el('span', { class: 'unit' }, 'N·m（输出轴）')),
		current: el('div', { class: 'control-field' }, el('label', { for: 'mv-current' }, '目标电流'),
			inCurrent, el('span', { class: 'unit' }, 'A（电机端）')),
		limit: el('div', { class: 'control-field' }, el('label', { for: 'mv-cur-limit' }, '电流限幅'),
			inLimit, el('span', { class: 'unit' }, 'A（电机端）')),
		mitVelocity: el('div', { class: 'control-field' }, el('label', { for: 'mv-mit-velocity' }, '速度前馈'),
			inMitVelocity, el('span', { class: 'unit' }, 'rad/s')),
		mitTorque: el('div', { class: 'control-field' }, el('label', { for: 'mv-mit-torque' }, '前馈力矩'),
			inMitTorque, el('span', { class: 'unit' }, 'N·m')),
		mitKp: el('div', { class: 'control-field' }, el('label', { for: 'mv-mit-kp' }, '刚度 kp'),
			inMitKp, el('span', { class: 'unit' }, 'N·m/rad')),
		mitKd: el('div', { class: 'control-field' }, el('label', { for: 'mv-mit-kd' }, '阻尼 kd'),
			inMitKd, el('span', { class: 'unit' }, 'N·m·s/rad')),
	};
	const mitFields = el('div', { class: 'mit-fields' },
		fields.mitVelocity, fields.mitTorque, fields.mitKp, fields.mitKd);
	const mitNote = el('div', { class: 'hint mit-note' },
		'全部为输出轴单位。MIT 帧没有电流限幅字段；kp=0 / kd=0 / 前馈力矩=0 时为自由状态。位置目标沿用上方「目标位置」。');

	// 目标值的"提交"语义：见 bindTarget()。
	const pendingHint = el('div', { id: 'mv-pending', class: 'hint', text: '目标/限幅输入框：回车或点别处（失焦）后生效' });

	// 输入整形（config.input_mode）跟着"模式"放在一起：它与控制模式必须配套，
	// 放在实时参数卡里离得太远，用户改模式时根本注意不到。
	const modeInput = el('select', { id: 'mv-input-mode', title: '输入整形（config.input_mode）：必须与控制模式配套' },
		...INPUT_MODES.map(([v, text]) => el('option', { value: String(v), selected: v === 2 }, text)));
	const modeState = el('span', { id: 'mv-input-state', class: 'state' });
	// 输入整形的"当前值"（界面 select 与它同步，避免两边分叉）
	let appliedInputMode = 2;

	const rangeLabel = el('div', { class: 'hint', text: '尚未读取配置。' });
	const cardControl = el('section', { class: 'console-card control-card' },
		el('div', { class: 'card-heading' },
			el('div', {}, el('span', { class: 'eyebrow' }, 'TARGET'), el('h3', {}, '目标设置')),
			modeSelect),
		rangeLabel,
		fields.pos, fields.jog, fields.velLimit, fields.velocity, fields.torque,
		fields.current, fields.limit, mitFields, mitNote, pendingHint,
		el('div', { class: 'inline-fields' },
			el('div', { class: 'control-field inline' },
				el('label', { for: 'mv-input-mode' }, '输入整形'), modeInput, modeState),
			el('div', { class: 'control-field inline' },
				el('label', { for: 'mv-rate' }, '下发频率'), inRate,
				el('span', { class: 'unit' }, 'Hz'))),
		el('div', { class: 'control-actions' }, btnLoad, btnHere),
		el('div', { class: 'step-ops' },
			el('span', { class: 'ops-label' }, '手动步进'),
			btnEnable, btnDisable, btnRun, btnStop, btnEstop),
		sentHint);

	// ---- 实时参数抽屉 ------------------------------------------------------
	const liveGrid = el('div', { class: 'liveparam' });
	const btnSave = el('button', { id: 'mv-save', text: '保存到 flash', onclick: () => save() });
	const liveDetails = el('details', { class: 'console-card drawer-card' },
		el('summary', {},
			el('span', {}, '实时参数'),
			el('span', { class: 'summary-hint' }, '改完立即生效（无需失能）')),
		liveGrid,
		el('div', { class: 'row' }, btnSave));

	// ---- 读数仪表 ----------------------------------------------------------
	const statusLed = el('span', { class: 'status-led' });
	const statusLabel = el('b', { id: 'mv-state-label', text: '未连接' });
	const statusSub = el('small', { id: 'mv-state-sub', text: '等待连接设备' });
	const statusTile = el('div', { class: 'status-tile' }, statusLed,
		el('div', { class: 'status-copy' }, statusLabel, statusSub));
	const powerValue = el('b', { id: 'mv-power', text: '— W' });
	const vbusValue = el('em', { id: 'mv-vbus', text: '— V' });
	const powerRing = el('div', {
		id: 'mv-power-ring', class: 'power-ring',
		title: '功率环：|机械功率| ÷（母线电压 × 电流上限）',
	},
		el('span', { class: 'power-cap' }, '功率'),
		powerValue, vbusValue);

	const mainCanvas = el('canvas', {
		id: 'mv-main-gauge', class: 'gauge gauge-main', role: 'img', 'aria-label': '运动控制主表盘',
		title: '点击表盘设置目标；按住并拖动可实时调整目标',
	});
	const primaryLabel = el('span', { id: 'mv-primary-label', class: 'primary-label', text: '使能' });
	const btnPrimary = el('button', {
		id: 'mv-primary', class: 'gauge-center', type: 'button', title: '使能',
		onclick: () => { void primaryAction(); },
	},
		el('span', {
			class: 'power-glyph',
			html: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" aria-hidden="true"><path d="M12 3v9"/><path d="M7.1 6.2a8 8 0 1 0 9.8 0"/></svg>',
		}), primaryLabel);
	const mainGauge = new Gauge(mainCanvas);
	const gaugeStage = el('div', { class: 'gauge-stage' }, mainCanvas, btnPrimary);

	const mini = {};
	const makeMini = (key, title, unit, accent) => {
		const canvas = el('canvas', { class: 'gauge gauge-mini', role: 'img', 'aria-label': title + '仪表' });
		const value = el('b', { id: 'mv-mini-' + key, text: '—' });
		mini[key] = { gauge: new Gauge(canvas, { compact: true, accent }), value };
		return el('div', { class: 'mini-card' }, canvas,
			el('div', { class: 'mini-copy' }, el('span', {}, title), value, el('small', {}, unit)));
	};
	const miniRow = el('div', { class: 'mini-row' },
		makeMini('speed', '速度', 'RPM', '#55aaff'),
		makeMini('position', '位置', '圈', '#bd8cff'),
		makeMini('torque', '力矩', 'N·m', '#ffb04a'));

	const readout = el('div', { class: 'metric-strip' });
	const METRICS = ['模式', '错误', '电流 A', '电机 °C', 'MOS °C'];
	const metricNodes = {};
	readout.append(...METRICS.map((name) => {
		const value = el('b', { text: '—' });
		metricNodes[name] = value;
		return el('div', { class: 'metric-tile' }, el('span', { text: name }), value);
	}));

	const modeCaption = el('span', { id: 'mv-mode-caption', class: 'deck-chip', text: '位置控制' });
	const paramsLink = el('button', {
		id: 'mv-params-link', class: 'deck-button', type: 'button',
		title: '打开参数 / 配置',
		onclick: () => {
			const tab = document.querySelector('#tabs button[data-view="tree"]');
			if (tab) tab.click();
		},
	}, '参数 / 配置');
	const monitorToggle = el('button', {
		id: 'mv-monitor-toggle', class: 'deck-button', type: 'button',
		title: '显示或隐藏右侧监视 / 波形面板',
		'aria-controls': 'monitor-host',
		onclick: () => { setMonitorOpen(!monitorOpen); },
	}, '隐藏监视');
	const btnControls = el('button', {
		id: 'mv-control-toggle', class: 'deck-button', type: 'button',
		title: '显示或隐藏「目标设置 / 实时参数」；收起后右侧仪表和监视图表获得更多宽度',
		'aria-expanded': 'true',
		onclick: () => { setControlsHidden(!controlsHidden); },
	}, '收起控制');
	const deckHead = el('div', { class: 'console-head' },
		el('div', { class: 'console-title' },
			el('span', { class: 'eyebrow' }, '点击表盘设目标 · 按住拖动实时调整'),
			el('h2', {}, '运动控制台')),
		el('div', { class: 'deck-actions' },
			paramsLink, monitorToggle, btnControls, modeCaption));
	const gaugeColumn = el('div', { class: 'gauge-column' },
		el('div', { class: 'cluster-top' }, statusTile, powerRing),
		gaugeStage, miniRow, readout);
	const controlColumn = el('div', { class: 'control-column' }, cardControl, liveDetails);
	const deckGrid = el('div', { class: 'instrument-grid' }, gaugeColumn, controlColumn);
	const modeButtons = MODE_TABS.map((mode) => {
		const info = MODE_VIEW[mode];
		return el('button', {
			type: 'button', class: 'mode-nav-btn', dataset: { mode },
			title: `切换到${info.label}（会同步 config.input_mode）`,
			onclick: () => { void requestMode(mode); },
		},
			el('span', { class: 'nav-glyph', html: info.icon }),
			el('span', { class: 'nav-copy' },
				el('b', {}, info.label), el('small', {}, mode.toUpperCase())));
	});
	const modeNav = el('nav', { class: 'mode-nav', id: 'mv-mode-nav', 'aria-label': '控制模式' }, modeButtons);
	root.append(el('div', { class: 'console-shell' }, deckHead, deckGrid, modeNav));

	function setMonitorOpen(open) {
		monitorOpen = !!open;
		ctrlLayout?.classList.toggle('monitor-hidden', !monitorOpen);
		monitorToggle.textContent = monitorOpen ? '隐藏监视' : '监视';
		monitorToggle.classList.toggle('active', monitorOpen);
		monitorToggle.setAttribute('aria-expanded', monitorOpen ? 'true' : 'false');
	}
	setMonitorOpen(monitorOpen);

	function setControlsHidden(hidden) {
		controlsHidden = !!hidden;
		ctrlLayout?.classList.toggle('controls-hidden', controlsHidden);
		btnControls.textContent = controlsHidden ? '展开控制' : '收起控制';
		btnControls.classList.toggle('active', controlsHidden);
		btnControls.setAttribute('aria-expanded', controlsHidden ? 'false' : 'true');
		try {
			localStorage.setItem('rmc.web.controlsHidden', controlsHidden ? '1' : '0');
		} catch { /* 隐私模式等不可写 */ }
	}
	setControlsHidden(controlsHidden);

	function updateFields() {
		const mode = modeSelect.value;
		const csp = mode === 'csp';
		const mit = mode === 'mit';
		const positional = csp || mit;
		fields.pos.style.display = positional ? '' : 'none';
		fields.jog.style.display = positional ? '' : 'none';
		fields.velLimit.style.display = csp ? '' : 'none';
		fields.velocity.style.display = mode === 'csv' ? '' : 'none';
		fields.torque.style.display = mode === 'torque' ? '' : 'none';
		fields.current.style.display = mode === 'current' ? '' : 'none';
		fields.limit.style.display = (mode === 'csp' || mode === 'csv') ? '' : 'none';
		fields.mitVelocity.style.display = mit ? '' : 'none';
		fields.mitTorque.style.display = mit ? '' : 'none';
		fields.mitKp.style.display = mit ? '' : 'none';
		fields.mitKd.style.display = mit ? '' : 'none';
		mitNote.style.display = mit ? '' : 'none';
		// 只让用户选当前模式允许的输入整形（与 ensureInputMode 的硬约束一致）
		const rule = INPUT_MODE_RULES[mode];
		for (const option of modeInput.options) {
			option.disabled = !!rule && !rule.allow.includes(Number(option.value));
		}
		modeCaption.textContent = (MODE_VIEW[mode] || { label: mode }).label;
		updateTargetHint();
	}

	function syncModeNav() {
		for (const button of modeButtons) {
			const active = button.dataset.mode === appliedMode;
			button.classList.toggle('active', active);
			button.setAttribute('aria-pressed', active ? 'true' : 'false');
		}
	}

	/**
	 * 切换/停稳过渡中锁模式导航与表盘拖动；运行中锁定输入整形下拉（换输入整形
	 * 必须先停），但模式按钮可点，点击后会先安全停稳再切换。
	 */
	function syncModeControls() {
		const switching = changingMode;
		modeSelect.disabled = switching;
		modeInput.disabled = running || changingMode;
		for (const button of modeButtons) button.disabled = switching;
		modeNav.classList.toggle('locked', switching);
		if (switching && gaugeDrag) endGaugeDrag();
	}

	// 控制模式 ↔ 输入整形必须配套：切模式时先把它改成该模式的合法值，改不动就**回退模式**
	// （宁可不让切，也不能出现"CSP 配着速度斜坡"这种"目标给了环不跟"的状态）。
	let appliedMode = modeSelect.value;

	/** 每拍给 startLoop 的目标：切模式先减速时用临时的停稳目标覆盖。 */
	function currentTarget() {
		if (stopTarget) return stopTarget;
		const target = readTarget();
		if (!target && running && session) {
			const message = targetError || '目标无效，已停止下发';
			stop();
			store.log('err', message);
			toast(message, 'err', 9000);
		}
		return target;
	}

	function makeStopTarget(mode) {
		if (!session) return null;
		const status = session.status();
		const base = { ...committed, mode };
		if (mode === 'csv') return { ...base, velocityRpm: 0 };
		if (mode === 'torque') return { ...base, torqueOut: 0 };
		if (mode === 'current') return { ...base, currentA: 0 };
		if (!Number.isFinite(status.posRad)) return null; // 位置未知时不能用旧目标冒充当前位置
		if (mode === 'csp') return { ...base, positionRev: TURNS(status.posRad) };
		if (mode === 'mit') {
			const kd = Number.isFinite(base.mitKd) ? base.mitKd : 0.2;
			if (!isMitPositionInRange(status.posRad, mitPosMaxRad())) {
				// 绝对位置超出 MIT 16 位量程。不能用 p_des 做位置保持（那会被静默夹紧成
				// ±1.9894 圈并产生巨大误差）；只保留零刚度阻尼（kd 随速度反向制动）。
				return {
					...base, positionRev: 0, mitVelocityRad: 0, mitTorqueNm: 0,
					mitKp: 0, mitKd: kd,
				};
			}
			return {
				...base, positionRev: TURNS(status.posRad), mitVelocityRad: 0, mitTorqueNm: 0,
				mitKp: Number.isFinite(base.mitKp) ? base.mitKp : 20,
				mitKd: kd,
			};
		}
		return null;
	}

	/**
	 * 切换模式前停稳：正在发帧就继续用原模式，把目标临时改成零速/零力矩/零电流
	 * （位置/MIT 则保持当前位置）；如果只是"已使能但未下发"（点过停止）而实测
	 * 速度仍 >1 RPM，也会临时启动原模式的停稳帧，避免漏掉惯性/下滑。
	 * 只有实测速度确实 <=1 RPM 才算成功；外部停止（Stop/失能/急停）会取消切换。
	 * 超时或位置未知则停止下发并失能、放弃切换；绝不带着速度直接换控制律。
	 */
	async function safeStopBeforeSwitch(gen = sessionGen) {
		const s = session;
		if (!s) return true;
		const mode = appliedMode;
		const status0 = s.status();
		const loopOn = s.loopActive();
		// 已经不在闭环、也没有在下发：设备没有控制输出，切换模式配置不会驱动电机。
		if (!running && !loopOn) return true;
		if (running && !s.running) {
			stop();
			toast('控制帧已被其他操作停止，本次模式切换已取消。', '', 6000);
			return false;
		}

		async function failSafe(message) {
			stopTarget = null;
			stop();
			if (s !== session || gen !== sessionGen) return false;
			try { await s.stopMotor(); } catch { /* 仍按失能路径更新界面 */ }
			if (s !== session || gen !== sessionGen) return false;
			setEnableUi(false);
			updateReadout();
			store.log('warn', message);
			toast(message, 'err', 9000);
			return false;
		}

		if ((mode === 'csp' || mode === 'mit') && !Number.isFinite(status0.posRad)) {
			return failSafe('当前绝对位置未知或已过期（MIT 响应会饱和）：已停止下发并失能，保持原模式。');
		}
		if (mode === 'mit' && !isMitPositionInRange(status0.posRad, mitPosMaxRad())) {
			store.log('warn', '当前位置超出 MIT 位置量程：停稳改用零刚度阻尼，不用会被夹紧的位置保持。');
		}

		// "已使能但没在下发"时如果仍在转，临时启动原模式的停稳循环。
		if (!running && status0.alive && Number.isFinite(status0.velRpm) && Math.abs(status0.velRpm) <= 1) return true;
		const myStopTarget = makeStopTarget(mode);
		if (!myStopTarget) {
			return failSafe('当前位置未知或模式不支持停稳：已停止下发并失能，保持原模式。');
		}
		stopTarget = myStopTarget;
		if (!running) {
			s.startLoop(currentTarget, Number(inRate.value) || 50);
			lastLoopOnAt = Date.now();
			setRunning(true);
		}
		const deadline = Date.now() + 8000;
		let outcome = 'timeout';
		try {
			while (Date.now() < deadline) {
				if (gen !== sessionGen || s !== session) { outcome = 'stale'; break; }
				// 外部 Stop/失能/急停会清掉 timer；这不是"已经停稳"，必须取消切换。
				if (!running || !s.running) { outcome = 'interrupted'; break; }
				const status = s.status();
				if (status.alive && Number.isFinite(status.velRpm) && Math.abs(status.velRpm) <= 1) {
					outcome = 'stopped';
					break;
				}
				await new Promise((resolve) => setTimeout(resolve, 50));
			}
		} finally {
			if (stopTarget === myStopTarget) stopTarget = null;
		}
		if (outcome === 'stopped') {
			if (gen !== sessionGen || s !== session) return false;
			stop();
			return true;
		}
		if (outcome === 'stale') return false;
		if (outcome === 'interrupted') {
			if (gen !== sessionGen || s !== session) return false;
			stop();
			store.log('warn', '模式切换已取消：停稳过程中停止了下发，保持原模式');
			toast('模式切换已取消：停稳过程中停止了下发，保持原模式。'
				+ '需要切换请确认电机停稳后重试。', '', 7000);
			return false;
		}
		return failSafe('电机没有及时停稳：已停止下发并失能，请检查负载后重试。');
	}

	async function changeMode(wanted) {
		if (changingMode) {
			modeSelect.value = appliedMode;
			updateFields();
			return;
		}
		if (wanted === appliedMode) {
			modeSelect.value = appliedMode;
			updateFields();
			syncModeNav();
			return;
		}
		const gen = sessionGen;
		const previousMode = appliedMode;
		changingMode = true;
		syncModeControls();
		refreshRunButtons();
		refreshPrimaryButton();
		let applied = false;
		try {
			// 首次配置还没读回时先等同一个 load Promise，避免双重 load 和半初始化切换。
			if (session && loadPromise && !rangesLoaded) {
				const loaded = await loadPromise;
				if (gen !== sessionGen) return;
				if (!loaded && !rangesLoaded) return;
			}
			if (gen !== sessionGen) return;
			if (session) {
				const stopped = await safeStopBeforeSwitch(gen);
				if (gen !== sessionGen || !stopped) return;
			}
			modeSelect.value = wanted;
			updateFields();                       // 先让字段跟着切，失败再退回去
			const ok = await ensureInputMode(wanted, { strict: true });
			if (gen !== sessionGen || !ok) return;
			appliedMode = wanted;
			modeSelect.value = wanted;
			updateFields();
			syncModeNav();
			await applyModeDefaults(wanted);
			if (gen !== sessionGen) return;
			applied = true;
		} finally {
			if (gen === sessionGen) {
				if (!applied) {
					appliedMode = previousMode;
					modeSelect.value = previousMode;
					updateFields();
					syncModeNav();
				}
				changingMode = false;
				syncModeControls();
				refreshRunButtons();
				refreshPrimaryButton();
				updateReadout();
			}
		}
	}
	function requestMode(wanted) {
		const gen = sessionGen;
		return changeMode(wanted).catch((error) => {
			if (gen !== sessionGen) return;
			store.log('err', '切换控制模式失败：' + (error && error.message ? error.message : String(error)));
			toast('切换控制模式失败：' + (error && error.message ? error.message : String(error)), 'err', 8000);
		});
	}
	modeSelect.addEventListener('change', () => { void requestMode(modeSelect.value); });
	inPosition.addEventListener('input', () => {
		positionTargetTouched = true;
		positionEditVersion++;
		pendingPositionSeed = false;
		updateTargetHint();
	});
	// 运行中改任何输入都立即生效：下发循环每拍调用 readTarget() 重新读界面
	inRate.addEventListener('change', () => {
		if (running && session) session.startLoop(currentTarget, Number(inRate.value) || 50);
	});
	updateFields();
	syncModeNav();
	syncModeControls();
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
		positionRev: 0, velLimitRpm: 30, velocityRpm: 0,
		torqueOut: 0, currentA: 0, curLimitA: 4,
		mitVelocityRad: 0, mitTorqueNm: 0, mitKp: 20, mitKd: 0.2,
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
			? `${pending} 个输入框还没生效：按回车或点别处（失焦）后下发，Esc 取消`
			: '目标/限幅输入框：回车或点别处（失焦）后生效，Esc 恢复已生效值';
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
			if (key === 'positionRev' && modeSelect.value === 'mit' && session) {
				const error = mitTargetError(value);
				if (error) {
					if (Number.isFinite(committed[key])) input.value = String(committed[key]);
					refreshPending();
					toast(error, 'err', 9000);
					return;
				}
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
			if (event.key === 'Escape') {
				event.preventDefault();
				if (Number.isFinite(committed[key])) input.value = String(committed[key]);
				refreshPending();
				input.blur();
				return;
			}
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
	bindTarget(inMitVelocity, 'mitVelocityRad', (text) => parseNum(text));
	bindTarget(inMitTorque, 'mitTorqueNm', (text) => parseNum(text));
	bindTarget(inMitKp, 'mitKp', (text) => parseNum(text, { min: 0 }));
	bindTarget(inMitKd, 'mitKd', (text) => parseNum(text, { min: 0 }));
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
		targetError = '';
		if ((mode === 'csp' || mode === 'mit') && !Number.isFinite(committed.positionRev)) {
			targetError = '目标位置不是数字';
			return null;
		}
		if (mode === 'mit'
			&& ['mitVelocityRad', 'mitTorqueNm', 'mitKp', 'mitKd']
				.some((key) => !Number.isFinite(committed[key]))) {
			targetError = 'MIT 目标参数不是数字';
			return null;
		}
		if (mode === 'mit') {
			const error = mitTargetError(committed.positionRev);
			if (error) {
				targetError = error;
				return null;
			}
		}
		return { mode, ...committed };
	}

	/**
	 * 控制模式与输入整形必须配套：不配套时改成该模式的默认合法值。
	 * `strict` 时要求**设备真的接受**了这个值（读回也在允许集里），否则返回 false，
	 * 调用方（切模式）据此回退模式——宁可不让切，也不留下不匹配的组合。
	 */
	async function ensureInputMode(mode, { strict = false } = {}) {
		const currentDevice = device;
		const gen = sessionGen;
		const rule = INPUT_MODE_RULES[mode];
		if (!rule) return true;
		const pick = pickInputMode(mode, appliedInputMode);
		if (!pick || !pick.changed) return true;
		const wanted = pick.value;
		if (!currentDevice) {
			// 还没连设备：只能改界面。这是能做到的全部，算成功（真正的配对检查在
			// enable()/run() 里，那时一定已经有 device）。
			setInputModeValue(wanted);
			return true;
		}
		try {
			const readBack = Number(await currentDevice.write('config.input_mode', wanted));
			if (gen !== sessionGen || currentDevice !== device) return false;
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
			if (gen !== sessionGen || currentDevice !== device) return false;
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

	function mitPosMaxRad() {
		const value = Number(session?.ranges?.posMax);
		return Number.isFinite(value) && value > 0 ? value : NaN;
	}

	/** 返回 MIT 位置目标不合法的原因；空串表示可下发（不再让 packMitCmd 静默 clamp）。 */
	function mitTargetError(positionRev) {
		const rev = Number(positionRev);
		const maxRad = mitPosMaxRad();
		if (!Number.isFinite(rev)) return 'MIT 目标位置不是数字';
		if (!Number.isFinite(maxRad)) return 'MIT 位置量程尚未读回，不能下发';
		if (!isMitPositionInRange(rev * 2 * Math.PI, maxRad)) {
			return `MIT 目标位置 ${rev.toFixed(4)} 圈超出线上量程 ±${(maxRad / (2 * Math.PI)).toFixed(4)} 圈，`
				+ '未下发；请修改目标、增大 config.p_max 或改用 CSP。';
		}
		return '';
	}

	function mitCurrentPositionError(posRad) {
		const maxRad = mitPosMaxRad();
		if (!Number.isFinite(posRad)) return 'MIT 当前绝对位置未知；不能用饱和/过期的位置作为 MIT 目标';
		if (!Number.isFinite(maxRad)) return 'MIT 位置量程尚未读回，不能设置目标';
		if (!isMitPositionInRange(posRad, maxRad)) {
			return `当前位置 ${TURNS(posRad).toFixed(4)} 圈超出 MIT 可表达范围 ±${(maxRad / (2 * Math.PI)).toFixed(4)} 圈；`
				+ '不能把它设为 MIT 目标。请切回 CSP 把关节移到范围内，或增大 config.p_max。';
		}
		return '';
	}

	function updateTargetHint() {
		const status = session ? session.status() : null;
		const target = parseNum(inPosition.value, { min: null });
		if (!status || !Number.isFinite(status.posRad)) {
			if (status?.posStale) {
				posHint.textContent = '绝对位置反馈已过期，且当前响应的位置字段饱和，不能当作多圈位置使用';
				posHint.className = 'hint warn';
			} else {
				posHint.textContent = '';
				posHint.className = 'hint';
			}
			return;
		}
		const here = TURNS(status.posRad);
		const deltaRad = RAD(target - here);
		if (appliedMode === 'mit') {
			const maxRad = mitPosMaxRad();
			if (Number.isFinite(maxRad) && !isMitPositionInRange(status.posRad, maxRad)) {
				posHint.textContent = `当前位置 ${here.toFixed(4)} 圈超出 MIT 可表达范围 ±${(maxRad / (2 * Math.PI)).toFixed(4)} 圈；`
					+ '不会自动把该位置设为目标，请改用 CSP 或增大 config.p_max';
				posHint.className = 'hint warn';
				return;
			}
			if (Number.isFinite(target) && Number.isFinite(maxRad) && !isMitPositionInRange(target * 2 * Math.PI, maxRad)) {
				posHint.textContent = `MIT 位置目标须在 ±${(maxRad / (2 * Math.PI)).toFixed(4)} 圈内`
					+ `（当前目标 ${target.toFixed(4)} 圈）；超出会被拒绝，不会静默夹紧`;
				posHint.className = 'hint warn';
				return;
			}
		}
		if (!Number.isFinite(target)) {
			posHint.textContent = '目标非法';
			posHint.className = 'hint warn';
			return;
		}
		posHint.textContent = `当前 ${here.toFixed(4)} 圈，差 ${deltaRad >= 0 ? '+' : ''}${deltaRad.toFixed(3)} rad`
			+ `（${(deltaRad * 180 / Math.PI).toFixed(1)}°）`;
		posHint.className = Math.abs(deltaRad) > RAD(5) ? 'warn' : 'hint';
	}

	// ---- 主表盘直接设目标 --------------------------------------------------
	// 点击表盘直接写入当前模式的已提交目标；按住拖动时指针移过多少角度，目标
	// 就实时改多少（位置/MIT 会按圈数累计，转过满圈也不会卡在 ±180°）。运行中
	// 也生效，下一拍（默认 20 ms）控制帧直接使用新目标；切换模式的过渡期禁用。
	function gaugeAngleAt(event) {
		const rect = mainCanvas.getBoundingClientRect();
		const centerX = rect.left + rect.width / 2;
		const centerY = rect.top + rect.height * GAUGE_CENTER_Y;
		return Math.atan2(event.clientY - centerY, event.clientX - centerX);
	}

	function gaugeRatioAt(angle) {
		let delta = angle - (135 * Math.PI / 180);
		while (delta < 0) delta += Math.PI * 2;
		while (delta >= Math.PI * 2) delta -= Math.PI * 2;
		if (delta > GAUGE_SWEEP + 1e-6) return null; // 表盘底部 90° 缺口不是刻度
		return delta / GAUGE_SWEEP;
	}

	function gaugeBindingForMode(mode) {
		if (mode === 'csp' || mode === 'mit') {
			return { input: inPosition, key: 'positionRev', digits: 4, positional: true };
		}
		if (mode === 'csv') return { input: inVelocity, key: 'velocityRpm', digits: 1, positional: false };
		if (mode === 'torque') return { input: inTorque, key: 'torqueOut', digits: 2, positional: false };
		if (mode === 'current') return { input: inCurrent, key: 'currentA', digits: 2, positional: false };
		return null;
	}

	function endGaugeDrag(event) {
		if (!gaugeDrag) return;
		if (event && Number.isFinite(event.pointerId) && event.pointerId !== gaugeDrag.pointerId) return;
		const drag = gaugeDrag;
		gaugeDrag = null;
		gaugeStage.classList.remove('dragging');
		try { mainCanvas.releasePointerCapture(drag.pointerId); } catch { /* 已释放 */ }
	}

	function onGaugePointerDown(event) {
		if (changingMode || event.button !== 0 || !session) return;
		// 表盘点击会抢走焦点；先把正在编辑的输入框失焦提交（或非法回退），
		// 免得随后的 change 把刚设好的表盘目标又覆盖回去。
		const active = document.activeElement;
		if (active && active !== document.body && typeof active.blur === 'function') active.blur();
		const angle = gaugeAngleAt(event);
		const ratio = gaugeRatioAt(angle);
		const binding = gaugeBindingForMode(appliedMode);
		if (ratio === null || !binding) return;
		const range = { min: gaugeDragRange.min, max: gaugeDragRange.max };
		const raw = range.min + ratio * (range.max - range.min);
		let startValue;
		let mitLimitTurns = null;
		if (binding.positional) {
			const status = session.status();
			if (!Number.isFinite(status.posRad)) {
				toast('当前绝对位置未知（反馈过期或已饱和），不能用表盘设目标；请先确认位置反馈。', 'err', 9000);
				return;
			}
			const hereTurns = TURNS(status.posRad);
			const maxRad = mitPosMaxRad();
			if (appliedMode === 'mit' && Number.isFinite(maxRad) && !isMitPositionInRange(status.posRad, maxRad)) {
				toast(`当前位置 ${hereTurns.toFixed(4)} 圈超出 MIT 位置量程 ±${(maxRad / (2 * Math.PI)).toFixed(4)} 圈，`
					+ '不能用表盘设目标；请改用 CSP 或增大 config.p_max。', 'err', 9000);
				return;
			}
			const desiredTurns = raw / 360;
			startValue = Number((desiredTurns + Math.round(hereTurns - desiredTurns)).toFixed(binding.digits));
			if (appliedMode === 'mit' && Number.isFinite(maxRad)) {
				mitLimitTurns = maxRad / (2 * Math.PI);
				startValue = Number(clamp(startValue, -mitLimitTurns, mitLimitTurns).toFixed(binding.digits));
			}
			positionTargetTouched = true;
			positionEditVersion++;
			pendingPositionSeed = false;
		} else {
			startValue = Number(clamp(raw, range.min, range.max).toFixed(binding.digits));
		}
		const drag = {
			pointerId: event.pointerId, mode: appliedMode, ...binding, range, startValue,
			lastAngle: angle, totalAngle: 0, mitLimitTurns,
		};
		gaugeDrag = drag;
		setTargetField(drag.input, drag.key, startValue, drag.digits);
		updateTargetHint();
		updateReadout();
		try { mainCanvas.setPointerCapture(event.pointerId); } catch { /* 浏览器不支持捕获也可拖 */ }
		gaugeStage.classList.add('dragging');
		event.preventDefault();
	}

	function onGaugePointerMove(event) {
		if (!gaugeDrag || event.pointerId !== gaugeDrag.pointerId) return;
		const drag = gaugeDrag;
		const angle = gaugeAngleAt(event);
		let delta = angle - drag.lastAngle;
		while (delta > Math.PI) delta -= 2 * Math.PI;
		while (delta < -Math.PI) delta += 2 * Math.PI;
		drag.lastAngle = angle;
		drag.totalAngle += delta;
		const deltaValue = drag.totalAngle / GAUGE_SWEEP * (drag.range.max - drag.range.min);
		let value = drag.startValue + (drag.positional ? deltaValue / 360 : deltaValue);
		if (!drag.positional) value = clamp(value, drag.range.min, drag.range.max);
		if (drag.mitLimitTurns !== null) value = clamp(value, -drag.mitLimitTurns, drag.mitLimitTurns);
		value = Number(value.toFixed(drag.digits));
		if (value !== committed[drag.key]) {
			setTargetField(drag.input, drag.key, value, drag.digits);
			updateTargetHint();
			updateReadout();
		}
		event.preventDefault();
	}

	mainCanvas.addEventListener('pointerdown', onGaugePointerDown);
	mainCanvas.addEventListener('pointermove', onGaugePointerMove);
	mainCanvas.addEventListener('pointerup', endGaugeDrag);
	mainCanvas.addEventListener('pointercancel', endGaugeDrag);
	mainCanvas.addEventListener('lostpointercapture', endGaugeDrag);

	// ---- 生命周期 ----------------------------------------------------------
	function teardown() {
		// 让旧会话尚未完成的 load / seed / 切换 / 轮询全部失效，不能碰新会话的 UI。
		sessionGen++;
		if (pollTimer) clearInterval(pollTimer);
		pollTimer = null;
		stopAuxPolling();
		stopPositionPolling();
		if (gaugeDrag) {
			const drag = gaugeDrag;
			gaugeDrag = null;
			gaugeStage.classList.remove('dragging');
			try { mainCanvas.releasePointerCapture(drag.pointerId); } catch { /* 已释放 */ }
		}
		aux = { vbus: NaN, power: NaN, torque: NaN };
		auxBusy = false;
		posBusy = false;
		loadPromise = null;
		const oldSession = session;
		session = null;
		oldSession?.dispose();
		if (ctx.motionSession) ctx.motionSession = null;
		rangesLoaded = false;
		defaultsPending = false;
		changingMode = false;
		primaryBusy = false;
		stopTarget = null;
		targetError = '';
		pendingPositionSeed = false;
		positionTargetTouched = false;
		positionEditVersion++;
		liveRows = new Map();
		liveGrid.innerHTML = '';
		running = false;
		setRunning(false);
		setEnableUi(false);
		lastLoopOnAt = 0;
		sentHint.textContent = '';
		for (const node of Object.values(metricNodes)) node.textContent = '—';
		rangeLabel.textContent = '尚未读取配置。';
		updateReadout();
	}

	function setup() {
		sessionGen++;
		device = store.device;
		if (!device) {
			updateReadout();
			return;
		}
		session = new MotionSession(store.bus, device.node, { log: store.log });
		defaultsPending = true;
		// 顶栏的全局急停在 main.js 里，需要能停掉本地控制循环（否则按了急停
		// 50 Hz 帧还在往总线上灌）。
		ctx.motionSession = session;
		pollTimer = setInterval(() => {
			updateReadout();
			updateTargetHint();
		}, 150);
		load();
		buildLiveParams();
		startAuxPolling();
		startPositionPolling();
		updateReadout();
	}

	function stopAuxPolling() {
		if (auxTimer) clearInterval(auxTimer);
		auxTimer = null;
	}

	function startAuxPolling() {
		stopAuxPolling();
		aux = { vbus: NaN, power: NaN, torque: NaN };
		pollAux();
		auxTimer = setInterval(pollAux, 400);
	}

	function stopPositionPolling() {
		if (posTimer) clearInterval(posTimer);
		posTimer = null;
	}

	function startPositionPolling() {
		stopPositionPolling();
		pollPosition();
		posTimer = setInterval(pollPosition, 100);
	}

	/**
	 * 绝对位置不能只看 MIT 0x00 响应：它的 16 位 pos 字段在 p_max=0 时只有
	 * ±12.5 rad（±1.9894 圈），转几圈就饱和。这里 100 ms 读一次无饱和的
	 * telemetry.position（输出轴 float rad），交给 MotionSession 覆盖反馈位置，
	 * 表盘、播种、差角提示和安全停稳全部使用这个真实多圈位置。
	 */
	async function pollPosition() {
		if (posBusy || !device || !session || !root.isConnected || root.offsetParent === null
			|| document.visibilityState === 'hidden') return;
		const polledDevice = device;
		const polledSession = session;
		const gen = sessionGen;
		posBusy = true;
		try {
			const value = Number(await polledDevice.readOptional('telemetry.position'));
			if (gen === sessionGen && device === polledDevice && session === polledSession && Number.isFinite(value)) {
				polledSession.setMeasuredPosition(value);
			}
		} finally {
			// teardown 已重置 busy；旧会话的 finally 不能清掉新会话占用的 busy。
			if (gen === sessionGen) posBusy = false;
		}
	}

	/**
	 * 辅助遥测低频补采：母线电压/机械功率/输出转矩不在 Classic 心跳里。
	 * 只读端点，不参与控制下发；单调串行 + busy 守卫，避免占用总线事务。
	 */
	async function pollAux() {
		// 不在控制台标签或浏览器后台时别发端点请求，尤其不能干扰固件升级的时序。
		if (auxBusy || !device || !session || !root.isConnected || root.offsetParent === null
			|| document.visibilityState === 'hidden') return;
		auxBusy = true;
		const polledDevice = device;
		const polledSession = session;
		const gen = sessionGen;
		try {
			const vbus = await polledDevice.readOptional('telemetry.v_bus');
			const power = await polledDevice.readOptional('telemetry.mechanical_power');
			const torque = await polledDevice.readOptional('telemetry.torque');
			if (gen !== sessionGen || device !== polledDevice || session !== polledSession) return;
			aux.vbus = vbus === undefined ? NaN : Number(vbus);
			aux.power = power === undefined ? NaN : Number(power);
			aux.torque = torque === undefined ? NaN : Number(torque);
		} finally {
			if (gen === sessionGen) auxBusy = false;
		}
	}

	/** MIT 帧是 12/16 位量化，输入框的 bounds 按设备实际线上量程收口。 */
	function applyMitInputLimits(ranges) {
		const bounds = [
			[inMitVelocity, 'mitVelocityRad', -ranges.mitVelMax, ranges.mitVelMax],
			[inMitTorque, 'mitTorqueNm', -ranges.tauMax, ranges.tauMax],
			[inMitKp, 'mitKp', 0, ranges.kpMax],
			[inMitKd, 'mitKd', 0, ranges.kdMax],
		];
		for (const [input, key, min, max] of bounds) {
			input.min = String(min);
			input.max = String(max);
			const wanted = Number(input.value);
			const value = Number.isFinite(wanted) ? wanted : committed[key];
			const clamped = Math.min(max, Math.max(min, value));
			if (clamped !== value) {
				input.value = String(clamped);
				committed[key] = clamped;
			}
		}
		refreshPending();
	}

	/** 读取配置；同一会话的并发调用共用同一个 Promise，避免重复读/重复播种。 */
	function load() {
		if (!session || !device) {
			toast('先选择节点', 'err');
			return Promise.resolve(false);
		}
		if (loadPromise) return loadPromise;
		const currentSession = session;
		const currentDevice = device;
		const gen = sessionGen;
		const stillCurrent = () => gen === sessionGen && currentSession === session && currentDevice === device;
		const promise = (async () => {
			try {
				const ranges = await currentSession.loadRanges(currentDevice);
				if (!stillCurrent()) return false;
				rangesLoaded = true;
				applyMitInputLimits(ranges);
				inLimit.value = String(Math.min(Number(inLimit.value) || 4, ranges.iMax || 12));
				commitAll();
				const softMax = Number(await currentDevice.readOptional('config.p_max'));
				const softMin = Number(await currentDevice.readOptional('config.p_min'));
				if (!stillCurrent()) return false;
				const limited = Number.isFinite(softMax) && Number.isFinite(softMin) && softMax > softMin;
				rangeLabel.textContent = limited
					? `软限位 ${Number.isFinite(softMin) ? softMin.toFixed(2) : '?'}..${softMax.toFixed(2)} rad`
						+ `（${TURNS(softMin).toFixed(2)}..${TURNS(softMax).toFixed(2)} 圈）；`
						+ `速度上限 ${ranges.iMax} A / ${ranges.velMax} rad/s`
					: `软限位关闭（p_max/p_min = 0，行程不限）；电流 ${ranges.iMax} A，GR=${ranges.gr}`;
				rangeLabel.className = limited ? 'hint' : 'hint warn';
				// 首次自动默认值不能覆盖用户在加载期间已经输入的目标。
				if (defaultsPending) await applyModeDefaults(appliedMode, { automatic: true });
				if (!stillCurrent()) return false;
				await readLiveParams();
				return stillCurrent();
			} catch (error) {
				if (stillCurrent()) toast('读取配置失败：' + error.message, 'err');
				return false;
			}
		})();
		loadPromise = promise;
		const clear = () => { if (loadPromise === promise) loadPromise = null; };
		promise.then(clear, clear);
		return promise;
	}

	function setTargetField(input, key, value, digits = 4) {
		const text = value === 0 ? '0' : Number(value).toFixed(digits);
		input.value = text;
		committed[key] = Number(text);
		refreshPending();
	}

	/**
	 * 读取当前反馈位置并写入「目标位置」。优先读 telemetry.position 端点（不依赖
	 * 心跳/上一次 MIT 响应是否已到），读不到再退回会话里的最后一帧。
	 */
	async function seedTarget(notify) {
		const currentSession = session;
		const currentDevice = device;
		const gen = sessionGen;
		const editVersion = positionEditVersion;
		if (!currentSession || !currentDevice) {
			if (notify) toast('先选择总线节点', 'err');
			return false;
		}
		let posRad = NaN;
		// status() 优先用 300 ms 内新鲜的 telemetry.position（无饱和绝对位置）；
		// 尚未到/过期时先等一小会，再直接读一次端点。
		let cached = currentSession.status();
		for (let i = 0; i < 6 && gen === sessionGen && currentSession === session; i++) {
			if (cached.alive && Number.isFinite(cached.posRad)) break;
			await new Promise((resolve) => setTimeout(resolve, 50));
			cached = currentSession.status();
		}
		if (gen !== sessionGen || currentSession !== session || currentDevice !== device) return false;
		if (cached.alive && Number.isFinite(cached.posRad)) posRad = cached.posRad;
		if (!Number.isFinite(posRad) && currentDevice.byName?.has('telemetry.position')) {
			try {
				const value = await currentDevice.readOptional('telemetry.position');
				const number = Number(value);
				if (gen !== sessionGen || currentSession !== session || currentDevice !== device) return false;
				if (Number.isFinite(number)) posRad = number;
			} catch { /* 退回缓存反馈 */ }
		}
		if (gen !== sessionGen || currentSession !== session || currentDevice !== device) return false;
		if (!Number.isFinite(posRad)) {
			posRad = currentSession.status().posRad;
		}
		if (!Number.isFinite(posRad)) {
			if (notify) toast('还没有反馈位置（先使能或等心跳）', 'err');
			return false;
		}
		// 等待端点读取期间用户可能已经手动改了目标；自动播种不能覆盖更新的输入。
		if (editVersion !== positionEditVersion) return false;
		const turns = TURNS(posRad);
		if (appliedMode === 'mit') {
			const error = mitCurrentPositionError(posRad);
			if (error) {
				if (notify) {
					toast(error, 'err', 9000);
					store.log('warn', error);
				}
				return false;
			}
		}
		setTargetField(inPosition, 'positionRev', turns, 4);
		positionTargetTouched = false;
		pendingPositionSeed = false;
		if (notify) {
			toast(`已读取当前反馈位置：${turns.toFixed(4)} 圈，并把目标设到这里`, 'ok', 3500);
			store.log('info', `目标位置已同步到当前反馈 ${turns.toFixed(4)} 圈`);
		}
		updateTargetHint();
		return true;
	}

	/**
	 * 切换模式后的安全默认：速度/力矩/电流置 0，位置/MIT 目标播种到当前位置。
	 * automatic=true 是首次加载：用户在加载期间已经编辑的位置目标必须保留。
	 */
	async function applyModeDefaults(mode, { automatic = false } = {}) {
		pendingPositionSeed = false;
		defaultsPending = false;
		if (mode === 'csv') {
			setTargetField(inVelocity, 'velocityRpm', 0, 1);
		} else if (mode === 'torque') {
			setTargetField(inTorque, 'torqueOut', 0, 2);
		} else if (mode === 'current') {
			setTargetField(inCurrent, 'currentA', 0, 2);
		} else if (mode === 'csp' || mode === 'mit') {
			if (automatic && positionTargetTouched) {
				pendingPositionSeed = false;
			} else {
				positionTargetTouched = false;
				pendingPositionSeed = true;
				const seeded = await seedTarget(false);
				if (!seeded) {
					const status = session?.status();
					const outOfRange = mode === 'mit' && status && Number.isFinite(status.posRad)
						&& !isMitPositionInRange(status.posRad, mitPosMaxRad());
					pendingPositionSeed = !outOfRange;
					if (outOfRange) {
						const message = mitCurrentPositionError(status.posRad);
						store.log('warn', message);
						toast(message, 'err', 9000);
					}
				}
			}
		}
		if (mode === 'mit') {
			setTargetField(inMitVelocity, 'mitVelocityRad', 0, 2);
			setTargetField(inMitTorque, 'mitTorqueNm', 0, 2);
		}
		refreshPending();
		updateTargetHint();
	}

	function setRunning(on) {
		running = on;
		btnRun.classList.toggle('primary', !on);
		refreshRunButtons();
		refreshPrimaryButton();
		syncModeControls();
	}

	/** 使能/失能 + 运行/停止的按钮状态，全部由"设备是否在闭环"驱动。 */
	function setEnableUi(enabled) {
		btnEnable.disabled = !!enabled;
		btnDisable.disabled = !enabled;
		// 亮的那一个是"下一步该按的"：未使能时亮「使能」，已使能时亮「失能」
		btnEnable.classList.toggle('primary', !enabled);
		btnDisable.classList.toggle('primary', !!enabled);
		refreshRunButtons(enabled);
		refreshPrimaryButton(enabled);
	}

	function refreshRunButtons(enabled = null) {
		const loopOn = enabled === null
			? (session ? session.loopActive() : false)
			: enabled;
		btnRun.disabled = running || !loopOn || changingMode;
		btnStop.disabled = !running;
	}

	/**
	 * 大表盘中心键：未运行时「运行」（必要时先使能），运行时「停止下发」。
	 * 失能不合并进一键流程；仍由手动步进或设备故障/断线自动处理。
	 */
	function refreshPrimaryButton(loopOn = null) {
		if (!session) {
			btnPrimary.disabled = true;
			btnPrimary.dataset.action = 'none';
			primaryLabel.textContent = '未连接';
			btnPrimary.title = '先选择总线节点并等待描述符下载完成';
			return;
		}
		btnPrimary.disabled = primaryBusy || changingMode;
		const action = running ? 'stop' : 'run';
		btnPrimary.dataset.action = action;
		primaryLabel.textContent = running ? '停止' : '运行';
		btnPrimary.title = running
			? '停止下发控制帧（不自动失能）'
			: '使能电机（如尚未使能）并开始下发当前模式的控制帧；目标仍按回车/失焦提交';
	}

	async function primaryAction() {
		if (!session) {
			toast('先选择总线节点并等待描述符下载完成', 'err');
			return;
		}
		if (changingMode) {
			toast('正在切换控制模式，请稍候。', '', 3500);
			return;
		}
		if (primaryBusy) return;
		const s = session;
		const gen = sessionGen;
		primaryBusy = true;
		refreshPrimaryButton();
		try {
			if (running) stop();
			else {
				if (!session.loopActive()) {
					const ok = await enable();
					if (gen !== sessionGen || s !== session || !ok) return;
				}
				await run();
			}
		} catch (error) {
			if (gen === sessionGen) {
				store.log('err', '操作失败：' + (error && error.message ? error.message : String(error)));
				toast('操作失败：' + (error && error.message ? error.message : String(error)), 'err', 8000);
			}
		} finally {
			if (gen === sessionGen) {
				primaryBusy = false;
				updateReadout();
			}
		}
	}

	async function enable() {
		const s = session;
		if (!s) return false;
		const gen = sessionGen;
		if (!rangesLoaded) {
			const loaded = await load();
			if (gen !== sessionGen || s !== session) return false;
			if (!loaded && !rangesLoaded) return false;
		}
		btnEnable.disabled = true;
		btnDisable.disabled = true;
		try {
			const result = await s.enable();
			if (gen !== sessionGen || s !== session) return false;
			toast(result.message, result.ok ? 'ok' : 'err', result.ok ? 3500 : 9000);
			store.log(result.ok ? 'info' : 'warn', '使能：' + result.message);
			setEnableUi(result.ok);
			if (result.ok) {
				await ensureInputMode(modeSelect.value);
				if (gen !== sessionGen || s !== session) return false;
			}
			return result.ok;
		} finally {
			if (gen === sessionGen && s === session && !s.enabled) setEnableUi(s.enabledFeedback());
		}
	}

	async function disable() {
		const s = session;
		const gen = sessionGen;
		stop();
		if (!s) return;
		await s.stopMotor();
		if (gen !== sessionGen || s !== session) return;
		setEnableUi(false);
		toast('已请求失能（STOP → MENU_MODE）', 'ok');
	}

	async function run() {
		const s = session;
		if (!s) return;
		const gen = sessionGen;
		if (changingMode) {
			toast('正在切换控制模式，请稍候。', '', 3500);
			return;
		}
		if (!s.loopActive()) {
			toast('先使能再运行', 'err');
			return;
		}
		// 点「运行」会把焦点从输入框移走（change 已提交），这里再兜一次：
		// 键盘触发/程序化点击时也保证用的是界面上看到的值。
		commitAll();
		const mode = modeSelect.value;
		const target = readTarget();
		if (!target) {
			toast(targetError || (mode === 'mit' ? 'MIT 目标参数不是数字' : '目标位置不是数字'), 'err', 9000);
			return;
		}
		if (mode === 'csp' || mode === 'mit') {
			const status = session.status();
			if (!Number.isFinite(status.posRad)) {
				toast('当前绝对位置未知（反馈已过期，或响应位置已饱和）：不能启动位置/MIT 控制。'
					+ '请等 telemetry.position 恢复后再试。', 'err', 9000);
				return;
			}
			if (mode === 'mit' && !isMitPositionInRange(status.posRad, mitPosMaxRad())) {
				toast(mitCurrentPositionError(status.posRad), 'err', 9000);
				return;
			}
			const delta = RAD(target.positionRev - TURNS(status.posRad));
			if (Math.abs(delta) > RAD(20)) {
				const ok = confirmDanger(`目标离当前位置 ${delta.toFixed(1)} rad（${(delta * 180 / Math.PI).toFixed(0)}°），`
					+ (mode === 'csp' ? `按 ${target.velLimitRpm} RPM 要跑很久。` : 'MIT 会按 kp/kd 把关节拉过去。')
					+ '\n\n位置是绝对的（原点由 action.zero 决定）。\n继续？');
				if (!ok || gen !== sessionGen || s !== session) return;
			}
		}
		if (!(await ensureInputMode(mode))) return;
		if (gen !== sessionGen || s !== session) return;
		if (changingMode || modeSelect.value !== mode) return;
		// 传函数而不是快照：运行中改目标/限幅，下一拍就生效
		s.startLoop(currentTarget, Number(inRate.value) || 50);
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
		const s = session;
		if (!s) return;
		const gen = sessionGen;
		await s.estop();
		if (gen !== sessionGen || s !== session) return;
		setRunning(false);
		toast('已广播急停（0xC0）', 'err', 8000);
	}

	function dashNumber(value, digits) {
		if (!Number.isFinite(value)) return '—';
		const abs = Math.abs(value);
		if (abs >= 1000) return value.toFixed(0);
		const tiny = 0.5 * (10 ** -digits);
		return (abs < tiny ? 0 : value).toFixed(digits);
	}

	function showDashNumber(value, digits, unit) {
		return `${dashNumber(value, digits)} ${unit}`;
	}

	function resetGauges() {
		const title = (MODE_VIEW[modeSelect.value] || { label: '控制' }).label;
		mainGauge.update({
			min: -100, max: 100, value: NaN, target: NaN, title,
			valueText: '—', targetText: '等待设备反馈',
			ariaLabel: `${title}：无反馈`,
		});
		for (const item of Object.values(mini)) {
			item.gauge.update({ min: -100, max: 100, value: NaN, target: NaN, ariaLabel: '无反馈' });
			item.value.textContent = '—';
		}
	}

	function updateDeck(status, loopOn) {
		const mode = appliedMode;
		const info = MODE_VIEW[mode] || { label: mode };
		const ranges = session?.ranges || {};
		const gr = Number.isFinite(ranges.gr) && ranges.gr > 0 ? ranges.gr : 1;
		const kt = Number.isFinite(ranges.kt) ? ranges.kt : 0;
		const velMaxRpm = (Number.isFinite(ranges.velMax) && ranges.velMax > 0 ? ranges.velMax : 30)
			* 60 / (2 * Math.PI);
		const tauMax = Number.isFinite(ranges.tauMax) && ranges.tauMax > 0 ? ranges.tauMax : 5;
		const torqueComputed = Number.isFinite(status.current) && kt > 0
			? status.current * kt * gr : NaN;
		const torqueOut = Number.isFinite(aux.torque) ? aux.torque : torqueComputed;
		const turns = Number.isFinite(status.posRad) ? TURNS(status.posRad) : NaN;
		const targetRev = committed.positionRev;
		const signedPos = wrapSignedDeg(turns * 360);
		const signedTarget = wrapSignedDeg(targetRev * 360);
		const mitVelRpm = committed.mitVelocityRad * 60 / (2 * Math.PI);
		const speedScale = niceCeil(Math.max(
			30, velMaxRpm, Math.abs(status.velRpm) || 0,
			Math.abs(committed.velocityRpm) || 0, Math.abs(mitVelRpm) || 0,
		));
		const torqueScale = niceCeil(Math.max(
			1, tauMax, Math.abs(torqueOut) || 0,
			Math.abs(committed.torqueOut) || 0, Math.abs(committed.mitTorqueNm) || 0,
		));
		const currentScale = niceCeil(Math.max(
			1, Number(ranges.iMax) || 12, Math.abs(status.current) || 0, Math.abs(committed.currentA) || 0,
		));

		if (mode === 'csv') {
			gaugeDragRange = { min: -speedScale, max: speedScale };
			const valueText = `实测 ${showDashNumber(status.velRpm, 1, 'RPM')}`;
			const targetText = `目标 ${showDashNumber(committed.velocityRpm, 1, 'RPM')}`;
			mainGauge.update({
				min: -speedScale, max: speedScale,
				value: status.velRpm, target: committed.velocityRpm,
				title: info.label, valueText, targetText,
				ariaLabel: `${info.label}：${valueText}，${targetText}`,
			});
		} else if (mode === 'torque') {
			gaugeDragRange = { min: -torqueScale, max: torqueScale };
			const valueText = `实测 ${showDashNumber(torqueOut, 2, 'N·m')}`;
			const targetText = `目标 ${showDashNumber(committed.torqueOut, 2, 'N·m')}`;
			mainGauge.update({
				min: -torqueScale, max: torqueScale, value: torqueOut, target: committed.torqueOut,
				title: info.label, valueText, targetText,
				ariaLabel: `${info.label}：${valueText}，${targetText}`,
			});
		} else if (mode === 'current') {
			gaugeDragRange = { min: -currentScale, max: currentScale };
			const valueText = `实测 ${showDashNumber(status.current, 2, 'A')}`;
			const targetText = `目标 ${showDashNumber(committed.currentA, 2, 'A')}`;
			mainGauge.update({
				min: -currentScale, max: currentScale, value: status.current, target: committed.currentA,
				title: info.label, valueText, targetText,
				ariaLabel: `${info.label}：${valueText}，${targetText}`,
			});
		} else {
			gaugeDragRange = { min: -180, max: 180 };
			const valueText = Number.isFinite(turns) ? `实测 ${turns.toFixed(4)} 圈` : '实测 — 圈';
			const targetText = `目标 ${targetRev.toFixed(4)} 圈`;
			mainGauge.update({
				min: -180, max: 180, value: signedPos, target: signedTarget,
				title: info.label, valueText, targetText,
				ariaLabel: `${info.label}：${valueText}（表盘角度 ${Number.isFinite(signedPos) ? signedPos.toFixed(1) : '—'}°），${targetText}`,
			});
		}

		mini.speed.gauge.update({
			min: -speedScale, max: speedScale,
			value: status.velRpm,
			target: mode === 'csv' ? committed.velocityRpm : (mode === 'mit' ? mitVelRpm : NaN),
			ariaLabel: `速度仪表：${showDashNumber(status.velRpm, 1, 'RPM')}`,
		});
		mini.speed.value.textContent = dashNumber(status.velRpm, 1);
		mini.position.gauge.update({
			min: -180, max: 180,
			value: signedPos, target: (mode === 'csp' || mode === 'mit') ? signedTarget : NaN,
			ariaLabel: `位置仪表：${Number.isFinite(turns) ? turns.toFixed(4) + ' 圈' : '无反馈'}`,
		});
		mini.position.value.textContent = dashNumber(turns, 4);
		mini.torque.gauge.update({
			min: -torqueScale, max: torqueScale,
			value: torqueOut,
			target: mode === 'torque' ? committed.torqueOut : (mode === 'mit' ? committed.mitTorqueNm : NaN),
			ariaLabel: `力矩仪表：${showDashNumber(torqueOut, 2, 'N·m')}`,
		});
		mini.torque.value.textContent = dashNumber(torqueOut, 2);

		const rawMode = status.mode ?? '—';
		metricNodes['模式'].textContent = STATUS_MODE_LABELS[rawMode] || rawMode;
		metricNodes['模式'].title = rawMode;
		metricNodes['错误'].textContent = status.err ?? '—';
		metricNodes['错误'].title = status.err ?? '';
		metricNodes['电流 A'].textContent = dashNumber(status.current, 2);
		metricNodes['电机 °C'].textContent = dashNumber(status.motTemp, 1);
		metricNodes['MOS °C'].textContent = dashNumber(status.mosTemp, 1);

		const vbus = aux.vbus;
		const power = Number.isFinite(aux.power)
			? aux.power
			: (Number.isFinite(torqueOut) && Number.isFinite(status.velRpm)
				? torqueOut * status.velRpm * Math.PI / 30 : NaN);
		powerValue.textContent = showDashNumber(power, Math.abs(power) >= 100 ? 0 : 1, 'W');
		vbusValue.textContent = showDashNumber(vbus, 1, 'V');
		const powerRatio = Number.isFinite(power) && Number.isFinite(vbus) && vbus > 0 && ranges.iMax > 0
			? Math.min(1, Math.abs(power) / (vbus * ranges.iMax)) : 0;
		powerRing.style.setProperty('--p', Number.isFinite(powerRatio) ? powerRatio.toFixed(4) : '0');

		let state = '未使能';
		let stateSub = '设备在线，等待使能';
		let stateKind = 'idle';
		if (!status.alive && !loopOn) {
			state = '无反馈';
			stateSub = '检查模式、速率或心跳';
			stateKind = 'warn';
		} else if (status.err && status.err !== 'none' && status.err !== '—') {
			state = '告警';
			stateSub = String(status.err);
			stateKind = 'err';
		} else if (changingMode) {
			state = '切换模式中';
			stateSub = running ? '先停止电机，再切换…' : '正在校准输入整形…';
			stateKind = 'warn';
		} else if (running) {
			state = '运行中';
			stateSub = `${info.label} · ${Number(inRate.value) || 50} Hz`;
			stateKind = 'run';
		} else if (loopOn) {
			state = '已使能';
			stateSub = '可启动控制帧';
			stateKind = 'ok';
		}
		statusLabel.textContent = state;
		statusSub.textContent = stateSub;
		statusLed.className = 'status-led ' + stateKind;
	}

	function updateReadout() {
		if (!session) {
			for (const node of Object.values(metricNodes)) node.textContent = '—';
			powerValue.textContent = '— W';
			vbusValue.textContent = '— V';
			powerRing.style.setProperty('--p', '0');
			statusLabel.textContent = '未连接';
			statusSub.textContent = '等待连接设备';
			statusLed.className = 'status-led idle';
			resetGauges();
			refreshPrimaryButton(false);
			return;
		}
		const status = session.status();
		if (pendingPositionSeed && !positionTargetTouched
			&& (appliedMode === 'csp' || appliedMode === 'mit')
			&& status.alive && Number.isFinite(status.posRad)) {
			if (appliedMode === 'mit' && !isMitPositionInRange(status.posRad, mitPosMaxRad())) {
				pendingPositionSeed = false;
				const message = mitCurrentPositionError(status.posRad);
				store.log('warn', message);
				toast(message, 'err', 9000);
			} else {
				setTargetField(inPosition, 'positionRev', TURNS(status.posRad), 4);
				pendingPositionSeed = false;
				updateTargetHint();
			}
		}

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
						: sent.mode === 'mit'
							? `已下发：p_des ${sent.positionRev.toFixed(4)} 圈 · v_ff ${dashNumber(sent.mitVelocityRad, 2)} rad/s`
								+ ` · kp ${dashNumber(sent.mitKp, 2)} · kd ${dashNumber(sent.mitKd, 2)}`
								+ ` · τ ${dashNumber(sent.mitTorqueNm, 2)} N·m`
							: `已下发：${sent.currentA} A`;
		} else if (!running) {
			sentHint.textContent = '';
		}
		updateDeck(status, loopOn);
		refreshPrimaryButton(loopOn);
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
		if (running || changingMode) {
			setInputModeValue(appliedInputMode);
			toast('运行中不能修改输入整形，请先停止下发。', 'err', 6500);
			return;
		}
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
		const currentDevice = device;
		if (!currentDevice) return;
		const gen = sessionGen;
		for (const [name, row] of liveRows) {
			try {
				const value = await currentDevice.read(name);
				if (gen !== sessionGen || currentDevice !== device) return;
				row.input.value = typeof value === 'number' ? String(Number(value.toPrecision(6))) : String(value);
				row.state.textContent = '';
				row.state.className = 'state';
			} catch (error) {
				if (gen !== sessionGen || currentDevice !== device) return;
				row.state.textContent = '读失败';
				row.state.className = 'state err';
			}
		}
		const mode = await currentDevice.readOptional('config.input_mode');
		if (gen !== sessionGen || currentDevice !== device) return;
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
