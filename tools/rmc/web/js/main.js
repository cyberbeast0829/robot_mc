// 入口：连接管理、节点列表、标签页、全局急停、日志。
import { Store } from './state.js';
import { el, clear, toast, setStatus, ts } from './ui/dom.js';
import { mountTree } from './ui/tree.js';
import { mountMonitor } from './ui/monitor.js';
import { mountMotion } from './ui/motion.js';
import { mountBackup } from './ui/backup.js';
import { mountFirmware } from './ui/firmware.js';
import { SlcanPort, reopenSlcan } from './core/slcan.js';
import { CyberBus } from './core/bus.js';
import { Device } from './core/device.js';
import { MockDevicePort, DEMO_PARAMS } from './core/mock.js';
import { scanBus, describeScan } from './core/scan.js';
import { CB_MSG, CB_PRI, errorFlagsText, AXIS_STATE_NAMES } from './core/cb.js';

const store = new Store();
const cache = new Map(); // node -> Device
const ctx = { store, meta: {} };

const $ = (id) => document.getElementById(id);

// ---- 节点侧栏 --------------------------------------------------------------
// 节点选择是低频操作；默认收起，把横向空间留给仪表台和图表。用户手动展开后
// 记住偏好（localStorage 不可用时只影响持久化，不影响本次切换）。
const mainEl = document.querySelector('main');
const sidePanel = $('node-side');
const btnSidebar = $('btn-sidebar');

function applySidebar(open) {
	mainEl?.classList.toggle('side-hidden', !open);
	if (sidePanel) sidePanel.hidden = !open;
	btnSidebar?.classList.toggle('active', open);
	btnSidebar?.setAttribute('aria-expanded', open ? 'true' : 'false');
	try {
		localStorage.setItem('rmc.web.nodeSidebar', open ? '1' : '0');
	} catch { /* 隐私模式等不可写 */ }
}

let sidebarOpen = false;
try {
	sidebarOpen = localStorage.getItem('rmc.web.nodeSidebar') === '1';
} catch { /* 默认收起 */ }
applySidebar(sidebarOpen);
btnSidebar?.addEventListener('click', () => {
	applySidebar(!!mainEl?.classList.contains('side-hidden'));
});

// ---- 等待遮罩 --------------------------------------------------------------
//
// 从点「连接」到节点信息显示完要走：打开串口 → SLCAN 握手 → 扫描总线（2 s）
// → 下载描述符（几十 KB 的连续帧）→ 读设备信息，实机通常 3~6 s。
// 期间用遮罩挡住误操作，并把当前阶段写出来。

const busyBox = $('busy');
const busyTitle = $('busy-title');
const busySub = $('busy-sub');
let busyWatchdog = null;

function showBusy(title, sub = '') {
	busyTitle.textContent = title;
	busySub.textContent = sub;
	busyBox.hidden = false;
	// 兜底：万一某一步永久挂住，30 s 后把遮罩撤掉，别把界面锁死
	if (busyWatchdog) clearTimeout(busyWatchdog);
	busyWatchdog = setTimeout(() => hideBusy(), 30000);
}

/** 更新阶段文字；遮罩没显示时什么都不做。 */
function setBusy(title, sub = '') {
	if (busyBox.hidden) return;
	busyTitle.textContent = title;
	busySub.textContent = sub;
}

function hideBusy() {
	if (busyWatchdog) clearTimeout(busyWatchdog);
	busyWatchdog = null;
	busyBox.hidden = true;
}

// ---- 顶部连接 --------------------------------------------------------------

const btnConnect = $('btn-connect');
const btnDemo = $('btn-demo');
const btnScan = $('btn-scan');
const btnDisconnect = $('btn-disconnect');
const selBitrate = $('sel-bitrate');
const chkFd = $('chk-fd');
const inpNode = $('inp-node');
const inpMaster = $('inp-master');
const nodeList = $('node-list');
const nodeDetail = $('node-detail');

function connectionOptions() {
	const raw = selBitrate.value;
	if (raw.includes('+')) {
		const [bitrate, dataBitrate] = raw.split('+').map(Number);
		return { bitrate, dataBitrate, fd: true };
	}
	const bitrate = Number(raw);
	const fd = chkFd.checked && bitrate >= 1000000;
	return { bitrate, dataBitrate: fd ? 5000000 : 0, fd };
}

btnConnect.addEventListener('click', () => connectSerial().catch((error) => fail(error)));

async function connectSerial() {
	if (!SlcanPort.supported) {
		toast('这个浏览器不支持 WebSerial：请用 Chrome/Edge，并确保页面是 https 或 localhost。', 'err', 12000);
		return;
	}
	let serialPort;
	try {
		serialPort = await SlcanPort.requestPort();
	} catch {
		return; // 用户取消
	}
	const options = connectionOptions();
	showBusy('正在打开适配器…', 'SLCAN 握手（V / 速率 / 打开通道）');
	setStatus(store, '打开串口…', 'busy');
	const port = new SlcanPort(serialPort, { log: store.log });
	port.onDisconnect = () => {
		store.log('err', '串口断开');
		toast('串口断开：检查 USB 线/板子是否重启', 'err', 9000);
		hideBusy();
		resetConnection('串口已断开');
	};
	try {
		await port.open(options);
	} catch (error) {
		// open() 内部已经释放了串口/reader/writer；这里再兜一次（覆盖 requestPort 之后
		// 早期失败的情况），否则同一 SerialPort 上的下一次连接会被"端口已打开"挡住。
		try { await port.close(); } catch { /* ignore */ }
		hideBusy();
		toast('打开串口失败：' + error.message, 'err', 9000);
		setStatus(store, '未连接', 'idle');
		return;
	}
	try {
		await attachBus(new CyberBus(port, { masterId: Number(inpMaster.value) || 0xfe }), {
			mode: 'connected', bitrate: options.bitrate, fd: options.fd,
		});
	} finally {
		hideBusy();
	}
}

btnDemo.addEventListener('click', () => connectDemo().catch((error) => fail(error)));

async function connectDemo() {
	showBusy('正在启动演示设备…', '内置假设备，不需要硬件');
	try {
		await shutdown();
		const port = new MockDevicePort({
			node: 1, params: DEMO_PARAMS, descriptorDelayMs: 0, heartbeatMs: 100,
		});
		const bus = new CyberBus(port, { masterId: 0xfe });
		await attachBus(bus, { mode: 'demo', bitrate: 1000000, fd: false, demo: true });
	} finally {
		hideBusy();
	}
}

async function attachBus(bus, { mode, bitrate, fd, demo = false }) {
	await shutdown();
	cache.clear();
	store.set({
		bus, port: bus.port, mode, bitrate, fd,
		device: null, node: null, info: null, nodes: new Map(),
	});
	btnDisconnect.hidden = false;
	btnConnect.hidden = true;
	setBusy('扫描总线…', '被动监听 2 s（等心跳/帧）');
	setStatus(store, demo ? '演示模式：扫描中…' : '扫描总线…', 'busy');
	await scan({ quiet: true });
	if (!store.state.nodes.size) {
		setStatus(store, demo ? '演示模式' : '已连接（没看到节点）', 'err');
		store.log('warn', '总线上没有节点：检查速率/协议 config.can_prot=1/终端电阻');
		// 有节点号输入时仍尝试连它
		await selectNode(Number(inpNode.value) || 1);
		return;
	}
	const preferred = store.state.nodes.has(Number(inpNode.value)) ? Number(inpNode.value) : [...store.state.nodes.keys()][0];
	await selectNode(preferred);
}

btnScan.addEventListener('click', async () => {
	if (!store.bus) {
		toast('先点「连接」或「演示」', 'err');
		return;
	}
	try {
		await scan({ quiet: false });
	} catch (error) {
		fail(error);
	}
});

async function scan({ quiet }) {
	const bus = store.bus;
	if (!bus) return;
	if (!quiet) setStatus(store, '扫描总线（被动监听 2 s）…', 'busy');
	const nodes = await scanBus(bus, 2.0);
	store.set({ nodes });
	renderNodes();
	if (!quiet) {
		const lines = describeScan(nodes);
		for (const line of lines) store.log('info', line);
		toast(lines.length ? lines.join('\n') : '一帧都没有：检查速率/接线/终端电阻/协议（config.can_prot=1）',
			lines.length ? '' : 'err', 9000);
		setStatus(store, `${nodes.size} 个节点`, nodes.size ? 'ok' : 'err');
	}
	return nodes;
}

function renderNodes() {
	clear(nodeList);
	const nodes = [...store.state.nodes.entries()].sort((a, b) => a[0] - b[0]);
	for (const [src, node] of nodes) {
		const label = el('span', { class: 'nid', text: `节点 ${src}` });
		const sub = el('span', { class: 'sub' });
		if (node.heartbeat) {
			const hb = node.heartbeat;
			sub.textContent = `${AXIS_STATE_NAMES[hb.axisState] || hb.axisState}`
				+ ` · ${(hb.vel / (2 * Math.PI) * 60).toFixed(1)} RPM`
				+ ` · ${hb.motTemp.toFixed(0)} °C`
				+ (hb.errFlags ? ` · 错误 ${errorFlagsText(hb.errFlags)}` : '');
		} else {
			sub.textContent = `${node.total} 帧（无心跳）`;
		}
		const li = el('li', { onclick: () => selectNode(src).catch((error) => fail(error)) }, label, sub);
		if (src === store.state.node) li.classList.add('active');
		nodeList.append(li);
	}
}

async function selectNode(nodeId) {
	const bus = store.bus;
	if (!bus) return;
	let device = cache.get(nodeId);
	if (!device) {
		device = new Device(bus, nodeId, { onWarn: (kind, text) => store.log(kind, text) });
		cache.set(nodeId, device);
	}
	store.set({ node: nodeId, device: null, info: null });
	renderNodes();
	setBusy(`读取节点 ${nodeId}…`, '下载描述符（几十 KB，连续帧流）');
	setStatus(store, `下载节点 ${nodeId} 的描述符…`, 'busy');
	try {
		if (!device.descriptor.length || device.crc === 0) {
			await device.connect((got, total) => {
				if (got === 0) {
					setBusy(`读取节点 ${nodeId}…`, `描述符 ${total} 字节`);
					setStatus(store, `描述符 ${total} 字节…`, 'busy');
				} else if (got === total) {
					setBusy(`读取节点 ${nodeId}…`, '校验描述符 CRC…');
					setStatus(store, '校验描述符…', 'busy');
				} else {
					setBusy(`读取节点 ${nodeId}…`, `描述符 ${got}/${total} B`);
					setStatus(store, `描述符 ${got}/${total} B`, 'busy');
				}
			});
		}
		store.set({ device });
		setBusy(`读取节点 ${nodeId}…`, '读取设备信息（序列号/版本/配置）');
		setStatus(store, `节点 ${nodeId} · ${device.endpoints.length} 参数`, 'ok');
		store.log('info', `节点 ${nodeId} 描述符 OK：${device.endpoints.length} 个 endpoint，CRC 0x${(device.crc & 0xffff).toString(16).toUpperCase().padStart(4, '0')}`);
		await renderNodeDetail();   // 等设备信息读完，等待遮罩才会在读完最后一屏后才撤掉
	} catch (error) {
		setStatus(store, '描述符失败', 'err');
		fail(error);
	}
}

async function renderNodeDetail() {
	clear(nodeDetail);
	const device = store.device;
	if (!device) return;
	nodeDetail.append(el('p', { class: 'hint' }, '读取设备信息…'));
	let info;
	try {
		info = await device.info();
	} catch (error) {
		nodeDetail.textContent = '信息读取失败：' + error.message;
		return;
	}
	store.set({ info });
	clear(nodeDetail);
	const dl = el('dl', {});
	const add = (key, value) => {
		if (value === undefined || value === null) return;
		dl.append(el('dt', { text: key }), el('dd', { text: typeof value === 'bigint' ? value.toString() : String(value) }));
	};
	add('serial', info.serial_number);
	add('fw', [info.fw_major, info.fw_minor, info.fw_revision, info.fw_unreleased].filter((v) => v !== undefined).join('.'));
	add('hw', [info.hw_major, info.hw_minor, info.hw_variant].filter((v) => v !== undefined).join('.'));
	add('can_id', info.can_id);
	add('schema', info.config_schema);
	add('prefs', `${info.prefs_loaded ? '已加载' : '未加载'} #${info.prefs_sequence ?? '?'}  CRC ${info.descriptor_crc}`);
	nodeDetail.append(dl);
}

btnDisconnect.addEventListener('click', () => shutdown().then(() => {
	hideBusy();
	setStatus(store, '未连接', 'idle');
}));

async function shutdown() {
	const bus = store.bus;
	store.set({ bus: null, port: null, device: null, node: null, info: null, nodes: new Map() });
	cache.clear();
	renderNodes();
	clear(nodeDetail);
	btnDisconnect.hidden = true;
	btnConnect.hidden = false;
	if (bus) {
		try { await bus.close(); } catch { /* ignore */ }
	}
}

function resetConnection(statusText) {
	hideBusy();
	store.set({ bus: null, port: null, device: null, node: null, info: null, nodes: new Map() });
	cache.clear();
	renderNodes();
	clear(nodeDetail);
	btnDisconnect.hidden = true;
	btnConnect.hidden = false;
	setStatus(store, statusText, 'err');
}

function fail(error) {
	console.error(error);
	store.log('err', error.message || String(error));
	setStatus(store, '错误', 'err');
	toast(error.message || String(error), 'err', 9000);
}

// ---- 急停 -----------------------------------------------------------------

$('btn-estop').addEventListener('click', async () => {
	if (!store.bus) {
		toast('没有连接总线', 'err');
		return;
	}
	try {
		// 先停本地下发循环再广播：只发 0xC0 的话 50 Hz 控制帧还会继续往总线上灌，
		// 用户清完故障再使能时旧目标会立刻恢复。
		const session = ctx.motionSession;
		if (session) await session.estop();
		else {
			await store.bus.sendNow(CB_MSG.ESTOP, 0xff, new Uint8Array(0), {
				priority: CB_PRI.EMERGENCY, dest: 0xff,
			});
		}
		store.log('warn', '广播急停 0xC0（FAULT_ESTOP 锁存，需清故障才能再使能）');
		toast('已广播急停（0xC0）', 'err', 8000);
	} catch (error) {
		fail(error);
	}
});

// ---- 标签页 ---------------------------------------------------------------
//
// 只有两个主标签：控制台（运动 + 监视并排）、参数 / 配置（参数表 + 备份）。
// 固件升级用得很少，放成顶栏右上角的灰色小按钮（不进标签栏）。

const views = {
	control: $('view-control'), tree: $('view-tree'), firmware: $('view-firmware'),
};

function showView(name) {
	for (const button of document.querySelectorAll('#tabs button')) {
		button.classList.toggle('active', button.dataset.view === name);
	}
	for (const [key, node] of Object.entries(views)) node.classList.toggle('active', key === name);
	$('btn-firmware').classList.toggle('active', name === 'firmware');
}

for (const button of document.querySelectorAll('#tabs button')) {
	button.addEventListener('click', () => showView(button.dataset.view));
}

$('btn-firmware').addEventListener('click', () => {
	const firmware = views.firmware;
	if (firmware.classList.contains('active')) {
		showView('control');
	} else {
		showView('firmware');
	}
});

// ---- 日志 -----------------------------------------------------------------

const logNode = $('log');
store.onLog((entry) => {
	const line = el('div', { class: 'log-line ' + entry.kind },
		`${ts(entry.ts)}  ${entry.text}`);
	logNode.append(line);
	while (logNode.childElementCount > 500) logNode.firstChild.remove();
	logNode.scrollTop = logNode.scrollHeight;
});

$('btn-log-clear').addEventListener('click', () => { clear(logNode); });
$('btn-log-copy').addEventListener('click', async () => {
	try {
		await navigator.clipboard.writeText(logNode.innerText);
		toast('日志已复制', 'ok');
	} catch {
		toast('剪贴板不可用', 'err');
	}
});

// ---- 底部统计 -------------------------------------------------------------

setInterval(() => {
	const bus = store.bus;
	const node = $('bus-stats');
	if (!bus) {
		node.textContent = '';
		return;
	}
	const port = bus.port;
	node.textContent = `RX ${bus.rxFrames}  TX ${bus.txFrames}`
		+ `  · 适配器收 ${port.framesRx ?? 0} 发 ${port.framesTx ?? 0}`;
}, 1000);

// ---- 参数元数据（中文 brief / require）------------------------------------

async function loadMeta() {
	try {
		const response = await fetch('data/params_meta.json', { cache: 'no-cache' });
		if (!response.ok) return;
		const data = await response.json();
		ctx.meta = data.meta || {};
	} catch {
		// 没有 meta 也能用，只是少了中文说明
	}
}

// ---- 启动 -----------------------------------------------------------------

async function boot() {
	mountMotion(ctx, $('motion-host'));
	mountMonitor(ctx, $('monitor-host'));
	const { backupHost } = mountTree(ctx, views.tree);
	mountBackup(ctx, backupHost);
	mountFirmware(ctx, views.firmware);
	await loadMeta();
	if (!SlcanPort.supported) {
		store.log('warn', '这个浏览器没有 WebSerial（需要 Chrome/Edge + https/localhost）。演示模式仍可用。');
		btnConnect.disabled = true;
	}
	store.log('info', '网页版 rmc：CYBERBEAST over SLCAN。点「连接」选 CANable 适配器，或点「演示」试界面。');
	setStatus(store, '未连接', 'idle');
	renderNodes();
	const params = new URLSearchParams(location.search);
	if (params.get('demo') === '1') {
		await connectDemo();
	}
}

ctx.reconnect = async () => {
	// OTA/重启之后：把当前 SerialPort 按原速率重新打开并重新扫描。
	// 独立 CAN 适配器一直在；控制器自带的 USB CDC 会先断线、复位后再枚举。
	// Chrome 下旧 SerialPort 句柄重枚举后会永久 open 失败，reopenSlcan 会从
	// navigator.serial.getPorts() 取同 VID/PID 的新句柄（旧句柄兜底）并最多重试 8 s
	// （与 rmc._post_flash_check 的 6 s 重连对齐，给 bootloader/App 初始化多留余量）。
	const slcan = store.state.port;
	const { bitrate, fd, mode } = store.state;
	if (mode === 'demo') {
		try { await shutdown(); } catch { /* ignore */ }
		return true;
	}
	if (!slcan || typeof slcan.open !== 'function') {
		await shutdown();
		toast('设备重启后请重新点「连接」', '', 8000);
		return false;
	}
	await shutdown();
	try {
		await reopenSlcan(slcan, { bitrate, fd, dataBitrate: fd ? 5000000 : 0 }, {
			timeoutMs: 8000, intervalMs: 250,
			onRetry: (attempt) => {
				if (attempt === 1 || attempt % 8 === 0) {
					store.log('dim', `等待设备 USB CDC 重新枚举（第 ${attempt} 次尝试）…`);
				}
			},
		});
		await attachBus(new CyberBus(slcan, { masterId: Number(inpMaster.value) || 0xfe }), {
			mode: 'connected', bitrate, fd,
		});
		toast('已重新连接并扫描总线', 'ok');
		return true;
	} catch (error) {
		try { await slcan.close(); } catch { /* ignore */ }
		toast('重连失败：' + error.message + '\n请重新点「连接」。', 'err', 10000);
		return false;
	}
};

boot().catch((error) => fail(error));
