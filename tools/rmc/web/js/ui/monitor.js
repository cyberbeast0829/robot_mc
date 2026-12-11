// 监视页：勾选参数 → 周期采样 → 表格 + 曲线 + CSV 导出。

import { el, clear, fmt, download, requireDevice, toast } from './dom.js';
import { Chart } from './chart.js';

const PREFERRED = [
	'telemetry.position', 'telemetry.velocity', 'telemetry.i_q',
	'telemetry.i_d', 'telemetry.v_bus', 'telemetry.mot_temp', 'telemetry.mos_temp',
];

// CSV 历史的上限（曲线本身 6000 点；多留一倍给导出）。
const MAX_SAMPLES = 12000;

export function mountMonitor(ctx, root) {
	const { store } = ctx;
	let device = null;
	let running = false;
	let selected = new Map(); // name -> ep
	let rows = new Map(); // name -> {tr, cells}
	let timer = null;
	let startedAt = 0;
	let samples = [];

	const search = el('input', {
		type: 'search', placeholder: '搜索参数…',
		oninput: () => applyFilter(),
	});
	const list = el('div', { class: 'list' });	const picker = el('div', { class: 'picker' },
		el('div', { class: 'toolbar', style: { margin: '6px' } }, search),
		list);

	const canvas = el('canvas', { class: 'chart' });
	const chart = new Chart(canvas, { windowSec: 30 });
	const rateInput = el('input', { type: 'number', value: '50', min: '1', max: '200' });
	const windowSelect = el('select', {},
		el('option', { value: '10' }, '10 s'), el('option', { value: '30', selected: true }, '30 s'),
		el('option', { value: '60' }, '60 s'), el('option', { value: '300' }, '5 min'));
	windowSelect.addEventListener('change', () => chart.setWindow(Number(windowSelect.value)));
	const btnRun = el('button', { class: 'primary', text: '开始', onclick: () => toggle() });
	const btnClear = el('button', { text: '清空', onclick: () => { chart.clear(); samples = []; } });
	const btnCsv = el('button', { text: '导出 CSV', onclick: () => exportCsv() });
	const legend = el('div', { class: 'legend' });
	const tableWrap = el('div', { class: 'monitor-table' });

	const chartwrap = el('div', { class: 'chartwrap' },
		canvas,
		el('div', { class: 'foot' },
			btnRun, el('label', { class: 'hint' }, '频率 ', rateInput, ' Hz'),
			el('label', { class: 'hint' }, '窗口 ', windowSelect),
			btnClear, btnCsv, legend));

	const layout = el('div', { class: 'monitor-layout' }, picker, chartwrap);
	root.append(layout, tableWrap);

	function applyFilter() {
		const text = search.value.trim().toLowerCase();
		for (const label of list.children) {
			label.style.display = !text || label.dataset.name.includes(text) ? '' : 'none';
		}
	}

	function rebuild() {
		const next = store.device;
		if (next === device) return;
		stop();
		device = next;
		selected = new Map();
		clear(list);
		clear(tableWrap);
		legend.innerHTML = '';
		chart.setSeries([]);
		if (!device) {
			list.append(el('p', { class: 'hint' }, '先选择节点。'));
			return;
		}
		const candidates = device.endpoints.filter(
			(ep) => ep.type !== 'function' && ep.type !== 'void'
				&& (ep.access === 'r' || ep.access === 'rw'));
		for (const ep of candidates) {
			const box = el('input', { type: 'checkbox' });
			box.addEventListener('change', () => {
				if (box.checked) selected.set(ep.name, ep);
				else selected.delete(ep.name);
				refreshSeries();
			});
			const label = el('label', { dataset: { name: ep.name.toLowerCase() } }, box,
				el('span', { class: 'path', text: ep.name }));
			list.append(label);
			if (PREFERRED.includes(ep.name)) {
				box.checked = true;
				selected.set(ep.name, ep);
			}
		}
		refreshSeries();
	}

	function refreshSeries() {
		chart.setSeries([...selected.keys()].map((name) => ({ key: name, label: name })));
		renderLegend();
		renderTable();
	}

	function renderLegend() {
		legend.innerHTML = '';
		[...selected.keys()].forEach((name, index) => {
			legend.append(el('span', {},
				el('i', { style: { background: chart.defs?.[index]?.color || '#888' } }), name));
		});
	}

	function renderTable() {
		clear(tableWrap);
		if (!selected.size) {
			tableWrap.append(el('p', { class: 'hint' }, '勾选参数后开始采样。'));
			return;
		}
		rows = new Map();
		const table = el('table', { class: 'params' },
			el('thead', {}, el('tr', {},
				el('th', { text: '参数' }), el('th', { text: '当前值' }), el('th', { text: '单位' }))));
		const tbody = el('tbody', {});
		for (const [name, ep] of selected) {
			const valueCell = el('td', { class: 'val', text: '—' });
			const tr = el('tr', {}, el('td', { class: 'name', text: name }),
				valueCell, el('td', { class: 'unit', text: ep.unit || '' }));
			rows.set(name, { tr, valueCell });
			tbody.append(tr);
		}
		table.append(tbody);
		tableWrap.append(table);
	}

	function toggle() {
		if (running) stop();
		else start();
	}

	function start() {
		if (!requireDevice(store)) return;
		if (!selected.size) {
			toast('先勾选至少一个参数', 'err');
			return;
		}
		running = true;
		startedAt = performance.now();
		btnRun.textContent = '停止';
		btnRun.classList.remove('primary');
		chart.clear();
		samples = [];
		loop();
	}

	function stop() {
		running = false;
		if (timer) clearTimeout(timer);
		timer = null;
		if (btnRun) {
			btnRun.textContent = '开始';
			btnRun.classList.add('primary');
		}
	}

	async function loop() {
		if (!running || !device) return;
		const start = performance.now();
		const t = (start - startedAt) / 1000;
		const values = {};
		for (const [name, ep] of selected) {
			try {
				const value = await device.read(name);
				values[name] = typeof value === 'boolean' ? (value ? 1 : 0)
					: typeof value === 'bigint' ? Number(value) : Number(value);
				const row = rows.get(name);
				if (row) row.valueCell.textContent = fmt(value);
			} catch (error) {
				const row = rows.get(name);
				if (row) {
					row.valueCell.textContent = error.message;
					row.valueCell.className = 'val err';
				}
			}
		}
		chart.push(t, values);
		samples.push({ t, values: { ...values } });
		// 导出用的历史也要封顶（曲线是 6000 点；这里按 ~2 倍留余量）。
		// 不限的话 50 Hz × 多参数跑一小时就是几十 MB。
		if (samples.length > MAX_SAMPLES) samples.splice(0, samples.length - MAX_SAMPLES);
		const rate = Math.max(1, Number(rateInput.value) || 10);
		const wait = Math.max(0, 1000 / rate - (performance.now() - start));
		timer = setTimeout(loop, wait);
	}

	function exportCsv() {
		if (!samples.length) {
			toast('还没有采样数据', 'err');
			return;
		}
		const names = [...selected.keys()];
		const lines = ['t,' + names.join(',')];
		for (const sample of samples) {
			lines.push([sample.t.toFixed(4),
				...names.map((name) => (Number.isFinite(sample.values[name]) ? sample.values[name] : ''))].join(','));
		}
		download(`monitor-${Date.now()}.csv`, lines.join('\n'), 'text/csv');
	}

	store.on(rebuild);
	rebuild();
}
