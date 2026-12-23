// 参数页：按 config/telemetry/... 分组的可搜索参数表。
// 动作端点只渲染成按钮（读动作端点 = 执行，绝不能出现在刷新路径里）。

import { el, clear, fmt, requireDevice, toast } from './dom.js';
import { runCalibration, runSaveFlash } from '../core/quick.js';

const DANGER = /(reboot|erase_config|reset_config|enter_bootloader|enter_dfu|factory|calibrate)/i;

export function mountTree(ctx, root) {
	const { store } = ctx;
	let device = null;
	let groups = [];
	let filter = '';
	let loaded = new Set();

	const search = el('input', {
		type: 'search', placeholder: '搜索参数名 / 描述…',
		oninput: (event) => { filter = event.target.value.trim().toLowerCase(); applyFilter(); },
	});
	const btnRefresh = el('button', { onclick: () => refreshAll(), text: '刷新全部' });
	const btnReload = el('button', { onclick: () => reloadDescriptor(), text: '重新下载描述符' });
	const chkWritable = el('input', { type: 'checkbox', onchange: () => applyFilter() });
	const statusLabel = el('span', { class: 'hint' });

	// ---- 常用动作：标定 / 保存到 flash / 重启 ------------------------------
	//
	// 三个 action 的成败都不体现在 CAN 应答里，所以都靠读状态判定进度：
	// 标定看 telemetry.mode + config.pre_calibrated，保存看 system.prefs_sequence
	// 递增（见 core/quick.js）。
	const quickFill = el('i', {});
	const quickBar = el('div', { class: 'ota-progress', hidden: true }, quickFill);
	const quickState = el('span', { class: 'state' });
	let quickBusy = false;

	const btnCalibrate = el('button', {
		id: 'qa-calibrate', class: 'primary', text: '校准',
		title: 'action.calibrate（要求 MENU_MODE）。完成后固件自动置 PRE_CALIBRATED 并写 flash',
		onclick: () => calibrate(),
	});
	const btnSaveFlash = el('button', {
		id: 'qa-save', text: '保存到 flash',
		title: 'action.save（要求门极关闭）。结果看 system.prefs_sequence 是否递增',
		onclick: () => saveFlash(),
	});
	const btnReboot = el('button', {
		id: 'qa-reboot', text: '重启',
		title: 'action.reboot：设备复位后会自动重连并重新扫描总线',
		onclick: () => rebootDevice(),
	});

	const quickActions = el('div', { class: 'quickbar' },
		el('span', { class: 'hint', text: '常用操作' }),
		btnCalibrate, btnSaveFlash, btnReboot,
		quickBar, quickState);

	const toolbar = el('div', { class: 'toolbar' },
		search, btnRefresh, btnReload,
		el('label', { class: 'hint' }, chkWritable, ' 只看可写'),
		statusLabel);
	const list = el('div', { class: 'tree-list' });
	// 备份 / 恢复 / 恢复出厂与参数表放在同一页（很少需要，折叠起来）
	const backupDetails = el('details', { class: 'group' },
		el('summary', {}, '备份 / 恢复 / 恢复出厂 ', el('span', { class: 'count', text: 'persist 参数、出厂擦除' })),
		el('div', {}));
	const backupHost = backupDetails.lastChild;
	root.append(quickActions, toolbar, backupDetails, list);

	function setQuickUi({ percent = null, text = '', kind = '' } = {}) {
		if (percent === null) {
			quickBar.hidden = true;
			quickFill.classList.remove('indeterminate');
			quickFill.style.width = '0%';
		} else if (percent === 'indeterminate') {
			quickBar.hidden = false;
			quickFill.classList.add('indeterminate');
			quickFill.style.width = '35%';
		} else {
			quickBar.hidden = false;
			quickFill.classList.remove('indeterminate');
			quickFill.style.width = Math.max(0, Math.min(100, percent)) + '%';
		}
		quickState.textContent = text;
		quickState.className = 'state ' + kind;
	}

	function setQuickBusy(busy) {
		quickBusy = busy;
		for (const button of [btnCalibrate, btnSaveFlash, btnReboot]) button.disabled = busy;
	}

	/** 动作结束后把相关的那些行重新读一次（表格里显示的是旧值）。 */
	async function reloadRowsByName(names) {
		const rows = [];
		for (const group of groups) {
			for (const row of group.rows) {
				if (names.includes(row.ep.name)) rows.push(row);
			}
		}
		if (rows.length) await loadRows(rows);
	}

	async function calibrate() {
		if (!device) { toast('先选择节点', 'err'); return; }
		if (quickBusy) { toast('上一个动作还没结束', ''); return; }
		if (!window.confirm('开始标定（action.calibrate）？\n\n'
			+ '电机会转：分相序 → 编码器偏置 → 电阻/电感/磁链。全程不要断电，约 10~60 s。\n'
			+ '标定成功后固件会自动置 PRE_CALIBRATED=1 并写入 flash。')) return;
		setQuickBusy(true);
		setQuickUi({ percent: 'indeterminate', text: '标定中…' });
		store.log('warn', '开始标定（action.calibrate）');
		try {
			const result = await runCalibration(device, {
				onProgress: (text) => setQuickUi({ percent: 'indeterminate', text }),
			});
			if (result.ok) {
				setQuickUi({ percent: 100, text: result.message, kind: 'ok' });
				store.log('info', result.message);
				toast(result.message, 'ok', 9000);
			} else {
				setQuickUi({ percent: 100, text: result.message, kind: 'err' });
				store.log('warn', '标定失败：' + result.message);
				toast('标定失败：' + result.message, 'err', 12000);
			}
			await reloadRowsByName(['config.pre_calibrated', 'system.prefs_sequence', 'config.r_phase', 'config.l_d', 'config.l_q', 'config.kt']);
		} catch (error) {
			setQuickUi({ percent: 100, text: error.message, kind: 'err' });
			toast('标定失败：' + error.message, 'err', 12000);
		} finally {
			setQuickBusy(false);
		}
	}

	async function saveFlash() {
		if (!device) { toast('先选择节点', 'err'); return; }
		if (quickBusy) { toast('上一个动作还没结束', ''); return; }
		setQuickBusy(true);
		setQuickUi({ percent: 'indeterminate', text: '保存中…' });
		store.log('warn', '保存到 flash（action.save）');
		try {
			const result = await runSaveFlash(device, {
				onProgress: (text) => setQuickUi({ percent: 'indeterminate', text }),
			});
			setQuickUi({ percent: 100, text: result.message, kind: result.ok ? 'ok' : 'err' });
			if (result.ok) {
				store.log('info', result.message);
				toast(result.message, 'ok', 7000);
			} else {
				store.log('warn', '保存失败：' + result.message);
				toast('保存失败：' + result.message, 'err', 10000);
			}
			await reloadRowsByName(['system.prefs_sequence', 'system.save_status']);
		} catch (error) {
			setQuickUi({ percent: 100, text: error.message, kind: 'err' });
			toast('保存失败：' + error.message, 'err', 10000);
		} finally {
			setQuickBusy(false);
		}
	}

	async function rebootDevice() {
		if (!device) { toast('先选择节点', 'err'); return; }
		if (quickBusy) { toast('上一个动作还没结束', ''); return; }
		if (!window.confirm('让设备重启（action.reboot）？\n\n'
			+ '运行中会立刻停机；未保存的参数改动会丢失。重启后会自动重连。')) return;
		setQuickBusy(true);
		setQuickUi({ percent: 'indeterminate', text: '正在重启设备…' });
		store.log('warn', '重启设备（action.reboot）');
		// 直连控制器 USB 时，App 重启会让 CDC 断线重枚举。等待/重连期间先摘下
		// onDisconnect，否则 main 的 resetConnection 会把 store.state.port 清掉，
		// 下面的 ctx.reconnect() 就没有可重开的 SerialPort 了。
		const slcan = store.state.port;
		const originalOnDisconnect = slcan?.onDisconnect;
		if (slcan) slcan.onDisconnect = null;
		try {
			// 设备是"先回应答再复位"，但复位很快，应答可能赶不上 —— 超时也算发出去了
			await device.call('action.reboot').catch((error) => {
				store.log('warn', '重启应答没收到（设备可能已在复位）：' + error.message);
			});
			const demo = store.state.mode === 'demo';
			if (demo) {
				setQuickUi({ percent: 100, text: '演示设备已复位', kind: 'ok' });
				toast('演示设备已复位', 'ok');
				await reloadRowsByName(['telemetry.mode', 'system.prefs_sequence']);
				return;
			}
			setQuickUi({ percent: 'indeterminate', text: '等待设备启动并重连…' });
			await new Promise((resolve) => setTimeout(resolve, 2500));
			if (typeof ctx.reconnect === 'function') {
				const reconnected = await ctx.reconnect();
				if (reconnected === false) {
					setQuickUi({ percent: 100, text: '重连失败，请重新点「连接」', kind: 'err' });
				} else {
					setQuickUi({ percent: 100, text: '已重连（重新扫描总线）', kind: 'ok' });
				}
			} else {
				setQuickUi({ percent: 100, text: '请手动点「连接」', kind: '' });
			}
		} catch (error) {
			setQuickUi({ percent: 100, text: error.message, kind: 'err' });
			toast('重启失败：' + error.message, 'err', 10000);
		} finally {
			if (slcan) slcan.onDisconnect = originalOnDisconnect;
			setQuickBusy(false);
		}
	}

	function applyFilter() {
		const onlyWritable = chkWritable.checked;
		for (const group of groups) {
			let visible = 0;
			for (const row of group.rows) {
				const hay = (row.ep.name + ' ' + (row.brief || '')).toLowerCase();
				const match = (!filter || hay.includes(filter))
					&& (!onlyWritable || row.ep.access === 'w' || row.ep.access === 'rw');
				row.tr.style.display = match ? '' : 'none';
				if (match) visible++;
			}
			group.el.style.display = visible ? '' : 'none';
			group.count.textContent = `共 ${group.rows.length} 项`;
			if (filter && visible && !group.el.open) {
				group.el.open = true;
			}
		}
	}

	function rebuild(force) {
		const next = store.device;
		if (next === device && !force) return;
		device = next;
		groups = [];
		loaded = new Set();
		clear(list);
		statusLabel.textContent = device ? `${device.endpoints.length} 个 endpoint，CRC 0x${(device.crc & 0xffff).toString(16).toUpperCase().padStart(4, '0')}` : '';
		if (!device) {
			list.append(el('p', { class: 'hint' }, '先连接串口并在左侧选择节点。'));
			return;
		}
		for (const group of device.groups()) {
			const node = buildGroup(group);
			list.append(node.el);
			groups.push(node);
		}
		applyFilter();
	}

	function buildGroup(group) {
		const count = el('span', { class: 'count' });
		const details = el('details', { class: 'group' },
			el('summary', {}, group.name, count),
			el('div', {}));
		const body = details.lastChild;
		const table = el('table', { class: 'params' },
			el('thead', {}, el('tr', {},
				el('th', { text: '名称' }), el('th', { text: '值' }),
				el('th', { text: '单位' }), el('th', { text: '说明' }), el('th', { text: '操作' }))));
		const tbody = el('tbody', {});
		table.append(tbody);
		body.append(table);
		const rows = group.endpoints.map((ep) => buildRow(ep, tbody));
		const node = { name: group.name, endpoints: group.endpoints, rows, el: details, count };
		details.addEventListener('toggle', () => {
			if (details.open && !loaded.has(group.name)) {
				loaded.add(group.name);
				loadRows(rows, { quiet: true });
			}
		});
		return node;
	}

	function buildRow(ep, tbody) {
		const meta = (ctx.meta && ctx.meta[ep.name]) || {};
		const isFunction = ep.type === 'function' || ep.type === 'void';
		const writable = !isFunction && (ep.access === 'w' || ep.access === 'rw');
		const readable = !isFunction && (ep.access === 'r' || ep.access === 'rw');
		const tr = el('tr', { class: readable ? '' : 'readonly' });
		const nameCell = el('td', { class: 'name' }, ep.name.split('.').slice(1).join('.') || ep.name);
		if (ep.persist) nameCell.append(el('span', { class: 'tag', text: 'persist' }));
		if (ep.id !== undefined) nameCell.title = `ID ${ep.id}`;

		const input = el('input', { type: 'text', spellcheck: false });
		const state = el('span', { class: 'state' });
		let control = input;
		if (ep.type === 'bool') {
			control = el('input', { type: 'checkbox' });
		}
		const valueCell = el('td', { class: 'val' }, control, state);
		const unitCell = el('td', { class: 'unit', text: ep.unit || meta.unit || '' });
		const briefCell = el('td', { class: 'brief', text: meta.brief || '' });
		briefCell.title = meta.brief || ep.name;
		const ops = el('td', {});

		const row = { ep, tr, input: control, state, writable, readable, isFunction, brief: meta.brief || '', loading: false };

		if (isFunction) {
			control.remove();
			const danger = DANGER.test(ep.name) || meta.danger;
			const button = el('button', {
				class: 'act' + (danger ? ' danger' : ''),
				text: ep.name.split('.')[1] || '执行',
				title: (meta.require ? '前置条件：' + meta.require + '\n' : '') + (meta.brief || ''),
				onclick: () => runAction(row),
			});
			ops.append(button);
			unitCell.textContent = '';
			briefCell.textContent = (meta.require ? '〔' + meta.require + '〕' : '') + (meta.brief || '');
		} else {
			if (!writable) {
				control.disabled = true;
				control.title = '只读';
			} else {
				control.addEventListener('change', () => writeRow(row));
				control.addEventListener('keydown', (event) => {
					if (event.key === 'Enter') writeRow(row);
				});
			}
			const btnRead = el('button', {
				text: '读', title: '读一次',
				disabled: !readable,
				onclick: () => loadRows([row], { quiet: false }),
			});
			ops.append(btnRead);
			if (!readable && writable) {
				const btnWrite = el('button', { text: '写', onclick: () => writeRow(row) });
				ops.append(btnWrite);
			}
		}

		tr.append(nameCell, valueCell, unitCell, briefCell, ops);
		tbody.append(tr);
		return row;
	}

	async function loadRows(rows, { quiet = true } = {}) {
		if (!device) return;
		statusLabel.textContent = `读取 ${rows.length} 项…`;
		for (const row of rows) {
			if (row.isFunction || !row.readable) continue;
			if (row.loading) continue;
			row.loading = true;
			try {
				const value = await device.read(row.ep.name);
				setControlValue(row, value);
				row.state.textContent = quiet ? '' : '已读';
				row.state.className = 'state ok';
			} catch (error) {
				row.state.textContent = error.message;
				row.state.className = 'state err';
			} finally {
				row.loading = false;
			}
		}
		statusLabel.textContent = '';
	}

	function setControlValue(row, value) {
		if (row.ep.type === 'bool') row.input.checked = !!value;
		else row.input.value = fmt(value);
	}

	async function writeRow(row) {
		if (!device) return;
		let value;
		if (row.ep.type === 'bool') value = row.input.checked;
		else if (row.ep.type === 'int64' || row.ep.type === 'uint64') {
			try { value = BigInt(String(row.input.value).trim()); }
			catch { row.state.textContent = '不是整数'; row.state.className = 'state err'; return; }
		} else if (Number.isInteger(Number(row.ep.min)) && Number.isInteger(Number(row.ep.max))) {
			value = Number(row.input.value);
		} else {
			value = Number(row.input.value);
		}
		if (typeof value === 'number' && !Number.isFinite(value)) {
			row.state.textContent = '不是数字';
			row.state.className = 'state err';
			return;
		}
		row.state.textContent = '写入…';
		row.state.className = 'state';
		try {
			const readBack = await device.write(row.ep.name, value);
			if (readBack !== null && readBack !== undefined) {
				setControlValue(row, readBack);
				row.state.textContent = '写回 ' + fmt(readBack);
			} else {
				row.state.textContent = '已写';
			}
			row.state.className = 'state ok';
			store.log('info', `写 ${row.ep.name} = ${typeof value === 'bigint' ? value : fmt(value)}`);
		} catch (error) {
			row.state.textContent = error.message;
			row.state.className = 'state err';
			toast(row.ep.name + '：' + error.message, 'err');
		}
	}

	async function runAction(row) {
		if (!device) return;
		const meta = (ctx.meta && ctx.meta[row.ep.name]) || {};
		const danger = DANGER.test(row.ep.name) || meta.danger;
		const text = `${row.ep.name}\n\n${meta.brief || ''}`
			+ (meta.require ? `\n\n固件前置条件：${meta.require}` : '')
			+ (danger ? '\n\n⚠ 这个动作会改变设备状态（可能停机/擦除/重启）。继续？' : '\n\n执行？');
		if (!window.confirm(text)) return;
		row.state.textContent = '执行…';
		try {
			await device.call(row.ep.name);
			row.state.textContent = '已执行';
			row.state.className = 'state ok';
			store.log('warn', `动作 ${row.ep.name} 已执行`);
			toast(row.ep.name + ' 已执行', 'ok');
		} catch (error) {
			row.state.textContent = error.message;
			row.state.className = 'state err';
			toast(row.ep.name + '：' + error.message, 'err');
		}
	}

	async function refreshAll() {
		if (!requireDevice(store)) return;
		loaded = new Set(groups.map((group) => group.name));
		for (const group of groups) {
			group.el.open = true;
			await loadRows(group.rows.filter((row) => row.readable));
		}
	}

	async function reloadDescriptor() {
		if (!requireDevice(store)) return;
		statusLabel.textContent = '重新下载描述符…';
		try {
			await store.device.fetchDescriptor();
			device = null;
			rebuild(true);
			toast('描述符已更新', 'ok');
		} catch (error) {
			statusLabel.textContent = '';
			toast('描述符下载失败：' + error.message, 'err');
		}
	}

	store.on(() => {
		if (store.device !== device) rebuild();
	});
	rebuild();
	return { backupHost };
}
