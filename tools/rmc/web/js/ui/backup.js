// 备份 / 恢复 / 恢复出厂。

import { el, clear, fmt, download, pickFile, toast, confirmDanger, requireDevice } from './dom.js';

export function mountBackup(ctx, root) {
	const { store } = ctx;
	let device = null;
	let pending = null;

	const status = el('div', { class: 'hint' });
	const diffWrap = el('div', {});

	const btnBackup = el('button', { class: 'primary', text: '备份为 JSON', onclick: () => backup() });
	const btnRestore = el('button', { text: '选择备份文件…', onclick: () => chooseRestore() });
	const btnApply = el('button', { class: 'primary', text: '写入设备', disabled: true, onclick: () => applyRestore() });
	const btnReset = el('button', { text: '写回默认值（reset_config）', onclick: () => resetConfig() });
	const btnFactory = el('button', { class: 'act danger', text: '恢复出厂（擦除配置页）', onclick: () => factoryReset() });

	const cardBackup = el('div', { class: 'card' },
		el('h3', { text: '备份' }),
		el('p', { class: 'hint' }, '读取所有 persist 参数（描述符里标了 persist 的端点），写成 rmc-backup 格式的 JSON。'),
		el('div', { class: 'row' }, btnBackup));

	const cardRestore = el('div', { class: 'card' },
		el('h3', { text: '恢复' }),
		el('p', { class: 'hint' }, '先做逐条 diff（只读），确认后再写入；写后读回，被限幅/拒绝会标出来。'),
		el('div', { class: 'row' }, btnRestore, btnApply),
		status, diffWrap);

	const cardFactory = el('div', { class: 'card' },
		el('h3', { text: '恢复出厂' }),
		el('p', { class: 'hint' }, 'reset_config = 写一份默认配置并重启；erase_config = 真擦两页（参数/零点/标定全丢，自动重启）。'),
		el('div', { class: 'row' }, btnReset, btnFactory));

	root.append(el('div', { class: 'cards' }, cardBackup, cardRestore, cardFactory));

	async function backup() {
		const dev = requireDevice(store);
		if (!dev) return;
		btnBackup.disabled = true;
		try {
			const data = await dev.backup((done, total, name) => {
				status.textContent = `读取 ${done}/${total}：${name}`;
			});
			status.textContent = `已备份 ${Object.keys(data.values).length} 项（CRC ${data.descriptor_crc}）`;
			download(`rmc-backup-node${dev.node}-${Date.now()}.json`, JSON.stringify(data, null, 2));
			store.log('info', `备份 ${Object.keys(data.values).length} 项`);
		} catch (error) {
			status.textContent = '备份失败：' + error.message;
			toast('备份失败：' + error.message, 'err');
		} finally {
			btnBackup.disabled = false;
		}
	}

	async function chooseRestore() {
		const dev = requireDevice(store);
		if (!dev) return;
		const file = await pickFile('.json,application/json');
		if (!file) return;
		let data;
		try {
			data = JSON.parse(await file.text());
		} catch (error) {
			toast('不是合法 JSON：' + error.message, 'err');
			return;
		}
		if (!data || typeof data !== 'object') {
			toast('备份文件格式不对', 'err');
			return;
		}
		pending = data;
		btnApply.disabled = false;
		status.textContent = `已载入 ${Object.keys(data.values || data).length} 项，正在做只读比对…`;
		try {
			const results = await dev.restore(data, { dryRun: true });
			renderDiff(results);
			const diff = results.filter((r) => r.status === '将写入').length;
			status.textContent = `${file.name}：将写入 ${diff} 项，其余相同/跳过/只读`;
		} catch (error) {
			status.textContent = '比对失败：' + error.message;
		}
	}

	async function applyRestore() {
		const dev = requireDevice(store);
		if (!dev || !pending) return;
		if (!confirmDanger('把备份写入设备并读回校验？\n\n参数会立即生效；需要保存到 flash 时另点 action.save。')) return;
		btnApply.disabled = true;
		try {
			const results = await dev.restore(pending, {
				onProgress: (done, total) => { status.textContent = `写入 ${done}/${total}…`; },
			});
			renderDiff(results);
			const written = results.filter((r) => r.status === '已写入').length;
			const failed = results.filter((r) => r.status === '失败').length;
			status.textContent = `写入完成：${written} 项成功，${failed} 项失败`;
			toast(`恢复完成：${written} 项${failed ? `，${failed} 项失败` : ''}`, failed ? 'err' : 'ok');
		} catch (error) {
			status.textContent = '写入失败：' + error.message;
			toast('写入失败：' + error.message, 'err');
		} finally {
			btnApply.disabled = false;
		}
	}

	function renderDiff(results) {
		clear(diffWrap);
		if (!results.length) return;
		const table = el('table', { class: 'diff' },
			el('thead', {}, el('tr', {},
				el('th', { text: '参数' }), el('th', { text: '当前' }),
				el('th', { text: '目标' }), el('th', { text: '结果' }))));
		const tbody = el('tbody', {});
		for (const row of results) {
			const cls = row.status === '失败' ? 'err' : row.status === '已写入' ? 'ok' : '';
			tbody.append(el('tr', {},
				el('td', { class: 'name', text: row.name }),
				el('td', { text: fmt(row.before) }),
				el('td', { text: fmt(row.after === null ? '' : row.after) }),
				el('td', { class: cls, text: row.status + (row.error ? '：' + row.error : '') })));
		}
		table.append(tbody);
		diffWrap.append(table);
	}

	async function resetConfig() {
		const dev = requireDevice(store);
		if (!dev) return;
		if (!dev.byName.has('action.reset_config')) {
			toast('本固件没有 action.reset_config', 'err');
			return;
		}
		if (!confirmDanger('写回默认配置并重启？当前参数会被覆盖（标定状态也会被清）。')) return;
		try {
			await dev.call('action.reset_config');
			toast('已受理：设备会保存默认值并重启', 'ok', 8000);
		} catch (error) {
			toast('失败：' + error.message, 'err');
		}
	}

	async function factoryReset() {
		const dev = requireDevice(store);
		if (!dev) return;
		if (!dev.byName.has('action.erase_config')) {
			toast('本固件没有 action.erase_config', 'err');
			return;
		}
		if (!confirmDanger('真擦除配置页（参数/零点/标定全部丢失）并重启？\n\n不可逆，只能重新标定。')) return;
		if (!confirmDanger('确认执行恢复出厂？')) return;
		try {
			await dev.call('action.erase_config');
			toast('已受理：擦除两页后自动重启', 'err', 9000);
			store.log('warn', '已请求 erase_config（恢复出厂）');
		} catch (error) {
			toast('失败：' + error.message, 'err');
		}
	}

	function sync() {
		if (store.device === device) return;
		device = store.device;
		pending = null;
		btnApply.disabled = true;
		clear(diffWrap);
		status.textContent = device ? '' : '先选择节点。';
	}

	store.on(sync);
	sync();
}
