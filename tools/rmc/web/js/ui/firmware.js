// 固件页：CAN OTA（独立适配器）与变砖恢复。
//
// ⚠ 控制器进 bootloader 后它自己的 USB CDC 会消失；升级必须用独立的
//    CANable/适配器接在 CAN 总线上。UI 用显式确认框讲清楚这件事。

import { el, pickFile, toast, ts } from './dom.js';
import {
	BOOTLOADER_BITRATE, loadFirmware, pagesFor,
	recoverLoop, upgradeFirmware, validateImage,
} from '../core/ota.js';

export function mountFirmware(ctx, root) {
	const { store } = ctx;
	let firmware = null; // { name, bytes }
	let busy = false;

	const fileLabel = el('span', { class: 'hint', text: '未选择文件' });
	const btnPick = el('button', { text: '选择 .bin / .hex…', onclick: () => chooseFile() });
	const btnUpgrade = el('button', { class: 'primary', text: '开始升级', disabled: true, onclick: () => runUpgrade() });
	const chkEnter = el('input', { type: 'checkbox', checked: true });
	const chkVerify = el('input', { type: 'checkbox', checked: true });
	const inChunk = el('input', { type: 'number', value: '256', min: '1', max: '256', style: { width: '5em' } });
	const progress = el('div', { class: 'ota-progress' }, el('i', {}));
	const progressText = el('div', { class: 'hint' });
	const log = el('pre', { class: 'flashlog' });

	const cardUpgrade = el('div', { class: 'card' },
		el('h3', { text: 'CAN OTA（OpenBootloader）' }),
		el('p', { class: 'hint' },
			'需要独立的 CANable/适配器接在 CAN 总线上（500 kbit/s）。'
			+ '如果当前连接的是控制器自带的 USB SLCAN 口，进 bootloader 时串口会消失，升级必然中断。'
			+ 'App 区 0x08008000..0x0807BFFF；配置页不会被擦。'),
		el('div', { class: 'row' }, btnPick, fileLabel),
		el('div', { class: 'row' },
			el('label', { class: 'hint' }, chkEnter, ' 自动让 App 进 bootloader'),
			el('label', { class: 'hint' }, chkVerify, ' 回读校验'),
			el('label', { class: 'hint' }, '块大小 ', inChunk, ' B')),
		el('div', { class: 'row' }, btnUpgrade),
		progress, progressText, log);

	const inSeconds = el('input', { type: 'number', value: '60', min: '5', max: '300', style: { width: '5em' } });
	const btnRecover = el('button', { text: '开始恢复（先点这个，再给板子上电）', onclick: () => runRecover() });
	const recoverLog = el('pre', { class: 'flashlog' });

	const cardRecover = el('div', { class: 'card' },
		el('h3', { text: '变砖恢复' }),
		el('p', { class: 'hint' },
			'App 起不来/连不上时：适配器保持 500 kbit/s 连续发 SYNC，bootloader 每次复位后有 200 ms 握手窗口。'
			+ '点开始后给板子上电（或按复位），抓到 ACK 就可以直接接着刷。'),
		el('div', { class: 'row' }, el('label', { class: 'hint' }, '等待 ', inSeconds, ' s'), btnRecover),
		recoverLog);

	root.append(el('div', { class: 'cards' }, cardUpgrade, cardRecover));

	function logLine(kind, text) {
		const line = `[${ts()}] ${text}\n`;
		log.textContent += line;
		if (log.textContent.length > 60000) log.textContent = log.textContent.slice(-40000);
		log.scrollTop = log.scrollHeight;
		store.log(kind, text);
	}

	function recoverLine(kind, text) {
		recoverLog.textContent += `[${ts()}] ${text}\n`;
		recoverLog.scrollTop = recoverLog.scrollHeight;
		store.log(kind, text);
	}

	async function chooseFile() {
		const file = await pickFile('.bin,.hex,.ihx,application/octet-stream');
		if (!file) return;
		const bytes = new Uint8Array(await file.arrayBuffer());
		try {
			const segments = loadFirmware(file.name, bytes);
			validateImage(segments);
			const pages = pagesFor(segments);
			const total = segments.reduce((n, s) => n + s.data.length, 0);
			firmware = { name: file.name, bytes, segments, pages, total };
			fileLabel.textContent = `${file.name}  ${total} 字节，${segments.length} 段，擦 ${pages.length} 页`;
			btnUpgrade.disabled = false;
			progressText.textContent = '';
		} catch (error) {
			firmware = null;
			btnUpgrade.disabled = true;
			fileLabel.textContent = file.name + '（不可用）';
			toast('固件文件不可用：' + error.message, 'err', 9000);
		}
	}

	async function runUpgrade() {
		if (busy) return;
		if (!firmware) {
			toast('先选择固件文件', 'err');
			return;
		}
		const bus = store.bus;
		const port = bus?.port;
		if (!port) {
			toast('先连接串口（适配器）', 'err');
			return;
		}
		const enter = chkEnter.checked;
		const text = `即将通过 ${port.describe ? port.describe() : '当前适配器'} 升级：\n\n`
			+ `${firmware.name}\n${firmware.total} 字节，擦除页 ${firmware.pages.join(',')}\n\n`
			+ (enter ? 'App 会先进 bootloader（若适配器就是控制器自带的 USB 口，这一步会让串口消失，升级会失败）。\n\n' : '')
			+ '不要断电。继续？';
		if (!window.confirm(text)) return;

		busy = true;
		btnUpgrade.disabled = true;
		log.textContent = '';
		progress.firstChild.style.width = '0%';
		const originalBitrate = store.state.bitrate;
		let bitrateSwitched = false;
		let upgraded = false;
		try {
			if (enter && store.device) {
				logLine('info', '让 App 进入 bootloader…');
				await store.device.call('action.enter_bootloader_mode');
				await new Promise((resolve) => setTimeout(resolve, 900));
			}
			logLine('info', `切换到 ${BOOTLOADER_BITRATE / 1000} kbit/s…`);
			await port.setBitrate(BOOTLOADER_BITRATE);
			bitrateSwitched = true;
			const result = await upgradeFirmware({
				port,
				segments: firmware.segments,
				pages: firmware.pages,
				chunkSize: Math.max(1, Math.min(256, Number(inChunk.value) || 256)),
				verify: chkVerify.checked,
				onLog: logLine,
				onProgress: (done, total) => {
					progress.firstChild.style.width = ((done / total) * 100).toFixed(1) + '%';
					progressText.textContent = `写入 ${done}/${total} 字节（${((done / total) * 100).toFixed(1)}%）`;
				},
			});
			progress.firstChild.style.width = '100%';
			progressText.textContent = `完成：${result.bytes} 字节，${result.pages.length} 页`;
			logLine('ok', '升级完成，等待 App 启动…');
			await new Promise((resolve) => setTimeout(resolve, 1500));
			upgraded = true;
			ctx.reconnect?.();
			toast('升级完成', 'ok', 8000);
		} catch (error) {
			logLine('err', '升级失败：' + error.message);
			toast('升级失败：' + error.message, 'err', 12000);
		} finally {
			// 成功/失败都要还原适配器速率（失败时留在 500 kbit/s 会让后续总线操作
			// 全部失配，用户还得手动重连）；成功后先还原再重连，失败时同样还原。
			if (bitrateSwitched) {
				try {
					await port.setBitrate(originalBitrate);
				} catch {
					logLine('warn', '没能把适配器切回原速率，请手动重连。');
				}
			}
			if (upgraded) ctx.reconnect?.();
			busy = false;
			btnUpgrade.disabled = !firmware;
		}
	}

	async function runRecover() {
		if (busy) return;
		const port = store.bus?.port;
		if (!port) {
			toast('先连接适配器（可不要节点）', 'err');
			return;
		}
		const seconds = Math.max(5, Number(inSeconds.value) || 60);
		if (!window.confirm(`连续发 SYNC ${seconds} s。\n\n现在给板子上电/复位，让 bootloader 的 200 ms 窗口抓到握手。开始？`)) return;
		busy = true;
		btnRecover.disabled = true;
		recoverLog.textContent = '';
		try {
			recoverLine('info', `切换到 ${BOOTLOADER_BITRATE / 1000} kbit/s…`);
			await port.setBitrate(BOOTLOADER_BITRATE);
			const ok = await recoverLoop({ port, seconds, onLog: recoverLine });
			if (ok) {
				recoverLine('ok', '已停在 bootloader：现在可以选固件点「开始升级」（取消勾选自动进 bootloader）。');
				toast('恢复成功：bootloader 在线', 'ok', 9000);
			} else {
				recoverLine('err', '等待超时：没有抓到 SYNC 应答。检查接线/终端电阻/适配器速率，再试一次。');
			}
		} catch (error) {
			recoverLine('err', '恢复失败：' + error.message);
		} finally {
			busy = false;
			btnRecover.disabled = false;
		}
	}

	store.on(() => {
		// 断开时不让按升级
		if (!store.bus) btnUpgrade.disabled = true;
		else if (firmware && !busy) btnUpgrade.disabled = false;
	});
}
