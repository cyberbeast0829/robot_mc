// 固件页：CAN OTA（独立适配器，或新 OpenBootloader 的控制器 USB-CDC SLCAN 直连）与变砖恢复。
//
// 直连控制器 USB 时，App→bootloader 和 GO→App 都会让 CDC 断线并重新枚举：
// 页面等设备回来，通过 getPorts() 取新 SerialPort 句柄重开（旧句柄兜底）；
// 期间暂时摘下 main 的 onDisconnect，避免它清掉 store 里的 port（升级完成后
// 还要靠它重连）。独立适配器不断线。

import { el, pickFile, toast, ts } from './dom.js';
import { reopenSlcan } from '../core/slcan.js';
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
			'支持独立 CANable/适配器（500 kbit/s），也支持新 OpenBootloader 的 USB-CDC SLCAN 直连：'
			+ '直连时 App 进 bootloader / GO 回 App 会让串口断线重枚举，页面会自动等同一个串口回来并重开。'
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
			+ (enter ? 'App 会先进 bootloader（直连控制器 USB 时，串口会短暂消失并在 bootloader 枚举后自动重开）。\n\n' : '')
			+ '不要断电。继续？';
		if (!window.confirm(text)) return;

		busy = true;
		btnUpgrade.disabled = true;
		log.textContent = '';
		progress.firstChild.style.width = '0%';
		const originalBitrate = store.state.bitrate;
		const originalFd = store.state.fd;
		let bitrateSwitched = false;
		let upgraded = false;

		// 直连控制器 USB 时，App→bootloader / GO→App 的 CDC 断线重枚举是预期行为。
		// 这段时间不能让 main 的 onDisconnect 清掉 store.state.port（成功后还要用同一个
		// 已授权设备重连）；但仍用 subscribeDrop 等「真的掉线了」再继续下一步。
		const originalOnDisconnect = port.onDisconnect;
		port.onDisconnect = null;
		const waitForDrop = (timeoutMs) => new Promise((resolve) => {
			if (!port.isOpen) { resolve(true); return; }
			// 演示设备（MockDevicePort）没有 subscribeDrop；独立适配器有但不会断，
			// 两者都等满超时后按「没掉线」继续。
			if (typeof port.subscribeDrop !== 'function') {
				setTimeout(() => resolve(false), timeoutMs);
				return;
			}
			let timer = null;
			const off = port.subscribeDrop(() => {
				clearTimeout(timer);
				off();
				resolve(true);
			});
			timer = setTimeout(() => { off(); resolve(false); }, timeoutMs);
		});
		try {
			if (enter && store.device) {
				logLine('info', '让 App 进入 bootloader…');
				await store.device.call('action.enter_bootloader_mode');
				if (await waitForDrop(1500)) {
					// 控制器自带的 USB CDC：App 的 SLCAN 口已消失，等 bootloader 的
					// CDC-SLCAN 重新枚举（新 OpenBootloader 才有），并用 getPorts() 的新句柄打开。
					logLine('info', '控制器 USB CDC 已断开，等待 bootloader 重新枚举…');
					await reopenSlcan(port, { bitrate: BOOTLOADER_BITRATE, fd: false, dataBitrate: 5000000 }, {
						timeoutMs: 8000, intervalMs: 200,
						onRetry: (attempt) => {
							if (attempt === 1 || attempt % 8 === 0) logLine('dim', '等待 bootloader 的 USB CDC…');
						},
					});
					logLine('info', `已重新打开 bootloader CDC（${BOOTLOADER_BITRATE / 1000} kbit/s）`);
				} else {
					// 独立 CANable/适配器：控制器复位不影响适配器，直接切到 bootloader 速率。
					logLine('info', `切换到 ${BOOTLOADER_BITRATE / 1000} kbit/s…`);
					await port.setBitrate(BOOTLOADER_BITRATE);
					bitrateSwitched = true;
				}
			} else {
				logLine('info', `切换到 ${BOOTLOADER_BITRATE / 1000} kbit/s…`);
				await port.setBitrate(BOOTLOADER_BITRATE);
				bitrateSwitched = true;
			}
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
			logLine('ok', '升级完成，等待 App 重新启动并枚举…');
			upgraded = true;
		} catch (error) {
			logLine('err', '升级失败：' + error.message);
			toast('升级失败：' + error.message, 'err', 12000);
		} finally {
			if (upgraded) {
				// 先留一点 App 启动时间（独立适配器一直在，不能等枚举事件）。注意这里
				// 到 reconnect 成功之前不能恢复 onDisconnect：GO 之后的 CDC 掉线会在
				// 这 1.5 s 或 reconnect 期间发生，main 的 onDisconnect 会 resetConnection
				// 把 store.state.port 清掉，ctx.reconnect 就拿不到要重开的 SerialPort
				// （日志表现就是“固件已写入，但没能自动重连 App”，且立即失败）。
				await new Promise((resolve) => setTimeout(resolve, 1500));
				// 独立适配器仍在；直连 USB 时 GO 后 bootloader 断开、App 重新枚举。
				// reopenSlcan 会取重枚举后的新 SerialPort 句柄（最多 8 s），成功后重新扫描总线。
				const ok = await ctx.reconnect?.();
				port.onDisconnect = originalOnDisconnect;
				if (ok !== false) toast('升级完成，已重新连接 App', 'ok', 8000);
				else logLine('err', '固件已写入，但没能自动重连 App。请重新点「连接」。');
			} else {
				port.onDisconnect = originalOnDisconnect;
				if (!port.isOpen) {
					// 直连 USB 在进 bootloader 之后失败：连接已经没了，让 main 恢复未连接 UI。
					try { originalOnDisconnect?.(); } catch { /* ignore */ }
					if (!bitrateSwitched) logLine('warn', '串口已断开；重新连接后再试（bootloader 停在 500 kbit/s）。');
				} else if (bitrateSwitched) {
					// 失败时不能把独立适配器留在 500 kbit/s，否则后续总线操作全部失配。
					try {
						await port.setBitrate(originalBitrate, { fd: originalFd, dataBitrate: originalFd ? 5000000 : 0 });
					} catch {
						logLine('warn', '没能把适配器切回原速率，请手动重连。');
					}
				}
			}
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
