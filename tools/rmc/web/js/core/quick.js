// 参数页顶部的常用动作：标定 / 保存到 flash / 重启。
//
// 这里只放**可测的流程逻辑**（轮询进度、判定成败），DOM 在 ui/tree.js。
// 判据来自固件：
//   - `telemetry.mode`（FSM 状态，0 = MENU_MODE / 1 = CALIBRATION_MODE / 7 = FAULT）
//   - 标定成功会把 `config.pre_calibrated` 置 1 并自动写 flash
//   - `system.prefs_sequence` 每次写 flash 递增（比 `save_status` 可靠：后者是"最近一次"
//     的结果，可能停在之前某次操作上）
//   - `system.save_status`：0 未执行 / 1 成功 / 2 门极使能跳过 / 3 写失败

export const FSM_MODE = { MENU: 0, CALIBRATION: 1, MOTOR: 2, SETUP: 4, ENCODER: 5, FAULT: 7 };

const defaultSleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

function num(value) {
	const parsed = Number(value);
	return Number.isFinite(parsed) ? parsed : NaN;
}

/**
 * 执行 `action.calibrate` 并等到 FSM 回到 MENU_MODE。
 * 成功判据是 `config.pre_calibrated === true`（固件标定收尾时会置位并写 flash）。
 * @returns {Promise<{ok: boolean, message: string}>}
 */
export async function runCalibration(device, {
	pollMs = 600, timeoutMs = 180000, startTimeoutMs = 8000,
	onProgress = () => {}, sleep = defaultSleep, now = () => Date.now(),
} = {}) {
	const mode = num(await device.readOptional('telemetry.mode'));
	if (Number.isFinite(mode) && mode !== FSM_MODE.MENU) {
		return {
			ok: false,
			message: `现在不是 MENU_MODE（telemetry.mode=${mode}）：先失能/退出当前模式再标定`,
		};
	}
	try {
		await device.call('action.calibrate');
	} catch (error) {
		return { ok: false, message: '请求标定失败：' + error.message };
	}

	const t0 = now();
	let sawCalibrating = false;
	onProgress('等待标定启动…');
	while (now() - t0 < timeoutMs) {
		await sleep(pollMs);
		const elapsed = ((now() - t0) / 1000).toFixed(0);
		const state = num(await device.readOptional('telemetry.mode'));
		if (state === FSM_MODE.CALIBRATION) {
			sawCalibrating = true;
			onProgress(`标定中… ${elapsed} s`);
			continue;
		}
		if (!sawCalibrating) {
			if (Number.isFinite(state) && state === FSM_MODE.MENU
				&& now() - t0 < startTimeoutMs) {
				onProgress(`等待标定启动… ${elapsed} s`);
				continue;
			}
			if (Number.isFinite(state) && state !== FSM_MODE.MENU && state !== FSM_MODE.CALIBRATION) {
				return { ok: false, message: `标定没有启动，FSM 去了 mode=${state}` };
			}
			if (now() - t0 >= startTimeoutMs) {
				return {
					ok: false,
					message: `等不到标定启动（${(startTimeoutMs / 1000).toFixed(0)} s）：`
						+ '检查固件前置条件 state.state == MENU_MODE',
				};
			}
			continue;
		}
		// 离开 CALIBRATION_MODE
		if (state === FSM_MODE.FAULT) {
			const fault = await device.readOptional('telemetry.fault');
			return { ok: false, message: `标定期间进入 FAULT_MODE（telemetry.fault=${fault ?? '?'}）` };
		}
		const calibrated = await device.readOptional('config.pre_calibrated');
		const seq = await device.readOptional('system.prefs_sequence');
		if (calibrated === true) {
			return {
				ok: true,
				message: '标定完成（PRE_CALIBRATED=1，已自动写入 flash'
					+ (seq === undefined ? '）' : `，序列号 ${seq}）`),
			};
		}
		return {
			ok: false,
			message: '标定结束但 PRE_CALIBRATED 仍为 0：标定失败（不写 flash），看串口日志/接线',
		};
	}
	return { ok: false, message: `标定超时（${(timeoutMs / 1000).toFixed(0)} s）：检查设备是否卡住` };
}

/**
 * 执行 `action.save`，等 `system.prefs_sequence` 递增（写 flash 的唯一可靠信号）。
 * @returns {Promise<{ok: boolean, message: string}>}
 */
export async function runSaveFlash(device, {
	pollMs = 300, timeoutMs = 15000, onProgress = () => {}, sleep = defaultSleep,
	now = () => Date.now(),
} = {}) {
	const gate = await device.readOptional('telemetry.gate_drive');
	if (gate === true) {
		return { ok: false, message: '门极还在使能（telemetry.gate_drive=1）：固件会跳过写 flash，请先失能' };
	}
	const seqBefore = num(await device.readOptional('system.prefs_sequence'));
	try {
		await device.call('action.save');
	} catch (error) {
		return { ok: false, message: '请求保存失败：' + error.message };
	}

	const t0 = now();
	onProgress('等待写入 flash…');
	while (now() - t0 < timeoutMs) {
		await sleep(pollMs);
		const seq = num(await device.readOptional('system.prefs_sequence'));
		if (Number.isFinite(seqBefore) && Number.isFinite(seq) && seq > seqBefore) {
			return { ok: true, message: `已保存到 flash（序列号 ${seqBefore} → ${seq}）` };
		}
		const status = num(await device.readOptional('system.save_status'));
		if (status === 2) return { ok: false, message: '固件跳过了保存（save_status=2：门极使能中）' };
		if (status === 3) return { ok: false, message: '写 flash 失败（save_status=3）' };
		if (!Number.isFinite(seqBefore) && status === 1) {
			return { ok: true, message: '已保存到 flash（save_status=1）' };
		}
		onProgress(`等待写入… ${((now() - t0) / 1000).toFixed(1)} s`);
	}
	return { ok: false, message: '保存超时：看串口日志（页擦除可能较慢），或检查 system.save_status' };
}
