// 零依赖 Canvas 表盘：只负责显示，量程/读数/控制语义仍由 motion.js 决定。
//
// 主表盘仿 MotorWizard 的「中间大表 + 中心操作键」，小表盘只画刻度和指针，
// 数值放在 HTML 里（便于选中、读屏和窄屏布局）。

const TAU = Math.PI * 2;
const RAD = Math.PI / 180;
const FONT = '"Segoe UI", "Microsoft YaHei", system-ui, sans-serif';
const COLORS = {
	brand: '#2f90ff',
	target: '#ffb04a',
	fg: '#e8eef6',
	muted: '#8492a5',
	tick: '#8e9db0',
	ring: '#303b4b',
	hub: '#1a1f27',
};

export function clamp(value, min, max) {
	if (!(max > min)) return min;
	if (value < min) return min;
	if (value > max) return max;
	return value;
}

/** 把任意读数归一化到 0..1；非数字返回 NaN。 */
export function ratioFor(value, min, max) {
	if (typeof value === 'string' && !value.trim()) return NaN;
	const v = Number(value);
	if (!Number.isFinite(v) || !(max > min)) return NaN;
	return clamp((v - min) / (max - min), 0, 1);
}

/** Canvas 角度：0° 向右，顺时针增加；默认从 135° 扫到 405°（底部留缺口）。 */
export function gaugeAngle(value, min, max, startDeg = 135, endDeg = 405) {
	const ratio = ratioFor(value, min, max);
	if (!Number.isFinite(ratio)) return null;
	return (startDeg + (endDeg - startDeg) * ratio) * RAD;
}

/** 向上取一个适合作刻度上限的数；0/NaN 用 fallback。 */
export function niceCeil(value, fallback = 1) {
	const v = Math.abs(Number(value));
	if (!Number.isFinite(v) || v === 0) return fallback;
	const power = 10 ** Math.floor(Math.log10(v));
	const steps = [1, 1.2, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10];
	for (const step of steps) {
		const candidate = step * power;
		if (candidate + 1e-9 >= v) return Number(candidate.toPrecision(6));
	}
	return Number((10 * power).toPrecision(6));
}

/** 位置表盘用：转成 [-180, 180) 的有符号角度，只用于表盘指针。 */
export function wrapSignedDeg(deg) {
	const value = Number(deg);
	if (!Number.isFinite(value)) return NaN;
	return ((value + 180) % 360 + 360) % 360 - 180;
}

function finiteOrNaN(value) {
	const number = Number(value);
	return Number.isFinite(number) ? number : NaN;
}

export class Gauge {
	constructor(canvas, {
		compact = false,
		accent = COLORS.brand,
		targetColor = COLORS.target,
	} = {}) {
		this.canvas = canvas;
		this.ctx = canvas.getContext('2d');
		this.compact = compact;
		this.accent = accent;
		this.targetColor = targetColor;
		this.min = -100;
		this.max = 100;
		this.title = '';
		this.valueText = '';
		this.targetText = '';
		this.ariaLabel = '';
		this.wantedValue = NaN;
		this.wantedTarget = NaN;
		this.shownValue = NaN;
		this.shownTarget = NaN;
		this.raf = 0;
		this.resizeObserver = typeof ResizeObserver !== 'undefined'
			? new ResizeObserver(() => this.draw())
			: null;
		this.resizeObserver?.observe(canvas);
		this.draw();
	}

	update({
		min, max, value, target, title, valueText, targetText, ariaLabel,
	} = {}) {
		const contextChanged = (typeof title === 'string' && title !== this.title)
			|| (Number.isFinite(min) && Number.isFinite(max) && max > min
				&& (min !== this.min || max !== this.max));
		if (Number.isFinite(min) && Number.isFinite(max) && max > min) {
			this.min = min;
			this.max = max;
		}
		if (value !== undefined) this.wantedValue = finiteOrNaN(value);
		if (target !== undefined) this.wantedTarget = finiteOrNaN(target);
		if (typeof title === 'string') this.title = title;
		if (typeof valueText === 'string') this.valueText = valueText;
		if (typeof targetText === 'string') this.targetText = targetText;
		if (typeof ariaLabel === 'string') this.ariaLabel = ariaLabel;
		if (this.ariaLabel) this.canvas.setAttribute('aria-label', this.ariaLabel);
		// 切换模式/量程时直接落到新刻度，避免把上一模式的单位插值到新表盘上。
		if (contextChanged) {
			this.shownValue = this.wantedValue;
			this.shownTarget = this.wantedTarget;
		}
		this.schedule();
	}

	schedule() {
		if (this.raf) return;
		this.raf = requestAnimationFrame(() => this.frame());
	}

	frame() {
		this.raf = 0;
		let moving = false;
		const follow = (shown, wanted) => {
			if (!Number.isFinite(wanted)) return NaN;
			if (!Number.isFinite(shown)) return wanted;
			const delta = wanted - shown;
			const epsilon = Math.max(1e-9, (this.max - this.min) * 0.0015);
			if (Math.abs(delta) <= epsilon) return wanted;
			moving = true;
			return shown + delta * 0.28;
		};
		this.shownValue = follow(this.shownValue, this.wantedValue);
		this.shownTarget = follow(this.shownTarget, this.wantedTarget);
		this.draw();
		if (moving) this.schedule();
	}

	resize() {
		const dpr = Math.min(2.5, window.devicePixelRatio || 1);
		const rect = this.canvas.getBoundingClientRect();
		const width = Math.floor(rect.width);
		const height = Math.floor(rect.height);
		if (width < 16 || height < 16) return null;
		const pixelWidth = Math.round(width * dpr);
		const pixelHeight = Math.round(height * dpr);
		if (this.canvas.width !== pixelWidth || this.canvas.height !== pixelHeight) {
			this.canvas.width = pixelWidth;
			this.canvas.height = pixelHeight;
		}
		this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
		return { width, height };
	}

	draw() {
		const size = this.resize();
		if (!size) return;
		const { width, height } = size;
		this.ctx.clearRect(0, 0, width, height);
		if (this.compact) this.drawMini(width, height);
		else this.drawMain(width, height);
	}

	drawMain(width, height) {
		const ctx = this.ctx;
		const cx = width / 2;
		const cy = height * 0.456;
		const radius = Math.min(width * 0.43, height * 0.36);
		const start = 135 * RAD;
		const sweep = 270 * RAD;

		ctx.lineWidth = 1;
		ctx.strokeStyle = 'rgba(119, 139, 164, .28)';
		ctx.beginPath();
		ctx.arc(cx, cy, radius, 0, TAU);
		ctx.stroke();

		// 刻度：40 个小格，每 1/4 一圈一个主刻度文字。
		for (let i = 0; i <= 40; i++) {
			const major = i % 10 === 0;
			const angle = start + sweep * (i / 40);
			const inner = radius - (major ? Math.max(12, radius * 0.12) : Math.max(5, radius * 0.05));
			ctx.beginPath();
			ctx.moveTo(cx + Math.cos(angle) * (radius - 1), cy + Math.sin(angle) * (radius - 1));
			ctx.lineTo(cx + Math.cos(angle) * inner, cy + Math.sin(angle) * inner);
			ctx.strokeStyle = major ? COLORS.tick : 'rgba(112, 129, 151, .6)';
			ctx.lineWidth = major ? 1.6 : 1;
			ctx.stroke();
		}

		ctx.fillStyle = COLORS.muted;
		ctx.textAlign = 'center';
		ctx.textBaseline = 'middle';
		ctx.font = `${Math.max(9, Math.round(radius * 0.078))}px ${FONT}`;
		for (let i = 0; i <= 4; i++) {
			const ratio = i / 4;
			const angle = start + sweep * ratio;
			const value = this.min + (this.max - this.min) * ratio;
			const labelRadius = radius * 0.79;
			ctx.fillText(
				this.tickText(value),
				cx + Math.cos(angle) * labelRadius,
				cy + Math.sin(angle) * labelRadius,
			);
		}

		const valueRatio = ratioFor(this.shownValue, this.min, this.max);
		if (Number.isFinite(valueRatio) && valueRatio > 0) {
			ctx.beginPath();
			ctx.arc(cx, cy, radius - 3, start, start + sweep * valueRatio);
			ctx.strokeStyle = this.accent;
			ctx.lineWidth = Math.max(2.5, radius * 0.026);
			ctx.lineCap = 'round';
			ctx.stroke();
		}

		const targetAngle = gaugeAngle(this.shownTarget, this.min, this.max, 135, 405);
		if (targetAngle !== null) {
			ctx.save();
			ctx.translate(cx, cy);
			ctx.rotate(targetAngle);
			ctx.fillStyle = this.targetColor;
			ctx.beginPath();
			ctx.moveTo(radius + 7, 0);
			ctx.lineTo(radius - 4, -5);
			ctx.lineTo(radius - 4, 5);
			ctx.closePath();
			ctx.fill();
			ctx.restore();
		}

		const needleAngle = gaugeAngle(this.shownValue, this.min, this.max, 135, 405);
		if (needleAngle !== null) {
			ctx.save();
			ctx.translate(cx, cy);
			ctx.rotate(needleAngle);
			ctx.beginPath();
			ctx.moveTo(-radius * 0.10, 0);
			ctx.lineTo(radius * 0.80, 0);
			ctx.strokeStyle = 'rgba(240, 246, 255, .94)';
			ctx.lineWidth = Math.max(2, radius * 0.018);
			ctx.lineCap = 'round';
			ctx.stroke();
			ctx.restore();
		}

		ctx.beginPath();
		ctx.arc(cx, cy, Math.max(5, radius * 0.072), 0, TAU);
		ctx.fillStyle = COLORS.hub;
		ctx.fill();
		ctx.strokeStyle = this.accent;
		ctx.lineWidth = 1.4;
		ctx.stroke();

		ctx.textAlign = 'center';
		ctx.textBaseline = 'middle';
		ctx.fillStyle = COLORS.fg;
		ctx.font = `600 ${Math.max(17, Math.round(radius * 0.19))}px ${FONT}`;
		ctx.fillText(this.valueText || '—', cx, height * 0.845);
		ctx.fillStyle = this.targetColor;
		ctx.font = `${Math.max(10, Math.round(radius * 0.078))}px ${FONT}`;
		ctx.fillText(this.targetText || '', cx, height * 0.925);

		if (this.title) {
			ctx.fillStyle = COLORS.muted;
			ctx.font = `500 ${Math.max(10, Math.round(radius * 0.08))}px ${FONT}`;
			ctx.fillText(this.title, cx, Math.max(12, cy - radius - 10));
		}
	}

	drawMini(width, height) {
		const ctx = this.ctx;
		const cx = width / 2;
		const cy = height * 0.49;
		const radius = Math.min(width * 0.44, height * 0.46);
		const start = 140 * RAD;
		const sweep = 260 * RAD;

		ctx.lineWidth = 1;
		ctx.strokeStyle = COLORS.ring;
		ctx.beginPath();
		ctx.arc(cx, cy, radius, 0, TAU);
		ctx.stroke();

		for (let i = 0; i <= 24; i++) {
			const major = i % 6 === 0;
			const angle = start + sweep * (i / 24);
			const inner = radius - (major ? Math.max(4, radius * 0.16) : Math.max(2, radius * 0.08));
			ctx.beginPath();
			ctx.moveTo(cx + Math.cos(angle) * (radius - 1), cy + Math.sin(angle) * (radius - 1));
			ctx.lineTo(cx + Math.cos(angle) * inner, cy + Math.sin(angle) * inner);
			ctx.strokeStyle = major ? 'rgba(160, 178, 200, .72)' : 'rgba(112, 129, 151, .55)';
			ctx.lineWidth = major ? 1.2 : 0.8;
			ctx.stroke();
		}

		const valueRatio = ratioFor(this.shownValue, this.min, this.max);
		if (Number.isFinite(valueRatio) && valueRatio > 0) {
			ctx.beginPath();
			ctx.arc(cx, cy, radius - 2, start, start + sweep * valueRatio);
			ctx.strokeStyle = this.accent;
			ctx.lineWidth = Math.max(1.8, radius * 0.065);
			ctx.lineCap = 'round';
			ctx.stroke();
		}

		const targetAngle = gaugeAngle(this.shownTarget, this.min, this.max, 140, 400);
		if (targetAngle !== null) {
			ctx.save();
			ctx.translate(cx, cy);
			ctx.rotate(targetAngle);
			ctx.fillStyle = this.targetColor;
			ctx.beginPath();
			ctx.moveTo(radius + 4, 0);
			ctx.lineTo(radius - 2, -3.2);
			ctx.lineTo(radius - 2, 3.2);
			ctx.closePath();
			ctx.fill();
			ctx.restore();
		}

		const needleAngle = gaugeAngle(this.shownValue, this.min, this.max, 140, 400);
		if (needleAngle !== null) {
			ctx.save();
			ctx.translate(cx, cy);
			ctx.rotate(needleAngle);
			ctx.beginPath();
			ctx.moveTo(-radius * 0.09, 0);
			ctx.lineTo(radius * 0.76, 0);
			ctx.strokeStyle = 'rgba(239, 246, 255, .92)';
			ctx.lineWidth = Math.max(1.5, radius * 0.075);
			ctx.lineCap = 'round';
			ctx.stroke();
			ctx.restore();
		}

		ctx.beginPath();
		ctx.arc(cx, cy, Math.max(2.4, radius * 0.16), 0, TAU);
		ctx.fillStyle = COLORS.hub;
		ctx.fill();
		ctx.strokeStyle = this.accent;
		ctx.lineWidth = 1;
		ctx.stroke();
	}

	tickText(value) {
		const abs = Math.abs(value);
		if (abs >= 1000) return `${Math.round(value / 100) / 10}k`;
		if (abs >= 10) return String(Math.round(value));
		if (abs > 0.01) return String(Number(value.toFixed(1)));
		return '0';
	}
}
