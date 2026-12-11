// 零依赖 canvas 折线图：每个序列一条独立量程的泳道（单位不同也能一起看）。

const COLORS = ['#4ea1ff', '#37c266', '#f0a318', '#f05a5a', '#b07cff', '#3fd0c9', '#e77ab8'];

export class Chart {
	constructor(canvas, { windowSec = 30 } = {}) {
		this.canvas = canvas;
		this.ctx = canvas.getContext('2d');
		this.windowSec = windowSec;
		this.defs = [];
		this.samples = [];
		this.maxSamples = 6000;
		this.pending = false;
		this.resizeObserver = new ResizeObserver(() => this.render());
		this.resizeObserver.observe(canvas);
	}

	setWindow(seconds) {
		this.windowSec = Math.max(1, seconds);
		this.render();
	}

	setSeries(defs) {
		this.defs = defs.map((def, index) => ({
			key: def.key,
			label: def.label || def.key,
			color: def.color || COLORS[index % COLORS.length],
		}));
		this.samples = [];
		this.render();
	}

	push(tSec, values) {
		this.samples.push({ t: tSec, values: { ...values } });
		if (this.samples.length > this.maxSamples) this.samples.shift();
		this._schedule();
	}

	clear() {
		this.samples = [];
		this.render();
	}

	_schedule() {
		if (this.pending) return;
		this.pending = true;
		requestAnimationFrame(() => {
			this.pending = false;
			this.render();
		});
	}

	_resize() {
		const dpr = window.devicePixelRatio || 1;
		const rect = this.canvas.getBoundingClientRect();
		const width = Math.max(120, Math.floor(rect.width));
		const height = Math.max(80, Math.floor(rect.height));
		if (this.canvas.width !== width * dpr || this.canvas.height !== height * dpr) {
			this.canvas.width = width * dpr;
			this.canvas.height = height * dpr;
		}
		this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
		return { width, height };
	}

	render() {
		const { ctx } = this;
		const { width, height } = this._resize();
		ctx.clearRect(0, 0, width, height);
		ctx.fillStyle = '#151a21';
		ctx.fillRect(0, 0, width, height);

		const lanes = Math.max(1, this.defs.length);
		const laneH = height / lanes;
		const tNow = this.samples.length ? this.samples[this.samples.length - 1].t : 0;
		const tStart = tNow - this.windowSec;
		const leftPad = 8;
		const rightPad = 92;

		// 时间网格
		ctx.strokeStyle = '#232c37';
		ctx.fillStyle = '#6b7889';
		ctx.font = '10px ui-monospace, Consolas, monospace';
		ctx.lineWidth = 1;
		for (let i = 0; i <= 6; i++) {
			const x = leftPad + ((width - leftPad - rightPad) * i) / 6;
			ctx.beginPath();
			ctx.moveTo(x, 0);
			ctx.lineTo(x, height);
			ctx.stroke();
			const t = tStart + (this.windowSec * i) / 6;
			if (i > 0 && i < 6) {
				ctx.fillText(t.toFixed(1) + 's', x + 3, height - 3);
			}
		}

		if (!this.defs.length) {
			ctx.fillStyle = '#8b98a8';
			ctx.font = '13px "Segoe UI", sans-serif';
			ctx.fillText('在左侧勾选要监视的参数', leftPad + 8, height / 2);
			return;
		}

		this.defs.forEach((def, index) => {
			const top = index * laneH;
			const bottom = top + laneH;
			let min = Infinity;
			let max = -Infinity;
			const points = [];
			for (const sample of this.samples) {
				if (sample.t < tStart) continue;
				const value = sample.values[def.key];
				if (typeof value !== 'number' || !Number.isFinite(value)) continue;
				if (value < min) min = value;
				if (value > max) max = value;
				points.push([sample.t, value]);
			}
			ctx.strokeStyle = '#1c232c';
			ctx.beginPath();
			ctx.moveTo(0, bottom);
			ctx.lineTo(width, bottom);
			ctx.stroke();

			ctx.fillStyle = def.color;
			ctx.font = '11px ui-monospace, Consolas, monospace';
			ctx.fillText(def.label, leftPad, top + 12);
			const last = points.length ? points[points.length - 1][1] : NaN;
			ctx.fillStyle = '#d7dee7';
			ctx.fillText(Number.isFinite(last) ? last.toPrecision(5) : '—', width - rightPad + 6, top + 12);
			if (Number.isFinite(min)) {
				ctx.fillStyle = '#6b7889';
				ctx.font = '9px ui-monospace, Consolas, monospace';
				ctx.fillText(max.toPrecision(4), width - rightPad + 6, top + 26);
				ctx.fillText(min.toPrecision(4), width - rightPad + 6, bottom - 5);
			}

			if (points.length < 2) return;
			if (max === min) {
				max += Math.abs(max) * 0.01 + 1e-9;
				min -= Math.abs(min) * 0.01 + 1e-9;
			}
			const pad = (max - min) * 0.12;
			const lo = min - pad;
			const hi = max + pad;
			const plotW = width - leftPad - rightPad;
			const plotH = laneH - 10;
			const xOf = (t) => leftPad + ((t - tStart) / this.windowSec) * plotW;
			const yOf = (v) => top + 4 + plotH - ((v - lo) / (hi - lo)) * plotH;

			ctx.strokeStyle = def.color;
			ctx.lineWidth = 1.4;
			ctx.beginPath();
			points.forEach(([t, v], i) => {
				const x = xOf(t);
				const y = yOf(v);
				if (i === 0) ctx.moveTo(x, y);
				else ctx.lineTo(x, y);
			});
			ctx.stroke();
			ctx.lineWidth = 1;
		});
	}
}
