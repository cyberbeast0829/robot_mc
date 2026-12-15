// DOM 小工具：建元素、格式化、确认框、toast。

export function el(tag, props = {}, ...children) {
	const node = document.createElement(tag);
	for (const [key, value] of Object.entries(props || {})) {
		if (value === undefined || value === null || value === false) continue;
		if (key === 'class') node.className = value;
		else if (key === 'text') node.textContent = value;
		else if (key === 'html') node.innerHTML = value;
		else if (key === 'dataset') Object.assign(node.dataset, value);
		else if (key.startsWith('on') && typeof value === 'function') {
			node.addEventListener(key.slice(2).toLowerCase(), value);
		} else if (key === 'style' && typeof value === 'object') {
			Object.assign(node.style, value);
		} else if (key in node) {
			node[key] = value;
		} else {
			node.setAttribute(key, value);
		}
	}
	for (const child of children.flat()) {
		if (child === null || child === undefined || child === false) continue;
		node.append(child instanceof Node ? child : document.createTextNode(String(child)));
	}
	return node;
}

export function clear(node) {
	while (node.firstChild) node.removeChild(node.firstChild);
}

export function fmt(value, digits = 4) {
	if (value === null || value === undefined) return '—';
	if (typeof value === 'bigint') return value.toString();
	if (typeof value === 'boolean') return value ? '1' : '0';
	if (typeof value !== 'number') return String(value);
	if (!Number.isFinite(value)) return String(value);
	if (Number.isInteger(value)) return String(value);
	const abs = Math.abs(value);
	if (abs >= 1e6 || (abs > 0 && abs < 1e-3)) return value.toExponential(3);
	return String(Number(value.toFixed(digits)));
}

export function fmtJson(value) {
	return JSON.stringify(value, (key, item) => (typeof item === 'bigint' ? item.toString() : item));
}

export function toast(message, kind = '', ms = 5200) {
	const node = document.getElementById('toast');
	if (!node) return;
	node.textContent = message;
	node.className = 'toast ' + kind;
	node.hidden = false;
	clearTimeout(toast.timer);
	toast.timer = setTimeout(() => { node.hidden = true; }, ms);
}

export function setStatus(store, text, kind = 'idle') {
	const node = document.getElementById('conn-status');
	if (node) {
		node.textContent = text;
		node.className = 'status ' + kind;
	}
	store?.set({ status: text });
}

export function ts(then = new Date()) {
	return then.toTimeString().slice(0, 8) + '.' + String(then.getMilliseconds()).padStart(3, '0');
}

export function download(filename, text, type = 'application/json') {
	const blob = new Blob([text], { type });
	const url = URL.createObjectURL(blob);
	const link = el('a', { href: url, download: filename });
	document.body.append(link);
	link.click();
	link.remove();
	setTimeout(() => URL.revokeObjectURL(url), 1000);
}

export async function pickFile(accept) {
	return new Promise((resolve) => {
		const input = el('input', { type: 'file', accept, style: { display: 'none' } });
		input.addEventListener('change', () => {
			const file = input.files && input.files[0];
			input.remove();
			resolve(file || null);
		});
		document.body.append(input);
		input.click();
	});
}

/** 危险动作确认：用两步确认，避免误点。 */
export function confirmDanger(message) {
	return window.confirm(message);
}

export function requireDevice(store) {
	if (!store.device) {
		toast('先选择总线节点（左侧列表）并等描述符下载完成', 'err');
		return null;
	}
	return store.device;
}
