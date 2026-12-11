// 便宜的守卫：所有前端源文件必须是合法 UTF-8，且不含 U+FFFD。
// 起因：用 PowerShell 的 Get-Content/Set-Content 批量替换中文时会按 ANSI 编解码，
// 把多字节字符截断成 '?'，看起来像"字变成了乱码"，编译器却照收不误。
import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync, readdirSync, statSync } from 'node:fs';
import { join, relative } from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = fileURLToPath(new URL('..', import.meta.url));
const SKIP_DIRS = new Set(['node_modules', '__pycache__', 'tests']);
const TEXT_EXT = /\.(js|mjs|css|html|json|py|md|conf|yml|toml|txt)$/;

function* walk(dir) {
	for (const name of readdirSync(dir)) {
		if (SKIP_DIRS.has(name)) continue;
		const path = join(dir, name);
		const info = statSync(path);
		if (info.isDirectory()) yield* walk(path);
		else if (TEXT_EXT.test(name)) yield path;
	}
}

test('前端源文件都是合法 UTF-8 且没有 U+FFFD', () => {
	const decoder = new TextDecoder('utf-8', { fatal: true });
	const broken = [];
	let count = 0;
	for (const path of walk(ROOT)) {
		count++;
		let text;
		try {
			text = decoder.decode(readFileSync(path));
		} catch {
			broken.push(`${relative(ROOT, path)}: 不是合法 UTF-8`);
			continue;
		}
		if (text.includes('\ufffd')) broken.push(`${relative(ROOT, path)}: 含 U+FFFD`);
	}
	assert.ok(count > 20, '扫描到的文件太少，路径可能不对：' + count);
	assert.deepEqual(broken, []);
});
