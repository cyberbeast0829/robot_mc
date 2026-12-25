// 表盘纯数学：归一化、角度、量程和位置角换算。Canvas 绘制不在 Node 测试范围内。
import test from 'node:test';
import assert from 'node:assert/strict';

import {
	clamp, ratioFor, gaugeAngle, niceCeil, wrapSignedDeg,
} from '../js/ui/gauges.js';

const deg = (rad) => rad * 180 / Math.PI;

test('表盘归一化会夹紧边界，非数字不画指针', () => {
	assert.equal(clamp(-2, 0, 1), 0);
	assert.equal(clamp(2, 0, 1), 1);
	assert.equal(clamp(0.4, 0, 1), 0.4);
	assert.equal(clamp(0.4, 1, 0), 1);
	assert.ok(Number.isNaN(ratioFor('', 0, 1)));
	assert.ok(Number.isNaN(ratioFor(NaN, 0, 1)));
	assert.equal(ratioFor(0, -10, 10), 0.5);
	assert.equal(ratioFor(100, -10, 10), 1);
	assert.equal(gaugeAngle(NaN, -10, 10), null);
});

test('主表盘默认从 135° 扫到 405°，0 在正上方（270°）', () => {
	assert.ok(Math.abs(deg(gaugeAngle(-10, -10, 10)) - 135) < 1e-9);
	assert.ok(Math.abs(deg(gaugeAngle(10, -10, 10)) - 405) < 1e-9);
	assert.ok(Math.abs(deg(gaugeAngle(0, -10, 10)) - 270) < 1e-9);
	assert.ok(Math.abs(deg(gaugeAngle(5, -10, 10)) - 337.5) < 1e-9);
});

test('量程取整覆盖读数、目标和大号刻度', () => {
	assert.equal(niceCeil(0, 1), 1);
	assert.equal(niceCeil(286.5), 300);
	assert.equal(niceCeil(5), 5);
	assert.equal(niceCeil(12), 12);
	assert.equal(niceCeil(13), 15);
	assert.equal(niceCeil(-3.2), 4);
});

test('位置表盘把多圈位置折成有符号角度，不影响绝对圈读数', () => {
	assert.equal(wrapSignedDeg(0), 0);
	assert.equal(wrapSignedDeg(359), -1);
	assert.equal(wrapSignedDeg(90), 90);
	assert.equal(wrapSignedDeg(180), -180);
	assert.equal(wrapSignedDeg(-180), -180);
	assert.equal(wrapSignedDeg(540), -180);
	assert.ok(Number.isNaN(wrapSignedDeg(NaN)));
});
