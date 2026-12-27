/**
 * 求解器注入点测试（求解内核固定 WASM，无 TS 回退）
 *
 * 验证：注册外部求解器后 solveMulti 走外部实现；
 * 未注册 / 外部返回无解 / 抛异常一律判无解（不抛异常、不回退）。
 */
import { routeBetweenEndpoints } from '../src/router/visibility-router';
import { setPathSolver, getPathSolver } from '../src/router/path-solver';

let failures = 0;
function check(name: string, cond: boolean, extra = ''): void {
	if (cond) console.log(`  ok  ${name}`);
	else { failures++; console.error(`  FAIL ${name} ${extra}`); }
}

async function main(): Promise<void> {
	// 未注册 → 直接判无解（不再有 TS 实现兜底）
	setPathSolver(null);
	const none = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('未注册求解器时判无解', !none.ok, `ok=${none.ok}`);

	// 注册外部求解器 → 应被调用
	let called = 0;
	let sawObstacles = -1;
	setPathSolver(async (req) => {
		called++;
		sawObstacles = req.obstacles.length;
		return {
			ok: true,
			prims: [{ kind: 'line' as const, x1: 0, y1: 0, x2: 100, y2: 0 }],
			src: { x: 0, y: 0, cost: 0 },
			dst: { x: 100, y: 0, cost: 0 },
		};
	});
	check('注册成功', getPathSolver() !== null);
	const via = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('外部求解器被调用', called >= 1, `called=${called}`);
	check('外部求解器结果被采用', via.ok && via.prims.length === 1);
	check('外部求解器收到裁剪后的子集', sawObstacles === 0, `obstacles=${sawObstacles}`);

	// 外部求解器返回无解 → 直接判无解，不回退
	let calledNoSolve = 0;
	setPathSolver(async () => { calledNoSolve++; return { ok: false, prims: [] }; });
	const noSolve = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('外部无解时判无解（无回退）', !noSolve.ok, `ok=${noSolve.ok}`);
	check('外部无解时仍调用了外部求解器', calledNoSolve >= 1, `called=${calledNoSolve}`);

	// 外部求解器抛异常 → 判无解，不抛出
	setPathSolver(async () => { throw new Error('wasm boom'); });
	const threw = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('外部抛异常时判无解且不抛出', !threw.ok, `ok=${threw.ok}`);

	// 有障碍时外部求解器也应被调用（走的是 solveMulti 内部，不是只在无障碍快判路径）
	let calledWithObstacle = 0;
	setPathSolver(async (req) => {
		if (req.obstacles.length > 0) calledWithObstacle++;
		return { ok: false, prims: [] };
	});
	await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 400, y: 0, cost: 0 }],
		[{ id: 'b1', kind: 'circle', x: 200, y: 0, r: 40 }], '', [150, 500], 1000,
	);
	check('有障碍时外部求解器也被调用', calledWithObstacle >= 1, `called=${calledWithObstacle}`);

	// 注销 → 判无解
	setPathSolver(null);
	check('注销成功', getPathSolver() === null);
	const after = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('注销后判无解', !after.ok, `ok=${after.ok}`);

	if (failures) { console.error(`\nrouting-solver-hook-test: ${failures} 个断言失败`); process.exit(1); }
	console.log('\nrouting-solver-hook-test: 全部通过');
}

void main();
