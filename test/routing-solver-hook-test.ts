/**
 * 求解器注入点测试
 *
 * 验证：注册外部求解器后 solveMulti 走外部实现；
 * 未注册 / 外部实现失败时走原 TS 实现（布线不中断）。
 */
import { routeBetweenEndpoints } from '../src/router/visibility-router';
import { setPathSolver, getPathSolver } from '../src/router/path-solver';

let failures = 0;
function check(name: string, cond: boolean, extra = ''): void {
	if (cond) console.log(`  ok  ${name}`);
	else { failures++; console.error(`  FAIL ${name} ${extra}`); }
}

async function main(): Promise<void> {
	// 基线：不注册 → TS 实现解出一条直线（无障碍）
	const base = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('基线 TS 实现有解', base.ok);
	check('基线是一条直线', base.prims.length === 1 && base.prims[0].kind === 'line');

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

	// 外部求解器返回无解 → 回退 TS 实现（不应阻断）
	let calledNoSolve = 0;
	setPathSolver(async () => { calledNoSolve++; return { ok: false, prims: [] }; });
	const fallback = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('外部无解时回退 TS 实现', fallback.ok, `ok=${fallback.ok}`);
	check('外部无解时仍调用了外部求解器', calledNoSolve >= 1, `called=${calledNoSolve}`);

	// 外部求解器抛异常 → 回退 TS 实现，不抛出
	setPathSolver(async () => { throw new Error('wasm boom'); });
	const threw = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('外部抛异常时回退 TS 实现', threw.ok, `ok=${threw.ok}`);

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

	// 注销 → 回到纯 TS
	setPathSolver(null);
	check('注销成功', getPathSolver() === null);
	const after = await routeBetweenEndpoints(
		[{ x: 0, y: 0, cost: 0 }], [{ x: 100, y: 0, cost: 0 }], [], '', [150, 500], 1000,
	);
	check('注销后仍能求解', after.ok);

	if (failures) { console.error(`\nrouting-solver-hook-test: ${failures} 个断言失败`); process.exit(1); }
	console.log('\nrouting-solver-hook-test: 全部通过');
}

void main();
