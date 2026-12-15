'use strict';
// 在项目目录执行 node tests/test_ik.cjs。无需浏览器、网络或第三方包。
// 测试模型内部几何一致性。参考计算使用米和弧度，控制接口使用毫米和度。
const assert = require('node:assert/strict');
const K = require('../web/src/kinematics.js');
const rad = Math.PI / 180;
const radians = (values) => values.map((x) => x * rad);
const add = (a, b) => a.map((x, i) => x + b[i]);
const sub = (a, b) => a.map((x, i) => x - b[i]);
const norm = (a) => Math.hypot(...a);
const eye = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];
const transpose = (A) => A[0].map((_, j) => A.map((row) => row[j]));
const dot = (a, b) => a.reduce((sum, x, i) => sum + x * b[i], 0);
const apply = (A, v) => A.map((row) => dot(row, v));
const mul = (A, B) => A.map((row) => apply(transpose(B), row));

// 独立正解。按修正 DH 参数依次计算 Tx(a) Rx(alpha) Tz(d) Rz(theta)。
// 标称连杆尺寸来自 MuJoCo Menagerie 的 franka_emika_panda/panda.xml。
// 手部安装角为 -45°，法兰至 TCP 的轴向偏移为 0.107 + 0.1034 m。
function referenceFK(q) {
  const rows = [
    [0, 0, 0.333],
    [0, -90, 0],
    [0, 90, 0.316],
    [0.0825, 90, 0],
    [-0.0825, -90, 0.384],
    [0, 90, 0],
    [0.088, 90, 0],
    [0, 0, 0.2104],
  ];
  let p = [0, 0, 0],
    R = eye;
  for (const [i, [a, alpha, d]] of rows.entries()) {
    const t = i < 7 ? q[i] : -Math.PI / 4;
    const c = Math.cos(t),
      s = Math.sin(t);
    const ca = Math.cos(alpha * rad),
      sa = Math.sin(alpha * rad);
    p = add(p, apply(R, [a, -sa * d, ca * d]));
    R = mul(R, [
      [c, -s, 0],
      [ca * s, ca * c, -sa],
      [sa * s, sa * c, ca],
    ]);
  }
  return { p, R };
}

// 用旋转矩阵的 Rodrigues 公式构造目标，无需调用被测模块的四元数函数。
function expRotation(v) {
  const t = norm(v);
  if (!t) return eye;
  const [x, y, z] = v.map((a) => a / t);
  const S = [
    [0, -z, y],
    [z, 0, -x],
    [-y, x, 0],
  ];
  const S2 = mul(S, S);
  return eye.map((row, i) =>
    row.map((a, j) => a + Math.sin(t) * S[i][j] + (1 - Math.cos(t)) * S2[i][j]),
  );
}
function rotation([x, y, z, w]) {
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}
function error(a, b) {
  const R = mul(transpose(a.R), b.R);
  const skew = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]];
  return [norm(sub(a.p, b.p)), Math.atan2(norm(skew), R[0][0] + R[1][1] + R[2][2] - 1)];
}
function expected({ p, R }, d, frame) {
  const t = d.slice(0, 3),
    A = expRotation(d.slice(3));
  const tool = frame === 'tool';
  return { p: add(p, tool ? apply(R, t) : t), R: tool ? mul(R, A) : mul(A, R) };
}
let countFK = 0;
function verifyFK(q) {
  const ref = referenceFK(q);
  const actual = K.fk(q).tcp;
  assert(Math.abs(norm(actual.q) - 1) < 1e-12, 'TCP 四元数未归一化');
  const [dp, da] = error(ref, { p: actual.p, R: rotation(actual.q) });
  assert(dp < 1e-12 && da < 1e-12, '正解与修正 DH 模型不符 ' + JSON.stringify({ q, dp, da }));
  countFK++;
  return ref;
}
function valid(result) {
  assert.equal(result.q.length, 7);
  for (const [i, v] of result.q.entries()) {
    const [lo, hi] = K.limits[i];
    assert(Number.isFinite(v) && v >= lo && v <= hi, 'J' + (i + 1) + ' 超出限位');
  }
  assert(Number.isFinite(result.positionError) && Number.isFinite(result.rotationError));
}
const stats = { world: { n: 0, maxP: 0, maxR: 0 }, tool: { n: 0, maxP: 0, maxR: 0 } };
function trial(q, d, frame) {
  const goal = expected(referenceFK(q), d, frame);
  const before = q.slice(),
    command = d.slice();
  const result = K.step(q, d, frame);
  assert.deepEqual(q, before, '求解修改了输入关节角');
  assert.deepEqual(d, command, '求解修改了输入增量');
  valid(result);
  const [dp, da] = error(goal, verifyFK(result.q));
  assert(
    result.ok && dp < 1e-5 && da < 5e-5,
    '末端目标超差 ' + JSON.stringify({ q, d, frame, dp, da, reason: result.reason }),
  );
  assert(
    Math.abs(dp - result.positionError) < 1e-11 && Math.abs(da - result.rotationError) < 1e-11,
    '求解报告的误差与独立正解不符',
  );
  // Compare the exact entry point used by the UI with this independent model.
  const byCommand = K.solveIncrement(
    q,
    d.map((x, i) => (i < 3 ? x * 1e3 : x / rad)),
    frame,
  );
  const [cp, ca] = error(goal, verifyFK(byCommand));
  assert(cp < 1e-5 && ca < 5e-5, '控制接口六维目标超差 ' + JSON.stringify({ q, d, frame, cp, ca }));
  const s = stats[frame];
  s.n++;
  s.maxP = Math.max(s.maxP, cp);
  s.maxR = Math.max(s.maxR, ca);
  return result.q;
}
const seeds = [
  K.home.slice(),
  ...[
    [25, -23, 21, -125, -17, 125, 80],
    [-30, -14, 12, -118, 23, 123, 30],
    [14, 7, -32, -147, 32, 139, -23],
    [50, 20, -35, -100, 29, 84, 12],
    [0, -45, 0, -135, 0, 90, 45],
  ].map(radians),
];
const home = verifyFK(seeds[0]);
assert(norm(sub(home.p, [0.44794246641538, 0, 0.222431533834936])) < 1e-12);
assert(error(home, { p: home.p, R: expRotation([Math.PI, 0, 0]) })[1] < 1e-12);
assert(Math.abs(referenceFK(seeds[1]).R[2][2]) < 0.99, '测试姿态需要包含倾斜的工具轴');
let rng = 1657;
function random() {
  rng = (rng * 48271) % 2147483647;
  return (2 * rng) / 2147483647 - 1;
}
const mixed = Array.from({ length: 100 }, () => [
  random() * 0.012,
  random() * 0.012,
  random() * 0.012,
  random() * 0.06,
  random() * 0.06,
  random() * 0.06,
]);
for (const q of seeds) {
  verifyFK(q);
  const pose = K.fk(q).tcp;
  // 代表同一姿态的反号四元数必须给出相同结果。
  const same = K.ik(q, { p: pose.p, q: pose.q.map((x) => -x) });
  assert(same.ok && norm(sub(q, same.q)) < 1e-12);
  for (const frame of ['world', 'tool']) {
    for (let i = 0; i < 6; i++)
      for (const sign of [-1, 1]) {
        const d = Array(6).fill(0);
        d[i] = sign * (i < 3 ? 0.005 : rad);
        trial(q, d, frame);
      }
    for (const d of mixed) trial(q, d, frame);
    // 同一次调用包含多个非零旋转分量。较大旋转可揭示误用欧拉角叠加的问题。
    trial(q, [0.008, -0.006, 0.004, 0.12, -0.08, 0.14], frame);
  }
}
for (const [frame, s] of Object.entries(stats)) {
  console.log(
    frame,
    s.n,
    '次增量测试通过，最大位置误差',
    (s.maxP * 1e3).toExponential(4),
    'mm，最大姿态误差',
    (s.maxR / rad).toExponential(4),
    '°',
  );
}
console.log('独立正解校验通过', countFK, '次');

// A non-identity tool extrinsic exercises the real integration boundary.
const tcpInHand = { p: [0.015, -0.02, 0.085], q: [0, Math.sin(0.1), 0, Math.cos(0.1)] };
function calibratedFK(q) {
  const { p, R } = referenceFK(q);
  return {
    p: add(p, apply(R, sub(tcpInHand.p, [0, 0, 0.1034]))),
    R: mul(R, expRotation([0, 0.2, 0])),
  };
}
for (const frame of ['world', 'tool']) {
  const q = seeds[1],
    delta = [7, -5, 4, 3, -2, 1];
  const target = expected(
    calibratedFK(q),
    delta.map((x, i) => (i < 3 ? x / 1e3 : x * rad)),
    frame,
  );
  const next = K.solveIncrement(q, delta, frame, tcpInHand);
  const [p, r] = error(target, calibratedFK(next));
  assert(p < 1e-5 && r < 5e-5);
}
console.log('非默认工具平移和安装角校验通过');
const q = seeds[0],
  zero = Array(6).fill(0);
const invalid = [
  [() => K.fk(q.slice(1)), TypeError],
  [() => K.fk([NaN, ...q.slice(1)]), TypeError],
  [() => K.fk(q, -0.001), RangeError],
  [() => K.fk(q, 0.081), RangeError],
  [() => K.step(q, [1, 2]), TypeError],
  [() => K.step(q, new Array(6)), TypeError],
  [() => K.step(q, [0, 0, 0, 0, Infinity, 0]), TypeError],
  [() => K.step(q, [0, 0, 0, 0, 0, '1']), TypeError],
  [() => K.step(q, zero, 'base'), RangeError],
  [() => K.step([4, ...q.slice(1)], zero), RangeError],
  [() => K.ik(q, { p: home.p, q: [0, 0, 0, 0] }), RangeError],
  [() => K.ik(q, { p: [NaN, 0, 0], q: [1, 0, 0, 0] }), TypeError],
];
for (const [fn, kind] of invalid) assert.throws(fn, kind);
const far = [
  [3, 0, 0],
  [0, -3, 0],
  [0, 0, 3],
  [0, 0, -3],
];
for (const p of far) {
  const bad = K.ik(q, { p, q: [1, 0, 0, 0] });
  valid(bad);
  assert.equal(bad.ok, false);
  assert(bad.positionError > 1 && ['joint_limit', 'unreachable'].includes(bad.reason));
}
assert.deepEqual(q, K.home);
console.log('异常输入', invalid.length, '项、不可达目标', far.length, '项均已拒绝');

// 诊断局部求解的边界。仅报告实际结果，避免将求解失败固定成将来的预期行为。
const extended = radians([0, 80, 0, -27, 0, 107, 45]);
const near = K.step(extended, [-0.001, 0, 0, 0, 0, 0]);
valid(near);
console.log(
  '接近伸直时沿基座 X 移动 −1 mm，结果',
  near.ok ? 'J4 变化 ' + ((near.q[3] - extended[3]) / rad).toFixed(3) + '°' : '未收敛',
);
const seed = radians([0, 0, 0, -20, 0, 1, 45]),
  known = radians([0, 0, 0, -30, 0, 1, 45]);
const target = K.fk(known).tcp,
  localSolve = K.ik(seed, target);
valid(localSolve);
assert(K.ik(known, target).ok);
assert.throws(() => K.solveIncrement(extended, [-1, 0, 0, 0, 0, 0]), RangeError);
assert.throws(() => K.solveIncrement(K.home, [1500, 0, 0, 0, 0, 0]), RangeError);
console.log('控制接口已拒绝上述关节跳变与超出工作空间的指令');
console.log(
  '已知可达目标从另一初始角求解，结果',
  localSolve.ok
    ? '通过'
    : '未收敛，原因 ' +
        localSolve.reason +
        '，残差 ' +
        (localSolve.positionError * 1e3).toFixed(4) +
        ' mm',
);
console.log('这些结果仅衡量标称几何模型。未验证真实设备、碰撞、轨迹或动力学。');
