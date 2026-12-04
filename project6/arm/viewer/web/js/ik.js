const ITERATIONS = 40;
const DAMPING = 0.04;
const MAX_STEP = 0.08;
const PROBE = 1e-4;
const TOLERANCE = 5e-4;

function solve3(a, b) {
  const [m00, m01, m02, m10, m11, m12, m20, m21, m22] = a;
  const c00 = m11 * m22 - m12 * m21;
  const c01 = m12 * m20 - m10 * m22;
  const c02 = m10 * m21 - m11 * m20;
  const det = m00 * c00 + m01 * c01 + m02 * c02;
  if (Math.abs(det) < 1e-12) return [0, 0, 0];
  const inv = [
    c00, m02 * m21 - m01 * m22, m01 * m12 - m02 * m11,
    c01, m00 * m22 - m02 * m20, m02 * m10 - m00 * m12,
    c02, m01 * m20 - m00 * m21, m00 * m11 - m01 * m10,
  ].map((value) => value / det);
  return [0, 1, 2].map((row) => inv[row * 3] * b[0] + inv[row * 3 + 1] * b[1] + inv[row * 3 + 2] * b[2]);
}

export function solvePosition(robot, chain, seed, target) {
  const joints = chain.filter((joint) => joint.kind !== "fixed");
  const q = new Map(joints.map((joint) => [joint.name, seed(joint.name)]));
  const positionOf = (name) => q.get(name) ?? 0;
  for (let iteration = 0; iteration < ITERATIONS; iteration++) {
    const current = robot.forward(chain, positionOf);
    const error = target.clone().sub(current);
    if (error.length() < TOLERANCE) break;
    if (error.length() > MAX_STEP) error.setLength(MAX_STEP);
    const columns = joints.map((joint) => {
      const value = q.get(joint.name);
      q.set(joint.name, value + PROBE);
      const moved = robot.forward(chain, positionOf).sub(current).divideScalar(PROBE);
      q.set(joint.name, value);
      return moved;
    });
    const jjt = [0, 0, 0, 0, 0, 0, 0, 0, 0];
    for (const column of columns) {
      const c = [column.x, column.y, column.z];
      for (let row = 0; row < 3; row++) for (let col = 0; col < 3; col++) jjt[row * 3 + col] += c[row] * c[col];
    }
    for (let i = 0; i < 3; i++) jjt[i * 4] += DAMPING * DAMPING;
    const y = solve3(jjt, [error.x, error.y, error.z]);
    joints.forEach((joint, index) => {
      const column = columns[index];
      const step = column.x * y[0] + column.y * y[1] + column.z * y[2];
      q.set(joint.name, Math.min(joint.upper, Math.max(joint.lower, q.get(joint.name) + step)));
    });
  }
  return { positions: q, reached: robot.forward(chain, positionOf) };
}
