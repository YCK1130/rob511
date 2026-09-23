// Alternative IK solvers, purely for side-by-side comparison against the
// real pendularm backend's closed-form /ik/solve (Law of Cosines + wrist
// decoupling; see pendularm/src/pendularm/ik.rs). The Project 2 spec
// forbids iterative/Jacobian IK in the graded backend, so these live only
// here, computed client-side, and never touch pendularm's source.
//
// Both share the same absolute-angle convention as the backend:
// phi_i = q_1 + ... + q_i, x = sum(l_i cos(phi_i)), y = sum(l_i sin(phi_i)).

/** Every joint's position (including the fixed base and the end effector). */
export function jointPositions(lengths, q) {
  const points = [{ x: 0, y: 0 }];
  let phi = 0;
  let x = 0;
  let y = 0;
  for (let i = 0; i < lengths.length; i++) {
    phi += q[i];
    x += lengths[i] * Math.cos(phi);
    y += lengths[i] * Math.sin(phi);
    points.push({ x, y });
  }
  return points;
}

export function forwardKinematics(lengths, q) {
  const points = jointPositions(lengths, q);
  return points[points.length - 1];
}

/**
 * Gradient-descent-style Jacobian Transpose IK: repeatedly nudges q by
 * alpha * J^T * (target - current), where J is the end-effector's
 * geometric Jacobian. Simple, robust, but only linearly convergent and
 * prone to overshoot near singularities -- a useful visual contrast to the
 * backend's exact closed-form answer.
 */
export function solveJacobianTranspose(lengths, q0, target, opts = {}) {
  const maxIterations = opts.maxIterations ?? 200;
  const tolerance = opts.tolerance ?? 1e-4;
  const alpha = opts.alpha ?? 0.5;
  const q = [...q0];

  for (let iteration = 0; iteration < maxIterations; iteration++) {
    const current = forwardKinematics(lengths, q);
    const ex = target.x - current.x;
    const ey = target.y - current.y;
    const error = Math.hypot(ex, ey);
    if (error < tolerance) {
      return { positions: q, iterations: iteration, converged: true, finalError: error };
    }
    const jacobian = endEffectorJacobian(lengths, q);
    for (let i = 0; i < q.length; i++) {
      q[i] += alpha * (jacobian[i].dx * ex + jacobian[i].dy * ey);
    }
  }
  const finalError = Math.hypot(target.x - forwardKinematics(lengths, q).x, target.y - forwardKinematics(lengths, q).y);
  return { positions: q, iterations: maxIterations, converged: false, finalError };
}

function endEffectorJacobian(lengths, q) {
  const n = lengths.length;
  const phi = [];
  let running = 0;
  for (let i = 0; i < n; i++) {
    running += q[i];
    phi.push(running);
  }
  const jacobian = [];
  for (let joint = 0; joint < n; joint++) {
    let dx = 0;
    let dy = 0;
    for (let segment = joint; segment < n; segment++) {
      dx -= lengths[segment] * Math.sin(phi[segment]);
      dy += lengths[segment] * Math.cos(phi[segment]);
    }
    jacobian.push({ dx, dy });
  }
  return jacobian;
}

/**
 * Cyclic Coordinate Descent: sweeps joints from the end effector back to
 * the base, each time rotating just that joint so the chain from there
 * points as directly at the target as possible, holding every other joint
 * fixed. Geometrically intuitive, converges fast for a slack chain, but
 * (unlike the backend's exact solver) can settle into a locally-plausible
 * pose that isn't the closest one to the arm's current configuration.
 */
export function solveCCD(lengths, q0, target, opts = {}) {
  const maxIterations = opts.maxIterations ?? 30;
  const tolerance = opts.tolerance ?? 1e-4;
  const q = [...q0];
  const n = lengths.length;

  for (let iteration = 0; iteration < maxIterations; iteration++) {
    for (let joint = n - 1; joint >= 0; joint--) {
      const points = jointPositions(lengths, q);
      const pivot = points[joint];
      const end = points[n];
      const toEnd = { x: end.x - pivot.x, y: end.y - pivot.y };
      const toTarget = { x: target.x - pivot.x, y: target.y - pivot.y };
      const cross = toEnd.x * toTarget.y - toEnd.y * toTarget.x;
      const dot = toEnd.x * toTarget.x + toEnd.y * toTarget.y;
      const deltaAngle = Math.atan2(cross, dot);
      q[joint] += deltaAngle;
    }
    const current = forwardKinematics(lengths, q);
    const error = Math.hypot(target.x - current.x, target.y - current.y);
    if (error < tolerance) {
      return { positions: q, iterations: iteration + 1, converged: true, finalError: error };
    }
  }
  const finalError = Math.hypot(target.x - forwardKinematics(lengths, q).x, target.y - forwardKinematics(lengths, q).y);
  return { positions: q, iterations: maxIterations, converged: false, finalError };
}

export const IK_METHODS = {
  closed_form: { label: "Closed-form (real backend /ik/solve)", client: false },
  jacobian_transpose: { label: "Jacobian Transpose (client-side)", client: true, solve: solveJacobianTranspose },
  ccd: { label: "CCD (client-side)", client: true, solve: solveCCD },
};
