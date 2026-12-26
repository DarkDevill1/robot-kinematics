/*
 * Kinematics core: 4x4 transforms, forward kinematics, analytic inverse
 * kinematics for the supported arm types, and a damped least squares fallback.
 *
 * Matrices are row-major arrays of 16 numbers, column-vector convention:
 * a point p is transformed as p' = M * p, so multiply(A, B) applies B first.
 */

export function identity() {
  return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

export function multiply(a, b) {
  const out = new Array(16).fill(0);
  for (let r = 0; r < 4; r++) {
    for (let c = 0; c < 4; c++) {
      let sum = 0;
      for (let k = 0; k < 4; k++) sum += a[r * 4 + k] * b[k * 4 + c];
      out[r * 4 + c] = sum;
    }
  }
  return out;
}

export function rotZ(t) {
  const c = Math.cos(t);
  const s = Math.sin(t);
  return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

export function rotX(t) {
  const c = Math.cos(t);
  const s = Math.sin(t);
  return [1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1];
}

export function translation(x, y, z) {
  return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];
}

/** Standard (distal) Denavit-Hartenberg link transform. */
export function dhTransform(theta, d, a, alpha) {
  return multiply(multiply(multiply(rotZ(theta), translation(0, 0, d)), translation(a, 0, 0)), rotX(alpha));
}

export function position(m) {
  return [m[3], m[7], m[11]];
}

export function rotation3(m) {
  return [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]];
}

export function multiply3(a, b) {
  const out = new Array(9).fill(0);
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      out[r * 3 + c] = a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c];
    }
  }
  return out;
}

export function transpose3(a) {
  return [a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]];
}

export function cross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0]
  ];
}

export function distance(a, b) {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

/** Roll, pitch, yaw (ZYX order) in radians, for display and for target input. */
export function matrixToEulerZYX(r) {
  const m00 = r[0], m01 = r[1], m02 = r[2];
  const m10 = r[3], m11 = r[4], m12 = r[5];
  const m20 = r[6], m21 = r[7], m22 = r[8];
  const pitch = Math.atan2(-m20, Math.hypot(m00, m10));
  let roll;
  let yaw;
  if (Math.abs(Math.cos(pitch)) < 1e-8) {
    roll = 0;
    yaw = Math.atan2(-m01, m11);
  } else {
    roll = Math.atan2(m21, m22);
    yaw = Math.atan2(m10, m00);
  }
  return [roll, pitch, yaw];
}

export function eulerZYXToMatrix(roll, pitch, yaw) {
  const cr = Math.cos(roll), sr = Math.sin(roll);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  return [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp, cp * sr, cp * cr
  ];
}

/** Angle in radians between two rotation matrices. */
export function rotationErrorAngle(ra, rb) {
  const rel = multiply3(transpose3(ra), rb);
  const trace = rel[0] + rel[4] + rel[8];
  const value = Math.max(-1, Math.min(1, (trace - 1) / 2));
  return Math.acos(value);
}

/** Axis-angle vector of a rotation matrix, used as the orientation error. */
export function rotationVector(r) {
  const trace = r[0] + r[4] + r[8];
  const angle = Math.acos(Math.max(-1, Math.min(1, (trace - 1) / 2)));
  if (angle < 1e-9) return [0, 0, 0];
  const s = 2 * Math.sin(angle);
  if (Math.abs(s) < 1e-9) {
    // 180 degrees: read the axis out of the diagonal.
    const x = Math.sqrt(Math.max(0, (r[0] + 1) / 2));
    const y = Math.sqrt(Math.max(0, (r[4] + 1) / 2));
    const z = Math.sqrt(Math.max(0, (r[8] + 1) / 2));
    return [angle * x, angle * y, angle * z];
  }
  return [
    (angle * (r[7] - r[5])) / s,
    (angle * (r[2] - r[6])) / s,
    (angle * (r[3] - r[1])) / s
  ];
}

export function clampJoint(robot, i, value) {
  const joint = robot.dh[i];
  return Math.max(joint.min, Math.min(joint.max, value));
}

export function clampVector(robot, q) {
  return q.map((value, i) => clampJoint(robot, i, value));
}

export function withinLimits(robot, q) {
  return q.every((value, i) => value >= robot.dh[i].min - 1e-6 && value <= robot.dh[i].max + 1e-6);
}

/**
 * Forward kinematics for a robot definition.
 * Returns every frame (frame 0 is the base), the joint origins, and the end
 * effector pose.
 */
export function forwardKinematics(robot, q) {
  let transform = identity();
  const frames = [transform];
  const positions = [[0, 0, 0]];
  for (let i = 0; i < robot.dh.length; i++) {
    const joint = robot.dh[i];
    const theta = joint.type === 'prismatic' ? joint.theta : joint.theta + q[i];
    const d = joint.type === 'prismatic' ? joint.d + q[i] : joint.d;
    transform = multiply(transform, dhTransform(theta, d, joint.a, joint.alpha));
    frames.push(transform);
    positions.push(position(transform));
  }
  return {
    frames,
    positions,
    ee: {
      position: position(transform),
      rotation: rotation3(transform),
      matrix: transform
    }
  };
}

/** Joint axes in world space: the z axis of the frame before each joint. */
export function jointAxes(fk) {
  const axes = [];
  for (let i = 0; i < fk.frames.length - 1; i++) {
    const frame = fk.frames[i];
    axes.push({
      origin: position(frame),
      direction: [frame[2], frame[6], frame[10]]
    });
  }
  return axes;
}

/** Geometric Jacobian, 6 rows by number of joints. */
export function jacobian(robot, fk, endPosition) {
  const n = robot.dh.length;
  const J = [];
  for (let r = 0; r < 6; r++) J.push(new Array(n).fill(0));
  for (let i = 0; i < n; i++) {
    const frame = fk.frames[i];
    const origin = position(frame);
    const z = [frame[2], frame[6], frame[10]];
    if (robot.dh[i].type === 'prismatic') {
      for (let r = 0; r < 3; r++) J[r][i] = z[r];
    } else {
      const arm = [endPosition[0] - origin[0], endPosition[1] - origin[1], endPosition[2] - origin[2]];
      const v = cross(z, arm);
      for (let r = 0; r < 3; r++) J[r][i] = v[r];
      for (let r = 0; r < 3; r++) J[3 + r][i] = z[r];
    }
  }
  return J;
}

function solveSquare(A, b) {
  const n = b.length;
  const M = A.map((row, i) => row.slice().concat([b[i]]));
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let r = col + 1; r < n; r++) {
      if (Math.abs(M[r][col]) > Math.abs(M[pivot][col])) pivot = r;
    }
    if (Math.abs(M[pivot][col]) < 1e-14) return null;
    [M[col], M[pivot]] = [M[pivot], M[col]];
    for (let r = 0; r < n; r++) {
      if (r === col) continue;
      const factor = M[r][col] / M[col][col];
      if (!factor) continue;
      for (let c = col; c <= n; c++) M[r][c] -= factor * M[col][c];
    }
  }
  const x = new Array(n);
  for (let i = 0; i < n; i++) x[i] = M[i][n] / M[i][i];
  return x;
}

/** Pose error as a 6 vector (or 3 for position only). */
export function poseError(robot, q, target) {
  const fk = forwardKinematics(robot, q);
  const dp = [
    target.position[0] - fk.ee.position[0],
    target.position[1] - fk.ee.position[1],
    target.position[2] - fk.ee.position[2]
  ];
  if (!target.rotation) return { vector: dp, position: Math.hypot(dp[0], dp[1], dp[2]), rotation: 0 };
  const rel = multiply3(target.rotation, transpose3(fk.ee.rotation));
  const dr = rotationVector(rel);
  return {
    vector: dp.concat(dr),
    position: Math.hypot(dp[0], dp[1], dp[2]),
    rotation: rotationErrorAngle(fk.ee.rotation, target.rotation)
  };
}

/** Damped least squares inverse kinematics. */
const LENGTH_SCALE = 0.4;

function numericOnce(robot, target, seed, options) {
  const iterations = options.iterations || 220;
  const positionTolerance = options.positionTolerance || 1e-5;
  const rotationTolerance = options.rotationTolerance || 1e-4;
  let damping = options.damping || 0.08;
  let q = clampVector(robot, seed.slice());
  let best = { q: q.slice(), error: Infinity };

  for (let step = 0; step < iterations; step++) {
    const fk = forwardKinematics(robot, q);
    const err = poseError(robot, q, target);
    const total = err.position + err.rotation * LENGTH_SCALE;
    if (total < best.error) best = { q: q.slice(), error: total };
    if (err.position < positionTolerance && err.rotation < rotationTolerance) {
      return { ok: true, q: q.slice(), iterations: step, error: err };
    }

    const J = jacobian(robot, fk, fk.ee.position);
    const rows = target.rotation ? 6 : 3;
    const Jr = J.slice(0, rows).map((row) => row.slice());
    if (target.rotation) {
      for (let r = 3; r < 6; r++) Jr[r] = Jr[r].map((value) => value * LENGTH_SCALE);
    }
    const e = err.vector.slice(0, rows);
    if (target.rotation) {
      for (let r = 3; r < 6; r++) e[r] *= LENGTH_SCALE;
    }

    const A = [];
    for (let r = 0; r < rows; r++) {
      const row = new Array(rows).fill(0);
      for (let c = 0; c < rows; c++) {
        let sum = 0;
        for (let k = 0; k < robot.dh.length; k++) sum += Jr[r][k] * Jr[c][k];
        row[c] = sum + (r === c ? damping * damping : 0);
      }
      A.push(row);
    }

    const y = solveSquare(A, e);
    if (!y) {
      damping = Math.min(damping * 2, 6);
      continue;
    }

    const dq = new Array(robot.dh.length).fill(0);
    for (let k = 0; k < robot.dh.length; k++) {
      let sum = 0;
      for (let r = 0; r < rows; r++) sum += Jr[r][k] * y[r];
      dq[k] = sum;
    }

    const stepSize = Math.hypot.apply(null, dq);
    const scale = stepSize > 0.35 ? 0.35 / stepSize : 1;
    const next = q.map((value, i) => clampJoint(robot, i, value + dq[i] * scale));
    const nextErr = poseError(robot, next, target);
    const nextTotal = nextErr.position + nextErr.rotation * LENGTH_SCALE;
    if (nextTotal > total) damping = Math.min(damping * 1.8, 6);
    else damping = Math.max(damping * 0.85, 0.004);
    q = next;
  }

  const err = poseError(robot, best.q, target);
  return { ok: false, q: best.q, iterations, error: err };
}

/**
 * Multi-start wrapper: the solver runs from the supplied seed, from the home
 * pose, and from a few deterministic pseudo random poses, then keeps the best.
 */
export function numericIK(robot, target, seed, options = {}) {
  const seeds = [];
  if (seed) seeds.push(seed.slice());
  seeds.push(robot.home.slice());

  let state = 987654321;
  const nextRandom = () => {
    state = (state * 1103515245 + 12345) % 2147483648;
    return state / 2147483648;
  };
  const restarts = options.restarts === undefined ? 4 : options.restarts;
  for (let i = 0; i < restarts; i++) {
    seeds.push(robot.dh.map((joint) => joint.min + nextRandom() * (joint.max - joint.min)));
  }

  let best = null;
  for (const start of seeds) {
    const result = numericOnce(robot, target, start, options);
    const total = result.error.position + result.error.rotation * LENGTH_SCALE;
    if (!best || total < best.total) best = { ...result, total };
    if (result.ok) return result;
  }
  return { ...best, ok: best.total < 5e-3 };
}

/* ---------------------------------------------------------------------------
 * Analytic inverse kinematics. Each function returns candidate joint vectors;
 * the caller validates every candidate with forward kinematics and picks one.
 * ------------------------------------------------------------------------- */

function twoLinkAngles(x, y, l1, l2) {
  const reachSquared = x * x + y * y;
  const cosElbow = (reachSquared - l1 * l1 - l2 * l2) / (2 * l1 * l2);
  if (cosElbow > 1 + 1e-9 || cosElbow < -1 - 1e-9) return [];
  const elbow = Math.acos(Math.max(-1, Math.min(1, cosElbow)));
  const out = [];
  for (const sign of [1, -1]) {
    const q2 = sign * elbow;
    const q1 = Math.atan2(y, x) - Math.atan2(l2 * Math.sin(q2), l1 + l2 * Math.cos(q2));
    out.push([q1, q2]);
  }
  return out;
}

function analyticPlanar2R(robot, target) {
  const l1 = robot.dh[0].a;
  const l2 = robot.dh[1].a;
  const [x, y] = target.position;
  return twoLinkAngles(x, y, l1, l2).map(([q1, q2]) => [q1, q2]);
}

function analyticArticulated3(robot, target) {
  const d1 = robot.dh[0].d;
  const l1 = robot.dh[1].a;
  const l2 = robot.dh[2].a;
  const [x, y, z] = target.position;
  const base = Math.atan2(y, x);
  const radius = Math.hypot(x, y);
  const height = z - d1;
  const out = [];
  // The arm can also reach the point from the opposite side of the base.
  for (const flip of [0, Math.PI]) {
    const signed = flip === 0 ? radius : -radius;
    for (const [shoulder, elbow] of twoLinkAngles(signed, height, l1, l2)) {
      out.push([base + flip, shoulder, elbow]);
    }
  }
  return out;
}

function analyticScara(robot, target) {
  const l1 = robot.dh[0].a;
  const l2 = robot.dh[1].a;
  const [x, y, z] = target.position;
  const base = Math.atan2(y, x);
  const radius = Math.hypot(x, y);
  const out = [];
  for (const [t1, t2] of twoLinkAngles(radius, 0, l1, l2)) {
    out.push([base + t1, t2, z - robot.dh[2].d]);
    out.push([base + Math.PI - t1, -t2, z - robot.dh[2].d]);
  }
  return out;
}

/**
 * Six axis arm with a spherical wrist: the wrist centre is found first, the
 * first three joints solve a planar two link problem in the vertical plane,
 * and the last three come from the wrist rotation as ZYZ angles.
 */
function analyticSpherical6(robot, target) {
  if (!target.rotation) return [];
  const d1 = robot.dh[0].d;
  const a2 = robot.dh[1].a;
  const d4 = robot.dh[3].d;
  const d6 = robot.dh[5].d;
  const R = target.rotation;
  const toolAxis = [R[2], R[5], R[8]];
  const wrist = [
    target.position[0] - d6 * toolAxis[0],
    target.position[1] - d6 * toolAxis[1],
    target.position[2] - d6 * toolAxis[2]
  ];
  const base = Math.atan2(wrist[1], wrist[0]);
  const radius = Math.hypot(wrist[0], wrist[1]);
  const height = wrist[2] - d1;

  const solutions = [];
  for (const flip of [0, Math.PI]) {
    const q1 = base + flip;
    const signedRadius = flip === 0 ? radius : -radius;
    const arms = twoLinkAngles(signedRadius, height, a2, d4);
    for (const [shoulder, elbow] of arms) {
      const q2 = shoulder;
      const q3 = elbow - Math.PI / 2;
      const probe = forwardKinematics(robot, [q1, q2, q3, 0, 0, 0]);
      const r03 = rotation3(probe.frames[3]);
      const r36 = multiply3(transpose3(r03), R);
      const q5 = Math.acos(Math.max(-1, Math.min(1, r36[8])));
      let q4;
      let q6;
      if (Math.abs(Math.sin(q5)) < 1e-6) {
        q4 = 0;
        q6 = Math.atan2(-r36[1], r36[0]);
        solutions.push([q1, q2, q3, q4, q5, q6]);
      } else {
        q4 = Math.atan2(-r36[5], -r36[2]);
        q6 = Math.atan2(-r36[7], r36[6]);
        solutions.push([q1, q2, q3, q4, q5, q6]);
        // The same orientation also exists with the wrist flipped over.
        solutions.push([q1, q2, q3, q4 + Math.PI, -q5, q6 + Math.PI]);
      }
    }
  }
  return solutions;
}


/* --- SCARA family: three revolute joints about vertical axes plus one
   prismatic joint, in each of the four orderings. The slide is vertical in all
   four, so the planar chain carries the reach and the slide carries the height.
   The redundant revolute in a three revolute chain is resolved by keeping the
   tool pointing where it pointed at the seed. --- */

function planarThreeToPoint(a1, a2, a3, x, y, toolAngle) {
  const wristX = x - a3 * Math.cos(toolAngle);
  const wristY = y - a3 * Math.sin(toolAngle);
  return twoLinkAngles(wristX, wristY, a1, a2).map(([q1, q2]) => [q1, q2, toolAngle - q1 - q2]);
}

function toolAngles(seed, indexes, x, y) {
  const sum = indexes.reduce((total, index) => total + (seed[index] || 0), 0);
  const aimed = Math.atan2(y, x);
  return Math.abs(sum - aimed) < 1e-12 ? [sum] : [sum, aimed];
}

function analyticScaraRRRP(robot, target, seed) {
  const [x, y, z] = target.position;
  const a1 = robot.dh[0].a;
  const a2 = robot.dh[1].a;
  const a3 = robot.dh[2].a;
  const slide = z - robot.dh[3].d;
  const out = [];
  for (const tool of toolAngles(seed, [0, 1, 2], x, y)) {
    for (const [q1, q2, q3] of planarThreeToPoint(a1, a2, a3, x, y, tool)) {
      out.push([q1, q2, q3, slide]);
    }
  }
  return out;
}

function analyticScaraRRPR(robot, target, seed) {
  const [x, y, z] = target.position;
  const a1 = robot.dh[0].a;
  const a2 = robot.dh[1].a;
  const slide = z - robot.dh[2].d;
  const roll = seed[3] || 0;
  return twoLinkAngles(x, y, a1, a2).map(([q1, q2]) => [q1, q2, slide, roll]);
}

function analyticScaraRPRR(robot, target, seed) {
  const [x, y, z] = target.position;
  const a1 = robot.dh[0].a;
  const a3 = robot.dh[2].a;
  const slide = z - robot.dh[1].d;
  const roll = seed[3] || 0;
  return twoLinkAngles(x, y, a1, a3).map(([q1, q3]) => [q1, slide, q3, roll]);
}

function analyticScaraPRRR(robot, target, seed) {
  const [x, y, z] = target.position;
  const a1 = robot.dh[1].a;
  const a2 = robot.dh[2].a;
  const a3 = robot.dh[3].a;
  const lift = z - robot.dh[0].d;
  const out = [];
  for (const tool of toolAngles(seed, [1, 2, 3], x, y)) {
    for (const [q2, q3, q4] of planarThreeToPoint(a1, a2, a3, x, y, tool)) {
      out.push([lift, q2, q3, q4]);
    }
  }
  return out;
}

const ANALYTIC = {
  planar2r: analyticPlanar2R,
  articulated3: analyticArticulated3,
  scara: analyticScara,
  spherical6: analyticSpherical6,
  scaraRRRP: analyticScaraRRRP,
  scaraRRPR: analyticScaraRRPR,
  scaraRPRR: analyticScaraRPRR,
  scaraPRRR: analyticScaraPRRR
};

/**
 * Solve inverse kinematics for a target position, and for the six axis arm also
 * a target orientation. Analytic candidates are validated against forward
 * kinematics, ranked by joint distance from the seed, and a numeric solver
 * takes over when no analytic candidate is usable.
 */
/** Fold a joint angle into the joint range when a full turn brings it back in. */
export function normalizeCandidate(robot, q) {
  return q.map((value, i) => {
    const joint = robot.dh[i];
    if (joint.type === 'prismatic') return value;
    let angle = value;
    while (angle > Math.PI) angle -= 2 * Math.PI;
    while (angle < -Math.PI) angle += 2 * Math.PI;
    if (angle < joint.min && angle + 2 * Math.PI <= joint.max + 1e-9) return angle + 2 * Math.PI;
    if (angle > joint.max && angle - 2 * Math.PI >= joint.min - 1e-9) return angle - 2 * Math.PI;
    return angle;
  });
}

export function solveIK(robot, target, options = {}) {
  const seed = options.seed ? options.seed.slice() : robot.home.slice();
  const candidates = [];
  const solver = ANALYTIC[robot.ik];
  if (solver) {
    for (const raw of solver(robot, target, seed)) {
      const q = normalizeCandidate(robot, raw);
      const err = poseError(robot, q, target);
      const okPosition = err.position < 1e-6;
      const okRotation = !target.rotation || err.rotation < 1e-4;
      if (okPosition && okRotation) {
        candidates.push({
          q,
          error: err,
          withinLimits: withinLimits(robot, q),
          distance: Math.hypot.apply(null, q.map((value, i) => value - seed[i]))
        });
      }
    }
  }

  const inside = candidates.filter((candidate) => candidate.withinLimits);
  if (inside.length) {
    inside.sort((a, b) => a.distance - b.distance);
    return {
      ok: true,
      q: inside[0].q,
      solver: 'analytic',
      error: inside[0].error,
      alternatives: inside.length,
      outOfLimits: false
    };
  }

  if (candidates.length) {
    candidates.sort((a, b) => a.distance - b.distance);
    return {
      ok: true,
      q: candidates[0].q,
      solver: 'analytic',
      error: candidates[0].error,
      alternatives: candidates.length,
      outOfLimits: true
    };
  }

  const numeric = numericIK(robot, target, seed, options);
  return {
    ok: numeric.ok,
    q: numeric.q,
    solver: 'numeric',
    error: numeric.error,
    alternatives: 0,
    outOfLimits: !withinLimits(robot, numeric.q)
  };
}

/**
 * Sample the joint space and report the envelope the tool can reach: the
 * radial and height bounds of the end effector. Deterministic, so the numbers
 * are stable between runs.
 */
export function sampleWorkspace(robot, count = 6000) {
  let state = 20260101;
  const next = () => {
    state = (state * 1103515245 + 12345) % 2147483648;
    return state / 2147483648;
  };
  let radiusMin = Infinity;
  let radiusMax = 0;
  let zMin = Infinity;
  let zMax = -Infinity;
  for (let i = 0; i < count; i++) {
    const q = robot.dh.map((joint) => joint.min + next() * (joint.max - joint.min));
    const position = forwardKinematics(robot, q).ee.position;
    const radius = Math.hypot(position[0], position[1]);
    if (radius < radiusMin) radiusMin = radius;
    if (radius > radiusMax) radiusMax = radius;
    if (position[2] < zMin) zMin = position[2];
    if (position[2] > zMax) zMax = position[2];
  }
  return {
    radiusMin: Number.isFinite(radiusMin) ? radiusMin : 0,
    radiusMax,
    zMin: Number.isFinite(zMin) ? zMin : 0,
    zMax: Number.isFinite(zMax) ? zMax : 0
  };
}

/**
 * Second order estimate for a joint loop: natural frequency, damping ratio and
 * the overshoot those two predict. Useful as a starting point, not a promise.
 */
export function estimateLoop(gains, plant) {
  const kp = Math.max(1e-6, gains.kp);
  const inertia = Math.max(1e-9, plant.inertia);
  const wn = Math.sqrt(kp / inertia);
  const zeta = (plant.damping + gains.kd) / (2 * Math.sqrt(kp * inertia));
  const overshoot = zeta < 1 ? Math.exp((-Math.PI * zeta) / Math.sqrt(1 - zeta * zeta)) * 100 : 0;
  return { wn, zeta, overshoot };
}

export function reachable(robot, target) {
  const result = solveIK(robot, target, { seed: robot.home });
  return result.ok && result.error.position < 1e-3;
}
