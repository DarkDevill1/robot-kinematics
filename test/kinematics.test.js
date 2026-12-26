/*
 * Kinematics tests. No dependencies.
 * Run: node test/kinematics.test.js
 */
import {
  forwardKinematics,
  solveIK,
  numericIK,
  jacobian,
  poseError,
  distance,
  rotationErrorAngle,
  matrixToEulerZYX,
  eulerZYXToMatrix,
  rotation3,
  multiply3,
  transpose3,
  withinLimits
} from '../assets/kinematics.js';
import { ROBOTS, getRobot } from '../assets/robots.js';
import { sampleWorkspace, estimateLoop } from '../assets/kinematics.js';
import { DEFAULT_PLANT } from '../assets/control.js';

let failures = 0;
let checks = 0;

function check(name, condition, detail = '') {
  checks++;
  if (!condition) {
    failures++;
    console.error('FAIL ' + name + (detail ? '\n  ' + detail : ''));
  }
}

function close(name, actual, expected, tolerance = 1e-9) {
  checks++;
  if (!(Math.abs(actual - expected) <= tolerance)) {
    failures++;
    console.error('FAIL ' + name + '\n  expected ' + expected + ', got ' + actual);
  }
}

// Deterministic pseudo random so a failure is reproducible.
let seed = 12345;
function random() {
  seed = (seed * 1103515245 + 12345) % 2147483648;
  return seed / 2147483648;
}
function randomJoints(robot) {
  return robot.dh.map((joint) => joint.min + random() * (joint.max - joint.min));
}

// --- forward kinematics on known poses -----------------------------------
const planar = getRobot('planar2r');
const flat = forwardKinematics(planar, [0, 0]);
close('planar at zero x', flat.ee.position[0], 1.05, 1e-12);
close('planar at zero y', flat.ee.position[1], 0, 1e-12);
const turned = forwardKinematics(planar, [Math.PI / 2, 0]);
close('planar rotated y', turned.ee.position[1], 1.05, 1e-12);

const art3 = getRobot('articulated3');
const artHome = forwardKinematics(art3, [0, 0, 0]);
close('articulated3 reach along x', artHome.ee.position[0], 0.9, 1e-12);
close('articulated3 base height', artHome.ee.position[2], 0.25, 1e-12);

const scara = getRobot('scara');
const scaraHome = forwardKinematics(scara, [0, 0, 0]);
close('scara planar reach', scaraHome.ee.position[0], 0.9, 1e-12);
const scaraUp = forwardKinematics(scara, [0, 0, 0.2]);
close('scara prismatic height', scaraUp.ee.position[2], 0.2, 1e-12);
close('scara prismatic leaves x alone', scaraUp.ee.position[0], 0.9, 1e-12);

// --- spherical wrist structure -------------------------------------------
const arm6 = getRobot('spherical6');
for (let i = 0; i < 25; i++) {
  const q = randomJoints(arm6);
  const fk = forwardKinematics(arm6, q);
  const wrist4 = fk.positions[4];
  const wrist5 = fk.positions[5];
  check('wrist axes meet at one point', distance(wrist4, wrist5) < 1e-12, JSON.stringify({ wrist4, wrist5 }));
  const toolLength = distance(fk.ee.position, wrist5);
  close('tool offset is d6', toolLength, arm6.dh[5].d, 1e-9);
}

// --- analytic round trips -------------------------------------------------
const roundTripCases = [
  { robot: planar, tolerance: 1e-9, orientation: false },
  { robot: art3, tolerance: 1e-9, orientation: false },
  { robot: scara, tolerance: 1e-9, orientation: false },
  { robot: arm6, tolerance: 1e-7, orientation: true }
];

for (const { robot, tolerance, orientation } of roundTripCases) {
  let worstPosition = 0;
  let worstRotation = 0;
  let failuresHere = 0;
  let outOfLimits = 0;
  let numericSolves = 0;
  for (let i = 0; i < 200; i++) {
    const q = randomJoints(robot);
    const fk = forwardKinematics(robot, q);
    const target = { position: fk.ee.position };
    if (orientation) target.rotation = fk.ee.rotation;
    const result = solveIK(robot, target, { seed: robot.home });
    if (!result.ok) {
      failuresHere++;
      continue;
    }
    const solved = forwardKinematics(robot, result.q);
    worstPosition = Math.max(worstPosition, distance(solved.ee.position, target.position));
    if (orientation) worstRotation = Math.max(worstRotation, rotationErrorAngle(solved.ee.rotation, target.rotation));
    if (!withinLimits(robot, result.q)) outOfLimits++;
    if (result.solver === 'numeric') numericSolves++;
  }
  check(robot.id + ' solves every reachable pose', failuresHere === 0, failuresHere + ' failures');
  check(robot.id + ' position error stays under tolerance', worstPosition < tolerance, 'worst ' + worstPosition);
  if (orientation) {
    check(robot.id + ' orientation error stays under tolerance', worstRotation < 1e-6, 'worst ' + worstRotation);
  }
  check(robot.id + ' respects joint limits', outOfLimits === 0, outOfLimits + ' solutions outside limits');
  check(robot.id + ' uses the closed form, not the fallback', numericSolves === 0, numericSolves + ' numeric solves');
}

// The six axis arm should report more than one analytic branch on a general pose.
const armPose = forwardKinematics(arm6, [0.4, 0.5, -0.6, 0.3, 0.7, -0.2]);
const armSolve = solveIK(arm6, { position: armPose.ee.position, rotation: armPose.ee.rotation }, { seed: arm6.home });
check('six axis IK is analytic', armSolve.solver === 'analytic', armSolve.solver);
check('six axis IK finds several branches', armSolve.alternatives >= 2, String(armSolve.alternatives));

// --- unreachable targets --------------------------------------------------
const tooFar = solveIK(planar, { position: [5, 0, 0] }, { seed: planar.home });
check('unreachable planar target is refused', !tooFar.ok || tooFar.error.position > 1e-3);

const armTooFar = solveIK(arm6, {
  position: [3, 3, 3],
  rotation: forwardKinematics(arm6, arm6.home).ee.rotation
}, { seed: arm6.home });
check('unreachable six axis target is refused', !armTooFar.ok || armTooFar.error.position > 1e-2);

// --- jacobian against finite differences ---------------------------------
function numericJacobian(robot, q, epsilon = 1e-6) {
  const base = forwardKinematics(robot, q).ee.position;
  const columns = [];
  for (let i = 0; i < robot.dh.length; i++) {
    const shifted = q.slice();
    shifted[i] += epsilon;
    const moved = forwardKinematics(robot, shifted).ee.position;
    columns.push([
      (moved[0] - base[0]) / epsilon,
      (moved[1] - base[1]) / epsilon,
      (moved[2] - base[2]) / epsilon
    ]);
  }
  return columns;
}

for (const robot of ROBOTS) {
  const q = randomJoints(robot);
  const fk = forwardKinematics(robot, q);
  const analytic = jacobian(robot, fk, fk.ee.position);
  const numeric = numericJacobian(robot, q);
  let worst = 0;
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < robot.dh.length; c++) {
      worst = Math.max(worst, Math.abs(analytic[r][c] - numeric[c][r]));
    }
  }
  check(robot.id + ' jacobian matches finite differences', worst < 1e-5, 'worst ' + worst);
}

// --- numeric solver -------------------------------------------------------
const numericTarget = forwardKinematics(arm6, [0.9, -0.4, 0.8, 0.5, -0.6, 1.1]).ee;
const numericResult = numericIK(arm6, {
  position: numericTarget.position,
  rotation: numericTarget.rotation
}, [0, 0, 0, 0, 0, 0], { iterations: 400 });
check('numeric IK converges from a poor seed', numericResult.ok, JSON.stringify(numericResult.error));
check('numeric IK lands on the pose', distance(numericResult.q && forwardKinematics(arm6, numericResult.q).ee.position, numericTarget.position) < 1e-3);

// --- rotation helpers -----------------------------------------------------
const angles = [0.3, -0.4, 1.1];
const matrix = eulerZYXToMatrix(angles[0], angles[1], angles[2]);
const back = matrixToEulerZYX(matrix);
check('euler round trip', Math.abs(back[0] - angles[0]) < 1e-9 && Math.abs(back[1] - angles[1]) < 1e-9 && Math.abs(back[2] - angles[2]) < 1e-9, JSON.stringify(back));

const identityRotation = [1, 0, 0, 0, 1, 0, 0, 0, 1];
close('rotation error of identical matrices', rotationErrorAngle(identityRotation, identityRotation), 0, 1e-12);
close('rotation error of a 90 degree turn', rotationErrorAngle(identityRotation, eulerZYXToMatrix(0, 0, Math.PI / 2)), Math.PI / 2, 1e-9);

// Orthonormal rotation matrices stay orthonormal through the chain.
for (const robot of ROBOTS) {
  const fk = forwardKinematics(robot, randomJoints(robot));
  const r = rotation3(fk.frames[fk.frames.length - 1]);
  const shouldBeIdentity = multiply3(transpose3(r), r);
  let worst = 0;
  for (let i = 0; i < 9; i++) {
    worst = Math.max(worst, Math.abs(shouldBeIdentity[i] - identityRotation[i]));
  }
  check(robot.id + ' end effector rotation is orthonormal', worst < 1e-12, 'worst ' + worst);
}

// --- pose error helper ----------------------------------------------------
const robotPose = forwardKinematics(planar, [0.2, 0.4]).ee;
const zeroError = poseError(planar, [0.2, 0.4], { position: robotPose.position });
close('pose error is zero at the same pose', zeroError.position, 0, 1e-12);


// --- worked examples, the numbers printed in the README --------------------
const DEG = Math.PI / 180;
const worked = [
  { robot: 'planar2r', q: [30 * DEG, 45 * DEG], expected: [0.6361, 0.7347, 0] },
  { robot: 'articulated3', q: [0, 20 * DEG, -40 * DEG], expected: [0.8457, 0, 0.2842] },
  { robot: 'scara', q: [0, 30 * DEG, 0.15], expected: [0.8464, 0.2, 0.15] },
  { robot: 'spherical6', q: [0, 0, 0, 0, 0, 0], expected: [0.45, 0, 0.85] },
  { robot: 'spherical6', q: [90 * DEG, 0, 0, 0, 0, 0], expected: [0, 0.45, 0.85] }
];
for (const example of worked) {
  const pose = forwardKinematics(getRobot(example.robot), example.q).ee.position;
  const ok = example.expected.every((value, i) => Math.abs(pose[i] - value) < 5e-5);
  check(
    'worked example ' + example.robot + ' ' + JSON.stringify(example.q.map((v) => Math.round(v / DEG * 100) / 100)),
    ok,
    'got ' + pose.map((v) => v.toFixed(4)).join(', ')
  );
}


// --- workspace sampling ---------------------------------------------------
const planarSpace = sampleWorkspace(planar, 3000);
check('planar workspace outer radius matches the arm length', Math.abs(planarSpace.radiusMax - 1.05) < 1e-6, String(planarSpace.radiusMax));
check('planar workspace stays in its plane', Math.abs(planarSpace.zMax - planarSpace.zMin) < 1e-9, JSON.stringify(planarSpace));
check('planar inner radius is the difference of the links or more', planarSpace.radiusMin > 0.1 && planarSpace.radiusMin < 0.3, String(planarSpace.radiusMin));

const scaraSpace = sampleWorkspace(scara, 3000);
check('scara workspace reaches 0.9 m', Math.abs(scaraSpace.radiusMax - 0.9) < 1e-6, String(scaraSpace.radiusMax));
check('scara prismatic travel sets the height span', Math.abs(scaraSpace.zMax - scaraSpace.zMin - 0.7) < 0.02, JSON.stringify(scaraSpace));

const armSpace = sampleWorkspace(arm6, 3000);
check('six axis workspace is inside its link lengths', armSpace.radiusMax < 1.0 && armSpace.radiusMax > 0.7, String(armSpace.radiusMax));
check('six axis workspace has height', armSpace.zMax - armSpace.zMin > 1.0, JSON.stringify(armSpace));

// Sampling is deterministic: two calls give the same envelope.
const repeatSpace = sampleWorkspace(arm6, 3000);
check('workspace sampling is deterministic', JSON.stringify(repeatSpace) === JSON.stringify(armSpace));

// --- loop estimate --------------------------------------------------------
const estimate = estimateLoop({ kp: 30, ki: 6, kd: 1.5 }, DEFAULT_PLANT);
check('natural frequency follows sqrt(kp/J)', Math.abs(estimate.wn - Math.sqrt(30 / DEFAULT_PLANT.inertia)) < 1e-9, String(estimate.wn));
check('damping ratio follows the standard form', Math.abs(estimate.zeta - (DEFAULT_PLANT.damping + 1.5) / (2 * Math.sqrt(30 * DEFAULT_PLANT.inertia))) < 1e-9, String(estimate.zeta));
check('predicted overshoot is small but not zero', estimate.overshoot > 0.5 && estimate.overshoot < 10, String(estimate.overshoot));
const stiffEstimate = estimateLoop({ kp: 30, ki: 6, kd: 0 }, DEFAULT_PLANT);
check('removing Kd lowers the damping ratio', stiffEstimate.zeta < estimate.zeta, String(stiffEstimate.zeta));
check('removing Kd raises the predicted overshoot', stiffEstimate.overshoot > estimate.overshoot * 2, String(stiffEstimate.overshoot));


// --- SCARA family: the four orderings of three revolute plus one prismatic ----
const scaraFamily = ['scara-rrrp', 'scara-rrpr', 'scara-rprr', 'scara-prrr'].map(getRobot);
check('the SCARA family has four orderings', scaraFamily.length === 4 && scaraFamily.every(Boolean));

const rrrpFk = forwardKinematics(getRobot('scara-rrrp'), [0, 30 * DEG, -20 * DEG, 0.1]);
close('RRRP hand-worked x', rrrpFk.ee.position[0], 1.0926, 5e-4);
close('RRRP hand-worked y', rrrpFk.ee.position[1], 0.2434, 5e-4);
close('RRRP hand-worked z', rrrpFk.ee.position[2], 0.1, 1e-9);

const rrprFk = forwardKinematics(getRobot('scara-rrpr'), [0, 30 * DEG, 0.05, 0]);
close('RRPR hand-worked x', rrprFk.ee.position[0], 0.8464, 5e-4);
close('RRPR hand-worked y', rrprFk.ee.position[1], 0.2, 5e-4);
close('RRPR hand-worked z', rrprFk.ee.position[2], 0.05, 1e-9);

const rprrFk = forwardKinematics(getRobot('scara-rprr'), [0, 0.05, 30 * DEG, 0]);
close('RPRR hand-worked x', rprrFk.ee.position[0], 0.7598, 5e-4);
close('RPRR hand-worked y', rprrFk.ee.position[1], 0.15, 5e-4);
close('RPRR hand-worked z', rprrFk.ee.position[2], 0.05, 1e-9);

const prrrFk = forwardKinematics(getRobot('scara-prrr'), [0.2, 0, 30 * DEG, -20 * DEG]);
close('PRRR hand-worked x', prrrFk.ee.position[0], 0.9501, 5e-4);
close('PRRR hand-worked y', prrrFk.ee.position[1], 0.2097, 5e-4);
close('PRRR hand-worked z', prrrFk.ee.position[2], 0.2, 1e-9);

for (const robot of scaraFamily) {
  let worst = 0;
  let misses = 0;
  let numeric = 0;
  for (let i = 0; i < 200; i++) {
    const q = randomJoints(robot);
    const fk = forwardKinematics(robot, q);
    const result = solveIK(robot, { position: fk.ee.position, rotation: null }, { seed: q });
    if (!result.ok) {
      misses++;
      continue;
    }
    if (result.solver !== 'analytic') numeric++;
    worst = Math.max(worst, distance(forwardKinematics(robot, result.q).ee.position, fk.ee.position));
  }
  check(robot.id + ' round trips through the closed form', misses === 0 && numeric === 0, misses + ' misses, ' + numeric + ' numeric');
  check(robot.id + ' round trip error is tiny', worst < 1e-9, String(worst));

  const space = sampleWorkspace(robot, 2000);
  check(robot.id + ' workspace stays inside its links', space.radiusMax <= robot.reach + 1e-3, space.radiusMax + ' vs ' + robot.reach);
  check(robot.id + ' workspace has a height range', space.zMax - space.zMin > 0.1, JSON.stringify(space));
}

const reaches = scaraFamily.map((robot) => Number(sampleWorkspace(robot, 2000).radiusMax.toFixed(2)));
check('every ordering has its own reach', new Set(reaches).size === 4, reaches.join(', '));

if (failures) {
  console.error('\n' + failures + ' of ' + checks + ' checks failed');
  process.exit(1);
}
console.log('all ' + checks + ' checks passed');
