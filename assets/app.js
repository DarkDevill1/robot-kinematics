/* Robot Kinematics Studio - interface logic. */
import { ROBOTS, getRobot, cloneRobot } from './robots.js';
import {
  forwardKinematics,
  solveIK,
  matrixToEulerZYX,
  eulerZYXToMatrix,
  rotationErrorAngle,
  distance
} from './kinematics.js';
import { RobotView } from './scene3d.js';
import { PlanarView } from './views2d.js';

const DEG = Math.PI / 180;
const RAD = 180 / Math.PI;

const state = {
  robot: null,
  q: [],
  animation: null,
  lastSolver: 'ready'
};

const el = {};

function $(id) { return document.getElementById(id); }

function fmt(value, digits = 3) {
  return Number(value).toFixed(digits);
}

function isPrismatic(joint) {
  return joint.type === 'prismatic';
}

function jointValueText(joint, value) {
  return isPrismatic(joint) ? fmt(value, 3) + ' m' : fmt(value * RAD, 1) + ' deg';
}

function selectRobot(id) {
  state.robot = cloneRobot(getRobot(id));
  state.q = state.robot.home.slice();
  state.lastSolver = 'ready';
  el.scene.setRobot(state.robot);
  buildRobotTabs();
  buildJointControls();
  buildPresets();
  buildDhTable();
  setTargetInputs(state.robot.target, null);
  el.ikResult.textContent = '';
  el.ikResult.className = 'ik-result';
  const hasWrist = !!state.robot.orientation;
  el.orientationRow.hidden = !hasWrist;
  el.matchOrientationWrap.hidden = !hasWrist;
  el.matchOrientation.checked = hasWrist;
  update();
}

function buildRobotTabs() {
  el.robotTabs.innerHTML = '';
  for (const robot of ROBOTS) {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'tab' + (robot.id === state.robot.id ? ' active' : '');
    button.textContent = robot.short;
    button.addEventListener('click', () => selectRobot(robot.id));
    el.robotTabs.appendChild(button);
  }
  el.robotDesc.textContent = state.robot.description;
}

function buildJointControls() {
  el.joints.innerHTML = '';
  state.robot.dh.forEach((joint, index) => {
    const row = document.createElement('div');
    row.className = 'joint-row';

    const head = document.createElement('div');
    head.className = 'joint-head';
    const label = document.createElement('span');
    label.className = 'joint-label';
    label.textContent = joint.label;
    const value = document.createElement('span');
    value.className = 'joint-value';
    value.dataset.joint = String(index);
    head.appendChild(label);
    head.appendChild(value);

    const slider = document.createElement('input');
    slider.type = 'range';
    slider.dataset.joint = String(index);
    if (isPrismatic(joint)) {
      slider.min = joint.min;
      slider.max = joint.max;
      slider.step = 0.005;
      slider.value = state.q[index];
    } else {
      slider.min = joint.min * RAD;
      slider.max = joint.max * RAD;
      slider.step = 0.5;
      slider.value = state.q[index] * RAD;
    }
    slider.addEventListener('input', () => {
      const raw = parseFloat(slider.value);
      state.q[index] = isPrismatic(joint) ? raw : raw * DEG;
      state.lastSolver = 'manual';
      update();
    });

    row.appendChild(head);
    row.appendChild(slider);
    el.joints.appendChild(row);
  });
}

function buildPresets() {
  el.presets.innerHTML = '';
  for (const preset of state.robot.presets) {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'chip';
    button.textContent = preset.name;
    button.addEventListener('click', () => animateTo(preset.q));
    el.presets.appendChild(button);
  }
}

function buildDhTable() {
  const tbody = el.dhTable.querySelector('tbody');
  tbody.innerHTML = '';
  state.robot.dh.forEach((joint, index) => {
    const row = document.createElement('tr');

    const name = document.createElement('td');
    name.textContent = 'J' + (index + 1);
    row.appendChild(name);

    const type = document.createElement('td');
    type.textContent = isPrismatic(joint) ? 'P' : 'R';
    row.appendChild(type);

    const makeInput = (value, step, onChange) => {
      const input = document.createElement('input');
      input.type = 'number';
      input.step = step;
      input.value = value;
      input.addEventListener('change', () => {
        const parsed = parseFloat(input.value);
        if (!Number.isFinite(parsed)) return;
        onChange(parsed);
        update();
      });
      return input;
    };

    const cellA = document.createElement('td');
    cellA.appendChild(makeInput(fmt(joint.a, 3), 0.01, (value) => { state.robot.dh[index].a = value; }));
    row.appendChild(cellA);

    const cellAlpha = document.createElement('td');
    cellAlpha.appendChild(makeInput(fmt(joint.alpha * RAD, 1), 1, (value) => { state.robot.dh[index].alpha = value * DEG; }));
    row.appendChild(cellAlpha);

    const cellD = document.createElement('td');
    cellD.appendChild(makeInput(fmt(joint.d, 3), 0.01, (value) => { state.robot.dh[index].d = value; }));
    row.appendChild(cellD);

    tbody.appendChild(row);
  });
}

function setTargetInputs(position, rotation) {
  el.tx.value = fmt(position[0], 3);
  el.ty.value = fmt(position[1], 3);
  el.tz.value = fmt(position[2], 3);
  if (rotation) {
    const euler = matrixToEulerZYX(rotation);
    el.tr.value = fmt(euler[0] * RAD, 1);
    el.tp.value = fmt(euler[1] * RAD, 1);
    el.tyaw.value = fmt(euler[2] * RAD, 1);
  }
}

function update() {
  const fk = forwardKinematics(state.robot, state.q);
  el.scene.update(fk, state.robot);
  el.topView.draw(fk.positions, fk.ee.position, state.robot.reach);
  el.sideView.draw(fk.positions, fk.ee.position, state.robot.reach);

  const euler = matrixToEulerZYX(fk.ee.rotation);
  el.readPosition.textContent = 'x ' + fmt(fk.ee.position[0]) + '  y ' + fmt(fk.ee.position[1]) + '  z ' + fmt(fk.ee.position[2]);
  el.readOrientation.textContent = 'roll ' + fmt(euler[0] * RAD, 1) + '  pitch ' + fmt(euler[1] * RAD, 1) + '  yaw ' + fmt(euler[2] * RAD, 1);
  el.readSolver.textContent = state.lastSolver;

  document.querySelectorAll('.joint-value').forEach((node) => {
    const index = Number(node.dataset.joint);
    node.textContent = jointValueText(state.robot.dh[index], state.q[index]);
  });
  document.querySelectorAll('input[data-joint]').forEach((slider) => {
    const index = Number(slider.dataset.joint);
    slider.value = isPrismatic(state.robot.dh[index]) ? state.q[index] : state.q[index] * RAD;
  });

  el.scene.render();
}

function animateTo(target, duration = 420) {
  if (state.animation) clearTimeout(state.animation);
  el.scene.resetTrail();
  el.topView.resetTrail();
  el.sideView.resetTrail();
  const start = state.q.slice();
  const delta = target.map((value, i) => value - start[i]);
  const begin = performance.now();

  const step = () => {
    const now = performance.now();
    const t = Math.min(1, (now - begin) / duration);
    const eased = t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
    state.q = start.map((value, i) => value + delta[i] * eased);
    update();
    if (t < 1) {
      state.animation = setTimeout(step, 16);
    } else {
      state.q = target.slice();
      state.animation = null;
      el.scene.resetTrail();
      el.topView.resetTrail();
      el.sideView.resetTrail();
      update();
    }
  };
  state.animation = setTimeout(step, 0);
}

function readTarget() {
  const target = {
    position: [parseFloat(el.tx.value) || 0, parseFloat(el.ty.value) || 0, parseFloat(el.tz.value) || 0]
  };
  if (state.robot.orientation && el.matchOrientation.checked) {
    target.rotation = eulerZYXToMatrix(
      (parseFloat(el.tr.value) || 0) * DEG,
      (parseFloat(el.tp.value) || 0) * DEG,
      (parseFloat(el.tyaw.value) || 0) * DEG
    );
  }
  return target;
}

function solveFromInputs() {
  const target = readTarget();
  const result = solveIK(state.robot, target, { seed: state.q });

  if (!result.ok) {
    const closest = result.error ? result.error.position : Infinity;
    el.ikResult.className = 'ik-result bad';
    el.ikResult.textContent = 'No solution: the target is out of reach. Closest approach is ' + fmt(closest, 3) + ' m away.';
    state.lastSolver = 'no solution';
    update();
    return;
  }

  const solved = forwardKinematics(state.robot, result.q);
  const positionError = distance(solved.ee.position, target.position);
  const orientationError = target.rotation ? rotationErrorAngle(solved.ee.rotation, target.rotation) : 0;

  animateTo(result.q);
  state.lastSolver = result.solver + (result.outOfLimits ? ', outside limits' : '');
  el.ikResult.className = 'ik-result' + (result.outOfLimits ? ' warn' : '');
  const parts = [];
  parts.push(result.solver === 'analytic' ? 'Solved with the closed form.' : 'Solved numerically.');
  parts.push('Position error ' + fmt(positionError, 4) + ' m');
  if (target.rotation) parts.push('orientation error ' + fmt(orientationError * RAD, 2) + ' deg');
  if (result.alternatives > 1) parts.push(result.alternatives + ' solutions found, the nearest to the current pose was applied');
  if (result.outOfLimits) parts.push('this solution needs a joint outside its limits');
  el.ikResult.textContent = parts.join('. ') + '.';
  update();
}

function useCurrentPoseAsTarget() {
  const fk = forwardKinematics(state.robot, state.q);
  setTargetInputs(fk.ee.position, fk.ee.rotation);
  el.ikResult.className = 'ik-result';
  el.ikResult.textContent = 'Target set from the current tool pose.';
}

function init() {
  el.robotTabs = $('robotTabs');
  el.robotDesc = $('robotDesc');
  el.joints = $('joints');
  el.presets = $('presets');
  el.dhTable = $('dhTable');
  el.tx = $('tx');
  el.ty = $('ty');
  el.tz = $('tz');
  el.tr = $('tr');
  el.tp = $('tp');
  el.tyaw = $('tyaw');
  el.matchOrientation = $('matchOrientation');
  el.matchOrientationWrap = $('matchOrientationWrap');
  el.orientationRow = $('orientationRow');
  el.ikResult = $('ikResult');
  el.readPosition = $('readPosition');
  el.readOrientation = $('readOrientation');
  el.readSolver = $('readSolver');
  el.trailToggle = $('trailToggle');

  el.scene = new RobotView($('scene'));
  el.topView = new PlanarView($('topView'), 'top');
  el.sideView = new PlanarView($('sideView'), 'side');

  $('solveBtn').addEventListener('click', solveFromInputs);
  $('fromPoseBtn').addEventListener('click', useCurrentPoseAsTarget);
  $('resetJoints').addEventListener('click', () => animateTo(state.robot.home));
  $('resetViewBtn').addEventListener('click', () => el.scene.resetView());
  $('resetDh').addEventListener('click', () => {
    const fresh = cloneRobot(getRobot(state.robot.id));
    state.robot.dh = fresh.dh;
    state.q = state.q.map((value, i) => Math.max(state.robot.dh[i].min, Math.min(state.robot.dh[i].max, value)));
    buildDhTable();
    buildJointControls();
    el.scene.setRobot(state.robot);
    update();
  });

  el.trailToggle.addEventListener('change', () => {
    el.scene.setTrailEnabled(el.trailToggle.checked);
    if (!el.trailToggle.checked) {
      el.topView.resetTrail();
      el.sideView.resetTrail();
    }
  });

  window.addEventListener('resize', () => {
    el.scene.resize();
    update();
  });

  if ('ResizeObserver' in window) {
    const observer = new ResizeObserver(() => {
      el.scene.resize();
      update();
    });
    observer.observe($('scene').parentElement);
  }

  selectRobot(ROBOTS[0].id);
}

document.addEventListener('DOMContentLoaded', init);
