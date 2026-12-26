/* Robot Kinematics Studio - interface logic. */
import { ROBOTS, getRobot, cloneRobot, buildCustomScara } from './robots.js?v=1.8.0';
import {
  forwardKinematics,
  solveIK,
  matrixToEulerZYX,
  eulerZYXToMatrix,
  rotationErrorAngle,
  distance,
  sampleWorkspace,
  estimateLoop
} from './kinematics.js?v=1.8.0';
import { RobotView } from './scene3d.js?v=1.8.0';
import { PlanarView } from './views2d.js?v=1.8.0';
import { JointLoop, DEFAULT_GAINS, DEFAULT_PLANT, stepMetrics } from './control.js?v=1.8.0';
import { StepPlot } from './plot.js?v=1.8.0';

const DEG = Math.PI / 180;
const RAD = 180 / Math.PI;
const SIM_STEP = 0.001;
const RECORD_EVERY = 5;
const PLOT_WINDOW = 6;
const STEP_SIZE = 30 * DEG;
const PRISMATIC_STEP = 0.1;

const state = {
  robot: null,
  q: [],
  loops: [],
  controlEnabled: false,
  tuneJoint: 0,
  stepTest: null,
  simTime: 0,
  lastTick: 0,
  animation: null,
  lastSolver: 'ready',
  needsRender: true
};


/* ------------------------------------------------------------------- units */

const UNITS = { length: 'm', angle: 'deg' };
const LENGTH_SCALE = { m: 1, cm: 100, mm: 1000 };

function lengthOut(metres) {
  return metres * LENGTH_SCALE[UNITS.length];
}

function lengthIn(value) {
  return value / LENGTH_SCALE[UNITS.length];
}

function lengthDigits() {
  return UNITS.length === 'm' ? 3 : 1;
}

function lengthStep() {
  return UNITS.length === 'm' ? 0.01 : UNITS.length === 'cm' ? 1 : 10;
}

function lengthText(metres) {
  return fmt(lengthOut(metres), lengthDigits()) + ' ' + UNITS.length;
}

function angleOut(radians) {
  return UNITS.angle === 'deg' ? radians * RAD : radians;
}

function angleIn(value) {
  return UNITS.angle === 'deg' ? value * DEG : value;
}

function angleDigits() {
  return UNITS.angle === 'deg' ? 1 : 3;
}

function angleStep() {
  return UNITS.angle === 'deg' ? 1 : 0.01;
}

function angleText(radians) {
  return fmt(angleOut(radians), angleDigits()) + (UNITS.angle === 'deg' ? ' deg' : ' rad');
}

const BUILD = '1.8.0';

const el = {};

function $(id) { return document.getElementById(id); }

function fmt(value, digits = 3) {
  return Number(value).toFixed(digits);
}

function isPrismatic(joint) {
  return joint.type === 'prismatic';
}

function jointText(joint, value) {
  return isPrismatic(joint) ? lengthText(value) : angleText(value);
}

function makeLoops(robot) {
  return robot.dh.map(() => new JointLoop({ ...DEFAULT_PLANT }, { ...DEFAULT_GAINS }));
}

function syncLoopsToPose() {
  state.loops.forEach((loop, index) => {
    loop.reset(state.q[index]);
    loop.setpoint = state.q[index];
    loop.clearHistory();
  });
  state.simTime = 0;
  state.stepTest = null;
}

function selectRobot(id) {
  state.robot = cloneRobot(getRobot(id));
  state.q = state.robot.home.slice();
  state.loops = makeLoops(state.robot);
  syncLoopsToPose();
  state.lastSolver = 'ready';
  state.tuneJoint = 0;

  el.scene.setRobot(state.robot);
  buildRobotTabs();
  buildJointControls();
  buildTuneJointOptions();
  buildGainsTable();
  buildWorkspaceTable();
  buildPresets();
  buildDhTable();
  setTargetInputs(state.robot.target, null);
  el.ikResult.textContent = '';
  el.ikResult.className = 'ik-result';
  el.controlResult.textContent = '';

  const hasWrist = !!state.robot.orientation;
  el.orientationRow.hidden = !hasWrist;
  el.matchOrientationWrap.hidden = !hasWrist;
  el.matchOrientation.checked = hasWrist;

  update(true);
  if (window.history && window.history.replaceState) {
    try {
      const url = new URL(window.location.href);
      url.searchParams.set('robot', state.robot.id);
      window.history.replaceState(null, '', url.toString());
    } catch (err) { /* file:// or blocked history */ }
  }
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

    const controls = document.createElement('div');
    controls.className = 'joint-controls';

    const slider = document.createElement('input');
    slider.type = 'range';
    slider.dataset.joint = String(index);
    if (isPrismatic(joint)) {
      slider.min = lengthOut(joint.min);
      slider.max = lengthOut(joint.max);
      slider.step = UNITS.length === 'm' ? 0.005 : UNITS.length === 'cm' ? 0.5 : 5;
      slider.value = lengthOut(state.q[index]);
    } else {
      slider.min = angleOut(joint.min);
      slider.max = angleOut(joint.max);
      slider.step = UNITS.angle === 'deg' ? 0.5 : 0.01;
      slider.value = angleOut(state.q[index]);
    }

    const number = document.createElement('input');
    number.type = 'number';
    number.className = 'joint-number';
    number.dataset.joint = String(index);
    number.step = isPrismatic(joint) ? lengthStep() : angleStep();
    number.value = isPrismatic(joint) ? fmt(lengthOut(state.q[index]), lengthDigits()) : fmt(angleOut(state.q[index]), angleDigits());

    const apply = (raw) => {
      if (!Number.isFinite(raw)) return;
      const value2 = isPrismatic(joint) ? lengthIn(raw) : angleIn(raw);
      const clamped = Math.max(joint.min, Math.min(joint.max, value2));
      setJoint(index, clamped);
    };

    slider.addEventListener('input', () => apply(parseFloat(slider.value)));
    number.addEventListener('change', () => apply(parseFloat(number.value)));

    controls.appendChild(slider);
    controls.appendChild(number);
    row.appendChild(head);
    row.appendChild(controls);
    el.joints.appendChild(row);
  });
}

/** Set a joint either as the angle itself or as the setpoint of its loop. */
function setJoint(index, value) {
  if (state.controlEnabled) {
    state.loops[index].setpoint = value;
    state.lastSolver = 'control';
  } else {
    state.q[index] = value;
    state.loops[index].reset(value);
    state.lastSolver = 'manual';
  }
  update();
}

function setAllSetpoints(values) {
  if (state.controlEnabled) {
    values.forEach((value, index) => { state.loops[index].setpoint = value; });
  } else {
    state.q = values.slice();
    state.loops.forEach((loop, index) => loop.reset(values[index]));
    update();
  }
}

function buildTuneJointOptions() {
  el.tuneJoint.innerHTML = '';
  state.robot.dh.forEach((joint, index) => {
    const option = document.createElement('option');
    option.value = String(index);
    const name = joint.label.replace(/^q\d+\s*/, '').replace(/[()]/g, '').trim();
    option.textContent = 'J' + (index + 1) + (name ? ' ' + name : '');
    option.title = joint.label;
    el.tuneJoint.appendChild(option);
  });
  el.tuneJoint.value = String(Math.min(state.tuneJoint, state.robot.dh.length - 1));
}

function buildGainsTable() {
  const tbody = el.gainsTable.querySelector('tbody');
  tbody.innerHTML = '';
  state.robot.dh.forEach((joint, index) => {
    const row = document.createElement('tr');
    row.dataset.joint = String(index);
    row.className = index === state.tuneJoint ? 'active' : '';
    row.addEventListener('click', (event) => {
      if (event.target.tagName === 'INPUT') return;
      state.tuneJoint = index;
      el.tuneJoint.value = String(index);
      refreshGainsTable();
      drawPlot();
    });

    const name = document.createElement('td');
    name.textContent = 'J' + (index + 1);
    row.appendChild(name);

    ['kp', 'ki', 'kd'].forEach((key) => {
      const cell = document.createElement('td');
      const input = document.createElement('input');
      input.type = 'number';
      input.step = key === 'kd' ? '0.1' : '0.5';
      input.value = state.loops[index].pid.gains[key];
      input.addEventListener('change', () => {
        const parsed = parseFloat(input.value);
        if (!Number.isFinite(parsed)) return;
        state.loops[index].pid.setGains({ [key]: parsed });
        refreshGainsTable();
      });
      cell.appendChild(input);
      row.appendChild(cell);
    });

    for (const key of ['wn', 'zeta', 'overshoot']) {
      const cell = document.createElement('td');
      cell.className = 'computed';
      cell.dataset.metric = key;
      row.appendChild(cell);
    }

    tbody.appendChild(row);
  });
  refreshGainsTable();
}

/** Rewrite the numbers the table computes from the gains. */
function refreshGainsTable() {
  const rows = el.gainsTable.querySelectorAll('tbody tr');
  rows.forEach((row, index) => {
    const loop = state.loops[index];
    if (!loop) return;
    row.className = index === state.tuneJoint ? 'active' : '';
    row.querySelectorAll('input').forEach((input, position) => {
      const key = ['kp', 'ki', 'kd'][position];
      if (document.activeElement !== input) input.value = loop.pid.gains[key];
    });
    const estimate = estimateLoop(loop.pid.gains, loop.plant.params);
    const cells = row.querySelectorAll('td.computed');
    cells[0].textContent = fmt(estimate.wn, 1);
    cells[1].textContent = fmt(estimate.zeta, 2);
    cells[2].textContent = fmt(estimate.overshoot, 1) + ' %';
  });
}

function buildWorkspaceTable(samples = 6000) {
  const workspace = sampleWorkspace(state.robot, samples);
  state.workspace = workspace;
  el.wsOuter.textContent = lengthText(workspace.radiusMax);
  el.wsInner.textContent = lengthText(workspace.radiusMin);
  el.wsHeight.textContent = lengthText(workspace.zMin) + ' to ' + lengthText(workspace.zMax);
  el.wsSpan.textContent = lengthText(workspace.zMax - workspace.zMin);
  el.wsSamples.textContent = String(samples);
  el.scene.setWorkspace(el.workspaceToggle.checked ? workspace : null);
  return workspace;
}

function buildPresets() {
  el.presets.innerHTML = '';
  for (const preset of state.robot.presets) {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'chip';
    button.textContent = preset.name;
    button.addEventListener('click', () => {
      if (state.controlEnabled) setAllSetpoints(preset.q.slice());
      else animateTo(preset.q);
    });
    el.presets.appendChild(button);
  }
}

function buildDhTable() {
  const tbody = el.dhTable.querySelector('tbody');
  tbody.innerHTML = '';
  const headers = el.dhTable.querySelectorAll('thead th');
  if (headers.length >= 5) {
    headers[2].textContent = 'A (' + UNITS.length + ')';
    headers[3].textContent = 'ALPHA (' + UNITS.angle + ')';
    headers[4].textContent = 'D (' + UNITS.length + ')';
  }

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
      input.step = String(step);
      input.value = value;
      const commit = () => {
        const parsed = parseFloat(input.value);
        if (!Number.isFinite(parsed)) {
          input.value = value;
          return;
        }
        onChange(parsed);
        buildWorkspaceTable(state.workspaceSamples || 6000);
        update(true);
      };
      input.addEventListener('input', commit);
      input.addEventListener('change', commit);
      return input;
    };

    const cellA = document.createElement('td');
    cellA.appendChild(makeInput(
      fmt(lengthOut(joint.a), lengthDigits()),
      lengthStep(),
      (value) => { state.robot.dh[index].a = lengthIn(value); }
    ));
    row.appendChild(cellA);

    const cellAlpha = document.createElement('td');
    cellAlpha.appendChild(makeInput(
      fmt(angleOut(joint.alpha), angleDigits()),
      angleStep(),
      (value) => { state.robot.dh[index].alpha = angleIn(value); }
    ));
    row.appendChild(cellAlpha);

    const cellD = document.createElement('td');
    cellD.appendChild(makeInput(
      fmt(lengthOut(joint.d), lengthDigits()),
      lengthStep(),
      (value) => { state.robot.dh[index].d = lengthIn(value); }
    ));
    row.appendChild(cellD);

    tbody.appendChild(row);
  });
}

function setTargetInputs(position, rotation) {
  el.tx.value = fmt(lengthOut(position[0]), lengthDigits());
  el.ty.value = fmt(lengthOut(position[1]), lengthDigits());
  el.tz.value = fmt(lengthOut(position[2]), lengthDigits());
  if (rotation) {
    const euler = matrixToEulerZYX(rotation);
    el.tr.value = fmt(angleOut(euler[0]), angleDigits());
    el.tp.value = fmt(angleOut(euler[1]), angleDigits());
    el.tyaw.value = fmt(angleOut(euler[2]), angleDigits());
  }
}

function update(frame = false) {
  const fk = forwardKinematics(state.robot, state.q);
  el.scene.update(fk, state.robot);
  if (frame) el.scene.frameToPositions(fk.positions, state.robot);
  el.topView.draw(fk.positions, fk.ee.position, state.robot.reach);
  el.sideView.draw(fk.positions, fk.ee.position, state.robot.reach);

  const euler = matrixToEulerZYX(fk.ee.rotation);
  el.readPosition.textContent = 'x ' + fmt(lengthOut(fk.ee.position[0]), lengthDigits()) +
    '  y ' + fmt(lengthOut(fk.ee.position[1]), lengthDigits()) +
    '  z ' + fmt(lengthOut(fk.ee.position[2]), lengthDigits()) + ' ' + UNITS.length;
  el.readOrientation.textContent = 'roll ' + fmt(angleOut(euler[0]), angleDigits()) +
    '  pitch ' + fmt(angleOut(euler[1]), angleDigits()) +
    '  yaw ' + fmt(angleOut(euler[2]), angleDigits()) + (UNITS.angle === 'deg' ? ' deg' : ' rad');
  el.readSolver.textContent = state.lastSolver;

  document.querySelectorAll('.joint-value').forEach((node) => {
    const index = Number(node.dataset.joint);
    const value = state.q[index];
    const joint = state.robot.dh[index];
    const setpoint = state.loops[index] ? state.loops[index].setpoint : value;
    const gap = Math.abs(setpoint - value);
    const showSetpoint = state.controlEnabled && gap > (isPrismatic(joint) ? 0.004 : 0.004);
    node.textContent = jointText(joint, value) + (showSetpoint ? ' to ' + jointText(joint, setpoint) : '');
  });
  document.querySelectorAll('input[data-joint]').forEach((input) => {
    const index = Number(input.dataset.joint);
    const joint = state.robot.dh[index];
    const value = state.q[index];
    if (input.type === 'range') {
      input.value = isPrismatic(joint) ? lengthOut(value) : angleOut(value);
    } else if (document.activeElement !== input) {
      input.value = isPrismatic(joint)
        ? fmt(lengthOut(value), lengthDigits())
        : fmt(angleOut(value), angleDigits());
    }
  });

  el.scene.render();
  drawPlot();
}

function drawPlot() {
  const loop = state.loops[state.tuneJoint];
  if (!loop) return;
  const history = loop.history
    .filter((sample) => sample.t >= state.simTime - PLOT_WINDOW)
    .filter((sample) => Number.isFinite(sample.actual) && Number.isFinite(sample.setpoint));
  let bounds = null;
  const test = state.stepTest;
  if (test && test.joint === state.tuneJoint) {
    const low = Math.min(test.start, test.target);
    const high = Math.max(test.start, test.target);
    const margin = Math.max(0.02, (high - low) * 0.7);
    bounds = [low - margin, high + margin];
  }
  el.plot.draw(history, { emptyText: 'Enable the loop and run a step test.', bounds });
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
    state.loops.forEach((loop, index) => loop.reset(state.q[index]));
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

/* ------------------------------------------------------------------ control */

function enableControl(enabled) {
  state.controlEnabled = enabled;
  if (enabled) {
    syncLoopsToPose();
    el.controlResult.className = 'ik-result';
    el.controlResult.textContent = 'Loop running at 1 ms per step. The sliders now set the setpoint.';
  } else {
    // End stops: a joint cannot travel past its limits, and a loop that leaves the
  // rails is stopped rather than drawn running away.
  state.loops.forEach((loop, index) => {
    const joint = state.robot.dh[index];
    const value = loop.plant.position;
    if (!Number.isFinite(value)) {
      loop.reset(state.robot.home[index]);
      loop.setpoint = state.robot.home[index];
      return;
    }
    const clamped = Math.max(joint.min, Math.min(joint.max, value));
    if (clamped !== value) {
      loop.plant.position = clamped;
    }
  });

  state.q = state.loops.map((loop) => loop.plant.position);
    state.stepTest = null;
    el.controlResult.textContent = 'Loop stopped. The sliders set the joint angles directly again.';
  }
  state.lastSolver = enabled ? 'control' : 'manual';
  update();
}

function runStepTest() {
  if (!state.controlEnabled) {
    el.controlToggle.checked = true;
    enableControl(true);
  }
  const index = state.tuneJoint;
  const loop = state.loops[index];
  const joint = state.robot.dh[index];
  const start = loop.plant.position;
  const step = isPrismatic(joint) ? PRISMATIC_STEP : STEP_SIZE;
  const margin = (joint.max - joint.min) * 0.02;
  const low = joint.min + margin;
  const high = joint.max - margin;
  let target = start + step;
  if (target > high) target = start - step;
  target = Math.max(low, Math.min(high, target));
  loop.reset(start);
  loop.setpoint = target;
  loop.clearHistory();
  state.stepTest = { joint: index, start, target, from: state.simTime, reported: false };
  el.metrics.textContent = 'Measuring...';
  el.controlResult.className = 'ik-result';
  el.controlResult.textContent = 'Step of ' + (isPrismatic(joint) ? lengthText(step) : angleText(step)) +
    ' on J' + (index + 1) + '. Watching the loop.';
}

function reportStepMetrics() {
  const test = state.stepTest;
  if (!test || test.reported) return;
  const loop = state.loops[test.joint];
  const trace = loop.history.filter((sample) => sample.t >= test.from);
  if (trace.length < 20) return;
  const metrics = stepMetrics(trace, test.start, test.target);
  if (!metrics) return;
  test.reported = true;
  const parts = [];
  parts.push('rise ' + (metrics.riseTime === null ? 'n/a' : fmt(metrics.riseTime, 2) + ' s'));
  parts.push('overshoot ' + fmt(metrics.overshoot, 1) + ' %');
  parts.push('settling ' + (metrics.settlingTime === null ? 'n/a' : fmt(metrics.settlingTime, 2) + ' s'));
  parts.push('steady-state error ' + fmt(metrics.steadyStateError * RAD, 2) + ' deg');
  el.metrics.textContent = 'J' + (test.joint + 1) + ': ' + parts.join(', ') + '.';
}

function simulationTick() {
  const now = performance.now();
  if (!state.lastTick) state.lastTick = now;
  let elapsed = (now - state.lastTick) / 1000;
  state.lastTick = now;
  if (!state.controlEnabled) return;
  elapsed = Math.min(0.05, Math.max(0, elapsed));
  if (elapsed <= 0) return;

  let steps = Math.round(elapsed / SIM_STEP);
  if (steps < 1) return;
  steps = Math.min(steps, 50);

  for (let s = 0; s < steps; s++) {
    for (const loop of state.loops) loop.step(SIM_STEP);
    state.simTime += SIM_STEP;
    if ((s + 1) % RECORD_EVERY === 0) {
      for (const loop of state.loops) loop.record(state.simTime);
    }
  }

  // End stops: a joint cannot travel past its limits, and a loop that leaves the
  // rails is stopped rather than drawn running away.
  state.loops.forEach((loop, index) => {
    const joint = state.robot.dh[index];
    const value = loop.plant.position;
    if (!Number.isFinite(value)) {
      loop.reset(state.robot.home[index]);
      loop.setpoint = state.robot.home[index];
      return;
    }
    const clamped = Math.max(joint.min, Math.min(joint.max, value));
    if (clamped !== value) {
      loop.plant.position = clamped;
    }
  });

  state.q = state.loops.map((loop) => loop.plant.position);
  state.lastSolver = 'control';
  update();
  if (state.stepTest && state.simTime - state.stepTest.from > 2.6) reportStepMetrics();
}



/* ------------------------------------------------------------ camera controls */

function syncCameraControls(orbit) {
  if (!el.camAzimuth) return;
  const azimuth = ((orbit.theta * RAD) % 360 + 360) % 360;
  const elevation = 90 - orbit.phi * RAD;
  el.camAzimuth.value = String(Math.round(azimuth));
  el.camAzimuthOut.textContent = Math.round(azimuth) + ' deg';
  el.camElevation.value = String(Math.round(elevation));
  el.camElevationOut.textContent = Math.round(elevation) + ' deg';
  el.camZoom.value = String(Math.round(orbit.radius * 100));
  el.camZoomOut.textContent = fmt(orbit.radius, 2) + ' m';
}

function applyCameraControls() {
  const azimuth = parseFloat(el.camAzimuth.value);
  const elevation = parseFloat(el.camElevation.value);
  const zoom = parseFloat(el.camZoom.value) / 100;
  el.scene.orbit.theta = azimuth * DEG;
  el.scene.orbit.phi = Math.max(0.05, Math.min(Math.PI / 2 - 0.02, (90 - elevation) * DEG));
  el.scene.orbit.radius = Math.max(0.35, Math.min(14, zoom));
  el.scene.updateCamera();
  el.scene.render();
  syncCameraControls(el.scene.orbit);
}

function setupCameraControls() {
  el.camAzimuth = $('camAzimuth');
  el.camElevation = $('camElevation');
  el.camZoom = $('camZoom');
  el.camAzimuthOut = $('camAzimuthOut');
  el.camElevationOut = $('camElevationOut');
  el.camZoomOut = $('camZoomOut');

  [el.camAzimuth, el.camElevation, el.camZoom].forEach((input) => {
    if (!input) return;
    input.addEventListener('input', applyCameraControls);
  });

  el.scene.onCamera = syncCameraControls;
  syncCameraControls(el.scene.orbit);

  // Arrow keys orbit and + / - zoom, so the view is usable without any pointer.
  window.addEventListener('keydown', (event) => {
    const tag = event.target && event.target.tagName;
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
    const orbit = el.scene.orbit;
    let handled = true;
    if (event.key === 'ArrowLeft') orbit.theta -= 0.08;
    else if (event.key === 'ArrowRight') orbit.theta += 0.08;
    else if (event.key === 'ArrowUp') orbit.phi = Math.max(0.05, orbit.phi - 0.06);
    else if (event.key === 'ArrowDown') orbit.phi = Math.min(Math.PI / 2 - 0.02, orbit.phi + 0.06);
    else if (event.key === '+' || event.key === '=') orbit.radius = Math.max(0.35, orbit.radius * 0.9);
    else if (event.key === '-' || event.key === '_') orbit.radius = Math.min(14, orbit.radius * 1.1);
    else handled = false;
    if (!handled) return;
    event.preventDefault();
    el.scene.updateCamera();
    el.scene.render();
    syncCameraControls(orbit);
  });
}

/* ------------------------------------------------------------ direct manipulation */

let toolDragActive = false;

function clampToWorkspace(point) {
  const workspace = state.workspace;
  if (!workspace) return point;
  const maxRadius = workspace.radiusMax * 0.98;
  const minRadius = Math.max(0, workspace.radiusMin);
  const radius = Math.hypot(point[0], point[1]);
  let scale = 1;
  if (radius > maxRadius && radius > 1e-6) scale = maxRadius / radius;
  else if (radius < minRadius && radius > 1e-6) scale = minRadius / radius;
  const z = Math.min(workspace.zMax, Math.max(workspace.zMin, point[2]));
  return [point[0] * scale, point[1] * scale, z];
}

/** Move the tool to a point in robot space while the gripper is dragged. */
function dragToolTo(point) {
  const clamped = clampToWorkspace(point);
  const result = solveIK(state.robot, { position: clamped, rotation: null }, { seed: state.q });
  if (!result.ok) return;
  if (state.controlEnabled) {
    setAllSetpoints(result.q);
  } else {
    state.q = result.q.slice();
  }
  setTargetInputs(clamped, null);
  state.lastSolver = 'dragged';
  update();
}

function setupSceneDrag() {
  el.scene.dragHooks = {
    down(event) {
      if (event.pointerType === 'mouse' && event.button !== 0) return false;
      if (!el.scene.pickTool(event.clientX, event.clientY)) return false;
      toolDragActive = true;
      el.scene.beginToolDrag();
      el.scene.canvas.style.cursor = 'grabbing';
      return true;
    },
    move(event) {
      if (!toolDragActive) return false;
      const point = el.scene.toolDragRobotPoint(event.clientX, event.clientY);
      if (point) dragToolTo(point);
      return true;
    },
    up() {
      if (!toolDragActive) return false;
      toolDragActive = false;
      el.scene.canvas.style.cursor = '';
      return true;
    }
  };

  // A grabbing cursor over the gripper makes the interaction findable.
  el.scene.hoverHook = (event) => {
    const canvas = el.scene.canvas;
    if (toolDragActive) {
      canvas.style.cursor = 'grabbing';
      return;
    }
    if (event && el.scene.pickTool(event.clientX, event.clientY)) canvas.style.cursor = 'grab';
    else canvas.style.cursor = '';
  };
}


/* ------------------------------------------------------------- tuning, units */

/** Gains from the plant itself: wn 20 rad/s, critical damping, Ki a fifth of Kp. */
function autoTuneGains(loop) {
  const plant = loop.plant.params || loop.plant;
  const wn = 20;
  const zeta = 1;
  const kp = plant.inertia * wn * wn;
  const kd = Math.max(0, 2 * zeta * wn * plant.inertia - plant.damping);
  const ki = kp / 5;
  return {
    kp: Math.round(kp * 10) / 10,
    ki: Math.round(ki * 10) / 10,
    kd: Math.round(kd * 100) / 100
  };
}

function autoTuneSelected(all) {
  const targets = all ? state.loops : [state.loops[state.tuneJoint]];
  targets.forEach((loop) => loop.pid.setGains(autoTuneGains(loop)));
  refreshGainsTable();
  drawPlot();
  const gains = state.loops[state.tuneJoint].pid.gains;
  el.controlResult.className = 'ik-result';
  el.controlResult.textContent = all
    ? 'Auto-tuned every joint to Kp ' + gains.kp + ', Ki ' + gains.ki + ', Kd ' + gains.kd + '.'
    : 'Auto-tuned J' + (state.tuneJoint + 1) + ' to Kp ' + gains.kp + ', Ki ' + gains.ki + ', Kd ' + gains.kd + '.';
}

function refreshUnits() {
  buildDhTable();
  buildJointControls();
  buildGainsTable();
  buildWorkspaceTable(state.workspaceSamples || 6000);
  setTargetInputs(state.robot.target, null);
  update(true);
}

function buildCustomArm() {
  const order = el.customOrder.value;
  const read = (input, fallback) => {
    const parsed = parseFloat(input.value);
    return Number.isFinite(parsed) ? parsed : fallback;
  };
  const robot = buildCustomScara({
    order,
    a1: lengthIn(read(el.customA1, 0.5)),
    a2: lengthIn(read(el.customA2, 0.4)),
    a3: lengthIn(read(el.customA3, 0.25)),
    slideMin: lengthIn(read(el.customSlideMin, -0.35)),
    slideMax: lengthIn(read(el.customSlideMax, 0.35))
  });
  const existing = ROBOTS.findIndex((item) => item.id === 'custom');
  if (existing >= 0) ROBOTS[existing] = robot;
  else ROBOTS.push(robot);
  selectRobot('custom');
  el.customResult.className = 'ik-result';
  el.customResult.textContent = 'Built ' + order + '. Running the step test on J1.';
  runStepTest();
}

function setupCustomArm() {
  el.customOrder = $('customOrder');
  el.customA1 = $('customA1');
  el.customA2 = $('customA2');
  el.customA3 = $('customA3');
  el.customSlideMin = $('customSlideMin');
  el.customSlideMax = $('customSlideMax');
  el.customResult = $('customResult');
  const build = $('buildCustom');
  if (build) build.addEventListener('click', buildCustomArm);
}

/* ---------------------------------------------------------------- kinematics */

function readTarget() {
  const target = {
    position: [lengthIn(parseFloat(el.tx.value) || 0), lengthIn(parseFloat(el.ty.value) || 0), lengthIn(parseFloat(el.tz.value) || 0)]
  };
  if (state.robot.orientation && el.matchOrientation.checked) {
    target.rotation = eulerZYXToMatrix(
      angleIn(parseFloat(el.tr.value) || 0),
      angleIn(parseFloat(el.tp.value) || 0),
      angleIn(parseFloat(el.tyaw.value) || 0)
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

  if (state.controlEnabled) {
    setAllSetpoints(result.q);
  } else {
    animateTo(result.q);
  }

  state.lastSolver = result.solver + (result.outOfLimits ? ', outside limits' : '');
  el.ikResult.className = 'ik-result' + (result.outOfLimits ? ' warn' : '');
  const parts = [];
  parts.push(result.solver === 'analytic' ? 'Solved with the closed form.' : 'Solved numerically.');
  parts.push('Position error ' + fmt(positionError, 4) + ' m');
  if (target.rotation) parts.push('orientation error ' + fmt(orientationError * RAD, 2) + ' deg');
  if (result.alternatives > 1) parts.push(result.alternatives + ' solutions found, the nearest to the current pose was applied');
  if (result.outOfLimits) parts.push('this solution needs a joint outside its limits');
  if (state.controlEnabled) parts.push('the joints are moving to it through their loops');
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
  el.controlToggle = $('controlToggle');
  el.tuneJoint = $('tuneJoint');
  el.gainsTable = $('gainsTable');
  el.workspaceToggle = $('workspaceToggle');
  el.loadTorque = $('loadTorque');
  el.loadOut = $('loadOut');
  el.wsOuter = $('wsOuter');
  el.wsInner = $('wsInner');
  el.wsHeight = $('wsHeight');
  el.wsSpan = $('wsSpan');
  el.wsSamples = $('wsSamples');
  el.controlResult = $('controlResult');
  el.metrics = $('metrics');

  el.scene = new RobotView($('scene'));
  el.inputMeter = $('inputMeter');
  setupSceneDrag();
  setupCameraControls();
  el.scene.onInput = (counts, gesture, mode, drag) => {
    if (!el.inputMeter) return;
    const state = drag
      ? 'drag ' + (drag.active ? 'ON' : 'off') + '  down-on ' + drag.downTarget +
        '  dx ' + Math.round(drag.dx) + '  dy ' + Math.round(drag.dy)
      : 'drag off';
    el.inputMeter.textContent = 'input ' + mode + '  |  ' + state + '  |  ' + gesture +
      '  |  ptr ' + counts.pointer + '  mouse ' + counts.mouse + '  move ' + counts.move +
      '  wheel ' + counts.wheel + '  |  ' + (navigator.userAgent || 'no user agent');
  };
  if (el.inputMeter) {
    el.inputMeter.textContent = 'input ' + el.scene.inputMode() +
      '  |  drag off  down-on -  dx 0  dy 0  |  waiting' +
      '  |  ptr 0  mouse 0  move 0  wheel 0  |  ' + (navigator.userAgent || 'no user agent');
  }
  el.topView = new PlanarView($('topView'), 'top');
  el.sideView = new PlanarView($('sideView'), 'side');
  el.plot = new StepPlot($('plot'));

  $('solveBtn').addEventListener('click', solveFromInputs);
  $('fromPoseBtn').addEventListener('click', useCurrentPoseAsTarget);
  $('resetJoints').addEventListener('click', () => {
    if (state.controlEnabled) setAllSetpoints(state.robot.home.slice());
    else animateTo(state.robot.home);
  });
  $('resetViewBtn').addEventListener('click', () => {
    const fk = forwardKinematics(state.robot, state.q);
    el.scene.resetView(fk, state.robot);
    el.scene.render();
  });
  $('resetDh').addEventListener('click', () => {
    const fresh = cloneRobot(getRobot(state.robot.id));
    state.robot.dh = fresh.dh;
    state.q = state.q.map((value, i) => Math.max(state.robot.dh[i].min, Math.min(state.robot.dh[i].max, value)));
    buildDhTable();
    buildJointControls();
    el.scene.setRobot(state.robot);
    buildWorkspaceTable();
    syncLoopsToPose();
    update(true);
  });

  el.trailToggle.addEventListener('change', () => {
    el.scene.setTrailEnabled(el.trailToggle.checked);
    if (!el.trailToggle.checked) {
      el.topView.resetTrail();
      el.sideView.resetTrail();
    }
  });

  el.controlToggle.addEventListener('change', () => enableControl(el.controlToggle.checked));
  el.tuneJoint.addEventListener('change', () => {
    state.tuneJoint = Number(el.tuneJoint.value) || 0;
    refreshGainsTable();
    drawPlot();
  });
  $('applyAllGains').addEventListener('click', () => {
    const gains = state.loops[state.tuneJoint].pid.gains;
    state.loops.forEach((loop) => loop.pid.setGains({ kp: gains.kp, ki: gains.ki, kd: gains.kd }));
    refreshGainsTable();
    el.controlResult.className = 'ik-result';
    el.controlResult.textContent = 'Kp ' + gains.kp + ', Ki ' + gains.ki + ', Kd ' + gains.kd + ' copied to every joint.';
  });

  el.loadTorque.addEventListener('input', () => {
    const load = parseFloat(el.loadTorque.value) || 0;
    el.loadOut.textContent = fmt(load, 2);
    state.loops.forEach((loop) => { loop.plant.params.load = load; });
  });

  el.workspaceToggle.addEventListener('change', () => {
    el.scene.setWorkspace(el.workspaceToggle.checked ? state.workspace : null);
    const fk = forwardKinematics(state.robot, state.q);
    el.scene.fit(fk, state.robot);
    el.scene.render();
  });

  $('zoomInBtn').addEventListener('click', () => { el.scene.zoomBy(0.82); el.scene.render(); });
  $('zoomOutBtn').addEventListener('click', () => { el.scene.zoomBy(1.22); el.scene.render(); });
  $('fitBtn').addEventListener('click', () => {
    const fk = forwardKinematics(state.robot, state.q);
    el.scene.fit(fk, state.robot);
    el.scene.render();
  });
  $('scene').addEventListener('dblclick', () => {
    const fk = forwardKinematics(state.robot, state.q);
    el.scene.fit(fk, state.robot);
    el.scene.render();
  });
  $('stepTestBtn').addEventListener('click', runStepTest);
  $('autoTuneBtn').addEventListener('click', () => autoTuneSelected(false));
  $('autoTuneAllBtn').addEventListener('click', () => autoTuneSelected(true));
  $('findWorkspace').addEventListener('click', () => {
    el.wsSamples.textContent = 'sampling';
    setTimeout(() => {
      state.workspaceSamples = 40000;
      buildWorkspaceTable(40000);
      el.controlResult.className = 'ik-result';
      el.controlResult.textContent = 'Workspace sampled with 40000 poses: outer radius ' +
        lengthText(state.workspace.radiusMax) + ', height ' + lengthText(state.workspace.zMin) +
        ' to ' + lengthText(state.workspace.zMax) + '.';
    }, 20);
  });
  ['unitLength', 'unitAngle'].forEach((id) => {
    const select = $(id);
    if (!select) return;
    select.value = id === 'unitLength' ? UNITS.length : UNITS.angle;
    select.addEventListener('change', () => {
      if (id === 'unitLength') UNITS.length = select.value;
      else UNITS.angle = select.value;
      refreshUnits();
      el.controlResult.className = 'ik-result';
      el.controlResult.textContent = 'Units: lengths in ' + UNITS.length + ', angles in ' + UNITS.angle + '.';
    });
  });
  setupCustomArm();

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

  const params = new URLSearchParams(window.location.search);
  const requested = params.get('robot');
  const start = ROBOTS.some((robot) => robot.id === requested) ? requested : ROBOTS[0].id;
  selectRobot(start);

  // Small handle for debugging and for scripted checks in a headless browser.
  window.__studio = { state, scene: el.scene, version: BUILD };

  setInterval(simulationTick, 16);
}

document.addEventListener('DOMContentLoaded', init);
