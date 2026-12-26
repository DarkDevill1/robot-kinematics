/*
 * Control loop tests: PID behaviour on the joint plant, plus the response
 * metrics. No dependencies.
 * Run: node test/control.test.js
 */
import {
  JointLoop,
  JointPlant,
  PID,
  simulateStep,
  stepMetrics,
  quantize,
  DEFAULT_GAINS,
  DEFAULT_PLANT
} from '../assets/control.js';

let failures = 0;
let checks = 0;

function check(name, condition, detail = '') {
  checks++;
  if (!condition) {
    failures++;
    console.error('FAIL ' + name + (detail ? '\n  ' + detail : ''));
  }
}

const DEG = 180 / Math.PI;

// --- plant ----------------------------------------------------------------
const plant = new JointPlant();
plant.reset(0);
const encoderStep = DEFAULT_PLANT.encoder;
check('encoder quantises to counts', Math.abs(plant.measure() / encoderStep - Math.round(plant.measure() / encoderStep)) < 1e-9);
check('quantize rounds to the nearest count', quantize(0.00123, 0.001) === 0.001, String(quantize(0.00123, 0.001)));

const freePlant = new JointPlant({ load: 0, friction: 0, damping: 0.1 });
freePlant.reset(0);
for (let i = 0; i < 100; i++) freePlant.step(1, 0.001);
check('a constant command accelerates the joint', freePlant.position > 0, String(freePlant.position));
check('the torque limit caps the drive', Math.abs(freePlant.torque) <= DEFAULT_PLANT.torqueLimit + 1e-9, String(freePlant.torque));

const clampedPlant = new JointPlant();
clampedPlant.reset(0);
clampedPlant.step(5, 0.001);
check('commands above one are clamped', Math.abs(clampedPlant.torque) <= DEFAULT_PLANT.torqueLimit + 1e-9);

// --- pid ------------------------------------------------------------------
const pid = new PID({ kp: 10, ki: 2, kd: 0.5 });
const command = pid.update(1, 0, 0.001);
check('pid output stays within the command range', command <= 1 && command >= -1, String(command));

const winding = new PID({ kp: 1, ki: 500, kd: 0, integralLimit: 0.2 });
for (let i = 0; i < 500; i++) winding.update(3, 0, 0.001);
check('the integrator is clamped', Math.abs(winding.integral) <= 0.2 + 1e-12, String(winding.integral));

const quiet = new PID({ kp: 10, ki: 50, kd: 0 });
for (let i = 0; i < 200; i++) quiet.update(0.0005, 0, 0.001);
check('an error inside the deadband does not wind the integrator', quiet.integral === 0, String(quiet.integral));

// --- step response --------------------------------------------------------
const response = simulateStep({ duration: 4 });
const metrics = response.metrics;
check('default loop has a sensible rise time', metrics.riseTime > 0.08 && metrics.riseTime < 0.5, String(metrics.riseTime));
check('default loop settles quickly', metrics.settlingTime < 0.9, String(metrics.settlingTime));
check('default loop barely overshoots', metrics.overshoot < 8, String(metrics.overshoot));
check('default loop holds the setpoint', metrics.steadyStateError * DEG < 0.15, String(metrics.steadyStateError * DEG));

const noIntegral = simulateStep({ duration: 4, gains: { ki: 0 } });
check(
  'without integral action the load leaves a steady-state error',
  noIntegral.metrics.steadyStateError > response.metrics.steadyStateError * 1.8,
  'with I ' + (response.metrics.steadyStateError * DEG).toFixed(3) + ' deg, without ' + (noIntegral.metrics.steadyStateError * DEG).toFixed(3) + ' deg'
);

const noDerivative = simulateStep({ duration: 4, gains: { kd: 0 } });
check(
  'without derivative action the step overshoots much more',
  noDerivative.metrics.overshoot > response.metrics.overshoot * 3,
  'with D ' + response.metrics.overshoot.toFixed(1) + ' %, without ' + noDerivative.metrics.overshoot.toFixed(1) + ' %'
);

const repeat = simulateStep({ duration: 4 });
check(
  'the simulation is deterministic',
  JSON.stringify(repeat.metrics) === JSON.stringify(metrics)
);

// A stiffer controller should reach the target sooner than a soft one.
const soft = simulateStep({ duration: 4, gains: { kp: 8, ki: 2, kd: 0.4 } });
check('a stiffer loop rises faster', metrics.riseTime < soft.metrics.riseTime, metrics.riseTime + ' vs ' + soft.metrics.riseTime);

// --- metrics on a synthetic trace ----------------------------------------
const synthetic = [];
for (let i = 0; i <= 100; i++) {
  const t = i * 0.01;
  // First order response, no overshoot, 63 percent at 0.1 s.
  synthetic.push({ t, setpoint: 1, actual: 1 - Math.exp(-t / 0.1) });
}
const syntheticMetrics = stepMetrics(synthetic, 0, 1);
check('rise time of a first order response is near 0.22 s', Math.abs(syntheticMetrics.riseTime - 0.22) < 0.02, String(syntheticMetrics.riseTime));
check('no overshoot on a monotonic response', syntheticMetrics.overshoot < 0.5, String(syntheticMetrics.overshoot));
check('steady-state error is near zero', syntheticMetrics.steadyStateError < 0.01, String(syntheticMetrics.steadyStateError));

// A second order response with damping ratio 0.4 overshoots by about 25 percent.
const overshooting = [];
const zeta = 0.4;
const omega = 12;
const omegaD = omega * Math.sqrt(1 - zeta * zeta);
for (let i = 0; i <= 400; i++) {
  const t = i * 0.005;
  const value = 1 - Math.exp(-zeta * omega * t) * (Math.cos(omegaD * t) + ((zeta * omega) / omegaD) * Math.sin(omegaD * t));
  overshooting.push({ t, setpoint: 1, actual: value });
}
const overshootMetrics = stepMetrics(overshooting, 0, 1);
check('overshoot is measured', overshootMetrics.overshoot > 20 && overshootMetrics.overshoot < 32, String(overshootMetrics.overshoot));
check('settling time is measured', overshootMetrics.settlingTime > 0, String(overshootMetrics.settlingTime));

// --- loop bookkeeping -----------------------------------------------------
const loop = new JointLoop();
loop.reset(0);
loop.setpoint = Math.PI / 6;
for (let i = 0; i < 500; i++) {
  loop.step(0.001);
  if (i % 5 === 0) loop.record(i * 0.001);
}
check('the loop records a trace', loop.history.length > 50, String(loop.history.length));
check('the trace time increases', loop.history[1].t > loop.history[0].t);
check('the joint moves toward the setpoint', loop.plant.position > 0.2, String(loop.plant.position));

const trimmed = new JointLoop();
trimmed.historyLimit = 10;
for (let i = 0; i < 30; i++) trimmed.record(i * 0.01);
check('the trace is trimmed to its limit', trimmed.history.length === 10, String(trimmed.history.length));

if (failures) {
  console.error('\n' + failures + ' of ' + checks + ' checks failed');
  process.exit(1);
}
console.log('all ' + checks + ' checks passed');
