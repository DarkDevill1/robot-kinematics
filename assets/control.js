/*
 * Joint control: a PID position loop on a simple but honest joint model.
 *
 * The plant has inertia, viscous damping, Coulomb friction, a constant load,
 * a torque limit, and an encoder with finite resolution. The controller has a
 * deadband, an integral clamp and conditional anti-windup, so it behaves like
 * a real position loop rather than a perfect servo.
 */

const clamp = (value, low, high) => Math.max(low, Math.min(high, value));

export const DEFAULT_PLANT = {
  inertia: 0.05,       // kg m^2
  damping: 0.35,       // N m s/rad
  friction: 0.06,      // N m, Coulomb
  load: 0.12,          // N m, constant disturbance (gravity-like bias)
  torqueLimit: 1.2,    // N m
  encoder: (2 * Math.PI) / 4096  // rad per count, a 12-bit encoder
};

export const DEFAULT_GAINS = {
  kp: 30,
  ki: 6,
  kd: 1.5,
  deadband: 0.0015,     // rad, about 0.09 degrees
  integralLimit: 0.6    // rad s, the integrator cannot run away
};

export function quantize(value, step) {
  return Math.round(value / step) * step;
}

export class JointPlant {
  constructor(params = {}) {
    this.params = { ...DEFAULT_PLANT, ...params };
    this.reset(0);
  }

  reset(position = 0) {
    this.position = position;
    this.velocity = 0;
    this.torque = 0;
  }

  /** Advance the plant by dt with a normalised command in [-1, 1]. */
  step(command, dt) {
    const p = this.params;
    const saturated = clamp(command, -1, 1);
    const drive = saturated * p.torqueLimit;
    const friction = p.friction * Math.tanh(this.velocity * 40);
    const acceleration = (drive - p.load - p.damping * this.velocity - friction) / p.inertia;
    this.velocity += acceleration * dt;
    this.position += this.velocity * dt;
    this.torque = drive - p.load - friction;
    return this.position;
  }

  /** What the encoder reports: the true angle rounded to a count. */
  measure() {
    return quantize(this.position, this.params.encoder);
  }
}

export class PID {
  constructor(gains = {}) {
    this.setGains(gains);
    this.reset();
  }

  setGains(gains = {}) {
    this.gains = { ...DEFAULT_GAINS, ...(this.gains || {}), ...gains };
    return this.gains;
  }

  reset() {
    this.integral = 0;
    this.lastMeasurement = null;
    this.lastError = 0;
    this.saturated = false;
  }

  update(setpoint, measurement, dt) {
    const g = this.gains;
    const error = setpoint - measurement;
    const inDeadband = Math.abs(error) < g.deadband;

    // Integrate only when the error is worth acting on and the output is not
    // already stuck at a limit (conditional anti-windup).
    if (!inDeadband && !this.saturated) this.integral += error * dt;
    this.integral = clamp(this.integral, -g.integralLimit, g.integralLimit);

    const derivative = this.lastMeasurement === null ? 0 : -(measurement - this.lastMeasurement) / dt;
    this.lastMeasurement = measurement;

    const raw = g.kp * error + g.ki * this.integral + g.kd * derivative;
    const command = clamp(raw, -1, 1);
    this.saturated = Math.abs(raw) > 1 && Math.sign(raw) === Math.sign(error);
    this.lastError = error;
    return command;
  }
}

/** One joint: plant, controller, and the trace used by the plot. */
export class JointLoop {
  constructor(params = {}, gains = {}) {
    this.plant = new JointPlant(params);
    this.pid = new PID(gains);
    this.setpoint = 0;
    this.history = [];
    this.historyLimit = 1400;
  }

  reset(position) {
    this.plant.reset(position);
    this.pid.reset();
    this.setpoint = position;
    this.history = [];
  }

  step(dt) {
    const measurement = this.plant.measure();
    const command = this.pid.update(this.setpoint, measurement, dt);
    this.plant.step(command, dt);
    return command;
  }

  record(time) {
    this.history.push({ t: time, setpoint: this.setpoint, actual: this.plant.position });
    if (this.history.length > this.historyLimit) this.history.shift();
  }

  clearHistory() {
    this.history = [];
  }
}

/**
 * Metrics of a step response: rise time, overshoot, settling time and the
 * steady-state error, all measured from the recorded trace.
 */
export function stepMetrics(trace, startValue, targetValue) {
  if (!trace.length) return null;
  const span = targetValue - startValue;
  const direction = Math.sign(span) || 1;
  const band = Math.max(1e-4, Math.abs(span) * 0.02);

  let t10 = null;
  let t90 = null;
  let peak = startValue;
  for (const sample of trace) {
    const progress = (sample.actual - startValue) / (span || 1);
    if (t10 === null && progress >= 0.1) t10 = sample.t;
    if (t90 === null && progress >= 0.9) t90 = sample.t;
    if ((sample.actual - peak) * direction > 0) peak = sample.actual;
  }

  let settleIndex = trace.length - 1;
  for (let i = trace.length - 1; i >= 0; i--) {
    if (Math.abs(trace[i].actual - targetValue) > band) {
      settleIndex = Math.min(trace.length - 1, i + 1);
      break;
    }
    settleIndex = i;
  }

  const tail = trace.slice(Math.floor(trace.length * 0.9));
  const tailMean = tail.reduce((sum, sample) => sum + sample.actual, 0) / (tail.length || 1);

  return {
    riseTime: t10 !== null && t90 !== null ? t90 - t10 : null,
    overshoot: span === 0 ? 0 : Math.max(0, ((peak - targetValue) * direction) / Math.abs(span)) * 100,
    settlingTime: trace[settleIndex] ? trace[settleIndex].t : null,
    steadyStateError: Math.abs(targetValue - tailMean),
    peak
  };
}

/**
 * Run a step test on one joint configuration and return the trace and metrics.
 * Deterministic: the same arguments always produce the same numbers.
 */
export function simulateStep(options = {}) {
  const {
    start = 0,
    target = Math.PI / 6,
    gains = {},
    plant = {},
    duration = 2.5,
    dt = 0.001
  } = options;

  const loop = new JointLoop(plant, gains);
  loop.plant.reset(start);
  loop.setpoint = target;

  const trace = [];
  const steps = Math.round(duration / dt);
  for (let i = 0; i < steps; i++) {
    loop.step(dt);
    const time = (i + 1) * dt;
    if (i % 5 === 0) trace.push({ t: time, actual: loop.plant.position, setpoint: target });
  }

  return { trace, metrics: stepMetrics(trace, start, target), loop };
}
