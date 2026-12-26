/*
 * Step response plot: setpoint against measured angle, with the settling band
 * shaded and the metrics drawn on the canvas.
 */

const COLORS = {
  bg: '#080c11',
  grid: '#16212b',
  gridStrong: '#22303d',
  band: 'rgba(126, 231, 135, 0.10)',
  bandEdge: 'rgba(126, 231, 135, 0.35)',
  setpoint: '#f0b45a',
  actual: '#4cc2ff',
  text: '#8593a3',
  axis: '#33475b'
};

export class StepPlot {
  constructor(canvas) {
    this.canvas = canvas;
  }

  draw(history, options = {}) {
    const canvas = this.canvas;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    const width = Math.max(1, Math.floor(rect.width));
    const height = Math.max(1, Math.floor(rect.height));
    if (canvas.width !== width * dpr || canvas.height !== height * dpr) {
      canvas.width = width * dpr;
      canvas.height = height * dpr;
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = COLORS.bg;
    ctx.fillRect(0, 0, width, height);

    const padding = { left: 44, right: 12, top: 12, bottom: 22 };
    const plotWidth = width - padding.left - padding.right;
    const plotHeight = height - padding.top - padding.bottom;

    if (!history || history.length < 2) {
      ctx.fillStyle = COLORS.text;
      ctx.font = '12px "Segoe UI", system-ui, sans-serif';
      ctx.fillText(options.emptyText || 'No trace yet', padding.left, padding.top + 16);
      return;
    }

    const firstTime = history[0].t;
    const lastTime = history[history.length - 1].t;
    const span = Math.max(0.4, lastTime - firstTime);

    let low = Infinity;
    let high = -Infinity;
    for (const sample of history) {
      if (!Number.isFinite(sample.actual) || !Number.isFinite(sample.setpoint)) continue;
      low = Math.min(low, sample.actual, sample.setpoint);
      high = Math.max(high, sample.actual, sample.setpoint);
    }
    if (!Number.isFinite(low) || !Number.isFinite(high)) {
      low = 0;
      high = 1;
    }
    // A fixed window around the step keeps a runaway trace from stretching the
    // axis until the useful part is a flat line.
    if (Array.isArray(options.bounds) && options.bounds.length === 2) {
      low = Math.min(low, options.bounds[0]);
      high = Math.max(high, options.bounds[1]);
    }
    const range = Math.max(1e-3, high - low);
    low -= range * 0.15;
    high += range * 0.15;

    const toX = (time) => padding.left + ((time - firstTime) / span) * plotWidth;
    const toY = (value) => padding.top + (1 - (value - low) / (high - low)) * plotHeight;

    // grid
    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = padding.top + (i / 4) * plotHeight;
      ctx.beginPath();
      ctx.moveTo(padding.left, y);
      ctx.lineTo(padding.left + plotWidth, y);
      ctx.stroke();
    }
    for (let i = 0; i <= 4; i++) {
      const x = padding.left + (i / 4) * plotWidth;
      ctx.beginPath();
      ctx.moveTo(x, padding.top);
      ctx.lineTo(x, padding.top + plotHeight);
      ctx.stroke();
    }

    // settling band around the final setpoint
    const target = history[history.length - 1].setpoint;
    const band = Math.max(1e-4, Math.abs(target - history[0].actual) * 0.02);
    ctx.fillStyle = COLORS.band;
    ctx.fillRect(padding.left, toY(target + band), plotWidth, Math.max(1, toY(target - band) - toY(target + band)));
    ctx.strokeStyle = COLORS.bandEdge;
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(padding.left, toY(target));
    ctx.lineTo(padding.left + plotWidth, toY(target));
    ctx.stroke();
    ctx.setLineDash([]);

    // setpoint (step)
    ctx.strokeStyle = COLORS.setpoint;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    history.forEach((sample, index) => {
      const x = toX(sample.t);
      const y = toY(sample.setpoint);
      if (index === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // measured angle
    ctx.strokeStyle = COLORS.actual;
    ctx.lineWidth = 2;
    ctx.beginPath();
    history.forEach((sample, index) => {
      const x = toX(sample.t);
      const y = toY(sample.actual);
      if (index === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // labels
    ctx.fillStyle = COLORS.text;
    ctx.font = '11px "Segoe UI", system-ui, sans-serif';
    const topLabel = (high * 180) / Math.PI;
    const bottomLabel = (low * 180) / Math.PI;
    ctx.fillText(topLabel.toFixed(1) + ' deg', 4, padding.top + 4);
    ctx.fillText(bottomLabel.toFixed(1) + ' deg', 4, padding.top + plotHeight);
    ctx.fillText(span.toFixed(1) + ' s', padding.left + plotWidth - 34, height - 6);
    ctx.fillText('0 s', padding.left, height - 6);

    if (options.marker) {
      const x = toX(options.marker.t);
      ctx.strokeStyle = COLORS.axis;
      ctx.beginPath();
      ctx.moveTo(x, padding.top);
      ctx.lineTo(x, padding.top + plotHeight);
      ctx.stroke();
    }
  }
}
