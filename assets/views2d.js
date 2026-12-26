/*
 * Flat projections of the arm: top view (XY) and side view (XZ), drawn from
 * the same joint positions the 3D view uses.
 */

const COLORS = {
  grid: '#16212b',
  gridStrong: '#1f2d3a',
  axis: '#33475b',
  link: '#4cc2ff',
  joint: '#e6edf3',
  tool: '#7ee787',
  trail: 'rgba(126, 231, 135, 0.55)',
  text: '#7d8b9a'
};

export class PlanarView {
  constructor(canvas, plane) {
    this.canvas = canvas;
    this.plane = plane; // 'top' or 'side'
    this.trail = [];
  }

  resetTrail() {
    this.trail = [];
  }

  pushTrail(position) {
    const last = this.trail[this.trail.length - 1];
    if (last && Math.hypot(last[0] - position[0], last[1] - position[1], last[2] - position[2]) < 1e-4) return;
    this.trail.push(position.slice());
    if (this.trail.length > 200) this.trail.shift();
  }

  project(point) {
    if (this.plane === 'top') return [point[0], point[1]];
    return [point[0], point[2]];
  }

  draw(positions, endPosition, reach) {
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
    ctx.clearRect(0, 0, width, height);
    ctx.fillStyle = '#080c11';
    ctx.fillRect(0, 0, width, height);

    const span = Math.max(1.2, (reach || 1) * 1.15);
    const scale = Math.min(width, height) / (2 * span);
    const cx = width / 2;
    const cy = height / 2;
    const toScreen = (point) => {
      const [a, b] = this.project(point);
      return [cx + a * scale, cy - b * scale];
    };

    // grid
    ctx.lineWidth = 1;
    for (let i = -4; i <= 4; i++) {
      const step = (span / 4) * i;
      ctx.strokeStyle = i === 0 ? COLORS.axis : COLORS.grid;
      ctx.beginPath();
      ctx.moveTo(cx + step * scale, 0);
      ctx.lineTo(cx + step * scale, height);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(0, cy + step * scale);
      ctx.lineTo(width, cy + step * scale);
      ctx.stroke();
    }

    // reach circle
    if (reach) {
      ctx.strokeStyle = COLORS.gridStrong;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.arc(cx, cy, reach * scale, 0, Math.PI * 2);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // trail
    if (this.trail.length > 1) {
      ctx.strokeStyle = COLORS.trail;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      this.trail.forEach((point, index) => {
        const [x, y] = toScreen(point);
        if (index === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }

    // links
    ctx.strokeStyle = COLORS.link;
    ctx.lineWidth = 4.5;
    ctx.lineCap = 'round';
    for (let i = 0; i < positions.length - 1; i++) {
      const [x1, y1] = toScreen(positions[i]);
      const [x2, y2] = toScreen(positions[i + 1]);
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.stroke();
    }

    // joints
    positions.forEach((point, index) => {
      const [x, y] = toScreen(point);
      ctx.fillStyle = COLORS.joint;
      ctx.beginPath();
      ctx.arc(x, y, index === 0 ? 5.5 : 3.8, 0, Math.PI * 2);
      ctx.fill();
    });

    // end effector
    if (endPosition) {
      const [x, y] = toScreen(endPosition);
      ctx.fillStyle = COLORS.tool;
      ctx.beginPath();
      ctx.arc(x, y, 4, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = COLORS.tool;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(x, y, 7, 0, Math.PI * 2);
      ctx.stroke();
    }

    // axis labels
    ctx.fillStyle = COLORS.text;
    ctx.font = '11px "Segoe UI", system-ui, sans-serif';
    const labels = this.plane === 'top' ? ['X', 'Y'] : ['X', 'Z'];
    ctx.fillText(labels[0], width - 14, cy - 6);
    ctx.fillText(labels[1], cx + 6, 14);
  }
}
