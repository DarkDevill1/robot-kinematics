/*
 * Robot definitions. Every arm is a standard Denavit-Hartenberg chain:
 *   A_i = Rz(theta_i) * Tz(d_i) * Tx(a_i) * Rx(alpha_i)
 * Angles are radians, lengths are metres.
 */

const DEG = Math.PI / 180;

function revolute(label, min, max, options = {}) {
  return {
    type: 'revolute',
    label,
    theta: 0,
    d: options.d || 0,
    a: options.a || 0,
    alpha: options.alpha || 0,
    min,
    max
  };
}

function prismatic(label, min, max, options = {}) {
  return {
    type: 'prismatic',
    label,
    theta: 0,
    d: options.d || 0,
    a: options.a || 0,
    alpha: options.alpha || 0,
    min,
    max
  };
}

export const ROBOTS = [
  {
    id: 'planar2r',
    name: '2-DOF Planar',
    short: 'Planar 2R',
    ik: 'planar2r',
    description: 'Two revolute joints in one plane. The simplest closed-form inverse kinematics: cosine rule on the triangle the arm makes with its target.',
    reach: 1.05,
    baseHeight: 0,
    color: '#4cc2ff',
    radius: { link: 0.035, joint: 0.055 },
    dh: [
      revolute('q1', -170 * DEG, 170 * DEG, { a: 0.6, alpha: 0 }),
      revolute('q2', -170 * DEG, 170 * DEG, { a: 0.45, alpha: 0 })
    ],
    home: [0, 0],
    presets: [
      { name: 'Home', q: [0, 0] },
      { name: 'Reach', q: [30 * DEG, 45 * DEG] },
      { name: 'Folded', q: [120 * DEG, -150 * DEG] }
    ],
    target: [0.6, 0.5, 0],
    orientation: false
  },
  {
    id: 'articulated3',
    name: '3-DOF Articulated',
    short: 'Articulated 3R',
    ik: 'articulated3',
    description: 'A vertical base rotation plus a two link arm in the radial plane. Inverse kinematics solves the base angle directly, then the two link triangle.',
    reach: 0.9 + 0.25,
    baseHeight: 0.25,
    color: '#7ee787',
    radius: { link: 0.045, joint: 0.065 },
    dh: [
      revolute('q1 (base)', -170 * DEG, 170 * DEG, { d: 0.25, a: 0, alpha: Math.PI / 2 }),
      revolute('q2 (shoulder)', -100 * DEG, 100 * DEG, { a: 0.5, alpha: 0 }),
      revolute('q3 (elbow)', -150 * DEG, 150 * DEG, { a: 0.4, alpha: 0 })
    ],
    home: [0, 20 * DEG, -40 * DEG],
    presets: [
      { name: 'Home', q: [0, 20 * DEG, -40 * DEG] },
      { name: 'Forward reach', q: [0, 0, 0] },
      { name: 'High', q: [45 * DEG, 70 * DEG, -30 * DEG] },
      { name: 'Tucked', q: [-60 * DEG, -60 * DEG, 120 * DEG] }
    ],
    target: [0.55, 0.15, 0.55],
    orientation: false
  },
  {
    id: 'scara',
    name: 'SCARA',
    short: 'SCARA 2R + Z',
    ik: 'scara',
    description: 'Two revolute joints about vertical axes and one prismatic joint for height. Inverse kinematics is the planar two link solution plus the target height.',
    reach: 0.9,
    baseHeight: 0,
    color: '#f0b45a',
    radius: { link: 0.05, joint: 0.07 },
    dh: [
      revolute('q1', -150 * DEG, 150 * DEG, { a: 0.5, alpha: 0 }),
      revolute('q2', -145 * DEG, 145 * DEG, { a: 0.4, alpha: 0 }),
      prismatic('q3 (Z)', -0.35, 0.35, { d: 0 })
    ],
    home: [0, 30 * DEG, 0],
    presets: [
      { name: 'Home', q: [0, 30 * DEG, 0] },
      { name: 'Extended', q: [0, 0, 0.15] },
      { name: 'Pick', q: [45 * DEG, 60 * DEG, -0.2] }
    ],
    target: [0.5, 0.35, -0.1],
    orientation: false
  },
  {
    id: 'scara-rrrp',
    name: 'SCARA RRRP',
    short: 'SCARA RRRP',
    ik: 'scaraRRRP',
    description: 'Three revolute joints about vertical axes and the slide at the tool: the classic four axis SCARA. Three links carry the reach, so it reaches furthest of the four orderings.',
    reach: 1.15,
    baseHeight: 0,
    color: '#f0b45a',
    radius: { link: 0.05, joint: 0.07 },
    dh: [
      revolute('q1 (base)', -150 * DEG, 150 * DEG, { a: 0.5, alpha: 0 }),
      revolute('q2 (shoulder)', -145 * DEG, 145 * DEG, { a: 0.4, alpha: 0 }),
      revolute('q3 (elbow)', -150 * DEG, 150 * DEG, { a: 0.25, alpha: 0 }),
      prismatic('q4 (Z)', -0.35, 0.35, { d: 0 })
    ],
    home: [0, 30 * DEG, -20 * DEG, 0.1],
    presets: [
      { name: 'Home', q: [0, 30 * DEG, -20 * DEG, 0.1] },
      { name: 'Extended', q: [0, 0, 0, 0.15] },
      { name: 'Tucked', q: [60 * DEG, 100 * DEG, -60 * DEG, -0.1] }
    ],
    target: [0.6, 0.4, 0.1],
    orientation: false
  },
  {
    id: 'scara-rrpr',
    name: 'SCARA RRPR',
    short: 'SCARA RRPR',
    ik: 'scaraRRPR',
    description: 'Two revolute joints, the slide, then a tool roll. The slide sits under the wrist, so the height is set before the last rotation and the tool spins without moving.',
    reach: 0.9,
    baseHeight: 0,
    color: '#8ad7c1',
    radius: { link: 0.05, joint: 0.07 },
    dh: [
      revolute('q1 (base)', -150 * DEG, 150 * DEG, { a: 0.5, alpha: 0 }),
      revolute('q2 (shoulder)', -145 * DEG, 145 * DEG, { a: 0.4, alpha: 0 }),
      prismatic('q3 (Z)', -0.35, 0.35, { d: 0 }),
      revolute('q4 (tool roll)', -180 * DEG, 180 * DEG, { a: 0, alpha: 0 })
    ],
    home: [0, 30 * DEG, 0.05, 0],
    presets: [
      { name: 'Home', q: [0, 30 * DEG, 0.05, 0] },
      { name: 'Extended', q: [0, 0, 0.15, 0] },
      { name: 'Roll', q: [0, 30 * DEG, 0, 90 * DEG] }
    ],
    target: [0.5, 0.3, 0.1],
    orientation: false
  },
  {
    id: 'scara-rprr',
    name: 'SCARA RPRR',
    short: 'SCARA RPRR',
    ik: 'scaraRPRR',
    description: 'The slide comes second, right after the base, so the whole upper arm lifts with it. Two revolute joints carry the reach and the last joint rolls the tool.',
    reach: 0.8,
    baseHeight: 0,
    color: '#a0b4ff',
    radius: { link: 0.05, joint: 0.07 },
    dh: [
      revolute('q1 (base)', -150 * DEG, 150 * DEG, { a: 0.5, alpha: 0 }),
      prismatic('q2 (Z)', -0.35, 0.35, { d: 0 }),
      revolute('q3 (elbow)', -145 * DEG, 145 * DEG, { a: 0.3, alpha: 0 }),
      revolute('q4 (tool roll)', -180 * DEG, 180 * DEG, { a: 0, alpha: 0 })
    ],
    home: [0, 0.05, 30 * DEG, 0],
    presets: [
      { name: 'Home', q: [0, 0.05, 30 * DEG, 0] },
      { name: 'Extended', q: [0, 0.1, 0, 0] },
      { name: 'Lift', q: [0, 0.3, 45 * DEG, 0] }
    ],
    target: [0.45, 0.3, 0.1],
    orientation: false
  },
  {
    id: 'scara-prrr',
    name: 'SCARA PRRR',
    short: 'SCARA PRRR',
    ik: 'scaraPRRR',
    description: 'The slide is the base itself, so the whole arm rises. Three revolute joints then work in the lifted plane, which is the arrangement of a gantry style SCARA.',
    reach: 1.0,
    baseHeight: 0,
    color: '#ffa3a3',
    radius: { link: 0.05, joint: 0.07 },
    dh: [
      prismatic('q1 (lift)', 0.05, 0.75, { d: 0 }),
      revolute('q2 (base)', -150 * DEG, 150 * DEG, { a: 0.45, alpha: 0 }),
      revolute('q3 (shoulder)', -145 * DEG, 145 * DEG, { a: 0.35, alpha: 0 }),
      revolute('q4 (elbow)', -150 * DEG, 150 * DEG, { a: 0.2, alpha: 0 })
    ],
    home: [0.2, 0, 30 * DEG, -20 * DEG],
    presets: [
      { name: 'Home', q: [0.2, 0, 30 * DEG, -20 * DEG] },
      { name: 'Low', q: [0.05, 0, 45 * DEG, -45 * DEG] },
      { name: 'High', q: [0.5, 45 * DEG, 30 * DEG, 0] }
    ],
    target: [0.5, 0.35, 0.3],
    orientation: false
  },
  {
    id: 'spherical6',
    name: '6-DOF Spherical Wrist',
    short: '6R arm',
    ik: 'spherical6',
    description: 'Six revolute joints with a spherical wrist: the last three axes meet at one point, which lets the arm be split into a position problem and an orientation problem.',
    reach: 0.35 + 0.45 + 0.4 + 0.1,
    baseHeight: 0.35,
    color: '#d2a8ff',
    radius: { link: 0.04, joint: 0.058 },
    dh: [
      revolute('q1 (base)', -170 * DEG, 170 * DEG, { d: 0.35, a: 0, alpha: Math.PI / 2 }),
      revolute('q2 (shoulder)', -110 * DEG, 110 * DEG, { a: 0.45, alpha: 0 }),
      revolute('q3 (elbow)', -150 * DEG, 150 * DEG, { a: 0, alpha: -Math.PI / 2 }),
      revolute('q4 (wrist roll)', -180 * DEG, 180 * DEG, { d: 0.4, a: 0, alpha: Math.PI / 2 }),
      revolute('q5 (wrist pitch)', -120 * DEG, 120 * DEG, { a: 0, alpha: -Math.PI / 2 }),
      revolute('q6 (tool roll)', -180 * DEG, 180 * DEG, { d: 0.1, a: 0, alpha: 0 })
    ],
    home: [0, 20 * DEG, -60 * DEG, 0, 45 * DEG, 0],
    presets: [
      { name: 'Home', q: [0, 20 * DEG, -60 * DEG, 0, 45 * DEG, 0] },
      { name: 'Forward', q: [0, 0, 0, 0, 0, 0] },
      { name: 'Reach out', q: [0, 60 * DEG, -30 * DEG, 0, 30 * DEG, 0] },
      { name: 'Side reach', q: [90 * DEG, 45 * DEG, -45 * DEG, 0, 30 * DEG, 0] }
    ],
    target: [0.45, 0.25, 0.55],
    orientation: true
  }
];

export function getRobot(id) {
  return ROBOTS.find((robot) => robot.id === id) || ROBOTS[0];
}

export function cloneRobot(robot) {
  return {
    ...robot,
    dh: robot.dh.map((joint) => ({ ...joint })),
    home: robot.home.slice(),
    presets: robot.presets.map((preset) => ({ name: preset.name, q: preset.q.slice() })),
    target: robot.target.slice()
  };
}
