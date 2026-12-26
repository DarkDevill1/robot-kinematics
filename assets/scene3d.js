/*
 * Three.js view: builds the arm from the joint positions the kinematics module
 * produces, keeps the joint axes visible, draws the tool frame and the trail.
 */
import * as THREE from '../vendor/three.module.min.js';

const Z_UP = new THREE.Matrix4().makeRotationX(-Math.PI / 2);

/** Where the camera should look: the middle of the arm's working volume. */
function frameRadius(robot) {
  // Flat arms spread across the floor, so they need a wider view to fit.
  if (robot.baseHeight > 0.02) return Math.max(1.5, robot.reach * 1.35);
  return Math.max(1.7, robot.reach * 2.0);
}

function frameHeight(robot) {
  if (robot.baseHeight > 0.02) return robot.baseHeight * 0.85 + robot.reach * 0.18;
  return robot.reach * 0.08;
}

export class RobotView {
  constructor(canvas) {
    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0b0f14);
    this.scene.fog = new THREE.Fog(0x0b0f14, 5, 12);

    this.camera = new THREE.PerspectiveCamera(45, 1, 0.01, 60);
    this.orbit = { theta: 0.9, phi: 1.05, radius: 2.6, target: new THREE.Vector3(0, 0.45, 0) };
    this.updateCamera();

    const hemi = new THREE.HemisphereLight(0xd8e6ff, 0x0a0d12, 1.1);
    this.scene.add(hemi);
    const key = new THREE.DirectionalLight(0xffffff, 1.6);
    key.position.set(3, 5, 4);
    this.scene.add(key);
    const rim = new THREE.DirectionalLight(0x4cc2ff, 0.7);
    rim.position.set(-3, 2, -4);
    this.scene.add(rim);

    const grid = new THREE.GridHelper(4, 20, 0x2b3a4a, 0x18222c);
    grid.material.transparent = true;
    grid.material.opacity = 0.75;
    this.scene.add(grid);

    this.group = new THREE.Group();
    this.group.applyMatrix4(Z_UP);
    this.scene.add(this.group);

    this.linkGeometry = new THREE.CylinderGeometry(1, 1, 1, 18);
    this.jointGeometry = new THREE.SphereGeometry(1, 20, 14);

    this.links = [];
    this.joints = [];
    this.axisLines = [];
    this.toolFrame = new THREE.Group();
    this.group.add(this.toolFrame);
    this.buildToolFrame();

    this.trailPoints = 160;
    this.trailPositions = new Float32Array(this.trailPoints * 3);
    this.trailCount = 0;
    this.trailGeometry = new THREE.BufferGeometry();
    this.trailGeometry.setAttribute('position', new THREE.BufferAttribute(this.trailPositions, 3));
    this.trailGeometry.setDrawRange(0, 0);
    this.trail = new THREE.Line(this.trailGeometry, new THREE.LineBasicMaterial({ color: 0x7ee787, transparent: true, opacity: 0.65 }));
    this.group.add(this.trail);
    this.trailEnabled = true;

    this.reachRing = null;
    this.robot = null;

    this.pointer = { active: false, mode: 'rotate', x: 0, y: 0 };
    this.bindPointer();
    this.resize();
  }

  buildToolFrame() {
    const axisLength = 0.14;
    const colors = [0xff6b6b, 0x7ee787, 0x6cb6ff];
    const dirs = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    for (let i = 0; i < 3; i++) {
      const geometry = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0),
        new THREE.Vector3(dirs[i][0] * axisLength, dirs[i][1] * axisLength, dirs[i][2] * axisLength)
      ]);
      this.toolFrame.add(new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: colors[i] })));
    }
    const tip = new THREE.Mesh(
      new THREE.ConeGeometry(0.022, 0.06, 16),
      new THREE.MeshStandardMaterial({ color: 0xffffff, metalness: 0.2, roughness: 0.5 })
    );
    tip.rotation.x = Math.PI / 2;
    tip.position.z = 0.03;
    this.toolFrame.add(tip);
  }

  setRobot(robot) {
    this.robot = robot;
    for (const mesh of this.links) {
      this.group.remove(mesh);
      mesh.material.dispose();
    }
    for (const mesh of this.joints) {
      this.group.remove(mesh);
      mesh.material.dispose();
    }
    for (const line of this.axisLines) {
      this.group.remove(line);
      line.geometry.dispose();
      line.material.dispose();
    }
    if (this.base) {
      this.group.remove(this.base);
      this.base.geometry.dispose();
      this.base.material.dispose();
    }
    if (this.pedestal) {
      this.group.remove(this.pedestal);
      this.pedestal.geometry.dispose();
      this.pedestal.material.dispose();
      this.pedestal = null;
    }
    if (this.reachRing) {
      this.group.remove(this.reachRing);
      this.reachRing.geometry.dispose();
      this.reachRing.material.dispose();
    }

    const color = new THREE.Color(robot.color);
    const linkMaterial = new THREE.MeshStandardMaterial({ color, metalness: 0.35, roughness: 0.4 });
    const jointMaterial = new THREE.MeshStandardMaterial({ color: 0xe6edf3, metalness: 0.5, roughness: 0.35 });

    this.links = robot.dh.map(() => {
      const mesh = new THREE.Mesh(this.linkGeometry, linkMaterial.clone());
      this.group.add(mesh);
      return mesh;
    });
    this.joints = robot.dh.map(() => {
      const mesh = new THREE.Mesh(this.jointGeometry, jointMaterial.clone());
      this.group.add(mesh);
      return mesh;
    });
    this.axisLines = robot.dh.map(() => {
      const geometry = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
      const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: 0xf0b45a, transparent: true, opacity: 0.9 }));
      this.group.add(line);
      return line;
    });

    const baseRadius = Math.max(0.12, robot.radius.joint * 2.2);
    this.base = new THREE.Mesh(
      new THREE.CylinderGeometry(baseRadius, baseRadius * 1.2, 0.05, 32),
      new THREE.MeshStandardMaterial({ color: 0x223040, metalness: 0.45, roughness: 0.55 })
    );
    this.base.position.z = 0.025;
    this.group.add(this.base);

    if (robot.baseHeight > 0.02) {
      this.pedestal = new THREE.Mesh(
        new THREE.CylinderGeometry(baseRadius * 0.62, baseRadius * 0.75, robot.baseHeight, 28),
        new THREE.MeshStandardMaterial({ color: 0x1b2733, metalness: 0.4, roughness: 0.6 })
      );
      this.pedestal.position.z = robot.baseHeight / 2;
      this.group.add(this.pedestal);
    }

    const ringGeometry = new THREE.BufferGeometry();
    const points = [];
    const segments = 96;
    for (let i = 0; i <= segments; i++) {
      const angle = (i / segments) * Math.PI * 2;
      points.push(new THREE.Vector3(Math.cos(angle) * robot.reach, Math.sin(angle) * robot.reach, 0));
    }
    ringGeometry.setFromPoints(points);
    this.reachRing = new THREE.Line(
      ringGeometry,
      new THREE.LineBasicMaterial({ color: 0x2f4256, transparent: true, opacity: 0.8 })
    );
    this.group.add(this.reachRing);

    this.orbit.radius = frameRadius(robot);
    this.orbit.target.set(0, frameHeight(robot), 0);
    this.resetTrail();
    this.updateCamera();
  }

  resetTrail() {
    this.trailCount = 0;
    this.trailGeometry.setDrawRange(0, 0);
  }

  setTrailEnabled(enabled) {
    this.trailEnabled = enabled;
    this.trail.visible = enabled;
    if (!enabled) this.resetTrail();
  }

  pushTrail(position) {
    if (!this.trailEnabled) return;
    if (this.trailCount > 0) {
      const last = (this.trailCount - 1) * 3;
      const dx = position[0] - this.trailPositions[last];
      const dy = position[1] - this.trailPositions[last + 1];
      const dz = position[2] - this.trailPositions[last + 2];
      if (dx * dx + dy * dy + dz * dz < 1e-8) return;
    }
    if (this.trailCount >= this.trailPoints) {
      this.trailPositions.copyWithin(0, 3);
      this.trailCount = this.trailPoints - 1;
    }
    const index = this.trailCount * 3;
    this.trailPositions[index] = position[0];
    this.trailPositions[index + 1] = position[1];
    this.trailPositions[index + 2] = position[2];
    this.trailCount++;
    this.trailGeometry.attributes.position.needsUpdate = true;
    this.trailGeometry.setDrawRange(0, this.trailCount);
  }

  update(fk, robot) {
    if (!robot) return;
    const positions = fk.positions;
    const up = new THREE.Vector3(0, 1, 0);
    const from = new THREE.Vector3();
    const to = new THREE.Vector3();
    const direction = new THREE.Vector3();
    const midpoint = new THREE.Vector3();

    for (let i = 0; i < robot.dh.length; i++) {
      from.fromArray(positions[i]);
      to.fromArray(positions[i + 1]);
      direction.subVectors(to, from);
      const length = direction.length();
      const mesh = this.links[i];
      if (length < 1e-6) {
        mesh.visible = false;
      } else {
        mesh.visible = true;
        midpoint.addVectors(from, to).multiplyScalar(0.5);
        mesh.position.copy(midpoint);
        mesh.quaternion.setFromUnitVectors(up, direction.clone().normalize());
        const radius = robot.radius.link * (1 - i * 0.08);
        mesh.scale.set(Math.max(0.012, radius), length, Math.max(0.012, radius));
      }

      const joint = this.joints[i];
      joint.position.fromArray(positions[i]);
      const jointScale = robot.radius.joint * (1 - i * 0.06);
      joint.scale.setScalar(Math.max(0.02, jointScale));

      const frame = fk.frames[i];
      const axis = new THREE.Vector3(frame[2], frame[6], frame[10]).normalize();
      const origin = new THREE.Vector3().fromArray(positions[i]);
      const half = 0.16;
      const line = this.axisLines[i];
      const attribute = line.geometry.attributes.position;
      attribute.setXYZ(0, origin.x - axis.x * half, origin.y - axis.y * half, origin.z - axis.z * half);
      attribute.setXYZ(1, origin.x + axis.x * half, origin.y + axis.y * half, origin.z + axis.z * half);
      attribute.needsUpdate = true;
      line.geometry.computeBoundingSphere();
    }

    this.toolFrame.position.fromArray(fk.ee.position);
    const r = fk.ee.rotation;
    const matrix = new THREE.Matrix4().set(
      r[0], r[1], r[2], fk.ee.position[0],
      r[3], r[4], r[5], fk.ee.position[1],
      r[6], r[7], r[8], fk.ee.position[2],
      0, 0, 0, 1
    );
    this.toolFrame.matrixAutoUpdate = false;
    this.toolFrame.matrix.copy(matrix);
    this.toolFrame.matrix.decompose(this.toolFrame.position, this.toolFrame.quaternion, this.toolFrame.scale);

    this.pushTrail(fk.ee.position);
  }

  updateCamera() {
    const { theta, phi, radius, target } = this.orbit;
    this.camera.position.set(
      target.x + radius * Math.sin(phi) * Math.cos(theta),
      target.y + radius * Math.cos(phi),
      target.z + radius * Math.sin(phi) * Math.sin(theta)
    );
    this.camera.lookAt(target);
  }

  resetView() {
    this.orbit.theta = 0.9;
    this.orbit.phi = 1.05;
    this.orbit.radius = this.robot ? frameRadius(this.robot) : 2.2;
    this.orbit.target.set(0, this.robot ? frameHeight(this.robot) : 0.45, 0);
    this.updateCamera();
  }

  bindPointer() {
    const canvas = this.canvas;
    canvas.addEventListener('pointerdown', (event) => {
      this.pointer.active = true;
      this.pointer.mode = event.button === 2 || event.shiftKey ? 'pan' : 'rotate';
      this.pointer.x = event.clientX;
      this.pointer.y = event.clientY;
      canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointerup', (event) => {
      this.pointer.active = false;
      if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove', (event) => {
      if (!this.pointer.active) return;
      const dx = event.clientX - this.pointer.x;
      const dy = event.clientY - this.pointer.y;
      this.pointer.x = event.clientX;
      this.pointer.y = event.clientY;
      if (this.pointer.mode === 'pan') {
        const scale = this.orbit.radius * 0.0016;
        this.orbit.target.x -= dx * scale * Math.cos(this.orbit.theta);
        this.orbit.target.z += dx * scale * Math.sin(this.orbit.theta);
        this.orbit.target.y += dy * scale;
      } else {
        this.orbit.theta -= dx * 0.008;
        this.orbit.phi = Math.max(0.08, Math.min(Math.PI / 2 - 0.02, this.orbit.phi - dy * 0.008));
      }
      this.updateCamera();
    });
    canvas.addEventListener('contextmenu', (event) => event.preventDefault());
    canvas.addEventListener('wheel', (event) => {
      event.preventDefault();
      const factor = Math.exp(event.deltaY * 0.0012);
      this.orbit.radius = Math.max(0.5, Math.min(12, this.orbit.radius * factor));
      this.updateCamera();
    }, { passive: false });
  }

  resize() {
    const rect = this.canvas.getBoundingClientRect();
    const width = Math.max(1, Math.floor(rect.width));
    const height = Math.max(1, Math.floor(rect.height));
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  render() {
    this.renderer.render(this.scene, this.camera);
  }
}
