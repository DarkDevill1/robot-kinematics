/*
 * Three.js view: builds the arm from the joint positions the kinematics module
 * produces, keeps the joint axes visible, draws the tool frame and the trail.
 *
 * The scene is lit for clarity: a key light with shadows, a cool fill, a rim
 * light, and a ground plane so the arm sits in space instead of floating.
 */
import * as THREE from '../vendor/three.module.min.js?v=1.7.0';

const Z_UP = new THREE.Matrix4().makeRotationX(-Math.PI / 2);

/** Local (Z up) point to world (Y up) point, matching the group rotation. */
function toWorld(point) {
  return new THREE.Vector3(point[0], point[2], -point[1]);
}

export class RobotView {
  constructor(canvas) {
    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0a0e13);
    this.scene.fog = new THREE.Fog(0x0a0e13, 8, 18);

    this.camera = new THREE.PerspectiveCamera(42, 1, 0.01, 80);
    this.orbit = { theta: 0.85, phi: 0.95, radius: 2.4, target: new THREE.Vector3(0, 0.5, 0) };
    this.updateCamera();

    this.scene.add(new THREE.HemisphereLight(0xcfe3ff, 0x0b1218, 1.1));

    const key = new THREE.DirectionalLight(0xffffff, 2.4);
    key.position.set(2.6, 4.4, 3.2);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.near = 0.5;
    key.shadow.camera.far = 16;
    key.shadow.camera.left = -3;
    key.shadow.camera.right = 3;
    key.shadow.camera.top = 3;
    key.shadow.camera.bottom = -3;
    key.shadow.bias = -0.0006;
    key.shadow.radius = 2;
    this.scene.add(key);
    this.keyLight = key;

    const fill = new THREE.DirectionalLight(0x9fd0ff, 1.15);
    fill.position.set(-3.5, 2.2, -2.4);
    this.scene.add(fill);

    const rim = new THREE.DirectionalLight(0xffffff, 0.9);
    rim.position.set(0, 1.6, -5);
    this.scene.add(rim);

    // Ground plane catches the shadow, the grid gives the scale.
    const ground = new THREE.Mesh(
      new THREE.CircleGeometry(7, 64),
      new THREE.MeshStandardMaterial({ color: 0x101a24, metalness: 0.1, roughness: 0.95 })
    );
    ground.rotation.x = -Math.PI / 2;
    ground.position.y = -0.004;
    ground.receiveShadow = true;
    this.scene.add(ground);
    this.ground = ground;

    const grid = new THREE.GridHelper(8, 32, 0x2f4a60, 0x1b2a36);
    grid.material.transparent = true;
    grid.material.opacity = 0.9;
    grid.position.y = 0.001;
    this.scene.add(grid);
    this.grid = grid;

    this.group = new THREE.Group();
    this.group.applyMatrix4(Z_UP);
    this.scene.add(this.group);

    this.linkGeometry = new THREE.CylinderGeometry(1, 1, 1, 24);
    this.housingGeometry = new THREE.CylinderGeometry(1, 1, 1, 24);

    this.links = [];
    this.housings = [];
    this.axisLines = [];
    this.robot = null;

    this.toolFrame = new THREE.Group();
    this.group.add(this.toolFrame);
    this.buildTool();

    // Invisible handle on the tool tip so the gripper can be grabbed and dragged.
    this.toolPick = new THREE.Mesh(
      new THREE.SphereGeometry(0.18, 12, 8),
      new THREE.MeshBasicMaterial({ visible: false })
    );
    this.group.add(this.toolPick);
    this.raycaster = new THREE.Raycaster();
    this.dragHooks = null;
    this.externalDrag = false;
    this.sawPointer = false;
    this.inputCounts = { pointer: 0, mouse: 0, move: 0, wheel: 0, touch: 0 };
    this.dragState = { active: false, downTarget: '-', dx: 0, dy: 0, downAt: 0 };
    this.mousePathUsed = false;
    this.needsRender = true;
    this.frameCount = 0;
    this.renderLoopStarted = false;
    this.ready = false;
    this.lastGesture = 'none';
    this.onInput = null;
    this.onCamera = null;
    const params = new URLSearchParams(window.location.search);
    const forced = params.get('input');
    this.forceInput = forced === 'mouse' || forced === 'pointer' ? forced : null;

    this.trailPoints = 200;
    this.trailPositions = new Float32Array(this.trailPoints * 3);
    this.trailCount = 0;
    this.trailGeometry = new THREE.BufferGeometry();
    this.trailGeometry.setAttribute('position', new THREE.BufferAttribute(this.trailPositions, 3));
    this.trailGeometry.setDrawRange(0, 0);
    this.trail = new THREE.Line(
      this.trailGeometry,
      new THREE.LineBasicMaterial({ color: 0x7ee787, transparent: true, opacity: 0.75 })
    );
    this.group.add(this.trail);
    this.trailEnabled = true;

    this.pointer = { active: false, mode: 'rotate', x: 0, y: 0 };
    this.bindPointer();
    this.resize();
    this.ready = true;
    this.render();
    this.startRenderLoop();
  }

  buildTool() {
    const material = new THREE.MeshStandardMaterial({ color: 0xe8eef6, metalness: 0.55, roughness: 0.32 });
    const body = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.03, 0.055, 20), material);
    body.rotation.x = Math.PI / 2;
    body.position.z = 0.028;
    body.castShadow = true;
    this.toolFrame.add(body);

    const fingerGeometry = new THREE.BoxGeometry(0.012, 0.02, 0.055);
    for (const side of [-1, 1]) {
      const finger = new THREE.Mesh(fingerGeometry, material);
      finger.position.set(side * 0.022, 0, 0.078);
      finger.castShadow = true;
      this.toolFrame.add(finger);
    }

    const axisLength = 0.15;
    const colors = [0xff7b7b, 0x8ef0a0, 0x7fc0ff];
    const dirs = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    for (let i = 0; i < 3; i++) {
      const geometry = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0),
        new THREE.Vector3(dirs[i][0] * axisLength, dirs[i][1] * axisLength, dirs[i][2] * axisLength)
      ]);
      this.toolFrame.add(new THREE.Line(geometry, new THREE.LineBasicMaterial({ color: colors[i], transparent: true, opacity: 0.9 })));
    }
  }

  setRobot(robot) {
    this.robot = robot;
    for (const mesh of this.links.concat(this.housings)) {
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
    }
    if (this.reachRing) {
      this.group.remove(this.reachRing);
      this.reachRing.geometry.dispose();
      this.reachRing.material.dispose();
    }

    const color = new THREE.Color(robot.color);
    const linkMaterial = new THREE.MeshStandardMaterial({
      color,
      metalness: 0.25,
      roughness: 0.32,
      emissive: color.clone().multiplyScalar(0.12)
    });
    const housingMaterial = new THREE.MeshStandardMaterial({
      color: 0xdfe8f2,
      metalness: 0.55,
      roughness: 0.28
    });

    this.links = robot.dh.map(() => {
      const mesh = new THREE.Mesh(this.linkGeometry, linkMaterial.clone());
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.group.add(mesh);
      return mesh;
    });

    this.housings = robot.dh.map(() => {
      const mesh = new THREE.Mesh(this.housingGeometry, housingMaterial.clone());
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.group.add(mesh);
      return mesh;
    });

    this.axisLines = robot.dh.map(() => {
      const geometry = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
      const line = new THREE.Line(
        geometry,
        new THREE.LineBasicMaterial({ color: 0xffc76b, transparent: true, opacity: 0.95 })
      );
      this.group.add(line);
      return line;
    });

    const baseRadius = Math.max(0.1, robot.radius.joint * 2.0);
    this.base = new THREE.Mesh(
      new THREE.CylinderGeometry(baseRadius, baseRadius * 1.25, 0.06, 40),
      new THREE.MeshStandardMaterial({ color: 0x46617a, metalness: 0.5, roughness: 0.4 })
    );
    this.base.position.z = 0.03;
    this.base.castShadow = true;
    this.base.receiveShadow = true;
    this.group.add(this.base);

    if (robot.baseHeight > 0.02) {
      this.pedestal = new THREE.Mesh(
        new THREE.CylinderGeometry(baseRadius * 0.66, baseRadius * 0.82, robot.baseHeight, 32),
        new THREE.MeshStandardMaterial({ color: 0x334a5f, metalness: 0.45, roughness: 0.45 })
      );
      this.pedestal.position.z = robot.baseHeight / 2;
      this.pedestal.castShadow = true;
      this.pedestal.receiveShadow = true;
      this.group.add(this.pedestal);
    }

    const ringGeometry = new THREE.BufferGeometry();
    const points = [];
    const segments = 120;
    for (let i = 0; i <= segments; i++) {
      const angle = (i / segments) * Math.PI * 2;
      points.push(new THREE.Vector3(Math.cos(angle) * robot.reach, Math.sin(angle) * robot.reach, 0));
    }
    ringGeometry.setFromPoints(points);
    this.reachRing = new THREE.Line(
      ringGeometry,
      new THREE.LineBasicMaterial({ color: 0x39556d, transparent: true, opacity: 0.85 })
    );
    this.group.add(this.reachRing);

    // A flat arm lies at z = 0, so the floor drops a little to keep it clear.
    const floor = robot.baseHeight > 0.02 ? -0.004 : -0.06;
    this.ground.position.y = floor;
    this.grid.position.y = floor + 0.002;

    this.resetTrail();
  }

  /** Draw the sampled workspace envelope: outer cylinder, height bounds, inner hole. */
  setWorkspace(workspace) {
    if (this.workspaceGroup) {
      this.group.remove(this.workspaceGroup);
      this.workspaceGroup.traverse((child) => {
        if (child.geometry) child.geometry.dispose();
        if (child.material) child.material.dispose();
      });
      this.workspaceGroup = null;
    }
    this.workspace = workspace || null;
    if (!workspace) return;
    const segments = 96;
    const points = [];
    const circle = (radius, z) => {
      for (let i = 0; i < segments; i++) {
        const a1 = (i / segments) * Math.PI * 2;
        const a2 = ((i + 1) / segments) * Math.PI * 2;
        points.push(Math.cos(a1) * radius, Math.sin(a1) * radius, z);
        points.push(Math.cos(a2) * radius, Math.sin(a2) * radius, z);
      }
    };
    circle(workspace.radiusMax, workspace.zMin);
    circle(workspace.radiusMax, workspace.zMax);
    if (workspace.radiusMin > 0.02) {
      circle(workspace.radiusMin, workspace.zMin);
      circle(workspace.radiusMin, workspace.zMax);
    }
    const ribs = 8;
    for (let i = 0; i < ribs; i++) {
      const a = (i / ribs) * Math.PI * 2;
      const x = Math.cos(a) * workspace.radiusMax;
      const y = Math.sin(a) * workspace.radiusMax;
      points.push(x, y, workspace.zMin, x, y, workspace.zMax);
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    const lines = new THREE.LineSegments(
      geometry,
      new THREE.LineBasicMaterial({ color: 0x4ea6d8, transparent: true, opacity: 0.55 })
    );
    this.workspaceGroup = new THREE.Group();
    this.workspaceGroup.add(lines);
    this.group.add(this.workspaceGroup);
  }

  zoomBy(factor) {
    this.orbit.radius = Math.max(0.3, Math.min(16, this.orbit.radius * factor));
    this.updateCamera();
  }

  fit(fk, robot) {
    if (fk && robot) this.frameToPositions(fk.positions, robot);
    else this.updateCamera();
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
    this.invalidate();
    if (this.ready) this.render();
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
      const linkRadius = Math.max(0.022, robot.radius.link * 1.7 * (1 - i * 0.07));
      const mesh = this.links[i];
      if (length < 1e-6) {
        mesh.visible = false;
      } else {
        mesh.visible = true;
        midpoint.addVectors(from, to).multiplyScalar(0.5);
        mesh.position.copy(midpoint);
        mesh.quaternion.setFromUnitVectors(up, direction.clone().normalize());
        mesh.scale.set(linkRadius, length, linkRadius);
      }

      // Joint housing: a short barrel sitting on the joint axis.
      const frame = fk.frames[i];
      const axis = new THREE.Vector3(frame[2], frame[6], frame[10]).normalize();
      const housing = this.housings[i];
      housing.position.fromArray(positions[i]);
      housing.quaternion.setFromUnitVectors(up, axis);
      const housingRadius = Math.max(0.032, robot.radius.joint * 1.35 * (1 - i * 0.05));
      housing.scale.set(housingRadius, housingRadius * 1.5, housingRadius);

      const half = Math.max(0.14, robot.radius.joint * 2.6);
      const origin = new THREE.Vector3().fromArray(positions[i]);
      const line = this.axisLines[i];
      const attribute = line.geometry.attributes.position;
      attribute.setXYZ(0, origin.x - axis.x * half, origin.y - axis.y * half, origin.z - axis.z * half);
      attribute.setXYZ(1, origin.x + axis.x * half, origin.y + axis.y * half, origin.z + axis.z * half);
      attribute.needsUpdate = true;
      line.geometry.computeBoundingSphere();
    }

    this.toolFrame.position.fromArray(fk.ee.position);
    const r = fk.ee.rotation;
    this.toolFrame.matrixAutoUpdate = false;
    this.toolFrame.matrix.set(
      r[0], r[1], r[2], fk.ee.position[0],
      r[3], r[4], r[5], fk.ee.position[1],
      r[6], r[7], r[8], fk.ee.position[2],
      0, 0, 0, 1
    );
    this.toolFrame.matrix.decompose(this.toolFrame.position, this.toolFrame.quaternion, this.toolFrame.scale);
    if (this.toolPick) this.toolPick.position.fromArray(fk.ee.position);

    this.pushTrail(fk.ee.position);
  }

  /** Frame the camera on the arm that is actually on screen. */
  frameToPositions(positions, robot) {
    if (!positions || !positions.length) return;
    const points = positions.map(toWorld);
    const box = new THREE.Box3().setFromPoints(points);
    // Frame the arm itself and let the envelope wireframe give context around it.
    box.expandByScalar(Math.max(0.08, (robot ? robot.reach : 1) * 0.16));
    const center = box.getCenter(new THREE.Vector3());

    // A flat arm reads better from above and square on; a standing arm from the side.
    const flat = robot && robot.baseHeight <= 0.02;
    this.orbit.phi = flat ? 0.62 : 1.02;
    this.orbit.theta = flat ? Math.PI / 2 : 0.85;
    this.orbit.target.copy(center);
    if (robot && robot.baseHeight > 0.02) {
      this.orbit.target.y = Math.max(this.orbit.target.y, robot.baseHeight * 0.55);
    }

    // Fit by projecting the joint origins, not the box corners: the box has empty
    // corners that would push the camera back and shrink the arm in the frame.
    let distance = Math.max(0.7, box.getSize(new THREE.Vector3()).length());
    for (let pass = 0; pass < 5; pass++) {
      this.orbit.radius = distance;
      this.updateCamera();
      this.camera.updateMatrixWorld(true);
      let worst = 0;
      for (const point of points) {
        const projected = point.clone().project(this.camera);
        worst = Math.max(worst, Math.abs(projected.x), Math.abs(projected.y));
      }
      if (!Number.isFinite(worst) || worst < 1e-6) break;
      distance *= worst / 0.62;
    }
    this.orbit.radius = Math.min(18, Math.max(0.4, distance));
    this.updateCamera();
  }

  updateCamera() {
    if (this.onCamera) this.onCamera(this.orbit);
    this.invalidate();
    if (this.ready) this.render();
    const { theta, phi, radius, target } = this.orbit;
    this.camera.position.set(
      target.x + radius * Math.sin(phi) * Math.cos(theta),
      target.y + radius * Math.cos(phi),
      target.z + radius * Math.sin(phi) * Math.sin(theta)
    );
    this.camera.lookAt(target);
  }

  resetView(fk, robot) {
    this.orbit.theta = 0.85;
    this.orbit.phi = robot && robot.baseHeight > 0.02 ? 1.02 : 0.62;
    if (fk && robot) this.frameToPositions(fk.positions, robot);
    else this.updateCamera();
  }

  /** Normalised device coordinates for a client point on the canvas. */
  pointerNdc(clientX, clientY) {
    const rect = this.canvas.getBoundingClientRect();
    return new THREE.Vector2(
      ((clientX - rect.left) / Math.max(1, rect.width)) * 2 - 1,
      -((clientY - rect.top) / Math.max(1, rect.height)) * 2 + 1
    );
  }

  /** True when the pointer is over the tool handle. */
  pickTool(clientX, clientY) {
    if (!this.toolPick) return false;
    // The camera may have moved since the last render, and a raycast uses the
    // camera matrix, so refresh it before picking.
    this.camera.updateMatrixWorld(true);
    this.toolPick.updateMatrixWorld(true);
    this.raycaster.setFromCamera(this.pointerNdc(clientX, clientY), this.camera);
    return this.raycaster.intersectObject(this.toolPick, false).length > 0;
  }

  /** Start a tool drag on the plane through the tool that faces the camera. */
  beginToolDrag() {
    this.dragPlanePoint = new THREE.Vector3();
    this.toolPick.getWorldPosition(this.dragPlanePoint);
  }

  /** World point under the pointer on the drag plane, as a robot-space position. */
  toolDragRobotPoint(clientX, clientY) {
    if (!this.dragPlanePoint) return null;
    this.camera.updateMatrixWorld(true);
    this.raycaster.setFromCamera(this.pointerNdc(clientX, clientY), this.camera);
    const normal = new THREE.Vector3();
    this.camera.getWorldDirection(normal);
    const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(normal, this.dragPlanePoint);
    const hit = new THREE.Vector3();
    if (!this.raycaster.ray.intersectPlane(plane, hit)) return null;
    return [hit.x, -hit.z, hit.y];
  }

  /** Count an input event and tell the page, so the readout can show it. */
  noteInput(kind) {
    if (this.inputCounts[kind] === undefined) this.inputCounts[kind] = 0;
    this.inputCounts[kind] += 1;
    if (this.onInput) this.onInput(this.inputCounts, this.lastGesture, this.inputMode(), this.dragState);
  }

  inputMode() {
    if (this.forceInput) return this.forceInput;
    if (!window.PointerEvent) return 'mouse';
    return this.mousePathUsed ? 'mouse (fallback)' : 'pointer';
  }

  /* One drag core, fed by pointer events, mouse events or touch events. */
  startDrag(x, y, options = {}) {
    const gesture = {
      clientX: x,
      clientY: y,
      button: options.button || 0,
      shiftKey: !!options.shiftKey,
      pointerType: options.pointerType || 'mouse'
    };
    if (this.dragHooks && this.dragHooks.down && this.dragHooks.down(gesture)) {
      this.externalDrag = true;
      this.lastGesture = 'gripper drag';
      this.pointer.x = x;
      this.pointer.y = y;
      this.dragState.active = true;
      this.dragState.dx = 0;
      this.dragState.dy = 0;
      this.noteInput('drag');
      return true;
    }
    this.pointer.active = true;
    this.pointer.mode = gesture.button === 2 || gesture.button === 1 || gesture.shiftKey ? 'pan' : 'rotate';
    this.pointer.x = x;
    this.pointer.y = y;
    this.lastGesture = this.pointer.mode === 'pan' ? 'pan' : 'orbit';
    this.dragState.active = true;
    this.dragState.dx = 0;
    this.dragState.dy = 0;
    this.noteInput('drag');
    return false;
  }

  moveDrag(x, y) {
    if (this.externalDrag) {
      this.dragState.dx = x - this.pointer.x;
      this.dragState.dy = y - this.pointer.y;
      this.pointer.x = x;
      this.pointer.y = y;
      if (this.dragHooks && this.dragHooks.move) this.dragHooks.move({ clientX: x, clientY: y });
      return;
    }
    if (!this.pointer.active) {
      if (this.hoverHook) this.hoverHook({ clientX: x, clientY: y });
      return;
    }
    const dx = x - this.pointer.x;
    const dy = y - this.pointer.y;
    this.pointer.x = x;
    this.pointer.y = y;
    this.dragState.dx = dx;
    this.dragState.dy = dy;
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
  }

  endDrag() {
    if (this.externalDrag) {
      this.externalDrag = false;
      if (this.dragHooks && this.dragHooks.up) this.dragHooks.up({});
    }
    this.pointer.active = false;
    this.dragState.active = false;
  }

  applyZoom(deltaY) {
    const factor = Math.exp(deltaY * 0.0012);
    this.orbit.radius = Math.max(0.35, Math.min(14, this.orbit.radius * factor));
    this.lastGesture = 'zoom';
    this.updateCamera();
  }

  bindPointer() {
    const canvas = this.canvas;
    const pointers = new Map();
    let pinch = null;

    const inCanvas = (x, y) => {
      const rect = canvas.getBoundingClientRect();
      return x >= rect.left && x <= rect.right && y >= rect.top && y <= rect.bottom;
    };

    const isControl = (target) => !!(target && target.closest &&
      target.closest('button, input, select, label, a, output, textarea'));

    const describe = (target) => {
      if (!target) return 'null';
      if (target.id) return '#' + target.id;
      const tag = (target.tagName || 'node').toLowerCase();
      const cls = typeof target.className === 'string' && target.className
        ? '.' + target.className.trim().split(/\s+/)[0]
        : '';
      return tag + cls;
    };

    // A drag starts on any pointerdown or mousedown whose position is over the
    // canvas, whatever element the browser reports as the target. Both event
    // families stay live, and move and end are bound to window, so a drag survives
    // the pointer leaving the canvas and a browser that sends one family only.
    const begin = (event, pointerType) => {
      if (isControl(event.target)) return false;
      if (!inCanvas(event.clientX, event.clientY)) return false;
      this.dragState.downTarget = describe(event.target);
      this.dragState.downAt = performance.now();
      this.startDrag(event.clientX, event.clientY, {
        button: event.button,
        shiftKey: event.shiftKey,
        pointerType
      });
      return true;
    };

    /* --- pointer events --- */
    document.addEventListener('pointerdown', (event) => {
      this.noteInput('pointer');
      if (this.forceInput === 'mouse') return;
      this.sawPointer = true;
      pointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
      if (pointers.size >= 2) {
        const [a, b] = [...pointers.values()];
        this.endDrag();
        pinch = {
          distance: Math.hypot(a.x - b.x, a.y - b.y),
          radius: this.orbit.radius,
          midX: (a.x + b.x) / 2,
          midY: (a.y + b.y) / 2
        };
        return;
      }
      if (begin(event, event.pointerType || 'mouse') && event.cancelable) event.preventDefault();
    }, true);

    const finishPointer = (event) => {
      if (this.forceInput === 'mouse') return;
      pointers.delete(event.pointerId);
      if (pointers.size < 2) pinch = null;
      this.endDrag();
      this.noteInput('pointer');
    };
    window.addEventListener('pointerup', finishPointer, true);
    window.addEventListener('pointercancel', finishPointer, true);

    window.addEventListener('pointermove', (event) => {
      if (this.forceInput === 'mouse') return;
      const tracked = pointers.get(event.pointerId);
      if (tracked) {
        tracked.x = event.clientX;
        tracked.y = event.clientY;
      }

      if (pinch && pointers.size >= 2) {
        const [a, b] = [...pointers.values()];
        const distance = Math.hypot(a.x - b.x, a.y - b.y);
        if (pinch.distance > 1 && distance > 1) {
          this.orbit.radius = Math.max(0.35, Math.min(14, pinch.radius * (pinch.distance / distance)));
        }
        const midX = (a.x + b.x) / 2;
        const midY = (a.y + b.y) / 2;
        const panScale = this.orbit.radius * 0.0016;
        this.orbit.target.x -= (midX - pinch.midX) * panScale * Math.cos(this.orbit.theta);
        this.orbit.target.z += (midX - pinch.midX) * panScale * Math.sin(this.orbit.theta);
        this.orbit.target.y += (midY - pinch.midY) * panScale;
        pinch.midX = midX;
        pinch.midY = midY;
        this.lastGesture = 'pinch';
        this.noteInput('move');
        this.updateCamera();
        return;
      }

      if (!this.pointer.active && !this.externalDrag) {
        if (inCanvas(event.clientX, event.clientY)) {
          this.noteInput('move');
          if (this.hoverHook) this.hoverHook(event);
        }
        return;
      }
      this.noteInput('move');
      this.moveDrag(event.clientX, event.clientY);
    }, true);

    /* --- plain mouse events, always bound --- */
    document.addEventListener('mousedown', (event) => {
      this.noteInput('mouse');
      if (this.forceInput === 'pointer') return;
      if (event.button !== 0 && event.button !== 1 && event.button !== 2) return;
      if (begin(event, 'mouse')) {
        if (!this.sawPointer) this.mousePathUsed = true;
        if (event.cancelable) event.preventDefault();
      }
    }, true);

    window.addEventListener('mousemove', (event) => {
      if (this.forceInput === 'pointer') return;
      if (!this.pointer.active && !this.externalDrag) {
        if (inCanvas(event.clientX, event.clientY)) {
          this.noteInput('move');
          if (this.hoverHook) this.hoverHook(event);
        }
        return;
      }
      this.noteInput('move');
      this.moveDrag(event.clientX, event.clientY);
    }, true);

    const finishMouse = () => {
      if (this.forceInput === 'pointer') return;
      this.endDrag();
      this.noteInput('mouse');
    };
    window.addEventListener('mouseup', finishMouse, true);

    /* --- touch events, for browsers without pointer events --- */
    const centre = (touches) => {
      const [a, b] = touches;
      return {
        x: (a.clientX + b.clientX) / 2,
        y: (a.clientY + b.clientY) / 2,
        distance: Math.hypot(a.clientX - b.clientX, a.clientY - b.clientY)
      };
    };
    let touchPinch = null;
    canvas.addEventListener('touchstart', (event) => {
      this.noteInput('touch');
      if (window.PointerEvent) return;
      if (event.touches.length >= 2) {
        this.endDrag();
        touchPinch = { ...centre(event.touches), radius: this.orbit.radius };
        return;
      }
      const touch = event.touches[0];
      this.startDrag(touch.clientX, touch.clientY, { pointerType: 'touch' });
      if (event.cancelable) event.preventDefault();
    }, { passive: false });

    canvas.addEventListener('touchmove', (event) => {
      this.noteInput('touch');
      if (window.PointerEvent) return;
      if (event.touches.length >= 2 && touchPinch) {
        const c = centre(event.touches);
        if (touchPinch.distance > 1 && c.distance > 1) {
          this.orbit.radius = Math.max(0.35, Math.min(14, touchPinch.radius * (touchPinch.distance / c.distance)));
        }
        const panScale = this.orbit.radius * 0.0016;
        this.orbit.target.x -= (c.x - touchPinch.x) * panScale * Math.cos(this.orbit.theta);
        this.orbit.target.z += (c.x - touchPinch.x) * panScale * Math.sin(this.orbit.theta);
        this.orbit.target.y += (c.y - touchPinch.y) * panScale;
        touchPinch.x = c.x;
        touchPinch.y = c.y;
        this.updateCamera();
      } else if (event.touches.length === 1) {
        const touch = event.touches[0];
        this.moveDrag(touch.clientX, touch.clientY);
      }
      if (event.cancelable) event.preventDefault();
    }, { passive: false });

    canvas.addEventListener('touchend', (event) => {
      this.noteInput('touch');
      if (window.PointerEvent) return;
      if (event.touches.length < 2) touchPinch = null;
      if (event.touches.length === 0) this.endDrag();
    });

    canvas.addEventListener('contextmenu', (event) => event.preventDefault());
    canvas.addEventListener('wheel', (event) => {
      this.noteInput('wheel');
      event.preventDefault();
      this.applyZoom(event.deltaY);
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

  /** Ask for a frame on the next animation tick. */
  invalidate() {
    this.needsRender = true;
  }

  render() {
    this.needsRender = false;
    this.frameCount += 1;
    this.renderer.render(this.scene, this.camera);
  }

  /**
   * Keep drawing: a camera move or a pose change only marks the view dirty, and
   * the next animation frame draws it. Without this the view only refreshed when
   * something else happened to call render, which made orbiting look broken.
   */
  startRenderLoop() {
    if (this.renderLoopStarted) return;
    this.renderLoopStarted = true;
    const tick = () => {
      if (this.needsRender && !document.hidden) this.render();
      requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
  }
}
