# Robot Kinematics Studio

Forward and inverse kinematics for four arm types, a live 3D simulation, editable DH tables, and a PID position loop per joint with a measured step response. Type a target position, press Solve IK, and watch the arm move to it through its own control loops.

![Robot Kinematics Studio](screenshots/robot-spherical6.png)

Live: https://darkdevill1.github.io/robot-kinematics/

## What it does

- Eight arms: a 2-DOF planar arm, a 3-DOF articulated arm, a three axis SCARA, the four orderings of a four axis SCARA (PRRR, RPRR, RRPR, RRRP), and a 6-DOF arm with a spherical wrist.
- Forward kinematics from joint angles, in the standard Denavit-Hartenberg convention.
- Inverse kinematics from a target position, plus a target orientation for the 6-DOF arm. Closed-form solutions for all four arms, with a damped least-squares solver as a fallback.
- A PID position loop per joint on a joint model with inertia, friction, a load, torque limits, an encoder and a controller deadband. Turn it on and the sliders become setpoints.
- A step test per joint with rise time, overshoot, settling time and steady-state error measured from the trace.
- A load torque slider, so you can watch the loop fight a heavier disturbance.
- 3D view under full mouse control, and the arm itself can be dragged: grab the gripper and the arm follows the mouse through its inverse kinematics. Drag anywhere else to orbit, wheel to zoom, shift-drag or right-drag to pan, double click to reframe. Zoom in, zoom out, Fit and Reset buttons sit in the corner of the viewport. Joint axes, tool frame, tool trail and shadows. Top and side projections from the same joint positions.
- The same gestures on a touch screen: one finger orbits, two fingers pinch to zoom and slide to pan.
- A workspace envelope sampled from the joint limits, drawn as a wireframe in the 3D view and summarised in a table: outer radius, inner radius, height range, vertical span.
- A joint gains table with Kp, Ki and Kd editable in place, next to the loop parameters they imply: natural frequency, damping ratio and predicted overshoot.
- DH table per arm, editable: change a link length or an angle and the arm rebuilds and the camera reframes.

![PID loop and step response](screenshots/control.png)

## The robots

| Robot | Joints | Inverse kinematics |
| --- | --- | --- |
| Planar 2R | 2 revolute, one plane | Triangle (cosine rule), elbow up and elbow down |
| Articulated 3R | base yaw plus two revolute | Base angle from the target azimuth, then the same triangle in the radial plane |
| SCARA | 2 revolute plus 1 prismatic | Triangle in the XY plane, height straight from the target |
| SCARA RRRP | 3 revolute plus 1 prismatic, slide at the tool | Three link triangle with the tool direction held from the current pose, height from the slide |
| SCARA RRPR | 2 revolute, slide, tool roll | Two link triangle, height from the slide, roll free |
| SCARA RPRR | revolute, slide, revolute, tool roll | Two link triangle across joints 1 and 3, height from the slide |
| SCARA PRRR | slide as the base lift, then 3 revolute | Lift first, then the same three link triangle |
| 6R spherical wrist | 6 revolute | Wrist centre, then the first three joints from a triangle, then ZYZ angles for the wrist |

![Planar 2R](screenshots/robot-planar2r.png)
![Articulated 3R](screenshots/robot-articulated3.png)
![SCARA](screenshots/robot-scara.png)

## The SCARA family

A four axis SCARA is three revolute joints about vertical axes plus one prismatic
joint. The order of those four joints is a real design choice: it decides which
joints shape the planar chain, where the vertical slide sits, and how far the arm
reaches. All four orderings are in the app, each with its own DH table, joint
limits, closed form inverse kinematics, workspace sample and gains table.

| Ordering | Joints | Links (m) | Slide (m) | Reach | Height range |
| --- | --- | --- | --- | --- | --- |
| RRRP | R, R, R, P | 0.50, 0.40, 0.25 | at the tool, plus or minus 0.35 | 1.150 m | -0.350 to 0.350 m |
| RRPR | R, R, P, R | 0.50, 0.40, tool roll | under the wrist, plus or minus 0.35 | 0.900 m | -0.350 to 0.350 m |
| RPRR | R, P, R, R | 0.50, 0.30, tool roll | right after the base, plus or minus 0.35 | 0.800 m | -0.350 to 0.350 m |
| PRRR | P, R, R, R | 0.45, 0.35, 0.20 | the base lift, 0.05 to 0.75 | 1.000 m | 0.050 to 0.750 m |

The reach column is the outer radius the workspace sampler reports, and it follows
the links: RRRP puts three links in the plane, RRPR two plus a roll that moves
nothing, RPRR two shorter links, and PRRR three links on a base that lifts, so its
whole envelope sits above the floor.

The redundant joint. A three revolute planar chain has one more joint than a
position needs. The solver keeps the tool pointing where it pointed at the current
pose, pulls the target back along that direction by the last link, and solves the
remaining two link triangle in closed form. Change the pose and the branch changes
with it, which is what makes dragging the arm feel continuous.

### Worked examples

Each is also asserted in the test suite.

**RRRP** at q = (0, 30, -20, 0.1):

```
x = 0.50 + 0.40 cos30 + 0.25 cos10 = 0.5000 + 0.3464 + 0.2462 = 1.0926 m
y = 0.40 sin30 + 0.25 sin10        = 0.2000 + 0.0434        = 0.2434 m
z = 0.1 m
```

**RRPR** at q = (0, 30, 0.05, 0):

```
x = 0.50 + 0.40 cos30 = 0.8464 m
y = 0.40 sin30        = 0.2000 m
z = 0.05 m
```

**RPRR** at q = (0, 0.05, 30, 0):

```
x = 0.50 + 0.30 cos30 = 0.7598 m
y = 0.30 sin30        = 0.1500 m
z = 0.05 m
```

**PRRR** at q = (0.2, 0, 30, -20):

```
x = 0.45 + 0.35 cos30 + 0.20 cos10 = 0.4500 + 0.3031 + 0.1970 = 0.9501 m
y = 0.35 sin30 + 0.20 sin10        = 0.1750 + 0.0347        = 0.2097 m
z = 0.2 m
```


## Forward kinematics

Each link uses the standard (distal) Denavit-Hartenberg transform

```
A_i = Rz(theta_i) * Tz(d_i) * Tx(a_i) * Rx(alpha_i)
```

and the tool pose is the product `T = A_1 A_2 ... A_n`. For a revolute joint `theta_i = offset + q_i`; for a prismatic joint `d_i = offset + q_i`.

### Worked examples

These are the numbers the app shows for those joint values. They are also asserted in the test suite, so a change in the maths breaks the build instead of quietly changing the output.

**Planar 2R**, links 0.60 m and 0.45 m, at q1 = 30 deg, q2 = 45 deg:

```
x = 0.60 cos30 + 0.45 cos75 = 0.5196 + 0.1165 = 0.6361 m
y = 0.60 sin30 + 0.45 sin75 = 0.3000 + 0.4347 = 0.7347 m
z = 0
```

The app reports `x 0.636  y 0.735  z 0.000`.

**Articulated 3R**, base height 0.25 m, links 0.50 m and 0.40 m, at q1 = 0, q2 = 20 deg, q3 = -40 deg:

```
x = 0.50 cos20 + 0.40 cos(-20) = 0.4698 + 0.3759 = 0.8457 m
y = 0
z = 0.25 + 0.50 sin20 + 0.40 sin(-20) = 0.25 + 0.1710 - 0.1368 = 0.2842 m
```

The app reports `x 0.846  y 0.000  z 0.284`.

**SCARA**, links 0.50 m and 0.40 m, prismatic joint at 0.15 m, at q1 = 0, q2 = 30 deg:

```
x = 0.50 + 0.40 cos30 = 0.8464 m
y = 0.40 sin30          = 0.2000 m
z = 0.15 m
```

The app reports `x 0.846  y 0.200  z 0.150`.

**6R arm** at every joint zero. The shoulder sits at 0.35 m, the upper arm reaches 0.45 m along x, the forearm rises 0.40 m along z3, and the tool adds 0.10 m along z6:

```
elbow       = (0.45, 0, 0.35)
wrist centre= (0.45, 0, 0.75)
tool        = (0.45, 0, 0.85)
```

At q1 = 90 deg the whole arm rotates about the base axis, so the tool lands at `(0, 0.45, 0.85)`. The app reports both exactly.

## Inverse kinematics

**Two-link triangle.** For a planar two link arm with links `L1` and `L2` reaching a point at distance `r` and height `h`:

```
cos(q2) = (r^2 + h^2 - L1^2 - L2^2) / (2 L1 L2)
q1      = atan2(h, r) - atan2(L2 sin q2, L1 + L2 cos q2)
```

`q2 = +acos(...)` and `q2 = -acos(...)` are the elbow-down and elbow-up branches. If the cosine falls outside `[-1, 1]` the point is out of reach.

**Articulated 3R.** `q1 = atan2(y, x)`, then the same triangle in the radial plane with `r = sqrt(x^2 + y^2)` and `h = z - d1`. The mirrored solution (`q1 + pi` with a negative radius) covers targets behind the base.

**SCARA.** The same triangle in the XY plane, and `q3 = z` for the prismatic joint.

**6R with a spherical wrist.** The last three axes meet at one point, so the problem splits. First the wrist centre,

```
p_w = p - d6 * R * z_hat
```

then the first three joints solve the triangle in the radial plane using `a2` and `d4`, with `q3 = elbow - pi/2` because the third link frame is turned by -90 degrees. With `R03` from those three joints:

```
R36 = R03^T * R
q5  = acos(R36[2][2])
q4  = atan2(-R36[1][2], -R36[0][2])
q6  = atan2(-R36[2][1],  R36[2][0])
```

When `sin(q5)` is near zero the wrist is at a singularity: `q4` is set to zero and the rotation folds into `q6`.

Every analytic candidate is validated by running forward kinematics on it, filtered against the joint limits, and the branch closest to the current pose is applied, so the arm does not jump across its workspace. A damped least-squares solver on the geometric Jacobian takes over when no closed form validates, and the result line says which solver answered.

## Joint control

Each joint is driven by its own PID loop. The loop is not a perfect servo:

| Part | What it does |
| --- | --- |
| Plant | `J q'' = Kt u - b q' - friction - load`, integrated at 1 ms per step |
| Inertia, damping | 0.05 kg m^2, 0.35 N m s/rad |
| Coulomb friction | 0.06 N m, smooth tanh model |
| Load | 0.12 N m constant disturbance, standing in for gravity |
| Torque limit | 1.2 N m, so the command saturates at ±1 |
| Encoder | 12-bit, 2 pi / 4096 rad per count, so the measurement is quantised |
| Deadband | 0.0015 rad (0.09 deg); errors inside it are ignored by the integrator |
| Integral clamp | ±0.6 rad s, plus conditional anti-windup while the output saturates |
| Derivative | taken on the measurement, not the error, so a setpoint step has no derivative kick |

Default gains are Kp 30, Ki 6, Kd 1.5. With them, a 30 degree step on a joint gives:

```
rise time            0.21 s
overshoot            1.2 %
settling time        0.34 s   (2 percent band)
steady-state error   0.07 deg
```

The two experiments that show why each term is there:

- Set Ki to 0 and the constant load leaves a steady-state error of 0.16 deg, more than twice the error with integral action.
- Set Kd to 0 and the same step overshoots by 16 percent instead of 1.2 percent.

Press **Step test** to run one on the selected joint: the app moves the joint back 30 degrees, sets the new setpoint, records the trace at 5 ms intervals and reports the four numbers measured from that trace. Tune Kp, Ki and Kd live and run it again; **Apply to all joints** copies the gains you tuned to every joint.

## Workspace and gains tables

Two tables answer the questions a real cell leaves to guesswork: how far this arm
can reach, and what a gain set actually does.

### Workspace

The envelope is sampled, not hand-written. 6000 joint vectors are drawn from a
fixed pseudo-random sequence inside the joint limits, run through forward
kinematics, and reduced to the extremes:

- outer radius: the largest horizontal distance of the tool from the base axis;
- inner radius: the smallest, which is the hole in the middle of the reach;
- height range and vertical span: the lowest and highest tool z.

The sequence is fixed, so the table and the drawing agree from run to run and
between reloads. The 3D view draws the result as a wireframe cylinder: the outer
circle at the bottom and top of the travel, the inner circle when the arm has a
hole, and eight vertical ribs. The Workspace checkbox in the viewport turns it on
and off.

Values at the default limits, which are the numbers the table shows:

| Arm | Outer radius | Inner radius | Height range | Vertical span |
| --- | --- | --- | --- | --- |
| Planar 2R | 1.050 m | 0.175 m | 0.000 to 0.000 m | 0.000 m |
| Articulated 3R | 0.900 m | 0.000 m | -0.650 to 1.150 m | 1.800 m |
| SCARA | 0.900 m | 0.287 m | -0.350 to 0.350 m | 0.700 m |
| 6R spherical wrist | 0.946 m | 0.003 m | -0.597 to 1.296 m | 1.893 m |

The planar arm reaches 1.05 m because its links add up (0.60 + 0.45), and its inner
radius is 0.175 m rather than 0.15 m because the ±170 degree limits stop it folding
completely. Editing the DH table rebuilds the arm and re-samples the envelope.

### Joint gains

One row per joint. Kp, Ki and Kd are editable in the row; the last three columns
are computed from them and from the plant:

```
wn   = sqrt(Kp / J)
zeta = (b + Kd) / (2 sqrt(Kp J))
Mp   = 100 exp(-pi zeta / sqrt(1 - zeta^2))     percent
```

with J = 0.05 kg m^2 and b = 0.35 N m s/rad. For the default gains:

```
wn   = sqrt(30 / 0.05)                     = 24.49 rad/s
zeta = (0.35 + 1.5) / (2 sqrt(30 * 0.05))  = 1.85 / 2.4495 = 0.755
Mp   = 100 exp(-pi * 0.755 / 0.918)        = 2.7 percent
```

Those are the values in the table. The measured step test reports 1.2 percent
overshoot against 2.7 percent predicted, and that gap is expected: the formula is
the ideal second order loop, while the simulated joint adds encoder quantisation,
the controller deadband, Coulomb friction and a torque limit, all of which round
the peak off.

Two more rows worth checking by hand:

- Kd = 0 gives zeta = 0.143 and a predicted overshoot of 63.5 percent. The measured
  step overshoots by 16 percent, which is why the derivative term is there.
- Kp = 60 with the same Kd gives wn = 34.64 rad/s, zeta = 0.534 and a predicted
  overshoot of 13.7 percent: twice the stiffness, less damping, more overshoot.

Ki does not appear in either formula. It sets how fast the steady-state error is
taken out, not the shape of the first peak; its effect shows up in the settling
time and in the error column of the step test, not in the damping ratio. That is
also why the two experiments in the section above use Ki and Kd separately.

Clicking a row selects that joint for the step test, so the table and the plot stay
in step. The load torque slider feeds the same constant disturbance into every
joint: raise it with Ki at zero and the steady-state droop grows with it.

## Controls

The viewport takes the mouse directly, and the arm can be posed by hand.

| Gesture | What it does |
| --- | --- |
| Drag the gripper | Moves the tool to the pointer through inverse kinematics, clamped to the workspace |
| Drag anywhere else | Orbits the camera |
| Scroll wheel | Zooms |
| Shift-drag, middle-drag or right-drag | Pans the camera |
| Double click | Reframes the arm |
| One finger on a touch screen | Orbits |
| Two fingers | Pinch to zoom, slide to pan |
| Arrow keys | Orbit left, right, up, down |
| Plus and minus keys | Zoom in and out |
| Azimuth, elevation and zoom sliders | Set the camera without any dragging |

The cursor turns into a grab hand when it is over the gripper, so the handle is findable without reading the hint. Dragging the gripper writes the target position into the inverse kinematics fields as it moves, and if the PID loop is running the joints are driven to each new setpoint through their own loops rather than snapping.

The build tag in the top right of the page, and again in the footer, names the version that is loaded, so a stale cached bundle is visible at a glance. Asset URLs carry the same version, so a new release is fetched instead of being served from cache.

Input is handled defensively, because a drag is the one gesture a page can lose quietly.

- A drag starts on any pointerdown or mousedown whose position is over the canvas, whatever element the browser reports as the target. A transparent layer above the canvas therefore cannot swallow it.
- Pointer events and plain mouse events are both bound, all the time. Whichever family arrives drives the same drag code, and duplicates are harmless because a repeated move at the same coordinates produces no delta.
- Move and release are bound to the window, not the canvas, so a drag survives leaving the canvas, re-entering it, and releasing the button anywhere on the page. Nothing depends on pointer capture.
- Controls inside the viewport are excluded by element, so clicking zoom or Fit does not start a drag.
- Browsers without pointer events get touch handling: one finger orbits, two fingers pinch and pan.
- `?input=mouse` or `?input=pointer` on the URL forces one path, which separates a browser problem from a page problem in a single reload.

A small readout in the bottom right of the viewport shows, live: the input path in use, whether a drag is active, the element the last press landed on, the last delta applied, the gesture in progress, the pointer, mouse, move and wheel event counts, and the browser's user agent string. One screenshot of that line says whether the browser is delivering events, where the press landed, and whether the page is applying the movement.

## Tuning, units and your own arm

### The step test, bounded

A step is 30 degrees on a revolute joint and 0.1 m on a prismatic one, and the
target is clamped inside the joint limits, so the loop is never asked for a move
it cannot make. Joints now have end stops: if the plant tries to travel past a
limit the position is held there, and a non-finite position resets the loop to its
home pose instead of drawing the arm running away. The plot draws a fixed window
around the step, so a wild trace cannot stretch the axis until the useful part is a
flat line.

### Auto-tune

The loop is a second order system, so its gains follow from the plant rather than
from trial and error:

```
wn   = 20 rad/s                 (about a quarter second rise)
zeta = 1                        (no overshoot)
Kp   = J wn^2                   = 0.05 * 400           = 20
Kd   = 2 zeta wn J - b          = 2 * 20 * 0.05 - 0.35 = 1.65
Ki   = Kp / 5                   = 4
```

**Auto-tune** applies that to the selected joint and **Auto-tune all** applies it
to every joint. On the default plant the measured step is rise 0.24 s, overshoot
0.0 percent, settling 0.40 s, steady-state error 0.07 deg, which is close to the
hand set default of Kp 30, Ki 6, Kd 1.5 and much quicker than guessing.

### Your own arm

The Custom arm panel builds a four axis SCARA from numbers you type: the joint
order (RRRP, RRPR, RPRR, PRRR), three link lengths and the slide range. **Build arm
and run test** creates it, selects it, samples its workspace, builds its gains
table and starts a step test on the first joint, so one press answers whether your
dimensions work.

### Finding the workspace on demand

The workspace table is sampled at 6000 poses on every robot change. **Find
workspace (40k poses)** samples again with 40000, which tightens the inner and
outer radius, and redraws the wireframe with the result.

### Units

Lengths can be shown in metres, centimetres or millimetres, and angles in degrees
or radians, from the selectors above the DH table. The choice applies to the DH
table, the joint sliders and their readouts, the IK target, the tool readout and
the workspace table, and it is what you type in: pick cm and type 60 and the arm
uses 0.6 m.


## Running it

The app uses ES modules, so serve it over HTTP rather than opening the file:

```bash
python3 -m http.server 8000
```

Then open http://localhost:8000. Add `?robot=scara`, `?robot=spherical6`, `?robot=articulated3` or `?robot=planar2r` to open a specific arm.

Three.js r160 is vendored in `vendor/three.module.min.js`, so the page works offline. No build step, no package install, no network calls.

## Tests

```bash
node test/kinematics.test.js
node test/control.test.js
```

174 checks, no dependencies.

Kinematics (149):

- forward kinematics against the hand-worked examples above;
- the spherical wrist really is spherical: the last three axes meet at one point and the tool offset equals `d6`;
- 200 random poses per arm round-tripped through inverse kinematics, position error under `1e-9` m for the three simple arms and `1e-7` m plus `1e-6` rad for the 6R;
- every round trip solved by the closed form, never by the fallback, and inside the joint limits;
- the analytic Jacobian against finite differences for all four arms;
- the numeric solver converging from a deliberately bad seed;
- unreachable targets refused;
- Euler angle round trips and rotation matrix orthonormality;
- the workspace sampler against the link lengths: the planar outer radius equals 0.60 + 0.45, the SCARA height span equals the prismatic travel, the 6R envelope stays inside its links, and two runs of the sampler give identical numbers;
- the gain estimate against the closed forms for wn, zeta and the overshoot, and the expected direction when Kd is removed;
- the four SCARA orderings: a hand-worked forward kinematics example each, 200 random poses per ordering round-tripped through the closed form with error under 1e-9 m and no fallback to the numeric solver, and four different outer radii, so no ordering is a copy of another.

Control (25):

- encoder quantisation and torque saturation;
- the integrator clamps and stays put inside the deadband;
- the default loop meets the numbers quoted above;
- removing integral action leaves the load droop, removing derivative action multiplies the overshoot;
- the simulation is deterministic, and the metrics are checked against a synthetic first order response and a known second order overshoot.

## Limits

- Kinematics and joint control only. No dynamics coupling between links, no collision checking, no trajectory planning.
- Every joint uses the same plant parameters, so tuning transfers between joints but the model is not a specific motor.
- Gravity is modelled as a constant load torque, not as a function of the arm's pose.
- Editing the DH table changes the geometry but not the joint limits.
- The numeric IK fallback finds a solution, not necessarily the nearest one.
- Links are drawn as capsules between joint origins: readable, not a CAD model.
- The gripper drag works in a plane facing the camera, so the tool follows the pointer within that plane rather than in depth. Orbiting first picks the plane.
- The four SCARA orderings share one vertical slide axis, as real SCARA arms do. Their workspaces differ because the links differ, not because the slide points somewhere else.
- The workspace envelope is a sampled cylinder around the base axis, so it is the right shape for these four arms but would need the full point cloud for an arm with a non-convex reach, such as a wrist that can fold behind its own shoulder.
- Auto-tune assumes the plant values in the panel. If you edit the plant, the gains it gives are only as good as those numbers.
- The gain columns are a second order estimate of one joint on its own. They ignore the coupling between joints, which the plant also ignores.

## Project structure

```
index.html              interface
assets/robots.js        DH tables, limits, presets for the four arms
assets/kinematics.js    transforms, FK, analytic IK, numeric IK, Jacobian, workspace sampling, gain estimate
assets/control.js       joint plant, PID, step response metrics
assets/scene3d.js       Three.js view, lighting, shadows, mouse orbit/zoom/pan, trail, workspace wireframe
assets/views2d.js       top and side projections
assets/plot.js          step response plot
assets/app.js           interface wiring
test/kinematics.test.js kinematics tests
test/control.test.js    control tests
vendor/                 three.js r160 (MIT)
screenshots/            interface screenshots
```

## Credits

Three.js r160, MIT licence, vendored for offline use.
