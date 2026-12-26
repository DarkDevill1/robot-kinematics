# Robot Kinematics Studio

Forward and inverse kinematics for four arm types, a live 3D simulation, editable DH tables, and a PID position loop per joint with a measured step response. Type a target position, press Solve IK, and watch the arm move to it through its own control loops.

![Robot Kinematics Studio](screenshots/robot-spherical6.png)

Live: https://darkdevill1.github.io/robot-kinematics/

## What it does

- Four arms: a 2-DOF planar arm, a 3-DOF articulated arm, a SCARA arm (two revolute plus a prismatic Z), and a 6-DOF arm with a spherical wrist.
- Forward kinematics from joint angles, in the standard Denavit-Hartenberg convention.
- Inverse kinematics from a target position, plus a target orientation for the 6-DOF arm. Closed-form solutions for all four arms, with a damped least-squares solver as a fallback.
- A PID position loop per joint on a joint model with inertia, friction, a load, torque limits, an encoder and a controller deadband. Turn it on and the sliders become setpoints.
- A step test per joint with rise time, overshoot, settling time and steady-state error measured from the trace.
- 3D view with orbit controls, joint axes, tool frame, tool trail and shadows. Top and side projections from the same joint positions.
- DH table per arm, editable: change a link length or an angle and the arm rebuilds and the camera reframes.

![PID loop and step response](screenshots/control.png)

## The robots

| Robot | Joints | Inverse kinematics |
| --- | --- | --- |
| Planar 2R | 2 revolute, one plane | Triangle (cosine rule), elbow up and elbow down |
| Articulated 3R | base yaw plus two revolute | Base angle from the target azimuth, then the same triangle in the radial plane |
| SCARA | 2 revolute plus 1 prismatic | Triangle in the XY plane, height straight from the target |
| 6R spherical wrist | 6 revolute | Wrist centre, then the first three joints from a triangle, then ZYZ angles for the wrist |

![Planar 2R](screenshots/robot-planar2r.png)
![Articulated 3R](screenshots/robot-articulated3.png)
![SCARA](screenshots/robot-scara.png)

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

123 checks, no dependencies.

Kinematics (98):

- forward kinematics against the hand-worked examples above;
- the spherical wrist really is spherical: the last three axes meet at one point and the tool offset equals `d6`;
- 200 random poses per arm round-tripped through inverse kinematics, position error under `1e-9` m for the three simple arms and `1e-7` m plus `1e-6` rad for the 6R;
- every round trip solved by the closed form, never by the fallback, and inside the joint limits;
- the analytic Jacobian against finite differences for all four arms;
- the numeric solver converging from a deliberately bad seed;
- unreachable targets refused;
- Euler angle round trips and rotation matrix orthonormality.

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

## Project structure

```
index.html              interface
assets/robots.js        DH tables, limits, presets for the four arms
assets/kinematics.js    transforms, FK, analytic IK, numeric IK, Jacobian
assets/control.js       joint plant, PID, step response metrics
assets/scene3d.js       Three.js view, lighting, shadows, orbit controls, trail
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
