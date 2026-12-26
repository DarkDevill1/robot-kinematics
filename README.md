# Robot Kinematics Studio

Forward and inverse kinematics for four arm types, with a live 3D simulation, 2D projections, editable DH tables and the maths written out. Type a target position, press Solve IK, and watch the arm move to it.

![Robot Kinematics Studio](screenshots/app.png)

Live: https://darkdevill1.github.io/robot-kinematics/

## What it does

- Four arms: a 2-DOF planar arm, a 3-DOF articulated arm, a SCARA arm (two revolute plus a prismatic Z), and a 6-DOF arm with a spherical wrist.
- Forward kinematics from joint angles, in the standard Denavit-Hartenberg convention.
- Inverse kinematics from a target position, plus a target orientation for the 6-DOF arm. Closed-form solutions for all four arms, with a damped least-squares solver as a fallback.
- Joint sliders with limits, presets, and smooth animated motion.
- 3D view with orbit controls, joint axes, the tool frame and the tool trail.
- Top and side projections drawn from the same joint positions.
- DH table per arm, editable: change a link length or an angle and the arm rebuilds.

![SCARA arm](screenshots/scara.png)

## The robots

| Robot | Joints | Inverse kinematics |
| --- | --- | --- |
| Planar 2R | 2 revolute, one plane | Triangle (cosine rule), elbow up and elbow down |
| Articulated 3R | base yaw plus two revolute | Base angle from the target azimuth, then the same triangle in the radial plane |
| SCARA | 2 revolute plus 1 prismatic | Triangle in the XY plane, height straight from the target |
| 6R spherical wrist | 6 revolute | Wrist centre, then the first three joints from a triangle, then ZYZ angles for the wrist |

## Forward kinematics

Each link uses the standard (distal) Denavit-Hartenberg transform

```
A_i = Rz(theta_i) * Tz(d_i) * Tx(a_i) * Rx(alpha_i)
```

and the tool pose is the product `T = A_1 A_2 ... A_n`. For a revolute joint `theta_i = offset + q_i`; for a prismatic joint `d_i = offset + q_i`. The 6-DOF arm's table:

| i | a | alpha | d |
| --- | --- | --- | --- |
| 1 | 0 | 90 deg | 0.35 |
| 2 | 0.45 | 0 | 0 |
| 3 | 0 | -90 deg | 0 |
| 4 | 0 | 90 deg | 0.40 |
| 5 | 0 | -90 deg | 0 |
| 6 | 0 | 0 | 0.10 |

With every joint at zero the tool sits at `(0.45, 0, 0.85)`: the upper arm reaches 0.45 m along x from the shoulder at 0.35 m height, the forearm rises 0.40 m to the wrist centre, and the tool adds its last 0.10 m.

## Inverse kinematics

**Two-link triangle.** For a planar two link arm with links `L1` and `L2` reaching a point at distance `r` and height `h`:

```
cos(q2) = (r^2 + h^2 - L1^2 - L2^2) / (2 L1 L2)
q1      = atan2(h, r) - atan2(L2 sin q2, L1 + L2 cos q2)
```

`q2 = +acos(...)` and `q2 = -acos(...)` are the elbow-down and elbow-up branches. If the cosine falls outside `[-1, 1]` the point is out of reach.

**Articulated 3R.** The base angle comes straight from the target azimuth, `q1 = atan2(y, x)`, and the remaining two joints solve the triangle in the radial plane with `r = sqrt(x^2 + y^2)` and `h = z - d1`. The mirrored solution (`q1 + pi` with a negative radius) covers targets behind the base.

**SCARA.** The same triangle in the XY plane for the two revolute joints, and `q3 = z` for the prismatic joint.

**6R with a spherical wrist.** Because the last three axes meet at one point, the problem splits in two. First the wrist centre,

```
p_w = p - d6 * R * z_hat
```

then the first three joints solve the triangle in the radial plane using `a2` and `d4`, with `q3 = elbow - pi/2` because the third link frame is turned by -90 degrees. With `R03` from those three joints, the wrist rotation is

```
R36 = R03^T * R
q5  = acos(R36[2][2])
q4  = atan2(-R36[1][2], -R36[0][2])
q6  = atan2(-R36[2][1],  R36[2][0])
```

and when `sin(q5)` is near zero the wrist is at a singularity: `q4` is set to zero and the rotation is folded into `q6`.

Every analytic candidate is then checked by running forward kinematics on it, filtered against the joint limits, and the one closest to the current pose is applied, so the arm does not jump across its workspace for no reason. The other branches are reported in the result line.

**Numeric fallback.** When no analytic candidate validates (an edited DH table, or an orientation the closed form cannot reach), the app runs damped least squares on the geometric Jacobian, with a length scale so that metres and radians weigh the same, joint clamping at every step, and a few restarts from different seeds. The result line says which solver answered.

## Running it

The app uses ES modules, so it needs to be served over HTTP rather than opened as a file:

```bash
python3 -m http.server 8000
```

Then open http://localhost:8000.

Three.js r160 is vendored in `vendor/three.module.min.js`, so the page works offline. No build step, no package install, no network calls.

## Tests

```bash
node test/kinematics.test.js
```

93 checks, no dependencies:

- forward kinematics against hand-computed poses for each arm;
- the spherical wrist really is spherical: the last three axes meet at one point and the tool offset equals `d6`;
- 200 random poses per arm round-tripped through inverse kinematics, with position error under `1e-9` m for the three simple arms and `1e-7` m plus `1e-6` rad for the 6R;
- every round trip solved by the closed form, never by the fallback, and inside the joint limits;
- the analytic Jacobian against finite differences for all four arms;
- the numeric solver converging from a deliberately bad seed;
- unreachable targets refused rather than answered with nonsense;
- Euler angle round trips and rotation matrix orthonormality.

## Limits

- Kinematics only. No dynamics, no inertia, no torques, no trajectory planning or collision checking.
- Editing the DH table changes the geometry but not the joint limits; the limits stay those of the original arm.
- The numeric fallback finds a solution, not necessarily the closest one to the current pose.
- The 3D view draws links as capsules between joint origins, which is readable but not a CAD model.
- Workspace boundary checks are limited to the reach ring and the joint limits.

## Project structure

```
index.html              interface
assets/robots.js        DH tables, limits, presets for the four arms
assets/kinematics.js    transforms, FK, analytic IK, numeric IK, Jacobian
assets/scene3d.js       Three.js view, orbit controls, trail
assets/views2d.js       top and side projections
assets/app.js           interface wiring
test/kinematics.test.js the test suite
vendor/                 three.js r160 (MIT)
screenshots/            interface screenshots
```

## Credits

Three.js r160, MIT licence, vendored for offline use.
