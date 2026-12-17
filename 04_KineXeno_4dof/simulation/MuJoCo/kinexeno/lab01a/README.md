# KineXeno v0.2.0 | Lab 01A

A four-axis, unloaded TCP transfer in MuJoCo. The 12 s cycle saved 6 s and raised peak TCP error from 1.79 to 2.72 mm. Both stayed below the preliminary 5 mm target.

![Robot with commanded transfer and TCP axes](path.png)

## Reproduce

Run in Simulation/MuJoCo/kinexeno with the existing Python 3.12.10 environment. Tested with MuJoCo 4.2.0, NumPy 2.5.5, Matplotlib 3.11.2 and Pillow 13.0.0. Keep ../stable.xml, ../launch.py and ../assets relative to this README.

~~~powershell
$py = '..\..\.venv\Scripts\python.exe'
& $py -m lab01a.model
& $py -m lab01a.verify
& $py -m lab01a.sim
& $py -m lab01a.render
& $py -m lab01a.figures
& $py -m lab01a.render --view
~~~

The last command is optional live playback. Offscreen rendering uses the logged 18 s states at 3 s ([hero](hero.png)) and 12 s (above, RGB = local XYZ). The v0.1 launcher remains available via `& $py launch.py`.

## Geometry and tests

The fixed-base 3.317735 kg model retains all CAD links, meshes, inertias, four hinges and four drives. Zero-pose parent Z offsets of 127, 85, 150 and 130 mm put J4 at world Z = 492 mm. The fixed base, export origin and identity zero rotations support CAD/world alignment. The supplied flange and TCP points at world Z = 552 and 622 mm yield local +Z offsets of 60 and 130 mm by inverse wrist transform. X and Y are zero. Both sites follow the rigid wrist. Parallel site axes are assumed. The TCP is a nominal grasp center.

J1 rotates about -Z. J2 through J4 rotate about local +X. Tool rotation is Rz(-J1) Rx(J2+J3+J4). IK selects the nearest valid elbow and signed radial branch for XYZ and unwrapped pitch. Arbitrary 6D orientation is unavailable.

| Numerical test | Result |
|---|---|
| 256 joint samples (seed 1201), zero and bent | Max FK discrepancy 2.38e-13 mm and 5.10e-14 deg |
| FK to IK round trips | Max 1.12e-13 mm and 2.55e-14 deg pitch |
| Central difference Jacobian, step 1e-6 rad | Max absolute entry error 7.49e-10 in SI |
| Limit boundaries, singularity and unreachable target tests | Passed |
| Workspace, seed 1202 | 4,987 of 5,000 geometric samples contact-free, 13 rejected |
| Selected path | No singular samples or limit violations, max step 0.000452 rad, minimum sampled nonadjacent collision distance 43.92 mm |

[Workspace and path](workspace.png) · [Tracking and torque](tracking.png)

Start at rest above A. Descend 50 mm, lift, transfer 90 mm, descend at B, retract and return. A and B are (-45,-300,350) and (45,-300,350) mm. Each straight segment uses the same quintic time law, sampled at 1 ms with continuous IK and 90 deg pitch. No home-to-start move, grasp or payload is simulated.

| Cycle | TCP RMS / peak mm | Peak actual J1-J4 rad/s | Peak torque use | Saturated samples / contacts |
|---|---|---|---|---|
| [18 s](run_18s.csv) | 0.884 / 1.785 | 0.188 / 0.054 / 0.301 / 0.257 | 31.14% | 0 / 0 |
| [12 s](run_12s.csv) | 1.337 / 2.725 | 0.284 / 0.081 / 0.451 / 0.385 | 31.26% | 0 / 0 |

The original PD controller applies gravity compensation through bounded servo references. MuJoCo integrates with implicitfast at 1 ms. CSV rows use pre-step time, desired and simulated J1-J4 angles and derivatives, TCP XYZ, applied torques, contacts, saturation count and Euclidean TCP error. Desired derivatives use numerical differences. Simulated acceleration is MuJoCo qacc. Units are s, rad, m and Nm.

## Limits of the evidence

Collision checks retain the base-waist exclusion for the known proxy overlap and normal adjacent-link filtering. The visual floor and markers never collide. Workspace samples include below-floor poses. Clearance applies to sampled model shapes only. The wider stable J1 range needs physical verification.

[Configuration](config.py) separates CAD dimensions, stable gains and provisional speed and torque bounds from hardware references. NEMA 17 models, TB6600-type driver labels 2/2.2 (possibly A), 12 V behavior, torque-speed curves, rotor inertia, efficiency and physical precision remain unverified. The simulated feedback loop does not characterize open-loop stepper performance.

For future STEP/DIR conversion, subtract calibrated home angles, divide by the output increments (0.015, 0.015, 0.0375, 0.075 deg), round absolute counts and difference consecutive counts. Sign determines direction after polarity calibration. Pulse timing, acceleration, clearances and missed steps require separate validation. No hardware was connected. Confirm mesh redistribution rights before publication. No explicit asset license was located.
