# KineXeno simulation

Run from this directory using Simulation/.venv (MuJoCo 4.2.0).

    ..\..\.venv\Scripts\python.exe launch.py
    ..\..\.venv\Scripts\python.exe launch.py 30 30 -20 15
    ..\..\.venv\Scripts\python.exe validate.py
    ..\..\.venv\Scripts\python.exe validate.py --smooth

Original scene.xml includes only robot.xml. Both remain the baseline. build.py regenerates stable.xml from robot.xml. The corrected actuator order is J1 through J4 (original order J3, J2, J1, J4). Python accepts degrees and MJCF uses radians. launch.py drives the references continuously from a zero start. Direct XML use provides PD alone and will exhibit gravity sag away from vertical.

|Joint|Local axis|Degrees|Original kp, kv|New kp, kv|Torque cap Nm|
|---|---|---|---|---|---|
|Waist|-Z|-135 to 135|60, 3|8, 0.25|6.20|
|Shoulder|+X|-45 to 90|100, 5|140, 6|8.82|
|Elbow|+X|-90 to 90|40, 2|55, 1.7|3.53|
|Wrist|+X|-90 to 90|12, 0.5|10, 0.22|0.61|

Gains are Nm/rad and Nm s/rad. J1 was exported at +/-45 degrees. The wider requested range needs physical verification. Control limits can clip the gravity offset near joint endpoints. Motor limits are from the export, without independent hardware verification.

## Diagnosis

The fixed-base model weighs 3.3177354 kg. All five sets of principal moments are positive and obey triangle inequalities. Export inertial validation passed 105 rows. The warning concerns an empty mesh manifest. All nine referenced meshes compile. Collision shapes include a base box, three simplified meshes and a 589968-face wrist mesh with the same face count as its visual counterpart. Only the base and waist collide at home, with 49 mm penetration. Excluding this adjacent pair avoids spurious constraint forces while leaving other contacts enabled.

See results.txt for 3 s zero-command trials with original gains unless indicated. Peak speed over the final half second remained 11.39 rad/s without contacts versus 11.68 originally. Gravity demand at home peaks at 0.00126 Nm. Zero gravity leaves exact rest unchanged but a 1 microradian elbow perturbation restores oscillation. Euler at 1 ms still oscillates, Euler at 0.25 ms and implicitfast at 2 ms settle. This isolates a numerical instability in explicit actuator velocity feedback on low-inertia coupled joints. Torque clipping sustains bounded oscillation. The corrected model uses implicitfast at 1 ms for additional resolution.

## Response tests

Each column shows the driven joint in a separate trial. Error is requested angle minus measured angle. steps.png uses abrupt targets. smooth.png uses the same requested steps with quintic reference shaping inside the command path. Settling requires all four joints within 0.2 degrees through the end of the trial. results.txt and smooth.txt include maximum motion of idle axes and two simultaneous moves. Tests cover the listed unloaded poses only. The launcher uses smooth moves to reduce transient coupling and computes static gravity compensation through the torque-limited servos.
