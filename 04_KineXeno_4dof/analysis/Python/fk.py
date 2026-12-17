"""XENO Arm forward kinematics. Distances: mm; internal angles: radians.

World: +X forward, +Y left, +Z up. Zero pose is upright.
J1 rotates about +Z. J2/J3/J4 rotate about their local +Y axes,
so positive pitch bends the upright arm forward. Each link extends along
its local +Z axis; the nominal endpoint frame uses the same convention.
No motor or hardware communication is performed here.
"""

import argparse
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ArmParameters:
    base_height: float = 212.0
    upper_arm: float = 150.0
    forearm: float = 130.0
    tool_offset: float = 60.0
    joint_limits_deg: tuple = ((-135, 135), (-45, 90), (-90, 90), (-90, 90))

    def __post_init__(self):
        lengths = np.asarray(
            [self.base_height, self.upper_arm, self.forearm, self.tool_offset],
            dtype=float,
        )
        if not np.all(np.isfinite(lengths)) or np.any(lengths <= 0):
            raise ValueError("All dimensions must be finite and positive (mm).")
        limits = np.asarray(self.joint_limits_deg, dtype=float)
        if (limits.shape != (4, 2) or not np.all(np.isfinite(limits))
                or np.any(limits[:, 0] > limits[:, 1])):
            raise ValueError("Joint limits must contain four finite (min, max) pairs.")


def forward_kinematics(joint_angles, parameters=None, *, degrees=False):
    """Return the 4x4 world-to-nominal-endpoint pose for [J1,J2,J3,J4].

    The translation column is the endpoint position in mm. Rotation columns
    are the endpoint frame's axes expressed in world coordinates. Input
    angles default to radians; use degrees=True for degree inputs.
    Joint limits are enforced. This does not check collisions or stability.
    """
    parameters = parameters if parameters is not None else ArmParameters()
    angles = np.asarray(joint_angles, dtype=float)
    if angles.shape != (4,) or not np.all(np.isfinite(angles)):
        raise ValueError("Provide exactly four finite joint angles.")
    q = np.deg2rad(angles) if degrees else angles
    limits = np.deg2rad(np.asarray(parameters.joint_limits_deg, dtype=float))
    for index, (angle, (lower, upper)) in enumerate(zip(q, limits), start=1):
        if angle < lower or angle > upper:
            raise ValueError(f"J{index} is outside its configured joint limits.")

    # Short names keep the matrices close to standard textbook notation.
    q1, q2, q3, q4 = q
    c1, s1 = np.cos(q1), np.sin(q1)
    c2, s2 = np.cos(q2), np.sin(q2)
    c3, s3 = np.cos(q3), np.sin(q3)
    c4, s4 = np.cos(q4), np.sin(q4)
    h = parameters.base_height
    L1 = parameters.upper_arm
    L2 = parameters.forearm
    L3 = parameters.tool_offset

    # Tij expresses frame j in frame i. Frames:
    # 0: world; 1: shoulder before J2; 2: shoulder after J2;
    # 3: elbow after J3; 4: wrist after J4; 5: nominal endpoint.
    # In NumPy, @ is matrix multiplication (MATLAB's *).

    # T01 = Rz(q1) @ Tz(h): base yaw and shoulder height.
    T01 = np.array([
        [c1, -s1, 0, 0],
        [s1,  c1, 0, 0],
        [ 0,   0, 1, h],
        [ 0,   0, 0, 1],
    ])

    # T12 = Ry(q2): shoulder pitch.
    T12 = np.array([
        [ c2, 0, s2, 0],
        [  0, 1,  0, 0],
        [-s2, 0, c2, 0],
        [  0, 0,  0, 1],
    ])

    # T23 = Tz(L1) @ Ry(q3): upper arm, then elbow pitch.
    T23 = np.array([
        [ c3, 0, s3,  0],
        [  0, 1,  0,  0],
        [-s3, 0, c3, L1],
        [  0, 0,  0,  1],
    ])

    # T34 = Tz(L2) @ Ry(q4): forearm, then wrist pitch.
    T34 = np.array([
        [ c4, 0, s4,  0],
        [  0, 1,  0,  0],
        [-s4, 0, c4, L2],
        [  0, 0,  0,  1],
    ])

    # T45 = Tz(L3): wrist to nominal endpoint.
    T45 = np.array([
        [1, 0, 0,  0],
        [0, 1, 0,  0],
        [0, 0, 1, L3],
        [0, 0, 0,  1],
    ])

    # Cumulative transforms: each frame expressed in world coordinates.
    T02 = T01 @ T12
    T03 = T02 @ T23
    T04 = T03 @ T34
    T05 = T04 @ T45
    return T05


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("angles", nargs=4, type=float, metavar="DEG",
                        help="J1 J2 J3 J4 angles in degrees")
    parser.add_argument("--base-height", type=float, default=212)
    parser.add_argument("--upper-arm", type=float, default=150)
    parser.add_argument("--forearm", type=float, default=130)
    parser.add_argument("--tool-offset", type=float, default=60)
    args = parser.parse_args()
    try:
        parameters = ArmParameters(args.base_height, args.upper_arm,
                                   args.forearm, args.tool_offset)
        pose = forward_kinematics(args.angles, parameters, degrees=True)
    except ValueError as error:
        parser.error(str(error))
    with np.printoptions(precision=3, suppress=True):
        print("Nominal endpoint [x, y, z] (mm):", pose[:3, 3])
        print("Homogeneous transform:")
        print(pose)


if __name__ == "__main__":
    main()
