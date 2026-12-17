"""Numerical kinematics gate. Samples are joint-limit valid, before collision filtering."""
import mujoco as mj
import numpy as np

from .config import LIMITS, NAMES, WORLD
from .kinematics import fk, ik, jacobian, singular, valid
from .model import SCENE, check


def task(q):
    return np.r_[fk(q)[0], q[1:].sum()]


def verify():
    m = mj.MjModel.from_xml_path(str(SCENE))
    check(m)
    d = mj.MjData(m)
    zero = np.zeros(4)
    bent = np.radians([20, 35, -25, 30])
    assert singular(zero) and singular([0., .5, 0., .3]) and not singular(bent)
    for bound, direction in zip(LIMITS.T, (-1, 1)):
        assert valid(bound)
        for axis in np.eye(4):
            assert not valid(bound + direction * axis * .001)
    with np.testing.assert_raises(ValueError):
        ik(np.array([1., 0., 1.]), 0., zero)

    samples = np.random.default_rng(1201).uniform(*LIMITS.T, (256, 4))
    poses = np.vstack([zero, bent, samples])
    errors = []
    h = 1e-6
    for q in poses:
        for name, angle in zip(NAMES, q):
            d.joint(name).qpos[0] = angle
        mj.mj_forward(m, d)
        xyz, rot = fk(q)
        delta = d.site('tcp').xmat.reshape(3, 3).T @ rot
        # Chordal distance is well-conditioned even near zero angle.
        angle = 2*np.arcsin(np.clip(np.linalg.norm(delta-np.eye(3))/np.sqrt(8), 0, 1))
        flange = xyz + rot @ (WORLD['flange'] - WORLD['tcp'])
        dist = max(np.linalg.norm(d.site('tcp').xpos-xyz),
                   np.linalg.norm(d.site('flange').xpos-flange))
        pitch = q[1:].sum()
        solution = ik(xyz, pitch, q)
        assert valid(solution)
        residual = task(solution) - task(q)
        fd = np.column_stack([(task(q+e)-task(q-e))/(2*h) for e in h*np.eye(4)])
        errors.append([1000*dist, np.degrees(angle), 1000*np.linalg.norm(residual[:3]),
                       abs(np.degrees(residual[3])), np.max(abs(fd-jacobian(q))),
                       np.max(abs(solution-q))])

    peak = np.max(errors, axis=0)
    print(len(poses), 'poses. Max FK mm/deg, IK mm/deg, Jacobian SI, branch rad', peak)
    assert np.all(peak <= [.1, .1, 1., .1, 1e-7, 1e-6])


if __name__ == '__main__':
    verify()
