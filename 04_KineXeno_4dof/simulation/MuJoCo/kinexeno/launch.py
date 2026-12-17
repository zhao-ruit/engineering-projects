"""Run from this folder. Optional arguments are J1 through J4 in degrees."""
import argparse
from pathlib import Path
import time
import mujoco as mj
import numpy as np


def reference(target, elapsed):
    # Quintic rest-to-rest move from the initial zero pose.
    duration = max(.45, np.sqrt(np.max(abs(target)) * 5.78 / 9),
                   np.max(abs(target)) * 1.875 / 1.6)
    u = np.clip(elapsed / duration, 0, 1)
    return target * (u**3 * (10 + u * (-15 + 6*u)))


class Controller:
    def __init__(self, model):
        self.model = model
        self.static = mj.MjData(model)
        self.gravity = np.zeros(model.nv)

    def step(self, data, target):
        # Evaluate gravity at the current pose with zero velocity.
        m, s = self.model, self.static
        s.qpos[:] = data.qpos
        mj.mj_kinematics(m, s)
        mj.mj_comPos(m, s)
        mj.mj_comVel(m, s)
        mj.mj_rne(m, s, 0, self.gravity)
        # Bias the servo reference so gravity counts against motor limits.
        data.ctrl[:] = target + self.gravity / m.actuator_gainprm[:, 0]
        mj.mj_step(m, data)


if __name__ == '__main__':
    import mujoco.viewer
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('degrees', nargs='*', type=float)
    target = np.radians(parser.parse_args().degrees or [0]*4)
    m = mj.MjModel.from_xml_path(str(Path(__file__).with_name('stable.xml')))
    if target.shape != (4,) or not np.all((target >= m.jnt_range[:,0]) & (target <= m.jnt_range[:,1])):
        parser.error('Supply four in-range angles in degrees')
    d = mj.MjData(m)
    controller = Controller(m)
    with mujoco.viewer.launch_passive(m, d) as viewer:
        viewer.opt.geomgroup[3] = 0
        while viewer.is_running():
            start = time.perf_counter()
            with viewer.lock():
                for _ in range(10):
                    controller.step(d, reference(target, d.time))
            viewer.sync()
            time.sleep(max(0, 10*m.opt.timestep - (time.perf_counter()-start)))

