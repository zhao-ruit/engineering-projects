"""Render logged 18 s poses, or play live dynamics with --view."""
import sys
import mujoco as mj
import numpy as np
from PIL import Image
from .model import SCENE, OUT, check
from .sim import track
from .trajectory import plan, DURATIONS


def camera(cam, opt, path):
    cam.lookat[:] = [0,-.15,.235]
    cam.distance = 1.04 if path else 1.03
    cam.azimuth = 56 if path else 16
    cam.elevation = -22 if path else -24
    opt.geomgroup[3] = 0
    opt.sitegroup[4] = int(path)


def main():
    m = mj.MjModel.from_xml_path(str(SCENE))
    check(m)
    if '--view' in sys.argv:
        from mujoco import viewer
        path = plan(DURATIONS[0])
        data = mj.MjData(m)
        data.qpos[:] = path[2][0]
        with viewer.launch_passive(m, data) as window:
            camera(window.cam,window.opt,True)
            track(m,path,window,data)
        return
    log = np.loadtxt(OUT/'run_18s.csv',delimiter=',',skiprows=1)
    d = mj.MjData(m)
    with mj.Renderer(m, height=1440,width=1920) as renderer:
        for name,row in [('hero',3000),('path',12000)]:
            d.qpos[:] = log[row,16:20]
            mj.mj_forward(m,d)
            np.testing.assert_allclose(d.site('tcp').xpos,log[row,28:31],atol=1e-8)
            cam,opt = mj.MjvCamera(),mj.MjvOption()
            camera(cam,opt,name=='path')
            renderer.update_scene(d,camera=cam,scene_option=opt)
            if name == "path":
                tcp = d.site("tcp")
                for axis, color in zip(tcp.xmat.reshape(3,3).T, np.eye(3)):
                    scene = renderer.scene
                    arrow = scene.geoms[scene.ngeom]
                    mj.mjv_initGeom(arrow,mj.mjtGeom.mjGEOM_ARROW,np.zeros(3),tcp.xpos,
                                    np.eye(3).flatten(),np.r_[.15+.7*color,1.].astype(np.float32))
                    mj.mjv_connector(arrow,mj.mjtGeom.mjGEOM_ARROW,.0025,tcp.xpos,tcp.xpos+.065*axis)
                    scene.ngeom += 1
            Image.fromarray(renderer.render()).save(OUT/(name+'.png'))


if __name__ == '__main__':
    main()


