"""Run from kinexeno using python -m lab01a.model."""
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np
from . import config as c

OUT = Path(__file__).parent
ROOT = OUT.parent
SCENE = OUT/'scene.xml'


def check(m):
    assert m.nq == m.nv == m.nu == m.njnt == 4
    assert m.body('base_link').jntnum[0] == 0
    assert abs(m.body_mass.sum()-3.317735)<1e-6
    assert m.opt.timestep == c.DT and m.opt.integrator == mj.mjtIntegrator.mjINT_IMPLICITFAST
    # v0.1 Controller expects matching qpos, velocity and drive order.
    for i,name in enumerate(c.NAMES):
        j, a = m.joint(name), m.actuator(name+'_drive')
        assert j.id == j.qposadr[0] == j.dofadr[0] == a.id == a.trnid[0] == i
        assert j.type[0] == mj.mjtJoint.mjJNT_HINGE and j.limited[0] and a.forcelimited[0]
        np.testing.assert_allclose(j.axis,c.AXES[i])
        np.testing.assert_allclose(j.range,c.LIMITS[i])
        np.testing.assert_allclose(a.forcerange,[-c.TORQUE[i],c.TORQUE[i]])
        np.testing.assert_allclose(a.biasprm[1:3],[-c.KP[i],-c.KV[i]])
        assert a.gainprm[0] == c.KP[i] and a.gear[0] == 1


def build():
    source = ROOT/'stable.xml'
    base = mj.MjModel.from_xml_path(str(source))
    check(base)
    xml = ET.parse(source)
    assert base.nsite == 0 and base.nexclude == 1
    assert xml.find('contact/exclude').attrib == dict(body1='base_link',body2='waist_link')
    xml.find('compiler').set('meshdir','..')
    d = mj.MjData(base)
    mj.mj_forward(base,d)
    np.testing.assert_allclose(d.xpos[1:],np.outer(np.r_[0,c.Z.cumsum()],[0,0,1]))
    np.testing.assert_allclose(d.xmat,np.tile(np.eye(3).flatten(),(base.nbody,1)))
    wrist = 'wrist_gripper_link'
    body = xml.find(f".//body[@name='{wrist}']")
    for name,point in c.WORLD.items():
        local = d.body(wrist).xmat.reshape(3,3).T @ (point-d.body(wrist).xpos)
        print(name,local)
        ET.SubElement(body,'site',name=name,pos=' '.join(map(str,local)),size='.003',rgba='0 0 0 0')
    from .style import style
    style(xml)
    ET.indent(xml)
    xml.write(SCENE)
    m = mj.MjModel.from_xml_path(str(SCENE))
    check(m)
    for key in ('body_mass','body_pos','body_quat','body_ipos','body_iquat','body_inertia',
                'jnt_pos','jnt_axis','mesh_vert','mesh_face','exclude_signature'):
        np.testing.assert_array_equal(getattr(base,key),getattr(m,key))
    data = mj.MjData(m)
    for q in (np.zeros(4),[.3,.4,-.6,.8]):
        data.qpos[:] = q
        mj.mj_forward(m,data)
        w = data.body(wrist)
        for name,point in c.WORLD.items():
            s = data.site(name)
            np.testing.assert_allclose(s.xmat,w.xmat)
            np.testing.assert_allclose(w.xmat.reshape(3,3).T@(s.xpos-w.xpos),point-d.body(wrist).xpos,atol=1e-12)
        assert abs(np.linalg.norm(data.site('tcp').xpos-data.site('flange').xpos)-.07)<1e-12
    print('Frames and integrity PASS')


if __name__ == '__main__':
    build()

