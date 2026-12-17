"""Collision screening and closed-loop simulation."""
import itertools
import mujoco as mj
import numpy as np
from launch import Controller
from .config import DT, LIMITS, NAMES, SPEED, TORQUE
from .model import SCENE, OUT, check
from .trajectory import plan, DURATIONS


def workspace(m):
    d = mj.MjData(m)
    cloud = []
    for q in np.random.default_rng(1202).uniform(*LIMITS.T,(5000,4)):
        d.qpos[:] = q
        mj.mj_forward(m,d)
        cloud.append([*d.site('tcp').xpos,d.ncon==0])
    cloud = np.array(cloud)
    print('Workspace contact-free',int(sum(cloud[:,3])),len(cloud))
    return cloud


def screen(m,path):
    _,xyz,q,v,_ = path
    d = mj.MjData(m)
    # Serial chain, adjacent links filtered by MuJoCo or base-waist exclusion.
    ids = np.flatnonzero(m.geom_contype)
    assert len(ids)==5
    pairs = [(a,b) for a,b in itertools.combinations(ids,2)
             if m.geom_bodyid[b]-m.geom_bodyid[a]>1]
    gap = 1.
    for target,p in zip(q,xyz):
        d.qpos[:] = target
        mj.mj_forward(m,d)
        assert not d.ncon and np.linalg.norm(d.site('tcp').xpos-p)<1e-9
        for a,b in pairs:
            gap = min(gap,mj.mj_geomDistance(m,d,a,b,1.,None))
    print('Min nonadjacent gap m',gap,'max speeds',abs(v).max(0),'max increment',abs(np.diff(q,axis=0)).max())
    assert gap>0


def track(m,path,viewer=None,data=None):
    import time
    t,xyz,q,v,a = path
    d = mj.MjData(m) if data is None else data
    d.qpos[:] = q[0]  # initialize once, at rest
    servo = Controller(m)
    state = np.empty((len(t),20))
    start = time.perf_counter()
    for i,target in enumerate(q):
        # mj_step evaluates sites, contacts and forces at the pre-integration pose.
        state[i,:8] = np.r_[d.qpos,d.qvel]
        servo.step(d,target)
        state[i,8:] = np.r_[d.qacc,d.site('tcp').xpos,d.qfrc_actuator,d.ncon]
        if viewer is not None and i%16==0:
            if not viewer.is_running():
                return
            viewer.sync()
            time.sleep(max(0,start+t[i]-time.perf_counter()))
    actual,velocity,acc,tcp,tau,contacts = np.split(state,[4,8,12,15,19],axis=1)
    err = np.linalg.norm(tcp-xyz,axis=1)
    usage = abs(tau)/TORQUE
    saturated = (usage>=1-1e-9).sum(axis=1)
    print(t[-1],'s RMS/peak mm',1000*np.sqrt(np.mean(err**2)),1000*max(err),
          'speed',abs(velocity).max(0),'utilization',usage.max(0),
          'saturation',sum(saturated),'contacts',contacts.sum())
    assert not d.warning.number.any() and not contacts.any()
    assert np.all(abs(velocity)<=SPEED) and np.all(usage<=1+1e-12)
    assert np.all((actual>=LIMITS[:,0]) & (actual<=LIMITS[:,1]))
    assert max(err)<=.005
    return np.column_stack((t,q,v,a,xyz,actual,velocity,acc,tcp,tau,contacts,saturated,err))


def header():
    names = ['time_s']
    for mode in ('desired','actual'):
        for unit in ('rad','rad_s','rad_s2'):
            names.extend(f'{mode}_{j}_{unit}' for j in NAMES)
        names.extend(f'{mode}_tcp_{axis}_m' for axis in 'xyz')
    names.extend(f'{j}_Nm' for j in NAMES)
    return ','.join(names+['contacts','saturated_drives','tcp_error_m'])


if __name__ == '__main__':
    m = mj.MjModel.from_xml_path(str(SCENE))
    check(m)
    workspace(m)
    for duration in DURATIONS:
        path = plan(duration)
        screen(m,path)
        log = track(m,path)
        np.savetxt(OUT/f'run_{int(log[-1,0])}s.csv',log,delimiter=',',header=header(),comments='',fmt='%.10g')

