"""Reproduce comparisons and generate plots from the two XML models."""
import copy
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import sys
from launch import reference, Controller, mj, np

base = mj.MjModel.from_xml_path('scene.xml')
d = mj.MjData(base)
mj.mj_forward(base,d)
print('Mass kg', base.body_mass.sum(), 'gravity demand Nm', d.qfrc_bias)
print('Mesh face counts', base.mesh_facenum)
for c in d.contact:
    print([base.geom(i).name for i in c.geom], c.dist)
print('3 s hold, last 0.5 s peak speed rad/s and saturation % J1-J4')
for case in ['original','no contact','zero g','zero g seeded','half kv','1 ms','0.25 ms','implicitfast','implicitfast no contact']:
    m = copy.copy(base)
    if 'no contact' in case:
        m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONTACT)
    if 'zero g' in case:
        m.opt.gravity[:] = 0
    if case == 'half kv':
        m.actuator_biasprm[:,2] *= .5
    if case.endswith('ms'):
        m.opt.timestep = float(case.split()[0])/1000
    if 'implicitfast' in case:
        m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    d = mj.MjData(m)
    if 'seeded' in case:
        d.qpos[2] = 1e-6
    mj.mj_step(m,d,nstep=round(2.5/m.opt.timestep))
    speed, clipped = [], []
    for _ in range(round(.5/m.opt.timestep)):
        mj.mj_step(m,d)
        speed.append(max(abs(d.qvel)))
        clipped.append(abs(d.actuator_force) >= m.actuator_forcerange[:,1]-1e-9)
    print(case, '%.4g'%max(speed), (100*np.mean(clipped,axis=0)[np.argsort(m.actuator_trnid[:,0])]).round(1))
    del m

m = mj.MjModel.from_xml_path('stable.xml')
assert m.nq == m.nv == m.nu == m.njnt == 4 and m.body('base_link').jntnum[0] == 0
assert np.all(m.jnt_type == mj.mjtJoint.mjJNT_HINGE) and np.all(m.jnt_limited)
np.testing.assert_allclose(m.jnt_axis, [[0,0,-1]]+[[1,0,0]]*3)
np.testing.assert_allclose(np.degrees(m.jnt_range),[[-135,135],[-45,90],[-90,90],[-90,90]])
np.testing.assert_array_equal(m.actuator_trnid[:,0],np.arange(4))
np.testing.assert_allclose(m.actuator_forcerange,np.outer([6.2,8.82,3.53,.61],[-1,1]))
assert np.all(m.actuator_forcelimited)
for attr in ['body_mass','body_inertia','body_iquat','body_ipos','body_pos','jnt_pos','geom_pos','geom_size']:
    np.testing.assert_array_equal(getattr(m,attr),getattr(base,attr))
I = m.body_inertia[1:]
assert np.all(I>0) and np.all(2*I.max(axis=1)<I.sum(axis=1))
print('Principal moments kg m^2',I)
smooth = '--smooth' in sys.argv
ctrl = Controller(m)
fig, axes = plt.subplots(4,4,figsize=(15,10),sharex=True,layout='constrained')
print('Target deg, overshoot %, settling to +/-0.2 deg (s), peak other motion deg, final error deg, peak torque Nm')
for j,cmd in enumerate([*np.eye(4)*15,[30,30,-20,15],[0]*4,[-45,-25,30,-20]]):
    d = mj.MjData(m)
    t = np.arange(2200)*m.opt.timestep
    ref = np.where(t[:,None]>=.2,cmd,0)
    x = np.zeros((len(t),12))
    for i,r in enumerate(ref):
        x[i,:4],x[i,4:8] = np.degrees(d.qpos),np.degrees(d.qvel)
        ctrl.step(d,reference(np.radians(r), t[i]-.2) if smooth else np.radians(r))
        x[i,8:] = d.qfrc_actuator
        assert not d.ncon and not d.warning.number.any()
    q,v,tau = np.split(x,3,axis=1)
    err = ref-q
    outside = np.where((t>=.2)&(abs(err).max(axis=1)>.2))[0]
    assert np.max(abs(err[-100:]))<.02 and np.max(abs(v[-100:]))<.1
    assert np.all(abs(tau)<=m.actuator_forcerange[:,1]+1e-9)
    print(cmd, round(100*(q[:,j].max()/15-1),2) if j<4 else '-', 
          round(t[outside[-1]]-.199,3) if outside.size else 0,
          round(abs(np.delete(q,j,axis=1)).max(),3) if j<4 else '-',
          '%.3g'%abs(err[-1]).max(),abs(tau).max(axis=0).round(3))
    if j>=4:
        continue
    axes[0,j].set_title(['J1   Waist','J2   Shoulder','J3   Elbow','J4   Wrist'][j],weight='bold')
    for k,(y,label) in enumerate(zip([q,err,v,tau],['Position (deg)','Error (deg)','Speed (deg/s)','Torque (N m)'])):
        ax = axes[k,j]
        ax.plot(t,y[:,j],color='#006e82',label='Actual')
        ax.grid(alpha=.2)
        ax.set_xlim(0,1.4)
        if j==0:
            ax.set_ylabel(label)
    axes[0,j].step(t,ref[:,j],where='post',ls='--',color='#d87419',label='Desired')
    axes[3,j].set_xlabel('Time (s)')
    for limit in m.actuator_forcerange[j]:
        axes[3,j].axhline(limit,color='#bd4050',ls=':',lw=1.5)
axes[0,0].legend(loc='lower right')
fig.suptitle(('Smoothed commands   |   ' if smooth else '') + 'KineXeno   /   Independent 15 degree steps with gravity compensation     |     Dotted lines show motor limits')
fig.savefig('smooth.png' if smooth else 'steps.png',dpi=160)

