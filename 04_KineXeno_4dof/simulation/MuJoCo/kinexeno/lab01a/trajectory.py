"""Straight TCP segments with synchronized rest-to-rest quintic timing."""
import numpy as np
from .config import DT, SPEED
from .kinematics import fk, ik, singular, valid

PITCH = np.pi/2
# Approach A, lift, transfer, lower at B, retract, return to start (m).
POINTS = np.array([[-.045,-.30,.40],[-.045,-.30,.35],[-.045,-.30,.40],
                   [.045,-.30,.40],[.045,-.30,.35],[.045,-.30,.40],[-.045,-.30,.40]])
DURATIONS = (3., 2.)


def plan(seconds):
    n = round(seconds/DT)
    u = np.arange(n)[:,None]/n
    s = u**3*(10+u*(-15+6*u))
    xyz = np.vstack([a+s*(b-a) for a,b in zip(POINTS,POINTS[1:])] + [POINTS[-1]])
    last = np.radians([0,20,55,15])
    q = np.empty((len(xyz),4))
    for i,p in enumerate(xyz):
        last = ik(p,PITCH,last)
        assert valid(last) and not singular(last)
        assert abs(last[1:].sum()-PITCH)<1e-10 and np.linalg.norm(fk(last)[0]-p)<1e-10
        q[i] = last
    assert np.all(abs(np.diff(q,axis=0)) <= SPEED*DT)
    v = np.gradient(q,DT,axis=0,edge_order=2)
    assert np.all(abs(v)<=SPEED)
    return np.arange(len(q))*DT, xyz, q, v, np.gradient(v,DT,axis=0,edge_order=2)
