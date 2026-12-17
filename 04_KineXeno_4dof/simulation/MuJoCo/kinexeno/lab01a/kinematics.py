"""Tool rotation Rz(-J1) Rx(pitch), pitch = J2 + J3 + J4 (unwrapped)."""
import numpy as np
from .config import LIMITS, SHOULDER, TOOL, Z

L = np.r_[Z[2:], TOOL]


def valid(q):
    return bool(np.all((LIMITS[:,0] <= q) & (q <= LIMITS[:,1])))


def fk(q):
    s, c = np.sin(q[0]), np.cos(q[0])
    a = np.cumsum(q[1:])
    r = L @ np.sin(a)
    u, v = np.sin(a[-1]), np.cos(a[-1])
    return (np.array([-s*r,-c*r,SHOULDER + L @ np.cos(a)]),
            np.array([[c,s*v,-s*u],[-s,c*v,-c*u],[0,u,v]]))


def jacobian(q):
    a = np.cumsum(q[1:])
    s, c = np.sin(q[0]), np.cos(q[0])
    # Each pitch joint rotates its entire distal chain.
    r = np.cumsum((L*np.sin(a))[::-1])[::-1]
    h = np.cumsum((L*np.cos(a))[::-1])[::-1]
    return np.array([[-c*r[0], *(-s*h)], [s*r[0], *(-c*h)],
                     [0,*(-r)], [0,1,1,1]])


def singular(q):
    return np.linalg.svd(jacobian(q),compute_uv=False)[-1] < 1e-8


def ik(xyz, pitch, previous):
    """Enumerate signed radii and both elbows. Retain prior yaw on axis."""
    x,y,z = xyz
    radius = np.hypot(x,y)
    h = z-SHOULDER-TOOL*np.cos(pitch)
    candidates = []
    for sign in (1,-1):
        yaw = np.arctan2(-sign*x,-sign*y) if radius>1e-12 else previous[0]
        r = sign*radius-TOOL*np.sin(pitch)
        cosine = (r*r+h*h-Z[2]**2-Z[3]**2)/(2*Z[2]*Z[3])
        if abs(cosine)>1+1e-12:
            continue
        for elbow in np.array([1,-1])*np.arccos(np.clip(cosine,-1,1)):
            shoulder = np.arctan2(r,h)-np.arctan2(Z[3]*np.sin(elbow),Z[2]+Z[3]*np.cos(elbow))
            q = np.array([yaw,shoulder,elbow,pitch-shoulder-elbow])
            clipped = np.clip(q,*LIMITS.T)
            if np.max(abs(q-clipped))<1e-10:
                candidates.append(clipped)
    if not candidates:
        raise ValueError('Unreachable XYZ/pitch within joint limits')
    return min(candidates,key=lambda q: np.linalg.norm(q-previous))
