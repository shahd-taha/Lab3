import math, random, sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'arm_control', 'arm_control'))
import numpy as np
from kinematics import *

x, y, z = fk([0, 0, 0, 0])
print("home FK:", x, y, z, "expected z =", BASE_H + L1 + L2 + L3 + L_EE)
assert abs(z - (BASE_H + L1 + L2 + L3 + L_EE)) < 1e-9 and abs(x) < 1e-9

def dh(theta, d, a, alpha):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st*ca,  st*sa, a*ct],
                     [st,  ct*ca, -ct*sa, a*st],
                     [0,   sa,     ca,    d   ],
                     [0,   0,      0,     1   ]])
def fk_dh(q):
    T = dh(q[0], SHOULDER_Z, 0, -math.pi/2) @ dh(q[1]-math.pi/2, 0, L2, 0) \
        @ dh(q[2], 0, L3, 0) @ dh(q[3], 0, L_EE, 0)
    return T[:3, 3]
for _ in range(1000):
    q = [random.uniform(lo, hi) for lo, hi in JOINT_LIMITS]
    assert np.allclose(fk(q), fk_dh(q), atol=1e-9), q
print("closed-form FK == DH FK  (1000 random poses)")

ok = 0
edge = 0
for _ in range(2000):
    q = [random.uniform(lo, hi) for lo, hi in JOINT_LIMITS]
    p = fk(q)
    s = ik(*p)
    if s is None:
        # only acceptable when the arm was (almost) fully stretched = edge of workspace
        assert abs(q[2]) < 0.12, (q, p)
        edge += 1
        continue
    assert np.allclose(fk(s), p, atol=1e-6), (q, s, p)
    ok += 1
print("FK(IK(FK(q))) == FK(q) for", ok, "poses;", edge, "workspace-edge poses skipped")

for name, p in [("pick", (0.1, 0.0, 0.2)), ("drop", (0.2, 0.1, 0.05)), ("far", (0.5, 0, 0.2)), ("behind", (-0.1, 0, 0.2)),
                ("table-near", (0.15, 0.0, 0.02)), ("table-mid", (0.18, 0.05, 0.0))]:
    s = ik(*p)
    print(name, p, "->", None if s is None else [round(math.degrees(v), 1) for v in s],
          "" if s is None else ("tip=%s pitch=%.0f" % (tuple(round(v,4) for v in fk(s)), math.degrees(fk_pitch(s)))))
