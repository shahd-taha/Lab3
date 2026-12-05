"""Forward / inverse kinematics for the 4-DOF arm (Lab 3 dimensions).

Conventions (match the Lab 2 URDF: zero pose = arm pointing straight up)
  joint1 : rotation about Z  (base yaw)
  joint2 : pitch about +Y    (shoulder)
  joint3 : pitch about +Y    (elbow)
  joint4 : pitch about +Y    (wrist)
A positive pitch tilts the link forward (towards +X of the arm plane).

All lengths in metres. Frame: base_link, origin on the working plane under the base.
Tip position is the END of the 11 cm end-effector.

DH table (standard / distal convention)
  i | theta_i     | d_i | a_i   | alpha_i
  1 | q1          | H   | 0     | -90 deg      H = BASE_H + L1 = 0.171 m
  2 | q2 - 90 deg | 0   | L2    | 0
  3 | q3          | 0   | L3    | 0
  4 | q4          | 0   | L_EE  | 0
"""
import math

# ---- link dimensions (Lab 3, Figure 1) ----
BASE_H = 0.071      # base height
L1 = 0.100          # vertical column, joint1 -> joint2
L2 = 0.128          # shoulder -> elbow
L3 = 0.070          # elbow -> wrist
L_EE = 0.110        # wrist -> tool tip
Z_OFFSET = 0.0      # add if your base_link origin is NOT on the working plane
SHOULDER_Z = BASE_H + L1 + Z_OFFSET

JOINT_LIMITS = [(-math.pi / 2, math.pi / 2)] * 4   # same as the URDF / servo range


def fk(q):
    """q = [q1, q2, q3, q4] (rad) -> (x, y, z) of the tool tip."""
    q1, q2, q3, q4 = q
    a2 = q2
    a3 = q2 + q3
    a4 = q2 + q3 + q4
    r = L2 * math.sin(a2) + L3 * math.sin(a3) + L_EE * math.sin(a4)
    z = SHOULDER_Z + L2 * math.cos(a2) + L3 * math.cos(a3) + L_EE * math.cos(a4)
    return (r * math.cos(q1), r * math.sin(q1), z)


def fk_pitch(q):
    """Absolute tool angle from vertical (180 deg = pointing straight down)."""
    return q[1] + q[2] + q[3]


def _within_limits(q, tol=1e-6):
    return all(lo - tol <= v <= hi + tol for v, (lo, hi) in zip(q, JOINT_LIMITS))


def ik(x, y, z, pitch=math.pi, search=True):
    """Analytical IK.

    Returns [q1, q2, q3, q4] (rad) or None if the point is unreachable.

    pitch  : preferred tool direction measured from vertical (pi = pointing down).
    search : if True, other tool pitches are tried (closest to `pitch` first)
             when the preferred one is not reachable within the joint limits.
    """
    rho = math.hypot(x, y)
    # Two ways to point the base at (x, y): face it (arm leans forward, r > 0) or face
    # the opposite direction (arm leans backwards, r < 0). Forward is tried first.
    if rho < 1e-9:
        options = [(0.0, 0.0)]
    else:
        options = [(math.atan2(y, x), rho), (math.atan2(-y, -x), -rho)]
    options = [(q1, r) for q1, r in options
               if JOINT_LIMITS[0][0] - 1e-6 <= q1 <= JOINT_LIMITS[0][1] + 1e-6]
    zr = z - SHOULDER_Z

    if search:
        cands = []
        for d in range(0, 541):
            for s in ((1, -1) if d else (1,)):
                cands.append(pitch + s * math.radians(d))
    else:
        cands = [pitch]

    for q1, r in options:
        for a4 in cands:
            if abs(a4) > 1.5 * math.pi:
                continue
            wx = r - L_EE * math.sin(a4)       # wrist position in the arm plane
            wz = zr - L_EE * math.cos(a4)
            D = (wx * wx + wz * wz - L2 * L2 - L3 * L3) / (2 * L2 * L3)
            if abs(D) > 1.0:                   # out of reach
                continue
            for sign in (1, -1):               # two elbow solutions
                beta = sign * math.acos(D)     # = q3
                a2 = math.atan2(wx, wz) - math.atan2(L3 * math.sin(beta),
                                                     L2 + L3 * math.cos(beta))
                q = [q1, a2, beta, a4 - a2 - beta]
                if _within_limits(q):
                    return q
    return None
