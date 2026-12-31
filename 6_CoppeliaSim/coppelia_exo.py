"""
BU-Exo - shared functions for CoppeliaSim: leg dynamics, the measured gait of OpenSim subject01, links and joints.
Used by coppelia_machine.py (the full-size machine) and make_walk_scene.py. This file is not run alone.
"""
import os, math, json

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results")
D2R, R2D, G = math.pi / 180, 180 / math.pi, 9.81


def add_mass(P, k, m, d):
    mk, lk, Ik = P[f"m{k}"], P[f"lc{k}"], P[f"I{k}"]; mn = mk + m; ln = (mk * lk + m * d) / mn
    P[f"I{k}"] = Ik + mk * (lk - ln) ** 2 + m * (d - ln) ** 2; P[f"m{k}"] = mn; P[f"lc{k}"] = ln


def dyn(P, q1, q2, w1, w2):
    c2, s2 = math.cos(q2), math.sin(q2)
    M11 = P["m1"] * P["lc1"] ** 2 + P["I1"] + P["m2"] * (P["L1"] ** 2 + P["lc2"] ** 2 + 2 * P["L1"] * P["lc2"] * c2) + P["I2"]
    M12 = P["m2"] * (P["lc2"] ** 2 + P["L1"] * P["lc2"] * c2) + P["I2"]; M22 = P["m2"] * P["lc2"] ** 2 + P["I2"]
    h = P["m2"] * P["L1"] * P["lc2"] * s2
    G1 = (P["m1"] * P["lc1"] + P["m2"] * P["L1"]) * G * math.sin(q1) + P["m2"] * P["lc2"] * G * math.sin(q1 + q2)
    G2 = P["m2"] * P["lc2"] * G * math.sin(q1 + q2)
    return M11, M12, M22, -h * (2 * w1 * w2 + w2 * w2) + G1, h * w1 * w1 + G2


def smooth_cycle(a, H=10):
    """keep the first H harmonics of one closed cycle"""
    n = len(a) - 1; out = [0.0] * (n + 1)
    for k in range(H + 1):
        re = sum(a[i] * math.cos(2 * math.pi * k * i / n) for i in range(n)); im = sum(a[i] * math.sin(2 * math.pi * k * i / n) for i in range(n))
        s = 1 / n if k == 0 else 2 / n
        for i in range(n + 1): out[i] += s * (re * math.cos(2 * math.pi * k * i / n) + im * math.sin(2 * math.pi * k * i / n))
    return out


class GaitRef:
    """periodic Catmull-Rom spline through one gait cycle table (deg); rows 0..n, row n = row 0"""
    def __init__(self, hip, knee, stride, harmonics=10):
        self.n, self.T = len(hip) - 1, stride
        self.h, self.k = smooth_cycle(hip, harmonics), smooth_cycle(knee, harmonics)

    def _f(self, a, u):
        n = self.n; x = (u % 1) * n; i = int(x); t = x - i; p = lambda k: a[k % n]
        p0, p1, p2, p3 = p(i - 1), p(i), p(i + 1), p(i + 2)
        return 0.5 * (2 * p1 + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3)

    def at(self, t, speed=1.0):
        T = self.T / speed; dt = 5e-3
        v = lambda a, tt: self._f(a, tt / T) * D2R
        q = [v(self.h, t), v(self.k, t)]; qp = [v(self.h, t + dt), v(self.k, t + dt)]; qm = [v(self.h, t - dt), v(self.k, t - dt)]
        return (t / T) % 1, q, [(qp[i] - qm[i]) / (2 * dt) for i in (0, 1)], [(qp[i] - 2 * q[i] + qm[i]) / dt ** 2 for i in (0, 1)]


def load_gait():
    """A2 gait cycle (OpenSim subject01) (gait_cycle.json beside this file)."""
    for p in (os.path.join(HERE, "gait_cycle.json"),):
        if os.path.exists(p):
            g = json.load(open(p)); return g["hip"], g["knee"], g["stride_s"]
    raise FileNotFoundError("gait_cycle.json not found beside coppelia_exo.py")


def connect():
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    client = RemoteAPIClient()                       # localhost:23000, CoppeliaSim must be open
    sim = client.require("sim") if hasattr(client, "require") else client.getObject("sim")
    return client, sim


def set_stepping(client, sim, on):
    try: sim.setStepping(on)                          # CoppeliaSim 4.6+
    except Exception: client.setStepping(on)          # older client


def step(client, sim):
    try: sim.step()
    except Exception: client.step()


def make_link(sim, name, size, z_center, mass, com_from_top, inertia, color, parent):
    h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, size, 0)
    sim.setObjectAlias(h, name)
    sim.setObjectPosition(h, sim.handle_world, [0, 0, z_center])
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, color)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 0)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
    sim.setShapeMass(h, mass)
    # centre of mass below the top end of the link, inertia about the COM (rotation about the joint axis)
    off = size[2] / 2 - com_from_top
    I = [inertia, 0, 0, 0, inertia, 0, 0, 0, max(inertia * 0.05, 1e-7)]
    sim.setShapeInertia(h, I, [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, off])
    sim.setObjectParent(h, parent, True)
    sim.resetDynamicObject(h)
    return h


def make_joint(sim, name, z, parent, limits_deg=None):
    j = sim.createJoint(sim.joint_revolute_subtype, sim.jointmode_dynamic, 0, [0.12, 0.02])
    sim.setObjectAlias(j, name)
    sim.setObjectPosition(j, sim.handle_world, [0, 0, z])
    sim.setObjectOrientation(j, sim.handle_world, [math.pi / 2, 0, 0])   # joint z axis = world -y: + = forward (OpenSim sign)
    if limits_deg:
        sim.setJointInterval(j, False, [limits_deg[0] * D2R, (limits_deg[1] - limits_deg[0]) * D2R])
    sim.setObjectParent(j, parent, True)
    return j
