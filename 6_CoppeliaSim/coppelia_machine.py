"""
BU-Exo - the full-size machine in CoppeliaSim: both legs, four driven joints, the real 3D model of the machine, on its stand.

What is real and what is not: the step is the measured gait of OpenSim subject01 (the same table the real machine follows). The shape
comes from our 3D model. The link masses are ESTIMATES from the volumes of that model (thigh side 5.9 kg with the knee motor,
shank side 1.3 kg); the machine was never weighed.

Run alone:   python coppelia_machine.py --seconds 10            (CoppeliaSim must be open, any empty scene)
             python coppelia_machine.py --seconds 10 --fault-at 5
From the web page: Digital twin > CoppeliaSim > Start (through bridge/server.py, started by OPEN_WITH_WEBSITE.bat).
Results: results/coppelia_machine_<time>.csv
"""
import argparse, csv, json, math, os, threading, time
from coppelia_exo import HERE, OUT, D2R, R2D, GaitRef, add_mass, connect, dyn, load_gait, make_joint, make_link, set_stepping, step

KP, KD, LIMIT = (420, 260), (26, 13), 120.0          # N.m/rad, N.m.s/rad, N.m
BLIND_S = 0.30                                        # as in the machine's own code: a sensor that shows no movement for 0.3 s stops all motors
SPEEDS = {"slow": (0.4, 6.0), "full": (1.0, 4.0), "natural": (1.0, None)}     # size of the step, seconds per step (None = as measured, 1.235 s)


def leg():
    P = dict(L1=.458, m1=1.3, lc1=.21, I1=.03, L2=.425, m2=1.0, lc2=.19, I2=.02)
    add_mass(P, 1, 4.6, .458); add_mass(P, 2, .3, .46); return P


def clear_old(sim):
    """a second Start must not leave the first machine in the scene"""
    old = [h for h in sim.getObjectsInTree(sim.handle_scene) if sim.getObjectAlias(h).startswith("BUExo_")]
    if not old: return 0
    try: sim.removeObjects(old)
    except Exception:
        for h in old:
            try: sim.removeObject(h)
            except Exception: pass
    return len(old)


def look(sim, eye, at):
    try:
        cam = sim.getObject("/DefaultCamera"); z = [at[i] - eye[i] for i in range(3)]; n = math.sqrt(sum(c * c for c in z)); z = [c / n for c in z]
        x = [-z[1], z[0], 0]; n = math.hypot(x[0], x[1]); x = [c / n for c in x]                # camera looks along its z axis, y is up
        y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
        sim.setObjectMatrix(cam, sim.handle_world, [x[0], y[0], z[0], eye[0], x[1], y[1], z[1], eye[1], x[2], y[2], z[2], eye[2]])
    except Exception: pass


def build(sim):
    M = json.load(open(os.path.join(HERE, "machine_mesh.json"))); P = leg(); top = M["hip_z"]; clear_old(sim)
    def bar(name, pos, size):
        h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, size, 0); sim.setObjectAlias(h, "BUExo_" + name); sim.setObjectPosition(h, sim.handle_world, pos)
        sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, [.36, .42, .44]); sim.setObjectInt32Param(h, sim.shapeintparam_static, 1); sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0); return h
    H = top + .1; base = bar("stand", [-.2, 0, .02], [.04, .6, .04]); rest = [bar("back", [-.31, 0, .02], [.04, .6, .04]), bar("top", [-.2, 0, H - .08], [.04, .34, .06])]
    for y in (-.17, .17): rest += [bar("post", [-.2, y, H / 2], [.04, .04, H]), bar("foot", [-.02, y * 1.75, .02], [.62, .04, .04])]
    for h in rest: sim.setObjectParent(h, base, True)
    body, J = {"base": base}, {}
    for s, y in (("r", -M["hip_y"]), ("l", M["hip_y"])):
        k = -M["knee_dy"] if s == "r" else M["knee_dy"]; hip = make_joint(sim, "BUExo_hip_" + s, top, base, (-40, 60)); sim.setObjectPosition(hip, sim.handle_world, [0, y, top])
        th = make_link(sim, "BUExo_thigh_" + s, [.05, .04, P["L1"]], top - P["L1"] / 2, P["m1"], P["lc1"], P["I1"], [.1, .1, .1], hip); sim.setObjectPosition(th, sim.handle_world, [0, y, top - P["L1"] / 2])
        kn = make_joint(sim, "BUExo_knee_" + s, top - P["L1"], th, (-100, 3)); sim.setObjectPosition(kn, sim.handle_world, [0, y + k, top - P["L1"]])
        sh = make_link(sim, "BUExo_shank_" + s, [.05, .04, P["L2"]], top - P["L1"] - P["L2"] / 2, P["m2"], P["lc2"], P["I2"], [.1, .1, .1], kn); sim.setObjectPosition(sh, sim.handle_world, [0, y + k, top - P["L1"] - P["L2"] / 2])
        for h in (th, sh): sim.setObjectInt32Param(h, sim.objintparam_visibility_layer, 0)      # the physics boxes stay hidden, the real shape is shown
        for h in (hip, kn): sim.setObjectInt32Param(h, sim.jointintparam_dynctrlmode, sim.jointdynctrl_force); sim.setObjectInt32Param(h, sim.objintparam_visibility_layer, 0)
        body["thigh_" + s], body["shank_" + s] = th, sh; J[s + "h"], J[s + "k"] = hip, kn
    for p in M["parts"]:
        try: h = sim.createShape(0, .35, p["v"], p["f"])
        except Exception: h = sim.createMeshShape(0, .35, p["v"], p["f"])                       # CoppeliaSim before 4.6
        sim.setObjectAlias(h, f"BUExo_{p['body']}_{p['name']}"); sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, [min(1, c * 1.25 + .06) for c in p["color"]])
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 1); sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0); sim.setObjectParent(h, body[p["body"]], True)
    look(sim, [1.75, -1.75, 1.15], [0, 0, .62]); return P, J


def run(seconds=0.0, on_frame=None, log=print, stop=None, fault=None, speed="full", dt=0.01, write_csv=True, fault_at=0.0):
    stop = stop or threading.Event(); fault = {} if fault is None else fault; size, period = SPEEDS.get(speed, SPEEDS["full"])
    hip, knee, stride = load_gait(); R = GaitRef([size * a for a in hip], [size * a for a in knee], period or stride, 6)
    client, sim = connect(); log("Connected to CoppeliaSim. Building the machine."); sim.stopSimulation()
    while sim.getSimulationState() != sim.simulation_stopped: time.sleep(.05)
    P, J = build(sim); sim.setFloatParam(sim.floatparam_simulation_time_step, dt); set_stepping(client, sim, True)
    keys = ("rh", "rk", "lh", "lk"); ids = [J[k] for k in keys]
    def target(t):                                    # the left leg is half a step behind the right one
        soft = min(1, t / 2); soft = soft * soft * (3 - 2 * soft); u, a, wa, aa = R.at(t); _, b, wb, ab = R.at(t + R.T / 2)
        return u, [soft * x for x in a + b], [soft * x for x in wa + wb], [soft * x for x in aa + ab]
    for h in ids: sim.setJointPosition(h, 0)
    sim.startSimulation(); log("Walking. Four joints, both legs."); rows, state, frozen, moved, err, n, peak, wall = [], "NORMAL", None, 0.0, [0.0] * 4, 0, [0.0] * 4, time.perf_counter()
    k, t = 0, 0.0
    try:
        while not stop.is_set() and not (seconds and t >= seconds):
            t = k * dt; u, qr, wr, ar = target(t); q = [sim.getJointPosition(h) for h in ids]; w = [sim.getJointVelocity(h) for h in ids]; seen = list(q)
            if fault_at and t >= fault_at: fault["freeze"] = True
            if fault.get("freeze"):
                if frozen is None: frozen, t0, r0 = q[1], t, qr[1]; log("Right knee sensor unplugged.")
                seen[1] = frozen; moved = moved + dt if state == "NORMAL" and abs(qr[1] - r0) > 3 * D2R else moved
                if state == "NORMAL" and moved >= BLIND_S: state = "SAFE STOP"; log(f"Stopped by itself {t - t0:.1f} s after the sensor was unplugged. All four motors are off.")
            if state == "NORMAL":
                tau = []
                for i in (0, 2):
                    a, b, c, n1, n2 = dyn(P, qr[i], qr[i + 1], wr[i], wr[i + 1]); ff = (.85 * (a * ar[i] + b * ar[i + 1] + n1), .85 * (b * ar[i] + c * ar[i + 1] + n2))   # the controller knows the machine only to 85 %
                    for j in (0, 1): tau.append(max(-LIMIT, min(LIMIT, ff[j] + KP[j] * (qr[i + j] - seen[i + j]) + KD[j] * (wr[i + j] - (0 if i + j == 1 and frozen is not None else w[i + j])))))
                if frozen is None and t > 2: n += 1; err = [err[i] + (qr[i] - q[i]) ** 2 for i in range(4)]; peak = [max(peak[i], abs(tau[i])) for i in range(4)]
            else: tau = [-6 * v for v in w]                                                   # motors off: only the friction of the gears
            for h, v in zip(ids, tau): sim.setJointTargetForce(h, v)
            step(client, sim); k += 1; rows.append([round(t, 3), round(u, 4)] + [round(x * R2D, 3) for x in qr + q] + [round(x, 2) for x in tau] + [state])
            if on_frame and k % 4 == 0: on_frame(dict(t=t, phase=u, mode="machine", state=state, ref={a: qr[i] * R2D for i, a in enumerate(keys)}, act={a: q[i] * R2D for i, a in enumerate(keys)}))
            ahead = wall + (k * dt) - time.perf_counter()
            if ahead > 0: time.sleep(ahead)
            elif ahead < -.5: wall -= ahead            # a slow laptop: keep going, do not race to catch up
    finally:
        try: sim.stopSimulation(); set_stepping(client, sim, False)
        except Exception: pass
    s = dict(mode="machine", speed=speed, sim_seconds=round(t, 2), rms_deg={a: round(math.sqrt(err[i] / max(1, n)) * R2D, 2) for i, a in enumerate(keys)}, peak_Nm={a: round(peak[i], 1) for i, a in enumerate(keys)}, stopped_itself=state != "NORMAL")
    print("summary: " + json.dumps(s))
    if write_csv and rows:
        os.makedirs(OUT, exist_ok=True)
        with open(os.path.join(OUT, "coppelia_machine_" + time.strftime("%Y%m%d_%H%M%S") + ".csv"), "w", newline="") as f:
            c = csv.writer(f); c.writerow(["t", "phase"] + [f"{a}_target" for a in keys] + [f"{a}_deg" for a in keys] + [f"{a}_Nm" for a in keys] + ["state"]); c.writerows(rows)
    return s


if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("--seconds", type=float, default=10); a.add_argument("--fault-at", type=float, default=0); a.add_argument("--speed", choices=list(SPEEDS), default="full"); a = a.parse_args()
    run(a.seconds, fault_at=a.fault_at, speed=a.speed)
