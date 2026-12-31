"""
BU-Exo V3 - OpenSim Moco: what an ideal hip + knee exoskeleton would do for subject01.

Two MocoInverse problems on one right stride (heel strike 0.618 s -> 1.853 s):
  noexo : muscles (+ small reserves, + pelvis residuals) reproduce the measured walk
  exo   : same, plus ideal torque actuators at both hips and knees, limited to the
          BU-Exo design torques (hip 120.9 N.m, knee 114.9 N.m)
Moco minimises the sum of squared controls (muscle excitations + actuator controls).
Outputs (folder results/):
  moco_<case>_controls.csv, moco_<case>_solution.sto, moco_summary.csv, moco_exo_torque.csv, moco_activations.csv

Run:  python moco_exo_assist.py            (both cases, mesh 0.02 s, about 5 min)
      python moco_exo_assist.py --mesh 0.05 (faster, coarser)
Needs: pip install opensim numpy   (OpenSim 4.5+ Python package, includes Moco)
"""
import os, sys, time, argparse, csv
import numpy as np
import opensim as osim

HERE = os.path.dirname(os.path.abspath(__file__))
OSD = os.path.join(HERE, "..", "OpenSim_Gait2392")          # the project's OpenSim folder
OUT = os.path.join(HERE, "results"); os.makedirs(OUT, exist_ok=True)
T0, T1 = 0.618, 1.853                                           # one right stride (A2 gait events)
EXO = {"hip_flexion_r": 120.9, "knee_angle_r": 114.9, "hip_flexion_l": 120.9, "knee_angle_l": 114.9}
PELVIS = ["pelvis_tilt", "pelvis_list", "pelvis_rotation", "pelvis_tx", "pelvis_ty", "pelvis_tz"]


def add_coord_actuator(model, coord, name, opt_force, lim):
    a = osim.CoordinateActuator(coord)
    a.setName(name); a.setOptimalForce(opt_force)
    a.setMinControl(-lim); a.setMaxControl(lim)
    model.addForce(a)


def build_model(with_exo):
    m = osim.Model(os.path.join(OSD, "subject01_simbody.osim"))
    for c in PELVIS:                                            # residuals: strong but penalised
        add_coord_actuator(m, c, "residual_" + c, 100.0 if c.endswith(("tx", "ty", "tz")) else 50.0, 20.0)
    if with_exo:
        for c, f in EXO.items():
            add_coord_actuator(m, c, "exo_" + c, f, 1.0)        # |tau| <= design torque
    m.finalizeConnections()
    mp = osim.ModelProcessor(m)
    mp.append(osim.ModOpAddExternalLoads(os.path.join(OSD, "subject01_walk1_grf.xml")))
    mp.append(osim.ModOpIgnoreTendonCompliance())
    mp.append(osim.ModOpReplaceMusclesWithDeGrooteFregly2016())
    mp.append(osim.ModOpIgnorePassiveFiberForcesDGF())
    mp.append(osim.ModOpScaleActiveFiberForceCurveWidthDGF(1.5))
    mp.append(osim.ModOpAddReserves(1.0, 50.0, True))           # weak reserves on the other joints
    return mp


def solve(case, mesh):
    inv = osim.MocoInverse()
    inv.setName("buexo_" + case)
    inv.setModel(build_model(case == "exo"))
    tp = osim.TableProcessor(os.path.join(OSD, "subject01_walk1_ik.mot"))
    tp.append(osim.TabOpLowPassFilter(6))
    tp.append(osim.TabOpUseAbsoluteStateNames())
    inv.setKinematics(tp)
    inv.set_initial_time(T0); inv.set_final_time(T1); inv.set_mesh_interval(mesh)
    inv.set_kinematics_allow_extra_columns(True)
    inv.set_convergence_tolerance(1e-3)
    t = time.time()
    res = inv.solve()                                        # keep the result object alive while reading it
    sol = res.getMocoSolution()
    print(f"[{case}] solved={sol.success()} in {time.time() - t:.0f} s, objective {sol.getObjective():.4f}")
    sol.unseal()
    tt = np.array(sol.getTimeMat()).ravel(); names = list(sol.getControlNames()); U = np.array(sol.getControlsTrajectoryMat())
    with open(os.path.join(OUT, f"moco_{case}_controls.csv"), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["time"] + names)
        for k in range(len(tt)): w.writerow([round(tt[k], 5)] + [round(float(x), 6) for x in U[k]])
    try: sol.write(os.path.join(OUT, f"moco_{case}_solution.sto"))
    except Exception as e: print("could not write .sto:", e)
    return tt, names, U


def load(case):
    with open(os.path.join(OUT, f"moco_{case}_controls.csv")) as f:
        r = list(csv.reader(f))
    names = r[0][1:]; A = np.array([[float(x) for x in row] for row in r[1:]])
    return A[:, 0], names, A[:, 1:]


def summarize():
    res = {}
    rows = []
    for case in ("noexo", "exo"):
        t, names, U = load(case)
        mus = [i for i, n in enumerate(names) if not any(k in n for k in ("reserve", "residual", "exo_"))]
        eff = np.trapezoid((U[:, mus] ** 2).sum(axis=1), t) / (t[-1] - t[0])   # summed squared excitations, per second
        res[case] = (t, names, U, mus, eff); rows.append([case, len(mus), round(eff, 4)])
    red = 100 * (1 - res["exo"][4] / res["noexo"][4])
    t, names, U, mus, _ = res["exo"]
    pct = 100 * (t - t[0]) / (t[-1] - t[0])
    cols = [n for n in names if "exo_" in n]
    tor = {c.split("exo_")[-1]: U[:, names.index(c)] * EXO[c.split("exo_")[-1]] for c in cols}
    with open(os.path.join(OUT, "moco_exo_torque.csv"), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["pct_gc"] + [k + "_Nm" for k in tor])
        for k in range(len(t)): w.writerow([round(pct[k], 2)] + [round(float(tor[c][k]), 3) for c in tor])
    peaks = {c: round(float(np.abs(v).max()), 1) for c, v in tor.items()}
    with open(os.path.join(OUT, "moco_summary.csv"), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["item", "value"])
        w.writerow(["muscle_effort_noexo", rows[0][2]]); w.writerow(["muscle_effort_exo", rows[1][2]])
        w.writerow(["muscle_effort_reduction_percent", round(red, 1)])
        for c, v in peaks.items(): w.writerow([f"peak_exo_torque_{c}_Nm", v])
    tn, nn, Un, mn, _ = res["noexo"]
    with open(os.path.join(OUT, "moco_activations.csv"), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["muscle", "mean_excitation_noexo", "mean_excitation_exo", "change_percent"])
        for i in mn:
            n = nn[i]
            if not n.endswith("_r"): continue
            a0, a1 = float(Un[:, i].mean()), float(U[:, names.index(n)].mean())
            w.writerow([n.split("/")[-1], round(a0, 4), round(a1, 4), round(100 * (a1 / a0 - 1), 1) if a0 > 1e-6 else ""])
    print(f"muscle effort: no exo {rows[0][2]}, with ideal exo {rows[1][2]}  ->  {red:.1f} % less;  peak exo torques {peaks}")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--mesh", type=float, default=0.02)
    ap.add_argument("--case", choices=["both", "noexo", "exo", "summary"], default="both")
    a = ap.parse_args()
    if a.case in ("noexo", "exo"):
        solve(a.case, a.mesh); return
    if a.case == "both":   # each problem in its own process (OpenSim can crash when two solves share one)
        import subprocess
        for c in ("noexo", "exo"):
            subprocess.run([sys.executable, os.path.abspath(__file__), "--case", c, "--mesh", str(a.mesh)], check=True)
    summarize()


if __name__ == "__main__":
    main()
