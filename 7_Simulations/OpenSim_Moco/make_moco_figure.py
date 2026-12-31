"""Figure and torque table from the Moco results (results/*.csv). python make_moco_figure.py"""
import os, csv, json
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
for f in ("Alexandria-Variable.ttf",):   # font of the submission
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "8_Fonts", f)
    if os.path.exists(p): font_manager.fontManager.addfont(p)
HERE = os.path.dirname(os.path.abspath(__file__)); R = os.path.join(HERE, "results")
SP, JA, KN, SL, WA = "#10343A", "#18796D", "#D9553F", "#5B6B70", "#D99A2B"
rows = list(csv.reader(open(os.path.join(R, "moco_exo_torque.csv")))); hd = rows[0]; A = np.array([[float(x) for x in r] for r in rows[1:]])
S = {r[0]: float(r[1]) for r in list(csv.reader(open(os.path.join(R, "moco_summary.csv"))))[1:]}
act = list(csv.reader(open(os.path.join(R, "moco_activations.csv"))))[1:]
g = json.load(open(os.path.join(HERE, "..", "..", "6_CoppeliaSim", "gait_cycle.json")))
plt.rcParams.update({"font.family": "Alexandria", "font.size": 12, "axes.edgecolor": SL, "axes.labelcolor": SP, "xtick.color": SP, "ytick.color": SP})
fig, ax = plt.subplots(1, 3, figsize=(15, 4.6), gridspec_kw={"width_ratios": [1.2, 1.2, 1]})
for k, (col, name) in enumerate((("hip_flexion_r_Nm", "Hip"), ("knee_angle_r_Nm", "Knee"))):
    a = ax[k]; key = "hipNm" if k == 0 else "kneeNm"
    a.plot(g["pct"], g[key], color=SL, lw=2, ls="--", label="Net joint moment (OpenSim ID)")
    a.plot(A[:, 0], A[:, hd.index(col)], color=JA if k == 0 else KN, lw=3, label="Ideal exo torque (Moco)")
    a.axvline(64.1, color=SL, lw=1); a.text(65, a.get_ylim()[0] * 0.92, "toe off", color=SP)
    a.set_title(f"{name}, right leg", color=SP, loc="left", fontweight="bold"); a.set_xlabel("% of gait cycle"); a.set_ylabel("N·m"); a.grid(alpha=.3); a.legend(frameon=False, fontsize=10, loc="upper left" if k == 0 else "upper right")
top = sorted([r for r in act if r[3]], key=lambda r: float(r[3]))[:8]
y = np.arange(len(top)); b = ax[2]
b.barh(y + 0.2, [float(r[1]) for r in top], 0.4, color=SL, label="no exo"); b.barh(y - 0.2, [float(r[2]) for r in top], 0.4, color=JA, label="ideal exo")
b.set_yticks(y, [r[0] for r in top]); b.invert_yaxis(); b.set_xlabel("mean excitation"); b.legend(frameon=False)
b.set_title(f"Muscle effort {S['muscle_effort_reduction_percent']:.0f} % lower", color=SP, loc="left", fontweight="bold")
fig.suptitle("OpenSim Moco (MocoInverse), subject01 right stride: ideal hip and knee exoskeleton", color=SP, x=0.01, ha="left", fontweight="bold")
fig.tight_layout(); fig.savefig(os.path.join(R, "V3_fig_moco_exo_assist.png"), dpi=150)
# right-knee ideal torque over 0..100 % (101 points)
u = np.linspace(0, 100, 101); kn = np.interp(u, A[:, 0], A[:, hd.index("knee_angle_r_Nm")])
html = (f"MocoInverse on the same stride: with ideal hip and knee actuators the summed muscle effort drops by "
        f"<b>{S['muscle_effort_reduction_percent']:.1f} %</b>. Peak ideal torque: knee {S['peak_exo_torque_knee_angle_r_Nm']:.0f} N·m, "
        f"hip {S['peak_exo_torque_hip_flexion_r_Nm']:.0f} N·m (right leg), well under the 115 / 121 N·m design limits. Shown as the orange dashed line in the torque chart.")
json.dump({"knee_r": [round(float(x), 2) for x in kn], "html": html}, open(os.path.join(R, "moco_exo_torque.json"), "w"))
print("figure and torque table written")
