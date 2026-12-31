r"""
BU-Exo Digital Twin - live 3D view (OpenSim model + exoskeleton)
=================================================================
MAM 433 Biomechatronic.

This window is the 3D side of the digital twin. It listens on UDP port 5005
for the state sent by the MATLAB app (ExoDigitalTwin.m) 30 times per second:
gait phase, simulated exo knee angle, motor torque, stress, safety mode.
It moves the OpenSim subject01 model with the BU-Exo modules accordingly,
so whatever happens in MATLAB happens here at the same moment:
    * the right knee follows the exoskeleton controller (not the recording),
    * the exo turns red when the safety monitor locks the joint,
    * the shank upright colour follows its stress (green -> red),
    * a live panel shows torque, motor speed, safety factor, battery.
With no MATLAB connected it plays the recorded walk on its own.

Install once (Python 3.11, 3.12 or 3.13):
    pip install opensim pyvista numpy
Run:
    python ExoTwin3D.py          (or double-click RUN_3D_TWIN.bat)
Mouse: rotate / zoom / pan as usual.  Keys: q = quit.
"""
import os
import socket
import sys
import time

import numpy as np
import opensim as osim
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
OS_DIR = os.path.normpath(os.path.join(HERE, "..", "..", "OpenSim_Gait2392"))
GEO = os.path.join(OS_DIR, "Geometry")
PORT = 5005

TEAL = (0.05, 0.48, 0.52)
RED = (0.80, 0.18, 0.15)
AMBER = (0.85, 0.55, 0.05)
BONE = (0.93, 0.91, 0.86)


def read_storage(path):
    lines = open(path).read().splitlines()
    i = [k for k, l in enumerate(lines) if l.strip() == "endheader"][0]
    return lines[i + 1].split("\t"), np.loadtxt(lines[i + 2:])


def pick(*paths):
    for p in paths:
        if os.path.exists(p):
            return p
    raise FileNotFoundError(paths[0])


# ----------------------------------------------------------------- model + data
model = osim.Model(os.path.join(OS_DIR, "subject01_exo.osim"))
state = model.initSystem()
coords = model.getCoordinateSet()

ik_file = pick(os.path.join(OS_DIR, "subject01_walk1_ik.mot"),
               os.path.join(OS_DIR, "Reference_Results", "subject01_walk1_ik.mot"))
labels, data = read_storage(ik_file)
fs = round(1.0 / np.mean(np.diff(data[:, 0])))
t = data[0, 0] + np.arange(len(data)) / fs
T_HS = (0.6183, 1.8533)                      # right heel strikes (force plate)
phase_grid = np.linspace(0, 100, 401)
t_grid = T_HS[0] + phase_grid / 100 * (T_HS[1] - T_HS[0])
gait = {lab: np.interp(t_grid, t, data[:, j]) for j, lab in enumerate(labels) if lab != "time"}
pelvis_tx0 = gait["pelvis_tx"].mean()

coord_list = []
for k in range(coords.getSize()):
    c = coords.get(k)
    if c.getName() in gait:
        coord_list.append((c, c.getName(), c.getMotionType() == 1))


def set_pose(phase, knee_r_deg=None):
    for c, name, rot in coord_list:
        if name == "pelvis_tx":
            v = pelvis_tx0                    # treadmill: keep the pelvis in view
        elif name == "knee_angle_r" and knee_r_deg is not None:
            v = knee_r_deg
        else:
            v = np.interp(phase, phase_grid, gait[name])
        c.setValue(state, np.deg2rad(v) if rot else v, False)
    model.realizePosition(state)


def transform(frame):
    T = frame.getTransformInGround(state)
    M = np.eye(4)
    for i in range(3):
        for j in range(3):
            M[i, j] = T.R().get(i, j)
        M[i, 3] = T.p().get(i)
    return M


# ----------------------------------------------------------------- scene
pl = pv.Plotter(window_size=(1280, 820), title="BU-Exo Digital Twin - 3D (OpenSim model)")
pl.set_background("#e9eef2", top="#ffffff")
pieces = []                                   # (frame, actor, kind)
cache = {}
for comp in model.getComponentsList():
    frame = osim.Frame.safeDownCast(comp)
    if frame is None or frame.getName() == "ground":
        continue
    for i in range(frame.getPropertyByName("attached_geometry").size()):
        g = osim.Mesh.safeDownCast(frame.get_attached_geometry(i))
        if g is None:
            continue
        mf = g.get_mesh_file()
        path = os.path.join(GEO, mf)
        if not os.path.exists(path) or "treadmill" in mf:
            continue
        if path not in cache:
            cache[path] = pv.read(path)
        sf = g.get_scale_factors()
        poly = cache[path].copy()
        poly.points = poly.points * np.array([sf[0], sf[1], sf[2]])
        exo = mf.startswith("exo_")
        if exo:
            c = g.get_Appearance().get_color()
            color = (c[0], c[1], c[2])
            kind = "upright_r" if "04_Shank_Upright_r" in mf else ("cuff" if "Cuff" in mf else "exo")
        else:
            color, kind = BONE, "bone"
        actor = pl.add_mesh(poly, color=color, smooth_shading=True, specular=0.35 if exo else 0.12,
                            ambient=0.22, diffuse=0.85)
        pieces.append((frame, actor, kind, color))
print(f"{len(pieces)} meshes loaded")

floor = pv.Plane(center=(pelvis_tx0, -0.002, 0), direction=(0, 1, 0), i_size=4, j_size=2.5, i_resolution=20, j_resolution=12)
pl.add_mesh(floor, color="#c9d1d8", show_edges=True, edge_color="#b4bdc6")
hud = pl.add_text("", position="upper_left", font_size=12, color="#13233a")
banner = pl.add_text("", position="upper_right", font_size=16, color="#2f8a46")
pl.camera_position = [(pelvis_tx0 + 2.5, 1.45, 2.9), (pelvis_tx0, 0.85, 0.0), (0, 1, 0)]
pl.add_axes()

# ----------------------------------------------------------------- UDP
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", PORT))
sock.setblocking(False)
print(f"listening on udp://127.0.0.1:{PORT}  (start the MATLAB app and press Start)")

msg = None
last_rx = 0.0
demo_t0 = time.time()
MODES = {0: ("NORMAL", "#2f8a46"), 1: ("FAULT", "#c27a00"), 2: ("SAFE LOCK", "#c0392b")}

pl.show(interactive_update=True, auto_close=False)
frame_dt = 1 / 60
_test = float(os.environ.get("EXOTWIN3D_TEST", "0"))   # automated self-test only
_start = time.time(); _shots = 0
while True:
    t0 = time.time()
    try:
        while True:                       # keep only the newest packet
            pkt, _ = sock.recvfrom(512)
            parts = pkt.decode(errors="ignore").strip().split(",")
            if parts[0] == "EXO" and len(parts) >= 9:
                msg = [float(x) for x in parts[1:9]]
                last_rx = time.time()
    except BlockingIOError:
        pass
    except OSError:
        pass

    live = msg is not None and time.time() - last_rx < 1.0
    if live:
        phase, knee, tau, rpm, sig, sf, mode, bat = msg
        mode = int(mode)
        set_pose(phase, knee)
    else:
        phase = ((time.time() - demo_t0) / 1.235 * 100) % 100
        knee, tau, rpm, sig, sf, mode, bat = np.interp(phase, phase_grid, gait["knee_angle_r"]), 0, 0, 0, 0, 0, 1
        set_pose(phase)

    exo_col = TEAL if mode == 0 else (AMBER if mode == 1 else RED)
    s_frac = min(max(sig / 159.0, 0.0), 1.0)
    up_col = (0.18 + 0.75 * s_frac, 0.62 * (1 - s_frac) + 0.18, 0.25 * (1 - s_frac) + 0.12)
    for frame, actor, kind, base in pieces:
        actor.user_matrix = transform(frame)
        if kind == "exo":
            actor.prop.color = exo_col if mode else base
        elif kind == "upright_r":
            actor.prop.color = up_col if live else base

    name, col = MODES.get(mode, MODES[0])
    if live:
        hud.SetText(2, f"LIVE from MATLAB\n"
                       f"gait phase   {phase:5.1f} %\n"
                       f"exo knee     {knee:6.1f} deg\n"
                       f"motor torque {tau:6.1f} N.m\n"
                       f"motor speed  {rpm:6.0f} rpm\n"
                       f"upright      {sig:6.1f} MPa   SF {sf:4.1f}\n"
                       f"battery      {100*bat:5.1f} %")
    else:
        hud.SetText(2, "DEMO (waiting for MATLAB on UDP 5005)\nplaying the recorded walk")
    banner.SetText(3, name if live else "")
    banner.GetTextProperty().SetColor(*[int(col[i:i + 2], 16) / 255 for i in (1, 3, 5)])

    try:
        pl.update(1, force_redraw=True)
    except Exception:
        break
    if pl.render_window is None or getattr(pl, "_closed", False):
        break
    if _test:
        el = time.time() - _start
        if el > (_shots + 1) * _test / 3:
            pl.screenshot(os.path.join(HERE, f"_selftest_{_shots}.png")); _shots += 1
        if el > _test:
            break
    time.sleep(max(0.0, frame_dt - (time.time() - t0)))

sock.close()
