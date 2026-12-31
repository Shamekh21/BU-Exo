"""
MAM 433 - Parametric CAD of the powered knee exoskeleton module (CadQuery).

You do NOT need to run this: the STEP files are already in this folder and
open directly in SolidWorks (File > Open > *.step) and Ansys (Geometry >
Import). This script is included so the design is fully reproducible and
the dimensions can be changed.

    pip install cadquery
    python build_knee_exo_cad.py

Units: millimetres. Coordinate system at the knee axis:
    x = anterior (forward), y = up, z = lateral (away from the leg).
Joint torque acts about z (sagittal-plane flexion/extension).
"""
import os
import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "STEP")
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------- parameters
P = dict(
    plate_t=6.0,          # upright thickness (Al 7075-T6)
    bar_w=36.0,           # upright width (sagittal direction)
    boss_r=40.0,          # joint boss radius
    fillet_r=15.0,        # boss-to-bar transition fillet (in plane)
    thigh_len=300.0,      # knee axis to top of thigh upright
    shank_len=300.0,      # knee axis to bottom of shank upright
    bolt_pcd_r=30.0,      # bolt circle radius on the boss
    n_bolts=6, bolt_d=5.5,  # M5 clearance
    center_hole_d=20.0,
    cuff_hole_d=5.5,
    thigh_cuff_y=200.0, shank_cuff_y=-200.0, cuff_hole_pitch=40.0,
    act_r=45.0, act_len=48.0,          # actuator housing (BLDC + harmonic drive)
    flange_r=35.0, flange_t=6.0,       # output flange
    thigh_cuff_R=75.0, shank_cuff_R=60.0, cuff_t=4.0, cuff_h=80.0,
)


def upright(length, direction, cuff_y):
    """Flat upright: round boss at the knee axis + straight bar.
    direction = +1 for thigh (goes up), -1 for shank (goes down)."""
    t, w, R = P["plate_t"], P["bar_w"], P["boss_r"]
    end_y = direction * length
    bar = (cq.Workplane("XY").center(0, end_y / 2)
           .rect(w, abs(end_y)).extrude(t))
    end = cq.Workplane("XY").center(0, end_y).circle(w / 2).extrude(t)
    boss = cq.Workplane("XY").circle(R).extrude(t)
    body = boss.union(bar).union(end)
    # in-plane fillets where bar meets boss (edges parallel to z)
    y0, y1 = sorted((direction * 20.0, direction * (R + 25.0)))
    body = body.edges("|Z").edges(
        cq.selectors.BoxSelector((-w, y0, -1.0), (w, y1, t + 1.0))
    ).fillet(P["fillet_r"])
    # joint holes
    body = (body.faces(">Z").workplane().center(0, 0)
            .hole(P["center_hole_d"]))
    body = (body.faces(">Z").workplane()
            .polarArray(P["bolt_pcd_r"], 0, 360, P["n_bolts"])
            .hole(P["bolt_d"]))
    # cuff mounting holes and end holes
    pts = [(0, cuff_y - P["cuff_hole_pitch"] / 2), (0, cuff_y + P["cuff_hole_pitch"] / 2),
           (0, end_y - direction * 0)]
    body = body.faces(">Z").workplane(centerOption="ProjectedOrigin", origin=(0, 0, 0)) \
               .pushPoints(pts).hole(P["cuff_hole_d"])
    return body


def actuator_housing():
    """Simplified housing for frameless BLDC + harmonic drive (stator side)."""
    r, L = P["act_r"], P["act_len"]
    h = cq.Workplane("XY").circle(r).extrude(L)
    h = h.faces(">Z").workplane().circle(r - 6).cutBlind(-(L - 6))      # hollow
    h = h.faces("<Z").workplane().polarArray(P["bolt_pcd_r"], 0, 360, P["n_bolts"]).hole(P["bolt_d"], 8)
    # cable gland boss
    gland = cq.Workplane("YZ").center(0, L / 2).circle(7).extrude(r + 10)
    h = h.union(gland)
    # mechanical hard-stop pin (hazard #2 risk control), hits the stop tab on the shank boss
    pin = cq.Workplane("XY").center(-(r - 2), -0).circle(4).extrude(-P["flange_t"] - 2)
    return h.union(pin)


def output_flange():
    f = cq.Workplane("XY").circle(P["flange_r"]).extrude(P["flange_t"])
    f = f.faces(">Z").workplane().hole(P["center_hole_d"])
    return f.faces(">Z").workplane().polarArray(P["bolt_pcd_r"] - 6, 0, 360, P["n_bolts"]).hole(4.5)


def stop_tab():
    """Stop tab on the shank boss: limits knee to +2 deg extension / -110 deg flexion."""
    return (cq.Workplane("XY").center(-(P["boss_r"] - 4), 8)
            .rect(8, 14).extrude(P["flange_t"] + 2))


def cuff(R, cuff_y, z_plate, z_leg):
    """Posterior half-shell cuff + bracket that bolts to the medial face of an upright.
    R      : inner radius of the cuff (limb radius + padding)
    z_plate: z of the medial face of the upright the cuff bolts to
    z_leg  : z of the limb axis (the same for thigh and shank, so the limb is straight)"""
    t, h = P["cuff_t"], P["cuff_h"]
    ring = (cq.Workplane("XZ", origin=(0, cuff_y - h / 2, 0))
            .center(0, z_leg).circle(R + t).circle(R).extrude(-h))
    keep = cq.Workplane("XY").box(R * 3, h + 2, R * 3, centered=(False, True, True)) \
             .translate((-R * 3, cuff_y, z_leg))           # posterior half (x < 0)
    shell = ring.intersect(keep)
    z0 = z_leg + R + t / 2                                 # inside the shell wall
    blen = z_plate - z0
    bracket = (cq.Workplane("XY").box(P["bar_w"], h * 0.75, blen)
               .translate((0, cuff_y, z0 + blen / 2)))
    b = shell.union(bracket)
    b = b.faces(">Z").workplane(centerOption="ProjectedOrigin", origin=(0, 0, 0)).pushPoints(
        [(0, cuff_y - P["cuff_hole_pitch"] / 2), (0, cuff_y + P["cuff_hole_pitch"] / 2)]
    ).hole(P["cuff_hole_d"], blen + 5)
    return b


# ---------------------------------------------------------------- parts
t = P["plate_t"]
shank = upright(P["shank_len"], -1, P["shank_cuff_y"]).union(stop_tab().translate((0, 0, t)))
flange = output_flange().translate((0, 0, t))
housing = actuator_housing().translate((0, 0, t + P["flange_t"]))
z_thigh = t + P["flange_t"] + P["act_len"]
thigh = upright(P["thigh_len"], +1, P["thigh_cuff_y"]).translate((0, 0, z_thigh))
z_leg = -(P["shank_cuff_R"] + P["cuff_t"] + 2)        # limb axis, medial of the shank upright
thigh_cuff = cuff(P["thigh_cuff_R"], P["thigh_cuff_y"], z_thigh, z_leg)
shank_cuff = cuff(P["shank_cuff_R"], P["shank_cuff_y"], 0.0, z_leg)

parts = {
    "01_Thigh_Upright": (thigh, cq.Color(0.70, 0.72, 0.75)),
    "02_Actuator_Housing": (housing, cq.Color(0.15, 0.17, 0.20)),
    "03_Output_Flange": (flange, cq.Color(0.55, 0.57, 0.60)),
    "04_Shank_Upright": (shank, cq.Color(0.70, 0.72, 0.75)),
    "05_Thigh_Cuff": (thigh_cuff, cq.Color(0.05, 0.48, 0.52)),
    "06_Shank_Cuff": (shank_cuff, cq.Color(0.05, 0.48, 0.52)),
}

asm = cq.Assembly(name="Knee_Exoskeleton_Module")
for name, (shape, color) in parts.items():
    cq.exporters.export(shape, os.path.join(OUT, name + ".step"))
    cq.exporters.export(shape, os.path.join(OUT, name + ".stl"), tolerance=0.2, angularTolerance=0.2)
    asm.add(shape, name=name, color=color)
asm.save(os.path.join(OUT, "00_Knee_Exo_ASSEMBLY.step"))

for name, (shape, _) in parts.items():
    bb = shape.val().BoundingBox()
    print(f"{name:22s} volume {shape.val().Volume()/1000:8.1f} cm3   size "
          f"{bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:6.1f} mm")
print("STEP files written to", OUT)
