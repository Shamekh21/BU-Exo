"""
MAM 433 - Mounts the BU-Exo knee modules (CAD) on the OpenSim subject01 model.

Output (already provided, you do not have to run this):
    subject01_exo.osim          model with both knee exoskeleton modules
    Geometry/*.vtp              exoskeleton meshes in OpenSim format

What the script does
    1. converts the CAD STL files to OpenSim .vtp meshes (and mirrors them for
       the left leg),
    2. adds two rigid exo bodies per leg (thigh side / shank side) with the
       real mass, centre of mass and inertia of the parts, welded to femur and
       tibia at the knee joint centre, 66 mm lateral (CAD limb axis),
    3. adds a CoordinateActuator on each knee (exo motor, 115 N.m peak).

Run (needs: pip install opensim trimesh numpy):
    python build_exo_model.py
"""
import os
import numpy as np
import trimesh
import opensim as osim

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.join(HERE, "..", "CAD_Knee_Exoskeleton", "STEP")
GEO = os.path.join(HERE, "Geometry")
os.makedirs(GEO, exist_ok=True)

# part -> (side of joint, mass [kg], colour)
# Masses: Al 7075 parts from CAD volume x 2.81 g/cm3; the housing also carries
# the frameless motor, harmonic drive and encoder (~1.0 kg); cuffs include straps/padding.
PARTS = {
    "01_Thigh_Upright":    ("thigh", 0.25, (0.72, 0.74, 0.78)),
    "02_Actuator_Housing": ("thigh", 1.30, (0.12, 0.14, 0.17)),
    "05_Thigh_Cuff":       ("thigh", 0.35, (0.05, 0.48, 0.52)),
    "03_Output_Flange":    ("shank", 0.06, (0.55, 0.57, 0.60)),
    "04_Shank_Upright":    ("shank", 0.25, (0.72, 0.74, 0.78)),
    "06_Shank_Cuff":       ("shank", 0.30, (0.05, 0.48, 0.52)),
}
LATERAL = 0.066                      # CAD limb axis is 66 mm medial of the CAD origin
KNEE_IN_FEMUR = (-0.00516, -0.4541)  # knee centre in femur frame at 0 deg (subject01)


def write_vtp(mesh, path):
    """Minimal ASCII VTK PolyData writer (OpenSim reads .vtp)."""
    v = mesh.vertices
    f = mesh.faces
    n = mesh.vertex_normals
    with open(path, "w") as fh:
        fh.write('<?xml version="1.0"?>\n<VTKFile type="PolyData" version="0.1" byte_order="LittleEndian">\n<PolyData>\n')
        fh.write(f'<Piece NumberOfPoints="{len(v)}" NumberOfVerts="0" NumberOfLines="0" NumberOfStrips="0" NumberOfPolys="{len(f)}">\n')
        fh.write('<PointData Normals="Normals">\n<DataArray type="Float32" Name="Normals" NumberOfComponents="3" format="ascii">\n')
        fh.write("\n".join(f"{a:.5f} {b:.5f} {c:.5f}" for a, b, c in n))
        fh.write('\n</DataArray>\n</PointData>\n<Points>\n<DataArray type="Float32" NumberOfComponents="3" format="ascii">\n')
        fh.write("\n".join(f"{a:.4f} {b:.4f} {c:.4f}" for a, b, c in v))
        fh.write('\n</DataArray>\n</Points>\n<Polys>\n<DataArray type="Int32" Name="connectivity" format="ascii">\n')
        fh.write("\n".join(f"{a} {b} {c}" for a, b, c in f))
        fh.write('\n</DataArray>\n<DataArray type="Int32" Name="offsets" format="ascii">\n')
        fh.write("\n".join(str(3 * (i + 1)) for i in range(len(f))))
        fh.write('\n</DataArray>\n</Polys>\n</Piece>\n</PolyData>\n</VTKFile>\n')


def mirror_z(mesh):
    m = mesh.copy()
    m.vertices[:, 2] *= -1
    m.invert()                       # keep outward normals after mirroring
    return m


def body_props(side, mirror):
    """Mass, COM [m] and inertia about COM [kg m^2] in the exo body frame."""
    total, com_acc, items = 0.0, np.zeros(3), []
    for name, (s, mass, _) in PARTS.items():
        if s != side:
            continue
        m = trimesh.load(os.path.join(CAD, name + ".stl"))
        if mirror:
            m = mirror_z(m)
        m.apply_scale(0.001)
        m.vertices[:, 2] += -LATERAL if mirror else LATERAL
        m.density = mass / m.volume
        items.append(m)
        total += mass
        com_acc += mass * m.center_mass
    com = com_acc / total
    I = np.zeros((3, 3))
    for m in items:
        d = m.center_mass - com
        I += m.moment_inertia + m.mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return total, com, I


src = os.path.join(HERE, "subject01_simbody.osim")
if not os.path.exists(src):
    src = os.path.join(HERE, "Reference_Results", "subject01_simbody.osim")
model = osim.Model(src)
model.setName("subject01_with_BU-Exo")

for leg, mirror in (("r", False), ("l", True)):
    zsign = -1.0 if mirror else 1.0
    for side, parent_name, offset in (("thigh", f"femur_{leg}", (KNEE_IN_FEMUR[0], KNEE_IN_FEMUR[1], zsign * LATERAL)),
                                      ("shank", f"tibia_{leg}", (0.0, 0.0, zsign * LATERAL))):
        mass, com, I = body_props(side, mirror)
        # body frame origin = knee centre on the limb axis; geometry is shifted laterally
        body = osim.Body(f"exo_{side}_{leg}", mass, osim.Vec3(*com),
                         osim.Inertia(I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]))
        for name, (s, _, col) in PARTS.items():
            if s != side:
                continue
            mesh = trimesh.load(os.path.join(CAD, name + ".stl"))
            fname = f"exo_{name}_{leg}.vtp"
            write_vtp(mirror_z(mesh) if mirror else mesh, os.path.join(GEO, fname))
            g = osim.Mesh(fname)
            g.set_scale_factors(osim.Vec3(0.001, 0.001, 0.001))
            g.setColor(osim.Vec3(*col))
            frame = osim.PhysicalOffsetFrame(f"{name}_{leg}_geom", body,
                                             osim.Transform(osim.Vec3(0, 0, zsign * LATERAL)))
            body.addComponent(frame)
            frame.attachGeometry(g)
        model.addBody(body)
        parent = model.getBodySet().get(parent_name)
        weld = osim.WeldJoint(f"exo_{side}_{leg}_weld", parent, osim.Vec3(offset[0], offset[1], 0.0), osim.Vec3(0, 0, 0),
                              body, osim.Vec3(0, 0, 0), osim.Vec3(0, 0, 0))
        model.addJoint(weld)
        print(f"exo_{side}_{leg}: {mass:.2f} kg, COM {np.round(com, 4)} m")

    act = osim.CoordinateActuator(f"knee_angle_{leg}")
    act.setName(f"exo_motor_knee_{leg}")
    act.setOptimalForce(115.0)          # N.m at control = 1 (design torque, A2 analysis)
    act.setMinControl(-1.0)
    act.setMaxControl(1.0)
    model.addForce(act)

model.finalizeConnections()
out = os.path.join(HERE, "subject01_exo.osim")
model.printToXML(out)
print("written", out)
