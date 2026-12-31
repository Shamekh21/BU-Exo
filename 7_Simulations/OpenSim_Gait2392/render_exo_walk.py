r"""
MAM 433 - Renders the walking subject01 model with the BU-Exo modules (video + stills).
Optional: the videos are already in ..\Media.
    pip install opensim pyvista imageio imageio-ffmpeg
    python render_exo_walk.py all
Bone meshes are bundled in .\Geometry (override with the OPENSIM_GEOMETRY env variable).
"""
import os, sys, numpy as np, pyvista as pv, opensim as osim, imageio.v2 as imageio
pv.OFF_SCREEN = True
OS = os.path.dirname(os.path.abspath(__file__))
BONES = os.environ.get('OPENSIM_GEOMETRY', os.path.join(OS, 'Geometry'))   # bone meshes are bundled here
OUT = os.path.join(OS, '..', 'Media')
model = osim.Model(f'{OS}/subject01_exo.osim')
s = model.initSystem()

def read_mot(f):
    L = open(f).read().splitlines(); i = [k for k, l in enumerate(L) if l.strip() == 'endheader'][0]
    return L[i + 1].split('\t'), np.loadtxt(L[i + 2:])
h, d = read_mot(f'{OS}/Reference_Results/subject01_walk1_ik.mot')

# collect frames with geometry
geoms = []   # (frame, polydata, color, opacity)
cache = {}
for fr in model.getComponentsList():
    if not isinstance(fr, osim.Frame) and fr.getConcreteClassName() not in ('Body', 'PhysicalOffsetFrame', 'Ground'):
        continue
    frame = osim.Frame.safeDownCast(fr)
    if frame is None:
        continue
    n = frame.getPropertyByName('attached_geometry').size()
    for i in range(n):
        g = osim.Mesh.safeDownCast(frame.get_attached_geometry(i))
        if g is None:
            continue
        mf = g.get_mesh_file()
        path = os.path.join(OS, 'Geometry', mf) if mf.startswith('exo_') else os.path.join(BONES, mf)
        if not os.path.exists(path) or fr.getName() == 'ground' or 'treadmill' in mf:
            continue
        if path not in cache:
            cache[path] = pv.read(path)
        sf = g.get_scale_factors()
        poly = cache[path].copy()
        poly.points = poly.points * np.array([sf[0], sf[1], sf[2]])
        exo = mf.startswith('exo_')
        c = g.get_Appearance().get_color()
        color = (c[0], c[1], c[2]) if exo else (0.93, 0.91, 0.86)
        geoms.append((frame, poly, color, exo))
print('geometry pieces', len(geoms))

coords = model.getCoordinateSet()
def set_pose(row):
    for k in range(coords.getSize()):
        c = coords.get(k); name = c.getName()
        if name not in h: continue
        v = row[h.index(name)]
        if c.getMotionType() == 1:  # rotational
            v = np.deg2rad(v)
        c.setValue(s, v, False)
    model.assemble(s); model.realizePosition(s)

def transform(frame):
    T = frame.getTransformInGround(s)
    R = np.array([[T.R().get(i, j) for j in range(3)] for i in range(3)])
    p = np.array([T.p().get(i) for i in range(3)])
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = p
    return M

def render(frames_idx, out, size=(1280, 720), cam='side', fps=30):
    pl = pv.Plotter(off_screen=True, window_size=size)
    pl.set_background('#eef2f4', top='#ffffff')
    actors = []
    for frame, poly, color, exo in geoms:
        a = pl.add_mesh(poly.copy(), color=color, smooth_shading=True, specular=0.4 if exo else 0.15,
                        ambient=0.25, diffuse=0.8)
        actors.append(a)
    floor = pv.Plane(center=(1.0, -0.002, 0), direction=(0, 1, 0), i_size=6, j_size=2, i_resolution=24, j_resolution=8)
    pl.add_mesh(floor, color='#c9d1d8', show_edges=True, edge_color='#b3bcc5', opacity=1.0)
    pl.enable_anti_aliasing('ssaa')
    imgs = []
    for k in frames_idx:
        set_pose(d[k])
        for (frame, poly, color, exo), a in zip(geoms, actors):
            a.user_matrix = transform(frame)
        px = model.getBodySet().get('pelvis').getPositionInGround(s).get(0)
        if cam == 'side':
            pl.camera_position = [(px + 0.3, 0.85, 3.2), (px + 0.3, 0.75, 0.0), (0, 1, 0)]
        elif cam == 'knee':
            kp = model.getBodySet().get('tibia_r').getPositionInGround(s)
            pl.camera_position = [(kp.get(0) + 0.9, kp.get(1) + 0.15, kp.get(2) + 1.1), (kp.get(0), kp.get(1) - 0.05, kp.get(2)), (0, 1, 0)]
        else:  # three-quarter
            pl.camera_position = [(px + 2.2, 1.3, 2.4), (px, 0.7, 0.0), (0, 1, 0)]
        pl.render()
        imgs.append(pl.screenshot(return_img=True))
    pl.close()
    return imgs

if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv) > 1 else 'all'
    idx = list(range(0, len(d)))
    if mode in ('all', 'side'):
        imgs = render(idx, None, cam='side')
        imageio.mimsave(f'{OUT}/exo_walk_side.mp4', imgs, fps=30, quality=8)
        imageio.imwrite(f'{OUT}/exo_walk_side_still.png', imgs[55])
    if mode in ('all', 'tq'):
        imgs = render(idx, None, cam='tq')
        imageio.mimsave(f'{OUT}/exo_walk_3q.mp4', imgs, fps=30, quality=8)
        imageio.imwrite(f'{OUT}/exo_walk_3q_still.png', imgs[40])
        small = [im[::2, ::2] for im in imgs[::2]]
        imageio.mimsave(f'{OUT}/exo_walk_3q.gif', small, duration=1 / 15, loop=0)
    if mode in ('all', 'knee'):
        imgs = render(idx, None, cam='knee', size=(900, 900))
        imageio.mimsave(f'{OUT}/exo_knee_closeup.mp4', imgs, fps=30, quality=8)
        imageio.imwrite(f'{OUT}/exo_knee_closeup_still.png', imgs[60])
    print('done')
