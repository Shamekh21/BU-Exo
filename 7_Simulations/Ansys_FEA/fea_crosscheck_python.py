# Independent FEA cross-check of the shank upright (gmsh + scikit-fem).
# Optional: pip install gmsh scikit-fem meshio ; python fea_crosscheck_python.py 3.0
# Same boundary conditions as the Ansys project BU_Exo_Shank.wbpj.
import gmsh, numpy as np, meshio, sys, json
from skfem import *
from skfem.models.elasticity import linear_elasticity, lame_parameters
from skfem.helpers import dot
import os; step=os.path.join(os.path.dirname(os.path.abspath(__file__)),'04_Shank_Upright.step')
h=float(sys.argv[1]) if len(sys.argv)>1 else 2.0
gmsh.initialize(); gmsh.option.setNumber('General.Terminal',0)
gmsh.model.occ.importShapes(step); gmsh.model.occ.synchronize()
gmsh.option.setNumber('Mesh.MeshSizeMax',h); gmsh.option.setNumber('Mesh.MeshSizeMin',h/3)
gmsh.option.setNumber('Mesh.MeshSizeFromCurvature',12)
gmsh.model.mesh.generate(3)
gmsh.write('./shank.msh'); gmsh.finalize()
m=meshio.read('./shank.msh')
tets=np.vstack([c.data for c in m.cells if c.type=='tetra'])
mesh=MeshTet(m.points.T.copy(), tets.T.copy())
print('nodes',mesh.p.shape[1],'tets',mesh.t.shape[1])
e=ElementVector(ElementTetP2()); ib=Basis(mesh,e)
lam,mu=lame_parameters(71700.0,0.33)
K=asm(linear_elasticity(lam,mu),ib)
# --- boundary facets
fm=mesh.facets_satisfying
def on_hole(xc,yc,r,tol=0.15):
    return lambda x: np.abs(np.sqrt((x[0]-xc)**2+(x[1]-yc)**2)-r)<tol
bolt=[(30*np.cos(a),30*np.sin(a)) for a in np.deg2rad(np.arange(0,360,60))]
fixed_f=np.concatenate([mesh.facets_satisfying(on_hole(x,y,2.75)) for x,y in bolt])
load_f=np.concatenate([mesh.facets_satisfying(on_hole(0,yy,2.75)) for yy in (-180,-220)])
print('fixed facets',len(fixed_f),'load facets',len(load_f))
D=ib.get_dofs(fixed_f).all()
fb=FacetBasis(mesh,e,facets=load_f)
area=asm(Functional(lambda w: 1.0+0*w.x[0]), FacetBasis(mesh,ElementTetP1(),facets=load_f))
F=575.0
@LinearForm
def trac(v,w):
    return F/area*v[0]
f=asm(trac,fb)
u=solve(*condense(K,f,D=D))
# von Mises at quadrature points -> project to P1
from skfem.helpers import sym_grad, eye, trace, ddot
db=ib.with_element(ElementTetDG(ElementTetP1()))
ui=ib.interpolate(u)
def vm(w):
    E=sym_grad(w['u']); S=2*mu*E+lam*eye(trace(E),3)
    s=S; return np.sqrt(0.5*((s[0,0]-s[1,1])**2+(s[1,1]-s[2,2])**2+(s[2,2]-s[0,0])**2+6*(s[0,1]**2+s[1,2]**2+s[0,2]**2)))
vmq=vm({'u':ui})
vmax=vmq.max()
# location of max
X=ib.global_coordinates().value
idx=np.unravel_index(np.argmax(vmq),vmq.shape)
loc=X[:,idx[0],idx[1]]
# section stress: max vm among quad points with |y+60|<2 and away from holes
sel=(np.abs(X[1]+60)<2)
sec=vmq[sel].max()
ux=u[ib.nodal_dofs[0]]; disp=np.sqrt(sum(u[ib.nodal_dofs[i]]**2 for i in range(3)))
print(f'max von Mises {vmax:.1f} MPa at x={loc[0]:.1f} y={loc[1]:.1f} z={loc[2]:.1f}')
print(f'max von Mises on section y=-60 mm: {sec:.1f} MPa')
print(f'max total deformation {disp.max():.3f} mm')
json.dump(dict(h=h,nodes=int(mesh.p.shape[1]),vm_max=float(vmax),loc=[float(v) for v in loc],vm_sec60=float(sec),umax=float(disp.max())),open(f'./res_{h}.json','w'))
