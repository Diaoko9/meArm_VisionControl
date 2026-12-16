"""Extrude MeArm V3 laser-cut parts (3 mm acrylic) and assemble per-link meshes."""
import json, numpy as np, trimesh
from shapely import wkt
from shapely.geometry import Polygon
OUT='meshes'
T=3.0; RHO=1190.0  # acrylic kg/m^3
P={o['name']:wkt.loads(o['wkt']) for o in json.load(open('tools/parts_clean.json'))}

def extrude(g):
    polys=list(g.geoms) if hasattr(g,'geoms') else [g]
    ms=[trimesh.creation.extrude_polygon(p.simplify(0.02),T) for p in polys if p.area>1]
    m=trimesh.util.concatenate(ms); m.apply_translation([0,0,-T/2]); return m

# ---- 1) every part, mm, centred on its own centroid (for FreeCAD / printing)
for n,g in P.items():
    m=extrude(g); c=g.centroid; m.apply_translation([-c.x,-c.y,0]); m.export(f'{OUT}/parts/{n}.stl')

# rotation helpers (proper rotations, det=+1), map DXF plate (x,y,z) -> link frame
R_YZ_x2Y = np.array([[0,0,1],[1,0,0],[0,1,0]])   # dxf x->Y, y->Z, thickness->X
R_YZ_y2Y = np.array([[0,0,-1],[0,1,0],[1,0,0]])  # dxf y->Y, x->Z, thickness->-X
R_flipY  = np.diag([1,-1,-1])                     # dxf x->X, y->-Y (plate flipped), horizontal
R_base   = np.array([[0,1,0],[-1,0,0],[0,0,1]])   # dxf x->-Y (long axis front/back), y->X

def place(name, anchor, R, offset):
    m=extrude(P[name]); m.apply_translation([-anchor[0],-anchor[1],0])
    M=np.eye(4); M[:3,:3]=R; m.apply_transform(M); m.apply_translation(offset); return m

links={}
# base_link: plate #26 lying on the desk, base axis at centre of its large window
links['base']=[place('base_plate_26',(200.4,54.1),R_base,(0,0,T/2))]
# turret (frame origin at SHOULDER PIVOT, i.e. URDF places this mesh at z=L0):
# side plates stand in the arm (Y-Z) plane; servo window centre + 5.5 mm shaft offset on the pivot
links['turret']=[place('side_plate_left',(-57.8+5.5,158.5),R_YZ_x2Y,(-22,0,0)),
                 place('side_plate_right',(-11.0+5.5,158.5),R_YZ_x2Y,(22,0,0))]
# upper arm: two 80 mm uprights, bottom hole on the shoulder axis, pointing +Y
links['upper_arm']=[place('upper_arm_link_a',(311.693,10.431),R_YZ_y2Y,(12,0,0)),
                    place('upper_arm_link_b',(29.016,14.362),R_YZ_y2Y,(-12,0,0))]
# forearm: main link, elbow hole on axis, 80 mm to wrist, 35 mm rear lever
links['forearm']=[place('forearm_main',(-55.396,185.1),R_YZ_x2Y,(0,0,0))]
# gripper base: servo mount horizontal, behind the jaw pivots (frame = wrist pivot)
R_z90=np.array([[0,-1,0],[1,0,0],[0,0,1]])
links['gripper']=[place('part_24_gripper_mount',(265.0,117.7),R_z90,(0,8,-4.5))]
# fingers: frame = jaw pivot, jaws point +Y
links['finger_left']=[place('gripper_jaw_left',(47.0,89.0),R_flipY,(0,0,0))]
links['finger_right']=[place('gripper_jaw_right',(66.3,85.2),R_flipY,(0,0,0))]

inert={}
for k,ms in links.items():
    m=trimesh.util.concatenate(ms); m.apply_scale(0.001)   # -> metres
    m.export(f'{OUT}/visual/{k}.stl')
    mm=m.copy(); 
    if not mm.is_watertight: trimesh.repair.fill_holes(mm)
    mm.density=RHO
    inert[k]={'mass':float(mm.mass),'com':mm.center_mass.tolist(),'I':mm.moment_inertia.tolist(),'watertight':bool(mm.is_watertight),
              'bounds':m.bounds.tolist()}
    print(k,'mass %.1f g'%(mm.mass*1000),'watertight',mm.is_watertight,'bounds(mm)',np.round(m.bounds*1000,1).tolist())
json.dump(inert,open('tools/inertia.json','w'),indent=1)
