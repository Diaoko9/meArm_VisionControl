import math, numpy as np, yourdfpy, sys, os
import os; PKG=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
def fh(fname): return fname.replace('package://mearm_description', PKG)
def servo_to_urdf(b,s,e,g):
    th_e=math.radians(e-90); th_s=math.radians(s)
    return {'base_yaw_joint':math.radians(b-90),'shoulder_joint':th_s,'elbow_joint':th_e-th_s,
            'wrist_joint':-th_e,'finger_left_joint':math.radians(max(0,25-g))}
def code_fk(b,s,e,L0,L1,L2,L3):  # copied from mearm_controller_node.compute_forward_kinematics
    tb,ts,te=math.radians(b),math.radians(s),math.radians(e-90)
    r=L1*math.cos(ts)+L2*math.cos(te)+L3
    return np.array([r*math.cos(tb),r*math.sin(tb),L0+L1*math.sin(ts)+L2*math.sin(te)])
def ik(x,y,z,L0,L1,L2,L3):  # copied from mearm_controller_node.compute_inverse_kinematics (no limit checks)
    b=math.degrees(math.atan2(y,x)); rw=math.hypot(x,y)-L3; zw=z-L0; D=math.hypot(rw,zw)
    a1=math.atan2(zw,rw); a2=math.acos((L1**2+D**2-L2**2)/(2*L1*D)); be=math.acos((L1**2+L2**2-D**2)/(2*L1*L2))
    ts=a1+a2; return b,math.degrees(ts),math.degrees(ts-(math.pi-be))+90
if __name__=='__main__':
    worst=0
    for L in [(68,80,80,58),(52,80,80,38)]:
        urdf=yourdfpy.URDF.load(os.path.join(PKG,'tools','mearm_L%d.urdf'%L[0]),filename_handler=fh,build_scene_graph=True,load_meshes=False)
        rng=np.random.default_rng(0)
        for _ in range(500):
            b,s,e,g=rng.uniform(0,180),rng.uniform(15,165),rng.uniform(15,165),rng.uniform(0,25)
            urdf.update_cfg(servo_to_urdf(b,s,e,g))
            T=urdf.get_transform('tcp_link','base_link'); p=T[:3,3]*1000
            err=np.linalg.norm(p-code_fk(b,s,e,*L)); worst=max(worst,err)
            # gripper must stay level: tcp frame z-axis vertical
            assert abs(T[2,2]-1)<1e-9, 'gripper not level'
        # IK round trip through URDF
        for x,y,z in [(0,135,30),(60,120,30),(-60,120,30),(0,118,132)]:
            b,s,e=ik(x,y,z,*L); urdf.update_cfg(servo_to_urdf(b,s,e,12.5))
            p=urdf.get_transform('tcp_link','base_link')[:3,3]*1000
            print('L0=%d L3=%d target'%(L[0],L[3]),(x,y,z),'-> URDF tcp',np.round(p,3))
    print('max |URDF FK - controller FK| over 1000 random poses: %.2e mm'%worst)
