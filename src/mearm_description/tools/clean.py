import json
from shapely import wkt
from shapely.geometry import box
from shapely.ops import unary_union
P=json.load(open('parts.json'))
G={p['id']:wkt.loads(p['wkt']) for p in P}
# split merged side plates (part 2) along x=-34.4
g=G.pop(2); b=g.bounds; mid=(b[0]+b[2])/2
G['2a']=g.intersection(box(b[0]-1,b[1]-1,mid,b[3]+1)); G['2b']=g.intersection(box(mid,b[1]-1,b[2]+1,b[3]+1))
# merge small fragments touching big parts
big=[k for k,v in G.items() if v.area>300]
for k in list(G):
    v=G[k]
    if v.area<60:
        near=[(G[j].distance(v),j) for j in big if G[j].distance(v)<0.6]
        if near:
            j=min(near)[1]; G[j]=unary_union([G[j].buffer(0.35),v.buffer(0.35)]).buffer(-0.35); del G[k]
names={0:'base_plate_26',1:'base_plate_lower',3:'part_01',4:'part_07_servo_frame',5:'forearm_main',6:'part_02_a',7:'part_02_b',
 8:'part_24_gripper_mount',9:'part_21',10:'upper_arm_link_a',11:'part_15_wrist_triangle',12:'link_80_a',13:'part_18',14:'link_80_b',15:'link_80_c',
 16:'upper_arm_link_b',17:'link_80_d',18:'part_17_a',19:'part_17_b',20:'gripper_jaw_right',21:'part_03_a',22:'part_03_b',23:'part_11_elbow_horn_link',
 24:'gripper_part_24',25:'gripper_jaw_left',26:'part_08_a',27:'part_08_b',28:'gripper_part_28','2a':'side_plate_left','2b':'side_plate_right'}
out=[]
for k,v in G.items():
    if v.area<3: continue
    n=names.get(k,f'small_{k}')
    out.append({'key':str(k),'name':n,'area':round(v.area,1),'bounds':[round(x,2) for x in v.bounds],'wkt':v.wkt})
out.sort(key=lambda o:-o['area'])
json.dump(out,open('parts_clean.json','w'))
print(len(out)); print([ (o['name'],o['area']) for o in out])
