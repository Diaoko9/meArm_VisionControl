import ezdxf, math, json, sys
from ezdxf import path as ezpath
from shapely.geometry import LineString, Polygon, Point
from shapely.ops import polygonize, unary_union, linemerge
d = ezdxf.readfile(sys.argv[1]); m = d.modelspace()
lines=[]; circles=[]; texts=[]
def handle(e):
    t=e.dxftype()
    if t=='INSERT':
        for v in e.virtual_entities(): handle(v)
        return
    if t in ('TEXT','MTEXT'):
        texts.append((e.dxf.insert.x,e.dxf.insert.y,e.plain_text() if t=='MTEXT' else e.dxf.text)); return
    if t=='CIRCLE':
        c=e.dxf.center; circles.append((c.x,c.y,e.dxf.radius)); return
    try:
        p=ezpath.make_path(e)
        pts=[(v.x,v.y) for v in p.flattening(0.02)]
        if len(pts)>=2: lines.append(LineString(pts))
    except Exception as ex: print('skip',t,ex)
for e in m:
    if e.dxf.layer=='Defpoints': continue
    handle(e)
print(len(lines),'segments',len(circles),'circles',len(texts),'texts')
# snap & polygonize
import numpy as np
from scipy.spatial import cKDTree
ends=[]
for l in lines:
    c=list(l.coords); ends.append(c[0]); ends.append(c[-1])
E=np.array(ends); tree=cKDTree(E)
TOL=float(sys.argv[2]) if len(sys.argv)>2 else 0.3
pairs=tree.query_pairs(TOL)
parent=list(range(len(E)))
def f(i):
    while parent[i]!=i: parent[i]=parent[parent[i]]; i=parent[i]
    return i
for a,b in pairs: parent[f(a)]=f(b)
groups={}
for i in range(len(E)): groups.setdefault(f(i),[]).append(i)
cent={}
for g,idx in groups.items():
    c=E[idx].mean(0)
    for i in idx: cent[i]=tuple(c)
new=[]
for k,l in enumerate(lines):
    c=list(l.coords); c[0]=cent[2*k]; c[-1]=cent[2*k+1]
    if LineString(c).length>1e-6: new.append(LineString(c))
deg={}
for i in range(len(E)): deg[f(i)]=deg.get(f(i),0)+1
print('dangling endpoints:',sum(1 for v in deg.values() if v==1))
merged = unary_union(new)

faces = list(polygonize(merged))
rings=[Polygon(f.exterior.coords) for f in faces]
for (x,y,r) in circles: rings.append(Point(x,y).buffer(r,resolution=64))
rings=[p for p in rings if p.area>0.5]
# dedupe near-identical rings
uniq=[]
for p in sorted(rings,key=lambda p:-p.area):
    if any(abs(p.area-q.area)<0.05*p.area and p.symmetric_difference(q).area<0.05*p.area for q in uniq): continue
    uniq.append(p)
rings=uniq
# containment depth
par={}
for i,p in enumerate(rings):
    rp=p.representative_point(); best=None
    for j,q in enumerate(rings):
        if j!=i and q.area>p.area and q.contains(rp):
            if best is None or q.area<rings[best].area: best=j
    par[i]=best
def depth(i):
    d=0
    while par[i] is not None: i=par[i]; d+=1
    return d
out=[]
for i,p in enumerate(rings):
    if depth(i)%2: continue
    holes=[rings[j] for j in par if par[j]==i]
    shape=Polygon(p.exterior.coords,[h.exterior.coords for h in holes]).buffer(0)
    lab=[t[2] for t in texts if p.contains(Point(t[0],t[1])) and t[2].startswith('#')]
    circ=[(round(h.centroid.x,3),round(h.centroid.y,3),round(math.sqrt(h.area/math.pi),2)) for h in holes if abs(h.length**2/(4*math.pi*h.area)-1)<0.03]
    out.append({'bounds':[round(v,1) for v in p.bounds],'area':round(shape.area),'labels':lab,'nholes':len(holes),'round_holes':circ,'wkt':shape.wkt})
out.sort(key=lambda o:-o['area'])
for k,o in enumerate(out): o['id']=k
json.dump(out,open('parts.json','w'))
print(len(out),'solid parts')
for o in out:
    if o['area']>40: print(o['id'],o['bounds'],o['area'],o['labels'],'holes',o['nholes'],'round',len(o['round_holes']))
