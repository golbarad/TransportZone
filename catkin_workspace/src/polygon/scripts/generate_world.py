#!/usr/bin/env python3
import argparse, csv, random, math
from pathlib import Path
import xml.etree.ElementTree as E
import cv2, qrcode, yaml
ROOT = Path(__file__).resolve().parents[1]

def el(parent, tag, text=None, **attrs):
    n = E.SubElement(parent, tag, attrs)
    if text is not None: n.text = str(text)
    return n

def geometry(parent, shape, dims):
    g = el(parent, 'geometry'); s = el(g, shape)
    if shape == 'box': el(s, 'size', ' '.join(map(str,dims)))
    elif shape == 'cylinder': el(s,'radius',dims[0]); el(s,'length',dims[1])
    elif shape == 'mesh': el(s,'uri',dims[0]); el(s,'scale',dims[1])
    elif shape == 'plane': el(s,'normal','0 0 1'); el(s,'size', ' '.join(map(str,dims)))

def part(link,name,shape,dims,pose,color=None,material=None,collision=True):
    for kind in (['visual','collision'] if collision else ['visual']):
        p=el(link,kind,name=name+'_'+kind); el(p,'pose',pose); geometry(p,shape,dims)
        if kind=='visual':
            m=el(p,'material')
            if material:
                s=el(m,'script'); el(s,'uri',(ROOT/'models/materials/scripts').as_uri()); el(s,'uri',(ROOT/'models/materials/textures').as_uri()); el(s,'name',material)
            else:
                el(m,'ambient',color); el(m,'diffuse',color)

def model(world,name,x,y,z=0,static=True):
    m=el(world,'model',name=name); el(m,'static',str(static).lower()); el(m,'pose',f'{x} {y} {z} 0 0 0'); l=el(m,'link',name='body'); return l

def texture(name,img,materials):
    path=ROOT/'models/materials/textures'/f'{name}.png'; cv2.imwrite(str(path),img)
    materials.append(f'material NTO/{name}\n{{ technique {{ pass {{ lighting off texture_unit {{ texture {name}.png filtering none }} }} }} }}\n')
    return 'NTO/'+name

def marker(mid):
    d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    if hasattr(cv2.aruco,'generateImageMarker'): img=cv2.aruco.generateImageMarker(d,mid,600)
    else: img=cv2.aruco.drawMarker(d,mid,600)
    return cv2.copyMakeBorder(img,60,60,60,60,cv2.BORDER_CONSTANT,value=255)

def distance_segment(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]; t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)

def generate(seed):
    rng=random.Random(seed); cfg=yaml.safe_load((ROOT/'config/polygon.yaml').read_text()); pc=yaml.safe_load((ROOT/'config/platform.yaml').read_text()); route=pc['route']; segments=list(zip(route,route[1:]+route[:1])); pole=cfg['pole']
    for p in ['models/materials/scripts','models/materials/textures','worlds','ground_truth']: (ROOT/p).mkdir(parents=True,exist_ok=True)
    sdf=E.Element('sdf',version='1.6'); w=el(sdf,'world',name='transport_zone'); ph=el(w,'physics',type='ode',name='physics'); el(ph,'max_step_size',0.004); el(ph,'real_time_update_rate',250)
    inc=el(w,'include'); el(inc,'uri','model://sun'); floor=model(w,'floor',4.5,3.5,-0.05); part(floor,'ground','box',[11,9,.1],'0 0 0 0 0 0','0.65 0.65 0.65 1')
    materials=[]; marks=[]; rows=[]
    for y in range(8):
        for x in range(10):
            mid=y*10+x; mat=texture(f'aruco_{mid}',marker(mid),materials); l=model(w,f'aruco_{mid}',x,y); part(l,'tag','plane',[.36,.36],'0 0 0.001 0 0 0',material=mat,collision=False); marks.append((mid,.3,x,y,0,0,0,0))
    with (ROOT/'config/nto_map.txt').open('w') as f:
        f.write('# id length x y z rot_z rot_y rot_x\n'); f.writelines(' '.join(map(str,m))+'\n' for m in marks)
    l=model(w,'pole',*pole); part(l,'pole','cylinder',[.15,3],'0 0 1.5 0 0 0','0.4 0.4 0.4 1'); rows.append(['pole','pole',*pole,1.5,'',''])
    occupied=[(*pole,.15)]; marker_xy=[(m[2],m[3]) for m in marks]
    def place(radius):
        for _ in range(20000):
            p=(round(rng.uniform(.2,8.8),4),round(rng.uniform(.2,6.8),4))
            if any(math.dist(p,q)<radius+.255+.03 for q in marker_xy): continue
            if any(math.dist(p,(x,y))<radius+r+.04 for x,y,r in occupied): continue
            if any(distance_segment(p,a,b)<radius+.65+.05 for a,b in segments): continue
            occupied.append((*p,radius)); return p
        raise RuntimeError('No collision-free position')
    colors={'red':'1 0 0 1','green':'0 1 0 1','blue':'0 0 1 1','yellow':'1 1 0 1'}; shapes=['cube','cylinder','triangle']; n=cfg['cargo_count']; assert n>=6
    cs=list(colors)+[rng.choice(list(colors)) for _ in range(n-4)]; ss=shapes+[rng.choice(shapes) for _ in range(n-3)]; rng.shuffle(cs); rng.shuffle(ss)
    # Closed triangular prism, 0.25 m wide and 0.2 m high.
    mesh=ROOT/'models/triangle.obj'; mesh.write_text('v -0.125 -0.125 0\nv 0.125 -0.125 0\nv 0 0.125 0\nv -0.125 -0.125 0.2\nv 0.125 -0.125 0.2\nv 0 0.125 0.2\nf 3 2 1\nf 4 5 6\nf 1 2 5\nf 1 5 4\nf 2 3 6\nf 2 6 5\nf 3 1 4\nf 3 4 6\n')
    for i,(c,s) in enumerate(zip(cs,ss)):
        x,y=place(.18); name=f'cargo_{i}'; l=model(w,name,x,y)
        if s=='cube': part(l,'shape','box',[.25,.25,.25],'0 0 .125 0 0 0',colors[c]); h=.25
        elif s=='cylinder': part(l,'shape','cylinder',[.125,.2],'0 0 .1 0 0 0',colors[c]); h=.2
        else: part(l,'shape','mesh',[mesh.as_uri(),'1 1 1'],'0 0 0 0 0 0',colors[c]); h=.2
        rows.append([name,'cargo',x,y,h,c,s])
    for i,code in enumerate(rng.sample(range(10000),cfg['container_count'])):
        x,y=place(.255); name=f'container_{i}'; ident=f'CNT-{code:04d}'; l=model(w,name,x,y); part(l,'box','box',[.36,.36,.1],'0 0 .05 0 0 0','0.8 0.8 0.8 1'); import numpy as np
        img=np.array(qrcode.make(ident).convert('L')); mat=texture(name,img,materials); part(l,'qr','plane',[.35,.35],'0 0 .101 0 0 0',material=mat,collision=False); rows.append([name,'container',x,y,.1,'',ident])
    l=model(w,'mobile_platform',*route[0]); part(l,'deck','box',[.8,.8,.08],'0 0 .36 0 0 0','0.2 0.4 0.8 1'); part(l,'chassis','box',[.65,.6,.18],'0 0 .22 0 0 0','0.2 0.2 0.2 1')
    for x in [-.24,.24]:
        for y in [-.36,.36]: part(l,f'wheel_{x}_{y}','cylinder',[.13,.1],f'{x} {y} .13 1.5707963 0 0','0.08 0.08 0.08 1')
    part(l,'landing','plane',[.48,.48],'0 0 .401 0 0 0',material=texture('aruco_120',marker(120),materials),collision=False)
    (ROOT/'models/materials/scripts/nto.material').write_text('\n'.join(materials)); E.ElementTree(sdf).write(ROOT/'worlds/polygon.world',encoding='utf-8',xml_declaration=True)
    with (ROOT/f'ground_truth/ground_truth_{seed}.csv').open('w',newline='') as f:
        wr=csv.writer(f); wr.writerow(['name','type','x','y','z_top_or_pole_center','color','shape_or_code']); wr.writerows(rows)
    print(f'Generated seed={seed}: {ROOT}/worlds/polygon.world')
if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--seed',type=int,default=42); generate(p.parse_args().seed)
