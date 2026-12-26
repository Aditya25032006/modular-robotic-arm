"""Opposed 5 mm rack slides for the FR1 16-tooth, module 1.25 pinion."""
from math import pi, sqrt
from pathlib import Path
import struct
import xml.etree.ElementTree as E
import numpy as np

STEEL = '.52 .63 .71 1'
DARK = '.07 .115 .16 1'
BRASS = '.87 .50 .13 1'
TEAL = '.025 .67 .63 1'
GREEN = '.10 .68 .29 1'


def rack_mesh(side):
    # A continuous extruded rack with flat tooth tips. Positive X slide
    # runs above the gear, negative X below. Coordinates are in mm.
    pitch = pi*1.25
    outline = [(-25,16.9),(-25,11.7)]
    for i in range(-6,5):
        x = (i+.5)*pitch
        outline.extend([(x-1.49,11.7),(x-.45,8.88),(x+.45,8.88),(x+1.49,11.7)])
    outline.extend([(25,11.7),(25,16.9)])
    # Break into trapezoidal strips across the tooth profile.
    triangles=[]
    for a,b in zip(outline[1:-2],outline[2:-1]):
        corners=[a,b,(b[0],16.9),(a[0],16.9)]
        for z in (-31.,-25.):
            v=[(side*x,side*y,z) for x,y in corners]
            if z< -28:v.reverse()
            triangles.extend([(v[0],v[1],v[2]),(v[0],v[2],v[3])])
    for a,b in zip(outline,outline[1:]+outline[:1]):
        v=[(side*x,side*y,z) for (x,y),z in [(a,-31),(b,-31),(b,-25),(a,-25)]]
        triangles.extend([(v[0],v[1],v[2]),(v[0],v[2],v[3])])
    path=Path('description/meshes')/f'fr_rack_{side}.stl'
    with path.open('wb') as f:
        f.write(struct.pack('<80sI',b'FR1 opposed rack',len(triangles)))
        for tri in np.array(triangles):
            n=np.cross(tri[1]-tri[0],tri[2]-tri[0])
            f.write(struct.pack('<12fH',*(n/np.linalg.norm(n)),*tri.flatten(),0))
    return path.name


def build(body, model, shape, bottle):
    def primitive(link,name,kind,size,xyz,color):
        shape(link,name,kind,' '.join(str(d/1000) for d in size),
              ' '.join(str(d/1000) for d in xyz)+' 0 0 0',color,False)
    def box(*args):
        primitive(args[0],args[1],'box',*args[2:])
    def cyl(*args):
        primitive(args[0],args[1],'cylinder',*args[2:])
    def moving(name,axis,limit,rotary=False):
        link=E.SubElement(model,'link',name=name)
        E.SubElement(link,'gravity').text='false'
        inertial=E.SubElement(link,'inertial')
        E.SubElement(inertial,'mass').text='.009' if rotary else '.019'
        inertia=E.SubElement(inertial,'inertia')
        for k in ('ixx','iyy','izz'):
            E.SubElement(inertia,k).text='0.000001' if rotary else '0.000021'
        joint=E.SubElement(model,'joint',name=name+'_drive',type='revolute' if rotary else 'prismatic')
        E.SubElement(joint,'parent').text='body'
        E.SubElement(joint,'child').text=name
        ax=E.SubElement(joint,'axis')
        E.SubElement(ax,'xyz').text=axis
        lim=E.SubElement(ax,'limit')
        E.SubElement(lim,'lower').text='0'
        E.SubElement(lim,'upper').text=str(limit)
        return link
    pinion=moving('pinion','0 0 1',.5,True)
    for name in ('shaft','rotor','pinion'):
        v=body.find(f"visual[@name='{name}']")
        body.remove(v)
        pinion.append(v)
        for tag in ('ambient','diffuse'):
            v.find('material/'+tag).text=BRASS if name=='pinion' else STEEL
    cyl(pinion,'hub',(5.8,2.6),(0,0,-32.2),DARK)
    box(pinion,'index',(7,1.3,.5),(1,0,-33.6),BRASS)
    for side,key in ((1,'right'),(-1,'left')):
        box(body,key+'_rail',(76,5,4),(0,side*20,-34.4),DARK)
        for x in (-32,32):
            cyl(body,key+str(x),(1.7,1),(x,side*20,-36.8),STEEL)
        slide=moving(key,f'{-side} 0 0',.005)
        rack=E.SubElement(slide,'visual',name='rack')
        mesh=E.SubElement(E.SubElement(rack,'geometry'),'mesh')
        E.SubElement(mesh,'uri').text='model://modular_arm_sim/meshes/'+rack_mesh(side)
        E.SubElement(mesh,'scale').text='.001 .001 .001'
        mat=E.SubElement(rack,'material')
        for tag in ('ambient','diffuse'):E.SubElement(mat,tag).text=STEEL
        x=side*32.8
        box(slide,'runner',(9,5,11),(side*22,side*14,-35),STEEL)
        box(slide,'arm',(17,6,5),(side*26,side*14,-40),DARK)
        box(slide,'crosshead',(6,34,6),(x,0,-42),DARK)
        for y in (-8,8):
            cyl(slide,'bolt'+str(y),(1.55,1),(x,y,-45.4),STEEL)
        if bottle:
            # Two rubber-sleeved posts tangent to a 25 mm radius bottle.
            for j,y in enumerate((-12,12)):
                cx=side*(5+sqrt(29**2-y**2))
                cyl(slide,'stem'+str(j),(3,28),(cx,y,-58),STEEL)
                cyl(slide,'collar'+str(j),(4.4,4),(cx,y,-47),BRASS)
                cyl(slide,'pad'+str(j),(4,22),(cx,y,-80),TEAL)
                cyl(slide,'tip'+str(j),(3.5,1),(cx,y,-91.5),DARK)
        else:
            box(slide,'back',(3.5,32,17),(side*34,0,-53.5),STEEL)
            box(slide,'pad',(2.5,32,16),(side*31.25,0,-54),GREEN)
