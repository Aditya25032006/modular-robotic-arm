"""SolidCraft production-scale visual parts and separate DART collision solids."""
from pathlib import Path
import shutil
import xml.etree.ElementTree as E
from math import sin,cos,pi

def install(w,shape):
    def link(key):
        return w.find(f"model[@name='{key}']/link")
    def mesh(l,key,color):
        file='sc_'+key+'.stl'
        shutil.copy(Path(__file__).resolve().parents[4]/'cad'/(key+'.stl'),'description/meshes/'+file)
        v=E.SubElement(l,'visual',name=key)
        g=E.SubElement(E.SubElement(v,'geometry'),'mesh')
        E.SubElement(g,'uri').text='model://modular_arm_sim/meshes/'+file
        E.SubElement(g,'scale').text='.001 .001 .001'
        mat=E.SubElement(v,'material')
        for tag in ['ambient','diffuse']:E.SubElement(mat,tag).text=color
    def box(l,n,size,xyz,color):
        shape(l,n,'box',size,xyz+' 0 0 0',color,False)
    def dynamic(n,m,ii,gravity):
        model=w.find(f"model[@name='{n}']")
        model.find('static').text='false'
        l=link(n)
        E.SubElement(l,'gravity').text=str(gravity).lower()
        a=E.SubElement(l,'inertial')
        E.SubElement(a,'mass').text=str(m)
        i=E.SubElement(a,'inertia')
        for k,val in zip(('ixx','iyy','izz','ixy','ixz','iyz'),[*ii,0,0,0]):
            E.SubElement(i,k).text=str(val)
        return l
    physics=E.SubElement(w,'physics',name='desktop_dart',type='ignored')
    E.SubElement(physics,'max_step_size').text='0.001'
    E.SubElement(physics,'real_time_factor').text='1'
    E.SubElement(w,'plugin',filename='libCellLock.so',name='CellLock')
    steel='0.58 0.68 0.74 1'
    ink='0.035 0.08 0.13 1'
    white='.94 .96 .94 1'
    teal='.025 .53 .50 1'
    gold='.95 .61 .09 1'
    belt=link('conveyor')
    belt.remove(belt.find("visual[@name='ifra_frame']"))
    mesh(belt,'chassis',steel)
    for d in (-1,1):
        box(belt,'inlay'+str(d),'.240 .001 .006',f'0 {d*.0467} .046',ink)
        for x in [-.144,.144]:
            shape(belt,'bearing'+str(d)+str(x),'cylinder','.010 .004',f'{x} {d*.050} .047 1.570796 0 0',ink,False)
            shape(belt,'hub'+str(d)+str(x),'cylinder','.004 .005',f'{x} {d*.050} .047 1.570796 0 0',steel,False)
        for j in range(5):
            box(belt,f'tick{d}_{j}', '.003 .001 .005',f'{.065+j*.005} {d*.049} .057',gold)
        for x in [-.108,.108]:
            box(belt,'shoe'+str(d)+str(x),'.037 .017 .002',f'{x} {d*.042} .001',ink)
            for z in [.035,.056]:
                shape(belt,f'bolt{d}_{x}_{z}','cylinder','.0024 .002',f'{x} {d*.049} {z} 1.570796 0 0',ink,False)
    motor=link('NEMA17')
    box(motor,'bracket','.048 .004 .065','0 .022 -.0145',steel)
    box(motor,'mount','.048 .032 .004','0 .005 -.045',steel)
    for i in range(5):
        box(motor,'fin'+str(i),'.043 .002 .043',f'0 {i*.005-.01} 0',ink)
    for x in [-.0155,.0155]:
        for z in [-.0155,.0155]:
            shape(motor,f'm{x}_{z}','cylinder','.002 .002',f'{x} -.021 {z} 1.570796 0 0',steel,False)
    for name in ('tool_flat','tool_round'):
        l=dynamic(name,.112,[.00010,.00010,.00009],False)
        shape(l,'housing','box','.078 .046 .027','0 0 -.0187 0 0 0',steel)
        l.remove(l.find("visual[@name='housing_visual']"))
    for name in ['block_1','block_2','cylinder_1']:
        vial=name.startswith('cylinder')
        l=dynamic(name,.2,[.00040625,.00040625,.0000625] if vial else [.00004833,.00017333,.00020833],True)
        l.remove(l.find('visual'))
        mesh(l,'vial' if vial else 'carton',white)
        if vial:
            shape(l,'seal','cylinder','.0203 .003','0 0 .0575 0 0 0',teal,False)
            shape(l,'cap','cylinder','.0211 .016','0 0 .0671 0 0 0','.03 .22 .78 1',False)
            for i in range(32):
                t=2*pi*i/32
                shape(l,'rib'+str(i),'box','.001 .0012 .012',f'{.021*cos(t)} {.021*sin(t)} .067 0 0 {t}', '.08 .35 .88 1',False)
            for i,(z,h,color) in enumerate([(-.008,.076,white),(.032,.006,teal),(-.048,.006,teal),(.015,.008,ink),(.004,.002,steel),(-.002,.002,steel)]):
                shape(l,'label'+str(i),'cylinder',f'{.0251+i*.00004} {h}',f'0 0 {z} 0 0 0',color,False)
        else:
            for d in [-1,1]:
                box(l,'seal'+str(d),'.012 .049 .0002',f'{d*.041} 0 .0106','.86 .09 .03 1')
                box(l,'side'+str(d),'.098 .0002 .006',f'0 {d*.025} .003',teal)
            for i,(a,b) in enumerate([(.017,.004),(.004,.017)]):
                box(l,'mark'+str(i),f'{a} {b} .0002','-.022 0 .0106',teal)
            for i in range(3):
                box(l,'print'+str(i),f'{.035-i*.005} .002 .0002',f'.010 {.013-i*.005} .0106',ink)
            for j in range(14):
                box(l,'code'+str(j),f'{.0005*(1+j%3)} .009 .0002',f'{j*.0023} -.012 .0106',ink)
