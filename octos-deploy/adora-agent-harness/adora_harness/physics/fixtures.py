"""Competition fixtures reconstructed from figures 5 and 7. Lengths in metres."""
import math
import xml.etree.ElementTree as ET

import numpy as np

BLACK = '.08 .09 .10 1'
STEEL = '.55 .57 .59 1'
RED = '.86 .045 .032 1'
YELLOW = '1 .73 .035 1'


def vector(values):
    return ' '.join(f'{v:.8g}' for v in values)


def geom(body, name, kind, pos, size, color, **attributes):
    return ET.SubElement(body, 'geom', name=name, type=kind, pos=vector(pos),
                         size=vector(size), rgba=color, **attributes)


def valve_station(world, x, y):
    # Front of the pipe faces the approaching camera. Positive hinge angle
    # rotates its right-pointing lever towards the ground.
    px, py, pz = x-.088, y+.075, .595
    for name,z,r,h in [('pipe',.575,.047,.135), ('upper_socket',.694,.053,.021),
                       ('lower_socket',.463,.052,.022)]:
        geom(world,'valve_'+name,'cylinder',(px+.087,py,z),(r,h),'.94 .93 .88 1')
    face={'quat':'.70710678 0 .70710678 0'}
    geom(world,'valve_flange','cylinder',(px+.039,py,pz),(.048,.017),STEEL,**face)
    geom(world,'valve_dial','cylinder',(px+.020,py,pz),(.043,.003),'.12 .14 .15 1',**face)
    # Figure 5: the short index opposite the grip sweeps from left to top.
    visual = dict(contype='0', conaffinity='0', mass='0')
    def stroke(parent, name, start, end, radius, color):
        ET.SubElement(parent, 'geom', name=name, type='capsule',
                      fromto=vector((*start, *end)), size=str(radius), rgba=color, **visual)
    for i in range(10):
        a = math.radians(10*i)
        inner = .034 if i % 3 == 0 else .038
        stroke(world, f'valve_mark_{i}', (px+.015, py+inner*math.cos(a), pz+inner*math.sin(a)),
               (px+.015, py+.042*math.cos(a), pz+.042*math.sin(a)), .0009, YELLOW)
    # Retaining ring and the dark recess behind the rotating lever plate.
    for i in range(36):
        a, b = i*math.tau/36, (i+1)*math.tau/36
        stroke(world, f'valve_rim_{i}', (px+.013, py+.045*math.cos(a), pz+.045*math.sin(a)),
               (px+.013, py+.045*math.cos(b), pz+.045*math.sin(b)), .0017, STEEL)
    body=ET.SubElement(world,'body',name='valve',pos=vector((px,py,pz)))
    ET.SubElement(body,'joint',name='valve_hinge',type='hinge',axis='1 0 0',range='0 1.5707963',damping='.08',frictionloss='.02')
    geom(body,'valve_hub','cylinder',(0,0,0),(.013,.013),STEEL,mass='.012',**face)
    geom(body,'valve_lever','box',(0,-.036,0),(.005,.035,.007),STEEL,mass='.012')
    geom(body,'orange_handle','ellipsoid',(0,-.091,0),(.012,.052,.014),'1 .33 .012 1',mass='.035')
    geom(body, 'index_plate', 'box', (-.006,.008,0), (.003,.027,.006), STEEL, **visual)
    stroke(body, 'valve_index', (-.009,.031,0), (-.009,.041,0), .002, '.86 .89 .88 1')
    for i in range(6):
        a, b = i*math.tau/6, (i+1)*math.tau/6
        stroke(body, f'stem_nut_{i}', (-.015,.014*math.cos(a),.014*math.sin(a)),
               (-.015,.014*math.cos(b),.014*math.sin(b)), .0022, '.37 .39 .40 1')
    geom(body, 'valve_lever_fastener', 'cylinder', (-.007,-.033,0), (.0045,.003),
         '.30 .32 .32 1', **face, **visual)
    ET.SubElement(body,'site',name='valve_tip',pos='0 -.141 0',size='.002')


def rack_plate(asset, world, x, y, z, name):
    # Annular cells form round through-holes in the rendered surface. Independent
    # collision strips keep each aperture open in the convex collision engine.
    pitch=.028
    hole=.006
    half=.002
    verts=[]; faces=[]
    for col in range(-4,5):
        for row in range(-1,2):
            cx,cy=row*pitch,col*pitch
            base=len(verts)
            for height in [-half,half]:
                for ring in ['outer','inner']:
                    for i in range(16):
                        a=i*math.pi/8
                        c,s=math.cos(a),math.sin(a)
                        r=hole if ring=='inner' else pitch/2/max(abs(c),abs(s))
                        verts.append((cx+r*c,cy+r*s,height))
            for i in range(16):
                j=(i+1)%16
                for a,b,c,d in [(32+i,32+j,48+j,48+i),(i,16+i,16+j,j),
                                (16+i,48+i,48+j,16+j),(i,j,32+j,32+i)]:
                    faces.extend([(base+a,base+b,base+c),(base+a,base+c,base+d)])
    if asset.find("mesh[@name='rack_perforations']") is None:
        ET.SubElement(asset,'mesh',name='rack_perforations',vertex=vector(np.ravel(verts)),face=' '.join(map(str,np.ravel(faces))))
    ET.SubElement(world,'geom',name=name,type='mesh',mesh='rack_perforations',pos=vector((x,y,z)),rgba=BLACK,contype='0',conaffinity='0')
    for axis,count in [(0,3),(1,9)]:
        width=count*pitch
        for k in range(count+1):
            low=max(-width/2,(k-count/2)*pitch-pitch/2+hole)
            high=min(width/2,(k-count/2)*pitch+pitch/2-hole)
            pos=[x,y,z];size=[1.5*pitch,4.5*pitch,half]
            pos[axis]+=(low+high)/2;size[axis]=(high-low)/2
            geom(world,f'{name}_web_{axis}_{k}','box',pos,size,'0 0 0 0')


def driver_grip(asset, body):
    # Surface of revolution: small neck above the yellow collar and a fuller palm end.
    profile = [(-.036, .008), (-.028, .0095), (-.018, .009), (-.007, .0115),
               (.006, .0145), (.017, .015), (.027, .0138), (.036, .0105), (.040, .006)]
    count = 24
    vertices = [(r*math.cos(i*math.tau/count), r*math.sin(i*math.tau/count), z)
                for z, r in profile for i in range(count)]
    faces = []
    for row in range(len(profile)-1):
        for i in range(count):
            p, q = row*count+i, row*count+(i+1)%count
            faces.extend([(p, q, q+count), (p, q+count, p+count)])
    last = (len(profile)-1)*count
    for i in range(1, count-1):
        faces.extend([(0, i+1, i), (last, last+i, last+i+1)])
    ET.SubElement(asset, 'mesh', name='driver_grip_profile', vertex=vector(np.ravel(vertices)),
                  face=' '.join(map(str, np.ravel(faces))))
    ET.SubElement(body, 'geom', name='driver_grip_surface', type='mesh', mesh='driver_grip_profile',
                  rgba=RED, mass='0', contype='0', conaffinity='0')


def tool_station(asset,world,x,y):
    # The occupied slot is forward and left of the rack centre (camera view).
    rx,ry=x+.028,y-.028
    for z,name in [(.452,'lower_rack'),(.536,'upper_rack')]:
        rack_plate(asset,world,rx,ry,z,name)
    for i,dx in enumerate([-.040,.040]):
        for j,dy in enumerate([-.118,.118]):
            geom(world,f'post_{i}_{j}','cylinder',(rx+dx,ry+dy,.506),(.004,.066),STEEL)
            geom(world,f'post_cap_{i}_{j}','cylinder',(rx+dx,ry+dy,.574),(.005,.0025),BLACK)
    body=ET.SubElement(world,'body',name='screwdriver',pos=vector((x,y,.58)))
    ET.SubElement(body,'freejoint',name='screwdriver_free')
    geom(body,'screwdriver_handle','capsule',(0,0,.002),(.014,.026),'0 0 0 0',mass='.041',friction='1.8 .02 .002')
    driver_grip(asset, body)
    geom(body,'driver_crown','ellipsoid',(0,0,.039),(.011,.011,.005),YELLOW,mass='.003')
    geom(body,'driver_collar','ellipsoid',(0,0,-.035),(.012,.012,.009),YELLOW,mass='.006')
    for i in range(6):
        a=i*math.pi/3
        geom(body,f'grip_flute_{i}','ellipsoid',(.0139*math.cos(a),.0139*math.sin(a),.015),(.0016,.0016,.012),'.56 .025 .023 1',mass='0',contype='0',conaffinity='0')
    geom(body,'screwdriver_shaft','cylinder',(0,0,-.084),(.003,.044),'.52 .045 .032 1',mass='.012')
    geom(body,'driver_tip','cylinder',(0,0,-.1335),(.0028,.0055),STEEL,mass='.002')
