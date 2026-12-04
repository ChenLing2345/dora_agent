from pathlib import Path
import xml.etree.ElementTree as E
import math,os
import numpy as np
from .fixtures import valve_station, tool_station

ARM_NAMES=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll']
STATIONS = {
    'point1': (1.74, -1.55),   # valve, southeast
    'point2': (-1.46, 1.45),   # meter, northwest
    'point3': (1.74, 1.45),    # driver, northeast
    'point4': (-1.46, -.35),   # basket, west aisle
}
WAYPOINTS = {'start': (-1.80, -1.55, 0), **{k: (x-.355,y-.015,0) for k,(x,y) in STATIONS.items()}}
# Centre and half-extents (m). The planner and MuJoCo use the same barriers.
WALLS = {
    'central_partition': (0, 0, 1.00, .08),
    'north_shelf': (0, 1.50, .10, .55),
    'south_shelf': (.18, -1.65, .10, .40),
    'west_boundary': (-2.65, 0, .06, 2.55),
    'east_boundary': (2.65, 0, .06, 2.55),
    'north_boundary': (0, 2.55, 2.65, .06),
    'south_boundary': (0, -2.55, 2.65, .06),
}


def numbers(v):return ' '.join(str(float(x)) for x in v)
def camera(parent,name,pos,target,fovy=75):
    z=np.array(pos)-np.array(target);z=z/np.linalg.norm(z)
    x=np.cross([0,0,1],z)
    if np.linalg.norm(x)<.01:x=np.array([1.,0,0])
    x=x/np.linalg.norm(x);y=np.cross(z,x)
    return E.SubElement(parent,'camera',name=name,pos=numbers(pos),xyaxes=numbers(np.r_[x,y]),fovy=str(fovy))

def build_scene(output, model_path=None, patrol_obstacles=0):
    if model_path is None:
        model_path=Path(os.environ.get('ADORA_ARM_MODEL', Path(__file__).resolve().parents[3] / 'dora-moveit2/examples/move_group_demo/models/so101_pickplace_hw_scaled_114.xml'))
    model_path=Path(model_path)
    tree=E.parse(model_path);root=tree.getroot();root.set('model','adora_physical_mission')
    root.find('compiler').set('meshdir',str(model_path.parent/'so101_assets'))
    option=root.find('option');option.set('timestep','.002');option.set('integrator','implicitfast');option.set('cone','elliptic')
    # Correct contact drift in prolonged friction grasps while the planner waits.
    option.set('noslip_iterations','6')
    for tag in ['equality','contact','keyframe']:
        for node in root.findall(tag):root.remove(node)
    default=root.find('default')
    E.SubElement(default,'geom',friction='1.2 .01 .001',condim='4',solref='.008 1')
    for pos in default.findall('.//position'):
        pos.set('kp','250');pos.set('kv','8')
    visual=E.SubElement(root,'visual');E.SubElement(visual,'global',offwidth='1280',offheight='960')
    # MuJoCo scales clipping distances by the scene extent (~10.4 m here).
    # Keep surfaces a few millimetres from the wrist lens in both RGB and depth.
    E.SubElement(visual,'map',znear='.0002',zfar='20')
    asset=root.find('asset')
    # Make the robot match the white/green project hardware instead of the stock yellow mesh.
    for mat in asset.findall('material'):
        if 'so101' in mat.get('name',''):mat.set('rgba','.82 .9 .88 1')
    world=root.find('worldbody');arm=world.find("body[@name='base']");world.remove(arm)
    for n in list(world):world.remove(n)
    E.SubElement(world,'light',pos='0 0 3',dir='0 0 -1',diffuse='.9 .9 .9',directional='true')
    E.SubElement(world,'light',pos='-2 -2 2',dir='1 1 -1',diffuse='.5 .5 .5')
    E.SubElement(world,'geom',name='floor',type='plane',size='4 4 .1',material='groundplane')
    for name,(x,y,hx,hy) in WALLS.items():
        E.SubElement(world,'geom',name=name,type='box',pos=numbers([x,y,.20]),size=numbers([hx,hy,.20]),rgba='.46 .44 .46 1')
    mobile=E.SubElement(world,'body',name='mobile',pos=numbers(WAYPOINTS['start']))
    for name,kind,axis in [('base_x','slide','1 0 0'),('base_y','slide','0 1 0'),('base_yaw','hinge','0 0 1')]:
        E.SubElement(mobile,'joint',name=name,type=kind,axis=axis,damping='15' if kind=='slide' else '3',limited='false')
    E.SubElement(mobile,'geom',name='chassis',type='cylinder',pos='0 0 .18',size='.15 .15',mass='15',rgba='.9 .94 .96 1')
    E.SubElement(mobile,'geom',name='upper_deck',type='box',pos='0 0 .50',size='.13 .12 .04',mass='2',rgba='.08 .15 .19 1')
    # Figure 4 shows a white equipment body, dark deck and a separate camera mast.
    # These pieces describe the exterior; base mass and wheel contacts are already assigned.
    trim = dict(mass='0', contype='0', conaffinity='0')
    for name, pos, half, color in [
        ('body_shell', '0 -.026 .251', '.123 .147 .210', '.88 .90 .88 1'),
        ('bottom_trim', '0 -.026 .055', '.125 .149 .017', '.075 .085 .085 1'),
        ('deck_trim', '0 -.028 .473', '.135 .155 .013', '.095 .105 .11 1'),
        ('chest_mast', '.078 -.116 .594', '.021 .030 .078', '.82 .84 .82 1'),
        ('chest_camera_case', '.097 -.145 .679', '.020 .041 .016', '.08 .09 .10 1'),
    ]:
        E.SubElement(mobile, 'geom', name=name, type='box', pos=pos, size=half, rgba=color, **trim)
    for i in range(3):
        a=i*2*math.pi/3
        E.SubElement(mobile,'geom',name=f'omni_wheel_{i}',type='cylinder',pos=numbers([.13*math.cos(a),.13*math.sin(a),.06]),size='.05 .02',euler=numbers([math.pi/2,0,a]),contype='0',conaffinity='0',rgba='.05 .07 .08 1',mass='.1')
    E.SubElement(mobile,'site',name='lidar',pos='.14 0 .20',size='.008',rgba='.1 .7 .9 1')
    arm.set('pos','0 0 .54');mobile.append(arm)
    camera(mobile,'chest',[.13,-.14,.68],[.6,0,.55],85)
    grip=arm.find(".//body[@name='gripper']")
    jaw=arm.find(".//body[@name='moving_jaw_so101_v1']")
    # Explicit convex finger pads replace the stock demonstration's disabled contacts/weld.
    for body in [grip,jaw]:
        for g in list(body.findall('geom')):
            if g.get('class')=='collision':body.remove(g)
    grip.find("site[@name='pinch']").set('pos','0 0 -.09')
    grip.find("site[@name='pinch']").set('quat','1 0 0 0')
    E.SubElement(grip,'geom',name='fixed_pad',type='box',pos='-.018 0 -.09',size='.006 .017 .025',rgba='.1 .7 .25 1',mass='.005',friction='1.8 .02 .002')
    E.SubElement(jaw,'geom',name='moving_pad',type='box',pos='-.005028 -.063324 .021432',euler='-1.57079632679 0 0',size='.006 .017 .025',rgba='.1 .7 .25 1',mass='.005',friction='1.8 .02 .002')
    E.SubElement(grip,'site',name='press_tcp',pos='-.018 0 -.115',size='.003')
    # Rigid CAD assemblies registered to the corresponding existing joint frames.
    for link in ['base','shoulder','upper_arm','lower_arm','wrist','gripper']:
        body=arm if link=='base' else arm.find(f".//body[@name='{link}']")
        mesh=link+'_cad'
        cad_path=Path(__file__).with_name('assets')/(mesh+'.stl')
        if not cad_path.is_file():
            continue
        if link!='gripper':
            for visual_geom in body.findall("geom[@class='visual']"):
                body.remove(visual_geom)
        E.SubElement(asset,'mesh',name=mesh,file=str(cad_path.resolve()))
        E.SubElement(body,'geom',name=mesh,type='mesh',mesh=mesh,group='2',mass='0',contype='0',conaffinity='0',
                     rgba='.18 .56 .30 1' if link=='gripper' else '.85 .87 .84 1')
    # Source-only checkout: retain joint frames, explicit inertias and collision
    # bodies even when optional visual meshes are absent.
    for mesh_asset in list(asset.findall('mesh')):
        mesh_file = Path(mesh_asset.get('file'))
        if not (model_path.parent/'so101_assets'/mesh_file).is_file():
            mesh_name = mesh_asset.get('name', mesh_file.stem)
            for body in arm.iter('body'):
                for visual_geom in body.findall(f"geom[@mesh='{mesh_name}']"):
                    body.remove(visual_geom)
            asset.remove(mesh_asset)
    camera(grip,'wrist',[.077,.019,-.063],[0,0,-.18],88)
    # Two convex envelopes of the registered CAM335 CAD, separated at the
    # transition to the narrow mounting arm. One hull would fill the air
    # between the wide housing and the attachment at the gripper.
    for part in ('camera_housing', 'camera_mount'):
        hull = Path(__file__).with_name('assets') / (part + '.obj')
        E.SubElement(asset, 'mesh', name=part, file=str(hull))
        E.SubElement(grip, 'geom', name=part+'_collision', type='mesh', mesh=part,
                     contype='4', conaffinity='0', rgba='0 0 0 0', mass='0')
    # Conservative link collisions, avoiding visual mesh convex hulls covering empty spaces.
    for bodyname,end in [('upper_arm',[-.128,-.032,0]),('lower_arm',[-.154,.006,0]),('wrist',[0,-.070,.021])]:
        body=arm.find(f".//body[@name='{bodyname}']")
        E.SubElement(body,'geom',name=bodyname+'_collision',type='capsule',fromto=numbers([0,0,0]+end),size='.012',mass='.01',rgba='.2 .3 .3 .15')
    actuator=root.find('actuator')
    for name in ['base_x','base_y','base_yaw']:
        E.SubElement(actuator,'velocity',name=name,joint=name,kv='180' if name!='base_yaw' else '50',forcerange='-80 80',ctrlrange='-.6 .6')
    for key,(x,y) in STATIONS.items():
        # tabletop and legs; the arm must reach over the near edge.
        E.SubElement(world,'geom',name=key+'_table',type='box',pos=numbers([x+.06,y,.42]),size='.20 .23 .02',rgba='.52 .38 .24 1')
        for dy in [-.18,.18]:E.SubElement(world,'geom',type='box',pos=numbers([x+.13,y+dy,.20]),size='.025 .025 .20',rgba='.22 .24 .28 1')
    valve_station(world,*STATIONS['point1'])
    x,y=STATIONS['point2']
    E.SubElement(world,'geom',name='meter_face',type='cylinder',pos=numbers([x,y,.64]),euler='0 1.57079632679 0',size='.09 .008',rgba='.97 .97 .97 1')
    # A physical red needle; reading must be recovered from camera pixels.
    theta=math.radians(42)
    E.SubElement(world,'geom',name='meter_needle',type='capsule',fromto=numbers([x-.012,y,.64,x-.012,y+.065*math.sin(theta),.64+.065*math.cos(theta)]),size='.0035',rgba='.92 .015 .02 1')
    E.SubElement(world,'geom',name='meter_hub',type='sphere',pos=numbers([x-.016,y,.64]),size='.008',rgba='.05 .05 .05 1')
    for deg in range(-120,121,30):
        a=math.radians(deg)
        E.SubElement(world,'geom',type='capsule',fromto=numbers([x-.010,y+.075*math.sin(a),.64+.075*math.cos(a),x-.010,y+.083*math.sin(a),.64+.083*math.cos(a)]),size='.0015',rgba='.08 .08 .08 1')
    tool_station(asset,world,*STATIONS['point3'])
    x,y=STATIONS['point4']
    E.SubElement(world,'geom',name='basket_bottom',type='box',pos=numbers([x,y,.455]),size='.105 .13 .012',rgba='.1 .65 .32 1')
    for dx,dy,sx,sy in [(-.11,0,.008,.14),(.11,0,.008,.14),(0,-.14,.11,.008),(0,.14,.11,.008)]:
        E.SubElement(world,'geom',name=f'basket_wall_{dx}_{dy}',type='box',pos=numbers([x+dx,y+dy,.515]),size=numbers([sx,sy,.05]),rgba='.12 .65 .35 .75')
    for i in range(patrol_obstacles):
        name=f'patrol_block_{i}'
        body=E.SubElement(world,'body',name=name,mocap='true',pos=f'{i} 4 .25')
        E.SubElement(body,'geom',name=name,type='box',size='.14 .18 .25',rgba='.94 .35 .10 1')
    # Scenario-owned blocker can be moved into the aisle; it really collides and occludes rays.
    blocker=E.SubElement(world,'body',name='fault_blocker',mocap='true',pos='0 3 .25')
    E.SubElement(blocker,'geom',name='blocker',type='box',size='.14 .18 .25',rgba='.85 .12 .12 1')
    camera(world,'overview',[-.8,-3.8,7.6],[0,0,.20],48)
    mobile_geoms = set(mobile.iter('geom'))
    for geom in world.iter('geom'):
        if geom.get('contype')!='0' and geom.get('conaffinity')!='0' and geom not in mobile_geoms:
            geom.set('conaffinity','5')
    E.indent(root)
    output=Path(output);output.parent.mkdir(parents=True,exist_ok=True);tree.write(output,encoding='unicode')
    return output


def offsets(seed):
    return np.random.default_rng(seed).uniform(-.006,.006,(2,2))


def shift_docks(offset):
    original = {k: WAYPOINTS[k] for k in ('point3','point4')}
    for (name, pose), delta in zip(original.items(), offset):
        WAYPOINTS[name] = (pose[0]+delta[0],pose[1]+delta[1],pose[2])
    return original
