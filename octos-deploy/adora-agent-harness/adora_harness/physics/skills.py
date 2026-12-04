"""Feedback controllers. Targets come from rendered RGB-D; motion uses actuator ctrl."""
import math,heapq
from functools import lru_cache
from scipy.optimize import least_squares
import numpy as np
from .scene import STATIONS,WAYPOINTS,WALLS

class PhysicalSkills:
    def __init__(self,world,faults=False,obstacle_leg='point1',obstacle_seed=None,obstacles=None):
        self.obstacle_leg=obstacle_leg
        self.obstacles=faults if obstacles is None else obstacles
        self.obstacle_seed=int(np.random.SeedSequence().generate_state(1)[0]) if obstacle_seed is None else obstacle_seed
        self.obstacle_rng=np.random.default_rng(self.obstacle_seed)
        self.w=world;self.faults=faults;self.injected=set();self.dynamic_obstacles=[]
        self.last_navigation=None;self.grasped=False;self.meter_reading=None;self.last_reason=''
        self.grip_nominal=world.model.actuator_forcerange[world.grip_u].copy()
        self.initial_object_height=float(world.data.body('screwdriver').xpos[2])

    def path(self,start,goal,obstacles=None):
        obstacles=self.dynamic_obstacles if obstacles is None else obstacles
        res=.05;lo=np.array([-2.6,-2.5]);hi=np.array([2.6,2.5])
        def grid(p):return tuple(np.rint((np.array(p)-lo)/res).astype(int))
        def point(g):return lo+np.array(g)*res
        @lru_cache(maxsize=None)
        def blocked(g):
            p=point(g)
            if np.any(p<lo) or np.any(p>hi):return True
            for x,y,hx,hy in WALLS.values():
                if abs(p[0]-x)<hx+.27 and abs(p[1]-y)<hy+.42:return True
            for x,y in STATIONS.values():
                if abs(p[0]-(x+.06))<.37 and abs(p[1]-y)<.40:return True
                # The horizontal scan intersects both supporting legs, including
                # the one on the far side when strafing past a workstation.
                if abs(p[0]-(x+.13))<.295 and any(abs(p[1]-y-dy)<.445 for dy in (-.18,.18)):return True
            return False
        @lru_cache(maxsize=None)
        def dynamic_clearance(g):
            x,y=point(g)
            return min((max(abs(x-ox)-.41, abs(y-oy)-.60)
                        for ox,oy in obstacles),default=math.inf)

        def accessible(u,v):
            if blocked(v):return False
            clearance=dynamic_clearance(v)
            # A stop at a corner can already be inside the *planning margin*.
            # Permit only outward steps there. Live scan checks every movement.
            return clearance>=0 or clearance>dynamic_clearance(u)+1e-8

        a,b=grid(start),grid(goal);q=[(0,a)];cost={a:0};parent={}
        while q:
            _,u=heapq.heappop(q)
            if u==b:
                route=[point(u)]
                while u!=a:u=parent[u];route.append(point(u))
                return route[::-1]
            for dx,dy in [(1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)]:
                v=(u[0]+dx,u[1]+dy)
                if not accessible(u,v) or (dx and dy and (not accessible(u,(u[0]+dx,u[1])) or not accessible(u,(u[0],u[1]+dy)))):continue
                c=cost[u]+math.hypot(dx,dy)
                if c<cost.get(v,float('inf')):
                    cost[v]=c;parent[v]=u;heapq.heappush(q,(c+np.linalg.norm(np.array(v)-b),v))
        raise RuntimeError('no_collision_free_base_path')

    def halt_base(self):
        with self.w.lock:
            for name in ['base_x','base_y','base_yaw']:self.w.data.ctrl[self.w.model.actuator(name).id]=0
        self.w.advance(.25)

    def navigation(self,waypoint, carrying=None):
        w=self.w;goal=np.array(WAYPOINTS[waypoint]);self.last_navigation=waypoint
        if carrying is None:carrying=waypoint=="point4"
        w.dock_pose=None
        path=self.path(w.base()[:2],goal[:2])
        # Keep all turns; skip intermediate cells on each straight leg.
        turns=[path[i] for i in range(1,len(path)-1)
               if not np.allclose(path[i]-path[i-1],path[i+1]-path[i])]
        trace=[w.base()[:2].tolist()]
        w.event('navigation_path',waypoint=waypoint,points=len(path),route=[p.tolist() for p in path],dynamic_obstacles=self.dynamic_obstacles)
        if self.obstacles and waypoint==self.obstacle_leg and 'obstacle' not in self.injected:
            candidates=[pt for pt in path if np.linalg.norm(pt-path[0])>.95
                        and np.linalg.norm(pt-path[-1])>.95
                        and all(np.linalg.norm(pt-np.array(pose[:2]))>.75 for pose in WAYPOINTS.values())]
            if not candidates:
                raise RuntimeError('no_valid_obstacle_location')
            obstacle_xy=candidates[self.obstacle_rng.integers(len(candidates))].tolist()
            with w.lock:w.data.mocap_pos[w.model.body('fault_blocker').mocapid[0]]=[*obstacle_xy,.25]
            self.injected.add('obstacle');w.event('故障注入：通道出现实体障碍物',center=obstacle_xy,waypoint=waypoint,seed=self.obstacle_seed)
        starttime=w.data.time
        for index,target in enumerate(turns+[goal[:2]]):
            tolerance=.005 if index==len(turns) else .035
            while np.linalg.norm(target-w.base()[:2])>tolerance:
                delta=target-w.base()[:2];direction=delta/max(np.linalg.norm(delta),.001)
                if np.linalg.norm(w.base()[:2]-trace[-1])>.04:trace.append(w.base()[:2].tolist())
                with w.lock:
                    reading=w.lidar.blocking_return(w.base(), direction*min(.28,np.linalg.norm(delta)))
                    scan_time=w.lidar.time
                if reading is not None:
                    hit,distance=reading
                    # Inflate the sensed surface for the next A* search. The planner
                    # receives the lidar hit, never the injected obstacle coordinates.
                    estimate=hit+direction*.14
                    self.dynamic_obstacles.append(estimate.tolist())
                    self.halt_base();self.last_reason='obstacle_detected'
                    w.event('雷达扫描检测阻挡，停止底盘',range_m=distance,hit=hit.tolist(),
                            scan_time=scan_time,trace=trace)
                    return
                if carrying and not self.grasped:
                    raise RuntimeError('payload_not_grasped')
                if carrying and w.data.body('screwdriver').xpos[2]<.62:
                    self.halt_base()
                    raise RuntimeError('payload_lost_during_transport')
                max_speed=.23 if carrying else .32
                velocity=np.clip(delta*3,-max_speed,max_speed)
                with w.lock:
                    w.data.ctrl[w.model.actuator('base_x').id]=velocity[0]
                    w.data.ctrl[w.model.actuator('base_y').id]=velocity[1]
                    w.data.ctrl[w.model.actuator('base_yaw').id]=(goal[2]-w.base()[2])*3
                w.advance(.03)
                if w.data.time-starttime>100:raise TimeoutError('navigation_timeout')
        w.dock_pose=goal.copy()
        self.halt_base();self.last_reason='';w.event('到达工位',waypoint=waypoint,pose=w.base().tolist(),trace=trace+[w.base()[:2].tolist()])

    def valve_axis(self):
        cloud = self.w.locate('orange')
        center = np.median(cloud, axis=0)
        axis = np.linalg.svd(cloud-cloud.mean(axis=0), full_matrices=False)[2][0]
        angle = math.atan2(abs(axis[2]), np.linalg.norm(axis[:2]))
        return center, angle

    def valve(self, target_state='open'):
        if target_state not in ('open','closed'):
            raise ValueError('unsupported valve target')
        w=self.w
        center, angle=self.valve_axis()
        self.last_reason=''
        joint=w.state()['valve_angle_deg']
        self.valve_action={'initial_hinge_deg':joint,'initial_camera_deg':math.degrees(angle),
                           'start_sim_time':float(w.data.time),'motion':'actuated'}
        if (target_state=='closed' and joint<10 and math.degrees(angle)<18 or
                target_state=='open' and joint>80 and math.degrees(angle)>72):
            self.valve_action['motion']='already_at_target'
            w.event('现场观测已满足目标',target_state=target_state,angle_deg=math.degrees(angle))
            return
        if target_state=='closed' or angle>math.radians(15):
            return self.turn_valve(center,angle,target_state)
        return self.open_valve()

    def turn_valve(self, center, angle, target_state):
        w=self.w
        w.grip(-.1)
        radial=np.array([0,-math.cos(angle),-math.sin(angle)])
        pivot=center-.091*radial
        closing=target_state=="closed"
        radius=.074 if closing else .100
        def contact(a):
            radial=np.array([0,-math.cos(a),-math.sin(a)])
            tangent=np.array([0,math.sin(a),-math.cos(a)])
            offset=.014*tangent-[0,0,.023] if closing else -.014*tangent
            return pivot+radius*radial+offset
        # Turn the wrist housing away from the pipe before pushing the underside.
        roll=2.65
        ready=w.arm()
        ready[-1]=roll
        w.move_arm(ready)
        def move(point,duration=None):
            w.move_arm(w.ik(point,site='press_tcp',roll=roll),duration=duration)
        start=contact(angle)
        w.event('根据阀柄方向定位施力点',target_state=target_state,pivot=pivot.tolist(),angle_deg=math.degrees(angle),contact=start.tolist())
        move(start+[-.065,0,0])
        move(start,.6)
        def at_target():
            joint=w.state()["valve_angle_deg"]
            return joint<10 if closing else joint>80
        for a in np.linspace(angle,-.10 if closing else 1.55,26):
            if at_target():break
            try:
                move(contact(a),.20)
            except RuntimeError as error:
                if not str(error).startswith('arm_tracking_error') or not at_target():
                    raise
                break
        with w.lock:
            release=w.data.site('press_tcp').xpos.copy()
        move(release+[-.065,0,0])
        w.move_arm(w.home)
        w.advance(.5)

    def open_valve(self):
        w=self.w;self.last_reason=''
        w.grip(-.10)
        cloud=w.locate('orange')
        # Handle axis from RGB-D point cloud; far end of the handle is the pressing area.
        p=cloud[np.argsort(cloud[:,1])[:max(5,len(cloud)//6)]]
        contact=np.median(p,axis=0);contact[2]+= .008
        # Known lever length is a geometric prior; the contact point is re-measured each call.
        pivot=np.array([np.median(cloud[:,0]),np.quantile(cloud[:,1],.98)+.043,np.median(cloud[:,2])])
        radius=float(np.clip(pivot[1]-contact[1],.09,.14))
        w.event('双相机定位阀柄接触面',contact=contact.tolist(),pivot=pivot.tolist(),radius=radius)
        w.move_tcp(contact+[0,0,.045],site='press_tcp')
        w.move_tcp(contact,site='press_tcp',duration=.6)
        for angle in np.linspace(.05,1.48,25):
            if w.state()['valve_angle_deg']>78:
                break
            target=pivot+[0,-radius*math.cos(angle),-radius*math.sin(angle)+.006]
            w.move_tcp(target,site='press_tcp',duration=.14)
        retreat=pivot+[-.03,0,.05]
        w.move_tcp(retreat,site='press_tcp');w.move_arm(w.home);w.advance(.5)
        w.capture('valve-result');w.event('阀门按压结束，读取关节和图像核验',angle=w.state()['valve_angle_deg'])

    def read_meter(self):
        w=self.w;w.move_arm(w.home)
        points=w.point_cloud('red','chest')
        if len(points)<8:raise ValueError('meter_needle_not_visible')
        # Fit the needle in the dial plane. The dark hub identifies its pivot end.
        yz=points[:,1:]
        axis=np.linalg.svd(yz-yz.mean(axis=0),full_matrices=False)[2][0]
        along=yz@axis
        ends=[np.median(yz[along<=np.quantile(along,.10)],axis=0),
              np.median(yz[along>=np.quantile(along,.90)],axis=0)]
        dark=w.point_cloud('dark','chest')
        dark=dark[np.abs(dark[:,0]-np.median(points[:,0]))<.012,1:]
        nearby=[np.count_nonzero(np.linalg.norm(dark-end,axis=1)<.015) for end in ends]
        if max(nearby)<4 or nearby[0]==nearby[1]:raise ValueError('meter_hub_not_visible')
        direction=np.r_[0,axis if nearby[0]>nearby[1] else -axis]
        angle=math.degrees(math.atan2(direction[1],direction[2]));self.meter_reading=(angle+120)/240
        w.capture('meter-read');w.event('从相机像素读取仪表',reading=float(self.meter_reading),needle_angle=float(angle))

    def inject_grip_fault(self):
        w=self.w
        if self.faults and 'grip_force' not in self.injected:
            w.model.actuator_forcerange[w.grip_u]=[-.004,.004]
            self.injected.add('grip_force');w.event('故障注入：夹爪驱动力不足',torque_limit=.004)

    def pick(self):
        w=self.w;self.grasped=False;self.last_reason='';w.grip(.70)
        cloud=w.locate('driver')
        center=np.array([(np.quantile(cloud[:,0],.05)+np.quantile(cloud[:,0],.95))/2,
                         (np.quantile(cloud[:,1],.05)+np.quantile(cloud[:,1],.95))/2,
                         np.quantile(cloud[:,2],.85)-.023])
        # Visible front pixels are on the near surface of the cylindrical handle.
        # Fit its axis in a horizontal slice to put the pinch point inside the handle.
        lower,upper=np.quantile(cloud[:,2],[.30,.70])
        side=cloud[(cloud[:,2]>=lower)&(cloud[:,2]<=upper),:2]
        radius=.014
        axis_fit=least_squares(lambda xy: np.linalg.norm(side-xy,axis=1)-radius,
                               center[:2]+[radius/2,0],loss='soft_l1',f_scale=.001)
        # The single moving jaw closes towards the fixed pad; its open gap is offset from the TCP.
        center[:2]=axis_fit.x+[-.008,0]
        w.event('双相机定位螺丝刀手柄',center=center.tolist(),points=len(cloud))
        w.move_tcp(center+[0,0,.065]);w.move_tcp(center,duration=.8)
        self.inject_grip_fault()
        w.grip(-.14)
        w.move_tcp(center+[0,0,.045],duration=.8)
        w.move_tcp(center+[-.025,0,.085],duration=.8)
        w.advance(.7)
        obj=w.data.body('screwdriver').xpos.copy()
        # Read camera motion as well as the independent physical object height.
        try:visible=w.locate('driver');visual_height=float(np.median(visible[:,2]))
        except ValueError:visual_height=0
        if obj[2]<self.initial_object_height+.035 or visual_height<self.initial_object_height+.025:
            self.last_reason='grip_force_insufficient';w.event('提起核验失败：物体没有跟随夹爪',object_z=float(obj[2]),visual_height=visual_height)
            w.move_tcp(center+[0,0,.075]);return
        self.grasped=True
        carry=np.array([0,-1.35,1,.8,0]);w.move_arm(carry,duration=1.3);w.advance(.8)
        w.capture('grasp-retention');w.event('抓取保持核验',object_position=w.data.body('screwdriver').xpos.tolist(),contacts=len(w.contact_history))

    def place(self):
        w=self.w
        if not w.holds_screwdriver():raise ValueError('no_verified_payload')
        cloud=w.locate('green');cloud=cloud[cloud[:,2]<.58]
        center=(np.quantile(cloud,.02,axis=0)+np.quantile(cloud,.98,axis=0))/2
        target=np.array([center[0],center[1],.65])
        w.event('双相机定位篮子',target=target.tolist())
        w.move_tcp(target)
        if not w.holds_screwdriver():
            raise RuntimeError('payload_lost_before_release')
        w.event('篮口确认夹持，执行松爪')
        w.grip(.7);w.advance(1.2)
        self.grasped=False;w.move_arm(w.home);w.advance(.5)
        w.capture('placed');w.event('放置完成，核验物体与篮子接触',object_position=w.data.body('screwdriver').xpos.tolist())

    def recovery(self,name):
        w=self.w
        if name=='replan_route':
            path=self.path(w.base()[:2],WAYPOINTS[self.last_navigation][:2]);w.event('恢复：根据实测障碍重新规划',path_points=len(path));self.last_reason=''
        elif name=='restore_grip_force':
            w.model.actuator_forcerange[w.grip_u]=self.grip_nominal
            w.grip(.7);w.move_arm(w.home);self.last_reason='';w.event('恢复：修复夹爪驱动力并重新观察')
        elif name in ('reobserve','change_view'):
            w.move_arm(w.home);w.advance(.4);self.last_reason='';w.event('恢复：重新观察')
        else:raise ValueError('unsupported_recovery:'+name)
