from __future__ import annotations
import io,json,threading,time,math
from pathlib import Path
import numpy as np
import mujoco
from PIL import Image
from scipy.optimize import least_squares
from .lidar import PlanarLidar
from .scene import build_scene,ARM_NAMES,WAYPOINTS,STATIONS,WALLS

class World:
    def __init__(self,directory,speed=1,patrol_obstacles=0):
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        self.model=mujoco.MjModel.from_xml_path(str(build_scene(self.directory/'scene.xml',patrol_obstacles=patrol_obstacles)))
        self.data=mujoco.MjData(self.model);self.lock=threading.RLock();self.frames={};self.running=True
        self.record_lock=threading.Lock()
        self.speed=speed;self.phase='场景就绪';self.events=[];self.status='READY';self.recording=None
        self.arm_q=np.array([self.model.joint(n).qposadr[0] for n in ARM_NAMES]);self.arm_u=np.array([self.model.actuator(n).id for n in ARM_NAMES])
        self.grip_q=self.model.joint('gripper').qposadr[0];self.grip_u=self.model.actuator('gripper').id
        self.home=np.array([0,-1,1,.8,0.])
        self.data.qpos[self.arm_q]=self.home;self.data.ctrl[self.arm_u]=self.home;self.data.ctrl[self.grip_u]=.65;self.data.qpos[self.grip_q]=.65
        mujoco.mj_forward(self.model,self.data)
        self.contact_history=[];self.last_error='';self.cancelled=lambda:False;self.collision_error=''
        barriers = [*WALLS, 'blocker', *(f'patrol_block_{i}' for i in range(patrol_obstacles))]
        self.barrier_geoms = {self.model.geom(name).id for name in barriers}
        mobile_root = self.model.body('mobile').id
        self.mobile_geoms = {i for i,body in enumerate(self.model.geom_bodyid)
                             if self.model.body_rootid[body] == mobile_root}
        self.wrist_camera_geoms = {self.model.geom(name).id for name in
                                   ('camera_housing_collision', 'camera_mount_collision')}
        self.barrier_contacts = 0
        self.dock_pose=None
        self.base_controls=np.array([self.model.actuator(n).id for n in ('base_x','base_y','base_yaw')])
        self.lidar = PlanarLidar(self.model,self.directory)
        self.step_counter=0;self.physics_thread=None
        if speed>0:
            self.physics_thread=threading.Thread(target=self._physics,daemon=True);self.physics_thread.start()
        self.render_thread=threading.Thread(target=self._render,daemon=True);self.render_thread.start()
        self.advance(.4)

    def event(self,name,**data):
        row={'at':time.time(),'sim_time':float(self.data.time),'event':name,**data};self.events.append(row)
        self.phase=name
        with (self.directory/'physics-events.jsonl').open('a') as f:f.write(json.dumps(row,ensure_ascii=False)+'\n')
        print(json.dumps(row,ensure_ascii=False),flush=True)

    def _step(self):
        with self.lock:
            if self.dock_pose is not None:
                error=self.dock_pose-self.base()
                self.data.ctrl[self.base_controls]=np.clip(8*error,-.35,.35)
            q=self.data.qpos[self.model.joint('valve_hinge').qposadr[0]]
            # Passive bistable valve detent; this applies torque, never sets valve position.
            self.data.qfrc_applied[self.model.joint('valve_hinge').dofadr[0]]=-.8*q*(q-.74)*(q-1.48)
            mujoco.mj_step(self.model,self.data);self.step_counter+=1
            self.lidar.update(self.model,self.data)
            for contact in self.data.contact:
                if ((contact.geom1 in self.wrist_camera_geoms and contact.geom2 not in self.mobile_geoms)
                    or (contact.geom2 in self.wrist_camera_geoms and contact.geom1 not in self.mobile_geoms)):
                    if not self.collision_error:
                        self.collision_error = 'wrist_camera_contact'
                        self.dock_pose = None
                        self.data.ctrl[self.base_controls] = 0
                        self.data.ctrl[self.arm_u] = self.data.qpos[self.arm_q]
                        self.data.ctrl[self.grip_u] = self.data.qpos[self.grip_q]
                if ((contact.geom1 in self.barrier_geoms and contact.geom2 in self.mobile_geoms)
                    or (contact.geom2 in self.barrier_geoms and contact.geom1 in self.mobile_geoms)):
                    self.barrier_contacts += 1
                    self.collision_error = self.collision_error or 'robot_barrier_contact'
            if self.step_counter%10==0:
                for j in range(self.data.ncon):
                    c=self.data.contact[j]
                    a=mujoco.mj_id2name(self.model,mujoco.mjtObj.mjOBJ_GEOM,c.geom1) or ''
                    b=mujoco.mj_id2name(self.model,mujoco.mjtObj.mjOBJ_GEOM,c.geom2) or ''
                    if ('pad' in a or 'pad' in b) and ('handle' in a or 'handle' in b):
                        force=np.zeros(6);mujoco.mj_contactForce(self.model,self.data,j,force)
                        self.contact_history.append({'t':float(self.data.time),'a':a,'b':b,'force':float(force[0])})
                    if ('_collision' in a or 'pad' in a) and '_table' in b or ('_collision' in b or 'pad' in b) and '_table' in a:
                        force=np.zeros(6);mujoco.mj_contactForce(self.model,self.data,j,force)
                        if force[0]>12:self.collision_error='unplanned_table_contact'
            if len(self.contact_history)>3500:self.contact_history=self.contact_history[-3000:]

    def _physics(self):
        start=time.monotonic();ticks=0
        while self.running:
            self._step();ticks+=1
            delay=start+ticks*self.model.opt.timestep/self.speed-time.monotonic()
            if delay>0:time.sleep(delay)

    def advance(self,seconds):
        target=self.data.time+seconds
        while self.data.time<target:
            if self.cancelled():raise InterruptedError('simulation stopped')
            if self.collision_error:raise RuntimeError(self.collision_error)
            if self.physics_thread is not None:time.sleep(.003)
            else:self._step()

    def _render(self):
        try:
            renderer=mujoco.Renderer(self.model,height=480,width=640)
            while self.running:
                started=time.monotonic();new={}
                for name in ['overview','chest','wrist']:
                    with self.lock:
                        renderer.disable_depth_rendering();renderer.update_scene(self.data,camera=name)
                        rgb=renderer.render().copy()
                        depth=None
                        if name!='overview':
                            renderer.enable_depth_rendering();renderer.update_scene(self.data,camera=name);depth=renderer.render().copy()
                            renderer.disable_depth_rendering()
                        cid=self.model.camera(name).id
                        frame={'rgb':rgb,'depth':depth,'pos':self.data.cam_xpos[cid].copy(),'rot':self.data.cam_xmat[cid].reshape(3,3).copy(),
                               'fovy':float(self.model.cam_fovy[cid]),'sim_time':float(self.data.time),'at':time.time()}
                    buf=io.BytesIO();Image.fromarray(rgb).save(buf,format='JPEG',quality=84);frame['jpeg']=buf.getvalue();new[name]=frame
                self.frames=new
                with self.record_lock:
                    if self.recording is not None:
                        # A real rendered triptych, not a separate scripted animation.
                        canvas=np.zeros((720,1280,3),dtype=np.uint8)
                        canvas[:,:960]=np.array(Image.fromarray(new['overview']['rgb']).resize((960,720)))
                        canvas[:240,960:]=np.array(Image.fromarray(new['chest']['rgb']).resize((320,240)))
                        canvas[240:480,960:]=np.array(Image.fromarray(new['wrist']['rgb']).resize((320,240)))
                        from PIL import ImageDraw,ImageFont
                        im=Image.fromarray(canvas);draw=ImageDraw.Draw(im)
                        font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',17)
                        draw.text((974,493),'MuJoCo live RGB-D',font=font,fill='white')
                        draw.text((974,525),self.status,font=font,fill='white')
                        draw.text((974,557),'t=%.1f s'%self.data.time,font=font,fill='white')
                        self.recording.append_data(np.array(im))
                time.sleep(max(.001,.16-(time.monotonic()-started)))
            renderer.close()
        except Exception as e:
            self.last_error='render: '+repr(e);print(self.last_error,flush=True)

    def frame(self,camera='wrist'):
        target=float(self.data.time);deadline=time.monotonic()+6
        while time.monotonic()<deadline:
            f=self.frames.get(camera)
            if f is not None and f['sim_time']>=target-.01:return f
            if self.last_error:raise RuntimeError(self.last_error)
            time.sleep(.03)
        raise TimeoutError('camera frame unavailable')

    def capture(self,label):
        result={}
        for name in ['chest','wrist']:
            f=self.frame(name);p=self.directory/f'{label}-{name}.jpg';p.write_bytes(f['jpeg']);result[name]=str(p)
        return result

    def holds_screwdriver(self):
        """Verify two current pad contacts and that the handle is near the pinch site."""
        with self.lock:
            handle = self.data.body('screwdriver').xpos
            pinch = self.data.site('pinch').xpos
            pads = set()
            for sample in reversed(self.contact_history):
                if self.data.time - sample['t'] >= .15:
                    break
                pair = {sample['a'], sample['b']}
                if 'screwdriver_handle' in pair:
                    pads.update(pair & {'fixed_pad', 'moving_pad'})
            return bool(len(pads) == 2 and np.linalg.norm(handle - pinch) < .06 and handle[2] > .62)

    def arm(self):
        with self.lock:return self.data.qpos[self.arm_q].copy()

    def base(self):
        with self.lock:
            return np.r_[self.data.body('mobile').xpos[:2],self.data.qpos[self.model.joint('base_yaw').qposadr[0]]]

    def ik(self,target,site='pinch',seed=None,up=True,roll=None):
        seed=self.arm() if seed is None else np.array(seed)
        scratch=mujoco.MjData(self.model)
        with self.lock:scratch.qpos[:]=self.data.qpos
        sid=self.model.site(site).id
        bounds=np.array([self.model.jnt_range[self.model.joint(n).id] for n in ARM_NAMES])
        if roll is not None:
            bounds[-1]=[roll-.006,roll+.006]
        def fun(q):
            scratch.qpos[self.arm_q]=q;mujoco.mj_forward(self.model,scratch)
            p=scratch.site_xpos[sid]
            z=scratch.site_xmat[sid].reshape(3,3)[:,2]
            return np.r_[(p-np.array(target))*10,(z-np.array([0,0,1]))*.7 if up else np.zeros(3),(q-seed)*.002]
        best=None
        for guess in [seed,self.home,[0,-.3,.5,-.2,0],[0,.5,-.8,.5,0]]:
            sol=least_squares(fun,np.clip(guess,bounds[:,0]+.001,bounds[:,1]-.001),bounds=(bounds[:,0]+.0001,bounds[:,1]-.0001),max_nfev=100)
            err=np.linalg.norm(fun(sol.x)[:3])/10
            if best is None or err<best[0]:best=(err,sol.x)
            if err<.002:break
        if best[0]>.007:raise ValueError('ik_unreachable: %.4f m'%best[0])
        return best[1]

    def move_arm(self,target,duration=None):
        start=self.arm();target=np.array(target)
        duration=duration or max(.4,float(np.max(np.abs(target-start)))/.8)
        steps=max(1,int(duration/.02))
        for i in range(1,steps+1):
            s=i/steps;s=s*s*(3-2*s)
            with self.lock:self.data.ctrl[self.arm_u]=start+(target-start)*s
            self.advance(.02)
        self.advance(.2)
        err=float(np.max(np.abs(self.arm()-target)))
        if err>.12:raise RuntimeError('arm_tracking_error: '+str(err))

    def move_tcp(self,target,site='pinch',duration=None):self.move_arm(self.ik(target,site=site),duration)
    def grip(self,opening):
        with self.lock:self.data.ctrl[self.grip_u]=float(opening)
        self.advance(.7)

    def point_cloud(self,color,camera='wrist'):
        return self.points_from_frame(self.frame(camera),color,self.base())

    @staticmethod
    def points_from_frame(f,color,base):
        rgb=f['rgb'].astype(float);r,g,b=rgb[:,:,0],rgb[:,:,1],rgb[:,:,2]
        if color=='driver':mask=(r>85)&(r>2.5*g)&(r>2.5*b)
        elif color=='blue':mask=(b>120)&(b>1.5*r)&(b>1.35*g)
        elif color=='orange':mask=(r>120)&(g>25)&(r>1.5*g)&(g>1.6*b)
        elif color=='red':mask=(r>100)&(r>1.7*g)&(r>1.7*b)
        elif color=='dark':mask=(r<65)&(g<65)&(b<65)
        elif color=='white':mask=(r>170)&(g>170)&(b>170)
        elif color=='green':mask=(g>80)&(g>1.5*r)&(g>1.25*b)
        else:raise ValueError(color)
        v,u=np.where(mask & np.isfinite(f['depth']) & (f['depth']<2))
        if not len(u):return np.empty((0,3))
        z=f['depth'][v,u];h,w=rgb.shape[:2];focal=h/(2*math.tan(math.radians(f['fovy'])/2))
        local=np.stack([(u+.5-w/2)*z/focal,-(v+.5-h/2)*z/focal,-z],axis=1)
        points=local@f['rot'].T+f['pos']
        # Robot's own green pads and blue floor are outside the work surface interval.
        return points[((points[:,0]>base[0]+.18)&(points[:,0]<base[0]+.6)&(np.abs(points[:,1]-base[1])<.32))&(points[:,2]>.43)&(points[:,2]<.95)]

    def locate(self,color):
        clouds=[self.point_cloud(color,c) for c in ['chest','wrist']]
        clouds=[p for p in clouds if len(p)>4]
        if not clouds:raise ValueError('target_not_visible:'+color)
        p=np.concatenate(clouds)
        return p

    def state(self):
        with self.lock:
            obj=self.data.body('screwdriver').xpos.copy();tip=self.data.site('pinch').xpos.copy()
            return {'lidar_points':self.lidar.points[::5].round(3).tolist(),'lidar_time':self.lidar.time,
                'barrier_contacts':self.barrier_contacts,'phase':self.phase,'status':self.status,'sim_time':float(self.data.time),'base':self.base().tolist(),
                'joints':self.arm().tolist(),'gripper':float(self.data.qpos[self.grip_q]),
                'valve_angle_deg':float(np.degrees(self.data.qpos[self.model.joint('valve_hinge').qposadr[0]])),
                'object_position':obj.tolist(),'tcp':tip.tolist(),'events':self.events[-12:],'render_error':self.last_error}

    def close(self):
        self.running=False;self.render_thread.join(timeout=5)
        if self.physics_thread:self.physics_thread.join(timeout=3)
        self.lidar.close()
        if self.recording:self.recording.close()
