"""Existing durable harness connected to a continuously stepped MuJoCo world."""
import base64,io,json,time,math,getpass,os
from pathlib import Path
import numpy as np
import mujoco
from PIL import Image
from ..contracts import Mission,Tool,Observation,Verdict
from ..runtime import Harness
from ..planner import KimiPlanner
from .skills import PhysicalSkills
from .policy import run_policy
from .vision_skill import measure
from .measurement import evaluate_live,dial_reference
from .scene import WAYPOINTS,STATIONS

TOOLS={
 'navigate_to_waypoint':Tool('navigate_to_waypoint','A* 路径规划、速度闭环、激光检测障碍；底盘通过 MuJoCo 力驱动',{'type':'object','properties':{'waypoint':{'enum':list(WAYPOINTS)}},'required':['waypoint'],'additionalProperties':False}),
 'valve_operate_loop':Tool('valve_operate_loop','读取阀柄方向，到达请求的开或关状态后复测',{'type':'object','properties':{'target_state':{'type':'string','enum':['open','closed']}},'required':['target_state'],'additionalProperties':False}),
 'meter_detect':Tool('meter_detect','从渲染相机图像识别表盘和指针，按 0—1 刻度读数',{'type':'object','additionalProperties':False}),
 'object_operate_loop':Tool('object_operate_loop','从双相机定位手柄并使用接触摩擦抓取，或定位篮子后松爪放置',{'type':'object','properties':{'phase':{'enum':['pick','place']},'backend':{'enum':['geometry','vla','wam']}},'required':['phase'],'additionalProperties':False})}

def mission(identity, manipulation='geometry'):
    rows=[('nav_valve','navigate_to_waypoint',{'waypoint':'point1'},['localization','controller'],['replan_route']),
          ('open_valve','valve_operate_loop',{'target_state':'open'},['camera','joint_feedback'],['reobserve','change_view']),
          ('nav_meter','navigate_to_waypoint',{'waypoint':'point2'},['localization','controller'],['replan_route']),
          ('read_meter','meter_detect',{},['camera','reading'],['reobserve']),
          ('nav_screwdriver','navigate_to_waypoint',{'waypoint':'point3'},['localization','controller'],['replan_route']),
          ('pick','object_operate_loop',{'phase':'pick','backend':manipulation},['camera','joint_feedback','retention'],['restore_grip_force','reobserve']),
          ('nav_basket','navigate_to_waypoint',{'waypoint':'point4'},['localization','controller','retention'],['replan_route']),
          ('place','object_operate_loop',{'phase':'place','backend':manipulation},['camera','joint_feedback'],['reobserve']),
          ('return_start','navigate_to_waypoint',{'waypoint':'start'},['localization','controller'],['replan_route'])]
    steps=[dict(id=r[0],tool=r[1],args=r[2],evidence=r[3],recoveries=r[4],requires=[rows[i-1][0]] if i else [],max_attempts=3) for i,r in enumerate(rows)]
    return Mission.load({'id':identity,'goal':'从起点自主导航，完全打开橙色阀门、读取仪表、抓取螺丝刀手柄并放入篮子，返回起点，恢复机械臂和腕部初始姿态。遇到可恢复故障自行选择恢复工具。',
                         'robot_id':'mujoco-adora','mode':'simulation','steps':steps,'deadline_s':1800,'max_turns':60,'evidence_max_age_s':15})

class PhysicalBackend:
    mode='simulation';robot_id='mujoco-adora'
    def __init__(self,world,faults=False,obstacle_leg='point1',policy_url=None,obstacle_seed=None,obstacles=None):
        self.policy_url=policy_url
        self.w=world;self.skills=PhysicalSkills(world,faults,obstacle_leg,obstacle_seed,obstacles);self.last_operation=None;self.last_result={};self.receipts={}
    def observe(self):
        w=self.w
        with w.lock:
            finite=bool(np.all(np.isfinite(w.data.qpos)));velocity=float(np.max(np.abs(w.data.qvel[:8])))
            safe=finite and not bool(w.collision_error)
        return Observation(self.robot_id,self.mode,time.time(),velocity<.09,safe,'screwdriver' if self.w.holds_screwdriver() else 'empty',
                           {'base_pose':w.base().tolist(),'joints':w.arm().tolist(),'restore_path_verified':not bool(w.collision_error),
                            'physics':'MuJoCo 4.0.1','phase':w.phase,'last_failure':self.skills.last_reason},w.collision_error)
    def execute(self,op,cancelled):
        if op['tool'] in getattr(self,'disabled_tools',()):raise ValueError('技能已禁用：'+op['tool'])
        w=self.w;w.cancelled=lambda:cancelled() or w.stop_requested;self.last_operation=op;self.skills.last_reason=''
        w.event('执行工具',tool=op['tool'],operation_id=op['id']);w.status='EXECUTING'
        try:
            if op['kind']=='restore':
                if self.w.holds_screwdriver():raise RuntimeError('restore_with_payload_refused')
                w.move_arm(w.home);w.grip(.65);self.skills.halt_base()
            elif op['kind']=='recovery':self.skills.recovery(op['tool'])
            elif op['tool']=='navigate_to_waypoint':self.skills.navigation(op['args']['waypoint'],op['args'].get('carrying'))
            elif op['tool']=='inspect_valve':self.valve_observation()
            elif op['tool']=='run_measurement':evaluate_live(w,op['args']['source'])
            elif op['tool']=='measure_visual':measure(w,op['args'])
            elif op['tool']=='capture_scene':w.capture('photo-'+op['id'].replace(':','_'))
            elif op['tool']=='valve_operate_loop':
                self.skills.valve_action={'start_sim_time':float(w.data.time),'motion':'unobserved'}
                self.skills.valve(op['args']['target_state'])
            elif op['tool']=='meter_detect':
                self.skills.meter_reading=None
                self.skills.read_meter()
            elif op['tool']=='object_operate_loop' and op['args'].get('backend','geometry')!='geometry':
                run_policy(self.skills, op['args']['phase'], op['args']['backend'], self.policy_url, op['id'])
            elif op['args']['phase']=='pick':self.skills.pick()
            else:self.skills.place()
        except Exception as e:
            self.skills.last_reason=str(e);self.stop(str(e));w.event('工具未完成',error=str(e))
        paths=w.capture(op['id'].replace(':','_'))
        with w.lock:
            snapshot={'qpos':w.data.qpos.copy(),'qvel':w.data.qvel.copy(),'ctrl':w.data.ctrl.copy(),'sim_time':float(w.data.time)}
        np.savez(w.directory/(op['id'].replace(':','_')+'-physics.npz'),**snapshot)
        result={'images':paths,'physics_state':w.state(),'reason':self.skills.last_reason}
        self.receipts[op['id']]=result
        (w.directory/(op['id'].replace(':','_')+'-result.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2))
        self.last_result=result;return result
    def valve_observation(self):
        cloud=self.w.locate('orange')
        axis=np.linalg.svd(cloud-np.mean(cloud,axis=0),full_matrices=False)[2][0]
        angle=float(math.degrees(math.atan2(abs(axis[2]),np.linalg.norm(axis[:2]))))
        return {'camera_handle_angle_deg':angle,'valve_state':'open' if angle>72 else 'closed' if angle<18 else 'partial'}

    def verify(self,op):
        w=self.w;w.advance(.25)
        paths=w.capture('verify-'+op['id'].replace(':','_'));s=w.state();held=self.w.holds_screwdriver();reason=self.skills.last_reason
        physical={};camera_ok=True
        if op['kind']=='restore':sources=['joint_feedback','controller']
        elif op['kind']=='recovery':sources=['recovery_feedback']
        elif op['tool']=='navigate_to_waypoint':sources=['localization','controller']+(['retention'] if op['args'].get('carrying',op['step']=='nav_basket') else [])
        elif op['tool'] in ('inspect_valve','capture_scene','measure_visual'):sources=['camera']
        elif op['tool'] in ('meter_detect','run_measurement'):sources=['reading','camera']
        elif op['tool']=='object_operate_loop':sources=['joint_feedback','camera']+(['retention'] if op['args']['phase']=='pick' else [])
        else:sources=['joint_feedback','camera']
        if op['kind']=='restore':
            ok=np.max(np.abs(w.arm()-w.home))<.04 and abs(s['gripper']-.65)<.04 and not held
        elif op['kind']=='recovery':ok=not reason and self.observe().safe
        elif op['tool']=='navigate_to_waypoint':
            error=float(np.linalg.norm(w.base()[:2]-np.array(WAYPOINTS[op['args']['waypoint']][:2])))
            ok=error<.045 and (held if op['args'].get('carrying',op['step']=='nav_basket') else True);physical={'position_error_m':error,'held':held}
        elif op['tool']=='run_measurement':
            value=evaluate_live(w,op['args']['source'])
            reference=dial_reference(w)
            physical={'camera_reading':value,'scene_reference':reference,'absolute_error':abs(value-reference)}
            ok=not reason and abs(value-reference)<.025
        elif op['tool']=='measure_visual':
            physical=measure(w,op['args'])
            ok=not reason and physical['total_pixels']>0
        elif op['tool']=='inspect_valve':
            physical=self.valve_observation()
            ok=not reason
        elif op['tool']=='capture_scene':
            ok=not reason and all(Path(path).stat().st_size>0 for path in paths.values())
            physical={'images':paths}
        elif op['tool']=='valve_operate_loop':
            observed=self.valve_observation()
            target=op['args']['target_state']
            joint=s['valve_angle_deg']
            at_limit=joint>80 if target=='open' else joint<10
            ok=at_limit and observed['valve_state']==target and not reason and np.max(np.abs(w.arm()-w.home))<.04
            physical={**observed,'target_state':target,'hinge_angle_deg':joint,
                      **self.skills.valve_action,
                      'press_contacts':sum(x['t']>self.skills.valve_action['start_sim_time'] and 'orange_handle' in (x['a'],x['b']) for x in w.contact_history)}
        elif op['tool']=='meter_detect':
            reading=self.skills.meter_reading;ok=not reason and reading is not None and abs(reading-.675)<.025
            physical={'camera_reading':reading,'scene_reference':.675}
        elif op['args']['phase']=='pick':
            try:cloud=w.locate('driver');camera_ok=float(np.median(cloud[:,2]))>.62
            except ValueError:camera_ok=False
            ok=held and camera_ok and not reason;physical={'held_by_two_contact_pads':held,'object_position':s['object_position'],'camera_tracks_lift':camera_ok}
        else:
            pos=np.array(s['object_position']);center=np.array(STATIONS['point4'])
            inside=bool(np.all(np.abs(pos[:2]-center)<[.105,.13]) and .46<pos[2]<.60)
            try:camera_ok=len(w.locate('driver'))>5
            except ValueError:camera_ok=False
            ok=inside and not held and camera_ok and not reason;physical={'object_inside_basket':inside,'object_position':pos.tolist(),'released':not held}
        report=w.directory/('verification-'+op['id'].replace(':','_')+'.json')
        report.write_text(json.dumps({'measurements':physical,'passed':bool(ok),'camera_images':paths,'reason':reason},ensure_ascii=False,indent=2))
        now=time.time()
        evidence=[{'source':name,'at':now,'observed':True,'artifact':str(report)} for name in sources if name!='camera']
        if 'camera' in sources:evidence.append({'source':'camera','at':now,'observed':camera_ok,'artifact':paths['chest']})
        retry=bool(not ok and self.observe().safe and reason in ['obstacle_detected','grip_force_insufficient'])
        w.event('独立验收',passed=bool(ok),measurements=physical,reason=reason)
        return Verdict('passed' if ok else 'not_done',op['id'],self.robot_id,self.mode,now,evidence,safe_to_retry=retry,reason='' if ok else (reason or 'physical_verification_failed'))
    def stop(self,reason):
        w=self.w
        with w.lock:
            w.dock_pose=None
            w.data.ctrl[w.arm_u]=w.arm()
            for n in ['base_x','base_y','base_yaw']:w.data.ctrl[w.model.actuator(n).id]=0
        if not w.cancelled() and not w.collision_error:w.advance(.3)
        return bool(np.max(np.abs(w.data.qvel[:8]))<.09)

class VisualKimi(KimiPlanner):
    def __init__(self,world):super().__init__(timeout_s=40);self.world=world
    def choose(self,context,allowed):
        self.world.status='KIMI THINKING'
        context={**context,'recovery_tool_meanings':{'replan_route':'使用激光检测到的障碍重新运行 A*，绕开实体障碍物','restore_grip_force':'恢复故障前的夹爪驱动力，再张爪重新观察；后续抓取仍需接触和视觉核验','reobserve':'重新观察目标，不会恢复夹爪驱动力'}}
        images=[]
        for name in ['chest','wrist']:
            f=self.world.frame(name);im=Image.fromarray(f['rgb']);im.thumbnail((480,360));buf=io.BytesIO();im.save(buf,format='JPEG',quality=75)
            images.append('data:image/jpeg;base64,'+base64.b64encode(buf.getvalue()).decode())
        context['visual_inputs']=images
        choice=super().choose(context,allowed)
        self.world.event('Kimi 选择下一步',choice=choice,inputs='胸口与腕部真实渲染图像 + 持久任务状态')
        return choice

class ControllerFixture:
    def __init__(self,w):self.w=w
    def choose(self,context,allowed):
        choice='restore_grip_force' if context.get('failure')=='grip_force_insufficient' else allowed[0]
        self.w.event('控制器诊断决策（非 Kimi）',choice=choice);return choice

def run_mission(world,args):
    if args.planner=='kimi' and not os.getenv('KIMI_API_KEY'):os.environ['KIMI_API_KEY']=getpass.getpass('Kimi key (hidden): ')
    planner=VisualKimi(world) if args.planner=='kimi' else ControllerFixture(world)
    backend=PhysicalBackend(world,args.faults,args.obstacle_leg,args.policy_url,args.obstacle_seed,not args.no_obstacle)
    m=mission('physics-'+time.strftime('%H%M%S'),args.manipulation)
    h=Harness(m,TOOLS,backend,planner,world.directory/'harness')
    world.request_stop=lambda:h.j.request_stop(m.id)
    import imageio.v2 as imageio
    world.recording=imageio.get_writer(world.directory/'recording.mp4',fps=6,codec='libx264',quality=7)
    try:
        result=h.run();world.status=result['status']
        (world.directory/'mission-result.json').write_text(json.dumps({'state':result,'physics':world.state(),'planner':args.planner,'mode':'MuJoCo dynamics','model_neq':int(world.model.neq),'faults':args.faults,'manipulation':args.manipulation,'obstacle_seed':backend.skills.obstacle_seed,'obstacles':backend.skills.obstacles,'dock_seed':args.dock_seed},ensure_ascii=False,indent=2))
        world.event('任务结束',status=result['status'],completed=list(result['completed']))
    finally:
        # The viewer continues after the mission; detach callbacks before closing SQLite.
        world.cancelled=lambda:world.stop_requested
        world.request_stop=None
        h.close()
        if hasattr(planner,'close'):planner.close()
        world.request_stop=None
        with world.record_lock:
            writer=world.recording;world.recording=None
            if writer:writer.close()
