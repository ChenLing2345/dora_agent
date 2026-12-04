"""Persistent task-state fault simulator, NOT dynamics, camera, or hardware simulation."""
import json
import sqlite3
import time
from pathlib import Path
from .contracts import Observation, Verdict, Tool, Mission


class PowerLoss(BaseException):
    pass


RECOVERY_FOR={
    'camera_missing':'reobserve', 'depth_missing':'change_view',
    'target_lost':'relocalize_target', 'ik_unreachable':'change_approach',
    'tracking_lag':'wait_tracking', 'false_success':'relocalize_target',
    'dropped_after_lift':'reopen_regrasp', 'obstacle':'wait_for_clearance',
    'localization_lost':'relocalize_base', 'payload_drop':'recover_payload'}


TOOLS = {
    'navigate_to_waypoint': Tool('navigate_to_waypoint','导航到已登记点位',
        {'type':'object','properties':{'waypoint':{'enum':['start','point1','point2','point3','point4']}},'required':['waypoint'],'additionalProperties':False}),
    'valve_operate_loop': Tool('valve_operate_loop','观察并打开阀门',
        {'type':'object','properties':{'target_state':{'enum':['open']}},'required':['target_state'],'additionalProperties':False}),
    'meter_detect': Tool('meter_detect','读取仪表',{'type':'object','additionalProperties':False}),
    'object_operate_loop': Tool('object_operate_loop','抓取螺丝刀手柄或放置到篮子',
        {'type':'object','properties':{'phase':{'enum':['pick','place']},'target_object':{'const':'screwdriver'}},'required':['phase','target_object'],'additionalProperties':False})}


def example_mission(identity='demo'):
    steps=[]
    def add(name,tool,args,evidence,recoveries=('reobserve',)):
        if tool=='navigate_to_waypoint':recoveries=('wait_for_clearance','relocalize_base','recover_payload')
        steps.append(dict(id=name,tool=tool,args=args,requires=[steps[-1]['id']] if steps else [],
                          evidence=evidence,recoveries=list(recoveries),max_attempts=3))
    for name,waypoint in [('nav_valve','point1')]:
        add(name,'navigate_to_waypoint',{'waypoint':waypoint},['localization','controller'])
    add('open_valve','valve_operate_loop',{'target_state':'open'},['camera','joint_feedback'],('reobserve','change_view','relocalize_target','change_approach','wait_tracking'))
    add('nav_meter','navigate_to_waypoint',{'waypoint':'point2'},['localization','controller'])
    add('read_meter','meter_detect',{},['camera','reading'])
    add('nav_screwdriver','navigate_to_waypoint',{'waypoint':'point3'},['localization','controller'])
    add('pick','object_operate_loop',{'phase':'pick','target_object':'screwdriver'},['camera','joint_feedback','retention'],('reobserve','change_view','relocalize_target','change_approach','wait_tracking','reopen_regrasp'))
    add('nav_basket','navigate_to_waypoint',{'waypoint':'point4'},['localization','controller'])
    add('place','object_operate_loop',{'phase':'place','target_object':'screwdriver'},['camera','joint_feedback'])
    add('return_start','navigate_to_waypoint',{'waypoint':'start'},['localization','controller'])
    return Mission.load(dict(id=identity,goal='从起点出发，打开阀门、读取仪表、抓取螺丝刀放进篮子，返回起点并恢复机械臂和腕部。',
                             robot_id='sim-adora',mode='simulation',steps=steps))


class SimBackend:
    mode='simulation'
    robot_id='sim-adora'
    def __init__(self, directory, faults=None):
        directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
        self.db=sqlite3.connect(directory/'simulator.sqlite')
        self.db.executescript('''PRAGMA journal_mode=WAL; PRAGMA synchronous=FULL;
            CREATE TABLE IF NOT EXISTS kv(k TEXT PRIMARY KEY,v TEXT);
            CREATE TABLE IF NOT EXISTS calls(id TEXT PRIMARY KEY,payload TEXT);
            CREATE TABLE IF NOT EXISTS effects(id TEXT PRIMARY KEY,applied INTEGER,reason TEXT);''')
        if self.get('world') is None:
            self.set('world',{'waypoint':'start','valve':'closed','holding':'empty','placed':False,'restored':False,'reading':None})
            self.set('faults',faults or {})
            self.set('active_faults',{})
        self.crash_next=False
        self.bad_verdict=False
        self.unsafe=False
        self.restore_fails=False

    def get(self,k):
        row=self.db.execute('SELECT v FROM kv WHERE k=?',(k,)).fetchone()
        return json.loads(row[0]) if row else None

    def set(self,k,v):
        with self.db:
            self.db.execute('INSERT OR REPLACE INTO kv VALUES(?,?)',(k,json.dumps(v)))

    def observe(self):
        return Observation(self.robot_id,self.mode,time.time(),True,not self.unsafe,
                           self.get('world')['holding'],{'restore_path_verified':True,**self.get('world')})

    def execute(self,op,cancelled):
        if cancelled():
            raise InterruptedError('operator stop')
        # A duplicate physically dispatched operation is a test failure, not silently hidden.
        with self.db:
            self.db.execute('INSERT INTO calls VALUES(?,?)',(op['id'],json.dumps(op)))
        world=self.get('world');faults=self.get('faults');active=self.get('active_faults') or {};fault=''
        if op['kind']=='task':
            queue=faults.get(op['step'],[])
            fault=active.get(op['step'],'')
            if not fault and queue:
                fault=queue.pop(0);self.set('faults',faults)
            if fault in RECOVERY_FOR:active[op['step']]=fault
        failed=fault in RECOVERY_FOR
        if op['kind']=='restore':
            failed=self.restore_fails
            world['restored']=not failed
        elif op['kind']=='recovery':
            fault=active.get(op['step'],'')
            failed=bool(fault and RECOVERY_FOR.get(fault)!=op['tool'])
            if not failed:
                active.pop(op['step'],None)
                if fault=='payload_drop':world['holding']='screwdriver'
        elif not failed or fault=='dropped_after_lift':
            if op['tool']=='navigate_to_waypoint':world['waypoint']=op['args']['waypoint']
            elif op['tool']=='valve_operate_loop':world['valve']='open'
            elif op['tool']=='meter_detect':world['reading']=0.42
            elif op['args'].get('phase')=='pick':world['holding']='screwdriver'
            elif op['args'].get('phase')=='place':
                if world['holding']!='screwdriver':raise RuntimeError('nothing to place')
                world.update(holding='empty',placed=True)
        if fault=='dropped_after_lift':world['holding']='empty'
        if fault=='payload_drop' and op['kind']=='task':world['holding']='empty'
        self.set('active_faults',active)
        self.set('world',world)
        with self.db:
            self.db.execute('INSERT INTO effects VALUES(?,?,?)',(op['id'],not failed,fault))
        if self.crash_next:
            self.crash_next=False
            raise PowerLoss('injected crash after effect but before acknowledgement')
        if fault=='lost_ack':raise TimeoutError('effect applied; reply lost')
        return {'success':True,'simulation':True}  # intentionally lies on false_success

    def verify(self,op):
        row=self.db.execute('SELECT applied,reason FROM effects WHERE id=?',(op['id'],)).fetchone()
        ok=bool(row and row[0]);reason=row[1] if row else 'no_effect_receipt'
        world=self.get('world')
        # Task predicates read current world, separately from the command return.
        if op['kind']=='task' and ok:
            if op['tool']=='navigate_to_waypoint':ok=world['waypoint']==op['args']['waypoint']
            elif op['tool']=='valve_operate_loop':ok=world['valve']=='open'
            elif op['tool']=='meter_detect':ok=world['reading'] is not None
            elif op['args'].get('phase')=='pick':ok=world['holding']=='screwdriver'
            else:ok=world['placed'] and world['holding']=='empty'
        if op['kind']=='restore':ok=ok and world['restored'] and world['holding']=='empty'
        now=time.time()
        sources=['localization','controller','camera','joint_feedback','reading','retention','recovery_feedback']
        evidence=[{'source':x,'at':now,'observed':True,'artifact':'simulation://'+op['id']+'/'+x} for x in sources]
        return Verdict('passed' if ok else ('not_done' if row else 'unknown'),op['id'],
                       'wrong-robot' if self.bad_verdict else self.robot_id,self.mode,now,evidence,
                       safe_to_retry=bool(row and not ok),reason=reason or ('predicate_failed' if not ok else ''))

    def stop(self,reason):return True
    def close(self):self.db.close()
