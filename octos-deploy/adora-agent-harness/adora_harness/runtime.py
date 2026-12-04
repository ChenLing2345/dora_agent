"""Observe -> plan -> journal intent -> execute -> independently verify -> recover.

LangGraph checkpoints decisions; the operation journal separately covers physical
side effects that may complete before a checkpoint/acknowledgement is saved.
"""
from __future__ import annotations
import sqlite3
import time
from dataclasses import asdict
from pathlib import Path
from typing import TypedDict
from langgraph.graph import StateGraph, START, END
from langgraph.checkpoint.sqlite import SqliteSaver
from .contracts import Mission, Observation, canonical, digest
from .storage import Journal, robot_lock


class State(TypedDict, total=False):
    status: str
    route: str
    observation: dict
    completed: dict
    attempts: dict
    pending: str | None
    failed_step: str | None
    error: str
    turns: int
    model_errors: int
    read_errors: int
    desired_terminal: str
    safe_stop_confirmed: bool


class Harness:
    def __init__(self, mission: Mission, tools, backend, planner, directory, *, real_enabled=False, lock_dir=None):
        mission.validate(tools)
        if mission.mode != backend.mode or mission.robot_id != backend.robot_id:
            raise ValueError("backend identity/mode does not match mission")
        if mission.mode == "real" and not real_enabled:
            raise ValueError("real motion requires explicit --real deployment authorization")
        self.m = mission
        self.tools, self.backend, self.planner = tools, backend, planner
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.lock_dir = Path(lock_dir or Path.home()/'.local/state/adora/harness/locks')
        self.j = Journal(self.directory/'journal.sqlite')
        self.j.bind(mission)
        self.conn = sqlite3.connect(self.directory/'checkpoints.sqlite', check_same_thread=False)
        self.conn.execute('PRAGMA journal_mode=WAL')
        self.conn.execute('PRAGMA synchronous=FULL')
        graph = StateGraph(State)
        for name in ('observe','plan','prepare','execute','verify','recover','halt'):
            graph.add_node(name, getattr(self, name))
        graph.add_edge(START, 'observe')
        for name in ('observe','plan','prepare','execute','verify','recover','halt'):
            graph.add_conditional_edges(name, lambda state: state['route'],
                                        {n:n for n in ('observe','plan','prepare','execute','verify','recover','halt')} | {'end':END})
        self.graph = graph.compile(checkpointer=SqliteSaver(self.conn))
        self.config = {'configurable':{'thread_id':mission.id}, 'recursion_limit':mission.max_turns*10+30}

    def close(self):
        self.conn.close()
        self.j.close()

    def log(self, kind, value):
        self.j.event(self.m.id, kind, value)

    def step(self, identity):
        return next(s for s in self.m.steps if s.id == identity)

    def cancelled(self):
        return self.j.stop_requested(self.m.id)

    def run(self, resume=False):
        with robot_lock(self.lock_dir, self.m.robot_id):
            prior = self.graph.get_state(self.config)
            if prior.values:
                if not resume:
                    raise ValueError("mission exists; use resume with the same goal or a new mission id")
                if not prior.next:
                    # Terminal records are historical, not fresh evidence of the physical world.
                    return {**prior.values, 'historical':True}
                initial = None
            else:
                initial = {'status':'RUNNING','completed':{},'attempts':{},'pending':None,
                           'turns':0,'model_errors':0,'failed_step':None,'error':'',
                           'desired_terminal':'SUCCEEDED'}
            try:
                return self.graph.invoke(initial, self.config, durability='sync')
            except (KeyboardInterrupt, SystemExit):
                self.j.request_stop(self.m.id)
                confirmed = self.backend.stop('process interrupted')
                self.log('interrupted', {'stop_confirmed':confirmed})
                raise
            except Exception as exc:
                # A programming/storage error cannot trigger a blind physical retry.
                confirmed = self.backend.stop('harness exception')
                self.log('harness_exception', {'type':type(exc).__name__, 'stop_confirmed':confirmed})
                raise

    def fresh_observation(self):
        obs = self.backend.observe()
        if obs.robot_id != self.m.robot_id or obs.mode != self.m.mode or not -1 <= time.time()-obs.at <= self.m.evidence_max_age_s:
            raise ValueError('stale_or_wrong_robot_observation')
        return obs

    def observe(self, s):
        if self.cancelled():
            return {'route':'halt','status':'CANCELLING','error':'operator_stop','desired_terminal':'CANCELLED'}
        if s.get('turns',0) >= self.m.max_turns or time.time()-self.j.created(self.m.id) > self.m.deadline_s:
            return {'route':'halt','error':'mission_budget_exhausted','desired_terminal':'BLOCKED'}
        try:
            obs = self.fresh_observation()
        except Exception as exc:
            self.log('observation_unavailable', {'type':type(exc).__name__})
            failures=s.get('read_errors',0)+1
            if failures<3:
                time.sleep(.2)
                return {'route':'observe','read_errors':failures,'turns':s['turns']+1}
            return {'route':'halt','error':'fresh_observation_unavailable','desired_terminal':'BLOCKED'}
        self.log('observed', asdict(obs))
        if s.get('pending'):
            # Resume never skips reconciliation because the model considers the goal done.
            return {'observation':asdict(obs),'route':'verify'}
        if not obs.safe or not obs.motion_stopped:
            return {'observation':asdict(obs),'route':'halt','error':obs.reason or 'unsafe_or_motion_active','desired_terminal':'BLOCKED'}
        if len(s['completed']) == len(self.m.steps):
            return {'observation':asdict(obs),'route':'prepare','failed_step':None}
        return {'observation':asdict(obs),'route':'plan','read_errors':0}

    def context(self, s):
        return {'goal':self.m.goal,'robot_id':self.m.robot_id,'mode':self.m.mode,
                'mission':self.m.dump(),'completed':s['completed'], 'attempts':s['attempts'],
                'observation':s.get('observation'), 'failure':s.get('error'),
                'tools':{k:{'description':v.description,'input_schema':v.schema} for k,v in self.tools.items()},
                'recent_events':self.j.events(self.m.id, limit=8)}

    def plan(self, s):
        ready = [x.id for x in self.m.steps if x.id not in s['completed'] and set(x.requires) <= set(s['completed'])]
        try:
            selected = self.planner.choose(self.context(s), ready)
            if selected not in ready:
                raise ValueError('planner_selected_unavailable_step')
        except Exception as exc:
            failures = s.get('model_errors',0)+1
            status=getattr(getattr(exc,'response',None),'status_code',None)
            self.log('planner_error', {'type':type(exc).__name__,'attempt':failures,'http_status':status})
            if status is not None and 400<=status<500 and status not in (408,429):
                return {'route':'halt','error':'planner_configuration_error','desired_terminal':'BLOCKED','model_errors':failures}
            if failures >= 3:
                return {'route':'halt','error':'planner_retry_budget_exhausted','desired_terminal':'BLOCKED','model_errors':failures}
            # Only model inference is retried here; no robot action has been dispatched.
            time.sleep(min(.5 * 2**(failures-1), 2))
            return {'route':'observe','model_errors':failures,'turns':s['turns']+1}
        self.log('plan_selected', {'step':selected})
        return {'route':'prepare','failed_step':selected,'model_errors':0,'turns':s['turns']+1}

    def prepare(self, s):
        if time.time()-self.j.created(self.m.id)>self.m.deadline_s:
            return {'route':'halt','error':'mission_deadline','desired_terminal':'BLOCKED'}
        step_id = s.get('failed_step')
        counts = dict(s['attempts'])
        if step_id is None:
            kind, tool, args, identity = 'restore','restore_initial',{}, self.m.id+':restore:'+s.get('desired_terminal','SUCCEEDED')
        else:
            step = self.step(step_id)
            n = counts.get(step_id,0)+1
            if n > step.max_attempts:
                return {'route':'halt','error':'attempt_budget_exhausted:'+step_id,'desired_terminal':'BLOCKED'}
            kind, tool, args = 'task',step.tool,step.args
            self.tools[tool].validate(args)
            identity = f'{self.m.id}:{step_id}:{n}'
            counts[step_id] = n
        operation = self.j.prepare({'id':identity,'mission':self.m.id,'kind':kind,'step':step_id,
                                    'tool':tool,'args':args,'created_at':time.time(),
                                    'deadline_at':self.j.created(self.m.id)+self.m.deadline_s,
                                    'robot_id':self.m.robot_id,'mode':self.m.mode})
        self.log('intent_saved', operation)
        return {'pending':identity,'attempts':counts,'route':'execute'}

    def execute(self, s):
        op = self.j.operation(s['pending'])
        if self.cancelled():
            return {'route':'halt','error':'operator_stop','desired_terminal':'CANCELLED'}
        if op['status'] != 'PREPARED':
            self.log('reconcile_instead_of_replay', {'operation':op['id'],'status':op['status']})
            return {'route':'verify'}
        try:
            obs = self.fresh_observation()
        except Exception:
            return {'route':'halt','error':'pre_action_observation_unavailable','desired_terminal':'BLOCKED'}
        if time.time()>op.get('deadline_at',float('inf')):
            return {'route':'halt','error':'mission_deadline','desired_terminal':'BLOCKED'}
        if not obs.safe or not obs.motion_stopped:
            return {'route':'halt','error':obs.reason or 'pre_action_gate','desired_terminal':'BLOCKED'}
        if op['kind'] == 'restore' and (obs.holding != 'empty' or obs.facts.get('restore_path_verified') is not True):
            return {'route':'halt','error':'restore_requires_empty_gripper_and_verified_path','desired_terminal':'BLOCKED'}
        if not self.j.claim(op['id']):
            return {'route':'verify'}
        self.log('action_started', {'operation':op['id'],'tool':op['tool']})
        try:
            result = self.backend.execute(op, self.cancelled)
            self.j.finish(op['id'],'RETURNED',result)
        except Exception as exc:
            self.j.finish(op['id'],'UNKNOWN',{'error_type':type(exc).__name__})
            self.log('action_outcome_unknown', {'operation':op['id'],'type':type(exc).__name__})
        return {'route':'verify'}

    def verify(self, s):
        if self.cancelled():
            return {'route':'halt','error':'operator_stop','desired_terminal':'CANCELLED'}
        op = self.j.operation(s['pending'])
        if op['status'] == 'PREPARED':
            # Crash after intent but before dispatch. This is the one safe first execution.
            return {'route':'execute'}
        try:
            verdict = self.backend.verify(op)
            required = self.m.restore_evidence if op['kind']=='restore' else (
                ('recovery_feedback',) if op['kind']=='recovery' else self.step(op['step']).evidence)
            if not verdict.accepted(op,self.m,required):
                raise ValueError('invalid_or_stale_verification')
        except Exception as exc:
            self.log('verification_error', {'operation':op['id'],'type':type(exc).__name__})
            failures=s.get('read_errors',0)+1
            if failures<3:
                time.sleep(.2)
                return {'route':'verify','read_errors':failures}
            return {'route':'halt','error':'verification_unavailable_or_stale','desired_terminal':'BLOCKED'}
        self.log('verified', asdict(verdict))
        if verdict.outcome == 'passed':
            self.j.finish(op['id'],'VERIFIED',asdict(verdict))
            if op['kind']=='restore':
                terminal = s.get('desired_terminal','SUCCEEDED')
                return {'route':'end','status':terminal,'pending':None,'safe_stop_confirmed':True}
            if op['kind']=='recovery':
                return {'route':'prepare','pending':None,'failed_step':op['step']}
            completed = {**s['completed'], op['step']:asdict(verdict)}
            return {'route':'observe','completed':completed,'pending':None,'failed_step':None,'error':'','read_errors':0}
        if op['kind']=='task' and verdict.outcome=='not_done' and verdict.safe_to_retry:
            return {'route':'recover','failed_step':op['step'],'error':verdict.reason or 'not_done'}
        return {'route':'halt','error':verdict.reason or verdict.outcome,'desired_terminal':'BLOCKED'}

    def recover(self, s):
        step = self.step(s['failed_step'])
        if s['attempts'].get(step.id,0) >= step.max_attempts or not step.recoveries:
            return {'route':'halt','error':'recovery_exhausted:'+step.id,'desired_terminal':'BLOCKED'}
        try:
            choice = self.planner.choose({**self.context(s),'recovery_for':step.id},list(step.recoveries))
            if choice not in step.recoveries:
                raise ValueError('unregistered_recovery')
        except Exception as exc:
            return {'route':'halt','error':'recovery_plan_invalid','desired_terminal':'BLOCKED'}
        identity = f"{self.m.id}:{step.id}:recovery:{s['attempts'][step.id]}"
        op = self.j.prepare({'id':identity,'mission':self.m.id,'kind':'recovery','step':step.id,
                             'tool':choice,'args':{'failed_tool':step.tool,'task_args':step.args},
                             'deadline_at':self.j.created(self.m.id)+self.m.deadline_s,
                             'created_at':time.time(),'robot_id':self.m.robot_id,'mode':self.m.mode})
        self.log('recovery_selected',op)
        return {'route':'execute','pending':identity,'turns':s['turns']+1}

    def halt(self, s):
        confirmed = self.backend.stop(s.get('error','halt'))
        self.log('halted', {'reason':s.get('error'),'stop_confirmed':confirmed})
        desired = s.get('desired_terminal','BLOCKED')
        # On a stop request, issue no automatic return movement. On failure,
        # restore only if stopped, empty and the backend explicitly certifies a return path.
        if desired != 'CANCELLED' and confirmed and self.j.has_dispatched(self.m.id) and time.time()-self.j.created(self.m.id)<self.m.deadline_s and not (s.get('pending') and self.j.operation(s['pending'])['kind']=='restore'):
            try:
                obs = self.fresh_observation()
                if obs.safe and obs.motion_stopped and obs.holding=='empty' and obs.facts.get('restore_path_verified') is True:
                    return {'route':'prepare','failed_step':None,'pending':None,'safe_stop_confirmed':True,'desired_terminal':desired}
            except Exception:
                pass
        return {'route':'end','status':desired,'safe_stop_confirmed':confirmed}
