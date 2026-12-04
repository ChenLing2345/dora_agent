"""Run existing skill entrypoints; independent robot supervisor owns monitoring/proof.

The supervisor must own the actuator command gate, latch stop on lost heartbeat,
verify actual sensors, and expose the documented JSON protocol. Legacy scripts
that bypass that gate cannot safely be enrolled as unattended tools.
"""
import json
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path
import httpx
from .contracts import Observation, Verdict, Tool, canonical


class ProjectBackend:
    mode='real'
    def __init__(self, config, mission, *, transport=None):
        self.robot_id=config['robot_id']
        if mission.mode!='real' or mission.robot_id!=self.robot_id:
            raise ValueError('real backend and mission identity/mode mismatch')
        self.config=config
        self.mission=mission
        self.directory=Path(config['artifact_dir']).expanduser().resolve()
        self.directory.mkdir(parents=True,exist_ok=True)
        self.client=httpx.Client(base_url=config['supervisor_url'].rstrip('/')+'/', timeout=3,transport=transport)
        self.tools={};self.commands={}
        for item in config['skills']:
            root=Path(item['directory']).expanduser().resolve()
            manifest=json.loads((root/'manifest.json').read_text())
            entry=(root/manifest.get('binary','main')).resolve()
            if not entry.is_relative_to(root) or not entry.is_file():
                raise ValueError('invalid skill entrypoint')
            for definition in manifest['tools']:
                name=definition['name']
                if name not in item['allow_tools']:continue
                if name in self.tools:raise ValueError('duplicate tool registration')
                self.tools[name]=Tool(name,definition.get('description',''),definition['input_schema'],
                                      timeout_s=min(float(item.get('timeout_s',manifest.get('timeout_secs',240))),900))
                self.commands[name]=(entry,root)
        mission.validate(self.tools)
        for step in mission.steps:
            if not set(step.recoveries)<=set(config.get('recoveries',[])):
                raise ValueError('mission references unregistered recovery')
        self.active=None
        self.lease=None

    def request(self,path,body=None):
        response=self.client.get(path) if body is None else self.client.post(path,json=body)
        response.raise_for_status()
        return response.json()

    def preflight(self):
        c=self.request('capabilities')
        required=('exclusive_actuator_gate','latched_stop','watchdog','fresh_joint_feedback','independent_task_verification')
        if c.get('robot_id')!=self.robot_id or c.get('mode')!='real' or any(c.get(x) is not True for x in required):
            raise RuntimeError('supervisor lacks verified robot identity or required actuator/verification capabilities')
        if not c.get('calibration_id') or c['calibration_id']!=self.config['calibration_id']:
            raise RuntimeError('calibration mismatch: do not reuse old-arm calibration')
        for step in self.mission.steps:
            # tool + args, especially object phase=place, must be explicitly supported.
            response=self.request('supports',{'tool':step.tool,'args':step.args,'evidence':list(step.evidence)})
            if response.get('supported') is not True:
                raise RuntimeError('unsupported physical tool/verification: '+step.id)
            for recovery in step.recoveries:
                response=self.request('supports',{'tool':recovery,'args':{'failed_tool':step.tool,'task_args':step.args},'evidence':['recovery_feedback']})
                if response.get('supported') is not True:
                    raise RuntimeError('unsupported recovery: '+recovery)
        if self.request('supports',{'tool':'restore_initial','args':{},'evidence':list(self.mission.restore_evidence)}).get('supported') is not True:
            raise RuntimeError('unsupported initial-pose restore')
        return c

    def observe(self):
        data=self.request('observe')
        return Observation(**data)

    def _fresh(self):
        o=self.observe()
        if o.robot_id!=self.robot_id or o.mode!='real' or not -1<=time.time()-o.at<=self.mission.evidence_max_age_s:
            raise RuntimeError('stale_or_wrong_robot_observation')
        return o

    def _tick(self,cancelled,deadline):
        if cancelled() or time.monotonic()>deadline:
            raise TimeoutError('cancelled_or_tool_deadline')
        self.request('heartbeat',{'lease':self.lease})
        obs=self._fresh()
        if obs.safe is not True:
            raise RuntimeError('monitor:'+obs.reason)
        # motion_stopped is intentionally not required WHILE an action is running.
        # safe must cover current task invariants, including carrying-object loss.

    def execute(self,op,cancelled):
        limit=self.tools[op['tool']].timeout_s if op['kind']=='task' else 90
        limit=min(limit,self.mission.deadline_s,op.get('deadline_at',time.time()+limit)-time.time())
        if limit<=0:raise TimeoutError('mission deadline')
        deadline=time.monotonic()+limit
        claim=self.request('claim',{'operation':op,'timeout_s':limit})
        self.lease=claim['lease']
        try:
            if claim.get('already_dispatched') is True:
                return {'reconciled':True}  # supervisor's persistent ledger is authoritative
            if op['kind']!='task':
                if op['kind']=='recovery' and op['tool'] not in self.config['recoveries']:
                    raise ValueError('unregistered recovery')
                self.request('start',{'lease':self.lease,'operation':op})
                while True:
                    self._tick(cancelled,deadline)
                    status=self.request('operation',{'operation_id':op['id']})
                    if status['status'] in ('returned','failed','stopped'):
                        return status
                    time.sleep(.2)
            entry,root=self.commands[op['tool']]
            self.tools[op['tool']].validate(op['args'])
            env=dict(os.environ,ADORA_OPERATION_ID=op['id'],ADORA_SUPERVISOR_LEASE=self.lease,
                     ADORA_SUPERVISOR_URL=self.config['supervisor_url'])
            # No shell expansion and no AI-generated command/path. Bounded files avoid
            # deadlocking a controller whose stderr fills a PIPE.
            with tempfile.TemporaryFile(dir=self.directory) as stdout, tempfile.TemporaryFile(dir=self.directory) as stderr:
                self.active=subprocess.Popen([str(entry),op['tool']],cwd=root,stdin=subprocess.PIPE,
                    stdout=stdout,stderr=stderr,env=env,start_new_session=True)
                self.active.stdin.write(canonical(op['args']).encode());self.active.stdin.close()
                while self.active.poll() is None:
                    self._tick(cancelled,deadline)
                    if stdout.tell()+stderr.tell()>8*1024*1024:
                        raise RuntimeError('tool_log_budget_exhausted')
                    time.sleep(.2)
                code=self.active.returncode
                stdout.seek(0);output=stdout.read(1024*1024).decode(errors='replace')
                stderr.seek(0);errors=stderr.read(1024*1024).decode(errors='replace')
                artifact=self.directory/(op['id'].replace(':','_')+'.json')
                artifact.write_text(canonical({'operation_id':op['id'],'exit_code':code,'stdout':output,'stderr':errors}))
                self.active=None
                # Tool JSON is an execution result, NEVER accepted directly as proof.
                result=None
                for line in reversed(output.splitlines()):
                    try:result=json.loads(line);break
                    except ValueError:pass
                return {'exit_code':code,'tool_result':result,'artifact':str(artifact)}
        except BaseException:
            self.stop('tool_execution_interrupted')
            raise
        finally:
            try:
                if self.lease:
                    released=self.request('release',{'lease':self.lease})
                    if released.get('command_gate_closed') is not True:
                        raise RuntimeError('operation lease did not close its command gate')
            except Exception:
                self.stop('lease_release_unconfirmed')
                raise
            finally:
                self.lease=None

    def verify(self,op):
        return Verdict(**self.request('verify',{'operation':op}))

    def stop(self,reason):
        confirmed=False
        try:
            result=self.request('stop',{'reason':reason,'lease':self.lease})
            obs=self._fresh()
            confirmed=result.get('stop_latched') is True and obs.motion_stopped is True
        except Exception:
            pass
        finally:
            # Terminate command producer after asking supervisor to latch its gate.
            # Killing a process is NOT a physical stop, hence the independent confirmation.
            if self.active and self.active.poll() is None:
                os.killpg(self.active.pid,signal.SIGTERM)
                try:self.active.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    os.killpg(self.active.pid,signal.SIGKILL);self.active.wait(timeout=2)
            self.active=None
        return confirmed

    def close(self):self.client.close()
