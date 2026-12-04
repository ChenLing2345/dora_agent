"""Octos tool entrypoint. Start a configured systemd mission; status != success."""
import json
import os
import subprocess
import sys
from pathlib import Path
from .contracts import Mission,canonical
from .storage import Journal


def main():
    name=sys.argv[1] if len(sys.argv)>1 else ''
    args=json.load(sys.stdin)
    if set(args)!={'mission_id'}:raise ValueError('only mission_id is accepted')
    identity=args['mission_id']
    if not isinstance(identity,str) or not identity or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_' for c in identity):
        raise ValueError('invalid mission_id')
    root=Path(os.environ['ADORA_STATE_ROOT']).expanduser().resolve()
    directory=root/identity
    if name=='run_harness':
        # Mission files are provisioned by the operator/application; the model cannot
        # change the robot, goal, safety requirements, executable path or evidence checks.
        mission=Mission.load(json.loads((directory/'mission.json').read_text()))
        if mission.id!=identity:raise ValueError('mission_id mismatch')
        result=subprocess.run(['systemctl','--user','start',f'adora-harness@{identity}.service'],
                              capture_output=True,text=True,timeout=10)
        if result.returncode:raise RuntimeError(result.stderr.strip())
        print(canonical({'accepted':True,'task_complete':False,'mission_id':identity,
                         'output':'任务已交给持久化 worker；完成情况请查询 harness_status。'}))
    elif name=='harness_stop':
        if not (directory/'journal.sqlite').exists():raise ValueError('mission has not started')
        j=Journal(directory/'journal.sqlite')
        try:j.mission(identity);j.request_stop(identity)
        finally:j.close()
        print(canonical({'stop_requested':True,'physical_stop_confirmed':False}))
    elif name=='harness_status':
        from .cli import main as cli
        sys.argv=['adora-harness','status','--state-dir',str(directory),'--mission-id',identity]
        return cli()
    else:raise ValueError('unregistered harness tool')
    return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except Exception as exc:
        print(canonical({'accepted':False,'error':str(exc),'task_complete':False}))
        raise SystemExit(2)
