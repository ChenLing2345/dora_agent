"""Local mission lifecycle entrypoint; stop is persistent and does not need the LLM."""
import argparse
import json
import os
import sys
from pathlib import Path
from .contracts import Mission,canonical
from .storage import Journal


def parser():
    p=argparse.ArgumentParser(prog='adora-harness')
    sub=p.add_subparsers(dest='command',required=True)
    demo=sub.add_parser('demo');demo.add_argument('--state-dir',required=True)
    demo.add_argument('--faults',action='store_true');demo.add_argument('--crash-after-action',action='store_true')
    demo.add_argument('--resume',action='store_true');demo.add_argument('--planner',choices=['fixture','kimi'],default='fixture')
    demo.add_argument('--model',default='kimi-for-coding');demo.add_argument('--base-url',default='https://api.kimi.com/coding/v1')
    for name in ('run','preflight'):
        r=sub.add_parser(name);r.add_argument('--mission',required=True);r.add_argument('--deployment',required=True)
        r.add_argument('--state-dir',required=True);r.add_argument('--real',action='store_true');r.add_argument('--resume',action='store_true')
    for name in ('status','stop'):
        r=sub.add_parser(name);r.add_argument('--state-dir',required=True);r.add_argument('--mission-id',required=True)
    return p


def main():
    args=parser().parse_args();directory=Path(args.state_dir).expanduser().resolve()
    if args.command in ('status','stop'):
        if not (directory/'journal.sqlite').is_file():raise SystemExit('mission state does not exist')
        j=Journal(directory/'journal.sqlite')
        try:
            j.mission(args.mission_id)
            if args.command=='stop':
                j.request_stop(args.mission_id)
                print(canonical({'stop_requested':True,'physical_stop_confirmed':False,
                                 'note':'运行中的 harness 将处理停止；此消息仅证明请求已持久化。'}))
            else:
                import sqlite3
                from langgraph.checkpoint.sqlite import SqliteSaver
                with sqlite3.connect(directory/'checkpoints.sqlite') as c:
                    checkpoint=SqliteSaver(c).get({'configurable':{'thread_id':args.mission_id}})
                print(canonical({'historical':True,'state':checkpoint['channel_values'] if checkpoint else {},
                                 'events':j.events(args.mission_id,limit=20)}))
        finally:j.close()
        return 0
    from .runtime import Harness
    from .planner import KimiPlanner,SimulationPlanner
    backend=planner=harness=None
    try:
        if args.command=='demo':
            from .simulator import SimBackend,TOOLS,example_mission
            mission=example_mission()
            faults={'nav_valve':['obstacle'],'open_valve':['camera_missing','ik_unreachable'],
                    'nav_meter':['lost_ack'],'read_meter':['camera_missing'],
                    'nav_screwdriver':['localization_lost'],'pick':['false_success','dropped_after_lift'],
                    'nav_basket':['payload_drop'],'place':['camera_missing'],
                    'return_start':['obstacle']} if args.faults else {}
            backend=SimBackend(directory,faults);backend.crash_next=args.crash_after_action
            planner=KimiPlanner(base_url=args.base_url,model=args.model) if args.planner=='kimi' else SimulationPlanner(args.faults)
            tools=TOOLS
        else:
            from .backend import ProjectBackend
            mission=Mission.load(json.loads(Path(args.mission).read_text()))
            config=json.loads(Path(args.deployment).read_text())
            backend=ProjectBackend(config,mission)
            capabilities=backend.preflight()
            if args.command=='preflight':
                print(canonical({'motion_sent':False,'capabilities':capabilities}));return 0
            if not args.real:raise ValueError('run on hardware requires --real')
            planner=KimiPlanner(**config.get('kimi',{}));tools=backend.tools
        harness=Harness(mission,tools,backend,planner,directory,real_enabled=getattr(args,'real',False))
        state=harness.run(resume=args.resume)
        report={'mode':mission.mode,'planner':'kimi' if isinstance(planner,KimiPlanner) else 'deterministic_test_fixture',
                'state':state,'events':harness.j.events(mission.id)}
        (directory/'report.json').write_text(canonical(report))
        print(canonical({'status':state['status'],'mode':mission.mode,'completed':list(state['completed']),
                         'report':str(directory/'report.json'),'error':state.get('error','')}))
        return 0 if state['status']=='SUCCEEDED' else 2
    finally:
        for item in (harness,backend,planner):
            if item is not None and hasattr(item,'close'):item.close()


if __name__=='__main__':
    sys.exit(main())
