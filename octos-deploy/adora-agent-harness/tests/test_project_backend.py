import json
import sys
import time
from dataclasses import replace
import httpx
import pytest
from adora_harness.backend import ProjectBackend
from adora_harness.contracts import canonical
from adora_harness.simulator import example_mission


def setup(tmp_path, *, unsafe=False, capability=True):
    skill=tmp_path/'skill';skill.mkdir()
    (skill/'manifest.json').write_text(json.dumps({'binary':'main','tools':[{
        'name':'navigate_to_waypoint','input_schema':{'type':'object','properties':{'waypoint':{'type':'string'}},'required':['waypoint'],'additionalProperties':False}}]}))
    (skill/'main').write_text('#!'+sys.executable+'\nimport json,sys,time\na=json.load(sys.stdin)\ntime.sleep(.4)\nprint(json.dumps({"success":True,"args":a}))\n')
    (skill/'main').chmod(0o755)
    m=example_mission();m=replace(m,mode='real',steps=m.steps[:1])
    requests=[]
    def api(request):
        path=request.url.path;requests.append(path)
        if path=='/capabilities':data={'robot_id':m.robot_id,'mode':'real','calibration_id':'current',**{k:capability for k in ['exclusive_actuator_gate','latched_stop','watchdog','fresh_joint_feedback','independent_task_verification']}}
        elif path=='/supports':data={'supported':True}
        elif path=='/claim':data={'lease':'test-lease','already_dispatched':False}
        elif path=='/observe':data={'robot_id':m.robot_id,'mode':'real','at':time.time(),'motion_stopped':True,'safe':not unsafe,'holding':'empty','facts':{},'reason':'dropped_payload' if unsafe else ''}
        elif path=='/stop':data={'stop_latched':True}
        elif path=='/release':data={'command_gate_closed':True}
        elif path=='/heartbeat':data={'ok':True}
        else:raise AssertionError(path)
        return httpx.Response(200,json=data)
    config={'robot_id':m.robot_id,'artifact_dir':str(tmp_path/'evidence'),'supervisor_url':'http://127.0.0.1:8891',
            'calibration_id':'current','recoveries':list(m.steps[0].recoveries),
            'skills':[{'directory':str(skill),'allow_tools':['navigate_to_waypoint'],'timeout_s':2}]}
    b=ProjectBackend(config,m,transport=httpx.MockTransport(api))
    return b,requests


def operation():
    return {'id':'mission:nav:1','kind':'task','tool':'navigate_to_waypoint','args':{'waypoint':'point1'}}


def test_legacy_stdin_and_argv_protocol_kept(tmp_path):
    b,requests=setup(tmp_path)
    try:
        b.preflight();r=b.execute(operation(),lambda:False)
        assert r['tool_result']['args']=={'waypoint':'point1'}
        assert r['exit_code']==0
        assert '/heartbeat' in requests and requests[-1]=='/release'
    finally:b.close()


def test_monitor_stops_live_command_on_payload_loss(tmp_path):
    b,requests=setup(tmp_path,unsafe=True)
    try:
        with pytest.raises(RuntimeError,match='dropped_payload'):b.execute(operation(),lambda:False)
        assert '/stop' in requests
        assert b.active is None
    finally:b.close()


def test_missing_real_controller_gate_rejected(tmp_path):
    b,_=setup(tmp_path,capability=False)
    try:
        with pytest.raises(RuntimeError,match='capabilities'):b.preflight()
    finally:b.close()
