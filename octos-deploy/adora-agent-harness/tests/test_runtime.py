import json
import time
from dataclasses import replace
import pytest
from adora_harness.runtime import Harness
from adora_harness.simulator import SimBackend,TOOLS,example_mission,PowerLoss
from adora_harness.planner import SimulationPlanner
from adora_harness.contracts import Observation,Verdict
from adora_harness.storage import robot_lock


def build(tmp_path, *, faults=None, planner=None, mission=None):
    b=SimBackend(tmp_path,faults)
    h=Harness(mission or example_mission(),TOOLS,b,planner or SimulationPlanner(),tmp_path,lock_dir=tmp_path/'locks')
    return h,b


def test_whole_mission_recovers_without_user(tmp_path):
    h,b=build(tmp_path,faults={'open_valve':['camera_missing'],'pick':['false_success','dropped_after_lift'],
                              'nav_meter':['lost_ack']},planner=SimulationPlanner(True))
    try:
        result=h.run()
        assert result['status']=='SUCCEEDED'
        assert len(result['completed'])==9
        assert result['attempts']['pick']==3
        assert result['attempts']['nav_meter']==1  # lost acknowledgement never causes another drive
        assert b.get('world')=={'waypoint':'start','valve':'open','holding':'empty','placed':True,'restored':True,'reading':0.42}
        assert sum(e['kind']=='recovery_selected' for e in h.j.events('demo'))==3
    finally:h.close();b.close()


def test_restart_after_physical_effect_does_not_repeat(tmp_path):
    h,b=build(tmp_path);b.crash_next=True
    with pytest.raises(PowerLoss):h.run()
    assert b.get('world')['waypoint']=='point1'
    h.close();b.close()
    h,b=build(tmp_path)
    try:
        result=h.run(resume=True)
        assert result['status']=='SUCCEEDED'
        assert b.db.execute("SELECT count(*) FROM calls WHERE id='demo:nav_valve:1'").fetchone()[0]==1
        assert any(e['kind']=='reconcile_instead_of_replay' for e in h.j.events('demo'))
    finally:h.close();b.close()


def test_false_success_exhausts_budget_and_never_completes(tmp_path):
    h,b=build(tmp_path,faults={'open_valve':['false_success']*3})
    try:
        r=h.run();assert r['status']=='BLOCKED'
        assert 'open_valve' not in r['completed']
        assert r['attempts']['open_valve']==3
        assert b.get('world')['valve']=='closed'
        assert b.get('world')['restored']
    finally:h.close();b.close()


def test_persistent_stop_never_moves(tmp_path):
    h,b=build(tmp_path);h.j.request_stop('demo')
    try:
        assert h.run()['status']=='CANCELLED'
        assert b.db.execute('SELECT count(*) FROM calls').fetchone()[0]==0
    finally:h.close();b.close()


def test_stop_arriving_during_action_has_no_followup_motion(tmp_path):
    h,b=build(tmp_path)
    execute=b.execute
    def stop_after_effect(op,cancelled):
        result=execute(op,cancelled);h.j.request_stop('demo');return result
    b.execute=stop_after_effect
    try:
        r=h.run();assert r['status']=='CANCELLED'
        assert b.db.execute('SELECT count(*) FROM calls').fetchone()[0]==1
        assert not r['completed']
    finally:h.close();b.close()


@pytest.mark.parametrize('failure',['wrong_robot','stale','unsafe','restore_failed'])
def test_safety_and_proof_failures_cannot_succeed(tmp_path,failure):
    h,b=build(tmp_path)
    if failure=='wrong_robot':b.bad_verdict=True
    if failure=='unsafe':b.unsafe=True
    if failure=='restore_failed':b.restore_fails=True
    if failure=='stale':
        verify=b.verify
        def stale(op):
            v=verify(op);v.at-=60;return v
        b.verify=stale
    try:
        assert h.run()['status']=='BLOCKED'
    finally:h.close();b.close()


def test_read_only_verification_retries_without_repeating_action(tmp_path):
    h,b=build(tmp_path);verify=b.verify;calls=[]
    def intermittent(op):
        calls.append(op['id'])
        if len(calls)==1:raise ConnectionError('camera temporarily unavailable')
        return verify(op)
    b.verify=intermittent
    try:
        assert h.run()['status']=='SUCCEEDED'
        assert b.db.execute("SELECT count(*) FROM calls WHERE id='demo:nav_valve:1'").fetchone()[0]==1
    finally:h.close();b.close()


def test_mission_goal_cannot_change_on_resume(tmp_path):
    h,b=build(tmp_path);h.close();b.close()
    with pytest.raises(ValueError,match='different goal'):
        build(tmp_path,mission=replace(example_mission(),goal='another goal'))


def test_second_controller_rejected(tmp_path):
    with robot_lock(tmp_path,'robot'):
        with pytest.raises(RuntimeError,match='another harness'):
            with robot_lock(tmp_path,'robot'):pass


def test_deadline_blocks_without_restore_loop(tmp_path):
    h,b=build(tmp_path,mission=replace(example_mission(),deadline_s=.00001))
    try:
        assert h.run()['status']=='BLOCKED'
        assert b.db.execute('SELECT count(*) FROM calls').fetchone()[0]==0
    finally:h.close();b.close()


def test_unknown_action_is_not_retried(tmp_path):
    h,b=build(tmp_path)
    def fail(op,cancelled):raise TimeoutError('unknown outcome')
    b.execute=fail
    try:
        r=h.run();assert r['status']=='BLOCKED'
        assert r['attempts']['nav_valve']==1
    finally:h.close();b.close()


def test_no_automatic_emptying_gripper_at_end(tmp_path):
    mission=example_mission()
    mission=replace(mission,steps=mission.steps[:6])
    h,b=build(tmp_path,mission=mission)
    try:
        r=h.run();assert r['status']=='BLOCKED'
        assert b.get('world')['holding']=='screwdriver'
        assert not b.get('world')['restored']
    finally:h.close();b.close()


def test_historical_success_is_labelled(tmp_path):
    h,b=build(tmp_path)
    try:
        h.run();world=b.get('world');world['valve']='closed';b.set('world',world)
        assert h.run(resume=True)['historical'] is True
    finally:h.close();b.close()


def test_boolean_strings_rejected():
    with pytest.raises(ValueError):Observation('r','real',time.time(),'true','false')
    with pytest.raises(ValueError):Verdict('not_done','id','r','real',time.time(),safe_to_retry='false')


def test_authentication_error_is_not_retried_as_physical_failure(tmp_path):
    import httpx
    class AuthFailure:
        def __init__(self):self.calls=0
        def choose(self,*args):
            self.calls+=1
            response=httpx.Response(401,request=httpx.Request('POST','https://example.invalid/'))
            response.raise_for_status()
    planner=AuthFailure();h,b=build(tmp_path,planner=planner)
    try:
        result=h.run();assert result['status']=='BLOCKED'
        assert planner.calls==1
        assert result['error']=='planner_configuration_error'
    finally:h.close();b.close()
