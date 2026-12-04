"""Fault cases derived from this robot's observed failures and harness boundaries."""
from dataclasses import replace
import time
import httpx
import pytest
from adora_harness.contracts import Mission
from adora_harness.simulator import SimBackend,TOOLS,example_mission,RECOVERY_FOR,PowerLoss
from adora_harness.planner import SimulationPlanner
from adora_harness.runtime import Harness


def short_mission(kind='valve'):
    m=example_mission()
    if kind=='valve':chosen=[m.steps[1]]
    elif kind=='navigation':chosen=[m.steps[0]]
    else:chosen=[m.steps[5],m.steps[7]]
    steps=tuple(replace(s,requires=(() if n==0 else (chosen[n-1].id,))) for n,s in enumerate(chosen))
    return replace(m,steps=steps)


def build(tmp_path,kind='valve',faults=None,planner=None):
    b=SimBackend(tmp_path,faults)
    h=Harness(short_mission(kind),TOOLS,b,planner or SimulationPlanner(),tmp_path,lock_dir=tmp_path/'lock')
    return h,b


@pytest.mark.parametrize('fault',['camera_missing','depth_missing','target_lost','ik_unreachable','tracking_lag'])
def test_valve_recovery_requires_matching_remedy(tmp_path,fault):
    h,b=build(tmp_path,faults={'open_valve':[fault]})
    try:
        r=h.run();assert r['status']=='SUCCEEDED'
        events=h.j.events('demo')
        recovery=[e['payload']['tool'] for e in events if e['kind']=='recovery_selected']
        assert recovery==[RECOVERY_FOR[fault]]
        assert r['attempts']['open_valve']==2
        assert b.get('active_faults')=={}
    finally:h.close();b.close()


@pytest.mark.parametrize('fault',['obstacle','localization_lost'])
def test_navigation_recovers_before_proceeding(tmp_path,fault):
    h,b=build(tmp_path,'navigation',{'nav_valve':[fault]})
    try:
        r=h.run();assert r['status']=='SUCCEEDED'
        assert r['attempts']['nav_valve']==2
        assert b.get('world')['waypoint']=='point1'
    finally:h.close();b.close()


@pytest.mark.parametrize('fault',['false_success','dropped_after_lift','ik_unreachable'])
def test_pick_recover_then_place(tmp_path,fault):
    h,b=build(tmp_path,'object',{'pick':[fault]})
    try:
        r=h.run();assert r['status']=='SUCCEEDED'
        assert r['attempts']['pick']==2
        assert b.get('world')['placed'] and b.get('world')['holding']=='empty'
    finally:h.close();b.close()


def test_payload_loss_in_transit_recovered_with_registered_tool(tmp_path):
    b=SimBackend(tmp_path,{'nav_basket':['payload_drop']})
    h=Harness(example_mission(),TOOLS,b,SimulationPlanner(),tmp_path,lock_dir=tmp_path/'lock')
    try:
        r=h.run();assert r['status']=='SUCCEEDED'
        assert r['attempts']['nav_basket']==2
        assert any(e['kind']=='recovery_selected' and e['payload']['tool']=='recover_payload' for e in h.j.events('demo'))
        assert b.get('world')['placed']
    finally:h.close();b.close()


def test_wrong_recovery_does_not_magically_clear_fault(tmp_path):
    class WrongRemedy:
        def choose(self,context,allowed):return allowed[0] # chooses reobserve for IK failure
    h,b=build(tmp_path,faults={'open_valve':['ik_unreachable']},planner=WrongRemedy())
    try:
        r=h.run();assert r['status']=='BLOCKED'
        assert b.get('active_faults')['open_valve']=='ik_unreachable'
        assert b.get('world')['valve']=='closed'
    finally:h.close();b.close()


@pytest.mark.parametrize('status',[429,503])
def test_transient_model_http_errors_recover_without_motion_replay(tmp_path,status):
    class Intermittent:
        def __init__(self):self.n=0
        def choose(self,context,allowed):
            self.n+=1
            if self.n==1:
                httpx.Response(status,request=httpx.Request('POST','https://example.invalid/')).raise_for_status()
            return allowed[0]
    h,b=build(tmp_path,planner=Intermittent())
    try:
        r=h.run();assert r['status']=='SUCCEEDED'
        assert r['attempts']['open_valve']==1
    finally:h.close();b.close()


def test_bad_model_selection_never_dispatches_task(tmp_path):
    class Invalid:
        def choose(self,*args):return 'unregistered_shell'
    h,b=build(tmp_path,planner=Invalid())
    try:
        r=h.run();assert r['status']=='BLOCKED'
        assert b.db.execute('SELECT count(*) FROM calls').fetchone()[0]==0
    finally:h.close();b.close()


@pytest.mark.parametrize('persistent',[False,True])
def test_observer_connection_failure_has_bounded_retries(tmp_path,persistent):
    h,b=build(tmp_path);observe=b.observe;calls=[]
    def intermittent():
        calls.append(1)
        if persistent or len(calls)==1:raise ConnectionError('sensor bridge unavailable')
        return observe()
    b.observe=intermittent
    try:
        r=h.run();assert r['status']==('BLOCKED' if persistent else 'SUCCEEDED')
        if persistent:assert len(calls)==3
    finally:h.close();b.close()


@pytest.mark.parametrize('damage',['missing_retention','wrong_operation','wrong_mode','future_timestamp'])
def test_forged_or_mismatched_evidence_never_passes(tmp_path,damage):
    h,b=build(tmp_path,'object');verify=b.verify
    def corrupt(op):
        v=verify(op)
        if damage=='missing_retention':v.evidence=[e for e in v.evidence if e['source']!='retention']
        elif damage=='wrong_operation':v.operation_id='old-operation'
        elif damage=='wrong_mode':v.mode='real'
        else:v.at=time.time()+100
        return v
    b.verify=corrupt
    try:
        r=h.run();assert r['status']=='BLOCKED'
        assert 'pick' not in r['completed']
        assert b.get('world')['holding']=='screwdriver' # hold it; don't release to make recovery look successful
    finally:h.close();b.close()


def test_stop_not_confirmed_never_claims_safe_stop(tmp_path):
    h,b=build(tmp_path);b.unsafe=True;b.stop=lambda reason:False
    try:
        r=h.run();assert r['status']=='BLOCKED'
        assert r['safe_stop_confirmed'] is False
        assert not b.get('world')['restored']
    finally:h.close();b.close()


def test_return_path_unknown_prevents_fold_motion(tmp_path):
    h,b=build(tmp_path);observe=b.observe
    def unknown_path():
        o=observe();o.facts['restore_path_verified']=False;return o
    b.observe=unknown_path
    try:
        r=h.run();assert r['status']=='BLOCKED'
        assert b.get('world')['valve']=='open'
        assert not b.get('world')['restored']
    finally:h.close();b.close()


def test_crash_before_dispatch_can_execute_once_on_resume(tmp_path):
    h,b=build(tmp_path);claim=h.j.claim
    def crash_before_claim(identity):raise PowerLoss()
    h.j.claim=crash_before_claim
    with pytest.raises(PowerLoss):h.run()
    h.close();b.close()
    h,b=build(tmp_path)
    try:
        assert h.run(resume=True)['status']=='SUCCEEDED'
        assert b.db.execute("SELECT count(*) FROM calls WHERE id='demo:open_valve:1'").fetchone()[0]==1
    finally:h.close();b.close()


def test_crash_after_claim_without_known_effect_stays_unknown(tmp_path):
    h,b=build(tmp_path);claim=h.j.claim
    def crash_after_claim(identity):claim(identity);raise PowerLoss()
    h.j.claim=crash_after_claim
    with pytest.raises(PowerLoss):h.run()
    h.close();b.close()
    h,b=build(tmp_path)
    try:
        r=h.run(resume=True);assert r['status']=='BLOCKED'
        assert b.db.execute("SELECT count(*) FROM calls WHERE id='demo:open_valve:1'").fetchone()[0]==0
    finally:h.close();b.close()
