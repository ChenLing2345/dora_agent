import numpy as np
import pytest

pytest.importorskip('mujoco')
from adora_harness.physics.mission import TOOLS, mission
from adora_harness.physics.policy import parse_action


@pytest.mark.parametrize('backend', ['vla','wam','geometry'])
def test_dispatch_uses_selected_provider_only_for_pick_and_place(backend):
    m = mission('test', backend)
    m.validate(TOOLS)
    assert [(s.id, s.args['backend']) for s in m.steps if 'backend' in s.args] == [('pick',backend),('place',backend)]


@pytest.mark.parametrize('key,value', [
    ('id', 'previous'), ('backend','wam'), ('actions', []), ('actions', [[0]*7]),
    ('actions', [[float('nan')]*6]), ('actions', [['0']*6]), ('actions', [[.2]*6]),
    ('actions', [[-.18]+[0]*5]), ('actions', [[0]*6]*65)])
def test_bad_reply_never_generates_an_action(key, value):
    reply = dict(id='now',backend='vla',actions=[[0]*6])
    reply[key] = value
    with pytest.raises(ValueError):
        parse_action(reply,'vla','now',np.zeros(6),np.tile([-.12,.3],(6,1)))


def test_only_the_observed_first_action_is_dispatched():
    reply = dict(id='now',backend='wam',actions=[[.1]*6,[.25]*6])
    assert np.allclose(parse_action(reply,'wam','now',np.zeros(6),np.tile([-1,1],(6,1))),.1)
