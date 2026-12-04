"""Patrol goals retain the requested state all the way to the physical dispatcher."""
from types import SimpleNamespace

import numpy as np
import pytest

from adora_harness.physics.patrol import Patrol
from adora_harness.physics.patrol_program import expand, tools
from adora_harness.physics.scene import WAYPOINTS


@pytest.mark.parametrize("state", ["open", "closed"])
def test_valve_goal_senses_before_acting(state):
    goal, = expand([{"skill":"set_state", "object":"valve", "target_state":state}], {})
    goal["id"] = "r1-1"
    patrol = object.__new__(Patrol)
    patrol.w = SimpleNamespace(base=lambda: np.array(WAYPOINTS["point1"]))
    assert patrol.candidate(goal, False)["tool"] == "inspect_valve"
    goal["observation"] = {"valve_state":"partial", "camera_handle_angle_deg":38.}
    action = patrol.candidate(goal, False)
    assert action["tool"] == "valve_operate_loop"
    assert action["args"] == {"target_state":state}
    tools()[action["tool"]].validate(action["args"])


def test_existing_recipe_uses_new_valve_goal():
    registry = {"repair":{"program":[{"skill":"open_valve"}]}}
    assert expand([{"skill":"repair"}],registry) == [
        {"skill":"set_state", "object":"valve", "target_state":"open"}
    ]
