import pytest
from adora_harness.physics.measurement import run_program
from adora_harness.physics.patrol_program import expand, tools
from adora_harness.physics.skill_lab import score


def test_hidden_reader_cannot_be_reached_through_a_saved_recipe():
    with pytest.raises(ValueError,match="禁用"):
        expand([{"skill":"round"}],{"round":{"program":[{"skill":"read_meter"}]}},disabled=("read_meter",))
    assert "meter_detect" not in tools(("meter_detect",))


def test_saved_measurement_carries_its_station():
    learned={"read_dial":{"station":"meter","measurement":{"source":"result = 1"}}}
    assert expand([{"skill":"read_dial"}],learned,disabled=("read_meter",))==[
        {"skill":"read_dial","station":"meter"}]


def test_constant_reader_fails_changed_and_missing_needle_cases():
    cases=score("result = 0.675",[(.675,{}),(.25,{}),(None,{})])
    assert [c["pass"] for c in cases]==[True,False,False]


def test_program_cannot_import_or_read_world_state():
    with pytest.raises(ValueError):
        run_program("import os",{})
    with pytest.raises(ValueError):
        run_program("result = world.data.time",{})
