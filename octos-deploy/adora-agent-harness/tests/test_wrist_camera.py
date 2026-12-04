import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
from adora_harness.physics.scene import build_scene
from adora_harness.physics.world import World


def test_wrist_near_plane_leaves_close_objects_visible(tmp_path):
    model = mujoco.MjModel.from_xml_path(str(build_scene(tmp_path / "scene.xml")))
    # The old fleet scene used a 104 mm clip. The wrist sees surfaces at 26 mm.
    assert 0 < model.stat.extent * model.vis.map.znear < .003


def test_wrist_housing_strike_stops_arm_and_base(tmp_path, monkeypatch):
    monkeypatch.setattr(World, "_render", lambda self: None)
    world = World(tmp_path, speed=0)
    try:
        model, data = world.model, world.data
        data.qpos[world.arm_q] = [0, -.8, 1, .8, 0]
        mujoco.mj_forward(model, data)
        # Set up an intentional overlap between the housing and the upper socket.
        base_xy = [model.joint(axis).qposadr[0] for axis in ("base_x", "base_y")]
        offset = data.geom("valve_upper_socket").xpos[:2] - data.geom("camera_housing_collision").xpos[:2]
        data.qpos[base_xy] += offset - [.04, 0]
        data.ctrl[world.base_controls] = [.2, .1, 0]
        mujoco.mj_forward(model, data)
        pair = {model.geom(n).id for n in ("valve_upper_socket", "camera_housing_collision")}
        assert any({c.geom1, c.geom2} == pair for c in data.contact)
        with pytest.raises(RuntimeError, match="wrist_camera_contact"):
            world.advance(.01)
        np.testing.assert_array_equal(data.ctrl[world.base_controls], 0)
        np.testing.assert_allclose(data.ctrl[world.arm_u], data.qpos[world.arm_q])
    finally:
        world.close()
