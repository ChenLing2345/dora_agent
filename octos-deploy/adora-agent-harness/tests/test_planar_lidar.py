import numpy as np
import pytest

mujoco = pytest.importorskip('mujoco')
from adora_harness.physics.lidar import PlanarLidar


def test_real_scan_detects_side_obstacle_only_when_strafing_towards_it(tmp_path):
    model = mujoco.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <body name="mobile"><site name="lidar" pos=".14 0 .20"/></body>
          <geom type="box" pos=".14 .50 .20" size=".07 .04 .10"/>
        </worldbody></mujoco>""")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    scan = PlanarLidar(model, tmp_path)
    try:
        scan.update(model, data)
        pose = np.zeros(3)
        hit, distance = scan.blocking_return(pose, np.array([0., .2]))
        assert hit[1] == pytest.approx(.46)
        assert .46 <= distance < .48
        assert scan.blocking_return(pose, np.array([0., -.2])) is None
        assert scan.blocking_return(pose, np.array([.2, 0.])) is None
    finally:
        scan.close()
