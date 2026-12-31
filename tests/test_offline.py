"""Needs no ROS and no LiDAR: python3 -m pytest -q tests"""
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent.parent
sys.path.insert(0, str(HERE))
import imu_node  # noqa: E402
import map_fusion_v3 as fusion  # noqa: E402


def test_imu_maths():
    imu_node.self_test()


def test_fusion_maths():
    fusion.self_test()


def grid(x, shape=(40, 40)):
    return fusion.Grid(np.zeros(shape, np.int8), 0.05, fusion.Pose2D(x, 0, 0))


def test_remembers_when_slam_nudges_its_origin():
    memory = fusion.GhostMemory()
    memory.align(grid(0), "map", fusion.Pose2D())
    memory.cleared[20, 20] = True
    for i in range(1, 51):                      # 50 nudges of 3 mm = 3 cells to the left
        memory.align(grid(-0.003 * i), "map", fusion.Pose2D())
        assert memory.cleared.sum() == 1
    assert memory.cleared[20, 23]


def test_still_forgets_when_the_map_moves_a_lot():
    memory = fusion.GhostMemory()
    memory.align(grid(0), "map", fusion.Pose2D())
    memory.cleared[20, 20] = True
    memory.align(grid(0), "map", fusion.Pose2D(0.3, 0, 0))
    assert not memory.cleared.any()


def test_nothing_there_never_erases():
    text = (HERE / "costmap_params.yaml").read_text()
    assert re.search(r"^\s*inf_is_valid: false", text, re.M)


def test_scripts_are_whole_and_their_files_exist():
    for script in HERE.glob("*.sh"):
        text = script.read_text()
        assert text.startswith("#!"), script.name
        assert subprocess.run(["bash", "-n", script]).returncode == 0
        for name in re.findall(r"\$(?:DIR|HERE)/([\w.]+\.(?:py|sh|yaml|rviz))", text):
            assert (HERE / name).exists(), f"{script.name} needs {name}"
