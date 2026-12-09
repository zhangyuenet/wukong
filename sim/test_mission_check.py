# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for the offline mission check's options (sim/mission_check.py).

    python3 -m pytest sim/test_mission_check.py      # with the workspace sourced
"""

import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))

# Import mission_check with the given arguments, then print the depth range the
# perception modules loaded. 用给定参数导入 mission_check，打印感知模块实际读到的量程。
PROBE = ('import sys; sys.argv = ["mission_check.py"] + sys.argv[1:]; '
         f'sys.path.insert(0, {HERE!r}); import mission_check; '
         'from wukong_perception.geometry import DEPTH_RANGE; print(DEPTH_RANGE)')


def _loaded_range(*args):
    env = {k: v for k, v in os.environ.items() if k != 'WUKONG_DEPTH_RANGE'}
    out = subprocess.run([sys.executable, '-c', PROBE, *args, 'basic'], env=env,
                         capture_output=True, text=True, check=True)
    return float(out.stdout.split()[-1])


@pytest.mark.parametrize('args, expected', [
    ((), 10.0),                              # the default since 2026-11-30
    (('--depth-range', '18.5'), 18.5),
    (('--depth-range=18.5',), 18.5),         # used to run at the default
])
def test_the_depth_range_given_is_the_one_the_perception_modules_load(args, expected):
    assert _loaded_range(*args) == expected


def test_in_the_open_column_only_a_branch_reaching_into_it_counts():
    sys.path.insert(0, HERE)
    import mission_check
    import raycast
    # A branch 2.55 m north of the takeoff point, 6 m up. 起飞点以北 2.55 米、6 米高的枝条。
    box = raycast.boxes_from([[0.0, 2.8, 6.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5]])
    branch = [('tree', box, (2.8, 0.0, 0.25, 6.25))]
    up = ((0.0, 0.0, 2.0), (0.0, 0.0, 8.0))
    assert mission_check._near_tree(*up, branch) is not None
    assert mission_check._near_tree(*up, branch, (2.5, 1.0)) is None
    assert mission_check._near_tree(*up, branch, (3.0, 1.0)) is not None
    # The body wholly inside up to 1.5 m from the axis; beyond, the tree margin.
    # 机体整个在通道内只到离轴 1.5 米；再往外用树木余量。
    near = ((1.4, 0.0, 6.0), (1.4, 0.0, 6.0))                      # 1.15 m from the branch
    assert mission_check._near_tree(*near, branch, (2.5, 1.0)) is None
    out = ((1.6, 0.0, 6.0), (1.6, 0.0, 6.0))
    assert mission_check._near_tree(*out, branch, (2.5, 1.0)) is not None
    # A branch inside the column keeps the tree margin, from anywhere (Codex, PR 27).
    # 通道内的枝条在任何位置都保留树木余量。
    inside = raycast.boxes_from([[0.0, 1.7, 6.0, 0.0, 0.0, 0.0, 0.2, 0.2, 0.2]])
    near = mission_check._near_tree((-1.0, 0.0, 6.0), (-1.0, 0.0, 6.0),
                                    [('tree', inside, (1.7, 0.0, 0.1, 6.1))], (2.5, 1.0))
    assert near is not None and near[2] == '2.6 m from a branch'
