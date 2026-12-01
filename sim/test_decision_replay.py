# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
A flight recorded offline makes every decision again the same (sim/decision_replay.py).

    python3 -m pytest sim/test_decision_replay.py      # with the workspace sourced, ~1 min
"""

import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))


def test_every_decision_of_a_recorded_flight_is_made_again_the_same(tmp_path):
    if not os.path.isfile(os.path.join(HERE, 'generated', 'basic', 'map.yaml')):
        pytest.skip('sim/generated/basic is missing: python3 sim/scenario.py '
                    'sim/scenarios/basic.yaml')
    # The flight's own output goes to TMPDIR: keep it in tmp_path.
    # 飞行自己的输出写到 TMPDIR：放在 tmp_path 里。
    env = {k: v for k, v in os.environ.items() if k != 'WUKONG_DEPTH_RANGE'}
    env['TMPDIR'] = str(tmp_path)
    flown = subprocess.run([sys.executable, os.path.join(HERE, 'mission_check.py'), 'basic',
                            '--record', str(tmp_path)], env=env, capture_output=True, text=True)
    assert flown.returncode == 0, flown.stdout[-2000:] + flown.stderr[-2000:]
    again = subprocess.run([sys.executable, os.path.join(HERE, 'decision_replay.py'),
                            str(tmp_path / 'basic')], env=env, capture_output=True, text=True)
    assert again.returncode == 0, again.stdout[-3000:] + again.stderr[-2000:]
    last = again.stdout.strip().splitlines()[-1]
    assert last.endswith('decision(s), 0 different') and not last.startswith('0 ')
