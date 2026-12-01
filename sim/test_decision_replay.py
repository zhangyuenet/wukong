# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
A flight recorded offline makes every decision again the same (sim/decision_replay.py).

    python3 -m pytest sim/test_decision_replay.py      # with the workspace sourced, ~1 min
"""

import json
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


@pytest.mark.parametrize('recorded', [10.0, 18.5, 18.54321, 12.3456789012])
def test_the_depth_range_is_set_as_recorded_to_the_last_digit(tmp_path, recorded):
    # Codex's review of PR #1: ':g' kept six digits, and a record allows no
    # difference. Codex 审查发现 ':g' 只保留 6 位，而记录不允许任何差别。
    from decision_replay import depth_range_setting
    (tmp_path / 'mission').mkdir()
    (tmp_path / 'mission' / 'decisions.json').write_text(json.dumps({'depth_range': recorded}))
    assert float(depth_range_setting(str(tmp_path))) == recorded
    assert float(depth_range_setting(str(tmp_path / 'mission'))) == recorded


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
