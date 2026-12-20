# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Tests of the scan replay: a run's scans as the flight saved them."""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
import scan_replay  # noqa: E402


def test_scans_past_a_hundred_keep_their_own_pose_and_label(tmp_path):
    """Named scan00 to scan109: sorted as text, scan100 comes before scan11."""
    run = tmp_path / 'tree_corner'
    (run / 'mission').mkdir(parents=True)
    (run / 'truth.json').write_text(json.dumps({'buildings': []}))
    count = 110
    # As HouseTask._after_survey saves them; scan k holds one point, (k, k, k).
    np.savez_compressed(run / 'mission' / 'scans.npz',
                        **{f'scan{k:02d}': np.full((1, 3), k, np.float32) for k in range(count)},
                        poses=np.array([[float(k)] * 6 for k in range(count)]),
                        labels=np.array([f'station {k}' for k in range(count)]))
    clouds, poses, labels, _, scenario = scan_replay.load_run(str(run))
    assert scenario == 'tree_corner' and len(clouds) == count
    assert [c[0, 0] for c in clouds] == [p[0] for p in poses] == list(range(count))
    assert labels == [f'station {k}' for k in range(count)]
