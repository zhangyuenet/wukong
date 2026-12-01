# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The recorded house-type answers (sim/answers/*.json) still read as answers.

    python3 -m pytest sim/test_answers.py      # with the workspace sourced
"""

import glob
import os

import pytest
from wukong_mission.classify import RecordedClassifier

ANSWERS = sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                        'answers', '*.json')))


def test_there_are_recorded_answers():
    assert ANSWERS


@pytest.mark.parametrize('path', ANSWERS, ids=os.path.basename)
def test_a_recorded_answer_reads_as_an_answer(path):
    assert RecordedClassifier(path).answer.kind in ('detached', 'townhouse_row', 'not_a_house')
