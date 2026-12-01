#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Make a recorded flight's decisions again, with the code as it is now.

    python3 sim/decision_replay.py log/eval_m2/<time>/row_middle          # every decision
    python3 sim/decision_replay.py log/eval_m2/<time>/row_middle -v       # and the task's log
    python3 sim/decision_replay.py <run> --until 23 -v                    # stop after the 23rd

A run records its decisions' inputs in mission/decisions.json and
mission/depth_record.npz (run_task does it in flight; mission_check.py with
--record DIR). Each decision is listed with "same" when its note is the one
recorded, or both notes when not. With the code the run was made with, every
decision is the same; after a change, the first one that is not shows where
it acts. Exit status 0 if all are the same.
运行时把每次决策的输入记录在 mission/decisions.json 和 mission/depth_record.npz 中。
逐条列出每次决策：说明与记录相同时写 same，不同时列出两者。用记录时的代码重放，
每条都相同；改了代码之后，第一条不同的就是改动起作用的地方。全部相同时退出码为 0。
"""

import argparse
import json
import os
import sys
import tempfile
from typing import List, Optional

DECISIONS = 'decisions.json'      # as wukong_mission.replay names it


def depth_range_setting(run: str) -> str:
    """
    Return the depth range a run was recorded with, as WUKONG_DEPTH_RANGE text.

    Read without the perception modules, which take the range as they load;
    written so that it reads back the same float (repr; :g kept 6 digits, and
    the record allows no difference). 不经过感知模块读取（它们在加载时读取量程）；
    写成能读回同一个浮点数的形式（repr；:g 只保留 6 位，而记录不允许任何差别）。
    """
    mission = run if os.path.isfile(os.path.join(run, DECISIONS)) else os.path.join(run,
                                                                                    'mission')
    with open(os.path.join(mission, DECISIONS), encoding='utf-8') as f:
        return repr(float(json.load(f)['depth_range']))


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('run', help='a run directory (with mission/decisions.json) or the mission '
                                'directory itself')
    ap.add_argument('--until', type=int, help='stop after this decision (counted from 1)')
    ap.add_argument('-v', '--verbose', action='store_true', help="print the task's log too")
    args = ap.parse_args(argv)
    # Depth is converted with the range the run had: set it before the
    # perception modules load. 用运行时的深度量程转换：在加载感知模块之前设置。
    os.environ['WUKONG_DEPTH_RANGE'] = depth_range_setting(args.run)
    from wukong_mission.replay import replay
    log = print if args.verbose else (lambda m: None)
    with tempfile.TemporaryDirectory(prefix='decision_replay_') as out:
        result = replay(args.run, out, args.until, log=lambda m: log(f'      {m}'))
    for name in result.unknown:
        print(f'recorded setting no longer in the code (left out): {name}')
    differ = 0
    for s in result.steps:
        if s.same:
            print(f'{s.number:4d} {s.label}: same')
            continue
        differ += 1
        print(f'{s.number:4d} {s.label}: DIFFERS'
              + ('' if s.same_frames else ' (took depth frames a different number of times)'))
        print(f'       recorded: {s.recorded}')
        print(f'       replayed: {s.replayed}')
    print(f'{len(result.steps)} decision(s), {differ} different')
    return 0 if differ == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
