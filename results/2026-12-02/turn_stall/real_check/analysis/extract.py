#!/usr/bin/env python3
"""실물 확인 두 판을 회전 정체 재생 입력으로 뽑는다(../extract_replay_inputs.py의 판 목록만 바꿔 부른다).
  source /opt/ros/jazzy/setup.bash && source <fleet_interfaces가 있는 install>/setup.bash
  python3 analysis/extract.py      # replay/inputs/*.json.gz
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RC = HERE.parent
sys.path.insert(0, str(RC.parent))
import extract_replay_inputs as e  # noqa: E402

e.RUNS = [
    dict(date="2026-12-02", run="1202_ts_rpp", robot="pode2", bag=str(RC / "robot/pode2/1202_ts_rpp"),
         legs=("laps_sh", str(RC / "runs/legs_1202_ts_rpp.txt")),
         notes="회전 정체 고침(main b74b9911) 실물 확인 1. laps.sh가 navigate_to_pose로 직접 보냈다(pode_fsm은 주행을 맡지 않음). controller RPP."),
    dict(date="2026-12-02", run="1202_ts_order", robot="pode2", bag=str(RC / "robot/pode2/1202_ts_order"),
         legs=("fleet", str(RC / "runs/fleet_1202_ts_order.jsonl")),
         notes="회전 정체 고침(main b74b9911) 실물 확인 2. 주문 한 바퀴(DOCK_STUB=1, 관제 real_one_order_pode2). controller RPP."),
]
e.OUT = str(RC / "replay/inputs")
sys.argv = [sys.argv[0]]
e.main()
