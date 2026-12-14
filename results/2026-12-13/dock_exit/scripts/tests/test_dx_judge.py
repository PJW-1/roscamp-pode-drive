"""dx_judge.py 시험: 판 폴더를 손으로 만들어 판정을 본다(Gazebo 없이)."""
from __future__ import annotations

import csv
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import dx_judge  # noqa: E402

W = (1.83, 0.42)        # 도킹 끝에서 보고하는 자리(실제 판 값 근처). 궤적 첫 점(9.5 s)만 실패(10.0 s) 앞
NORTH = (1.85, 0.66)    # W -> W_X 가운데
W_X = (1.80, 0.84)
O_X = (0.72, 0.88)
M_E = (1.65, 0.55)
PARK = (0.40, 0.09)
FAIL = ("10.0", "WARN", "pode2", "DOCK_EXIT_PLAN_FAIL", "W->M_E shut for it until it leaves W or 300 s pass")
GRANT = ("10.0", "INFO", "pode2", "ZONE_GRANTED", "WORK_DOCK+HALL+J_E+EXPRESS to O_X")
REOPEN = ("12.0", "INFO", "pode2", "DOCK_EXIT_REOPENED", "W->M_E left W")


def track(*points, start=9.5, step=1.0, robot="pode2", end_state="IDLE", end_t=300.0):
    rows = [(f"{start + k * step:.1f}", robot, x, y, "MOVING") for k, (x, y) in enumerate(points)]
    rows.append((f"{end_t:.1f}", robot, PARK[0], PARK[1], end_state))
    return rows


class DxJudge(unittest.TestCase):
    def make(self, events, robots, fleet=None):
        d = Path(tempfile.mkdtemp())
        with (d / "events.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["time_s", "level", "source", "code", "detail"])
            w.writerows(events)
        if robots is not None:
            with (d / "robots.csv").open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["time_s", "robot", "x", "y", "state"])
                w.writerows(robots)
        fleet = fleet if fleet is not None else [("300.0", r, "IDLE", "WAIT", "", "NONE") for r in ("pode1", "pode2", "pode3")]
        with (d / "fleet_robots.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["time_s", "robot", "fsm_state", "task_type", "order_id", "fault"])
            w.writerows(fleet)
        return dx_judge.judge(d)

    def idle_pode1(self):
        return [("300.0", "pode1", 0.14, 0.10, "IDLE"), ("300.0", "pode3", 0.60, 0.19, "IDLE")]

    def test_fixed_exit_passes(self):
        r = self.make([FAIL, GRANT, REOPEN], track(W, NORTH, W_X, O_X) + self.idle_pode1())
        self.assertEqual(r["reasons"], [], r)
        self.assertIsNone(r["undetermined"])

    def test_not_triggered_and_idle_passes(self):
        r = self.make([], track(W, PARK) + self.idle_pode1())
        self.assertEqual(r["reasons"], [], r)
        self.assertTrue(r["record"]["not_triggered"])

    def test_reopened_before_the_fixed_exit_grant_fails(self):
        early = ("9.5",) + REOPEN[1:]
        r = self.make([FAIL, early, GRANT], track(W, NORTH, W_X, O_X) + self.idle_pode1())
        self.assertTrue(any("reopened_before_fixed_exit_grant" in x for x in r["reasons"]), r)

    def test_leaving_by_the_planner_exit_fails(self):
        r = self.make([FAIL, GRANT, REOPEN], track(W, M_E, (1.40, 0.60)) + self.idle_pode1())
        self.assertTrue(any("did_not_take_fixed_exit" in x for x in r["reasons"]), r)

    def test_reaching_m_e_before_w_x_fails(self):
        r = self.make([FAIL, GRANT, REOPEN], track(W, M_E, NORTH, W_X, O_X) + self.idle_pode1())
        self.assertTrue(any("did_not_take_fixed_exit" in x for x in r["reasons"]), r)

    def test_robot_not_idle_at_the_end_fails(self):
        r = self.make([], track(W, end_state="MOVING") + self.idle_pode1())
        self.assertTrue(any("end_not_idle:pode2" in x for x in r["reasons"]), r)

    def test_fleet_fault_at_the_end_fails(self):
        fleet = [("300.0", "pode1", "IDLE", "WAIT", "", "NONE"), ("300.0", "pode2", "IDLE", "WAIT", "", "ISOLATED"),
                 ("300.0", "pode3", "IDLE", "WAIT", "", "NONE")]
        r = self.make([], track(W) + self.idle_pode1(), fleet)
        self.assertTrue(any("end_not_idle:pode2" in x for x in r["reasons"]), r)

    def test_robot_missing_from_robots_csv_fails(self):
        r = self.make([], track(W) + [("300.0", "pode1", 0.14, 0.10, "IDLE")])
        self.assertTrue(any("end_not_idle:pode3" in x for x in r["reasons"]), r)

    def test_stale_last_row_fails(self):
        r = self.make([], track(W, end_t=120.0) + self.idle_pode1())
        self.assertTrue(any("end_stale:pode2" in x for x in r["reasons"]), r)

    def test_touching_w_x_then_turning_to_m_e_fails(self):
        edge = (1.81, 0.70)  # W_X 0.15 m 원의 남쪽 끝
        r = self.make([FAIL, GRANT, REOPEN], track(W, NORTH, edge, M_E, (1.40, 0.60)) + self.idle_pode1())
        self.assertTrue(any("did_not_take_fixed_exit" in x for x in r["reasons"]), r)

    def test_one_exit_does_not_answer_two_fails(self):
        fail2 = ("20.0",) + FAIL[1:]
        grant, reopen = ("21.0",) + GRANT[1:], ("23.0",) + REOPEN[1:]
        r = self.make([FAIL, fail2, grant, reopen], track(W, W, W, W, W, W, W, W, W, W, W, W, NORTH, W_X, O_X)
                      + self.idle_pode1())
        self.assertTrue(any(x.startswith("dx:1:") for x in r["reasons"]), r)
        self.assertFalse(any(x.startswith("dx:2:") for x in r["reasons"]), r)

    def test_no_robots_csv_is_undetermined(self):
        r = self.make([], None)
        self.assertIsNotNone(r["undetermined"])


if __name__ == "__main__":
    unittest.main()
