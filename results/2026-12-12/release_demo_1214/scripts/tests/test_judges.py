"""판정 도구의 가짜 입력 시험(ROS · fleet_core 없이). python3 -m unittest discover -s <이 폴더> -v"""
import csv
import json
import math
import subprocess
import sys
import tempfile
import unittest
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPTS = HERE.parent
sys.path.insert(0, str(SCRIPTS))
import cleaner_judge  # noqa: E402
import r0_params_check  # noqa: E402
import r2_judge  # noqa: E402
import rel_gz_judge  # noqa: E402
import rel_judge  # noqa: E402

# 가짜 기하: 0.10 m 정사각형 몸, 3 x 2 m 경기장, 진열대 하나
GEOM = {"footprint": [[0.05, 0.05], [-0.05, 0.05], [-0.05, -0.05], [0.05, -0.05]],
        "bounds": [0.0, 0.0, 3.0, 2.0], "shelves": [[1.0, 1.0, 1.5, 1.2]]}
EDGE_OK = "lap 1: 4/4 edge legs, skipped []"


def ev(t, code, detail):
    return json.dumps({"t": t, "out": "EventOut", "level": "INFO", "code": code, "detail": detail, "robot": "pode3"})


def make_run(root: Path, edge=EDGE_OK, laps="1 laps done, stays at P-1", truth=None, rtf=1.0, domain=88):
    run = root / "run1"
    run.mkdir(parents=True)
    lines = [json.dumps({"t": 0.0, "in": "start"}), ev(10.0, "CLEAN_LAP_START", "lap 1, 14 lines (0 gaps)")]
    if edge is not None:
        lines.append(ev(400.0, "CLEAN_EDGE_DONE", edge))
    lines.append(ev(450.0, "CLEAN_LAP_DONE", "lap 1: 14/14 lines, skipped []"))
    if laps is not None:
        lines.append(ev(460.0, "CLEAN_LAPS_END", laps))
    (run / "fleet_record.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (run / "run_meta.txt").write_text(f"[run1] start x build=b domain={domain} partition=p\n"
                                      "[run1] launch exit -2 after 520s now\n", encoding="utf-8")
    if truth is None:  # 경기장 가운데 줄을 따라 가는 20 표본, 벽 · 진열대와 떨어짐
        truth = [(0.5 + 0.05 * i, 0.5, 0.0) for i in range(20)]
    with (run / "truth.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_rec", "stamp", "x", "y", "yaw"])
        for i, (x, y, yaw) in enumerate(truth):
            w.writerow([100.0 + i, 100.0 + i * rtf, x, y, yaw])
    return run


class CleanerJudge(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())

    def judge(self, run):
        return cleaner_judge.judge(run, GEOM)

    def test_pass(self):
        r = self.judge(make_run(self.tmp))
        self.assertEqual(r["verdict"], "PASS", r)
        c = r["record"]["contact"]
        self.assertAlmostEqual(c["min_gap_outer_wall_m"], 0.45, places=3)   # y 0.5 - 0.05
        self.assertGreater(c["min_gap_shelf_m"], 0.2)
        self.assertEqual(r["record"]["laps_end_after_s"], 460.0)
        self.assertEqual(r["record"]["wall_s"], 520)
        self.assertAlmostEqual(r["record"]["rtf"], 1.0)

    def test_three_of_four_edge_legs_fails(self):
        r = self.judge(make_run(self.tmp, edge="lap 1: 3/4 edge legs, skipped [2]"))
        self.assertEqual(r["verdict"], "FAIL")
        self.assertIs(r["items"]["edge_4_of_4"], False)
        self.assertIs(r["items"]["laps_end"], True)

    def test_no_edge_done_fails(self):
        r = self.judge(make_run(self.tmp, edge=None))
        self.assertIs(r["items"]["edge_4_of_4"], False)

    def test_missing_laps_end_fails(self):
        r = self.judge(make_run(self.tmp, laps=None))
        self.assertEqual(r["verdict"], "FAIL")
        self.assertIs(r["items"]["laps_end"], False)
        self.assertIs(r["items"]["edge_4_of_4"], True)

    def test_laps_end_with_other_count_fails(self):
        r = self.judge(make_run(self.tmp, laps="2 laps done, stays at P-1"))
        self.assertIs(r["items"]["laps_end"], False)

    def test_shelf_contact_fails(self):
        truth = [(0.5 + 0.05 * i, 0.5, 0.0) for i in range(19)] + [(1.25, 0.97, 0.3)]  # 몸 윗변이 진열대 아래 변(y 1.0)에 들어감
        r = self.judge(make_run(self.tmp, truth=truth))
        self.assertEqual(r["verdict"], "FAIL")
        self.assertIs(r["items"]["shelf_gap_over_0"], False)
        self.assertIs(r["items"]["wall_gap_over_0"], True)
        self.assertLessEqual(r["record"]["contact"]["min_gap_shelf_m"], 0.0)

    def test_wall_contact_fails(self):
        truth = [(0.5 + 0.05 * i, 0.5, 0.0) for i in range(19)] + [(2.97, 0.5, 0.0)]  # 동쪽 벽 x 3.0을 넘음
        r = self.judge(make_run(self.tmp, truth=truth))
        self.assertIs(r["items"]["wall_gap_over_0"], False)
        self.assertLess(r["record"]["contact"]["min_gap_outer_wall_m"], 0.0)

    def test_corner_inside_counts_as_contact(self):
        # 2 mm 진열대가 몸 안에 통째로 있어 둘레 점과 떨어져도 꼭짓점이 몸 안이면 접촉(틈 0)
        geom = {**GEOM, "shelves": [[0.999, 0.999, 1.001, 1.001]]}
        truth = [(0.5, 0.5, 0.0)] * 19 + [(1.0, 1.0, 0.0)]
        r = cleaner_judge.judge(make_run(self.tmp, truth=truth), geom)
        self.assertLessEqual(r["record"]["contact"]["min_gap_shelf_m"], 0.0)
        self.assertIs(r["items"]["shelf_gap_over_0"], False)

    def test_no_truth_is_undetermined(self):
        run = make_run(self.tmp)
        (run / "truth.csv").unlink()
        r = self.judge(run)
        self.assertEqual(r["verdict"], "UNDETERMINED")
        self.assertIsNone(r["items"]["wall_gap_over_0"])

    def test_check_flags_low_rtf_and_missing_record(self):
        run = make_run(self.tmp, rtf=0.8)
        self.assertTrue(any("real-time factor" in w for w in cleaner_judge.invalid(run)))
        (run / "fleet_record.jsonl").unlink()
        self.assertIn("no fleet_record.jsonl", cleaner_judge.invalid(run))

    def test_check_ok_and_memstop(self):
        run = make_run(self.tmp)
        self.assertEqual(cleaner_judge.invalid(run), [])
        with (run / "run_meta.txt").open("a", encoding="utf-8") as f:
            f.write("[run1] MEMSTOP by the guard watcher\n")
        self.assertIn("MEMSTOP", cleaner_judge.invalid(run))

    def test_cli_exit_codes(self):
        run = make_run(self.tmp, edge="lap 1: 3/4 edge legs, skipped [2]")
        g = self.tmp / "geom.json"
        g.write_text(json.dumps(GEOM), encoding="utf-8")
        p = subprocess.run([sys.executable, str(SCRIPTS / "cleaner_judge.py"), str(run), "--geom", str(g),
                            "--json", str(run / "cleaner.json")], capture_output=True, text=True)
        self.assertEqual(p.returncode, 4, p.stdout + p.stderr)
        p = subprocess.run([sys.executable, str(SCRIPTS / "cleaner_judge.py"), "--check", str(run)],
                           capture_output=True, text=True)
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)


class GzJudge(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())

    def clean_run(self, edge=EDGE_OK):
        run = make_run(self.tmp / edge.split(":")[1].strip().replace("/", "of").replace(" ", "_"), edge=edge)
        (run / "DONE").write_text("x", encoding="utf-8")
        (run / "cleaner.json").write_text(json.dumps(cleaner_judge.judge(run, GEOM)), encoding="utf-8")
        return run

    def test_clean_run_reasons(self):
        ok = rel_gz_judge.run_clean(self.clean_run(), "88")
        self.assertEqual((ok["reasons"], ok["undetermined"]), ([], None))
        bad = rel_gz_judge.run_clean(self.clean_run("lap 1: 3/4 edge legs, skipped [2]"), "88")
        self.assertEqual(bad["reasons"], ["clean:edge_4_of_4"])

    def test_clean_wrong_domain_undetermined(self):
        self.assertIn("domain=87", rel_gz_judge.run_clean(self.clean_run(), "87")["undetermined"])

    def test_scene_rules(self):
        ok = {"reasons": [], "undetermined": None}
        edge = {"reasons": ["clean:edge_4_of_4"], "undetermined": None}
        laps = {"reasons": ["clean:laps_end"], "undetermined": None}
        und = {"reasons": [], "undetermined": "no DONE"}
        self.assertEqual(rel_gz_judge.scene([ok])["decision"], "PASS")
        self.assertEqual(rel_gz_judge.scene([ok, ok])["decision"], "PASS")
        self.assertEqual(rel_gz_judge.scene([edge, edge])["decision"], "FAIL")
        self.assertEqual(rel_gz_judge.scene([edge, ok])["decision"], "INTERMITTENT")
        self.assertEqual(rel_gz_judge.scene([ok, edge])["decision"], "INTERMITTENT")
        self.assertEqual(rel_gz_judge.scene([edge, laps])["decision"], "INTERMITTENT")
        self.assertEqual(rel_gz_judge.scene([und])["decision"], "UNDETERMINED")
        self.assertEqual(rel_gz_judge.scene([edge])["decision"], "UNDETERMINED")
        self.assertEqual(rel_gz_judge.scene([edge, {**edge, "undetermined": "x"}])["decision"], "FAIL")

    def dock(self, run, d3=True):
        (run / "dock.json").write_text(json.dumps({"verdict": "PASS" if d3 else "FAIL", "items": {
            "D1 every WORK/OUTBOUND dock comes from its front spot": True, "D2 no dock failure": True,
            "D3 DOCKED at WORK >= 8 and at OUTBOUND >= 8": d3}, "record": {}}), encoding="utf-8")

    def test_g4_time_is_record_only(self):
        run = self.tmp / "g4run1"
        run.mkdir()
        (run / "DONE").write_text("x")
        (run / "env.txt").write_text("ROS_DOMAIN_ID=86\n")
        items = {f"{i} item": True for i in range(1, 7)}
        (run / "verdict.json").write_text(json.dumps({"verdict": "PASS", "items": items,
                                                      "record": {"orders": {"duration_s": 320.2}}}))
        self.dock(run)
        r = rel_gz_judge.run_g4(run, "86")
        self.assertEqual((r["reasons"], r["undetermined"]), ([], None))
        self.assertEqual(r["record"]["duration_s"], 320.2)
        self.dock(run, d3=False)
        self.assertEqual(rel_gz_judge.run_g4(run, "86")["reasons"], ["dock:D3"])

    def test_h4_time_items_are_record_only(self):
        run = self.tmp / "1_on"
        run.mkdir()
        (run / "DONE").write_text("x")
        (run / "run_meta.txt").write_text("[1_on] start x full build=b domain=87 partition=p\n")
        items = {k: True for k in rel_gz_judge.H4_ITEMS}
        items["cleaner_o_in_sum_le_274.5"] = False
        rows = [{"scene": "h4", "run": "1_on", "cleaner_o_in_s": 300.0, "orders_shipped": 8},
                {"scene": "h4", "summary": True, "verdict": "fail", "items": items, "runs": 1}]
        (run / "judge_one.jsonl").write_text("\n".join(json.dumps(x) for x in rows) + "\n")
        self.dock(run)
        r = rel_gz_judge.run_h4(run, "87")
        self.assertEqual((r["reasons"], r["undetermined"]), ([], None))
        self.assertEqual(r["record"]["cleaner_o_in_s"], 300.0)
        items["pode_fsm_deaths_0"] = False
        rows[1]["items"] = items
        (run / "judge_one.jsonl").write_text("\n".join(json.dumps(x) for x in rows) + "\n")
        self.assertEqual(rel_gz_judge.run_h4(run, "87")["reasons"], ["h4:pode_fsm_deaths_0"])
        del items["whole_run_touch_0"]
        (run / "judge_one.jsonl").write_text("\n".join(json.dumps(x) for x in rows) + "\n")
        self.assertIsNotNone(rel_gz_judge.run_h4(run, "87")["undetermined"])

    def test_final_worst(self):
        r = self.tmp / "R"
        r.mkdir()
        (r / "r5_scene.json").write_text(json.dumps({"decision": "PASS"}))
        (r / "r6_scene.json").write_text(json.dumps({"decision": "INTERMITTENT"}))
        self.assertEqual(rel_gz_judge.final(r)["verdict"], "UNDETERMINED")  # r7 없음
        (r / "r7_scene.json").write_text(json.dumps({"decision": "PASS"}))
        self.assertEqual(rel_gz_judge.final(r)["verdict"], "INTERMITTENT")
        (r / "r7_scene.json").write_text(json.dumps({"decision": "FAIL"}))
        self.assertEqual(rel_gz_judge.final(r)["verdict"], "FAIL")


def xml(cases):
    body = "".join(f'<testcase classname="{c}" name="{n}">{"<failure/>" if f else ""}</testcase>' for c, n, f in cases)
    return f"<testsuites><testsuite>{body}</testsuite></testsuites>"


class R2Judge(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.out, self.src, self.rerun = self.tmp / "out", self.tmp / "src", self.tmp / "rerun"
        for d in (self.out, self.src / "sim/fake_robots/test", self.rerun):
            d.mkdir(parents=True)
        (self.src / "sim/fake_robots/test/test_world_x.py").write_text("")
        psy = "E   ModuleNotFoundError: No module named 'psycopg'\n"
        for label in ("service_bridge", "log_ingest", "design_db", "design_logdb"):
            (self.out / f"{label}.log").write_text(psy)
        (self.out / "log_recorder.log").write_text(psy)
        (self.out / "log_recorder.xml").write_text(xml([("", "test.test_node", 1), ("", "test.test_writer", 1),
                                                        ("", "test.test_writer_db", 1)]))
        (self.out / "fake_robots.xml").write_text(xml([("test.test_world_x.TestA", "test_b[1]", 1),
                                                       ("test.test_world_x.TestA", "test_c", 0)]))
        (self.out / "fake_robots.log").write_text("1 failed, 1 passed\n")
        (self.out / "summary.txt").write_text(
            "build rc=0 packages=25 failed_pkgs=0 Summary: 25 packages finished\n"
            "service_bridge rc=4 \nlog_ingest rc=4 \nlog_recorder rc=2 3 errors\ndesign_db rc=4 \ndesign_logdb rc=4 \n"
            "fake_robots rc=1 1 failed, 1 passed\ndone\n")

    def plan(self):
        p = self.tmp / "plan.tsv"
        rows = r2_judge.plan(self.out, self.src)
        p.write_text("\n".join(rows) + "\n")
        return rows, p

    def test_plan_only_unknown_failure(self):
        rows, _ = self.plan()
        self.assertEqual(len(rows), 1)
        n, label, tgt, key = rows[0].split("\t")
        self.assertEqual((n, label, tgt), ("1", "fake_robots", "test/test_world_x.py::TestA::test_b[1]"))

    def test_rerun_pass_is_intermittent_pass(self):
        _, p = self.plan()
        (self.rerun / "release__fake_robots__1.xml").write_text(xml([("test.test_world_x.TestA", "test_b[1]", 0)]))
        r = r2_judge.judge(self.out, self.src, self.rerun, p)
        self.assertEqual(r["verdict"], "PASS", r)
        self.assertEqual(len(r["known_failures"]), 7)
        self.assertEqual(len(r["intermittent"]), 1)

    def test_rerun_fail_fails(self):
        _, p = self.plan()
        (self.rerun / "release__fake_robots__1.xml").write_text(xml([("test.test_world_x.TestA", "test_b[1]", 1)]))
        self.assertEqual(r2_judge.judge(self.out, self.src, self.rerun, p)["verdict"], "FAIL")

    def test_missing_rerun_undetermined(self):
        _, p = self.plan()
        self.assertEqual(r2_judge.judge(self.out, self.src, self.rerun, p)["verdict"], "UNDETERMINED")

    def test_known_without_psycopg_line_is_not_known(self):
        (self.out / "design_db.log").write_text("some other error\n")
        rows, _ = self.plan()
        self.assertEqual([r.split("\t")[1:3] for r in rows],
                         [["design_db", "tests"], ["fake_robots", "test/test_world_x.py::TestA::test_b[1]"]])

    def test_real_failure_in_a_psycopg_suite_is_not_excused(self):
        (self.out / "log_recorder.xml").write_text(xml([("", "test.test_node", 1), ("", "test.test_writer", 1),
                                                        ("", "test.test_writer_db", 1),
                                                        ("test.test_parse", "test_x", 1)]))
        rows, _ = self.plan()
        self.assertIn(["log_recorder", "test.test_parse"], [json.loads(r.split("\t")[3])[:2] for r in rows])

    def test_absent_suite_is_undetermined(self):
        with (self.out / "summary.txt").open("a") as f:
            f.write("fleet_core absent\n")
        _, p = self.plan()
        (self.rerun / "release__fake_robots__1.xml").write_text(xml([("test.test_world_x.TestA", "test_b[1]", 0)]))
        r = r2_judge.judge(self.out, self.src, self.rerun, p)
        self.assertEqual(r["verdict"], "UNDETERMINED", r)

    def test_absent_gtest_package_is_undetermined(self):
        # full_tests_rel.sh가 없는 C++ 패키지를 'gtest_<pkg> absent'로 적는다
        with (self.out / "summary.txt").open("a") as f:
            f.write("gtest_pode_follow_wall absent\n")
        _, p = self.plan()
        (self.rerun / "release__fake_robots__1.xml").write_text(xml([("test.test_world_x.TestA", "test_b[1]", 0)]))
        r = r2_judge.judge(self.out, self.src, self.rerun, p)
        self.assertEqual(r["verdict"], "UNDETERMINED", r)

    def test_unfinished_run_undetermined(self):
        (self.out / "summary.txt").write_text("build rc=0 packages=25 failed_pkgs=0\n")
        _, p = self.plan()
        self.assertEqual(r2_judge.judge(self.out, self.src, self.rerun, p)["verdict"], "UNDETERMINED")


@dataclass
class P:
    dock_front: bool = True
    clean_edge_every: int = 0
    clean_edge_corner_radius_m: float = 0.0
    clean_max_laps: int = 0
    dock_exit_replan: bool = False
    clean_avoid: bool = False
    other: int = 5


def fake_load(path):
    vals = {}
    for ln in Path(path).read_text().splitlines():
        k, v = ln.split(":", 1)
        v = v.split("#")[0].strip()
        vals[k] = v == "true" if v in ("true", "false") else float(v) if "." in v else int(v)
    return P(**vals)


class R0Params(unittest.TestCase):
    # 원본(release fleet_params.yaml 모양): 가장자리 0 · 원호 0 · clean_avoid 끔이 기본
    SRC = ("dock_front: true  # a\nclean_edge_every: 0  # b\nclean_edge_corner_radius_m: 0  # c\n"
           "clean_max_laps: 0  # d\ndock_exit_replan: false  # e\nclean_avoid: false  # f\nother: 5\n")
    # 월요일 프로필(사용자 12-13 23:45): clean_avoid 켬, 가장자리 바퀴 0 · 원호 0(원본 그대로)
    DEMO = ("dock_front: false  # a\nclean_edge_every: 0  # b\nclean_edge_corner_radius_m: 0  # c\n"
            "clean_max_laps: 1  # d\ndock_exit_replan: true  # e\nclean_avoid: true  # f\nother: 5\n")

    def run_check(self, copy_text):
        d = Path(tempfile.mkdtemp())
        (d / "a.yaml").write_text(self.SRC)
        (d / "b.yaml").write_text(copy_text)
        return r0_params_check.check(d / "a.yaml", d / "b.yaml", fake_load)

    def test_demo_copy_passes(self):
        r = self.run_check(self.DEMO)
        self.assertEqual(r["verdict"], "PASS", r)

    def test_dock_exit_left_off_fails(self):
        r = self.run_check(self.DEMO.replace("dock_exit_replan: true", "dock_exit_replan: false"))
        self.assertEqual(r["verdict"], "FAIL")

    def test_clean_avoid_left_off_fails(self):
        r = self.run_check(self.DEMO.replace("clean_avoid: true", "clean_avoid: false"))
        self.assertEqual(r["verdict"], "FAIL")

    def test_other_key_changed_fails(self):
        r = self.run_check(self.DEMO.replace("other: 5", "other: 6"))
        self.assertEqual(r["verdict"], "FAIL")
        self.assertIs(r["items"]["only the demo keys differ"], False)

    def test_each_wrong_value_alone_fails(self):
        # 키마다 하나씩만 틀린 사본: 어느 한 값 검사가 빠져도 이 시험이 잡는다
        for old, new in (("clean_edge_every: 0", "clean_edge_every: 1"),
                         ("clean_edge_corner_radius_m: 0  #", "clean_edge_corner_radius_m: 0.12  #"),
                         ("dock_front: false", "dock_front: true"),
                         ("clean_max_laps: 1", "clean_max_laps: 2"),
                         ("dock_exit_replan: true", "dock_exit_replan: false"),
                         ("clean_avoid: true", "clean_avoid: false")):
            with self.subTest(new=new):
                self.assertIn(old, self.DEMO)
                r = self.run_check(self.DEMO.replace(old, new))
                self.assertEqual(r["verdict"], "FAIL", r)
                self.assertIs(r["items"]["values are the demo values"], False)

    def test_a_source_already_at_the_demo_value_fails(self):
        # 원본이 이미 월요일 값이면 프로필이 그 키를 바꾸지 않은 것(MUST_CHANGE): 사본은 같아도 불합격
        for old, new in (("dock_front: true", "dock_front: false"),
                         ("dock_exit_replan: false", "dock_exit_replan: true"),
                         ("clean_avoid: false", "clean_avoid: true")):
            with self.subTest(source=new):
                d = Path(tempfile.mkdtemp())
                (d / "a.yaml").write_text(self.SRC.replace(old, new))
                (d / "b.yaml").write_text(self.DEMO)
                r = r0_params_check.check(d / "a.yaml", d / "b.yaml", fake_load)
                self.assertEqual(r["verdict"], "FAIL", r)
                self.assertIs(r["items"]["dock_front, dock_exit_replan, clean_avoid actually change"], False)


class RelJudge(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())

    def test_r3(self):
        src, scen = self.tmp / "src", self.tmp / "scen"
        (src / "sim/fake_robots/scenarios").mkdir(parents=True)
        for n in ("basic_orders", "arm_fault", "real_two_orders"):
            (src / f"sim/fake_robots/scenarios/{n}.yaml").write_text("")
        for n, v in (("basic_orders", "scenario PASS: shipped 6"), ("arm_fault", "scenario FAIL: x")):
            (scen / "runs" / n).mkdir(parents=True)
            (scen / "runs" / n / "verdict.txt").write_text(f"{n}: {v}\n")
        r = rel_judge.r3(scen, src)
        self.assertEqual((r["verdict"], r["scenarios"], r["failed"]), ("FAIL", 2, ["arm_fault"]))

    def test_final_table(self):
        b, r = self.tmp / "b", self.tmp / "R"
        b.mkdir()
        r.mkdir()
        items = {k: {"verdict": "PASS"} for k in ("R0", "R1", "R2", "R3", "R4")}
        (b / "headless_verdict.json").write_text(json.dumps({"verdict": "PASS", "items": items, "commit": "abc"}))
        gz = {"items": {k: {"decision": "PASS", "run_results": []} for k in ("r5", "r6", "r7")}}
        (r / "rel_gz_verdict.json").write_text(json.dumps(gz))
        (r / "rel_commit.txt").write_text("other\n")
        self.assertEqual(rel_judge.final(b, r, self.tmp / "o")["verdict"], "UNDETERMINED")  # 다른 커밋
        (r / "rel_commit.txt").write_text("abc\n")
        self.assertEqual(rel_judge.final(b, r, self.tmp / "o")["verdict"], "PASS")
        gz["items"]["r7"]["decision"] = "INTERMITTENT"
        (r / "rel_gz_verdict.json").write_text(json.dumps(gz))
        res = rel_judge.final(b, r, self.tmp / "o")
        self.assertEqual(res["verdict"], "INTERMITTENT")
        self.assertIn("| R7 | Gazebo 청소 칸 | 간헐(합격 아님) |", (self.tmp / "o/release_verdict.md").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
