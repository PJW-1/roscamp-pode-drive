#!/usr/bin/env python3
"""R2 전체 시험 판정(release 트리 하나, README 0절 R2).

    r2_judge.py plan  <out 폴더> <src>                 다시 돌 시험 목록(TSV: 번호 묶음 대상 시험키)을 stdout에
    r2_judge.py judge <out 폴더> <src> <rerun 폴더> <plan.tsv> [--json <파일>]
        끝 코드 0 합격, 4 불합격, 3 판정 불가

읽는 것은 원본 results/2026-12-11/team_dev_sync/scripts/compare.py의 full_run()(junit xml · summary.txt의 묶음 끝 코드)을
그대로 쓴다. 판정:
  - 실패한 시험이 KNOWN(12-11 G2에서 main 2c2475de도 실패한 둘, 모두 psycopg 없음, README 0.7)에 있고 그 묶음 로그에
    "No module named 'psycopg'"가 있으면 알려진 실패로 뺀다(로그에 그 줄이 없으면 알려진 실패로 보지 않는다).
  - KNOWN 밖이어도 묶음 끝 코드 실패(<run>)나 수집 오류(classname 빈 값)이고 그 묶음 로그에 psycopg 없음이 찍혔으면
    환경 실패로 뺀다. 보통 시험의 실패는 로그에 그 줄이 있어도 빼지 않는다.
  - summary.txt에 '<묶음> absent'가 있으면(트리에 있는데 돌지 않음 = 시험 범위가 빠짐) 판정 불가.
  - '<묶음> not in tree'(full_tests_rel.sh가 그 폴더가 트리에 없어 건너뜀)는 NOT_IN_MAIN 넷이고 src에도 정말 없을 때만
    받는다. 그 밖의 묶음 · gtest 패키지가 트리에 없으면 시험 범위가 12-11 main G2보다 좁으므로 판정 불가.
  - 나머지는 그 시험만 한 번 다시 돈다(rerun_rel.sh). 다시도 실패하면 불합격, 통과하면 합격이되 "간헐"로 적는다.
  - summary.txt에 done이 없거나, 다시 돈 결과가 없거나, 혼자 다시 돌 수 없는 실패가 있으면 판정 불가.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "2026-12-11" / "team_dev_sync" / "scripts"))
import compare  # noqa: E402  원본 그대로 import(full_run, cases)

# 출처: results/2026-12-11/team_dev_sync/g2b/compare_b.txt · g2/summary_main.txt(12-11 G2, main 2c2475de 쪽). 동기화 없는
# release(main a3b81e005 바탕, README 0.7)에 해당하는 것은 main도 실패한 둘뿐이다(둘 다 psycopg 없음으로 conftest에서 끝남).
# 합친 트리의 나머지 다섯(log_ingest · log_recorder 셋 · design_logdb)은 그 묶음이 main에 없어 해당 없음.
KNOWN = {
    ("service_bridge", "<run>", "exit code"),
    ("design_db", "<run>", "exit code"),
}
# 팀 dev 동기화로만 들어오는 묶음(12-11 main G2에서도 'absent'). 이 넷만 트리에 없어도 된다
NOT_IN_MAIN = ("log_ingest", "log_recorder", "design_logdb", "tools_ci")
PSYCOPG = "No module named 'psycopg'"
# full_tests_rel.sh의 묶음 -> (cwd, 대상)
SUITES = {
    "central": ("pc/central", "test"), "fleet_core": ("pc/fleet_core", "test"),
    "fleet_manager": ("pc/fleet_manager", "test"), "service_bridge": ("pc/service_bridge", "test"),
    "pode_avoidance": ("pode/pode_avoidance", "test"), "pode_compute_bench": ("pode/pode_compute_bench", "test"),
    "pode_fsm": ("pode/pode_fsm", "test"), "pode_nav_config": ("pode/pode_nav_config", "test"),
    "pode_peer_obstacles": ("pode/pode_peer_obstacles", "test"), "pode_plan_keep": ("pode/pode_plan_keep", "test"),
    "pode_scan_filter": ("pode/pode_scan_filter", "test"), "fake_robots": ("sim/fake_robots", "test"),
    "fleet_gz_sim": ("sim/fleet_gz_sim", "test"), "tools_test": ("tools", "test"), "fpcr_bench": ("tools", "fpcr_bench"),
    "bridge_unit": ("tests/service_bridge", "unit"), "storyboard_tools": ("design/storyboard_tools", "tests"),
    "design_tools": ("design/tools", "tests"), "log_ingest": ("pc/log_ingest", "test"),
    "log_recorder": ("pc/log_recorder", "test"), "design_db": ("design/db", "tests"),
    "design_logdb": ("design/logdb", "tests"), "tools_ci": ("tools", "ci"),
    "test_robots": ("tools/real_pode/transport_cleaner", "test_robots.sh"),
}


def suite_log_has_psycopg(out: Path, label: str) -> bool:
    p = out / f"{label}.log"
    return p.is_file() and PSYCOPG in p.read_text(encoding="utf-8", errors="replace")


def classify(out: Path) -> dict:
    res = compare.full_run(out)
    failed = sorted(k for k, v in res.items() if v == "failed")
    counts: dict = {}
    for v in res.values():
        counts[v] = counts.get(v, 0) + 1
    known, env, other = [], [], []
    for k in failed:
        # psycopg 없음이 설명하는 것은 묶음이 끝까지 못 돈 것(<run> 끝 코드)과 수집 오류(classname 빈 값)뿐이다.
        # 같은 묶음 안의 보통 시험 실패는 로그에 그 줄이 있어도 다른 실패로 본다
        psy = k[1] in ("<run>", "") and suite_log_has_psycopg(out, k[0])
        if k in KNOWN and psy:
            known.append(k)
        elif psy:
            env.append(k)
        else:
            other.append(k)
    lines = (out / "summary.txt").read_text(encoding="utf-8", errors="replace").splitlines() \
        if (out / "summary.txt").is_file() else []
    return {"counts": counts, "known": known, "env": env, "other": other, "done": "done" in lines,
            "absent": [ln.split()[0] for ln in lines if ln.endswith(" absent")],
            "not_in_tree": sorted(ln.split()[0] for ln in lines if ln.endswith(" not in tree")),
            "known_not_seen": sorted(KNOWN - set(failed))}


def target_of(src: Path, key: tuple) -> tuple[str, str]:
    """시험 키 -> (rerun_rel.sh 묶음, 대상). 혼자 돌 수 없으면 대상 '-'."""
    label, cls, name = key
    if label.startswith("gtest:"):
        stem = label[len("gtest:"):]
        hits = sorted((src / "build").glob(f"*/test_results/*/{stem}.xml"))
        return label, hits[0].parent.name if hits else "-"
    if label not in SUITES:
        return label, "-"
    cwd, whole = SUITES[label]
    if cls == "<run>" or label == "test_robots":
        return label, whole
    parts = cls.split(".") if cls else []
    if not parts:  # 수집 오류: 이름이 모듈(test.test_x)
        mod = name.replace(".", "/") + ".py"
        return label, mod if (src / cwd / mod).is_file() else whole
    for i in range(len(parts), 0, -1):
        mod = "/".join(parts[:i]) + ".py"
        if (src / cwd / mod).is_file():
            return label, "::".join([mod, *parts[i:], name])
    return label, whole


def plan(out: Path, src: Path) -> list[str]:
    c = classify(out)
    rows = []
    for n, k in enumerate(c["other"], start=1):
        label, tgt = target_of(src, k)
        rows.append("\t".join([str(n), label, tgt, json.dumps(list(k), ensure_ascii=False)]))
    return rows


def rerun_status(xml: Path, label: str, key: tuple, whole: bool) -> str:
    if not xml.is_file():
        return "missing"
    got = list(compare.cases(xml, label))
    if not got:
        return "missing"
    if whole:
        return "failed" if any(st == "failed" for _, st in got) else "passed"
    st = dict(got).get(key)
    if st is None:
        return "failed" if any(s == "failed" for _, s in got) else "missing"
    return st


def judge(out: Path, src: Path, rerun: Path, plan_file: Path) -> dict:
    c = classify(out)
    res = {"item": "R2", "counts": c["counts"], "known_failures": [list(k) for k in c["known"]],
           "known_not_failing": [list(k) for k in c["known_not_seen"]],
           "env_failures": [list(k) for k in c["env"]], "reruns": [], "verdict": None, "why": []}
    if not c["done"]:
        res["why"].append("summary.txt has no 'done' (full run not finished)")
    if c["absent"]:  # 시험 범위가 12-11 G2보다 좁다
        res["why"].append(f"suites absent: {c['absent']}")
    res["not_in_tree"] = c["not_in_tree"]
    # 트리에 없어도 되는 것은 NOT_IN_MAIN이고 src에 그 폴더가 정말 없을 때뿐이다
    narrow = [x for x in c["not_in_tree"] if x not in NOT_IN_MAIN or (src / "/".join(SUITES[x])).exists()]
    if narrow:
        res["why"].append(f"suites not in tree that main has (or that src has): {narrow}")
    rows = [ln.split("\t") for ln in plan_file.read_text(encoding="utf-8").splitlines() if ln.strip()] \
        if plan_file.is_file() else []
    planned = {tuple(json.loads(r[3])): r for r in rows}
    bad = und = False
    for k in c["other"]:
        r = planned.get(k)
        if r is None or r[2] == "-":
            und = True
            res["reruns"].append({"test": list(k), "rerun": "not possible alone" if r else "not planned"})
            continue
        n, label, tgt = r[0], r[1], r[2]
        whole = k[1] == "<run>" or label == "test_robots" or "::" not in tgt and not label.startswith("gtest:")
        st = rerun_status(rerun / f"release__{label}__{n}.xml", label, k, whole)
        res["reruns"].append({"test": list(k), "target": tgt, "rerun": st,
                              "result": {"failed": "불합격(두 번 실패)", "passed": "간헐(다시 돌아 통과)"}.get(st, "판정 불가")})
        bad |= st == "failed"
        und |= st not in ("failed", "passed")
    if bad:
        res["verdict"] = "FAIL"
    elif und or not c["done"] or c["absent"] or narrow:
        res["verdict"] = "UNDETERMINED"
    else:
        res["verdict"] = "PASS"
    res["intermittent"] = [x["test"] for x in res["reruns"] if x["rerun"] == "passed"]
    return res


def main(argv: list[str]) -> int:
    if argv[0] == "plan":
        print("\n".join(plan(Path(argv[1]), Path(argv[2]))))
        return 0
    if argv[0] == "judge":
        r = judge(Path(argv[1]), Path(argv[2]), Path(argv[3]), Path(argv[4]))
        if "--json" in argv:
            Path(argv[argv.index("--json") + 1]).write_text(json.dumps(r, ensure_ascii=False, indent=1), encoding="utf-8")
        print(json.dumps({k: r[k] for k in ("verdict", "counts", "intermittent")}, ensure_ascii=False))
        return {"PASS": 0, "FAIL": 4}.get(r["verdict"], 3)
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
