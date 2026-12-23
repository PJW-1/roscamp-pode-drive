"""judge.py 시험: 손으로 만든 결과의 판정."""

import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge as J  # noqa: E402
import learn_judge as L  # noqa: E402

N = J.NUM
STAND = {"range_m": 0.65, "side_m": 0.12, "clear_s": 0.5, "wait_s": 3.0}


def run(person=0.0, wall=0.0, late=0.0, scene=0):
    def share(p, lo):
        x = np.zeros(N)
        x[lo : lo + round(p * N)] = 1
        return x

    a, b, c = share(person, 0), share(wall, 1000), share(late, 1500)
    return {"person": a, "wall": b, "timeout": c, "robot": np.zeros(N), "success": 1 - a - b - c, "len": np.ones(N),
            "react": np.ones(N), "help": np.zeros(N), "scene": np.arange(N) + scene}


def data(**table):
    out = {}
    for c in J.CELLS:
        for s in (11, 12):
            out[c, "none", s], out[c, "stop3", s] = run(0.8), run(0.3)
            out[c, "table", s] = run(**{"person": 0.05, **table})
    return out


def ok(d):
    return {r: all(x[-1] for x in rows) for r, rows in J.verdict(d, (11, 12)).items()}


def test_each_condition_can_fail_and_robots_are_judged_apart():
    assert ok(data()) == {"carry": True, "clean": True}
    assert ok(data(person=0.095)) == {"carry": False, "clean": False}  # 2 SE 를 더하면 10 % 를 넘는다
    assert ok(data(late=0.12)) == {"carry": False, "clean": False}
    assert ok(data(wall=0.02)) == {"carry": False, "clean": False}
    d = data()
    d["clean_xcross", "table", 12] = run(0.5)
    assert ok(d) == {"carry": True, "clean": False}
    d = data()
    d["carry_demo1b", "table", 11] = run(0.35)
    assert ok(d) == {"carry": False, "clean": True}


def test_only_the_same_scenes_are_compared():
    a, b = run(0.05), run(0.30)
    d, se = J.diff(a, b, "person")
    assert abs(d + 0.25) < 1e-9 and 0 < se < 0.011
    with pytest.raises(ValueError):
        J.diff(run(0.05, scene=1), b, "person")


def report(arm, num=N, source="track", **more):
    return {"num_envs": num, "episodes": num, "policy": "track", "person_table": {"source": source} if arm == "table" else None,
            "person_path_stop": STAND if arm == "stop3" else None, **more}


def finished(tmp_path, seeds=(11, 12), src="abc", other=None, source="track", num=N, odd=None):
    for c in J.CELLS:
        for a in J.ARMS[:3]:
            for s in seeds:
                d = tmp_path / f"{c}_{a}_s{s}"
                d.mkdir()
                (d / ".done").write_text(f"src={other if other and s == 12 and a == 'table' else src}\n")
                (d / "eval.json").write_text(json.dumps(report(a, num, source, **(odd or {}).get(a, {}))))
    return str(tmp_path)


def test_a_verdict_needs_every_run_of_both_seeds_from_one_commit(tmp_path):
    for name in "abcdefgh":
        (tmp_path / name).mkdir()
    assert J.why_not(finished(tmp_path / "a")) == ""
    assert "s12" in J.why_not(finished(tmp_path / "b", seeds=(11,)))
    assert "커밋" in J.why_not(finished(tmp_path / "c", other="def"))
    assert "true" in J.why_not(finished(tmp_path / "d", source="true"))
    assert "64" in J.why_not(finished(tmp_path / "e", num=64))
    assert "2047" in J.why_not(finished(tmp_path / "f", odd={"none": {"episodes": 2047}}))
    assert "stop3" in J.why_not(finished(tmp_path / "g", odd={"stop3": {"person_path_stop": None}}))
    assert "none" in J.why_not(finished(tmp_path / "h", odd={"none": {"policy": "net"}}))


def test_every_env_counts_once(tmp_path):
    d = tmp_path / "carry_xcross_none_s11"
    d.mkdir()
    env = np.arange(N)
    env[3] = 4
    np.savez(d / "episodes.npz", env=env, keys=["success"], hit_kinds=["mover"], code=np.zeros(N, int), hit_kind=np.zeros(N, int))
    with pytest.raises(ValueError, match="one episode for each"):
        J.load(str(tmp_path), "carry_xcross", "none", 11)


def test_a_learned_policy_is_judged_against_the_stand_and_the_start_policy():
    def rows(robot, **bad):
        got = {(c, s): run(0.05) for c in L.CARRY + L.CLEAN for s in J.SEEDS}
        got.update(bad.get("got", {}))
        stop = {(c, s): run(0.3) for c in ("carry_xcross", "clean_xcross") for s in J.SEEDS}
        start = {(c, s): run(0.06) for c in L.CARRY[1:] for s in J.SEEDS}
        return all(r[-1] for r in L.verdict(got, stop, start, robot))

    assert rows("carry") and rows("clean")
    assert not rows("carry", got={("carry_aisle", 12): run(0.05, wall=0.05)})  # 상자 앞에서 나빠짐
    assert not rows("clean", got={("clean_xcross", 11): run(0.12)})
    assert rows("carry", got={("clean_xcross", 11): run(0.12)})  # 로봇마다 따로


def test_equal_success_is_not_worse():
    got = {(c, s): run(0.05) for c in L.CARRY for s in J.SEEDS}
    stop = {("carry_xcross", s): run(0.3) for s in J.SEEDS}
    assert all(r[-1] for r in L.verdict(got, stop, {(c, s): run(0.05) for c in L.CARRY[1:] for s in J.SEEDS}, "carry"))


@pytest.mark.parametrize("bad", ["", "num", "src", "ckpt", "ckpt10", "arm", "teacher"])
def test_the_tables_are_written_from_saved_runs(tmp_path, monkeypatch, bad):
    learn, rule = tmp_path / "learn", tmp_path / "rule"

    def save(root, name, person, ckpt=""):
        d = root / name
        d.mkdir(parents=True)
        r = run(person)
        np.savez(d / "episodes.npz", env=np.arange(N), keys=["success", "collision", "oob", "timeout"], hit_kinds=["wall_shelf", "box", "mover", "robot"],
                 code=r["person"].astype(int), hit_kind=np.full(N, 2), person_react=np.ones((N, 2)), length_s=np.ones(N),
                 env_scene_hash=np.arange(N), person_table_use=np.zeros((0, 7)))
        odd = name == "carry_demo1_imit_both_s12"
        (d / ".done").write_text("src=xyz" if bad == "src" and odd else "src=abc")
        if odd and bad == "ckpt":
            ckpt = "other.pt"
        if odd and bad == "ckpt10":
            ckpt = ckpt.replace("_s2/", "_s20/")
        ev = report("none", 64 if bad == "num" and odd else N, checkpoint=ckpt, policy="net" if root == learn else "track")
        if "_stop3_" in name or "_teacher_" in name or "_table_" in name:
            ev.update({k: v for k, v in report("stop3" if "_stop3_" in name else "table").items() if k.startswith("person_")})
        if bad == "arm" and name == "carry_xcross_stop3_s11":
            ev["person_path_stop"] = None
        (d / "eval.json").write_text(json.dumps(ev))

    for s in J.SEEDS:
        for c in L.CARRY + L.CLEAN:
            save(learn, f"{c}_imit_both_s{s}", 0.04, f"D:/x/runs/t_imit_both_s{s - 10}/model_2642.pt")
            if c != "clean_xcross":
                save(learn, f"{c}_start_s{s}", 0.05, f"D:/x/start/r0vpf_s{s - 10}.pt")
                save(learn, f"{c}_teacher_s{s}", 0.05, f"D:/x/start/r0vpf_s{s - 10}.pt")
        for c in ("carry_xcross", "clean_xcross"):
            save(rule, f"{c}_stop3_s{s}", 0.3)
            if c == "clean_xcross" and bad != "teacher":
                save(rule, f"{c}_table_s{s}", 0.05)
    out = tmp_path / "out.md"
    monkeypatch.setattr(sys, "argv", ["learn_judge.py", str(learn), str(rule), str(out), "imit", "both"])
    L.main()
    text = out.read_text(encoding="utf-8")
    if bad:
        assert "판정 못 함" in text and "합격**" not in text
        return
    assert "**carry: 합격**" in text and "**clean: 합격**" in text and "| carry_demo1 | start | 12 | 5.0" in text
    assert "| clean_xcross | teacher | 11 | 5.0" in text  # 청소의 선생은 줄 추종 + 표: 규칙 판의 table
