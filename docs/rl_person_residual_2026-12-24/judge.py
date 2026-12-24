"""규칙 위의 보정의 Isaac 판정 (../rl_person_residual_2026-12-24.md 4절). Isaac 없이 돈다.
    python docs/rl_person_residual_2026-12-24/judge.py <ROOT/runs> <out.md>
    python docs/rl_person_residual_2026-12-24/judge.py <ROOT/runs> zero    학습 전 보정이 규칙과 같은지만 (다르면 종료 코드 1)
"""

from __future__ import annotations

import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "rl_person_fusion_2026-12-23"))
import judge as J  # noqa: E402

ROBOTS = ("carry", "clean")
CELLS = ("carry_along", "clean_along", "carry_xcross", "clean_xcross")
KEYS = (("person", "사람 충돌"), ("wall", "벽 · 상자 충돌"), ("timeout", "시간 초과"))
SAME = 0.9  # 결과가 같은 판의 비율이 이보다 낮으면 반올림 탓으로 보지 않는다
SAME_SE = 3  # 학습 전 보정과 규칙의 차이가 넘지 않아야 할 표준오차의 배수 (장면 넷 x 값 넷을 한꺼번에 봄)
LAST = 499  # 본 학습의 마지막 체크포인트 (500회)
TRAIN = {"num_envs": 4096, "max_iterations": LAST + 1, "init": "", "resume": "", "symmetry": "aug"}
OBS = {"prev_action_obs": 1, "critic_privileged": 1, "speed_cap_obs": 1, "lidar_frames": 3, "lidar_stride_steps": 4, "vision_obs": 1,
       "person_vel_obs": 1, "speed_cap_range": [0.12, 0.12]}
SCENE = {"mover_kinds": "person", "robot_max": 0, "mover_splus_prob": 1.0, "mover_splus_only": 1}
RES = {"fusion_obs": 1, "person_residual": 1}
MIX = OBS | SCENE | RES | {"ego_cleaner": 2, "mover_along_prob": 0.5, "w_collision": -100.0, "w_person_collision": -100.0,
                           "w_near_wall": 0.0, "w_action_rate": -0.05, "wait_free_m": 0.65}


def unlike(run, want):
    """기본값에서 바꾼 설정이 want 와 다른 것: {이름: 돌린 값} (없으면 None). 정한 것 말고 더 바꾼 것도 든다."""
    ran = run["spec_overrides"] | run["arena_overrides"]
    return {k: ran.get(k) for k in ran | want if ran.get(k) != want.get(k)}


def wrong(root, name, ev):
    """그 이름의 설정으로 돌지 않았으면 까닭."""
    robot, cell, arm = name.split("_")[:3]
    want = OBS | SCENE | ({"ego_cleaner": 1} if robot == "clean" else {}) | ({"mover_along_prob": 1.0} if cell == "along" else {})
    bad = unlike(ev, want | (RES if arm in ("zero", "res") else {}))
    if bad:
        return f"{name} 의 장면이 다르다: {bad}"
    if arm in ("table", "stop3"):
        return J.wrong(name, ev, arm, "track")
    if (ev["num_envs"], ev["episodes"]) != (J.NUM, J.NUM):
        return f"{name} 은 {J.NUM} 판이 아니다"
    if ev["policy"] != "net" or not ev.get("person_residual") or ev["person_table"] or ev["person_path_stop"]:
        return f"{name} 이 규칙 위의 보정으로 돌지 않았다"
    want = rf"/res_s{int(name[-2:]) - 10}/model_{LAST}\.pt" if arm == "res" else r"/chk/model_0\.pt"
    ck, top = (os.path.normcase(os.path.abspath(x)).replace("\\", "/") for x in (ev["checkpoint"], root))
    if not re.fullmatch(re.escape(top) + want, ck):
        return f"{name} 의 체크포인트가 다르다: {ev['checkpoint']}"
    return ""


def wrong_train(root, seed):
    """본 학습이 정한 대로 돌지 않았으면 (소스 커밋, 까닭)."""
    d = os.path.join(root, f"res_s{seed}")
    with open(os.path.join(d, ".done"), encoding="utf-8") as f:
        src = f.read().strip()
    with open(os.path.join(d, "run.json"), encoding="utf-8") as f:
        run = json.load(f)
    want = TRAIN | {"seed": seed}
    bad = {k: run.get(k) for k, v in want.items() if run.get(k) != v}
    bad |= unlike(run, MIX)
    return src, f"res_s{seed} 의 학습 설정이 다르다: {bad}" if bad else ""


def why_not(root, need):
    """판정할 수 없는 까닭. 판정할 수 있으면 빈 글."""
    left = [n for n in need if not os.path.isfile(os.path.join(root, n, ".done"))]
    if left:
        return f"빠진 판 {left}"
    src = set()
    for n in need:
        commit, ev = J.read(root, n)
        src.add(commit)
        no = wrong(root, n, ev)
        if no:
            return no
    for s in {int(n[-2:]) - 10 for n in need if "_res_" in n}:
        commit, no = wrong_train(root, s)
        src.add(commit)
        if no:
            return no
    return "" if len(src) == 1 else f"서로 다른 커밋의 판이 섞였다: {sorted(src)}"


def zero_rows(data, used):
    """학습 전 보정과 규칙: [(장면, 더한 보정의 합, 결과가 같은 판의 비율, 가장 크게 벗어난 값의 글, 같음)].
    used {장면: eval.json 의 person_residual}. 보정은 정확히 0 이고, 결과가 같은 판이 90 % 이상이고, 결과의 차이는 max(3 SE, 0.5 %p) 안이어야 한다."""
    out = []
    for c in CELLS:
        a, b = data[c, "zero", 11], data[c, "table", 11]
        same = float(np.logical_and.reduce([a[k] == b[k] for k in ("person", "wall", "success", "timeout")]).mean())
        added = used[c]["abs_v"] + used[c]["abs_w"]
        far = []
        for k in ("person", "wall", "success", "timeout"):
            d, se = J.diff(a, b, k)
            far.append((abs(d) - max(SAME_SE * se, J.SLACK), f"{k} {100 * d:+.2f} %p (한도 {100 * max(SAME_SE * se, J.SLACK):.2f})"))
        out.append((c, added, same, max(far)[1], used[c]["steps"] > 0 and added == 0 and same >= SAME and max(far)[0] <= 0))
    return out


def zero_check(root):
    """(판정할 수 없는 까닭, zero_rows)."""
    no = why_not(root, [f"{c}_{a}_s11" for c in CELLS for a in ("zero", "table")])
    if no:
        return no, []
    data = {(c, a, 11): J.load(root, c, a, 11) for c in CELLS for a in ("zero", "table")}
    return "", zero_rows(data, {c: J.read(root, f"{c}_zero_s11")[1]["person_residual"] for c in CELLS})


def verdict(data, robot):
    """[(조건, seed, 값, 한도, 채움)]: 두 seed 가 모두 채워야 한다."""
    rows = []
    for s in J.SEEDS:
        c = f"{robot}_along"
        d, se = J.diff(data[c, "res", s], data[c, "table", s], "person")
        rows.append((f"1 {c} 사람 충돌 보정 - 규칙 < -2 SE", s, d, -2 * se, d < -2 * se))
        c = f"{robot}_xcross"
        for i, (key, name) in enumerate(KEYS):
            d, se = J.diff(data[c, "res", s], data[c, "table", s], key)
            lim = max(2 * se, J.SLACK)
            rows.append((f"{i + 2} {c} {name} 보정 - 규칙 <= max(2 SE, 0.5 %p)", s, d, lim, d <= lim))
    return rows


def main():
    root, out = sys.argv[1:]
    if out == "zero":
        no, rows = zero_check(root)
        print(no or "\n".join(f"{c} added {v:g} same {100 * same:.2f} % worst {far} {'ok' if ok else 'DIFFERENT'}" for c, v, same, far, ok in rows))
        sys.exit(0 if rows and all(r[-1] for r in rows) else 1)
    data = {(c, a, s): J.load(root, c, a, s) for c in CELLS for a in ("stop3", "table", "zero", "res") for s in J.SEEDS
            if os.path.isfile(os.path.join(root, f"{c}_{a}_s{s}", ".done"))}
    lines = J.table(data, J.SEEDS, CELLS, ("stop3", "table", "zero", "res"))
    lines += ["", "분당 방향 바뀜(회전 명령의 부호, 판정 아님)과 추적 중인 스텝 가운데 벽 때문에 보정을 뺀 비율:", "",
              "| 장면 | 방식 | seed | 방향 바뀜 | 뺀 비율 | 평균 보정 |", "|---|---|---|---|---|---|"]
    for c, a, s in data:
        ev = J.read(root, f"{c}_{a}_s{s}")[1]
        r, used = ev.get("person_residual"), "- | -"
        if r and r["steps"]:
            used = f"{100 * r['dropped'] / r['steps']:.1f} % | {r['abs_v'] / r['steps']:.3f} m/s, {r['abs_w'] / r['steps']:.2f} rad/s"
        lines.append(f"| {c} | {a} | {s} | {ev['w_flips_per_min']} | {used} |")
    passed = {}
    no, rows = zero_check(root)
    if no:
        lines += ["", f"학습 전 확인 못 함: {no}"]
    else:
        lines += ["", f"**학습 전 보정 = 규칙: {'같음' if all(r[-1] for r in rows) else '다름'}**", "",
                  "| 장면 | 더한 보정의 합 | 결과가 같은 판 | 가장 크게 벗어난 값(보정 0 - 규칙) |", "|---|---|---|---|"]
        lines += [f"| {c} | {v:g} | {100 * same:.2f} % | {far} |" for c, v, same, far, _ in rows]
        no = "" if all(r[-1] for r in rows) else "학습 전 보정이 규칙과 다르다"
    no = no or why_not(root, [f"{c}_{a}_s{s}" for c in CELLS for a in ("table", "res") for s in J.SEEDS])
    if no:
        lines += ["", f"판정 못 함: {no}"]
    else:
        for r in ROBOTS:
            rows = verdict(data, r)
            passed[r] = all(row[-1] for row in rows)
            lines += J.report(r, rows)
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    print(json.dumps({"out": out, "why_not": no, "passed": passed}, ensure_ascii=False))


if __name__ == "__main__":
    main()
