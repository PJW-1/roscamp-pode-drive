"""xcross_run.py 결과를 요약한다 (Isaac 없이): python xcross_summary.py <결과 폴더> [<요약 json>].

A단계 끝 기준(만남 비율, S+ 출발 조건), B단계 진단 a~d, 갈림길 세 물음의 숫자를 json 으로 쓴다.
"""

import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import xcross_diag as X  # noqa: E402

PLAN_R = 6.0  # 계획 1-3절 R


def summarize(run: str) -> dict:
    ep = np.load(os.path.join(run, "episodes.npz"))
    st = np.load(os.path.join(run, "steps.npz"))
    with open(os.path.join(run, "run_meta.json"), encoding="utf-8") as f:
        meta = json.load(f)
    keys = [str(k) for k in ep["keys"]]
    kinds = [str(k) for k in ep["hit_kinds"]]
    code, hk, L = ep["code"], ep["hit_kind"], ep["length"]
    E = len(code)
    finished = code >= 0
    coll = code == keys.index("collision")
    person_hit = coll & (hk == kinds.index("mover"))
    gap = st["gap"]
    T = gap.shape[0]
    valid = np.arange(T)[:, None] < L[None]
    min_gap = np.where(valid, gap, np.inf).min(0)
    enc = (min_gap < X.ENCOUNTER_M) | person_hit
    out = {"episodes": int(E), "finished": int(finished.sum()), "meta": meta}
    out["rates"] = {k: round(float((code == i).mean()), 4) for i, k in enumerate(keys)}
    out["person_collision_rate"] = round(float(person_hit.mean()), 4)
    out["collisions_by_nearest"] = {k: int((coll & (hk == i)).sum()) for i, k in enumerate(kinds)}
    # 항별 비할인 합: 전체와 결과별 평균
    terms = {k[5:]: ep[k] for k in ep.files if k.startswith("term_")}
    out["reward_terms_mean"] = {
        grp: {k: round(float(np.nanmean(v[sel])), 3) if sel.any() else None for k, v in terms.items()}
        for grp, sel in (("all", finished), ("person_collision", person_hit),
                         ("success", code == 0), ("timeout", code == keys.index("timeout")))
    }
    # A단계: 만남 비율, S+ 출발 조건
    trig, rem, d = ep["trig_step"], ep["trig_rem"], ep["splus_d"]
    went = trig >= 0
    out["stage_a"] = {
        "splus_episodes": int(ep["splus_on"].sum()),
        "encounter_rate": round(float(enc.mean()), 4),
        "encounter_def": "min footprint-person gap < 0.15 m over recorded steps, or a person collision",
        "triggered_rate": round(float(went.mean()), 4),
        # 출발 기록이 없는 에피소드의 결과 (출발과 끝이 같은 스텝이면 기록에서 빠짐: xcross_run.py)
        "untriggered_by_outcome": {k: int(((code == i) & ~went).sum()) for i, k in enumerate(keys)},
        "trigger_rem_minus_d": X.quartiles(rem[went] - d[went]),
        "trigger_rem_minus_d_max": round(float((rem[went] - d[went]).max()), 5) if went.any() else None,
        "d": X.quartiles(d),
        "min_gap_p50": round(float(np.median(min_gap[np.isfinite(min_gap)])), 4),
    }
    # b: 사람 충돌 직전 1 s 동안 사람이 섹터 최솟값인 스텝 비율
    cw = X.last_window(st["caught"], L)[person_hit]
    ratio = np.nanmean(cw, 1) if len(cw) else np.array([])
    seen = st["seen_ok"]
    seen_ok = np.nanmean(np.where(valid, seen, np.nan))
    out["b_caught"] = {
        "person_collisions": int(person_hit.sum()),
        "ratio_per_episode": X.quartiles(ratio),
        "share_episodes_ratio_ge_half": round(float((ratio >= 0.5).mean()), 4) if len(ratio) else None,
        "pooled_ratio": round(float(np.nanmean(cw)), 4) if len(cw) else None,
        "lidar_consistency_mean": round(float(seen_ok), 4),
    }
    # c: 만남 직전 상태의 V 와 R 추정
    idx = X.before_encounter_index(gap, L)
    has = idx >= 0
    v_pre = np.where(has, st["value"][np.clip(idx, 0, T - 1), np.arange(E)], np.nan)
    c_abs, t_abs, g = abs(meta["w_collision"]), abs(meta["w_time"]), meta["gamma"]
    r = X.r_hat(v_pre, c_abs, t_abs, g)
    out["c_r_hat"] = {
        "choice": "last recorded step before the footprint-person gap first drops below 0.15 m",
        "episodes": int(has.sum()),
        "V": X.quartiles(v_pre[has]),
        "R_hat": X.quartiles(r[has]),
        "R_hat_person_collision": X.quartiles(r[has & person_hit]),
        "R_hat_no_person_collision": X.quartiles(r[has & ~person_hit]),
        "V_at_trigger": X.quartiles(st["value"][np.clip(trig, 0, T - 1), np.arange(E)][went]),
    }
    # d: 충돌 직전 1 s 의 속도와 각속도
    vw = X.last_window(st["v"], L)[person_hit]
    ww = X.last_window(st["w"], L)[person_hit]
    cv = X.last_window(st["cmd_v"], L)[person_hit]
    out["d_motion"] = {
        "v_at_minus_1s": X.quartiles(vw[:, 0]),
        "v_at_minus_0_5s": X.quartiles(vw[:, 10]),
        "v_last": X.quartiles(vw[:, -1]),
        "cmd_v_last": X.quartiles(cv[:, -1]),
        "abs_w_mean_last_1s": X.quartiles(np.nanmean(np.abs(ww), 1)),
        "share_v_last_below_half_of_minus_1s": round(float((vw[:, -1] < 0.5 * vw[:, 0]).mean()), 4)
        if len(vw) else None,
        "share_v_last_below_0_02": round(float((vw[:, -1] < 0.02).mean()), 4) if len(vw) else None,
    }
    # 갈림길 (계획 5절, 실행 전에 보고서에 고정한 읽기)
    # 판정은 반올림 전 원값으로
    r_med = float(np.median(r[has])) if has.any() else None
    caught_mean = float(np.nanmean(ratio)) if len(ratio) else None
    out["branches_raw"] = {"r_hat_median": r_med, "caught_mean": caught_mean,
                           "person_collision_rate": float(person_hit.mean())}
    out["branches"] = {
        "1_person_collision_lt_5pct": bool(person_hit.mean() < 0.05),
        "2_caught_mean_lt_half": None if caught_mean is None else bool(caught_mean < 0.5),
        "3_r_hat_median_off_by_2x": None if r_med is None
        else bool(r_med < PLAN_R / 2 or r_med > PLAN_R * 2),
    }
    return out


def main():
    run = sys.argv[1]
    out = summarize(run)
    path = sys.argv[2] if len(sys.argv) > 2 else os.path.join(run, "xcross_summary.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
