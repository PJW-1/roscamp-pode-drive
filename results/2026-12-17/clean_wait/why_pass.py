"""먼저 지나가기를 볼 때마다 무엇으로 갈렸는지 센다: python3 results/2026-12-17/clean_wait/why_pass.py 1-6 3 26"""
from __future__ import annotations

import re
import sys
from collections import Counter
from dataclasses import replace

import run_wait as rw


def main():
    lo, _, hi = sys.argv[1].partition("-")
    params, _ = rw.profile_params()
    for dock in map(float, sys.argv[2:]):
        held, every, short = Counter(), Counter(), []

        def probe(w):
            t, look, seen = w.traffic, w.traffic._pass_held, set()

            def looked(m, job, k, leg, why):
                first = look(m, job, k, leg, why)
                hit = re.match(r"(\S+) is held by (pode[12])$", why)
                if not hit:
                    return first
                node, other = hit.group(1), t._robots[hit.group(2)]
                need = t._pass_out_s(t._pass_walk(m, leg.points), w.site.node_pose(node))
                eta = t.eta_to_point(other.name, *w.site.node_pose(node), params.clean_reach_m)
                rule = eta is not None and eta > need + params.pass_margin_s and other.phase not in ("DOCKING", "AT_STATION")
                if first is not None:
                    what = "보냄"
                elif not rule:
                    what = "도착 예상을 모름" if eta is None else "이미 지점에 있음" if eta == 0 else (
                        "도킹 중" if other.phase in ("DOCKING", "AT_STATION") else "시간 모자람")
                else:
                    _, bad = t._clean_admit(m, replace(leg, passing=(other.name,)))
                    what = "규칙은 맞으나 다른 검사: " + re.sub(r"pode\d", "운반", re.sub(r"[-\d.]+ s|\(.*?\)", "", bad))
                held[what] += 1
                key = (k, job.lap, other.name, node, what)
                if key not in seen:
                    seen.add(key)
                    every[what] += 1
                    if eta:
                        short.append((round(eta - need, 1), round(eta, 1), round(need, 1), node, k))
                return first

            t._pass_held = looked
            return Nothing()

        n = 0
        for seed in range(int(lo), int(hi or lo) + 1):
            rw.run("켬", seed, params, rw.scenario(), dock, probe)
            n += 1
        print(f"도킹 {dock:g} s, {n}판. 줄이 쥔 지점에 막혀 먼저 지나가기를 본 횟수(서로 다른 줄 · 지점 · 까닭만 센 수):")
        for what, v in held.most_common():
            print(f"  {what}: {v} ({every[what]})")
        if short:
            print("  도착 예상 − 빠지는 시간(s), 도착 예상, 빠지는 시간, 지점, 줄:", sorted(short, reverse=True)[:12])
            print("  빠지는 시간 가운데값", sorted(s[2] for s in short)[len(short) // 2], "도착 예상 가운데값", sorted(s[1] for s in short)[len(short) // 2])


class Nothing:
    def step(self):
        pass

    def result(self):
        return {}


if __name__ == "__main__":
    main()
