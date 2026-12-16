# ---- 막힌 물체 구간 기억(clean_avoid_remember): 바퀴 끝 다시 시도도 물체에 막힌 구간은 다음 바퀴부터 줄에서 잘라 낸다 ----
# 기억은 CleanJob에 둔다: 관제를 다시 띄우거나 reinstate하면 바퀴 수와 함께 잊는다.
from __future__ import annotations

import math
from dataclasses import dataclass

SAME_M = 1e-3  # 같은 점 · 같은 줄로 보는 거리


# ---- 기억한 구간 하나: 계획 줄 시작부터의 길이 [s0, s1], 막은 치명 칸들 ----
@dataclass(frozen=True)
class Kept:
    s0: float
    s1: float
    hits: tuple


class CleanRemember:
    def _kept_place(self, seg) -> tuple | None:
        """seg가 놓인 (계획 줄 번호, 그 줄 시작에서 seg 시작 · 끝까지 길이). 계획 줄 위가 아니면 None."""
        for k, line in enumerate(self._clean_plan.lines):
            a, u, span = self._axis(line)
            if any(abs((q[0] - a[0]) * u[1] - (q[1] - a[1]) * u[0]) > SAME_M for q in seg):
                continue
            lo, hi = (self._along(a, u, q) for q in seg)
            if -SAME_M <= lo <= hi <= span + SAME_M:
                return k, lo, hi
        return None

    def _kept_split(self, job, seg) -> tuple[list, list]:
        """seg를 기억한 구간으로 자른다: (남는 부분들, 기억한 부분들). 부분은 (시작점, 끝점)."""
        found = self._kept_place(seg) if job.avoid_kept else None
        if found is None:
            return [tuple(seg)], []
        line, lo, hi = found
        whole, res = self._clean_plan.lines[line], self._clean_plan.grid.res
        kept = [g for g in job.avoid_kept.get(line, ()) if min(g.s1, hi) - max(g.s0, lo) > SAME_M]
        if not kept:
            return [tuple(seg)], []
        parts, at, start = [], lo, seg[0]
        for g in kept:
            if g.s0 - at >= res:
                parts.append((start, self._avoid_point(whole, g.s0)))
            at, start = g.s1, self._avoid_point(whole, g.s1)
        if hi - at >= res:
            parts.append((start, seg[1]))
        return parts, [(self._avoid_point(whole, max(g.s0, lo)), self._avoid_point(whole, min(g.s1, hi)))
                       for g in kept]

    def _kept_hits(self, job, seg) -> tuple:
        """seg가 놓인 계획 줄에서 기억한 구간들을 막은 치명 칸."""
        found = self._kept_place(seg) if job.avoid_kept else None
        return () if found is None else tuple(c for g in job.avoid_kept.get(found[0], ()) for c in g.hits)

    # ---- 기억하기: 바퀴 끝에 다시 보냈는데 치명 칸 hit에 또 막힌 부분 p0 ~ p1. hit이 없으면 물체 때문인지 모르므로 두지 않는다 ----
    def _avoid_keep(self, m, job, p0, p1, hit, why: str) -> None:
        if not self.params.clean_avoid_remember or hit is None:
            return
        found = self._kept_place((p0, p1))
        if found is None:
            return
        line, lo, hi = found
        whole, p, lmap = self._clean_plan.lines[line], self.params, self._avoid_map(m)
        # 구간 양 끝에 섰을 때 몸 + 여유 안에 치명 칸이 있으면 다음 바퀴에 거기서 또 막힌다: 닿지 않는 자리까지 넓힌다
        reach, res, span = p.footprint_radius_m + p.clean_avoid_margin_m, self._clean_plan.grid.res, math.dist(*whole)

        def touches(s):
            return (lmap is not None
                    and self._avoid_lethal(m, lmap, self._avoid_point(whole, s), reach) is not None)

        lo, hi = max(lo, 0.0), min(hi, span)
        while lo > 0.0 and touches(lo):
            lo = max(lo - res, 0.0)
        while hi < span and touches(hi):
            hi = min(hi + res, span)
        if hi - lo <= SAME_M:
            return
        rest, hits = [], (hit,)
        for g in job.avoid_kept.get(line, ()):
            if g.s1 < lo - SAME_M or g.s0 > hi + SAME_M:
                rest.append(g)
                continue
            lo, hi, hits = min(lo, g.s0), max(hi, g.s1), tuple(dict.fromkeys((*g.hits, *hits)))
        job.avoid_kept[line] = sorted([*rest, Kept(lo, hi, hits)], key=lambda g: g.s0)
        job.avoid_cut_due = True
        self._kept_event(m, line, self._avoid_point(whole, lo), self._avoid_point(whole, hi),
                         f"remembers it, no more tries ({why})")

    def _kept_event(self, m, line: int, p0, p1, what: str) -> None:
        self._event("INFO", "CLEAN_AVOID_REMEMBER", f"line {line} ({p0[0]:.3f}, {p0[1]:.3f})-"
                    f"({p1[0]:.3f}, {p1[1]:.3f}), {math.dist(p0, p1):.2f} m: {what}", m.name)

    # ---- 보내기 전에 자르기: 남는 부분이 여럿이면 뒤의 것은 새 줄 번호로 바로 뒤에 잇는다 ----
    def _avoid_cut(self, m, job) -> None:
        if not job.avoid_cut_due:
            return
        job.avoid_cut_due = False
        for lines in (job.queue, job.waiting):
            for k in list(lines):
                parts, gone = self._kept_split(job, job.segs[k])
                if not gone:
                    continue
                for p0, p1 in gone:
                    self._kept_event(m, self._kept_place((p0, p1))[0], p0, p1,
                                     f"skips the remembered part in lap {job.lap}")
                names = []
                for i, (p0, p1) in enumerate(parts):
                    n = k if i == 0 else len(job.segs)
                    if i == 0:
                        job.segs[k] = (p0, p1)
                    else:
                        job.segs.append((p0, p1))
                        job.avoid_piece[n] = job.avoid_piece.get(k, k)
                        if k in job.avoid_retry:
                            job.avoid_retry[n] = (job.avoid_retry[k][0], p0, p1)
                    names.append(n)
                at = lines.index(k)
                lines[at:at + 1] = names

    # ---- 다시 시도 줄까지 가는 다리가 실패했다: 로봇이 알린 물체 자리에 치명 칸이 있으면 그 칸을 돌려준다(구간 전체를 기억한다) ----
    # 아니면 무엇이 길을 닫았는지 모른다(주차한 운반 로봇일 수 있다): 구간에서 치명 칸에 걸리는 부분만 기억하고 None
    def _kept_failed(self, m, job, k: int) -> tuple | None:
        lmap, res = self._avoid_map(m), self._clean_plan.grid.res
        if not self.params.clean_avoid_remember or lmap is None:
            return None
        seen = m.report.obstacle if m.report is not None else None
        cell = self._avoid_lethal(m, lmap, tuple(seen[:2]), 2 * res) if seen else None
        if cell is not None:
            return cell
        seg = job.segs[k]
        span = math.dist(*seg)
        hits = []
        for i in range(math.ceil(span / res) + 1):
            s = min(i * res, span)
            c = self._avoid_lethal(m, lmap, self._avoid_point(seg, s), self.params.footprint_radius_m)
            if c is not None:
                hits.append((s, c))
        if hits:
            self._avoid_keep(m, job, self._avoid_point(seg, hits[0][0]), self._avoid_point(seg, hits[-1][0]),
                             hits[0][1], "the object is still on it")
        return None
