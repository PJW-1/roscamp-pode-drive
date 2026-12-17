"""stand.py(사건 + 참 자세)가 헤드리스의 세기(run_wait.Standing)와 얼마나 같은지 본다. check_stand.py <첫 seed> <끝 seed>"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[2] / "2026-12-17/clean_wait")]
import run_prewait as rq  # noqa: E402
import run_wait as rw  # noqa: E402
import stand  # noqa: E402


class Probe(rq.Probe):
    def __init__(self, w):
        super().__init__(w)
        self.tracks = {n: [] for n in w.robots}

    def step(self):
        super().step()
        for n, r in self.w.robots.items():
            self.tracks[n].append((self.w.t, r.x, r.y, r.yaw))

    def result(self):
        Probe.kept = self.tracks
        return super().result()


params, _ = rw.profile_params()
for seed in range(int(sys.argv[1]), int(sys.argv[2]) + 1):
    for cell in (rq.OFF, rq.ON):
        Probe.cell = cell
        r = rw.run(cell, seed, params, rw.scenario(), 3.0, Probe)
        mine = stand.stand_s(Probe.kept["pode3"], r["events"], [Probe.kept[n] for n in ("pode1", "pode2")])
        print(f"seed {seed} {cell}: 헤드리스 {rw.by_carrier(r):.1f}(멍청 {r['needless_s']}), 사건 · 자세 {mine[0]}(멍청 {mine[1]})", flush=True)
