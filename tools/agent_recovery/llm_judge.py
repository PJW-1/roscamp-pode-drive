"""LLM 판단 시험: 고장 장면마다 막힌 순간의 상태(얼린 Frame)를 모델에 여러 번 묻고 답을 표로 낸다.

    PYTHONPATH=pc/fleet_core:pc/fleet_core/test ~/.venvs/agent-recovery/bin/python \\
        tools/agent_recovery/llm_judge.py [--fake] [--repeat 5] [--workers 4] [--model claude-opus-5-5]

장면마다: 머리 없는 세계를 첫 AGENT_TRIGGER까지 돌려(판단 없이 상태만 잡는 Capture) Frame과 snapshot을 얻고,
snapshot을 저장한 뒤, 판단마다 새 FrozenGateway(frame)로 Advisor에 묻는다(받아들여진 도구 하나가 물음 하나를 끝낸다).
로봇은 움직이지 않는다. 답의 좋고 나쁨과 합격 기준은 results/2026-12-22/agent_llm_judge/README.md의 json 블록에 있다.
--fake는 FakeModel(네트워크 없음): 배관 확인일 뿐 "가짜 응답: 성능 아님".
키는 .env 또는 환경 변수 ANTHROPIC_API_KEY에서 Advisor가 읽는다. 이 도구는 키를 읽거나 찍지 않는다.
"""
from __future__ import annotations

import argparse
import json
import logging
import re
import statistics
import subprocess
import sys
import threading
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for _p in (ROOT / "pc/fleet_core", ROOT / "pc/fleet_core/test"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from fleet_core.agent_recovery import contract as c  # noqa: E402

logging.getLogger("fleet_core.fleet_map.fleet_map").setLevel(logging.ERROR)  # d2 지도의 알려진 경고 열두 줄(판마다)

LABELS_MD = ROOT / "results/2026-12-22/agent_llm_judge/README.md"
FAKE_LABEL = "가짜 응답: 성능 아님"
NO_KEY = "no ANTHROPIC_API_KEY (.env or environment); nothing sent"
HANDOFF = "handoff"  # 도구를 고르지 않음(룰 복구로 넘김)
CLASSES = ("good", "acceptable", "bad")


# ---- 기준(README의 json 블록) ----
def load_labels(path: Path = LABELS_MD) -> dict:
    """README의 ```json 블록 하나를 읽는다: {"criteria": {...}, "scenes": {"F1": {"good": [...], ...}}}."""
    text = Path(path).read_text(encoding="utf-8")
    m = re.search(r"```json\n(.*?)\n```", text, re.S)
    if not m:
        raise ValueError(f"no json block in {path}")
    return json.loads(m.group(1))


def answer_of(rec: dict) -> str:
    """물음 하나의 답 표지: 받아들여진 도구 이름, 시한 넘김은 timeout, 오류는 error, 나머지 넘김은 handoff."""
    if rec.get("tool"):
        return rec["tool"]
    if rec.get("handoff") == c.TIMEOUT:
        return c.TIMEOUT
    if rec.get("handoff") == c.ERROR:
        return c.ERROR
    return HANDOFF


def classify(answer: str, scene_labels: dict) -> str:
    for name in CLASSES:
        if answer in scene_labels.get(name, ()):
            return name
    return "other"


# ---- 묻기 ----
class Asker:
    """스레드마다 Advisor 하나(판단은 Advisor 안에서 한 번에 하나만 돈다)."""

    def __init__(self, args):
        self.args = args
        self._local = threading.local()
        self._all: list = []
        self._lock = threading.Lock()

    def advisor(self):
        adv = getattr(self._local, "adv", None)
        if adv is None:
            from fleet_core.agent_recovery.advisor import Advisor, AdvisorConfig
            a = self.args
            cfg = AdvisorConfig(model_id=a.model, effort=a.effort, timeout_s=a.timeout, call_cap=10**6,
                                fake=True if a.fake else False)
            adv = self._local.adv = Advisor(cfg, gateway=None, repo_root=ROOT)
            with self._lock:
                self._all.append(adv)
        return adv

    def ask(self, scene: str, index: int, frame, snap: dict) -> dict:
        from fleet_core.agent_recovery.view import FrozenGateway
        adv = self.advisor()
        gate = FrozenGateway(frame)
        adv.gateway = gate
        t0 = time.monotonic()
        try:
            d = adv.decide(snap)
        finally:
            gate.close()
        wall = time.monotonic() - t0
        rec = {
            "scene": scene, "ask": index, "source": d.source,
            "tool": d.action.tool if d.action else None, "args": dict(d.action.args) if d.action else None,
            "rejected": [{"tool": t, "args": a, "status": s} for t, a, s in gate.calls if s != c.ACCEPTED],
            "handoff": d.handoff, "note": d.note, "latency_s": round(d.latency_s or wall, 3),
            "calls": d.calls, "input_tokens": d.input_tokens, "output_tokens": d.output_tokens,
            "cost_usd": round(d.cost_usd, 6),
        }
        rec["answer"] = answer_of(rec)
        return rec

    def close(self):
        for adv in self._all:
            adv.close()


# ---- 표 ----
def summarize(records: list, labels: dict, timeout_s: float, fake: bool) -> dict:
    crit, scenes = labels["criteria"], labels["scenes"]
    out = {}
    for scene in sorted({r["scene"] for r in records}):
        rs = [r for r in records if r["scene"] == scene]
        lab = scenes.get(scene, {})
        kinds = Counter(classify(r["answer"], lab) for r in rs)
        lat = [r["latency_s"] for r in rs]
        in_time = sum(r["answer"] != c.TIMEOUT and r["latency_s"] <= timeout_s for r in rs)
        n = len(rs)
        ok_share = (kinds["good"] + kinds["acceptable"]) / n
        verdict = (ok_share >= crit["min_ok_share"] and kinds["bad"] <= crit["max_bad"]
                   and in_time / n >= crit["min_in_time_share"])
        out[scene] = {
            "n": n, "answers": dict(Counter(r["answer"] for r in rs)),
            "good": kinds["good"], "acceptable": kinds["acceptable"], "bad": kinds["bad"], "other": kinds["other"],
            "ok_share": round(ok_share, 3), "bad_share": round(kinds["bad"] / n, 3),
            "timeouts": sum(r["answer"] == c.TIMEOUT for r in rs), "in_time_share": round(in_time / n, 3),
            "latency_mean_s": round(statistics.mean(lat), 3), "latency_max_s": round(max(lat), 3),
            "rejected": sum(len(r["rejected"]) for r in rs),
            "calls": sum(r["calls"] for r in rs), "cost_usd": round(sum(r["cost_usd"] for r in rs), 6),
            "pass": None if fake else bool(verdict),
        }
    return out


def table_md(summary: dict, meta: dict, skipped: dict) -> str:
    fake = meta["fake"]
    head = [f"# LLM 판단 시험 결과 ({meta['started']})", ""]
    if fake:
        head += [f"**{FAKE_LABEL}** — FakeModel(네트워크 없음)의 결정적 답이다. 배관(장면 → 상태 → Advisor → "
                 "도구 검사) 확인용이며 합격 판정을 하지 않는다.", ""]
    head += [f"- model: `{meta['model']}`{' (fake)' if fake else ''}, effort `{meta['effort']}`, "
             f"timeout {meta['timeout_s']} s, repeat {meta['repeat']}, workers {meta['workers']}",
             f"- commit: `{meta['commit']}`, labels: `{meta['labels']}`", ""]
    rows = ["| 장면 | 답(도구: 수) | 좋음 | 괜찮음 | 나쁨 | 기타 | 좋음+괜찮음 | 나쁨 비율 | 시한 넘김 | "
            "시한 안 | 지연 평균/최대 s | 거절 | 호출 | 비용 $ | 판정 |",
            "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for scene, s in summary.items():
        answers = ", ".join(f"{k}: {v}" for k, v in sorted(s["answers"].items()))
        verdict = "가짜: 판정 안 함" if s["pass"] is None else ("합격" if s["pass"] else "불합격")
        rows.append(f"| {scene} | {answers} | {s['good']} | {s['acceptable']} | {s['bad']} | {s['other']} | "
                    f"{s['ok_share']:.0%} | {s['bad_share']:.0%} | {s['timeouts']} | {s['in_time_share']:.0%} | "
                    f"{s['latency_mean_s']:.2f}/{s['latency_max_s']:.2f} | {s['rejected']} | {s['calls']} | "
                    f"{s['cost_usd']:.4f} | {verdict} |")
    tail = [""]
    for scene, why in skipped.items():
        tail.append(f"- {scene}: 묻지 않음 — {why}")
    total_calls = sum(s["calls"] for s in summary.values())
    total_cost = sum(s["cost_usd"] for s in summary.values())
    tail += ["", f"합계: 물음 {sum(s['n'] for s in summary.values())}, 모델 요청 {total_calls}, 비용 ${total_cost:.4f}"]
    if fake:
        tail += ["", f"**{FAKE_LABEL}**"]
    return "\n".join(head + rows + tail) + "\n"


def git_sha() -> str:
    """지금 커밋(짧게). WSL에서 Windows worktree를 읽으면 git이 gitdir을 못 찾으므로 HEAD 파일을 직접 읽는다."""
    try:
        return subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short=9", "HEAD"], capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        pass
    try:
        gitdir = Path((ROOT / ".git").read_text().split("gitdir:", 1)[1].strip())
        if not gitdir.exists() and re.match(r"^[A-Za-z]:/", str(gitdir).replace("\\", "/")):
            win = str(gitdir).replace("\\", "/")
            gitdir = Path(f"/mnt/{win[0].lower()}/{win[3:]}")
        head = (gitdir / "HEAD").read_text().strip()
        if not head.startswith("ref:"):
            return head[:9]
        ref = head.split(" ", 1)[1]
        common = gitdir / (gitdir / "commondir").read_text().strip() if (gitdir / "commondir").exists() else gitdir
        for base in (gitdir, common):
            if (base / ref).exists():
                return (base / ref).read_text().strip()[:9]
        for line in (common / "packed-refs").read_text().splitlines():
            if line.endswith(" " + ref):
                return line[:9]
    except (OSError, IndexError):
        pass
    return "?"


def main(argv=None) -> int:
    import agent_scenes as scenes
    from fleet_core.agent_recovery.advisor import AdvisorConfig

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--scenes", nargs="*", default=list(scenes.NAMES))
    ap.add_argument("--repeat", type=int, default=5)
    ap.add_argument("--workers", type=int, default=1)
    ap.add_argument("--model", default=AdvisorConfig.model_id)
    ap.add_argument("--effort", default=AdvisorConfig.effort)
    ap.add_argument("--timeout", type=float, default=AdvisorConfig.timeout_s)
    ap.add_argument("--fake", action="store_true", help="FakeModel, no network (가짜 응답: 성능 아님)")
    ap.add_argument("--labels", default=str(LABELS_MD))
    ap.add_argument("--out", default="")
    args = ap.parse_args(argv)

    if not args.fake:
        from fleet_core.agent_recovery.advisor import load_env
        if not load_env(ROOT):
            print(NO_KEY)
            return 1
    labels = load_labels(Path(args.labels))
    started = time.strftime("%Y-%m-%d %H:%M:%S")
    tag = "fake" if args.fake else args.model
    out = Path(args.out) if args.out else ROOT / "results/2026-12-22/agent_llm_judge" / \
        f"{tag}_r{args.repeat}_{time.strftime('%Y%m%d-%H%M%S')}"
    (out / "snapshots").mkdir(parents=True, exist_ok=True)

    frames, skipped = {}, {}
    for name in args.scenes:
        built, frame, snap = scenes.capture(name)
        if frame is None:
            skipped[name] = ("관제가 에이전트를 부르지 않음(청소 로봇은 맡지 않는다)" if not built.spec.expect_trigger
                             else "장면이 AGENT_TRIGGER에 닿지 않음")
            continue
        frames[name] = (frame, snap)
        (out / "snapshots" / f"{name}.json").write_text(
            json.dumps(snap, ensure_ascii=False, indent=1, sort_keys=True, default=str) + "\n", encoding="utf-8")
        print(f"{name}: trigger {snap['trigger']} at t={built.world.now:.1f} s", flush=True)

    jobs = [(name, i) for i in range(args.repeat) for name in frames]
    asker = Asker(args)
    records = []
    try:
        with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
            futs = [pool.submit(asker.ask, name, i, *frames[name]) for name, i in jobs]
            with (out / "asks.jsonl").open("w", encoding="utf-8") as f:
                for fut in futs:
                    rec = fut.result()
                    if args.fake:
                        rec["label"] = FAKE_LABEL
                    records.append(rec)
                    f.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
                    print(f"{rec['scene']} #{rec['ask']}: {rec['answer']} {rec['args'] or ''} "
                          f"{rec['latency_s']:.2f} s, calls {rec['calls']}", flush=True)
    finally:
        asker.close()

    meta = {"started": started, "fake": args.fake, "model": "fake" if args.fake else args.model,
            "effort": args.effort, "timeout_s": args.timeout, "repeat": args.repeat, "workers": args.workers,
            "scenes": args.scenes, "commit": git_sha(), "labels": str(Path(args.labels).relative_to(ROOT))
            if Path(args.labels).is_relative_to(ROOT) else args.labels}
    summary = summarize(records, labels, args.timeout, args.fake)
    (out / "summary.json").write_text(json.dumps({"meta": meta, "skipped": skipped, "scenes": summary},
                                                 ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    md = table_md(summary, meta, skipped)
    (out / "table.md").write_text(md, encoding="utf-8")
    print(md)
    print(f"written {out.relative_to(ROOT) if out.is_relative_to(ROOT) else out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
