"""LLM 판단 시험: 고장 장면마다 막힌 순간의 상태(얼린 Frame)를 모델에 여러 번 묻고 답을 표로 낸다.

    PYTHONPATH=pc/fleet_core:pc/fleet_core/test ~/.venvs/agent-recovery/bin/python \\
        tools/agent_recovery/llm_judge.py [--fake] [--repeat 5] [--workers 4] [--model claude-opus-5-5]

장면마다: 머리 없는 세계를 첫 AGENT_TRIGGER까지 돌려(판단 없이 상태만 잡는 Capture) Frame과 snapshot을 얻고,
snapshot을 저장한 뒤, 판단마다 새 FrozenGateway(frame)로 Advisor에 묻는다(받아들여진 도구 하나가 물음 하나를 끝낸다).
로봇은 움직이지 않는다. 표의 "돌 자리"는 고른 움직임이 끝난 자리에서 제자리에서 돌 수 있는 답의 수다.
답의 좋고 나쁨과 합격 기준은 results/2026-12-23/agent_drive_judge/README.md의 json 블록에 있다.
--fake는 FakeModel(네트워크 없음): 배관 확인일 뿐 "가짜 응답: 성능 아님".
키는 .env(--env-dir 폴더) 또는 환경 변수 ANTHROPIC_API_KEY에서 읽는다. 이 도구는 키를 읽거나 찍지 않는다.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import logging
import math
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
for _p in (ROOT / "pc/fleet_core", ROOT / "pc/fleet_core/test", ROOT / "tools/agent_recovery"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from fleet_core.agent_recovery import contract as c  # noqa: E402

logging.getLogger("fleet_core.fleet_map.fleet_map").setLevel(logging.ERROR)  # d2 지도의 알려진 경고 열두 줄(판마다)

LABELS_MD = ROOT / "results/2026-12-23/agent_drive_judge/README.md"
FAKE_LABEL = "가짜 응답: 성능 아님"
NO_KEY = "no ANTHROPIC_API_KEY (.env or environment); nothing sent"
HANDOFF = "handoff"  # 도구를 고르지 않음(룰 복구로 넘김)
CLASSES = ("good", "acceptable", "bad")
IN_TIME_S = 5.0  # "시한 안" 기준. 기준 파일의 criteria.in_time_s가 있으면 그 값. --timeout은 물음의 마감일 뿐 이 기준을 바꾸지 않는다
WITHIN_S = (5.0, 7.0, 10.0)  # 관제 검사를 지난 답이 이 시간 안에 온 수를 따로 적는다
TIMEOUT_COST_USD = 0.05  # 시한을 넘긴 물음 하나에 잡는 요금(지난 시험의 물음 하나는 0.02 ~ 0.03달러)


# ---- 기준(README의 json 블록) ----
def load_labels(path: Path = LABELS_MD) -> dict:
    """README의 ```json 블록 하나를 읽는다: {"criteria": {...}, "scenes": {"F1": {"good": [...], ...}}}."""
    return parse_labels(Path(path).read_text(encoding="utf-8"), path)


def parse_labels(text: str, path="labels") -> dict:
    """기준 글에서 ```json 블록을 읽는다(검사한 바이트를 그대로 판정에 쓰려고 파일 읽기와 나눈다)."""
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


def _matches(item, answer: str, args: dict | None, snap: dict | None) -> bool:
    """표지 하나: 도구 이름 글, 또는 {"tool", "near": snapshot 키(x, y가 있는 점), "within_m"} 점 조건."""
    if isinstance(item, str):
        return answer == item
    if answer != item["tool"]:
        return False
    if "near" not in item:
        return True
    point = (snap or {}).get(item["near"])
    try:
        return math.dist((float(args["x"]), float(args["y"])), (point["x"], point["y"])) <= item["within_m"]
    except (KeyError, TypeError, ValueError):
        return False  # 값이나 점을 모르면 점 조건은 맞지 않는다


def classify(answer: str, scene_labels: dict, args: dict | None = None, snap: dict | None = None) -> str:
    """좋음 · 괜찮음 · 나쁨 차례로 처음 맞는 표지의 분류. 어디에도 없으면 other."""
    for name in CLASSES:
        if any(_matches(item, answer, args, snap) for item in scene_labels.get(name, ())):
            return name
    return "other"


def exclusions(snaps: dict, labels: dict) -> dict:
    """모델 입력이 다른 장면과 같은 장면은 도구 고르기 판정에서 뺀다(같은 물음에 다른 정답을 줄 수 없다).
    labels["same_input"] = {"F6": "F5"}: 두 snapshot이 같을 때만 뺀다(다르면 판정이 저절로 돌아온다)."""
    out = {}
    for scene, other in (labels.get("same_input") or {}).items():
        if scene in snaps and other in snaps and _canon(snaps[scene]) == _canon(snaps[other]):
            out[scene] = f"판정 제외 (모델 입력이 {other}와 같음)"
    return out


def _canon(snap: dict) -> str:
    return json.dumps(snap, ensure_ascii=False, sort_keys=True, default=str)


def _git(*argv) -> bytes | None:
    """git, 안 되면 git.exe(WSL에서 Windows worktree). 실패하면 None. 출력은 바이트 그대로."""
    for exe in ("git", "git.exe"):
        try:
            # -C 대신 cwd: Windows git.exe는 /mnt/c/... 경로를 읽지 못한다
            return subprocess.run([exe, *argv], cwd=ROOT, capture_output=True, check=True).stdout
        except (OSError, subprocess.CalledProcessError):
            continue
    return None


def labels_state(path: Path) -> dict:
    """기준 파일을 한 번 읽어 sha256, 커밋 안 된 바뀜(True · False, 알 수 없으면 None), 그 글(text)을 낸다.
    바뀜은 git status가 아니라 HEAD에 커밋된 내용과 바이트로 견준다(assume-unchanged · skip-worktree로
    숨길 수 없다). 판정은 이 text로 한다(검사한 뒤 파일이 바뀌어도 검사한 기준으로 판정한다)."""
    path = Path(path).resolve()
    data = path.read_bytes()
    dirty = None
    root = Path(ROOT).resolve()
    if path.is_relative_to(root) and _git("rev-parse", "--verify", "HEAD") is not None:
        committed = _git("show", f"HEAD:{path.relative_to(root).as_posix()}")
        # 줄 끝(CRLF · LF)만 다른 것은 같은 기준이다(Windows worktree의 core.autocrlf)
        dirty = committed is None or committed.replace(b"\r\n", b"\n") != data.replace(b"\r\n", b"\n")
    # 글은 줄 끝을 \n으로 맞춰 낸다: 위에서 같은 기준으로 본 CRLF 파일도 읽는 쪽(parse_labels)이 그대로 읽는다
    return {"sha256": hashlib.sha256(data).hexdigest(), "dirty": dirty,
            "text": data.decode("utf-8").replace("\r\n", "\n")}


def end_of(frame, tool, args):
    """받아들여진 drive · back_up이 끝나는 자세(명령대로 갔을 때)와, 거기서 제자리에서 돌 수 있는지. 다른 도구는 (None, None)."""
    from fleet_core.agent_recovery import drive
    from fleet_core.agent_recovery.view import can_turn
    if tool not in (c.DRIVE, c.BACK_UP):
        return None, None
    end = frame.pose
    for leg in drive.parse(args["steps"] if tool == c.DRIVE else f"back {args['distance_m']}"):
        end = drive.place(end, drive.road(leg)[-1])
    return [round(v, 3) for v in end], can_turn(drive.standing(frame, end))


# ---- 묻기 ----
class Asker:
    """스레드마다 Advisor 하나(판단은 Advisor 안에서 한 번에 하나만 돈다)."""

    def __init__(self, args):
        self.args = args
        self._local = threading.local()
        self._all: list = []
        self.spent = 0.0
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
            "latency_raw_s": d.latency_s or wall,  # 시한 안 판정은 반올림 전 값으로
            "calls": d.calls, "input_tokens": d.input_tokens, "output_tokens": d.output_tokens,
            "cost_usd": round(d.cost_usd, 6),
        }
        rec["answer"] = answer_of(rec)
        rec["end"], rec["can_turn_after"] = end_of(frame, rec["tool"], rec["args"])
        return rec

    def ask_within(self, limit: float, *job) -> dict | None:
        """쓴 돈이 상한에 닿았으면 묻지 않는다(None). 이미 나간 물음은 마저 받으므로 물음 하나만큼 넘을 수 있다."""
        with self._lock:
            if limit > 0.0 and self.spent >= limit:
                return None
        rec = self.ask(*job)
        with self._lock:
            # 시한을 넘긴 물음의 요금은 답이 돌아온 뒤에야 알 수 있다: 넉넉히 잡아 센다
            self.spent += max(rec["cost_usd"], TIMEOUT_COST_USD if rec["answer"] == c.TIMEOUT else 0.0)
        return rec

    def close(self):
        for adv in self._all:
            adv.close()


# ---- 표 ----
def summarize(records: list, labels: dict, fake: bool, snaps: dict | None = None) -> dict:
    crit, scenes = labels["criteria"], labels["scenes"]
    snaps = snaps or {}
    limit = crit.get("in_time_s", IN_TIME_S)
    excluded = exclusions(snaps, labels)
    out = {}
    for scene in sorted({r["scene"] for r in records}):
        rs = [r for r in records if r["scene"] == scene]
        lab = {} if scene in excluded else scenes.get(scene, {})
        kinds = Counter(classify(r["answer"], lab, r.get("args"), snaps.get(scene)) for r in rs)
        lat = [r["latency_s"] for r in rs]
        in_time = sum(r["answer"] != c.TIMEOUT and _took(r) <= limit for r in rs)
        n = len(rs)
        ok_share = (kinds["good"] + kinds["acceptable"]) / n
        room = sum(bool(r.get("can_turn_after")) for r in rs) / n
        verdict = (n >= crit.get("min_asks", 1) and room >= lab.get("min_room_after_share", 0.0)
                   and ok_share >= crit["min_ok_share"] and kinds["bad"] <= crit["max_bad"] and in_time / n >= crit["min_in_time_share"])
        out[scene] = {
            "n": n, "answers": dict(Counter(r["answer"] for r in rs)),
            "good": kinds["good"], "acceptable": kinds["acceptable"], "bad": kinds["bad"], "other": kinds["other"],
            "ok_share": round(ok_share, 3), "bad_share": round(kinds["bad"] / n, 3),
            "timeouts": sum(r["answer"] == c.TIMEOUT for r in rs), "in_time_share": round(in_time / n, 3),
            "within": {f"{t:g}": sum(r["answer"] in c.TOOLS and _took(r) <= t for r in rs) for t in WITHIN_S},
            "latency_mean_s": round(statistics.mean(lat), 3), "latency_max_s": round(max(lat), 3),
            "rejected": sum(len(r["rejected"]) for r in rs),
            "first_try": sum(r["answer"] in c.TOOLS and not r["rejected"] for r in rs),
            "calls": sum(r["calls"] for r in rs), "cost_usd": round(sum(r["cost_usd"] for r in rs), 6),
            "room_after": sum(bool(r.get("can_turn_after")) for r in rs), "excluded": excluded.get(scene, ""),
            "pass": None if fake or scene in excluded else bool(verdict),
        }
    return out


def _took(rec: dict) -> float:
    return rec.get("latency_raw_s", rec["latency_s"])


def overall(summary: dict, labels: dict) -> bool | None:
    """기준 파일의 overall에 적힌 장면이 모두 합격했나. 적힌 것이 없거나 가짜 판이면 None."""
    names = labels.get("overall", [])
    passes = [summary[n]["pass"] if n in summary else False for n in names]
    return None if not names or None in passes else all(passes)


def table_md(summary: dict, meta: dict, skipped: dict) -> str:
    fake = meta["fake"]
    head = [f"# LLM 판단 시험 결과 ({meta['started']})", ""]
    if fake:
        head += [f"**{FAKE_LABEL}** — FakeModel(네트워크 없음)의 결정적 답이다. 배관(장면 → 상태 → Advisor → "
                 "도구 검사) 확인용이며 합격 판정을 하지 않는다.", ""]
    head += [f"- model: `{meta['model']}`{' (fake)' if fake else ''}, effort `{meta['effort']}`, "
             f"ask deadline {meta['timeout_s']} s (시한 안 기준은 {meta['in_time_s']:g} s 고정), repeat {meta['repeat']}, "
             f"workers {meta['workers']}",
             f"- commit: `{meta['commit']}`, labels: `{meta['labels']}` sha256 `{meta['labels_sha256']}`, "
             f"커밋 안 된 바뀜: {meta['labels_dirty']}, --allow-dirty: {meta['allow_dirty']}",
             f"- 비워서 보낸 상태 항목: {', '.join(meta['dropped']) or '없음'}, 더한 항목: {'around_m' if meta['around'] else '없음'}, 물은 수 {meta['asked']}/{meta['planned']}", ""]
    rows = ["| 장면 | 답(도구: 수) | 좋음 | 괜찮음 | 나쁨 | 기타 | 좋음+괜찮음 | 나쁨 비율 | 시한 넘김 | "
            f"시한 안 | {' · '.join(f'{t:g} s' for t in WITHIN_S)} 안에 온 답 | 지연 평균/최대 s | 돌 자리 | 첫 답 통과 | 거절 | 호출 | 비용 $ | 판정 |",
            "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for scene, s in summary.items():
        answers = ", ".join(f"{k}: {v}" for k, v in sorted(s["answers"].items()))
        verdict = (s["excluded"] if s["excluded"] else "가짜: 판정 안 함" if s["pass"] is None
                   else ("합격" if s["pass"] else "불합격"))
        rows.append(f"| {scene} | {answers} | {s['good']} | {s['acceptable']} | {s['bad']} | {s['other']} | "
                    f"{s['ok_share']:.0%} | {s['bad_share']:.0%} | {s['timeouts']} | {s['in_time_share']:.0%} | "
                    f"{' · '.join(str(v) for v in s['within'].values())} | "
                    f"{s['latency_mean_s']:.2f}/{s['latency_max_s']:.2f} | {s['room_after']} | {s['first_try']} | {s['rejected']} | {s['calls']} | "
                    f"{s['cost_usd']:.4f} | {verdict} |")
    tail = [""] if meta.get("overall") is None else ["", f"전체 판정: **{'합격' if meta['overall'] else '불합격'}**"]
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
    head = _git("rev-parse", "--short=9", "HEAD")
    if head:
        return head.decode("utf-8", "replace").strip()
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
    ap.add_argument("--drop", nargs="*", default=[], help="snapshot keys sent as empty lists, e.g. moves (recorded)")
    ap.add_argument("--around", action="store_true", help="add around_m to the snapshot and the prompt (around.py, this test only)")
    ap.add_argument("--max-cost", type=float, default=0.0, help="stop asking once this many dollars are spent (0 = off)")
    ap.add_argument("--fake", action="store_true", help="FakeModel, no network (가짜 응답: 성능 아님)")
    ap.add_argument("--labels", default=str(LABELS_MD))
    ap.add_argument("--allow-dirty", action="store_true", help="labels file with uncommitted changes (recorded)")
    ap.add_argument("--env-dir", default=str(ROOT), help="folder that holds .env (the key is never printed)")
    ap.add_argument("--out", default="")
    args = ap.parse_args(argv)
    if args.max_cost > 0.0 and not args.fake:
        from fleet_core.agent_recovery.advisor import PRICES
        if args.workers != 1 or args.model not in PRICES:
            ap.error("--max-cost needs --workers 1 and a model with a known price")

    if not args.fake:
        from fleet_core.agent_recovery.advisor import load_env
        if not load_env(Path(args.env_dir).expanduser()):
            print(NO_KEY)
            return 1
    state = labels_state(Path(args.labels))
    if state["dirty"] is not False and not args.allow_dirty:
        print(f"labels file {args.labels} has uncommitted changes or is not committed "
              f"(dirty={state['dirty']}); commit it first or pass --allow-dirty")
        return 2
    labels = parse_labels(state["text"], args.labels)  # 검사한 바이트 그대로
    started = time.strftime("%Y-%m-%d %H:%M:%S")
    tag = "fake" if args.fake else args.model
    out = Path(args.out) if args.out else ROOT / "results/2026-12-23/agent_drive_judge" / \
        f"{tag}_r{args.repeat}_{time.strftime('%Y%m%d-%H%M%S')}"
    (out / "snapshots").mkdir(parents=True, exist_ok=True)

    if args.around:
        import around
        around.explain()
    frames, skipped, snaps = {}, {}, {}
    for name in args.scenes:
        built, frame, snap = scenes.capture(name)
        if frame is None:
            skipped[name] = ("관제가 에이전트를 부르지 않음(청소 로봇은 맡지 않는다)" if not built.spec.expect_trigger
                             else "장면이 AGENT_TRIGGER에 닿지 않음")
            continue
        snap = {**snap, **{key: [] for key in args.drop}}
        if args.around:
            snap["around_m"] = around.around(frame.near)
        frames[name] = (frame, snap)
        snaps[name] = snap
        (out / "snapshots" / f"{name}.json").write_text(
            json.dumps(snap, ensure_ascii=False, indent=1, sort_keys=True, default=str) + "\n", encoding="utf-8")
        print(f"{name}: trigger {snap['trigger']} at t={built.world.now:.1f} s", flush=True)

    for scene, other in (labels.get("same_input") or {}).items():  # 견줄 장면이 이번 판에 없으면 상태만 잡는다
        if scene in snaps and other not in snaps:
            snaps[other] = scenes.capture(other)[2]
    for scene, why in exclusions(snaps, labels).items():
        print(f"{scene}: {why}", flush=True)

    jobs = [(name, i) for i in range(args.repeat) for name in frames]
    asker = Asker(args)
    records = []
    try:
        with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
            futs = [pool.submit(asker.ask_within, args.max_cost, name, i, *frames[name]) for name, i in jobs]
            with (out / "asks.jsonl").open("w", encoding="utf-8") as f:
                for fut in futs:
                    rec = fut.result()
                    if rec is None:
                        continue  # 돈의 상한에 걸려 묻지 않았다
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
            "in_time_s": labels["criteria"].get("in_time_s", IN_TIME_S), "scenes": args.scenes, "dropped": args.drop,
            "around": args.around, "asked": len(records),
            "planned": len(jobs), "commit": git_sha(),
            "labels": str(Path(args.labels).resolve().relative_to(ROOT))
            if Path(args.labels).resolve().is_relative_to(ROOT) else args.labels,
            "labels_sha256": state["sha256"], "labels_dirty": state["dirty"], "allow_dirty": args.allow_dirty}
    summary = summarize(records, labels, args.fake, snaps)
    meta["overall"] = overall(summary, labels)
    (out / "summary.json").write_text(json.dumps({"meta": meta, "skipped": skipped, "scenes": summary},
                                                 ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    md = table_md(summary, meta, skipped)
    (out / "table.md").write_text(md, encoding="utf-8")
    print(md)
    print(f"written {out.relative_to(ROOT) if out.is_relative_to(ROOT) else out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
