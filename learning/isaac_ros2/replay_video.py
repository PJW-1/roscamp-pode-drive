"""끝난 판의 기록(truth.csv)을 Isaac Sim에서 다시 그려 설명이 붙은 영상으로 만든다.

판을 도는 동안 찍지 않는다: 그리는 시간 때문에 시뮬이 실제보다 느려질 수 있다. 여기서는 물리를 돌리지 않고
저장된 자세로 로봇을 놓고 한 장씩 그린다. 그래서 바퀴는 돌지 않는다.

    render  <판 폴더>   Isaac venv의 python으로, GPU 잠금 아래에서. <판 폴더>/replay/에 그림을 쌓는다
    caption <판 폴더>   보통 python으로(PIL, ffmpeg). GPU를 쓰지 않는다. <판 폴더>/replay.mp4
"""

import argparse
import bisect
import csv
import json
import math
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import arena_map

FPS = 10
WIDE, NEAR = (1240, 800), (620, 480)
FRONT_WALL = "wall_south"
BEFORE_S, AFTER_S, HOLD_S = 6.0, 8.0, 3.0  # 막히기 전, 풀린 뒤, 마지막 장을 멈춰 두는 시간
W, H, INK, SOFT, PAPER = 1920, 1080, "#1b2430", "#5f6b7a", "#f4f5f7"
BLUE, RED, AMBER, GREEN = "#1f6fd6", "#c62828", "#b26a00", "#1b7f3b"


def read_run(folder: Path) -> SimpleNamespace:
    with (folder / "truth.csv").open(newline="") as f:
        rows = [tuple(map(float, r[:4])) for r in list(csv.reader(f))[1:]]
    made = json.loads((folder / "bridge.json").read_text(encoding="utf-8"))
    agent = folder / "agent.json"
    return SimpleNamespace(rows=rows, made=made, agent=json.loads(agent.read_text(encoding="utf-8")) if agent.exists() else None)


def check(made: dict, agent: dict | None) -> None:
    """막힌 자리로 옮겨졌고(fault.py) 판정까지 끝난 판만 그린다. 아니면 까닭을 말하고 멈춘다."""
    if made["arena"] not in arena_map.LAYOUTS:
        raise SystemExit(f"cannot draw arena {made['arena']!r}")
    if not agent or not (made.get("fault") or {}).get("placed_at"):
        raise SystemExit("only a run with a placed robot (--fault) and an agent.json can be drawn")
    if agent.get("stuck_s") is None or "contacts" not in agent:
        raise SystemExit("agent.json does not say when the robot was stuck or what it touched")


def end_of_story(agent: dict) -> tuple[float, bool]:
    """(풀리거나 격리된 시각, 풀렸는가). 둘 다 아니면 (inf, False)."""
    if agent.get("solve_s") is not None:
        return agent["stuck_s"] + agent["solve_s"], True
    return next((e["t"] for e in agent["events"] if e["code"] == "ROBOT_ISOLATED"), math.inf), False


def frame_times(rows, agent: dict, held: float) -> list[float]:
    """그릴 시각들: 막히기 조금 전부터 풀린 조금 뒤까지."""
    begin, end = max(rows[0][0], held - BEFORE_S), min(rows[-1][0], end_of_story(agent)[0] + AFTER_S)
    return [begin + k / FPS for k in range(int((end - begin) * FPS) + 1)]


def pose_at(rows, t: float):
    """t에 가장 가까운 참 자세 (x, y, yaw)."""
    i = bisect.bisect_left(rows, (t,))
    return min(rows[max(i - 1, 0) : i + 1], key=lambda r: abs(r[0] - t))[1:4]


def tool_name(tool: dict) -> str:
    args = tool["args"]
    if isinstance(args, str):
        args = json.loads(args.replace("'", '"')) if args else {}
    if tool["tool"] == "back_up":
        return f"뒤로 {args['distance_m'] * 100:.0f} cm"
    return {"relocalize": "위치 다시 잡기", "wait": "기다리기"}.get(tool["tool"], tool["tool"])


def who(agent: dict, tool: dict) -> str:
    if "hand_plan" in agent:
        return "사람이 미리 정해 둔 행동이다. 에이전트가 고른 것이 아니다"
    return "가짜 모델이 고른 행동이다. 에이전트의 성능이 아니다" if tool["source"] == "fake" else "에이전트가 고른 행동이다"


def phases(agent: dict, fault: dict) -> list[tuple[float, str, str, str]]:
    """(시작 시각, 색, 큰 글씨, 설명)을 시간 차례로."""
    off = math.dist(fault["spot"][:2], fault["told"][:2]) * 100
    fail = next((e["t"] for e in agent["events"] if e["t"] >= fault["placed_at"] and "NAV_ABORTED" in e["code"] + e["detail"]), None)
    failed = "" if fail is None else f". {fail - fault['placed_at']:.1f}초 뒤 이동이 실패했다고 관제에 보고됐다"
    out = [(-math.inf, BLUE, "달리는 중", "칸에서 나와 목표로 간다"),
           (fault["placed_at"], RED, "막힘", f"시험을 위해 막힌 자리로 옮기고 위치를 {off:.1f} cm 틀리게 알려 줬다{failed}")]
    done, ok = end_of_story(agent)
    out += [(a["t"], AMBER, tool_name(a), who(agent, a)) for a in agent["tools"] if a["t"] < done]
    if ok:
        n = sum(c["t"] <= done for c in agent["contacts"])
        touch = f"닿은 곳 {n}번" if n else "닿은 곳 없음"
        out.append((done, GREEN, "풀림", f"막힌 뒤 {agent['solve_s']:.1f}초 만에 벗어나 다시 목표로 간다. {touch}"))
    elif done < math.inf:
        out.append((done, RED, "못 풂", f"막힌 뒤 {done - agent['stuck_s']:.1f}초 만에 관제가 로봇을 격리했다. 사람이 풀어야 한다"))
    return sorted(out, key=lambda p: p[0])


def touched(agent: dict, t: float) -> str:
    """t까지 닿은 횟수와 닿은 것. 없으면 빈 글."""
    what = [c["what"] for c in sorted(agent["contacts"], key=lambda c: c["t"]) if c["t"] <= t]
    return f"닿음 {len(what)}번: {', '.join(dict.fromkeys(what))}" if what else ""


# ---- Isaac에서 그리기 ----
def render(folder: Path) -> int:
    run = read_run(folder)
    check(run.made, run.agent)
    times = frame_times(run.rows, run.agent, run.made["fault"]["held_at"])
    out = folder / "replay"
    out.mkdir()  # 있으면 멈춘다: 앞 그림과 섞이지 않게
    from isaacsim import SimulationApp

    app, code = SimulationApp({"headless": True}), 1
    try:
        import cv2
        import omni.replicator.core as rep
        import omni.usd
        import robot_bridge as rb
        from pxr import Gf, UsdGeom

        rb.build_stage(SimpleNamespace(arena=run.made["arena"], box=list(run.made["boxes"].values()), start=run.made["start"]))
        stage = omni.usd.get_context().get_stage()
        for prim in stage.GetPrimAtPath("/World/Arena").GetChildren():
            if prim.GetName().startswith("shelf"):
                UsdGeom.Cube(prim).GetDisplayColorAttr().Set([Gf.Vec3f(0.62, 0.42, 0.22)])
            if prim.GetName() == FRONT_WALL:  # 카메라 앞을 가린다. 물리를 돌리지 않으므로 결과와 상관없다
                UsdGeom.Imageable(prim).MakeInvisible()
        body = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(rb.BODY)).ExtractTranslation()
        if math.dist(body[:2], run.made["start"][:2]) > 1e-4:  # 기록은 몸의 자세이고 우리는 로봇 전체를 옮긴다
            raise RuntimeError(f"the body is not at the robot origin: {body}")
        place = UsdGeom.XformCommonAPI(stage.GetPrimAtPath(rb.ROBOT))

        def camera(name, focal):
            cam = UsdGeom.Camera.Define(stage, f"/World/{name}")
            cam.CreateFocalLengthAttr(focal)
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
            return cam.AddTransformOp()

        def look(op, eye, at):
            op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*at), Gf.Vec3d(0, 0, 1)).GetInverse())

        wide, near = camera("WideCam", 18.0), camera("NearCam", 20.0)
        look(wide, (0.99, -0.72, 1.55), (0.99, 0.40, 0.0))
        shots = []
        for name, size in (("WideCam", WIDE), ("NearCam", NEAR)):
            rgb = rep.AnnotatorRegistry.get_annotator("rgb")
            rgb.attach(rep.create.render_product(f"/World/{name}", size))
            shots.append((name[:4].lower(), rgb))
        rep.orchestrator.set_capture_on_play(False)
        for k, t in enumerate([times[0]] * 20 + times):  # 앞의 20장은 빛이 자리 잡게 버린다
            x, y, yaw = pose_at(run.rows, t)
            place.SetTranslate(Gf.Vec3d(x, y, 0.002))
            place.SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(yaw)))
            look(near, (x, y - 0.38, 0.55), (x, y, 0.02))
            rep.orchestrator.step(rt_subframes=2)
            for name, rgb in shots:
                picture = rgb.get_data()
                if not picture.size:
                    raise RuntimeError(f"empty picture {k} from {name}")
                if k >= 20:
                    cv2.imwrite(str(out / f"{name}_{k - 20:05d}.jpg"), cv2.cvtColor(picture, cv2.COLOR_RGBA2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
        (out / "times.json").write_text(json.dumps(times), encoding="utf-8")
        print(f"[replay_video] {len(times)} frames, {times[0]:.1f} .. {times[-1]:.1f} s", flush=True)
        code = 0
    except Exception:
        import traceback

        traceback.print_exc()
    app.close(exit_code=code)
    return code


# ---- 설명 붙이기 ----
def believed(folder: Path, robot: str) -> list[tuple]:
    """관제가 받은 로봇 자리 (t, x, y, yaw)."""
    out = []
    with (folder / "fleet_record.jsonl").open(encoding="utf-8") as f:
        for e in map(json.loads, f):
            if e.get("in") == "on_robot_state" and e["args"][0] == robot:
                out.append((e["t"], *e["args"][1:4]))
    return out


def caption(folder: Path, out: Path) -> int:
    from PIL import Image, ImageDraw, ImageFont

    run = read_run(folder)
    check(run.made, run.agent)
    times = json.loads((folder / "replay" / "times.json").read_text())
    said, steps = believed(folder, run.made["ns"]), phases(run.agent, run.made["fault"])
    boxes, scale = arena_map.boxes(run.made["arena"]), 255.0  # px/m, 작은 지도

    def font(size, bold=False):
        return ImageFont.truetype(f"C:/Windows/Fonts/{'malgunbd' if bold else 'malgun'}.ttf", size)

    fonts = {k: font(*k) for k in ((40, True), (30, True), (24, False), (20, False), (76, True), (32, False))}

    def picture(k: int):
        t = times[k]
        im = Image.new("RGB", (W, H), PAPER)
        d = ImageDraw.Draw(im)
        d.rectangle((0, 0, W, 84), fill=INK)
        d.text((30, 42), "막힌 로봇 풀기 (Isaac Sim, 로봇 1대)", font=fonts[40, True], fill="#ffffff", anchor="lm")
        d.text((W - 30, 42), f"시각 {t:.1f}초", font=fonts[40, True], fill="#ffffff", anchor="rm")
        im.paste(Image.open(folder / "replay" / f"wide_{k:05d}.jpg"), (20, 100))
        im.paste(Image.open(folder / "replay" / f"near_{k:05d}.jpg"), (1280, 100))
        d.text((30, 890), "기록한 자세를 Isaac에서 다시 그린 그림. 앞쪽 벽은 보이게 하려고 그림에서만 지웠다", font=fonts[20, False], fill="#ffffff",
               stroke_width=2, stroke_fill=INK, anchor="ls")
        if touch := touched(run.agent, t):
            d.rounded_rectangle((36, 116, 66 + d.textlength(touch, font=fonts[30, True]), 176), 8, fill=RED)
            d.text((51, 146), touch, font=fonts[30, True], fill="#ffffff", anchor="lm")
        d.text((1290, 110), "로봇 가까이", font=fonts[24, False], fill="#ffffff", stroke_width=2, stroke_fill=INK)
        x0, y0 = 1280 + 58, 882  # 작은 지도의 (0, 0)

        def px(x, y):
            return x0 + x * scale, y0 - y * scale

        d.rectangle((1280, 590, 1900, 900), fill="#ffffff", outline="#cfd5dd", width=2)
        for group, color in ((boxes, "#9aa4b2"), (run.made["boxes"], AMBER)):  # 경기장, --box로 더한 상자
            for x1, y1, x2, y2, _ in group.values():
                d.rectangle((*px(x1, y2), *px(x2, y1)), fill=color)
        path = [px(*r[1:3]) for r in run.rows if times[0] <= r[0] <= t]
        for a, b in zip(path, path[1:], strict=False):
            if math.dist(a, b) < 20:  # 옮겨 놓은 순간은 잇지 않는다
                d.line((a, b), fill=BLUE, width=3)

        def body(pose, **kw):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            corners = ((0.0387, 0.047), (0.0387, -0.047), (-0.0745, -0.047), (-0.0745, 0.047))
            d.polygon([px(pose[0] + c * u - s * v, pose[1] + s * u + c * v) for u, v in corners], **kw)

        body(pose_at(run.rows, t), fill=INK)
        now = [r for r in said if r[0] <= t]
        if now:
            body(now[-1][1:], outline=RED, width=3)
        d.text((1590, 604), "검정: 실제 자리   빨간 테두리: 관제가 믿는 자리", font=fonts[20, False], fill=SOFT, anchor="mm")
        _, color, big, small = [p for p in steps if p[0] <= t][-1]
        d.rounded_rectangle((20, 920, 1900, 1062), 12, fill=color)
        d.text((60, 991), big, font=fonts[76, True], fill="#ffffff", anchor="lm")
        d.text((60 + d.textlength(big, font=fonts[76, True]) + 50, 995), small, font=fonts[32, False], fill="#ffffff", anchor="lm")
        return im

    enc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                            "-c:v", "libx264", "-crf", "20", "-threads", "2", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)],
                           stdin=subprocess.PIPE)
    for k in range(len(times)):
        data = picture(k).tobytes()
        for _ in range(1 if k < len(times) - 1 else round(HOLD_S * FPS)):
            enc.stdin.write(data)
    enc.stdin.close()
    return enc.wait()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=("render", "caption"))
    p.add_argument("folder", type=Path)
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    sys.argv[1:] = []  # SimulationApp이 우리 인자를 읽지 않게
    sys.exit(render(a.folder) if a.what == "render" else caption(a.folder, a.out or a.folder / "replay.mp4"))
