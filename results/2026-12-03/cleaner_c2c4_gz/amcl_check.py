"""셋째 후보 amcl에서 따로 적는 값(11.8.16): TF 외삽 경고 수, AMCL 갱신 수, nav2 컨테이너 CPU.

사용: python3 amcl_check.py <판 폴더>...   판마다 JSON 한 줄. 분석이 실패한 판이 있으면 끝 코드 1.
  - extrapolation_lines: launch.log에서 extrapolation이 든 줄 수(대소문자 가리지 않음), _pode3은 그 가운데 pode3가 든 줄.
  - amcl_updates: bag의 /pode3/amcl_pose 수. amcl_period_mean_s는 header 시각(시뮬 시간)의 평균 간격.
  - nav2_cpu_pct: run_1203c.sh가 남긴 nav2_cpu.txt(CPU 시간 s, 산 시간 s)의 비. PC 값이라 Pi 판정에는 쓰지 않는다.
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import stub_split as S  # noqa: E402

A = S.A
TOPIC = "/pode3/amcl_pose"


def check(run: Path) -> dict:
    out = {"run": run.name}
    lines = (run / "launch.log").read_text(encoding="utf-8", errors="replace").splitlines()
    hits = [ln for ln in lines if "extrapolation" in ln.lower()]
    out["extrapolation_lines"] = len(hits)
    out["extrapolation_lines_pode3"] = sum("pode3" in ln for ln in hits)
    poses = A.read_bag(run / "bag", [TOPIC])[TOPIC]
    out["amcl_updates"] = len(poses)
    stamps = sorted(S.stamp(m) for _, m in poses)
    out["amcl_period_mean_s"] = (round((stamps[-1] - stamps[0]) / (len(stamps) - 1), 3)
                                 if len(stamps) > 1 else None)
    cpu = run / "nav2_cpu.txt"
    out["nav2_cpu_pct"] = None
    if cpu.exists():
        used, lived = (float(v) for v in cpu.read_text().split()[:2])
        out["nav2_cpu_pct"] = round(100.0 * used / lived, 1) if lived > 0 else None
    return out


if __name__ == "__main__":
    failed = 0
    for arg in sys.argv[1:]:
        try:
            print(json.dumps(check(Path(arg)), ensure_ascii=False))
        except Exception as ex:
            failed = 1
            print(json.dumps({"run": Path(arg).name, "error": f"{type(ex).__name__}: {ex}"}, ensure_ascii=False))
            print(f"{arg}: {type(ex).__name__}: {ex}", file=sys.stderr)
    sys.exit(failed)
