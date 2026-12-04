"""g0_analyze 시험: 반올림 전 값으로 문턱 비교, 모르는 실시간 비는 실패, 구간 이름 확인."""
import json, os, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
NAMES = [f"oe3_to_{g}_FollowPathMPPI_G_{i}.json" for g in ("e3", "oout") for i in range(3)]


def make(root, cell, rtf=1.0, wall=10.0, names=NAMES, comp=1.0, zero_wall=()):
    d = os.path.join(root, cell, "legs")
    os.makedirs(d, exist_ok=True)
    for n in names:
        w = 0.0 if n in zero_wall else wall
        leg = {"t_start": 0.0, "t_end": wall * rtf, "wall_s": w, "status": "SUCCEEDED",
               "compute": [[0.1 * k, "FollowPathMPPI_G", comp] for k in range(20)]}
        json.dump(leg, open(os.path.join(d, n), "w", encoding="utf-8"))


def run(root):
    out = subprocess.run([sys.executable, os.path.join(HERE, "g0_analyze.py"), root],
                         capture_output=True, text=True, check=True).stdout
    return json.load(open(os.path.join(root, "g0_summary.json"), encoding="utf-8"))["verdict"]


def test_ok():
    with tempfile.TemporaryDirectory() as r:
        for c in ("C0_alone", "C1_pairA", "C1_pairB"):
            make(r, c)
        assert run(r)["verdict"] == "2개 가능"


def test_rtf_just_below_threshold_fails():
    with tempfile.TemporaryDirectory() as r:
        make(r, "C0_alone"); make(r, "C1_pairA", rtf=0.94996); make(r, "C1_pairB")
        assert run(r)["verdict"] == "2개 불가"


def test_unknown_rtf_fails():
    with tempfile.TemporaryDirectory() as r:
        # 정렬 뒤 마지막 구간 하나만 모름: min()이 NaN을 건너뛰는 자리
        make(r, "C0_alone"); make(r, "C1_pairA", zero_wall=(sorted(NAMES)[-1],)); make(r, "C1_pairB")
        v = run(r)
        assert v["c1_rtf"] is False and v["verdict"] != "2개 가능"


def test_wrong_leg_names_cannot_judge():
    with tempfile.TemporaryDirectory() as r:
        make(r, "C0_alone"); make(r, "C1_pairB")
        bad = NAMES[:5] + ["oe3_to_e3_FollowPathMPPI_G_3.json"]
        make(r, "C1_pairA", names=bad)
        assert run(r)["verdict"] == "판정 못 함"


def test_p95_over_ratio_fails():
    with tempfile.TemporaryDirectory() as r:
        make(r, "C0_alone"); make(r, "C1_pairA", comp=1.2); make(r, "C1_pairB")
        assert run(r)["verdict"] == "2개 불가"


if __name__ == "__main__":
    for k, f in list(globals().items()):
        if k.startswith("test_"):
            f(); print("ok", k)
