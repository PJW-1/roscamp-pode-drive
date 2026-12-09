"""실물 launch 기록 판정(start_judge.py): G12 켜는 순서와 G11 시작 자리 확인 줄을 가짜 기록으로 본다."""
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
JUDGE = ROOT / "tools" / "real_pode" / "start_judge.py"
ENV = dict(os.environ, PYTHONIOENCODING="utf-8")  # Windows에서도 한글 출력을 utf-8로

FSM = "[pode_fsm_node-11] [INFO] [1765330000.1] [{ns}.pode_fsm]: "
FSM_W = "[pode_fsm_node-11] [WARN] [1765330000.2] [{ns}.pode_fsm]: "
LAUNCH = "[INFO] [StartAfterServer]: "
LAUNCH_W = "[WARNING] [StartAfterServer]: "


def g12_ok(ns="pode2", up="21.4"):
    return [
        LAUNCH_W + f"/{ns}/compute_path_keep or /{ns}/lifecycle_manager_navigation/manage_nodes is not up after 5 s,"
                   f" /{ns}/lifecycle_manager_navigation waits",
        LAUNCH + f"/{ns}/compute_path_keep is up after {up} s, starting /{ns}/lifecycle_manager_navigation",
        LAUNCH + f"/{ns}/lifecycle_manager_navigation startup succeeded",
    ]


def check_on(ns="pode2"):
    return FSM.format(ns=ns) + ("start pose check on: stays LOCALIZING until the scan matches the map "
                                "(threshold 0.60, recover True, slots P-1(0.12, 0.10), P-2(0.38, 0.10), P-3(0.64, 0.10))")


def trusted(x, y, deg, ns="pode2", score="0.83"):
    return FSM.format(ns=ns) + f"start pose trusted: score {score} over 140 beams at ({x}, {y}, {deg} deg)"


def suspect(x, y, deg, ns="pode2"):
    return FSM_W.format(ns=ns) + (f"START_POSE_SUSPECT score=0.31<0.60 at ({x}, {y}, {deg} deg); "
                                  "stays LOCALIZING, no goals")


def recovery(slot, ns="pode2"):
    return FSM_W.format(ns=ns) + (f"start pose recovery: AMCL set to {slot} (0.64, 0.10, 90 deg), "
                                  f"best {slot} (P-1=0.20 P-2=0.25 P-3=0.88)")


def recovered(ns="pode2"):
    return FSM.format(ns=ns) + "START_POSE_RECOVERED score=0.85 at (0.64, 0.10, 90 deg)"


def run(tmp_path, lines, *args):
    log = tmp_path / "launch_101010.log"
    log.write_text("\n".join(lines) + "\n", encoding="utf-8")
    p = subprocess.run([sys.executable, str(JUDGE), str(log), *args], capture_output=True, text=True,
                       encoding="utf-8", env=ENV)
    return p.returncode, p.stdout + p.stderr


def test_normal_start_passes_both(tmp_path):
    code, out = run(tmp_path, g12_ok() + [check_on(), trusted("0.12", "0.10", "90")], "--ns", "pode2", "--slot", "P-1")
    assert code == 0, out
    assert "G12 합격" in out and "21.4 s 뒤 보임" in out and "기다림 경고 1줄" in out
    assert "G11(normal) 합격" in out and "score 0.83" in out
    assert "== JUDGE ns=pode2 slot=P-1 mode=normal G12=합격 G11=합격 up_after_s=21.4 score=0.83 log=" in out


def test_colour_codes_are_ignored(tmp_path):
    lines = ["\x1b[32m" + ln + "\x1b[0m" for ln in g12_ok() + [check_on(), trusted("0.12", "0.10", "90")]]
    code, out = run(tmp_path, lines, "--ns", "pode2", "--slot", "P-1")
    assert code == 0, out


def test_false_alarm_at_the_right_slot_fails_g11(tmp_path):
    lines = g12_ok() + [check_on(), suspect("0.12", "0.10", "90"), recovery("P-1"),
                        trusted("0.12", "0.10", "90"), recovered()]
    code, out = run(tmp_path, lines, "--ns", "pode2", "--slot", "P-1")
    assert code == 1, out
    assert "G11(normal) 불합격: 맞는 자리인데 의심이 났다(헛경보)" in out


def test_trusting_a_pose_away_from_the_slot_fails(tmp_path):
    code, out = run(tmp_path, g12_ok() + [check_on(), trusted("0.19", "0.10", "90")], "--ns", "pode2", "--slot", "P-1")
    assert code == 1 and "P-1이 아닌 자세를 믿음" in out, out
    code, out = run(tmp_path, g12_ok() + [check_on(), trusted("0.12", "0.10", "84")], "--ns", "pode2", "--slot", "P-1")
    assert code == 1, out


def test_yaw_wraps_around(tmp_path):
    code, out = run(tmp_path, g12_ok() + [check_on(), trusted("0.12", "0.10", "-270")], "--ns", "pode2", "--slot", "P-1")
    assert code == 0, out


def test_bringup_failure_marker_fails_g12(tmp_path):
    lines = g12_ok() + ["[bt_navigator-5] [ERROR] [1.0] [pode2.bt_navigator]: Error loading XML file: x"]
    code, out = run(tmp_path, lines + [check_on(), trusted("0.12", "0.10", "90")], "--ns", "pode2", "--slot", "P-1")
    assert code == 1 and "G12 불합격: 실패 표지: Error loading XML 1줄" in out, out


def test_stack_end_fails_g12(tmp_path):
    lines = g12_ok() + ["[INFO] [launch.user]: real_pode: a process ended, shutting everything down"]
    code, out = run(tmp_path, lines + [check_on(), trusted("0.12", "0.10", "90")], "--ns", "pode2", "--slot", "P-1")
    assert code == 1 and "스택이 끝남" in out, out


def test_missing_lines_are_unknown_not_pass(tmp_path):
    # startup succeeded 줄이 없다
    code, out = run(tmp_path, g12_ok()[:2] + [check_on(), trusted("0.12", "0.10", "90")], "--ns", "pode2", "--slot", "P-1")
    assert code == 3 and "G12 판정 못 함" in out, out
    # 시작 자리 확인이 꺼졌다(check on 줄 없음)
    code, out = run(tmp_path, g12_ok() + [trusted("0.12", "0.10", "90")], "--ns", "pode2", "--slot", "P-1")
    assert code == 3 and "G11(normal) 판정 못 함" in out, out
    # 아직 믿음 줄이 없다
    code, out = run(tmp_path, g12_ok() + [check_on()], "--ns", "pode2", "--slot", "P-1")
    assert code == 3, out


def test_other_robot_lines_do_not_count(tmp_path):
    lines = g12_ok(ns="pode1") + [check_on(), trusted("0.12", "0.10", "90")]
    code, out = run(tmp_path, lines, "--ns", "pode2", "--slot", "P-1")
    assert code == 3 and "G12 판정 못 함" in out, out


def test_swap_passes_on_suspect_recovery_trust_recovered(tmp_path):
    lines = g12_ok("pode3") + [check_on("pode3"), suspect("0.38", "0.10", "90", "pode3"), recovery("P-3", "pode3"),
                               trusted("0.64", "0.10", "90", "pode3"), recovered("pode3")]
    code, out = run(tmp_path, lines, "--ns", "pode3", "--slot", "P-3", "--swap")
    assert code == 0, out
    assert "G11(swap) 합격: START_POSE_SUSPECT → AMCL set to P-3" in out


def test_swap_to_the_wrong_slot_fails(tmp_path):
    lines = g12_ok("pode3") + [check_on("pode3"), suspect("0.38", "0.10", "90", "pode3"), recovery("P-1", "pode3"),
                               trusted("0.12", "0.10", "90", "pode3"), recovered("pode3")]
    code, out = run(tmp_path, lines, "--ns", "pode3", "--slot", "P-3", "--swap")
    assert code == 1 and "틀린 자리로 다시 놓음: AMCL set to P-1" in out, out


def test_swap_trusting_the_given_pose_fails(tmp_path):
    lines = g12_ok("pode3") + [check_on("pode3"), trusted("0.38", "0.10", "90", "pode3")]
    code, out = run(tmp_path, lines, "--ns", "pode3", "--slot", "P-3", "--swap")
    assert code == 1 and "의심 없이 시작 좌표를 믿음" in out, out


def test_swap_refused_fails_with_reason(tmp_path):
    refused = FSM_W.format(ns="pode3") + ("start pose recovery refused: ambiguous, margin 0.05 < 0.15 (P-1=0.70 P-2=0.40 "
                                          "P-3=0.75); stays stopped, operator must place it")
    lines = g12_ok("pode3") + [check_on("pode3"), suspect("0.38", "0.10", "90", "pode3"), refused]
    code, out = run(tmp_path, lines, "--ns", "pode3", "--slot", "P-3", "--swap")
    assert code == 1 and "다시 놓기 거절: ambiguous, margin 0.05 < 0.15" in out, out


def test_swap_without_recovered_line_fails(tmp_path):
    lines = g12_ok("pode3") + [check_on("pode3"), suspect("0.38", "0.10", "90", "pode3"), recovery("P-3", "pode3"),
                               trusted("0.64", "0.10", "90", "pode3")]
    code, out = run(tmp_path, lines, "--ns", "pode3", "--slot", "P-3", "--swap")
    assert code == 1 and "START_POSE_RECOVERED 줄이 없다" in out, out


def test_bad_arguments(tmp_path):
    code, out = run(tmp_path, [], "--ns", "pode2", "--slot", "P-9")
    assert code == 2, out
    p = subprocess.run([sys.executable, str(JUDGE), str(tmp_path / "none.log"), "--ns", "pode2", "--slot", "P-1"],
                       capture_output=True, text=True, encoding="utf-8", env=ENV)
    assert p.returncode == 2


def test_g12_startup_before_server_line_is_not_pass(tmp_path):
    lines = [g12_ok()[2], g12_ok()[1], check_on(), trusted("0.12", "0.10", "90")]
    code, out = run(tmp_path, lines, "--ns", "pode2", "--slot", "P-1")
    assert code != 0 and "G12 합격" not in out, out


def test_normal_any_trusted_off_slot_fails(tmp_path):
    lines = g12_ok() + [check_on(), trusted("0.12", "0.10", "90"), trusted("0.30", "0.10", "90")]
    code, out = run(tmp_path, lines, "--ns", "pode2", "--slot", "P-1")
    assert code == 1 and "P-1이 아닌 자세를 믿음" in out, out


def test_swap_recovery_before_suspect_is_not_pass(tmp_path):
    lines = g12_ok("pode3") + [check_on("pode3"), recovery("P-3", "pode3"), suspect("0.38", "0.10", "90", "pode3"),
                               recovered("pode3"), trusted("0.64", "0.10", "90", "pode3")]
    code, out = run(tmp_path, lines, "--ns", "pode3", "--slot", "P-3", "--swap")
    assert code != 0 and "G11(swap) 합격" not in out, out


def test_swap_recovered_before_trusted_is_not_pass(tmp_path):
    lines = g12_ok("pode3") + [check_on("pode3"), suspect("0.38", "0.10", "90", "pode3"), recovery("P-3", "pode3"),
                               recovered("pode3"), trusted("0.64", "0.10", "90", "pode3")]
    code, out = run(tmp_path, lines, "--ns", "pode3", "--slot", "P-3", "--swap")
    assert code != 0 and "G11(swap) 합격" not in out, out
