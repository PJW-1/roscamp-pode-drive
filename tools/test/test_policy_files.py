"""RL 정책이 저장소만으로 도는지 확인한다: 명세와 onnx가 함께 있고, onnx가 git에 올라 있고,
parity 시험과 RL 설정 파일이 정책 폴더와 맞는다."""
import json
import re
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
POLICIES = REPO / "pode" / "pode_rl_controller" / "policies"
OVERRIDES = REPO / "sim" / "fleet_gz_sim" / "nav_overrides"
DEFAULT_POLICY = "store_arena_demohistsym"


def _names():
    return sorted(p.name for p in POLICIES.iterdir() if p.is_dir())


def test_every_policy_folder_has_its_spec_and_onnx():
    """정책 폴더마다 policy_spec.json과 policy.onnx가 둘 다 있다. 하나만 있으면 다른 PC에서 못 돈다."""
    assert DEFAULT_POLICY in _names()
    for name in _names():
        assert (POLICIES / name / "policy_spec.json").is_file(), name
        assert (POLICIES / name / "policy.onnx").stat().st_size > 1000, name


def test_every_policy_onnx_is_tracked_by_git():
    """.gitignore의 *.onnx 예외가 정책 폴더 전부에 걸려 onnx가 커밋된다."""
    if not (REPO / ".git").exists():
        pytest.skip("git 작업본이 아니다(복사본)")
    out = subprocess.run(["git", "ls-files", "pode/pode_rl_controller/policies"], cwd=REPO,
                         capture_output=True, text=True, check=True).stdout.split()
    for name in _names():
        assert f"pode/pode_rl_controller/policies/{name}/policy.onnx" in out, name


def test_the_parity_test_covers_every_policy_folder():
    """CMake의 parity 시험이 정책 폴더와 같아야 C++ 추론 비교가 돈다."""
    text = (REPO / "pode" / "pode_rl_controller" / "CMakeLists.txt").read_text(encoding="utf-8")
    assert re.search(r"set\(policy ([^)]*)\)", text).group(1).split() == _names()


def test_the_onnx_input_and_output_match_the_spec():
    """onnx의 입력 칸 수와 출력 칸 수가 명세의 obs_dim, act_dim과 같다."""
    onnx = pytest.importorskip("onnx")
    for name in _names():
        spec = json.loads((POLICIES / name / "policy_spec.json").read_text(encoding="utf-8"))
        graph = onnx.load(str(POLICIES / name / "policy.onnx")).graph
        dims = [[d.dim_value for d in v.type.tensor_type.shape.dim]
                for v in (graph.input[0], graph.output[0])]
        assert dims == [[1, spec["obs_dim"]], [1, spec["act_dim"]]], name


def test_the_override_file_names_a_policy_in_the_repo():
    data = yaml.safe_load((OVERRIDES / "follow_path_rl_demohistsym.yaml").read_text(encoding="utf-8"))
    ctl = data["controller_server"]["ros__parameters"]
    assert {ctl[name]["policy"] for name in ("FollowPathRL", "FollowPathRLAlone")} == {DEFAULT_POLICY}
