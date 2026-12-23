"""band_imitation.py (띠 규칙을 선생으로 따라 배우기) 시험. TensorDict, rsl_rl 이 필요해 Isaac 가상환경
인터프리터로만 돈다 (없으면 건너뜀)."""

import json
import os
import subprocess
import sys
from types import SimpleNamespace

import pytest
import torch

td = pytest.importorskip("tensordict")
pytest.importorskip("rsl_rl")
from rsl_rl.models import MLPModel  # noqa: E402
from rsl_rl.storage import RolloutStorage  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "goal_reach"))
import band_imitation as bi  # noqa: E402
import task_spec as ts  # noqa: E402

T, N, D = 8, 64, 4
CAP = 0.12


def make(iterations=60, seed=0, **kw):
    """관측 첫 칸 > 0.8 이면 선생이 세우는 가짜 환경."""
    torch.manual_seed(seed)
    obs = observe()
    groups = {"actor": ["policy"], "critic": ["policy"]}
    actor = MLPModel(obs, groups, "actor", 2, hidden_dims=[32, 32], obs_normalization=True,
                     distribution_cfg={"class_name": "GaussianDistribution", "init_std": 0.2})
    critic = MLPModel(obs, groups, "critic", 1, hidden_dims=[32, 32], obs_normalization=True)
    env = SimpleNamespace(front_blocked=torch.zeros(N, dtype=torch.bool), v_cap=torch.full((N,), CAP), cap_active=True)
    alg = bi.BandImitation(actor, critic, RolloutStorage("rl", N, T, obs, [2]), num_learning_epochs=5, num_mini_batches=4,
                           learning_rate=3e-3, device="cpu", **kw)
    alg.start(env, iterations)
    return alg, env


def observe():
    return td.TensorDict({"policy": 2 * torch.rand(N, D) - 1}, batch_size=[N])


def rollout(alg, env, v_cap=None):
    """러너와 같은 차례: act, env.step (규칙이 그 스텝의 상태로 판단), process_env_step."""
    seen, obs = [], observe()
    with torch.inference_mode():
        for _ in range(T):
            action = alg.act(obs)
            env.front_blocked = obs["policy"][:, 0] > 0.8
            if v_cap is not None:
                env.v_cap = v_cap()  # 이 스텝에서 끝난 env 는 상한을 새로 뽑음
            seen.append((obs["policy"].clone(), action.clone(), env.front_blocked.clone()))
            obs = observe()
            alg.process_env_step(obs, torch.zeros(N), torch.zeros(N, dtype=torch.long), {})
        alg.compute_returns(obs)
    return seen


def errors(alg, env):
    """새 롤아웃에서 (세우는 스텝의 오차, 나머지 스텝의 오차)."""
    rollout(alg, env)
    mean = alg._raw_actor(alg.storage.observations.flatten(0, 1))
    _, held, free = bi.imitation_loss(mean, alg.answer.flatten(0, 1), alg.hold.flatten())
    alg.storage.clear()
    return held.item(), free.item()


def test_the_answer_is_a_real_stop_where_the_rule_holds_and_the_start_policy_elsewhere():
    alg, env = make()
    seen = rollout(alg, env)
    for t, (obs, _, hold) in enumerate(seen):
        want = alg.teacher(td.TensorDict({"policy": obs}, batch_size=[N])).detach()
        assert torch.equal(alg.hold[t], hold)
        assert torch.allclose(alg.answer[t][~hold], want[~hold])
        v_w = ts.action_to_target(alg.answer[t][hold], v_cap=torch.full((int(hold.sum()),), CAP))
        assert hold.any() and torch.allclose(v_w, torch.zeros_like(v_w), atol=1e-6)


def test_the_stop_uses_the_speed_cap_the_policy_saw_not_the_one_drawn_at_the_reset():
    alg, env = make()
    env.v_cap = torch.full((N,), 0.08)
    rollout(alg, env, v_cap=lambda: torch.full((N,), 0.16))
    hold = alg.hold[0]
    v = ts.action_to_target(alg.answer[0][hold], v_cap=torch.full((int(hold.sum()),), 0.08))[:, 0]
    assert v.abs().max() < 1e-6


def test_the_two_kinds_of_steps_weigh_the_same():
    mean = torch.tensor([[1.0, 0.0], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]])
    answer = torch.zeros(4, 2)
    hold = torch.tensor([True, False, False, False])
    loss, held, free = bi.imitation_loss(mean, answer, hold)
    assert (loss.item(), held.item(), free.item()) == (0.25, 0.5, 0.0)
    loss, held, free = bi.imitation_loss(mean, answer, torch.zeros(4, dtype=torch.bool))
    assert loss.item() == free.item() == 0.125 and held.item() == 0.0  # 세우는 스텝이 없으면 나머지만


def test_huber_is_the_square_near_zero_and_a_line_beyond():
    mean, none = torch.tensor([[0.04, 0.04], [0.3, 0.3]]), torch.zeros(2, dtype=torch.bool)
    a = bi.imitation_loss(mean[:1], torch.zeros(1, 2), none[:1], 0.05)[0]
    b = bi.imitation_loss(mean[1:], torch.zeros(1, 2), none[:1], 0.05)[0]
    assert a.item() == pytest.approx(0.0016) and b.item() == pytest.approx(0.05 * (0.6 - 0.05))
    assert bi.imitation_loss(mean, torch.zeros(2, 2), none)[0].item() == pytest.approx((0.0016 + 0.09) / 2)


@pytest.mark.parametrize("huber, low, high", [(0.0, 0.25, 0.35), (0.05, 0.0, 0.05)])
def test_where_the_steps_look_alike_huber_takes_the_common_answer_and_the_square_the_middle(huber, low, high):
    answer = torch.zeros(1000, 2)
    answer[:300] = 1.0  # 같은 관측에 열에 셋은 1, 일곱은 0
    x = torch.full((2,), 0.5, requires_grad=True)
    opt = torch.optim.Adam([x], lr=0.01)
    for _ in range(600):
        opt.zero_grad()
        bi.imitation_loss(x.expand(1000, 2), answer, torch.zeros(1000, dtype=torch.bool), huber)[0].backward()
        opt.step()
    assert low - 1e-3 <= x.min().item() and x.max().item() <= high


def test_it_learns_to_stop_and_keeps_the_rest():
    alg, env = make(iterations=60)
    start = {k: v.clone() for k, v in alg.save()["actor_state_dict"].items()}
    before = errors(alg, env)
    for _ in range(60):
        rollout(alg, env)
        out = alg.update()
    after = errors(alg, env)
    assert before[1] < 1e-9 < 0.05 < before[0]  # 시작은 세우지 않는 스텝의 답과 같음
    assert after[0] < 0.25 * before[0] and after[1] < 0.02
    now = alg.save()["actor_state_dict"]
    same = [k for k in now if "std_param" in k or "obs_normalizer" in k]
    assert same and all(torch.equal(now[k], start[k]) for k in same)
    assert any(not torch.equal(now[k], start[k]) for k in now if "mlp" in k)
    assert len(alg.log) == 60 and alg.log[-1] == out
    assert out["hold_share"] == pytest.approx(0.1, abs=0.05) and alg.learning_rate == pytest.approx(3e-4, rel=0.1)


def test_the_wiring_check_wants_stops_finite_losses_and_learning():
    good = [{"imitate_hold": h, "imitate_free": 0.01, "value": 1.0, "hold_share": 0.02} for h in (0.4, 0.3, 0.2, 0.1)]
    assert bi.wiring_problems(good) == []
    assert bi.wiring_problems([dict(x, hold_share=0.0) for x in good])
    assert bi.wiring_problems([*good[:-1], dict(good[-1], value=float("nan"))])
    assert bi.wiring_problems(good[::-1]) and bi.wiring_problems([])
    none = {"imitate_hold": 0.0, "imitate_free": 0.01, "value": 1.0, "hold_share": 0.0}  # 세우는 스텝이 없는 반복의 0 은 오차가 아님
    assert bi.wiring_problems([none, none, *good, *good[2:]]) == []
    assert bi.wiring_problems([good[0], good[0], good[0], good[0], good[0], none, none, none])


def test_the_wiring_check_runs_on_its_own(tmp_path):
    """queue.sh 는 이 파일을 바로 실행한다. 12-22 작은 확인이 여기서 task_spec 을 못 찾아 멈췄다."""
    log = [{"imitate_hold": h, "imitate_free": 0.01, "value": 1.0, "hold_share": 0.02} for h in (0.4, 0.3, 0.2, 0.1)]
    (tmp_path / "run.json").write_text(json.dumps({"imitation_log": log}))
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    r = subprocess.run([sys.executable, bi.__file__, str(tmp_path / "run.json")], capture_output=True, text=True, env=env, cwd=tmp_path)
    assert (r.returncode, r.stdout.strip()) == (0, "wiring ok"), r.stderr


def test_the_teacher_never_learns_and_the_critic_does():
    alg, env = make()
    t0 = [p.clone() for p in alg.teacher.parameters()]
    c0 = [p.clone() for p in alg._raw_critic.parameters()]
    rollout(alg, env)
    alg.storage.returns += 1.0
    alg.update()
    assert all(torch.equal(a, b) for a, b in zip(t0, alg.teacher.parameters(), strict=True))
    assert any(not torch.equal(a, b) for a, b in zip(c0, alg._raw_critic.parameters(), strict=True))


def test_it_needs_a_start_and_a_plain_policy():
    alg, _ = make()
    alg.teacher = None
    with pytest.raises(RuntimeError):
        alg.act(observe())
    with pytest.raises(ValueError):
        make(symmetry_cfg={"use_data_augmentation": True})


def test_with_the_table_the_answer_is_its_command_on_top_of_the_start_policy(monkeypatch):
    alg, env = make(iterations=60)

    class Table:  # 관측 첫 칸 > 0.8 이면 뒤로 물러나고 왼쪽으로 돈다
        act, base, did = False, None, None

        def step(self, hit):
            out = torch.where(hit[:, None], torch.tensor([[-0.05, 0.5]]), self.base)
            self.did, self.base = (self.base, out, hit.long()), None

    env.person_table, env.r_clean, env.route = Table(), torch.tensor([False, True]), torch.arange(N) % 2
    lane, slow = env.route == 1, torch.tensor([[0.06, 0.2]]).expand(N, -1)
    monkeypatch.setattr(bi.person_pilot, "track_target", lambda e: slow)  # 청소 토막은 시작 정책이 아니라 줄만 따라가는 주행
    alg.start(env, 60, table=True)
    obs = observe()
    with torch.inference_mode():
        for t in range(T):
            env.v_cap = torch.full((N,), CAP)
            alg.act(obs)
            want, hit = alg.teacher(obs), obs["policy"][:, 0] > 0.8
            env.person_table.step(hit)
            env.v_cap = torch.full((N,), 0.05)  # 끝난 env 는 상한을 새로 뽑음
            alg.process_env_step(obs, torch.zeros(N), torch.zeros(N, dtype=torch.long), {})
            carry, go = ~hit & ~lane, ~hit & lane
            assert torch.equal(alg.hold[t], hit) and torch.allclose(alg.answer[t][carry], want[carry])
            assert torch.allclose(ts.action_to_target(alg.answer[t][go], v_cap=torch.full((int(go.sum()),), CAP)), slow[go], atol=1e-6)
            v_w = ts.action_to_target(alg.answer[t][hit], v_cap=torch.full((int(hit.sum()),), CAP))
            assert torch.allclose(v_w, torch.tensor([[-0.05, 0.5]]).expand_as(v_w), atol=1e-6)
            obs = observe()
    env.person_table.act = True  # 표가 로봇을 모는 env 에서는 배우지 않는다
    with pytest.raises(ValueError):
        alg.start(env, 60, table=True)
