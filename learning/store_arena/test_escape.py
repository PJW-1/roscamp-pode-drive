"""막힘 시작 표, 빠져나오기 보상, 규칙 후진 테스트 (시뮬 없이)."""

import dataclasses
import importlib.util
import math
import os
import sys
import types

import numpy as np
import pytest
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import arena_spec as A  # noqa: E402
import escape_env as EE  # noqa: E402
import escape_reward as ER  # noqa: E402
import route_spec as R  # noqa: E402
import rule_backoff as RB  # noqa: E402
import stuck_spec as SS  # noqa: E402
from fleet_core.fleet_map import keepout as ko  # noqa: E402

SPEC = dataclasses.replace(A.ARENA, obstacle_layouts=6, stuck_candidates=160)


@pytest.fixture(scope="module")
def built():
    site = A.load_site(SPEC)
    static = np.array([(b.x0, b.y0, b.x1, b.y1) for b in A.arena_boxes(SPEC, site)])
    routes = R.build_routes(SPEC, site, static)
    kmap = SS.keepout_map(site)
    return site, static, routes, kmap, SS.build_table(SPEC, site, static, routes, kmap)


def test_the_module_loads_on_the_older_fleet_core_of_the_d12_copies(monkeypatch):
    """4단계 고정 사본의 fleet_core (ec42f744) 에는 MASK_CELL_M 이 없다. 막힘 시작을 안 써도 env 가 이 모듈을 부른다."""
    monkeypatch.delattr(ko, "MASK_CELL_M", raising=False)
    spec = importlib.util.spec_from_file_location("stuck_spec_old_core", SS.__file__)
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    assert module.MASK_M == SS.MASK_M == 0.01


def test_keepout_map_matches_the_real_mask(built):
    site, _, _, kmap, _ = built
    rng = np.random.default_rng(0)
    pts = np.concatenate((rng.uniform((0, 0), (1.98, 0.98), (3000, 2)),
                          rng.uniform((0.19, 0.0), (0.31, 0.2), (200, 2))))
    got = kmap.lookup(pts)[0]
    want = np.array([ko.in_keepout(site, x, y) for x, y in pts])
    assert (got == want).all()
    assert got[-200:].all()  # keepout_extra 안


def test_every_kind_has_train_and_heldout_rows(built):
    t = built[4]
    for kind, c in t.counts().items():
        assert c["train"] > 0 and c["heldout"] > 0, kind


def test_poses_do_not_overlap_and_clearance_is_in_range(built):
    _, static, routes, kmap, t = built
    cl = SS.clearance(t.xy, t.yaw, SS.route_rects(routes, static, t.route), SPEC)
    np.testing.assert_allclose(cl, t.clear, atol=1e-5)
    lo, hi = SPEC.stuck_clear_m
    assert (cl >= lo - 1e-6).all() and cl.min() > SPEC.graze_m
    side = t.kind != SS.KINDS.index("keepout")
    assert (cl[side] <= hi + 1e-6).all()
    inside = kmap.lookup(t.xy)[0]
    assert (inside == ~side).all()  # 진열대 · 상자 옆은 금지 칸 밖, 금지 종류는 안


def test_shelf_and_box_rows_sit_beside_their_obstacle(built):
    _, static, routes, _, t = built
    rects = SS.route_rects(routes, static, t.route)
    box_cl = SS.clearance(t.xy, t.yaw, rects[:, len(static):], SPEC)
    hi = SPEC.stuck_clear_m[1]
    assert (box_cl[t.kind == SS.KINDS.index("box")] <= hi + 1e-6).all()
    assert (box_cl[t.kind == SS.KINDS.index("shelf")] >= SPEC.escape_clear_m).all()


def test_keepout_rows_aim_outside_the_zone(built):
    _, _, routes, kmap, t = built
    rows = np.nonzero(t.kind == SS.KINDS.index("keepout"))[0]
    f32 = torch.float32
    prog, _, la = R.follow(  # env 리셋의 첫 _follow 와 같게
        torch.as_tensor(routes.path[t.route[rows]], dtype=f32),
        torch.as_tensor(routes.cum[t.route[rows]], dtype=f32),
        torch.as_tensor(routes.npts[t.route[rows]]), torch.as_tensor(t.prog[rows]),
        torch.as_tensor(t.xy[rows], dtype=f32), SPEC.lookahead_m, int(SPEC.follow_window))
    for n_, i in enumerate(rows):
        r, j = t.route[i], t.prog[i]
        k = routes.npts[r]
        cum = routes.cum[r, :k]
        pts = np.stack((routes.path[r, int(prog[n_])], la[n_].double().numpy(), routes.path[r, k - 1]))
        assert not kmap.lookup(pts)[0].any()
        assert np.hypot(*(routes.path[r, j] - t.xy[i])) <= SPEC.stuck_path_m
        assert cum[-1] - cum[j] >= SPEC.stuck_min_remaining_m


def test_train_and_heldout_are_separate_cells_with_a_guard(built):
    """종류를 가리지 않고: 보류 칸에는 학습 자세가 없고 두 집합 사이는 guard 이상."""
    t = built[4]
    tr, he = t.xy[~t.held], t.xy[t.held]
    cell = lambda p: {tuple(c) for c in np.floor(p / SPEC.stuck_cell_m).astype(int).tolist()}  # noqa: E731
    assert not cell(tr) & cell(he)
    d = np.hypot(*(tr[:, None] - he[None]).transpose(2, 0, 1)).min()
    assert d >= SPEC.stuck_guard_m
    for k in range(len(SS.KINDS)):  # 종류마다 보류가 비율 근처 이상
        assert t.held[t.kind == k].mean() >= 0.5 * SPEC.stuck_holdout_frac


def test_no_boxes_still_builds_the_other_kinds(built):
    site, static, _, kmap, _ = built
    spec = dataclasses.replace(SPEC, obstacle_max=0, obstacle_layouts=2)
    routes = R.build_routes(spec, site, static)
    t = SS.build_table(spec, site, static, routes, kmap)
    c = t.counts()
    assert c["box"] == {"train": 0, "heldout": 0} and c["shelf"]["train"] > 0


def test_table_is_deterministic(built):
    site, static, routes, kmap, t = built
    again = SS.build_table(SPEC, site, static, routes, kmap)
    assert SS.table_digest(again) == SS.table_digest(t)
    other = SS.build_table(dataclasses.replace(SPEC, stuck_seed=1), site, static, routes, kmap)
    assert SS.table_digest(other) != SS.table_digest(t)


def test_parse_kinds():
    assert SS.parse_kinds("box, keepout") == ["box", "keepout"]
    with pytest.raises(ValueError):
        SS.parse_kinds("wall")


# ---- 보상 ----
def _step_inputs(n=4):
    active = torch.tensor([True, True, False, True])
    just = torch.tensor([False, True, False, False])
    phi_prev = torch.tensor([0.2, 0.8, 0.1, 0.5])
    phi_now = torch.tensor([0.4, 1.0, 0.9, 0.3])
    prog = torch.tensor([-0.4, 0.2, -0.3, 0.1])
    return active, just, phi_prev, phi_now, prog


def test_reward_switches_off_add_nothing():
    assert ER.escape_terms(A.ARENA, *_step_inputs()) == {}


def test_reward_candidates():
    s = dataclasses.replace(A.ARENA, w_escape_shaping=5.0, w_escape_bonus=3.0, escape_free_back=1)
    t = ER.escape_terms(s, *_step_inputs())
    torch.testing.assert_close(t["escape_shaping"], torch.tensor([1.0, 1.0, 0.0, -1.0]))
    torch.testing.assert_close(t["escape_bonus"], torch.tensor([0.0, 3.0, 0.0, 0.0]))
    torch.testing.assert_close(t["escape_free_back"], torch.tensor([0.4, 0.0, 0.0, 0.0]))


def test_potential_is_one_only_when_clear_and_outside():
    phi = ER.potential(torch.tensor([0.06, 0.025, 0.06]), torch.tensor([0.0, 0.0, 0.05]),
                       0.05, 0.10)
    torch.testing.assert_close(phi, torch.tensor([1.0, 0.5, 0.5]))


def test_progress_term_matches_task_spec():
    d0, d1 = torch.tensor([1.0, 1.0]), torch.tensor([0.99, 1.003])
    want, terms = A.ts.compute_reward(d0, d1, torch.zeros(2, dtype=torch.bool),
                                      torch.zeros(2, dtype=torch.bool))
    got = ER.progress_term(d0, d1, A.ts.SPEC.w_progress, A.ts.ACTION_LIMITS.v_max,
                           A.ts.SPEC.control_dt)
    torch.testing.assert_close(got, terms["progress"])


def test_summary_counts_escape_within_time():
    kind = np.array([-1, 0, 0, 1, 2])
    esc = np.array([np.inf, 3.0, 12.0, np.inf, 1.0])
    codes = np.array([0, 0, 3, 1, 0])
    out = ER.summary(kind, esc, codes, ("success", "collision", "oob", "timeout"), SS.KINDS, 10.0)
    assert out["all_stuck"]["episodes"] == 4
    assert out["all_stuck"]["escape_rate"] == 0.5
    assert out["shelf"]["escape_rate"] == 0.5 and out["shelf"]["timeout"] == 0.5
    assert out["box"]["collision_before_escape"] == 1.0


# ---- 환경 몫 (가짜 env) ----
class _Fake(EE.StuckStartMixin):
    def __init__(self, spec, routes, site, static, n=5):
        self.arena, self.routes, self.device, self.num_envs = spec, routes, "cpu", n
        self.scen_names, self._routes_ready = [], True
        self._stuck_init(site, static)


def test_mixin_off_builds_nothing(built):
    site, static, routes, _, _ = built
    f = _Fake(SPEC, routes, site, static)
    assert f.stuck is None
    assert f._stuck_terms(None) == {}


def test_eval_mode_cycles_heldout_rows(built):
    site, static, routes, _, t = built
    spec = dataclasses.replace(SPEC, stuck_start_prob=1.0, stuck_eval=1, stuck_set="heldout",
                               stuck_kinds="box")
    f = _Fake(spec, routes, site, static)
    rows = t.select(["box"], held=True)
    assert f.stuck["row"].tolist() == rows.tolist()
    f._reset_ids = torch.arange(5)
    f._new_route = torch.zeros(5, dtype=torch.long)
    f._new_corner = torch.ones(5, dtype=torch.bool)
    f._new_handover = torch.ones(5, dtype=torch.bool)
    f._new_w0 = torch.ones(5)
    yaw = f._stuck_draw(5, torch.zeros(5))
    m = len(rows)
    want = torch.arange(5) % m
    assert f._new_stuck_row.tolist() == want.tolist()
    torch.testing.assert_close(yaw, torch.as_tensor(t.yaw[rows][want.numpy()], dtype=torch.float32))
    assert not f._new_corner.any() and not f._new_handover.any() and not f._new_w0.any()
    f._stuck_draw(5, torch.zeros(5))  # 두 번째 리셋은 num_envs 만큼 뒤 행
    assert f._new_stuck_row.tolist() == ((torch.arange(5) + 5) % m).tolist()


def test_first_step_shaping_starts_from_the_start_potential(built):
    site, static, routes, _, t = built
    spec = dataclasses.replace(SPEC, stuck_start_prob=1.0, stuck_eval=1, stuck_set="heldout",
                               w_escape_shaping=5.0)
    f = _Fake(spec, routes, site, static, n=3)
    f._reset_ids = torch.arange(3)
    f._new_route = torch.zeros(3, dtype=torch.long)
    f._new_corner = f._new_handover = torch.zeros(3, dtype=torch.bool)
    f._new_w0 = torch.zeros(3)
    f._stuck_draw(3, torch.zeros(3))
    f.prog = torch.zeros(3, dtype=torch.long)
    f._stuck_reset(torch.arange(3))
    rows = f.stuck["row"][f._new_stuck_row].numpy()
    inside, depth = f.keepout_at(torch.as_tensor(t.xy[rows], dtype=torch.float32))
    phi0 = ER.potential(torch.as_tensor(t.clear[rows], dtype=torch.float32), depth, 0.05, 0.10)
    torch.testing.assert_close(f.esc_phi, phi0)
    assert (f.prog.numpy() == t.prog[rows]).all()
    # 첫 스텝에 바로 빠져나오면 shaping 은 w (1 - phi0)
    f.esc_phi_now = torch.ones(3)
    f.escaped = torch.ones(3, dtype=torch.bool)
    f.d_now = torch.zeros(3)
    f.spec = A.ts.SPEC
    f.reward_v_cap = lambda: None
    terms = f._stuck_terms(torch.zeros(3))
    torch.testing.assert_close(terms["escape_shaping"], 5.0 * (1.0 - phi0))


def test_keepout_lookup_on_device_matches_numpy(built):
    site, static, routes, kmap, _ = built
    spec = dataclasses.replace(SPEC, stuck_start_prob=1.0)
    f = _Fake(spec, routes, site, static)
    pts = np.random.default_rng(1).uniform((0, 0), (1.98, 0.98), (500, 2))
    inside, depth = f.keepout_at(torch.as_tensor(pts, dtype=torch.float32))
    want_in, want_depth = kmap.lookup(pts.astype(np.float32).astype(float))
    assert (inside.numpy() == want_in).all()
    np.testing.assert_allclose(depth.numpy(), want_depth, atol=1e-6)


# ---- 규칙 후진 ----
def _ranges(n_rays=360, rear_m=None):
    r = torch.full((1, n_rays), math.inf)
    if rear_m is not None:
        r[0, 0] = rear_m  # 레이 0 = -180 deg (바로 뒤)
    return r


def test_rear_gap_is_inf_without_returns():
    assert math.isinf(float(RB.rear_gap(_ranges())))


def test_rear_gap_value():
    # 뒤 점 x = lidar_x - r = -0.217, 몸 뒤 끝 -0.0745 에서 0.1425
    assert float(RB.rear_gap(_ranges(rear_m=0.2))) == pytest.approx(0.1425, abs=1e-5)


def test_rule_backs_then_turns_then_goes():
    c = RB.BackoffCfg()
    rule = RB.RuleBackoff(1, 0.05, "cpu", c)
    top = torch.tensor([0.12])
    xy = torch.zeros(1, 2)
    ang = torch.tensor([1.0])
    tgt = rule.step(_ranges(), ang, xy, top)
    assert tgt[0, 0] == pytest.approx(-c.back_speed) and tgt[0, 1] == 0.0
    xy = torch.tensor([[-0.16, 0.0]])  # 0.15 m 넘게 물러남
    tgt = rule.step(_ranges(), ang, xy, top)
    assert tgt[0, 0] == 0.0 and tgt[0, 1] == pytest.approx(1.0)  # 제자리에서 돎 (상한 1.0)
    tgt = rule.step(_ranges(), torch.tensor([0.05]), xy, top)
    assert tgt[0, 0] == pytest.approx(0.12 * math.cos(0.05)) and tgt[0, 1] == pytest.approx(0.1)


def test_rule_stops_backing_at_an_obstacle_and_on_time():
    rule = RB.RuleBackoff(2, 0.05, "cpu")
    ranges = torch.cat((_ranges(rear_m=0.15), _ranges()))  # 뒤 틈 0.0925 < 0.10
    tgt = rule.step(ranges, torch.tensor([0.5, 0.5]), torch.zeros(2, 2), torch.full((2,), 0.12))
    assert tgt[0, 0] == 0.0 and tgt[1, 0] < 0
    for _ in range(int(5.0 / 0.05) + 1):  # 움직이지 않아도 5 s 뒤에는 멈춤
        tgt = rule.step(_ranges().expand(2, -1), torch.tensor([0.5, 0.5]), torch.zeros(2, 2),
                        torch.full((2,), 0.12))
    assert (tgt[:, 0] == 0.0).all()
    rule.reset(torch.tensor([False, True]))
    tgt = rule.step(_ranges().expand(2, -1), torch.tensor([0.5, 0.5]), torch.zeros(2, 2),
                    torch.full((2,), 0.12))
    assert tgt[0, 0] == 0.0 and tgt[1, 0] < 0


def test_to_action_inverts_action_to_target():
    lim = A.ts.ACTION_LIMITS
    a = torch.tensor([[-1.0, 0.3], [0.2, -0.7], [1.0, 1.0]])
    for top in (None, torch.tensor([0.08, 0.12, 0.16])):
        t = A.ts.action_to_target(a, v_cap=top)
        tt = torch.full((3,), lim.v_max) if top is None else top
        torch.testing.assert_close(RB.to_action(t, tt, lim.v_min, lim.w_max), a)


def test_rule_reset_after_a_step_in_inference_mode():
    """play.py 는 정책(rule.step)을 inference_mode 안에서, rule.reset 을 그 밖에서 부른다 (12-22 Isaac 실행에서 실패)."""
    rule = RB.RuleBackoff(3, 0.05, "cpu")
    with torch.inference_mode():
        rule.step(_ranges().repeat(3, 1), torch.zeros(3), torch.zeros(3, 2), torch.full((3,), 0.12))
    rule.reset(torch.tensor([True, False, True]))
    assert rule.phase[0].item() == RB.BACK and rule.t[0].item() == 0.0 and bool(rule.fresh[2])


@pytest.mark.parametrize("over", [{"mover_splus_prob": 0.3}, {"mover_splus_only": 1, "mover_splus_prob": 1.0}])
def test_stuck_starts_refuse_splus_people(over):
    """S+ 가 끈 사람을 다시 켜거나 S+ 경로를 갇힌 자세 경로로 덮는다 (12-22 병합 검토): 함께 켜면 시작에서 거부."""
    arena = dataclasses.replace(A.ArenaSpec(), stuck_start_prob=0.5, **over)
    fake = types.SimpleNamespace(arena=arena, device="cpu", num_envs=4, scen_names=[])
    with pytest.raises(ValueError, match="splus"):
        EE.StuckStartMixin._stuck_init(fake, None, np.zeros((1, 4)))


def test_play_main_does_not_rebind_the_rule_module_name():
    """play.py 의 policy() 는 main() 안의 룰 모듈 이름을 빌려 쓴다. main() 이 그 이름에 다른 값을 넣으면 첫 스텝 뒤
    policy() 가 그 값을 본다 (12-22: 궤적 기록의 rb 목록이 rule_backoff as rb 를 덮어 AttributeError)."""
    import ast

    src = open(os.path.join(os.path.dirname(__file__), "play.py"), encoding="utf-8").read()
    main = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == "main")
    alias = [a.asname or a.name for n in ast.walk(main) if isinstance(n, ast.Import) for a in n.names
             if a.name == "rule_backoff"]
    assert alias, "play.py main() no longer imports rule_backoff"
    stores = [n.lineno for n in ast.walk(main) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store) and n.id in alias]
    assert not stores, f"main() assigns to {alias} at lines {stores}"


def test_play_writes_the_policy_name_for_every_run():
    """eval.json 의 policy 는 막힘 시작을 켠 판에만 있었다 (12-22 검토): 룰 후진 결과를 같은 체크포인트의 net 결과와
    파일만으로 가를 수 없었다. main() 의 바로 아래 문장(어느 if 에도 들지 않음)에서 써야 한다."""
    import ast

    src = open(os.path.join(os.path.dirname(__file__), "play.py"), encoding="utf-8").read()
    tree = ast.parse(src)
    main = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "main")

    def writes_policy(st):  # report["policy"] = args_cli.policy
        return (len(st.targets) == 1 and ast.unparse(st.targets[0]) == "report['policy']"
                and ast.unparse(st.value) == "args_cli.policy")

    def unconditional(body):
        for st in body:
            if isinstance(st, ast.Assign) and writes_policy(st):
                return True
            if isinstance(st, (ast.With, ast.Try)) and unconditional(st.body):
                return True
        return False

    assert unconditional(main.body), "play.py main() writes report['policy'] only under a condition"
