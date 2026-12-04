import regen_extra as rx


def rec(compute):
    truth = [[t * 0.1, 0.5, 0.2, 0.0] for t in range(200)]
    cmd = [[t * 0.05, 0.0, 0.3] for t in range(400)]
    return {"t_start": 0.0, "t_end": 19.9, "truth": truth, "cmd": cmd, "compute": compute,
            "controller": "FollowPathMPPI_G", "goal": {"x": 0.6, "y": 0.2}, "status": "SUCCEEDED"}


def test_no_compute_of_this_controller_gives_unknown_kinds():
    w = rx.window_cmds(rec([[1.0, "FollowPathMPPI_G_settle", 1.2]]), "blocked")
    assert w["kinds"] is None and w["runs"] is None


def test_compute_of_this_controller_is_classified():
    w = rx.window_cmds(rec([[t * 0.05, "FollowPathMPPI_G", 1.2] for t in range(400)]), "blocked")
    assert w["kinds"] == {"mppi": w["n"]}
