"""The x_cross routes and the walks of the person across them, from one recorded evaluation (its routes only)."""
import os
import sys

import numpy as np
import torch

LEARNING = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "learning")
sys.path[:0] = [os.path.join(LEARNING, "store_arena"), os.path.join(LEARNING, "goal_reach")]
import mover_spec as M, arena_spec as A
z = np.load("D:/isaac/runs/store_arena/pv21/e_r0vp_s1_xcross/rollouts.npz")
path = torch.tensor(z["path"], dtype=torch.float32); npts = torch.tensor(z["npts"]).long()
seg = (path[:, 1:] - path[:, :-1]).norm(dim=-1)
on = torch.arange(path.shape[1] - 1)[None] < (npts[:, None] - 1)
cum = torch.cat((torch.zeros(len(path), 1), (seg * on).cumsum(1)), 1)
spec = A.ARENA; site = A.load_site(spec); boxes = A.arena_boxes(spec, site)
static = torch.tensor([(b.x0, b.y0, b.x1, b.y1) for b in boxes], dtype=torch.float32)
shelves = np.array([(b.x0, b.y0, b.x1, b.y1) for b in boxes if b.kind == "shelf"])
sz = torch.tensor(z["obstacle_sizes"], dtype=torch.float32); ob = torch.tensor(z["obstacle_xy"], dtype=torch.float32)
ob = torch.where(ob.isnan(), torch.full_like(ob, 9.0), ob); h = 0.5 * sz[None, :, None]
rects = torch.cat((static.expand(len(path), -1, -1), torch.cat((ob - h, ob + h), -1)), 1)
start = path[:, 0]; goal = path[torch.arange(len(path)), npts - 1]
sp = M.splus_routes(path, cum, npts, M.find_openings(shelves, site.bounds()), rects, site.bounds(), start, goal, 0.04, spec)
ok = sp["ok"] & (sp["s_gap"] >= 0.4)
