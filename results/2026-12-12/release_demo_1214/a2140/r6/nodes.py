import sys, json
sys.path.insert(0, sys.argv[1] + "/pc/fleet_core")
from fleet_core.traffic.site import site_from_text
head = json.loads(open(sys.argv[2]).readline())
s = site_from_text(head["map"])
for n in ["P-1","E-1","P-2","E-2","P-3","E-3","O_IN","O_OUT","O_F","O","GAP_S","Q1","Q2","W_F","W","M_E","O_X"]:
    if n in s.nodes: print(n, tuple(round(v,3) for v in s.node_pose(n)), s.nodes[n].zone)
print("shelves", s.shelves); print("bounds", s.bounds())
