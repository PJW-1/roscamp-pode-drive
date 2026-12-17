#!/bin/bash
# 기록만 읽는 분석 전체를 다시 돌린다(Gazebo 없음). bag을 읽는 load*.py에는 fleet_interfaces가 빌드된 작업 공간이 필요하다(FLEET_WS).
# WSL에서: bash results/2026-12-18/cleaner_contact_cause/tools/run_all.sh
T=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$T/../../../.." && pwd); OUT=$T/../out; RUNS=$REPO/results/2026-12-17/planner/orders/out
export CC_DIR=${CC_DIR:-$HOME/cc1218}; mkdir -p "$CC_DIR" "$OUT"
source /opt/ros/jazzy/setup.bash; source "${FLEET_WS:-$HOME/kd1214_ws}/install/setup.bash"
cd "$T"
if [ "$1" != "--no-load" ]; then
  for n in lattice_1 lattice_2 lattice_3 navfn_1 navfn_2 navfn_3 smac4_1 smac4_2 smac4_3; do
    nice -n 19 python3 load.py "$RUNS/$n" "$CC_DIR/$n.pkl"; nice -n 19 python3 load_stamps.py "$RUNS/$n" "$CC_DIR/$n.st.pkl"
  done
fi
p() { nice -n 19 python3 "$@"; }
{ p contacts.py "$CC_DIR/lattice_2.pkl" "$RUNS/lattice_2" "$REPO" 0; p contacts.py "$CC_DIR/lattice_3.pkl" "$RUNS/lattice_3" "$REPO" 0; } > "$OUT/contacts.txt"
{ p analyze.py lattice_2 shelf_SW 487.3 488.8; p analyze.py lattice_3 pode1 423.2 424.2; } > "$OUT/contact_detail.txt"
{ p cmdraw.py lattice_2 pode3 482.5 488.8; } > "$OUT/cmd_lattice_2.txt"
{ p cmdraw.py lattice_3 pode3 421.5 424.5; } > "$OUT/cmd_lattice_3.txt"
p shimcheck.py lattice_2 484.1 488.8 > "$OUT/shim_check_lattice_2.txt"
{ p scansim.py lattice_2 484.5 485.1 486.6 487.05 487.7 488.3; p scansim.py lattice_3 422.5 423.2 423.66; } > "$OUT/scan_filter.txt"
{ p gapview.py lattice_3 pode1 422.0 422.2 422.40 422.6 423.0; p gapview.py smac4_1 pode1 391.0 391.43 391.8
  p gapview.py navfn_1 pode2 353.05 354.20; p gapview.py smac4_2 pode2 347.26 348.01; p gapview.py lattice_2 pode1 481.93; } > "$OUT/parked_robot_gap.txt"
p shape_and_gcm.py > "$OUT/body_shape.txt"
p reverse9.py > "$OUT/reverse_pocket.txt"
p mesh_depth.py > "$OUT/mesh_depth_lattice_2.txt"
p peer_drawn.py > "$OUT/peer_drawn.txt"
for n in lattice_1 lattice_2 lattice_3 navfn_1 navfn_2 navfn_3 smac4_1 smac4_2 smac4_3; do
  p near7.py $n 0.015 > "$OUT/near_$n.txt" &
  while [ $(jobs -r | wc -l) -ge 3 ]; do sleep 1; done
done
wait; grep -c . "$OUT"/*.txt
