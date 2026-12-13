# 통합 판 R0: 월요일 사본(release R0)에 새 두 스위치만 켠 관제 파라미터 사본과 판정기의 기대 diff
TAG=${TAG:?TAG}
R=$HOME/gz_runs/r1214/$TAG/r0
mkdir -p $R
SRC=$HOME/gz_runs/r1214/final_h4_4dd5aec36_b/r0
cp $SRC/fleet_params_demo_1214.yaml $R/fleet_params_integ.yaml || exit 1
CC=${CC:-predict}
printf '# 12-14 통합 판(창 2): 동적 keepout을 켜고 청소 겹침 판정은 %s\nkeepout_dynamic: true\n' "$CC" >> $R/fleet_params_integ.yaml
[ "$CC" = hold ] || echo "clean_conflict: $CC" >> $R/fleet_params_integ.yaml
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source $HOME/gg_build/r1214/release/src/install/setup.bash
source ${CA_INSTALL:-$HOME/gg_build/r1214/integ/src/install}/local_setup.bash
python3 - $R/fleet_params_integ.yaml $SRC/params_check.json $R/params_check.json "$CC" <<'PY'
import json, sys
from dataclasses import asdict
import fleet_core.common.params as p
a, b = asdict(p.load_params(p.DEFAULT_PARAMS)), asdict(p.load_params(sys.argv[1]))
diff = {k: [a[k], b[k]] for k in a if a[k] != b[k]}
want = json.load(open(sys.argv[2]))["diff"]
want = dict(want, keepout_dynamic=[False, True])
if sys.argv[4] != "hold":
    want["clean_conflict"] = ["hold", sys.argv[4]]
print("params src", p.DEFAULT_PARAMS, "fleet_core", p.__file__)
print("got ", json.dumps(diff, sort_keys=True))
print("want", json.dumps(want, sort_keys=True))
assert diff == want, "diff differs"
json.dump({"item": "integ R0 params", "copy": sys.argv[1], "diff": want, "verdict": "PASS"}, open(sys.argv[3], "w"), indent=1)
print("wrote", sys.argv[3])
PY
