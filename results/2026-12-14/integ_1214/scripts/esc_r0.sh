# 탈출 판 R0(사용자 06:4x "시험해봐"): 월요일 사본 + 동적 keepout + predict + 막다른 구석 판단 끔(옛 함정을 일부러 만듦)
# + W 옆 틈 탈출 길. 사용: TAG=<뿌리> CA_INSTALL=<install> ESC_PATH='[[x, y], ...]' bash esc_r0.sh
TAG=${TAG:?TAG}; ESC_PATH=${ESC_PATH:?ESC_PATH}
R=$HOME/gz_runs/r1214/$TAG/r0
mkdir -p $R
SRC=$HOME/gz_runs/r1214/final_h4_4dd5aec36_b/r0
cp $SRC/fleet_params_demo_1214.yaml $R/fleet_params_integ.yaml || exit 1
cat >> $R/fleet_params_integ.yaml <<YAML
# 12-14 탈출 판(창 2): 동적 keepout, 청소 predict, 막다른 구석 판단 끔, W 옆 틈 탈출 길
keepout_dynamic: true
clean_conflict: predict
clean_predict_dead_end: false
clean_escape_path: $ESC_PATH
YAML
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source $HOME/gg_build/r1214/release/src/install/setup.bash
source ${CA_INSTALL:?CA_INSTALL}/local_setup.bash
python3 - $R/fleet_params_integ.yaml $SRC/params_check.json $R/params_check.json <<'PY'
import json, sys
from dataclasses import asdict
import fleet_core.common.params as p
a, b = asdict(p.load_params(p.DEFAULT_PARAMS)), asdict(p.load_params(sys.argv[1]))
diff = {k: [a[k], b[k]] for k in a if a[k] != b[k]}
want = json.load(open(sys.argv[2]))["diff"]
want = dict(want, keepout_dynamic=[False, True], clean_conflict=["hold", "predict"], clean_predict_dead_end=[True, False],
            clean_escape_path=[a["clean_escape_path"], b["clean_escape_path"]])
assert b["clean_escape_path"], "escape path empty"
print("params src", p.DEFAULT_PARAMS, "fleet_core", p.__file__)
print("got ", json.dumps(diff, sort_keys=True))
print("want", json.dumps(want, sort_keys=True))
assert diff == want, "diff differs"
json.dump({"item": "escape R0 params", "copy": sys.argv[1], "diff": want, "verdict": "PASS"}, open(sys.argv[3], "w"), indent=1)
print("wrote", sys.argv[3])
PY
