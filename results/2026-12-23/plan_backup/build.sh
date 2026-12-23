#!/usr/bin/env bash
# WSL에서: build.sh <규칙의 끝 커밋>   지난 비교 판의 코드(3d396d491 + sim.patch)에 그 커밋의 관제 변경(pc/fleet_core/fleet_core)만 얹고
# plan_fail_backup_m을 0.10으로 켜서 ~/gg_build/planback에 빌드한다. 판이 도는 동안에는 부르지 않는다. GIT_DIR은 내보내지 않는다
set -eu
REV=$1; BASE=3d396d491; BEFORE=ce66a5aa8  # BEFORE ~ REV의 관제 변경은 이 규칙뿐이다
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
DST=$HOME/gg_build/planback
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); SIM=$HERE/../../2026-12-22/agent_gz/sim.patch
if pgrep -f "agent_gz/run.sh|gz sim" > /dev/null; then echo "a run is going: not building"; exit 3; fi
rm -rf "$DST" && mkdir -p "$DST/src"
git -C "$REPO" archive $BASE | tar -x -C "$DST/src"
git -C "$REPO" diff $BEFORE "$REV" -- pc/fleet_core/fleet_core > "$DST/plan_backup.patch"
cd "$DST/src"
git apply -p1 "$SIM"
git apply -p1 "$DST/plan_backup.patch"
sed -i 's/^plan_fail_backup_m: 0 /plan_fail_backup_m: 0.10 /' pc/fleet_core/fleet_core/data/fleet_params.yaml
grep -q '^plan_fail_backup_m: 0.10 ' pc/fleet_core/fleet_core/data/fleet_params.yaml
# 지난 판의 빌드와 다른 소스는 규칙의 파일뿐이어야 한다
diff -rq -x build -x install -x log -x __pycache__ -x '*.pyc' "$HOME/gg_build/agentgz/src" "$DST/src" > "$DST/diff.txt" || true
cat "$DST/diff.txt"
sed -E 's#^Files .*/agentgz/src/([^ ]+) and .*#\1#; s#^Only in .*/planback/src/([^:]*): (.*)#\1/\2#' "$DST/diff.txt" | sort > "$DST/differ.txt"
sed -n 's#^+++ b/##p' "$DST/plan_backup.patch" | sort | cmp - "$DST/differ.txt" || { echo "the source differs in other files too"; exit 1; }
set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; set -u
colcon build --event-handlers console_direct- > "$DST/build.log" 2>&1 || { tail -30 "$DST/build.log"; exit 1; }
echo "$BASE+sim.patch($(sha1sum "$SIM" | cut -c1-10))+plan_backup.patch($(sha1sum "$DST/plan_backup.patch" | cut -c1-10))=0.10" > install/.built_head
tail -2 "$DST/build.log"; cat install/.built_head
