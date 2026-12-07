# G9b 재판정 판 앞 · 뒤 확인(run_yield.sh가 GZ_GUARD로 source해 판마다 부른다).
# 판 앞: 코드 SHA · 작업 폴더, precheck.sh 71(실물 토픽), free -m(available ≥ 3000 MB까지 기다림), GPU · 렌더링 변수.
G9B_LOG=${RUNS_DIR:?}/guard.log
gz_guard_pre() {
  local rc avail waited=0
  {
    echo "== pre $(date -Is)"
    if [ "$(git -C "$G9B_WT" rev-parse HEAD)" != "$G9B_SHA" ] \
       || [ -n "$(git -C "$G9B_WT" status --porcelain -- pc sim results/2026-12-06)" ]; then
      echo "code check FAILED: HEAD $(git -C "$G9B_WT" rev-parse HEAD) want $G9B_SHA"
      echo "code changed" > "$RUNS_DIR/STOP_ALL"; return 1
    fi
    echo "code check ok $G9B_SHA"
    /home/ane/ros2camp/academy_1207_pm/precheck.sh 71; rc=$?
    echo "precheck rc=$rc"
    if [ "$rc" != 0 ]; then echo "precheck rc=$rc" > "$RUNS_DIR/STOP_ALL"; return 1; fi
    while avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo); [ "$avail" -lt 3000 ]; do
      [ "$waited" -ge 1800 ] && { echo "memory low ${avail} MB for 30 min" > "$RUNS_DIR/STOP_ALL"; return 1; }
      echo "available ${avail} MB < 3000, waiting"; sleep 60; waited=$((waited + 60))
    done
    free -m
    nvidia-smi --query-gpu=name,driver_version --format=csv
    echo "render env: $(env | grep -E '^(LIBGL|GALLIUM|MESA|__GLX|__NV|DISPLAY|WAYLAND|QT_QPA|OGRE|GZ_)' | sort | tr '\n' ' ')"
  } >> "$G9B_LOG" 2>&1
}
gz_guard_post() {
  { echo "== post $(date -Is)"; free -m; } >> "$G9B_LOG" 2>&1
  return 0
}
