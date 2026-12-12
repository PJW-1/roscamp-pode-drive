# shellcheck shell=bash
# gz_guard.sh: Gazebo 판 메모리 안전장치(2026-12-07). 판 스크립트가 source해서 판마다 앞 · 뒤에서 부른다.
# 차례 사슬이 GZ_CHAIN(사슬 표지, 모든 자식 프로세스가 물려받음)과 GZ_GUARD_DIR을 줄 때만 동작한다. 없으면 두 함수 모두 0.
#
# gz_guard_pre  판 시작 전: (1) 멈춤 표지(STOP)가 있으면 75. (2) 이 사슬의 남은 판 프로세스를 정리. (3) 여유 메모리를 본다:
#               WSL MemAvailable >= GZ_MIN_WSL_MB 그리고 Windows 여유 >= GZ_MIN_WIN_MB. 모자라면 페이지 캐시를 비우고
#               GZ_PRE_WAIT_S 기다렸다 다시 본다(GZ_PRE_TRIES번). 그래도 모자라면 STOP을 쓰고 75. (4) 판 중 감시자를 띄운다.
# gz_guard_post 판 끝난 뒤: 감시자를 끄고, 이 사슬 표지를 가진 판 프로세스(셸 · 작은 도구 · 부른 셸의 조상은 뺌)를
#               INT → 10 s → TERM → 5 s → KILL로 정리한다. 그래도 남으면 STOP을 쓰고 75. 이 사슬 밖의 gz · ros2 · nav2 프로세스는 적기만 한다.
# 판 중 감시자: GZ_WATCH_S마다 Windows 여유 < GZ_WATCH_WIN_MB 또는 WSL MemAvailable < GZ_WATCH_WSL_MB이면 그 판의
#               프로세스를 멈추고(판 스크립트는 판이 비정상으로 끝난 것으로 다룬다) memstop_<시각> 표지를 남긴다.
: "${GZ_MIN_WSL_MB:=12000}" "${GZ_MIN_WIN_MB:=10000}" "${GZ_PRE_TRIES:=10}" "${GZ_PRE_WAIT_S:=60}"
: "${GZ_WATCH_WIN_MB:=4500}" "${GZ_WATCH_WSL_MB:=1500}" "${GZ_WATCH_S:=15}"
GZ_PS_EXE=/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe
GZ_WSL_EXE=/mnt/c/Windows/System32/wsl.exe
GZ_WATCH_PID=""
NL=$'\n'

gz_log() { echo "$(date '+%F %T') $*" >> "$GZ_GUARD_DIR/guard.log"; echo "[guard] $*"; }
gz_win_free() {  # Windows 여유 메모리 MB, 못 읽으면 -1
  local v
  v=$(timeout 20 "$GZ_PS_EXE" -NoProfile -NonInteractive -Command \
      '[int]((Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory/1024)' 2>/dev/null | tr -d '\r' | head -1)
  case $v in ''|*[!0-9]*) echo -1 ;; *) echo "$v" ;; esac
}
gz_wsl_avail() { awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo; }
gz_ancestors() {  # 지금 셸부터 init까지
  local p=$BASHPID
  while [ -n "$p" ] && [ "$p" -gt 1 ]; do echo "$p"; p=$(sed 's/.*) //' "/proc/$p/stat" 2>/dev/null | cut -d' ' -f2); done
}
gz_desc() { local p; for p in "$@"; do echo -n "$p:$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | cut -c1-60); "; done; }
gz_chain_procs() {  # 이 사슬 표지를 가진 판 프로세스. $1=all이면 셸도 넣는다(사슬을 끝낼 때)
  local keep d p c env
  keep=" $(gz_ancestors | tr '\n' ' ') ${GZ_KEEP:-} "
  for d in /proc/[0-9]*; do
    p=${d#/proc/}
    case "$keep" in *" $p "*) continue ;; esac
    c=$(cat "$d/comm" 2>/dev/null) || continue
    if [ "${1:-}" != all ]; then
      case $c in bash|sh|dash|sleep|seq|cat|tr|grep|sed|cut|awk|pgrep|tee|head|tail|date|mkdir|wc|sort|ps|flock) continue ;; esac
    fi
    env=$( { tr '\0' '\n' < "$d/environ"; } 2>/dev/null ) || continue
    # 환경 변수 한 줄 전체가 같아야 한다(chain1207_33이 chain1207_330과 맞지 않게)
    case "$NL$env$NL" in *"${NL}GZ_CHAIN=$GZ_CHAIN$NL"*) ;; *) continue ;; esac
    case $env in *"GZ_GUARD_WATCH=1"*) continue ;; esac
    echo "$p"
  done
}
gz_stop() { echo "$(date '+%F %T') $*" > "$GZ_GUARD_DIR/STOP"; gz_log "STOP: $*"; }
gz_clear() {  # $1=all이면 셸까지. 남으면 1
  local ps i
  ps=$(gz_chain_procs "${1:-}"); [ -z "$ps" ] && return 0
  gz_log "clear: $(echo $ps | wc -w) process(es): $(gz_desc $ps)"
  # shellcheck disable=SC2086
  kill -INT $ps 2>/dev/null
  for i in $(seq 1 10); do sleep 1; ps=$(gz_chain_procs "${1:-}"); [ -z "$ps" ] && return 0; done
  # 비대화 셸이 뒤로 띄운 프로세스는 INT를 무시하므로 TERM을 한 번 더 보낸다
  # shellcheck disable=SC2086
  kill -TERM $ps 2>/dev/null
  for i in $(seq 1 5); do sleep 1; ps=$(gz_chain_procs "${1:-}"); [ -z "$ps" ] && return 0; done
  gz_log "clear: KILL $(gz_desc $ps)"
  # shellcheck disable=SC2086
  kill -KILL $ps 2>/dev/null; sleep 2
  ps=$(gz_chain_procs "${1:-}"); [ -z "$ps" ] && return 0
  gz_log "clear: still alive after KILL: $(gz_desc $ps)"; return 1
}
gz_watch_stop() {
  [ -n "$GZ_WATCH_PID" ] && { kill "$GZ_WATCH_PID" 2>/dev/null; wait "$GZ_WATCH_PID" 2>/dev/null; }
  GZ_WATCH_PID=""
}
gz_watch_start() {
  gz_watch_stop
  local parent=$BASHPID keep; keep="$(gz_ancestors | tr '\n' ' ')"
  (
    export GZ_GUARD_WATCH=1 GZ_KEEP="$keep"
    while sleep "$GZ_WATCH_S"; do
      kill -0 "$parent" 2>/dev/null || exit 0  # 판 셸이 죽었으면(사슬이 끝남) 감시자도 끝난다
      l=$(gz_win_free); w=$(gz_wsl_avail)
      if { [ "$l" -ge 0 ] && [ "$l" -lt "$GZ_WATCH_WIN_MB" ]; } || [ "$w" -lt "$GZ_WATCH_WSL_MB" ]; then
        gz_log "watch: low memory during a run (Windows $l MB, WSL $w MB): stopping this run"
        touch "$GZ_GUARD_DIR/memstop_$(date +%m%d_%H%M%S)"
        gz_clear || gz_stop "watch: run processes survive KILL"
        exit 0
      fi
    done
  ) &
  GZ_WATCH_PID=$!
}
gz_guard_pre() {
  [ -n "${GZ_CHAIN:-}" ] && [ -n "${GZ_GUARD_DIR:-}" ] || return 0
  if [ -e "$GZ_GUARD_DIR/STOP" ]; then gz_log "pre: STOP is set ($(cat "$GZ_GUARD_DIR/STOP")), no run"; return 75; fi
  # 판 중 감시자가 판을 멈춘 것이 사슬 전체에서 GZ_MAX_MEMSTOP(2)번이 되면 같은 실패가 되풀이된 것이다: 사슬을 멈춘다
  local ms
  ms=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' 2>/dev/null | wc -l)
  if [ "$ms" -ge "${GZ_MAX_MEMSTOP:-2}" ]; then gz_stop "pre: the watcher stopped $ms runs for low memory (same failure twice)"; return 75; fi
  gz_clear || { gz_stop "pre: leftovers survive KILL"; return 75; }
  local t w l
  for t in $(seq 1 "$GZ_PRE_TRIES"); do
    w=$(gz_wsl_avail); l=$(gz_win_free)
    if [ "$w" -ge "$GZ_MIN_WSL_MB" ] && { [ "$l" -ge "$GZ_MIN_WIN_MB" ] || [ "$l" -lt 0 ]; }; then
      [ "$l" -lt 0 ] && gz_log "pre: Windows free memory unreadable, going on with WSL $w MB"
      gz_log "pre: ok (WSL $w MB, Windows $l MB)"
      gz_watch_start; return 0
    fi
    gz_log "pre: low memory, try $t/$GZ_PRE_TRIES (WSL $w MB < $GZ_MIN_WSL_MB or Windows $l MB < $GZ_MIN_WIN_MB): drop caches, wait ${GZ_PRE_WAIT_S}s"
    timeout 30 "$GZ_WSL_EXE" -u root -e sh -c 'sync; echo 3 > /proc/sys/vm/drop_caches' >/dev/null 2>&1
    sleep "$GZ_PRE_WAIT_S"
  done
  # 마지막 기다림 뒤에 한 번 더 읽는다
  w=$(gz_wsl_avail); l=$(gz_win_free)
  if [ "$w" -ge "$GZ_MIN_WSL_MB" ] && { [ "$l" -ge "$GZ_MIN_WIN_MB" ] || [ "$l" -lt 0 ]; }; then
    gz_log "pre: ok after waiting (WSL $w MB, Windows $l MB)"; gz_watch_start; return 0
  fi
  gz_stop "pre: memory stayed low before a run (WSL $w MB, Windows $l MB)"; return 75
}
gz_guard_post() {
  [ -n "${GZ_CHAIN:-}" ] && [ -n "${GZ_GUARD_DIR:-}" ] || return 0
  gz_watch_stop
  gz_clear || { gz_stop "post: leftovers survive KILL"; return 75; }
  local other p
  other=$(pgrep -f "gz sim|ros2 launch|ros2 bag|component_container|parameter_bridge|nav2" 2>/dev/null | while read -r p; do
            [ "$p" = "$$" ] && continue; echo "$p"; done)
  [ -n "$other" ] && gz_log "post: gz/ros2/nav2 processes outside this chain (left alone): $(gz_desc $other)"
  gz_log "post: clean (WSL $(gz_wsl_avail) MB, Windows $(gz_win_free) MB)"
  return 0
}
