#!/usr/bin/env bash
# 브리지 컨테이너 실행 틀의 셸 시험 (docker 데몬 없이 돎, bats 쓰지 않음).
#   bash docker/bridge/test_bridge_docker.sh
# 마지막 줄 "통과 N · 실패 M · 건너뜀 K". M > 0이면 종료 1.
#
# ---- 시험 틀 (다음 묶음도 이것을 씀) ----
# 실행기 ($T/bin, PATH 맨 앞)
#   ep_call 함수 [인자…]   docker/bridge/entrypoint.sh를 source한 따로 된 bash에서 함수를 부름.
#                          source가 실패하면 종료 99. 여러 함수를 이어 부를 때: ep_call eval 'a && b'
#   bd_call 함수 [인자…]   tools/run/bridge_docker.sh로 같은 일을 함.
#   sigrun 명령 [인자…]    INT · QUIT · TERM을 기본 처리로 되돌리고 setsid한 뒤 exec (신호 시험용)
#   python                 가짜. 부를 때마다 $T/python.log에 "ARGV: …"와 "DSN=… URL=…" 두 줄.
#                          service_bridge.tools.check_db면 FAKE_CHECK_FAIL_DSN · FAKE_CHECK_SLEEP ·
#                          FAKE_CHECK_IGNORE_TERM · FAKE_CHECK_RC를 따름(아래 make_fakes)
# 결과 돕기 (모두 늘 0을 돌려줌. 결과는 $T/results에 "PASS 이름" · "FAIL 이름 (…)" · "SKIP 이름 (…)")
#   t_eq    이름 기대 실제
#   t_has   이름 바늘 건초        건초에 바늘(고정 문자열)이 있어야 함
#   t_lacks 이름 바늘 건초        없어야 함
#   t_rc    이름 기대코드 명령…   명령의 종료 코드 비교. 출력은 $T/last.out. 실제 99이고 기대가 99가
#                                 아니면 "FAIL 이름 (source 실패)"
#   t_skip  이름 까닭
#   t_case  이름 '본문'           본문을 하위 셸에서 eval. 0이 아닌 코드로 끝났거나 결과 줄을 하나도
#                                 남기지 않았으면 "FAIL 이름 (중단)"
#   py_reset / py_log             $T/python.log 지우기 / 읽기 (없으면 빈 글)
# 묶음: sec_entrypoint · sec_bridge_docker · sec_image_files. 새 묶음 함수는 파일 끝 "실행" 줄 위에 더함.
# 가짜 명령을 조종하는 FAKE_* 값은 경우마다 env FAKE_…=… 명령으로 넘긴다.

set -u

T=$(mktemp -d)
ROOT=$(git -C "$(dirname "$(readlink -f "$0")")" rev-parse --show-toplevel)

# 뒤에서 띄운 것이 남지 않게: 기록한 PID와 가짜 check_db가 남긴 PID를 끈다
t_cleanup() {
  local p
  for p in $(cat "$T/bg.pids" "$T/check.pid" 2>/dev/null); do
    kill -KILL "$p" 2>/dev/null
  done
  rm -rf -- "$T"
}
trap t_cleanup EXIT

# 사용자 셸에서 새어 들어오는 값을 지운다
# shellcheck disable=SC2046
unset ${!IPONIC_@} ${!FLEET_@} ROS_DOMAIN_ID ROS_DISCOVERY_SERVER ROS_AUTOMATIC_DISCOVERY_RANGE \
  ROS_SUPER_CLIENT PGSERVICEFILE PGPASSFILE

REAL_DOCKER=$(command -v docker || true)   # Task 3에서 씀
export REAL_DOCKER

mkdir -p "$T/bin" "$T/home" "$T/run"
chmod 700 "$T/run"
export HOME="$T/home"
export XDG_RUNTIME_DIR="$T/run"
export PATH="$T/bin:$PATH"
export T ROOT
export EP="$ROOT/docker/bridge/entrypoint.sh"
export BD="$ROOT/tools/run/bridge_docker.sh"
: > "$T/results"

# ---- 실행기 · 가짜 명령 ----
make_fakes() {
  cat > "$T/bin/ep_call" <<'EOF'
#!/bin/bash
source "$EP" || exit 99
"$@"
EOF
  cat > "$T/bin/bd_call" <<'EOF'
#!/bin/bash
source "$BD" || exit 99
"$@"
EOF
  cat > "$T/bin/sigrun" <<'EOF'
#!/usr/bin/python3
import os, signal, sys
for s in (signal.SIGINT, signal.SIGQUIT, signal.SIGTERM): signal.signal(s, signal.SIG_DFL)
os.setsid(); os.execvp(sys.argv[1], sys.argv[1:])
EOF
  cat > "$T/bin/python" <<'EOF'
#!/bin/bash
# 가짜 python: 부른 모양을 남기고, check_db면 FAKE_* 값대로 끝난다
{ printf 'ARGV: %s\n' "$*"; printf 'DSN=%s URL=%s\n' "${IPONIC_DB_DSN:-}" "${IPONIC_WEB_URL:-}"; } >> "$T/python.log"
if [ "${2:-}" = service_bridge.tools.check_db ]; then
  if [ -n "${FAKE_CHECK_FAIL_DSN:-}" ] && [ "${IPONIC_DB_DSN:-}" = "$FAKE_CHECK_FAIL_DSN" ]; then exit 1; fi
  if [ -n "${FAKE_CHECK_SLEEP:-}" ]; then
    sed -n 's/^SigIgn:[[:space:]]*//p' "/proc/$$/status" > "$T/check.sigign"
    if [ "${FAKE_CHECK_IGNORE_TERM:-}" = 1 ]; then trap '' TERM; fi
    echo "$$" > "$T/check.pid.tmp" && mv "$T/check.pid.tmp" "$T/check.pid"
    exec sleep "$FAKE_CHECK_SLEEP"
  fi
  exit "${FAKE_CHECK_RC:-0}"
fi
exit 0
EOF
  chmod 755 "$T/bin/ep_call" "$T/bin/bd_call" "$T/bin/sigrun" "$T/bin/python"
}

# ---- 결과 돕기 ----
t_rec() { printf '%s\n' "$*" >> "$T/results"; case $1 in FAIL) printf '%s\n' "$*" ;; esac; }
t_one() { local v=${1//$'\n'/⏎}; printf '%s' "$v"; }   # 여러 줄 값을 한 줄로 보임
t_eq() {
  if [ "$2" = "$3" ]; then t_rec PASS "$1"
  else t_rec FAIL "$1 (기대 '$(t_one "$2")' · 실제 '$(t_one "$3")')"; fi
  return 0
}
t_has() {
  case $3 in *"$2"*) t_rec PASS "$1" ;; *) t_rec FAIL "$1 (바늘 '$(t_one "$2")' 없음 · 실제 '$(t_one "$3")')" ;; esac
  return 0
}
t_lacks() {
  case $3 in *"$2"*) t_rec FAIL "$1 (있으면 안 되는 '$(t_one "$2")'가 있음)" ;; *) t_rec PASS "$1" ;; esac
  return 0
}
t_rc() {
  local name=$1 want=$2 rc; shift 2
  "$@" > "$T/last.out" 2>&1; rc=$?
  if [ "$rc" = 99 ] && [ "$want" != 99 ]; then t_rec FAIL "$name (source 실패)"
  elif [ "$rc" = "$want" ]; then t_rec PASS "$name"
  else t_rec FAIL "$name (기대 코드 $want · 실제 $rc · 출력 '$(t_one "$(head -c 300 "$T/last.out")")')"; fi
  return 0
}
t_skip() { t_rec SKIP "$1 ($2)"; return 0; }
t_case() {
  local name=$1 body=$2 before after rc
  before=$(wc -l < "$T/results")
  ( eval "$body" ); rc=$?
  after=$(wc -l < "$T/results")
  if [ "$rc" != 0 ] || [ "$after" = "$before" ]; then t_rec FAIL "$name (중단)"; fi
  return 0
}
py_reset() { rm -f -- "$T/python.log"; }
py_log() { cat -- "$T/python.log" 2>/dev/null; }

# 신호 시험: 뒤에서 sigrun ep_call ep_run_bridge를 띄우고 가짜 check_db가 잠들면 SIG를 보낸다.
#   sig_case 이름 SIG 기대코드 최대초 [env 값…]
sig_case() {
  local name=$1 sig=$2 want=$3 maxs=$4 pid i rc t0 t1 ms cpid; shift 4
  rm -f -- "$T/check.pid" "$T/check.sigign" "$T/sig.ms"; py_reset
  env IPONIC_MODE=NORMAL IPONIC_DB_DSN=service=ifp_test FAKE_CHECK_SLEEP=30 "$@" \
    sigrun ep_call ep_run_bridge > "$T/sig.out" 2>&1 &
  pid=$!
  echo "$pid" >> "$T/bg.pids"
  for ((i = 0; i < 100; i++)); do
    [ -s "$T/check.pid" ] && break
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.1
  done
  if [ ! -s "$T/check.pid" ]; then
    kill -KILL "$pid" 2>/dev/null; wait "$pid" 2>/dev/null
    t_rec FAIL "$name (가짜 check_db가 뜨지 않음 · 출력 '$(t_one "$(head -c 300 "$T/sig.out")")')"
    return 0
  fi
  cpid=$(cat "$T/check.pid")
  t0=${EPOCHREALTIME/./}
  kill -s "$sig" "$pid"
  timeout 30 tail --pid="$pid" -f /dev/null
  wait "$pid"; rc=$?
  t1=${EPOCHREALTIME/./}
  ms=$(( (t1 - t0) / 1000 ))
  t_eq "$name: 종료 코드" "$want" "$rc"
  if [ "$ms" -le $((maxs * 1000)) ]; then t_rec PASS "$name: ${maxs}초 안에 끝남"
  else t_rec FAIL "$name: ${maxs}초 안에 끝남 (실제 ${ms}ms)"; fi
  if kill -0 "$cpid" 2>/dev/null; then t_rec FAIL "$name: 자식 남음 (PID $cpid)"; kill -KILL "$cpid" 2>/dev/null
  else t_rec PASS "$name: 자식 없음"; fi
  t_lacks "$name: main 안 부름" "service_bridge.main" "$(py_log)"
  echo "$ms" > "$T/sig.ms"
  return 0
}

# ======================================================================
sec_entrypoint() {
  local bad d n out rc ign

  # ---- ep_parse_domain ----
  t_eq "도메인 43"          43 "$(ep_call ep_parse_domain 43)"
  t_eq "도메인 06은 6"       6 "$(ep_call ep_parse_domain 06)"
  t_eq "도메인 0043은 43"   43 "$(ep_call ep_parse_domain 0043)"
  t_eq "도메인 0 · 0000"    "0 0" "$(ep_call ep_parse_domain 0) $(ep_call ep_parse_domain 0000)"
  t_eq "도메인 101 경계"   101 "$(ep_call ep_parse_domain 101)"
  for bad in 102 abc "" -1 " 43" 99999999999999999999 1000 0001000; do
    t_rc "도메인 '$bad' 거절" 1 ep_call ep_parse_domain "$bad"
  done

  # ---- ep_check_net ----
  t_eq "local 43 → EP_DOMAIN" 43 "$(IPONIC_NET=local IPONIC_MY_DOMAIN=43 ep_call eval 'ep_check_net && echo "$EP_DOMAIN"')"
  t_eq "local 0043 → EP_DOMAIN 43" 43 "$(IPONIC_NET=local IPONIC_MY_DOMAIN=0043 ep_call eval 'ep_check_net && echo "$EP_DOMAIN"')"
  for d in 6 06 0006 102 abc ""; do
    t_rc "local 도메인 '$d' 거절" 1 env IPONIC_NET=local IPONIC_MY_DOMAIN="$d" ep_call ep_check_net
  done
  t_rc "local 도메인 없음 거절"   1 env IPONIC_NET=local ep_call ep_check_net
  t_has "local 거절 문구" "IPONIC_MY_DOMAIN은 0 ~ 101의 정수이고 6이 아니어야 합니다(지금 값: 06)" \
    "$(IPONIC_NET=local IPONIC_MY_DOMAIN=06 ep_call ep_check_net 2>&1)"
  t_rc "local 도메인 0 통과"     0 env IPONIC_NET=local IPONIC_MY_DOMAIN=0000 ep_call ep_check_net
  t_rc "real 도메인 없음 통과"   0 env IPONIC_NET=real ep_call ep_check_net
  t_eq "real 도메인 없음 → EP_DOMAIN 빈 값" "[]" "$(IPONIC_NET=real EP_DOMAIN=9 ep_call eval 'ep_check_net && echo "[$EP_DOMAIN]"')"
  t_rc "real 도메인 6 통과"      0 env IPONIC_NET=real IPONIC_FLEET_DOMAIN_ID=6 ep_call ep_check_net
  t_rc "real 도메인 abc 거절"    1 env IPONIC_NET=real IPONIC_FLEET_DOMAIN_ID=abc ep_call ep_check_net
  t_rc "real 도메인 102 거절"    1 env IPONIC_NET=real IPONIC_FLEET_DOMAIN_ID=102 ep_call ep_check_net
  t_has "real 거절 문구" "FLEET_DOMAIN_ID는 0 ~ 101의 정수여야 합니다(지금 값: abc)" \
    "$(IPONIC_NET=real IPONIC_FLEET_DOMAIN_ID=abc ep_call ep_check_net 2>&1)"
  t_rc "IPONIC_NET 없음 거절"    1 ep_call ep_check_net
  t_rc "IPONIC_NET=lan 거절"     1 env IPONIC_NET=lan ep_call ep_check_net
  t_has "망 거절 문구" "entrypoint: IPONIC_NET은 local · real 중 하나여야 합니다" "$(IPONIC_NET=lan ep_call ep_check_net 2>&1)"

  # ---- ep_check_mode ----
  t_rc "NORMAL 통과"                 0 env IPONIC_MODE=NORMAL ep_call ep_check_mode
  t_rc "test(소문자) 거절"           1 env IPONIC_MODE=test ep_call ep_check_mode
  t_rc "모드 없음 거절"              1 ep_call ep_check_mode
  t_has "모드 거절 문구" "IPONIC_MODE는 NORMAL · TEST 중 하나여야 합니다" "$(IPONIC_MODE=test ep_call ep_check_mode 2>&1)"
  t_rc "TEST인데 시험 DSN 없음 거절" 1 env IPONIC_MODE=TEST ep_call ep_check_mode
  t_has "TEST 거절 문구" "IPONIC_MODE=TEST는 IPONIC_DB_DSN_TEST(시험 DB)가 있어야 합니다. 없으면 운영 DB를 시험 모드로 엽니다" \
    "$(IPONIC_MODE=TEST ep_call ep_check_mode 2>&1)"
  t_rc "TEST + 시험 DSN 통과"        0 env IPONIC_MODE=TEST IPONIC_DB_DSN_TEST=service=ifp_mode_test ep_call ep_check_mode

  # ---- ep_check_dsn: 값을 찍지 않음 ----
  out=$(IPONIC_DB_DSN='postgresql://u:x@127.0.0.1/db' ep_call ep_check_dsn 2>&1); rc=$?
  t_eq "URI DSN 거절" 1 "$rc"; t_lacks "URI 값 안 찍음" "u:x@" "$out"; t_has "문구" "service=이름 꼴만 받습니다" "$out"
  out=$(IPONIC_DB_DSN=service=ifp_test IPONIC_DB_DSN_TEST='host=h password=x' ep_call ep_check_dsn 2>&1); rc=$?
  t_eq "키워드 시험 DSN 거절" 1 "$rc"
  t_lacks "키워드 DSN 값 안 찍음" "password=x" "$out"
  t_rc "service=ifp test(빈칸) 거절" 1 env IPONIC_DB_DSN='service=ifp test' ep_call ep_check_dsn
  t_rc "service=ifp-test 거절"       1 env IPONIC_DB_DSN='service=ifp-test' ep_call ep_check_dsn
  t_rc "service= (이름 없음) 거절"    1 env IPONIC_DB_DSN='service=' ep_call ep_check_dsn
  t_rc "DSN 없음 거절"               1 ep_call ep_check_dsn
  t_rc "한 service DSN 통과(시험 없음)" 0 env IPONIC_DB_DSN=service=ifp_test ep_call ep_check_dsn
  t_rc "두 service DSN 통과"         0 env IPONIC_DB_DSN=service=ifp_test IPONIC_DB_DSN_TEST=service=ifp_mode_test ep_call ep_check_dsn

  # ---- ep_check_args ----
  t_rc "인자 없음(브리지)"     0 env IPONIC_NET=local ep_call ep_check_args
  t_rc "local tool setup_db"   0 env IPONIC_NET=local ep_call ep_check_args tool setup_db
  t_rc "local tool order 인자" 0 env IPONIC_NET=local ep_call ep_check_args tool order --account 1
  t_rc "real tool check_db"    0 env IPONIC_NET=real  ep_call ep_check_args tool check_db
  t_rc "real setup_db 거절"    1 env IPONIC_NET=real  ep_call ep_check_args tool setup_db
  t_has "real setup_db 문구" "실물 망(real)에서는 setup_db를 받지 않습니다(운영 DB ifp_test가 _test 검사를 통과함)" \
    "$(IPONIC_NET=real ep_call ep_check_args tool setup_db 2>&1)"
  for n in fake_fleet board_trips_stub clone_test_db common trips seed switch_roundtrip_judge ../order "" \
           "check_db prepare_test_orders" "order "; do
    t_rc "tool '$n' 거절" 1 env IPONIC_NET=local ep_call ep_check_args tool "$n"
  done
  t_rc "tool 이름 없음 거절" 1 env IPONIC_NET=local ep_call ep_check_args tool
  t_has "받는 이름을 보임" "받는 도구: check_db prepare_test_orders setup_db order ws_watch abort_trip submit_trip switch_roundtrip" \
    "$(IPONIC_NET=local ep_call ep_check_args tool fake_fleet 2>&1)"
  t_rc "첫 인자 bash 거절" 1 env IPONIC_NET=local ep_call ep_check_args bash

  # ---- ep_net_assign ----
  t_eq "local 43" $'FLEET_DOMAIN_ID=43\nFLEET_LOCAL=1' "$(IPONIC_NET=local EP_DOMAIN=43 ep_call ep_net_assign)"
  t_eq "real 값 없음 → 아무것도" "" "$(IPONIC_NET=real EP_DOMAIN='' ep_call ep_net_assign)"
  t_eq "real FLEET_DS만" "FLEET_DS=10.0.0.5:11811;10.0.0.6:11811" \
    "$(IPONIC_NET=real EP_DOMAIN='' IPONIC_FLEET_DS='10.0.0.5:11811;10.0.0.6:11811' ep_call ep_net_assign)"
  t_eq "real 도메인 07 → 7" "FLEET_DOMAIN_ID=7" "$(IPONIC_NET=real IPONIC_FLEET_DOMAIN_ID=07 ep_call eval 'ep_check_net && ep_net_assign')"
  t_eq "real 둘 다" $'FLEET_DS=10.0.0.5:11811\nFLEET_DOMAIN_ID=43' \
    "$(IPONIC_NET=real IPONIC_FLEET_DS=10.0.0.5:11811 IPONIC_FLEET_DOMAIN_ID=43 ep_call eval 'ep_check_net && ep_net_assign')"

  # ---- ep_source_net: 진짜 net_ds.sh ----
  local probe='ep_check_net && ep_source_net "$ROOT/tools/net/net_ds.sh" && echo "$ROS_DOMAIN_ID|$ROS_AUTOMATIC_DISCOVERY_RANGE|${ROS_DISCOVERY_SERVER:-}"'
  if [ -f /opt/ros/jazzy/setup.bash ]; then
    t_eq "net local 43" "43|LOCALHOST|" "$(IPONIC_NET=local IPONIC_MY_DOMAIN=43 ep_call eval "$probe" 2>/dev/null)"
    t_eq "net real 값 없음" "6|SUBNET|192.168.0.252:11811" "$(IPONIC_NET=real ep_call eval "$probe" 2>/dev/null)"
    t_eq "net real 도메인 43 + 시험 서버" "43|SUBNET|10.0.0.5:11811" \
      "$(IPONIC_NET=real IPONIC_FLEET_DOMAIN_ID=43 IPONIC_FLEET_DS=10.0.0.5:11811 ep_call eval "$probe" 2>/dev/null)"
    t_rc "net real 도메인 43, 서버 없음 → net_ds.sh 거절" 1 env IPONIC_NET=real IPONIC_FLEET_DOMAIN_ID=43 ep_call eval "$probe"
    t_has "net_ds.sh 거절 문구가 보임" "net_ds.sh: 도메인 43 인데 서버 목록이 없습니다" "$(cat "$T/last.out")"
    t_eq "호출 셸의 FLEET_* 는 쓰지 않음" "43|LOCALHOST|" \
      "$(IPONIC_NET=local IPONIC_MY_DOMAIN=43 FLEET_DS=10.9.9.9:11811 FLEET_LOCAL=0 ep_call eval "$probe" 2>/dev/null)"
  else
    for n in "net local 43" "net real 값 없음" "net real 도메인 43 + 시험 서버" "net real 도메인 43, 서버 없음" \
             "net_ds.sh 거절 문구" "호출 셸의 FLEET_*"; do
      t_skip "$n" "/opt/ros/jazzy/setup.bash 없음"
    done
  fi

  # ---- ep_contract_version · ep_banner ----
  printf 'version: "1.10"   # 따옴표 필수: …\n' > "$T/contract.yaml"
  printf "name: x\nversion: '1.9'\n" > "$T/contract2.yaml"
  printf 'name: x\n' > "$T/contract3.yaml"
  t_eq "contract 판"  1.10 "$(ep_call ep_contract_version "$T/contract.yaml")"
  t_eq "contract 판 작은따옴표" 1.9 "$(ep_call ep_contract_version "$T/contract2.yaml")"
  t_eq "contract version 줄 없음" "?" "$(ep_call ep_contract_version "$T/contract3.yaml")"
  t_eq "contract 없음" "?" "$(ep_call ep_contract_version "$T/none.yaml")"
  t_eq "contract 저장소 판" "$(sed -n 's/^version:[[:space:]]*"\([^"]*\)".*/\1/p' "$ROOT/interfaces/fleet_interfaces/contract.yaml")" \
    "$(ep_call ep_contract_version "$ROOT/interfaces/fleet_interfaces/contract.yaml")"
  t_eq "알림 local" "[bridge · local] 도메인 43, 서버 '없음', 모드 NORMAL, 시험 DB 없음, contract 1.10, 커밋 36e6848" \
    "$(IPONIC_NET=local ROS_DOMAIN_ID=43 IPONIC_MODE=NORMAL IPONIC_GIT_REV=36e6848 ep_call ep_banner "$T/contract.yaml")"
  t_eq "알림 real" "[bridge · real] 실물 망 도메인 6, 서버 '192.168.0.252:11811', 모드 NORMAL, 시험 DB 있음, contract 1.10, 커밋 36e6848" \
    "$(IPONIC_NET=real ROS_DOMAIN_ID=6 ROS_DISCOVERY_SERVER=192.168.0.252:11811 IPONIC_MODE=NORMAL IPONIC_DB_DSN_TEST=service=ifp_mode_test IPONIC_GIT_REV=36e6848 ep_call ep_banner "$T/contract.yaml")"
  t_has "커밋 없으면 unknown" "커밋 unknown" "$(IPONIC_NET=local ROS_DOMAIN_ID=43 IPONIC_MODE=NORMAL ep_call ep_banner "$T/contract.yaml")"

  # ---- ep_web_url ----
  t_eq "0.0.0.0:18080" http://127.0.0.1:18080 "$(IPONIC_WEB_HOST=0.0.0.0 IPONIC_WEB_PORT=18080 ep_call ep_web_url)"
  t_eq "빈 주소"        http://127.0.0.1:18080 "$(IPONIC_WEB_HOST='' IPONIC_WEB_PORT=18080 ep_call ep_web_url)"
  t_eq "PC 주소"        http://192.168.0.148:18080 "$(IPONIC_WEB_HOST=192.168.0.148 IPONIC_WEB_PORT=18080 ep_call ep_web_url)"

  # ---- ep_run_tool (가짜 python, python.log 전체 비교) ----
  local W=(env IPONIC_NET=local IPONIC_DB_DSN=service=ifp_test IPONIC_WEB_HOST=0.0.0.0 IPONIC_WEB_PORT=18080)
  py_reset; "${W[@]}" ep_call ep_run_tool order --account 1 >/dev/null 2>&1
  t_eq "tool order 주소 넣기" $'ARGV: -m service_bridge.tools.order --url http://127.0.0.1:18080 --account 1\nDSN=service=ifp_test URL=' "$(py_log)"
  py_reset; "${W[@]}" ep_call ep_run_tool order --url http://h:9 --account 1 >/dev/null 2>&1
  t_eq "tool order 사용자 --url이 뒤" $'ARGV: -m service_bridge.tools.order --url http://127.0.0.1:18080 --url http://h:9 --account 1\nDSN=service=ifp_test URL=' "$(py_log)"
  py_reset; "${W[@]}" ep_call ep_run_tool ws_watch --admin >/dev/null 2>&1
  t_eq "tool ws_watch 주소 넣기" $'ARGV: -m service_bridge.tools.ws_watch --url http://127.0.0.1:18080 --admin\nDSN=service=ifp_test URL=' "$(py_log)"
  py_reset; "${W[@]}" ep_call ep_run_tool switch_roundtrip --account 1 >/dev/null 2>&1
  t_eq "tool switch_roundtrip 주소 넣기" $'ARGV: -m service_bridge.tools.switch_roundtrip --url http://127.0.0.1:18080 --account 1\nDSN=service=ifp_test URL=' "$(py_log)"
  py_reset; "${W[@]}" ep_call ep_run_tool abort_trip --account 3 >/dev/null 2>&1
  t_eq "tool abort_trip은 IPONIC_WEB_URL" $'ARGV: -m service_bridge.tools.abort_trip --account 3\nDSN=service=ifp_test URL=http://127.0.0.1:18080' "$(py_log)"
  py_reset; "${W[@]}" ep_call ep_run_tool check_db >/dev/null 2>&1
  t_eq "tool check_db 넣는 것 없음" $'ARGV: -m service_bridge.tools.check_db\nDSN=service=ifp_test URL=' "$(py_log)"
  py_reset; t_rc "tool 종료 코드 그대로" 3 env FAKE_CHECK_RC=3 "${W[@]}" ep_call ep_run_tool check_db --wait 1
  py_reset; t_rc "tool 목록 밖은 부르지 않음" 1 "${W[@]}" ep_call ep_run_tool fake_fleet
  t_eq "tool 목록 밖 python 호출 없음" "" "$(py_log)"

  # ---- ep_run_bridge (가짜 python, 실행 폴더에 a:=zz · b:=xy가 있어도 글롭하지 않음) ----
  mkdir -p "$T/cwd"; : > "$T/cwd/a:=zz"; : > "$T/cwd/b:=xy"
  local B=(env IPONIC_DB_DSN=service=ifp_test
           IPONIC_BRIDGE_ARGS='-p estop_url:=http://127.0.0.1:18199/estop -p a:=* -p b:=x?')
  py_reset; (cd "$T/cwd" && "${B[@]}" IPONIC_MODE=NORMAL ep_call ep_run_bridge >/dev/null 2>&1); rc=$?
  t_eq "bridge NORMAL 종료 0" 0 "$rc"
  t_eq "bridge NORMAL 호출" "ARGV: -m service_bridge.tools.check_db --wait 15
DSN=service=ifp_test URL=
ARGV: -m service_bridge.main --ros-args -p mode:=NORMAL -p comm_log_dir:=/run/iponic_logs/comm -p estop_url:=http://127.0.0.1:18199/estop -p a:=* -p b:=x?
DSN=service=ifp_test URL=" "$(py_log)"
  py_reset; (cd "$T/cwd" && env IPONIC_DB_DSN=service=ifp_test IPONIC_MODE=NORMAL ep_call ep_run_bridge >/dev/null 2>&1)
  t_eq "bridge 추가 인자 없음" "ARGV: -m service_bridge.tools.check_db --wait 15
DSN=service=ifp_test URL=
ARGV: -m service_bridge.main --ros-args -p mode:=NORMAL -p comm_log_dir:=/run/iponic_logs/comm
DSN=service=ifp_test URL=" "$(py_log)"
  py_reset; (cd "$T/cwd" && env IPONIC_DB_DSN=service=ifp_test IPONIC_MODE=NORMAL \
      IPONIC_BRIDGE_ARGS=$'  -p\tx:=1\n -p y:=2  ' ep_call ep_run_bridge >/dev/null 2>&1)
  t_has "bridge 탭 · 줄바꿈도 나눔" "-p mode:=NORMAL -p comm_log_dir:=/run/iponic_logs/comm -p x:=1 -p y:=2
" "$(py_log)"
  py_reset; (cd "$T/cwd" && "${B[@]}" IPONIC_MODE=TEST IPONIC_DB_DSN_TEST=service=ifp_mode_test ep_call ep_run_bridge >/dev/null 2>&1); rc=$?
  t_eq "bridge TEST 종료 0" 0 "$rc"
  t_eq "bridge TEST 호출" "ARGV: -m service_bridge.tools.check_db --wait 15
DSN=service=ifp_test URL=
ARGV: -m service_bridge.tools.check_db --wait 15
DSN=service=ifp_mode_test URL=
ARGV: -m service_bridge.main --ros-args -p mode:=TEST -p comm_log_dir:=/run/iponic_logs/comm -p estop_url:=http://127.0.0.1:18199/estop -p a:=* -p b:=x?
DSN=service=ifp_test URL=" "$(py_log)"
  py_reset; (cd "$T/cwd" && "${B[@]}" IPONIC_MODE=TEST IPONIC_DB_DSN_TEST=service=ifp_mode_test \
      FAKE_CHECK_FAIL_DSN=service=ifp_mode_test ep_call ep_run_bridge >/dev/null 2>&1); rc=$?
  t_eq "bridge TEST 시험 DB 실패 → 1" 1 "$rc"
  t_eq "bridge TEST 시험 DB 실패 호출" "ARGV: -m service_bridge.tools.check_db --wait 15
DSN=service=ifp_test URL=
ARGV: -m service_bridge.tools.check_db --wait 15
DSN=service=ifp_mode_test URL=" "$(py_log)"
  py_reset; (cd "$T/cwd" && "${B[@]}" IPONIC_MODE=NORMAL FAKE_CHECK_RC=1 ep_call ep_run_bridge >/dev/null 2>&1); rc=$?
  t_eq "bridge check_db 실패 → 1" 1 "$rc"
  t_eq "bridge check_db 실패 호출" "ARGV: -m service_bridge.tools.check_db --wait 15
DSN=service=ifp_test URL=" "$(py_log)"

  # ---- 신호 전달 (ep_wait_child) ----
  sig_case "TERM 전달" TERM 143 3
  ign=$(cat "$T/check.sigign" 2>/dev/null)
  if [ -n "$ign" ]; then t_eq "자식 SIGINT 무시 안 함(TERM 경우)" 0 "$(( 0x$ign & 0x2 ))"
  else t_rec FAIL "자식 SIGINT 무시 안 함(TERM 경우) (sigign 없음)"; fi
  sig_case "INT 전달" INT 130 3
  ign=$(cat "$T/check.sigign" 2>/dev/null)
  if [ -n "$ign" ]; then t_eq "자식 SIGINT 무시 안 함(INT 경우)" 0 "$(( 0x$ign & 0x2 ))"
  else t_rec FAIL "자식 SIGINT 무시 안 함(INT 경우) (sigign 없음)"; fi
  sig_case "TERM 무시하는 자식 → KILL" TERM 143 15 FAKE_CHECK_IGNORE_TERM=1
  t_case "KILL은 10초 뒤" '[ "$(cat "$T/sig.ms")" -ge 9500 ] && t_rec PASS "KILL은 10초 뒤"'

  # ---- 직접 실행 (ep_main): 검사에서 멈추면 아무것도 부르지 않음 ----
  py_reset
  t_rc "직접 실행: IPONIC_NET 없음 → 1" 1 bash "$EP"
  t_has "직접 실행: entrypoint 머리" "entrypoint: IPONIC_NET은 local · real 중 하나여야 합니다" "$(cat "$T/last.out")"
  t_rc "직접 실행: real tool setup_db → 1" 1 env IPONIC_NET=real IPONIC_MODE=NORMAL IPONIC_DB_DSN=service=ifp_test \
    bash "$EP" tool setup_db
  t_rc "직접 실행: install 없음 → 1" 1 env IPONIC_NET=local IPONIC_MY_DOMAIN=43 IPONIC_MODE=NORMAL \
    IPONIC_DB_DSN=service=ifp_test IPONIC_REPO="$T/norepo" bash "$EP"
  t_eq "직접 실행: python 호출 없음" "" "$(py_log)"

  # ---- 실행 비트 ----
  t_rc "entrypoint 실행 비트" 0 test -x "$ROOT/docker/bridge/entrypoint.sh"
  t_rc "시험 파일 실행 비트"  0 test -x "$ROOT/docker/bridge/test_bridge_docker.sh"
}

# ---- 새 묶음(sec_bridge_docker · sec_image_files)은 이 줄 위에 더함 ----

# ======================================================================
# 실행
make_fakes
for _sec in sec_entrypoint sec_bridge_docker sec_image_files; do
  if declare -F "$_sec" > /dev/null; then "$_sec"; fi
done

_pass=$(grep -c '^PASS ' "$T/results")
_fail=$(grep -c '^FAIL ' "$T/results")
_skip=$(grep -c '^SKIP ' "$T/results")
grep '^SKIP ' "$T/results"
echo "통과 $_pass · 실패 $_fail · 건너뜀 $_skip"
[ "$_fail" -eq 0 ]
