# 준비가 통과하면 바로 관제를 켠다
T=$1; C=$2
CELL=$C TAG=$T ./drive.sh up > ../raw/up_$T.log 2>&1 || { echo "준비 실패"; tail -25 ../raw/up_$T.log | cut -c1-220; exit 1; }
CELL=$C TAG=$T setsid nohup env --default-signal=INT ./drive.sh fleet > ../raw/fleet_$T.log 2>&1 < /dev/null & echo $! > ../raw/fleet.pid
for _ in $(seq 60); do [ -s ../fleet/fleet_$T.jsonl ] && break; sleep 0.5; done
sleep 5; grep -E "준비|IDLE|camera" ../raw/up_$T.log | cut -c1-200; grep -E "관제 시작|멈춤|ERROR|Traceback|not found" ../raw/fleet_$T.log | head; wc -l ../fleet/fleet_$T.jsonl
