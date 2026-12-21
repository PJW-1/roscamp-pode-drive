#!/bin/bash
# 시험 도우미(WSL): 잠금 파일 하나를 SECONDS 동안 flock으로 쥔다. 쥐면 READY 파일을 쓴다.
exec 7>>"$1"
flock 7
date +%s > "$3"
sleep "$2"
