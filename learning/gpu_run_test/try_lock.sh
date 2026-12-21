#!/bin/bash
# 시험 도우미(WSL): 잠금 파일을 WAIT s 안에 잡을 수 있으면 0
exec 7>>"$1"
flock -w "$2" 7
