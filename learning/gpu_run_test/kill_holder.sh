#!/bin/bash
# 시험 도우미(WSL): 깃발 이름이 든 wsl_hold.sh 프로세스를 죽인다(WSL 쪽이 죽는 경우 흉내)
pkill -f "wsl_hold.sh $1"
