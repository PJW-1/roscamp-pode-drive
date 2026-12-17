#!/usr/bin/env bash
# 이 폴더의 키트를 내린다
here=$(dirname "$(readlink -f "$0")")
HOME=$here exec "$here/nav2fleet_real/stop.sh" "$@"
