#!/usr/bin/env bash
# 6단계 관제: 키트 fleet.sh(팀 test/dock-real-2026-12-14 빌드본), 도킹 노드 세 대, 시연 프로필 + 덮어쓰기
source ~/real_1214/step6/env6.sh || exit 1
export DOCK_FRONT=true DOCK_MODE=node ALLOW_DOCK_NODE=1 NAV_CTL=rpp CLEAN_DOCK=true   # 사용자 12-14: 청소 로봇도 P-1 마커 도킹
export TAG=${TAG:?}
echo "== $(date +%T) fleet.sh $TAG (profile $FASTRTPS_DEFAULT_PROFILES_FILE, commit $(git rev-parse --short HEAD))"
exec $K/fleet.sh
