# 예행 공통 값(source 전용). 로봇 대신 이 PC의 가짜 폴더와 Gazebo를 쓴다
RH=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export RH REPO=$(git -C "$RH" rev-parse --show-toplevel)
export RLV_TMP=${RLV_TMP:-/tmp/rl_video_rehearsal}      # 가짜 로봇 홈과 결과
# 이 아래를 지우고 다시 만들므로 /tmp 안의 rl_video_로 시작하는 폴더만 받는다
[[ $RLV_TMP =~ ^/tmp/rl_video_[A-Za-z0-9_-]+$ ]] || { echo "RLV_TMP는 /tmp/rl_video_이름 이어야 한다: $RLV_TMP"; exit 2; }
unset RSYNC_RSH   # rsync도 가짜 ssh를 쓰게 한다
export RLV_SCRIPTS=${RLV_SCRIPTS:-$RH/../scripts}         # 예행할 스크립트 폴더
export RLV_BUILD=${RLV_BUILD:-$HOME/ros2camp/build_rlvideo1224}   # build_pc.sh가 만든 작업공간
