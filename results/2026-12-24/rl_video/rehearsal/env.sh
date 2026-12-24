# 예행 공통 값(source 전용). 로봇 대신 이 PC의 가짜 폴더와 Gazebo를 쓴다
RH=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export RH REPO=$(git -C "$RH" rev-parse --show-toplevel)
export RLV_TMP=${RLV_TMP:-/tmp/rl_video_rehearsal}      # 가짜 로봇 홈과 결과
export RLV_BUILD=${RLV_BUILD:-$HOME/ros2camp/build_rlvideo1224}   # build_pc.sh가 만든 작업공간
