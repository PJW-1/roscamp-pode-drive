# gap4 판 도구가 source하는 환경 도우미(시험 test_env_gap4.py). 학원 PC와 집 PC 둘 다에서 돈다.
#   source_deps: ROS 2 Jazzy와 겹쳐 쓰는 설치를 읽는다.
#     학원 PC(~/pinky_pro/install이 있으면): ~/pinky_pro/install, ~/ros2_ws/install(예전 그대로).
#     집 PC(없으면): ~/ros2_deps_ws/install, ~/pinky_deps_ws/install, ~/ort_probe(wt/w6_env.sh와 같은 것).
#     하나라도 못 읽으면 1(빌드 · 판을 시작하지 않는다).
#   rgit <작업 트리> <git 인자...>: 작업 트리의 git. 윈도에서 만든 작업 트리(.git 파일의 gitdir가 C:/...)는
#     WSL git이 못 읽으므로 /mnt/c/... 로 바꾼 --git-dir와 --work-tree를 준다. 그 밖에는 git -C 그대로.
#     RGIT_MNT는 시험용(드라이브를 붙인 곳, 기본 /mnt). run_gap4.sh는 이것이 있으면 판을 시작하지 않는다.

source_deps() {
  source /opt/ros/jazzy/setup.bash || return 1
  if [ -e "$HOME/pinky_pro/install/local_setup.bash" ]; then
    source "$HOME/pinky_pro/install/local_setup.bash" || return 1
    source "$HOME/ros2_ws/install/local_setup.bash" || return 1
    return 0
  fi
  source "$HOME/ros2_deps_ws/install/setup.bash" || return 1
  source "$HOME/pinky_deps_ws/install/local_setup.bash" || return 1
  local ort=$HOME/ort_probe/x/opt/ros/jazzy
  [ -d "$ort" ] || { echo "source_deps: no $ort"; return 1; }
  export CMAKE_PREFIX_PATH=$ort:$CMAKE_PREFIX_PATH AMENT_PREFIX_PATH=$ort:$AMENT_PREFIX_PATH
  export LD_LIBRARY_PATH=$ort/lib:$ort/opt/onnxruntime_vendor/lib:$LD_LIBRARY_PATH
}

wsl_gitdir() {  # $1 = 작업 트리, $2 = 드라이브를 붙인 곳(기본 /mnt). 윈도 경로 gitdir면 WSL 경로를 찍고 0
  local g mnt=${2:-/mnt}
  [ -f "$1/.git" ] || return 1
  g=$(sed -n 's/^gitdir: //p' "$1/.git" | tr -d '\r')
  [[ $g =~ ^([A-Za-z]):[/\\](.*)$ ]] || return 1
  local drive=${BASH_REMATCH[1],,} rest=${BASH_REMATCH[2]//\\//}
  [ -d "$mnt/$drive" ] || return 1
  echo "$mnt/$drive/$rest"
}

rgit() {  # $1 = 작업 트리, 나머지 = git 인자
  local w=$1 d
  shift
  if d=$(wsl_gitdir "$w" "${RGIT_MNT:-/mnt}"); then
    git --git-dir="$d" --work-tree="$w" -C "$w" "$@"
  else
    git -C "$w" "$@"
  fi
}
