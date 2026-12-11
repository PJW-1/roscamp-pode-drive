# v2_chain.sh가 source하는 집 PC 환경(run_a3h.sh가 V2_ENV로 넘긴다). ROS · 의존 작업 공간 · localhost 탐색, 도메인은 V2_DOMAIN
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
export ROS_DOMAIN_ID=${V2_DOMAIN:-84}
# Gazebo GPU 렌더링(d3d12). run_bench.sh도 WSL이면 같은 기본값을 주지만, v2_chain.sh의 칸 환경 기록(env 출력)에 남게 여기서도 준다
export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
