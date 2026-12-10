# v2_chain.sh가 source하는 집 PC 환경(run_a3h.sh가 V2_ENV로 넘긴다). ROS · 의존 작업 공간 · localhost 탐색, 도메인은 V2_DOMAIN
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
export ROS_DOMAIN_ID=${V2_DOMAIN:-84}
