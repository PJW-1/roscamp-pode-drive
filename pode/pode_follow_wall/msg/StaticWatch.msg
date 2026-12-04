# FollowWall static_watch(TT-75): 앞 띠의 지도에 없는 물체와 끼임 판정
# obstacle · suspect · no_progress가 바뀔 때 바로, 셋 가운데 하나가 참인 동안 republish 간격으로 낸다
std_msgs/Header header

# 장애물 있음(같은 자리 덩어리가 scan 여러 번 이어짐), 가장 가까운 점(지도 틀), 몸 앞면부터 경로를 따라 잰 거리(m)
bool obstacle
geometry_msgs/Point point
float64 distance
# 마지막 scan의 띠 안 지도에 없는 점 수
int32 points
# 장애물 때문의 허용 속도(m/s), 장애물이 없으면 -1
float64 speed_cap

# 끼임 의심(바로 세움)과 진행 없음(의심이 hold 이어짐, 새 goal이나 reset까지 걸어 둠)
bool suspect
bool no_progress
# 창 동안 odom 이동(m) · 회전(rad)과 scan 변화(m). progress_mode "match"에서는 이동 · 회전이
# 창 처음과 끝 사이 순 이동이고 scan 변화는 0이다
float64 odom_travel
float64 odom_turn
float64 scan_change
# progress_mode "match"만: "그대로 있음" · "odom대로 움직임" 표 수(설계 docs/design_cleaner_stall_2026-12-05.md)
int32 stay_votes
int32 move_votes
# progress_mode "match"만: 마지막 판정이 "odom대로 움직임"을 확인함. 이것이 참인 풀림 뒤 성공은
# pode_fsm이 의심과 묶지 않는다(goal 끝 reset의 풀림은 거짓)
bool moving

# 지도와 견줄 때 자세를 벽 오차로 고쳤는지
bool wall_fixed
