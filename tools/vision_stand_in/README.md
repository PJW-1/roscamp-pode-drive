# 사람 대역 (Gazebo 판용)

`person_stand_in.py`: nav_bench의 사람 원기둥을 Gazebo에 한 자리 세우고, 같은 모양을
`/sim/person_markers`(CYLINDER, map 틀)로 알린다. 비전 대역(`pode_avoidance vision_stand_in`)이
이 표시를 받아 `person` 판단 결과를 낸다. Ctrl+C면 Gazebo 모델을 치운다.

출처: 브랜치 `feat/vision-stand-in-detections-2026-12-07`의
`results/2026-12-07/vision_stand_in_detections/person_stand_in.py`를 옮김(경로 계산만 고침).

## 실행

```bash
# Gazebo가 떠 있는 상태에서(기본: d2 배치, 급행 X_W→X_E 가운데)
python3 tools/vision_stand_in/person_stand_in.py [--layout d2] [--link X_W X_E] [--fraction 0.5]
```

판단 결과까지 보려면 launch에 `vision_detections:=true`(필요하면 `fsm_person_watch:=true`)를 준다.
