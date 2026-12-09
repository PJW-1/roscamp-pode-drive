# 헤드리스 판정 keep: keep_a.json + keep_b.json 대 main.json

## d2 (seed 1~40, 40판): 불합격

| 항목 | 판정 | 값 |
|---|---|---|
| KA1 위반 | 통과 | 0 vs main 0 |
| KA1 최소 거리 | 통과 | 0.1575 vs main 0.1575 - 0.01 |
| KA2 서로 막힘 | 통과 | 0 vs main 0 |
| KA2 900 s | 통과 | 0 vs main 0 |
| KA3 주문 끝낸 판 | 통과 | 40 vs main 40 |
| KA3 주문 끝 시각 | 통과 | 243.1 vs main 243.1 + 10 s |
| KA4 집으로 | 불합격 | 40 vs main 40 (적어야 함) |
| KA4 STUCK | 통과 | 24 vs main 24 |

| 사실 | main | 시험 |
|---|---|---|
| runs | 40 | 40 |
| violations_cleaner | 0 | 0 |
| min_gap | 0.1575 | 0.1575 |
| stalled | 0 | 0 |
| limit | 0 | 0 |
| orders_done | 40 | 40 |
| home | 40 | 40 |
| stuck | 24 | 24 |
| laps_done | 40 | 40 |
| lap_s | 460.145 | 460.145 |
| covered | 0.859775 | 0.859775 |
| keep_line | 0 | 0 |
| hold | 0 | 0 |
| deadlock | 0 | 0 |
| uncleaned | 0 | 0 |
| box_backup | 0 | 0 |

## v7 (seed 1~40, 40판): 불합격

| 항목 | 판정 | 값 |
|---|---|---|
| KA1 위반 | 통과 | 0 vs main 0 |
| KA1 최소 거리 | 통과 | 0.1646 vs main 0.1646 - 0.01 |
| KA2 서로 막힘 | 통과 | 0 vs main 0 |
| KA2 900 s | 통과 | 0 vs main 0 |
| KA3 주문 끝낸 판 | 통과 | 40 vs main 40 |
| KA3 주문 끝 시각 | 통과 | 202.6 vs main 202.6 + 10 s |
| KA4 집으로 | 불합격 | 50 vs main 50 (적어야 함) |
| KA4 STUCK | 통과 | 5 vs main 5 |

| 사실 | main | 시험 |
|---|---|---|
| runs | 40 | 40 |
| violations_cleaner | 0 | 0 |
| min_gap | 0.1646 | 0.1646 |
| stalled | 0 | 0 |
| limit | 0 | 0 |
| orders_done | 40 | 40 |
| home | 50 | 50 |
| stuck | 5 | 5 |
| laps_done | 40 | 40 |
| lap_s | 281.565 | 281.565 |
| covered | 0.8792 | 0.8792 |
| keep_line | 0 | 0 |
| hold | 0 | 0 |
| deadlock | 0 | 0 |
| uncleaned | 0 | 0 |
| box_backup | 0 | 0 |

종합: 불합격
