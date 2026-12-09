# 헤드리스 판정 keep 일찍 멈춤(KA1): keep_a.json 대 main.json

## d2 (seed 1~10, 10판): 합격

| 항목 | 판정 | 값 |
|---|---|---|
| KA1 위반 | 통과 | 0 vs main 0 |
| KA1 최소 거리 | 통과 | 0.1576 vs main 0.1631 - 0.01 |

| 사실 | main | 시험 |
|---|---|---|
| runs | 10 | 10 |
| violations_cleaner | 0 | 0 |
| min_gap | 0.1631 | 0.1576 |
| stalled | 0 | 0 |
| limit | 0 | 0 |
| orders_done | 10 | 10 |
| home | 11 | 14 |
| stuck | 6 | 7 |
| laps_done | 10 | 10 |
| lap_s | 459.86 | 469.26000000000005 |
| covered | 0.8428000000000001 | 0.8300000000000001 |
| keep_line | 0 | 0 |
| hold | 0 | 14 |
| deadlock | 0 | 0 |
| uncleaned | 0 | 0 |
| box_backup | 0 | 0 |

## v7 (seed 1~10, 10판): 불합격

| 항목 | 판정 | 값 |
|---|---|---|
| KA1 위반 | 불합격 | 1 vs main 0 |
| KA1 최소 거리 | 통과 | 0.1649 vs main 0.1649 - 0.01 |

| 사실 | main | 시험 |
|---|---|---|
| runs | 10 | 10 |
| violations_cleaner | 0 | 1 |
| min_gap | 0.1649 | 0.1649 |
| stalled | 0 | 0 |
| limit | 0 | 0 |
| orders_done | 10 | 10 |
| home | 18 | 18 |
| stuck | 2 | 4 |
| laps_done | 10 | 10 |
| lap_s | 306.87 | 331.19 |
| covered | 0.8747999999999999 | 0.8560000000000001 |
| keep_line | 0 | 0 |
| hold | 0 | 4 |
| deadlock | 0 | 1 |
| uncleaned | 0 | 0 |
| box_backup | 0 | 0 |

종합: 불합격
