#!/usr/bin/env python3
"""금지 구역 밖에서 켬만 실패한 때가 스위치 탓인지 본다: 끔 · 켬을 두 벌씩 띄워 한 구간만 다시 튼다.

    ROS_DOMAIN_ID=<빈 도메인> python3 replay_twins.py <replay_start.py와 같은 인자 여섯>

켜는 차례는 켬 · 끔 · 켬 · 끔이다. 같은 설정끼리도 갈리면 1초마다 하는 코스트맵 갱신 때가 다른 탓이다.
"""
import replay_start as rs

rp, WINDOW = rs.rp, (1797247285.0, 1797247412.0)
rp.VARIANTS = ("on1", "off1", "on2", "off2")


def params_for(variant, nav2, keepout):
    kind = variant[:-1]
    return {k.replace(f"/{kind}/", f"/{variant}/"): v for k, v in rs.params_for(kind, nav2, keepout).items()}


old_plans, old_fail = rp.plans_in, rp.FAIL


class Fail:
    @staticmethod
    def findall(text):
        return [e for e in old_fail.findall(text) if WINDOW[0] <= float(e[0]) <= WINDOW[1]]


rp.FAIL = Fail
rp.plans_in = lambda folder: [e for e in old_plans(folder) if WINDOW[0] <= e[0] <= WINDOW[1]]
rp.params_for, rp.Asker, rp.ask_all = params_for, rs.Asker, rs.ask_all
rp.main()
