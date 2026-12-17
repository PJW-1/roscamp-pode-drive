#!/usr/bin/env python3
"""launch 파일이 띄울 프로세스 · 컴포넌트를 실제로 띄우지 않고 적는다(파라미터 파일은 내용으로 편다).

expand_launch.py LAUNCH_FILE [이름:=값 ...]   한 줄에 하나씩, 정렬해서 낸다
"""
import os
import re
import sys

import launch
import yaml
from launch.actions.execute_local import ExecuteLocal
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import LoadComposableNodes

out = []


def opened(word):
    """launch가 만든 임시 파라미터 파일은 내용으로, 다른 파일은 경로로 적는다."""
    if re.fullmatch(r"/tmp/launch_params_\w+", word):
        try:
            return "{" + re.sub(r"\s+", " ", open(word, encoding="utf-8").read()).strip() + "}"
        except OSError:
            pass
    return word


def process(self, context):
    self.prepare(context)
    cmd = [opened(w) for w in self.process_description.final_cmd]
    out.append("PROCESS " + " ".join(cmd))


def components(self, context):
    from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
    descriptions = self._LoadComposableNodes__composable_node_descriptions
    for item in descriptions:
        request = get_composable_node_load_request(item, context)
        if request is None:
            continue
        values = []
        for p in request.parameters:
            v = p.value
            field = {1: v.bool_value, 2: v.integer_value, 3: v.double_value, 4: v.string_value,
                     6: list(v.bool_array_value), 7: list(v.integer_array_value),
                     8: list(v.double_array_value), 9: list(v.string_array_value)}.get(v.type)
            values.append(f"{p.name}={field}")
        out.append(f"COMPONENT {request.package_name} {request.plugin_name} {request.node_namespace}/{request.node_name}"
                   f" remap={list(request.remap_rules)} params={sorted(values)}")


ExecuteLocal.execute = process
ExecuteLocal.get_asyncio_future = lambda self: None  # 띄우지 않으니 기다릴 것도 없다
LoadComposableNodes.execute = components
path, *given = sys.argv[1:]
service = launch.LaunchService()
service.include_launch_description(launch.LaunchDescription([
    launch.actions.IncludeLaunchDescription(
        AnyLaunchDescriptionSource(path), launch_arguments=[tuple(a.split(":=", 1)) for a in given]),
    # Nav2가 뜨기를 기다리는 launch 안의 노드는 끝나지 않으므로 정해진 시간 뒤 닫는다
    launch.actions.TimerAction(period=12.0, actions=[launch.actions.Shutdown(reason="expanded")])]))
code = service.run()
print("\n".join(sorted(out)))
print(f"# {len(out)} items, rc={code}", file=sys.stderr)
sys.stdout.flush()
os._exit(code)
