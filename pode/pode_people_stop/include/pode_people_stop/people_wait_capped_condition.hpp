// 행동 트리 조건 PeopleWaitCapped: 방금 FollowPath 실패가 PeopleStop의 기다림 상한 실패이면 SUCCESS
#ifndef PODE_PEOPLE_STOP__PEOPLE_WAIT_CAPPED_CONDITION_HPP_
#define PODE_PEOPLE_STOP__PEOPLE_WAIT_CAPPED_CONDITION_HPP_

#include <chrono>
#include <cstdint>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace pode_people_stop
{

// 블랙보드 "node"의 노드로 topic(기본 people_wait_cap, TRANSIENT_LOCAL)을 받는다. SUCCESS는 셋 모두일 때만:
// error_code(FollowPath 오류 코드)가 PATIENCE_EXCEEDED, planner_error_code(주면)가 0(이번 실패가 계획 실패가 아님),
// 상한 표지가 참. 표지는 실패 결과와 다른 메시지라 늦게 닿을 수 있어 wait_s까지 기다린다. 그래도 없으면
// FAILURE(지금처럼 복구하는 쪽). 사용: 복구 Sequence 맨 앞에 <Inverter><PeopleWaitCapped .../></Inverter>
class PeopleWaitCapped : public BT::ConditionNode
{
public:
  PeopleWaitCapped(const std::string & name, const BT::NodeConfiguration & conf);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("topic", "people_wait_cap", "상한 표지 토픽"),
      BT::InputPort<uint16_t>("error_code", "FollowPath 오류 코드"),
      BT::InputPort<uint16_t>("planner_error_code", "ComputePathToPose 오류 코드(주면 0일 때만)"),
      BT::InputPort<double>("wait_s", 0.3, "상한 실패 코드일 때 표지를 기다리는 최대 시간"),
    };
  }

  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_;
  bool capped_{false};
};

}  // namespace pode_people_stop

#endif  // PODE_PEOPLE_STOP__PEOPLE_WAIT_CAPPED_CONDITION_HPP_
