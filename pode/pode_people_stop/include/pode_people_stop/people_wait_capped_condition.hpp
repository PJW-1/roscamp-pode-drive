// 행동 트리 조건 PeopleWaitCapped: PeopleStop이 기다림 상한으로 FollowPath를 실패시킨 기다림이 이어지는 동안 SUCCESS
#ifndef PODE_PEOPLE_STOP__PEOPLE_WAIT_CAPPED_CONDITION_HPP_
#define PODE_PEOPLE_STOP__PEOPLE_WAIT_CAPPED_CONDITION_HPP_

#include <chrono>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace pode_people_stop
{

// 블랙보드 "node"의 노드로 topic(기본 people_wait_cap, TRANSIENT_LOCAL)을 받는다. 받은 값이 없거나 거짓이면 FAILURE.
// 사용: <Inverter><PeopleWaitCapped/></Inverter>를 복구 Sequence 맨 앞에 두면 표지일 때만 복구를 건너뛴다
class PeopleWaitCapped : public BT::ConditionNode
{
public:
  PeopleWaitCapped(const std::string & name, const BT::NodeConfiguration & conf);

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("topic", "people_wait_cap", "상한 표지 토픽")};
  }

  BT::NodeStatus tick() override;

private:
  static constexpr std::chrono::milliseconds kLateMarker{50};
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_;
  bool capped_{false};
};

}  // namespace pode_people_stop

#endif  // PODE_PEOPLE_STOP__PEOPLE_WAIT_CAPPED_CONDITION_HPP_
