#include "pode_people_stop/people_wait_capped_condition.hpp"

#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "nav2_msgs/action/follow_path.hpp"

namespace pode_people_stop
{

PeopleWaitCapped::PeopleWaitCapped(const std::string & name, const BT::NodeConfiguration & conf)
: BT::ConditionNode(name, conf)
{
  std::string topic = "people_wait_cap";
  getInput("topic", topic);
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  // 트리 tick 안에서만 돈다(Nav2 조건 노드와 같은 방식)
  group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  exec_.add_callback_group(group_, node_->get_node_base_interface());
  rclcpp::SubscriptionOptions options;
  options.callback_group = group_;
  sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::Bool::ConstSharedPtr msg) {capped_ = msg->data;}, options);
  // 실행기의 첫 spin은 대기 목록만 짓고 와 있는 값을 놓친다: 트리를 지을 때 한 번 돌려 둔다
  exec_.spin_some();
}

BT::NodeStatus PeopleWaitCapped::tick()
{
  exec_.spin_some();
  uint16_t code = 0;
  if (!getInput("error_code", code) ||
    code != nav2_msgs::action::FollowPath::Result::PATIENCE_EXCEEDED)
  {
    return BT::NodeStatus::FAILURE;  // 상한 실패 코드가 아니면 기다리지 않는다
  }
  uint16_t planner = 0;
  if (getInput("planner_error_code", planner) && planner != 0) {
    return BT::NodeStatus::FAILURE;  // 이번 실패는 계획 실패다
  }
  double wait_s = 0.3;
  getInput("wait_s", wait_s);
  // 표지는 예외를 던지기 전에 내지만 실패 결과와 다른 DDS 메시지라 늦게 닿을 수 있다
  const auto until = std::chrono::steady_clock::now() + std::chrono::duration_cast<
    std::chrono::nanoseconds>(std::chrono::duration<double>(wait_s));
  while (!capped_) {
    const auto left = until - std::chrono::steady_clock::now();
    if (left <= std::chrono::nanoseconds(0)) {
      break;
    }
    exec_.spin_once(left);
  }
  return capped_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace pode_people_stop

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pode_people_stop::PeopleWaitCapped>("PeopleWaitCapped");
}
