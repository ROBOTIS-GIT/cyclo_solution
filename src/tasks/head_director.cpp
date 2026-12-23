#include "demo_1f/tasks/head_director.hpp"
#include <stdexcept>
#include <utility>

namespace demo_1f {
HeadDirector::HeadDirector(rclcpp::Node & node, RobotContext & context, HeadCommandPort * port,
    std::function<bool()> faulted)
    : node_(node), context_(context), port_(port), faulted_(std::move(faulted)) {
  const std::string prefix = "demo.head_poses.";
  for (const auto & entry : node_.get_node_parameters_interface()->get_parameter_overrides()) {
    const auto & name = entry.first;
    if (name.rfind(prefix, 0) != 0) continue;
    const auto pose = name.substr(prefix.size());
    for (const auto & task : node_.declare_parameter(name, std::vector<std::string>{})) {
      if (!poses_.emplace(task, pose).second) {
        throw std::invalid_argument("demo.head_poses lists " + task + " under two poses");
      }
    }
  }
  if (poses_.empty()) {
    RCLCPP_WARN(node_.get_logger(), "demo.head_poses is empty: the head stays at look_middle");
  }
}

std::string HeadDirector::pose_for_task(const std::string & task) const {
  const auto found = poses_.find(task);
  return found == poses_.end() ? "look_middle" : found->second;
}

void HeadDirector::command(const std::string & task) {
  const auto name = pose_for_task(task);
  if (!port_ || faulted_() || name == last_sent_) return; // Fault: no new head motion.
  if (port_->command(name)) last_sent_ = name;
  else last_sent_.clear(); // Not sent: the next task tries again.
}

void HeadDirector::command_at_phase(Stage stage, const std::string & phase) {
  const auto key = to_string(stage) + "/" + phase;
  if (key == phase_key_) return;
  phase_key_ = key;
  if (poses_.count(key)) command(key);
}

bool HeadDirector::settling(Stage stage) {
  if (stage != Stage::InitializeRobot && stage != Stage::ReturnInitial) return false;
  std::string moving;
  for (const auto & [name, joint] : context_.snapshot().joints) {
    std::string reason;
    // Stale feedback is left to the start check; only a moving head is waited for.
    if (name.rfind("head_", 0) == 0 && !context_.joint_stationary(name, joint, reason) &&
        reason.rfind("Missing fresh", 0) != 0) {
      moving = reason;
      break;
    }
  }
  if (moving.empty() || (settle_started_ && elapsed(*settle_started_) > 3.0)) {
    settle_started_.reset(); // Stopped, or the start check reports it.
    return false;
  }
  if (!settle_started_) {
    settle_started_ = Clock::now();
    cancel();
    RCLCPP_INFO(node_.get_logger(), "%s waits for the head to stop: %s", to_string(stage).c_str(),
        moving.c_str());
  }
  return true;
}

void HeadDirector::cancel() {
  if (port_) port_->cancel();
  last_sent_.clear();
}
} // namespace demo_1f
