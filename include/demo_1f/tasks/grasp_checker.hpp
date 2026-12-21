#pragma once
#include "demo_1f/runtime/state/robot_context.hpp"
#include "demo_1f/tasks/grasp_state.hpp"
#include <cstdint>
#include <ffw_vision_msgs/srv/check_grasp.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace demo_1f {
// The right hand after a pick: the gripper angle, then the wrist depth share (check_grasp).
// Never blocks; tick() asks again until judged or demo.grasp_check.timeout, then logs once.
class GraspChecker {
public:
  using CheckGrasp = ffw_vision_msgs::srv::CheckGrasp;
  // Reads demo.grasp_check.*; std::invalid_argument on a bad value.
  GraspChecker(rclcpp::Node & node, RobotContext & context);
  void start(); // A new check from now; the last result is forgotten.
  void drop();  // Ends the check without a result; an open request is forgotten.
  void tick();
  bool checking() const { return check_.has_value(); }
  const std::optional<GraspState> & last() const { return last_; } // The last finished check.
  bool recover() const { return recover_; } // demo.grasp_check.recover; false: only logged.
  int max_retries() const { return max_retries_; } // Recoveries before the cell is skipped.

private:
  struct Check {
    rclcpp::Time not_before; // The pick result: the hand has closed and lifted.
    TimePoint started{}, sent{};
    bool waiting{false};
    int requests{0};
    std::int64_t request_id{0};
    rclcpp::Client<CheckGrasp>::SharedFuture future;
    std::string reason{"not asked yet"}; // Why the depth is not measured.
  };
  rclcpp::Node & node_;
  RobotContext & context_;
  bool recover_{false};
  int max_retries_{2};
  rclcpp::Client<CheckGrasp>::SharedPtr client_;
  GraspLimits limits_;
  double min_valid_{0.5}, timeout_{1.0};
  std::optional<Check> check_;
  std::optional<GraspState> last_;
};
} // namespace demo_1f
