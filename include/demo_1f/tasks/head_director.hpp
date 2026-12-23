#pragma once
#include "demo_1f/core/head_command_port.hpp"
#include "demo_1f/runtime/state/robot_context.hpp"
#include "demo_1f/tasks/demo_stage.hpp"
#include <functional>
#include <map>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace demo_1f {
// Head poses per task (demo.head_poses), sent beside arm motions; nothing waits for them.
class HeadDirector {
public:
  // Reads demo.head_poses.<pose>: [tasks]; unlisted tasks look middle. port may be null.
  HeadDirector(rclcpp::Node & node, RobotContext & context, HeadCommandPort * port,
      std::function<bool()> faulted);
  void command(const std::string & task); // Never waits; skips the pose sent last.
  void command_at_phase(Stage stage, const std::string & phase); // Only listed STAGE/PHASE keys.
  void new_stage_run() { phase_key_.clear(); } // Each stage run may turn the head again.
  void cancel(); // Request only; the head pose becomes unknown.
  void at_pose(const std::string & name) { last_sent_ = name; } // Moved there by someone else.
  // Initial stages: true while a turning head (head_*) is being stopped (at most 3 s).
  bool settling(Stage stage);
  void reset_settling() { settle_started_.reset(); }

private:
  std::string pose_for_task(const std::string & task) const;
  rclcpp::Node & node_;
  RobotContext & context_;
  HeadCommandPort * port_;
  std::function<bool()> faulted_; // A latched fault: no new head motion.
  std::map<std::string, std::string> poses_; // task -> pose
  std::string last_sent_;
  std::string phase_key_; // Last STAGE/PHASE tried: one attempt per phase entry.
  std::optional<TimePoint> settle_started_;
};
} // namespace demo_1f
