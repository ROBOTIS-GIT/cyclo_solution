#pragma once
#include "demo_1f/action/approach_cup.hpp"
#include "demo_1f/action/handover.hpp"
#include "demo_1f/core/executor_port.hpp"
#include "demo_1f/core/head_command_port.hpp"
#include "demo_1f/core/side_motion_port.hpp"
#include "demo_1f/tasks/demo_runner.hpp"
#include "demo_1f/tasks/fault_latch.hpp"
#include "demo_1f/tasks/head_director.hpp"
#include "demo_1f/tasks/side_slot.hpp"
#include "demo_1f/motions/common/cup_motion.hpp"
#include "demo_1f/motions/handover/handover_motion.hpp"
#include "demo_1f/motions/initial/initial_pose_motion.hpp"
#include "demo_1f/msg/demo_status.hpp"
#include <memory>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <vector>

namespace demo_1f {
class TaskManager {
public:
  TaskManager(rclcpp::Node & node,
      RobotContext & context,
      HandoverMotion & motion,
      std::vector<CupMotionRegistration> cup_motions = {},
      InitialPoseMotion * initial_motion = nullptr, HeadCommandPort * head = nullptr,
      SideMotionPort * side = nullptr, ExecutorPort * executor = nullptr);
  void request_shutdown();
  bool can_shutdown() const;
  bool demo_faulted() const { return fault_.latched(); }
  std::string fault_cause() const { return fault_.code() + ": " + fault_.detail(); }

private:
  friend class TaskManagerTestAccess;
  FaultLatch fault_;
  HeadCommandPort * head_port_{nullptr};
  std::unique_ptr<HeadDirector> head_; // Created where the head poses were loaded.
  // Independent other-arm return started with APPROACH_CUP or PLACE_CUP (the side slot).
  SideSlot side_;
  void watch_side(); // SideSlot::watch(); a failure after motion with no demo drops the checkpoint.
  SideCallbacks side_callbacks();
  bool start_handover(const std::string & direction, std::string & reason, bool prepare_only = false);
  void tick_handover_action();
  // The modules' shared executor: read and stopped here only for a main motion no module tracks.
  ExecutorPort * executor_{nullptr};
  bool main_motion_active() const;
  void stop_untracked_motion();
  std::unique_ptr<DemoRunner> demo_; // The /run_demo sequence; created after the action servers.
  bool handover_fallback_return_started_{false};
  bool cup_side_{false};              // The standalone cup action owns side failure and operator cancel handling.
  // What the demo asks of the rest.
  // A standalone action is starting, running or blocks other motion, or an arm's stop is unconfirmed
  // (only this one gives a reason).
  bool others_busy(std::string & reason) const;
  void set_start_pending(bool pending) { goal_start_pending_ = pending; }
  bool shutting_down() const { return shutdown_requested_; }
  bool feedback_due() const { return elapsed(last_publish_) >= .2; }
  using Action = demo_1f::action::Handover;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using ApproachAction = demo_1f::action::ApproachCup;
  using ApproachGoalHandle = rclcpp_action::ServerGoalHandle<ApproachAction>;
  rclcpp_action::Server<Action>::SharedPtr make_handover_server(
      const std::string & action_name, bool prepare_only);
  void setup_cup_servers();
  rclcpp_action::Server<ApproachAction>::SharedPtr make_cup_server(
      const std::string & name, CupMotion & module);
  void tick_cup_action();
  void publish_cup_target(const CupMotion & motion);
  void tick();
  void publish_status();
  rclcpp::Node & node_;
  RobotContext & context_;
  HandoverMotion & motion_;
  InitialPoseMotion * initial_motion_;
  std::vector<CupMotionRegistration> cup_motions_;
  CupMotion * active_cup_motion_{nullptr}; // The standalone cup action's module.
  bool cup_motion_blocked() const;
  std::vector<rclcpp_action::Server<ApproachAction>::SharedPtr> cup_servers_;
  std::shared_ptr<ApproachGoalHandle> cup_goal_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr approach_target_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr cup_estimate_publisher_;
  rclcpp_action::Server<Action>::SharedPtr server_, prepare_server_;
  rclcpp::Publisher<demo_1f::msg::DemoStatus>::SharedPtr status_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr capture_service_;
  // Accepted request retained until its final action result is sent.
  std::shared_ptr<GoalHandle> active_goal_handle_;
  // A goal was accepted; its accepted callback has not started yet.
  bool goal_start_pending_{false};
  bool shutdown_requested_{false};
  TimePoint last_publish_{Clock::now()};
};
} // namespace demo_1f
