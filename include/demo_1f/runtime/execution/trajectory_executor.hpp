#pragma once
#include "demo_1f/core/executor_port.hpp"
#include "demo_1f/runtime/execution/trajectory_smoother.hpp"
#include "demo_1f/runtime/state/robot_context.hpp"
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <functional>
#include <future>
#include <optional>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace demo_1f {
class TrajectoryExecutor final : public ExecutorPort {
public:
  TrajectoryExecutor(rclcpp::Node & node, const Config & config, RobotContext & context);
  bool ready(const MotionSequence & sequence, std::string & reason) const override;
  bool start(const Step & step) override;
  bool start_sequence(const std::vector<Step> & steps) override;
  bool start_stored(const SmoothPath & path, const std::vector<Step> & steps) override;
  bool prepare_sequence(const std::vector<Step> & steps,
      const std::map<std::string, double> & start_overrides) override;
  void discard_prepared() override;
  std::optional<std::vector<double>> planned_step_end(
      const std::string & step, const std::string & arm) const override;
  bool start_paired(const Step & pose, const std::vector<Step> & other_arm) override;
  void tick() override;
  void cancel(
      const std::string & code = "CANCELLED", const std::string & reason = "Cancelled") override;
  ExecutionResult result() const override;
  // Side: one arm's joint steps sent straight to its controller beside the main operation.
  bool start_side(const std::vector<Step> & steps) override;
  bool prepare_side_ahead(const std::vector<Step> & steps, const Step & release) override;
  void discard_prepared_side() override;
  void tick_side() override;
  void cancel_side(
      const std::string & code = "CANCELLED", const std::string & reason = "Cancelled") override;
  ExecutionResult side_result() const override;
  ExecutionResult main_result() const override;
  bool side_passed_step(const std::string & step) const override;
  bool side_at_goal() const override;

private:
  using Move = moveit_msgs::action::MoveGroup;
  using Joint = control_msgs::action::FollowJointTrajectory;
  using Execute = moveit_msgs::action::ExecuteTrajectory;

  struct PairOutcome {
    std::string collision; // Empty: every pair is collision-free.
    size_t pairs{0};
    double seconds{0};
  };

  // A main path held until it is checked against the running side path.
  struct MainGate {
    trajectory_msgs::msg::JointTrajectory path;
    std::function<void()> send;
    TimePoint started{Clock::now()};
    bool scene_requested{false};
    bool waiting_side{false}; // Pairs collide: wait for the side to end, then replan.
    std::future<PairOutcome> check;
  };

  struct SidePlan {
    SmoothPath path;
    PairOutcome pairs;
  };

  struct SideOperation {
    std::vector<Step> steps;
    std::string arm;
    double timeout{0};
    ExecutionResult result{ExecutionState::Running, {}, {}};
    TimePoint started{Clock::now()}, cancelling{}, sent_at{};
    bool sent{false};        // A goal reached the controller client: the arm may move.
    bool goal_response_pending{false};
    bool rejected{false};    // The controller rejected the goal: nothing moved.
    bool action_terminal{false}, action_success{false};
    bool cancel_requested{false}, main_notified{false};
    std::string cancel_code, cancel_reason;
    std::optional<TimePoint> stable_since;
    std::future<SidePlan> preparation;
    TimePoint preparation_started{};
    std::map<std::string, double> preparation_positions;
    std::string scene_fingerprint;
    SmoothPath path;
    bool path_ready{false};
    std::function<void()> cancel_action;
    size_t generation{0};
  };

  struct Operation {
    Step step;
    ExecutionResult result{ExecutionState::Running, {}, {}};
    TimePoint started{Clock::now()};
    TimePoint cancelling;
    std::optional<TimePoint> gripper_sent;
    std::optional<TimePoint> stable_since;
    std::optional<TimePoint> finished_at; // Motion/command ended; completion checks follow.
    std::function<void()> cancel_action;
    bool planning_only{false};
    bool action_terminal{false};
    bool action_success{false};
    bool cancel_requested{false};
    bool topic_command{false};
    bool hold_sent{false};
    bool other_gripper_sent{false}; // other_gripper_target published (topic)
    std::string cancel_code;
    std::string cancel_reason;
    std::string completion_wait_reason;
    geometry_msgs::msg::PoseStamped pose_target;
    std::map<std::string, double> joint_targets;
    std::vector<Step> steps;
    std::vector<moveit_msgs::msg::RobotTrajectory> planned_segments;
    moveit_msgs::msg::RobotState planned_start;
    planning_scene::PlanningScenePtr planning_scene;
    SmoothPath path;
    size_t progress_point{0};
    bool executing_path{false};
    bool stored{false}, stored_execution_requested{false}, stored_goal_rejected{false};
    std::optional<TimePoint> stored_started;
    std::future<SmoothPath> preparation;
    TimePoint preparation_started;
    std::map<std::string, double> preparation_positions;
    // Planner fallback of a joint step (Step::fallback_*): attempts sent and their outcomes.
    std::string planner_label;                    // pipeline/planner of the request in flight
    int fallback_tries{0};                        // fallback plans sent so far
    std::vector<std::string> plan_attempts;       // "pipeline/planner: MoveIt error N" per failure
    std::map<std::string, double> fallback_start; // arm joints when the step was first sent
    // Joint-line bundle replanned with OMPL after its smoothed path collided (once per operation).
    bool line_replan{false};
    std::string line_rejection; // Collision that rejected the joint-line path.
    // start_paired: the other arm's joint steps joined to the planned pose path before smoothing.
    std::vector<Step> paired_steps;
    std::string paired_log; // "paired approach: left N pts, right M pts"
    size_t action_generation{0};
    bool side_linked{false};   // Ran while a side operation was live.
    bool side_notified{false}; // Its failure already cancelled the side.
    std::optional<MainGate> gate;
    trajectory_msgs::msg::JointTrajectory dispatched_path; // Seen by a later side pair check.
    // prepare_sequence: planned from these arm/gripper positions instead of the measured ones.
    bool ahead{false};
    std::map<std::string, double> start_overrides, expected_start;
    std::string scene_fingerprint; // Scene the ahead path was planned and checked in.
  };

  void send_move(const std::shared_ptr<Operation> & op, bool plan_only = false);
  // True: replanned with the step's fallback planner; false: failure stands (history in detail).
  bool replan_with_fallback(
      const std::shared_ptr<Operation> & op, const Move::Result & result, std::string & detail);
  // Plan-only sequence segment: held-arm check, store, advance the start, then next or prepare.
  void accept_segment(const std::shared_ptr<Operation> & op,
      const moveit_msgs::msg::RobotTrajectory & planned);
  std::vector<std::string> coordinated_variables() const; // Joint-line joint list.
  // Mixed sequence: one arm's pose segment widened to the coordinated joints, others held.
  moveit_msgs::msg::RobotTrajectory widen_to_coordinated(const Operation & op,
      const moveit_msgs::msg::RobotTrajectory & planned) const;
  // True: the joint-line bundle is being planned again with OMPL; false: the failure stands.
  bool retry_line_bundle(const std::shared_ptr<Operation> & op, const std::string & collision);
  void execute_planned_pose(const std::shared_ptr<Operation> & op,
      const moveit_msgs::msg::RobotTrajectory & trajectory);
  void request_scene(const std::shared_ptr<Operation> & op, bool prepare_execution);
  // Planned pose path + the other arm's straight joint path -> one two-arm segment and step.
  void pair_with_other_arm(Operation & op);
  void prepare_path(
      const std::shared_ptr<Operation> & op, const moveit_msgs::msg::PlanningScene & scene);
  void update_path_phase(const std::shared_ptr<Operation> & op);
  void load_robot_model();
  std::string joint_goal_diagnostic(const Operation & op, const std::string & group) const;
  bool joint_group_ready(const Step & step, std::string & reason) const;
  void send_gripper(const std::shared_ptr<Operation> & op);
  template <class Action>
  void dispatch(const typename rclcpp_action::Client<Action>::SharedPtr & client,
      const typename Action::Goal & goal,
      const std::shared_ptr<Operation> & op,
      std::function<std::string(const typename Action::Result &)> error,
      std::function<void(const typename Action::Result &)> on_success = {});
  bool settled(const std::shared_ptr<Operation> & op, bool check_target);
  double goal_tolerance(const std::string & joint, const Step & step) const;
  // A stationary gripper within its goal tolerance; wait-only steps never count.
  bool gripper_already_at_target(const Step & step) const;
  void publish_hold(const std::shared_ptr<Operation> & op);
  bool hold_gripper(const std::string & side); // false: no fresh feedback to hold at
  void publish_state();
  void set_operation(const std::shared_ptr<Operation> & op);
  // Ahead start: overrides, else a live side path's end, else measured (arms and grippers).
  std::map<std::string, double> expected_start(const Operation & op) const;
  // World objects, ACM and attached objects; robot joint values are left out.
  static std::string scene_fingerprint(const moveit_msgs::msg::PlanningScene & scene);
  static bool same_step(const Step & a, const Step & b);
  void collect_prepared(); // Stores the finished ahead preparation's outcome.
  void drop_prepared(const std::string & reason); // Logs and retires prepared_.
  // The finished ahead operation for these steps at the current pose (null: none; why says).
  std::shared_ptr<Operation> take_prepared(
      const std::vector<Step> & steps, std::string & why, double & start_error);
  // Rereads the scene; same fingerprint: op gets the ahead path, else plans from the start.
  void verify_prepared(const std::shared_ptr<Operation> & op,
      const std::shared_ptr<Operation> & ahead, double start_error);
  void cancel_main(const std::string & code, const std::string & reason);
  void begin_main(const std::shared_ptr<Operation> & op);
  void restart_main(const std::shared_ptr<Operation> & op);
  // Sends now, or holds the path until it is pair-checked against the live side path.
  void gate_main(const std::shared_ptr<Operation> & op,
      const trajectory_msgs::msg::JointTrajectory & path, std::function<void()> send);
  void tick_gate(const std::shared_ptr<Operation> & op);
  bool side_live() const;
  bool side_blocks(const Step & step, std::string & reason) const;
  bool refuse_for_side(const Step & step); // True: a SIDE_ARM_BUSY operation was recorded.
  std::string side_steps_error(const std::vector<Step> & steps) const;
  void prepare_side(const std::shared_ptr<SideOperation> & side,
      const moveit_msgs::msg::PlanningScene & scene, const Snapshot & snapshot, bool check_pairs);
  void drop_prepared_side(const std::string & reason);
  void collect_prepared_side();
  std::shared_ptr<SideOperation> take_prepared_side(const std::vector<Step> & steps,
      const Snapshot & snapshot);
  bool side_start_matches(const SideOperation & ahead, const Snapshot & snapshot,
      std::string & reason) const;
  bool use_prepared_side(const std::shared_ptr<SideOperation> & side,
      const std::shared_ptr<SideOperation> & ahead, const moveit_msgs::msg::PlanningScene & scene,
      const Snapshot & snapshot);
  void send_side(const std::shared_ptr<SideOperation> & side);
  bool settled_side(const std::shared_ptr<SideOperation> & side, bool check_target);
  void couple_side();
  rclcpp::Node & node_;
  const Config & config_;
  RobotContext & context_;
  rclcpp_action::Client<Move>::SharedPtr move_client_;
  rclcpp_action::Client<Execute>::SharedPtr execute_client_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
  moveit::core::RobotModelPtr robot_model_;
  planning_scene::PlanningScenePtr scene_template_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr planned_trajectory_publisher_;
  std::map<std::string, rclcpp_action::Client<Joint>::SharedPtr> joint_clients_;
  std::map<std::string, rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr>
      publishers_;
  std::shared_ptr<Operation> operation_;
  std::shared_ptr<Operation> prepared_; // prepare_sequence(); never sent, apart from operation_.
  std::vector<std::shared_ptr<Operation>> retired_operations_;
  std::shared_ptr<SideOperation> side_;
  std::shared_ptr<SideOperation> prepared_side_;
  std::vector<std::shared_ptr<SideOperation>> retired_sides_;
};
} // namespace demo_1f
