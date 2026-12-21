#pragma once
#include "demo_1f/action/approach_cup.hpp"
#include "demo_1f/action/handover.hpp"
#include "demo_1f/action/run_demo.hpp"
#include "demo_1f/core/executor_port.hpp"
#include "demo_1f/core/head_command_port.hpp"
#include "demo_1f/core/side_motion_port.hpp"
#include "demo_1f/tasks/grasp_state.hpp"
#include "demo_1f/tasks/demo_run.hpp"
#include "demo_1f/tasks/pick_client.hpp"
#include <ffw_vision_msgs/action/pick_dynamixel.hpp>
#include <ffw_vision_msgs/srv/check_grasp.hpp>
#include "demo_1f/motions/common/cup_motion.hpp"
#include "demo_1f/motions/handover/handover_motion.hpp"
#include "demo_1f/motions/initial/initial_pose_motion.hpp"
#include "demo_1f/msg/demo_status.hpp"
#include <cstdint>
#include <map>
#include <optional>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <utility>
#include <variant>
#include <vector>

namespace demo_1f {
// Modules are owned by the composition root and must outlive TaskManager.
struct CupMotionRegistration {
  std::string action_name;
  CupMotion & motion;
};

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
  bool demo_faulted() const { return demo_faulted_; }
  std::string fault_cause() const { return demo_fault_code_ + ": " + demo_fault_detail_; }

private:
  friend class TaskManagerTestAccess;
  using DemoAction = demo_1f::action::RunDemo;
  using DemoHandle = rclcpp_action::ServerGoalHandle<DemoAction>;
  using PickAction = PickClient::Action;
  void load_head_poses(); // demo.head_poses.<pose>: [tasks]; unlisted tasks look middle.
  std::string head_pose_for_task(const std::string & task) const;
  std::map<std::string, std::string> head_poses_; // task -> pose
  void command_head(const std::string & task); // Never waits; skips the pose sent last.
  void command_head_at_phase(const std::string & phase); // Only listed STAGE/PHASE keys.
  std::string head_phase_key_; // Last STAGE/PHASE tried: one attempt per phase entry.
  void cancel_head();                           // Request only; the head pose becomes unknown.
  bool head_settling(); // Initial stages: true while a turning head (head_*) is being stopped.
  std::optional<TimePoint> head_settle_started_;
  HeadCommandPort * head_{nullptr};
  std::string head_last_sent_;
  // Independent other-arm return started with APPROACH_CUP or PLACE_CUP.
  struct SideFailure {
    std::string code, detail;
    bool before_motion;
  };
  static bool waits_for_side(Stage stage);
  bool side_active() const; // Running or stopping.
  bool b2_return_ready(std::string & reason, const CupMotion * handover_back = nullptr) const;
  bool start_place_return(std::string & reason);
  // Empty sequence: the port's configured return; otherwise that sequence in the same slot.
  // Its arm (not the name) decides the left or right return rules.
  bool start_side_return(std::string & reason, const std::string & sequence = {});
  // After REFINE_CUP (left_return) or a loop PLACE_CUP (place_left_return); false: not started.
  bool start_left_return(const std::string & sequence = "left_return");
  void cancel_side_return();
  void watch_side();
  SideCallbacks side_callbacks();
  bool start_handover(const std::string & direction, std::string & reason, bool prepare_only = false);
  void tick_handover_action();
  bool side_blocks_cup(const std::string & name, const std::string & arm) const;
  SideMotionPort * side_{nullptr};
  // The modules' shared executor: read and stopped here only for a main motion no module tracks.
  ExecutorPort * executor_{nullptr};
  bool main_motion_active() const;
  void stop_untracked_motion();
  bool demo_independent_return_{true};
  std::string place_return_sequence_; // approach.place_return_sequence; empty: the port's default
  std::string active_side_sequence_;
  bool cup_back_exit_confirmed_{false};
  bool side_watching_{false}, side_cancel_requested_{false}, side_waiting_{false};
  bool side_stage_stop_sent_{false};
  bool handover_fallback_return_started_{false};
  bool demo_prepare_deferred_{false}; // REFINE_CUP early pick waits for the side to arrive.
  bool cup_side_{false};              // The standalone cup action owns side failure and operator cancel handling.
  TimePoint side_started_at_{}, side_wait_started_{};
  std::string side_wait_arm_; // Arm whose return the stage waited for (logged at the end).
  double side_return_seconds_{-1};
  bool demo_left_return_{true};      // demo.left_return_after_refine
  bool side_left_return_{false};     // The side slot's last start was the left return.
  bool left_return_deferred_{false}; // Starts once the running right return has arrived.
  std::string left_return_sequence_{"left_return"}; // The deferred left return.
  double left_return_seconds_{-1};   // Last left return, reported in the next round summary.
  std::optional<SideFailure> side_failure_;
  // A pick request with the demo's notes on it. Every request the demo sends is one.
  struct DemoPickRequest : PickClient::Request {
    using Request::Request;
    bool owned{false}; // PICK_DYNAMIXEL has taken over this request.
    bool early{false}; // REFINE_CUP requested this pick before stage takeover; a cancel clears it.
    bool held_at_entry{false};
    bool grasp_checked{false};     // The grasp check of this pick was started.
    bool handover_prepared{false}; // LIFT feedback asked for the handover's first bundle.
    TimePoint stage_started_at{};
  };
  using PickRequest = std::shared_ptr<DemoPickRequest>;
  // PickClient's requests here all come from send_pick_goal(): the cast is safe.
  static PickRequest demo_pick(const PickClient::RequestPtr & request) {
    return std::static_pointer_cast<DemoPickRequest>(request);
  }
  std::unique_ptr<PickClient> pick_client_; // Created with the demo server.
  PickRequest pick() const { return demo_pick(pick_client_->current()); }
  bool pick_wanted(const PickClient::RequestPtr & request) const;
  void on_pick_feedback(const PickRequest & request, const PickAction::Feedback & feedback);
  void on_pick_result(const PickRequest & request);
  // Right-hand grasp after a pick; never blocks. PICK_DYNAMIXEL waits for it if grasp_recover_.
  using CheckGrasp = ffw_vision_msgs::srv::CheckGrasp;
  struct GraspCheck {
    rclcpp::Time not_before; // The pick result: the hand has closed and lifted.
    TimePoint started{}, sent{};
    bool waiting{false};
    int requests{0};
    std::int64_t request_id{0};
    rclcpp::Client<CheckGrasp>::SharedFuture future;
    std::string reason{"not asked yet"}; // Why the depth is not measured.
  };
  void setup_grasp_check();
  void start_grasp_check();
  void tick_grasp_check();
  void drop_grasp_check();
  bool grasp_pending() const; // PICK_DYNAMIXEL must wait before it may end.
  void handle_empty_grasp();  // Recover and pick again, or end a single pick (menu 2).
  void forget_empty_grasps();
  bool grasp_recover_{false};      // demo.grasp_check.recover; false: the check is only logged.
  int grasp_max_retries_{2};       // Recoveries before the cell is skipped.
  int demo_empty_grasps_{0};       // Consecutive EMPTY picks since the last skip.
  bool demo_skips_active_{false};  // Skipped cells stay left out of the next picks.
  rclcpp::Client<CheckGrasp>::SharedPtr grasp_client_;
  GraspLimits grasp_limits_;
  double grasp_min_valid_{0.5}, grasp_timeout_{1.0};
  std::optional<GraspCheck> grasp_check_;
  std::optional<GraspState> last_grasp_; // Result of the last finished check.
  // demo_server.cpp: parameters, services and the /run_demo action callbacks.
  void setup_demo_server();
  rclcpp_action::GoalResponse accept_demo_goal(const DemoAction::Goal & request);
  rclcpp_action::CancelResponse cancel_demo_goal(const std::shared_ptr<DemoHandle> & handle);
  void begin_demo_goal(const std::shared_ptr<DemoHandle> & handle);
  static std::uint64_t next_request_identity(); // Run and pick request ids share one sequence.
  void tick_demo();
  // tick_demo() steps. A bool helper returns true where the old code returned (no feedback this
  // tick). false may still have ended the demo (fail_demo_stage, decide_empty_basket):
  // publish_demo_feedback() checks demo_goal_ again.
  struct StageOutcome {
    bool done{false}, success{false}, retryable{false};
    std::string code, detail;
  };
  void finish_deferred_demo();
  bool finish_between_stages();
  void stop_stage_for_side_failure();
  void start_deferred_prepare();
  bool wait_or_start_stage();
  bool tick_running_stage();
  bool poll_pick_stage(StageOutcome & outcome);
  void poll_motion_stage(StageOutcome & outcome);
  bool apply_stage_outcome(const StageOutcome & outcome);
  void record_stage_success();
  bool enter_next_stage();
  void publish_demo_feedback();
  void start_demo_stage();
  void cancel_demo_motion();
  void finish_demo(bool success, const std::string & code, const std::string & detail,
      bool resumable = false);
  void finish_demo_now(bool success, const std::string & code, const std::string & detail,
      bool resumable);
  std::string send_pick_goal(bool hold, bool recover = false, bool skip_last = false); // '' when sent, else why (demo faulted).
  void prepare_pick();
  void fail_demo_stage(const std::string & code, const std::string & detail, bool retryable);
  CupMotion * demo_cup_module(const std::string & action);
  bool demo_busy() const;
  rclcpp_action::Server<DemoAction>::SharedPtr demo_server_;
  std::shared_ptr<DemoHandle> demo_goal_;
  std::uint64_t demo_run_id_{0};
  bool demo_resumable_{false};
  bool demo_blend_cup_{false};    // demo.blend_cup_lift_into_handover
  bool demo_cup_inserted_{false}; // PICK_CUP ran the handover path: HANDOVER_CUP starts at the grasp.
  void blend_cup_pick();          // PICK_CUP just started: hand it the handover's path.
  bool demo_faulted_{false}, demo_cancel_requested_{false};
  // The first fault's code and detail; the latch is never cleared in this process.
  std::string demo_fault_code_, demo_fault_detail_;
  std::vector<std::string> demo_fault_causes_; // "CODE: detail" of every latched cause, in order.
  void latch_fault(const std::string & code, const std::string & detail);
  // A latched fault stops a running demo like an operator cancel (once); nothing new starts.
  void stop_demo_for_fault();
  DemoRun run_; // Stage, command mode, round and cycle counters, stage times.
  std::string demo_cup_id_, demo_detail_;
  int demo_retries_{0}, demo_max_retries_{2};
  double demo_retry_delay_{1.0}, demo_pick_timeout_{180.0};
  TimePoint demo_stage_started_{};

  // REFINE_CUP CUP_MOVED: left arm home holding the cell, new cup, APPROACH_CUP again.
  struct CupRecovery {
    int number{0};
    std::optional<geometry_msgs::msg::Point> previous; // Saved cup that moved.
    std::optional<TimePoint> arrived;                  // Left arm at the initial pose.
    double previous_left_seconds{-1};                  // Round summary keeps the last left return.
    bool via{false}; // Left arm to left_home_via before APPROACH_CUP (kCupRecoverVia).
  };
  void start_cup_recovery(const std::string & detail);
  // APPROACH_CUP with cup_fresh_after_ (recovery or its resume): via move first.
  void start_cup_via();
  void tick_cup_recovery();
  std::string cup_recovery_count(int number) const; // "k/N"; 0 (a resume): "resume"
  int demo_cup_recoveries_{0};      // Used in this round.
  int demo_cup_recovery_limit_{2};  // approach.cup_moved_recoveries; 0: operator wait.
  double demo_cup_recover_timeout_{5.0}; // approach.cup_recover_timeout
  std::optional<TimePoint> cup_fresh_after_; // APPROACH_CUP uses only cup images after this.
  bool cup_via_done_{false}; // The left arm reached left_home_via for this recovery approach.

  // PICK_DYNAMIXEL requested at REFINE_CUP start; held before motion until released.
  bool demo_prepare_pick_{false};
  struct DemoFinish {
    bool success;
    std::string code, detail;
    bool resumable;
  };
  // Where the demo stands between ticks. One at a time: this was five flags (Phase 4c).
  struct BetweenStages {}; // No stage running: run_.stage waits or starts (also with no demo).
  struct StageRunning {};
  struct RetryWait {
    TimePoint until; // demo.retry_delay after the failure; the stage starts on the tick after.
  };
  struct PlaceGate {}; // Loop PLACE_CUP -> PICK_DYNAMIXEL: waits for place_left_return.
  struct Finishing {   // Sent once an unowned pick request has ended (10 s).
    DemoFinish finish;
    TimePoint deadline;
  };
  using DemoProgress =
      std::variant<BetweenStages, StageRunning, RetryWait, CupRecovery, PlaceGate, Finishing>;
  DemoProgress progress_;
  template <class State> bool in() const { return std::holds_alternative<State>(progress_); }

  // Cell rounds PICK_DYNAMIXEL -> HANDOVER -> APPROACH_CUP -> REFINE_CUP until the basket is empty.
  void finish_cell_round();
  // Loop mode (command "loop"): after RETURN_INITIAL the next cycle starts at PICK_DYNAMIXEL.
  void log_cycle_done();
  void start_next_cycle();
  void log_demo_summary();
  // Loop PLACE_CUP -> PICK_DYNAMIXEL: the pick starts once place_left_return was sent;
  // a refusal before motion (or a stop request) goes to RETURN_INITIAL instead.
  void tick_place_return_gate();
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_after_cycle_service_;
  void decide_empty_basket(const std::string & pick_message);
  int demo_max_cell_rounds_{10};
  int demo_cells_per_basket_{0}; // Cup section after this many rounds per cycle; 0: basket check.
  double demo_basket_empty_max_age_{5.0};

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
  void publish_cup_target();
  void tick();
  void publish_status();
  rclcpp::Node & node_;
  RobotContext & context_;
  HandoverMotion & motion_;
  InitialPoseMotion * initial_motion_;
  std::vector<CupMotionRegistration> cup_motions_;
  CupMotion * active_cup_motion_{nullptr};
  bool cup_motion_blocked() const;
  std::vector<rclcpp_action::Server<ApproachAction>::SharedPtr> cup_servers_;
  std::shared_ptr<ApproachGoalHandle> cup_goal_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr approach_target_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr cup_estimate_publisher_;
  rclcpp_action::Server<Action>::SharedPtr server_, prepare_server_;
  rclcpp::Publisher<demo_1f::msg::DemoStatus>::SharedPtr status_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr capture_service_, reset_demo_service_;
  // Accepted request retained until its final action result is sent.
  std::shared_ptr<GoalHandle> active_goal_handle_;
  // A goal was accepted; its accepted callback has not started yet.
  bool goal_start_pending_{false};
  bool shutdown_requested_{false};
  TimePoint last_publish_{Clock::now()};
};
} // namespace demo_1f
