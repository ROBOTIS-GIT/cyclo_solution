#pragma once
#include "demo_1f/action/run_demo.hpp"
#include "demo_1f/msg/demo_status.hpp"
#include "demo_1f/runtime/state/step_progress.hpp"
#include "demo_1f/motions/common/cup_motion.hpp"
#include "demo_1f/motions/handover/handover_motion.hpp"
#include "demo_1f/motions/initial/initial_pose_motion.hpp"
#include "demo_1f/tasks/demo_flow.hpp"
#include "demo_1f/tasks/recovery/demo_recovery.hpp"
#include "demo_1f/tasks/demo_run.hpp"
#include "demo_1f/tasks/fault_latch.hpp"
#include "demo_1f/tasks/grasp_checker.hpp"
#include "demo_1f/tasks/head_director.hpp"
#include "demo_1f/tasks/pick_client.hpp"
#include "demo_1f/tasks/side_slot.hpp"
#include <cstdint>
#include <ffw_vision_msgs/action/pick_dynamixel.hpp>
#include <functional>
#include <memory>
#include <optional>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <variant>
#include <vector>

namespace demo_1f {
// Modules are owned by the composition root and must outlive TaskManager.
struct CupMotionRegistration {
  std::string action_name;
  CupMotion & motion;
};

// The /run_demo sequence: its stages, pick requests, grasp check, retries, rounds and cup recovery.
// TaskManager owns it, ticks it, and keeps the standalone actions, the shutdown decision and the
// status. The fault latch, the side slot and the head are TaskManager's and shared with them.
class DemoRunner {
public:
  // What the demo asks of TaskManager.
  struct Hooks {
    std::function<bool(std::string &)> others_busy; // TaskManager::others_busy().
    std::function<bool()> cup_motion_blocked;
    std::function<void(bool)> set_start_pending; // A goal was accepted; its callback has not run yet.
    std::function<bool()> shutting_down;
    std::function<bool(const std::string &, std::string &)> start_handover; // With the side callbacks.
    std::function<void(const CupMotion &)> publish_cup_target;
    std::function<void()> publish_status;
    std::function<bool()> feedback_due; // The 200 ms period shared with the status.
  };
  // Declares the grasp check and demo.* parameters, then creates the services, the pick client and
  // the /run_demo server.
  DemoRunner(rclcpp::Node & node, RobotContext & context, HandoverMotion & motion,
      const std::vector<CupMotionRegistration> & cup_motions, InitialPoseMotion * initial_motion,
      HeadDirector & head, SideSlot & side, FaultLatch & fault, Hooks hooks);

  // What TaskManager asks of the demo.
  void maintain(); // Pick requests and the grasp check, also with no demo running.
  void tick_demo();
  void request_stop();
  void drop_checkpoint() { demo_resumable_ = false; } // The only way in from outside the demo.
  bool active() const { return demo_goal_ != nullptr; }
  void describe_progress(msg::DemoStatus & status) const;
  bool stopping() const { return demo_goal_ && demo_cancel_requested_; }
  bool unsettled() const { return pick_client_->unsettled(); }
  bool demo_busy() const;
  bool independent_return() const { return demo_independent_return_; }
  bool left_return() const { return demo_left_return_; }
  CupMotion * demo_cup_module(const std::string & action);

private:
  friend class TaskManagerTestAccess;
  using DemoAction = demo_1f::action::RunDemo;
  using DemoHandle = rclcpp_action::ServerGoalHandle<DemoAction>;
  using PickAction = PickClient::Action;
  rclcpp::Node & node_;
  RobotContext & context_;
  HandoverMotion & motion_;
  const std::vector<CupMotionRegistration> & cup_motions_;
  InitialPoseMotion * initial_motion_;
  HeadDirector * head_;
  SideSlot & side_;
  FaultLatch & fault_;
  Hooks hooks_;

  static bool waits_for_side(Stage stage);
  bool demo_independent_return_{true};
  bool side_waiting_{false};
  bool demo_prepare_deferred_{false}; // REFINE_CUP early pick waits for the side to arrive.
  TimePoint side_wait_started_{};
  std::string side_wait_arm_; // Arm whose return the stage waited for (logged at the end).
  bool demo_left_return_{true};      // demo.left_return_after_refine
  // A pick request with the demo's notes on it. Every request the demo sends is one.
  struct DemoPickRequest : PickClient::Request {
    using Request::Request;
    // A prepared pick can report phases before its turn in the main sequence.
    StepProgress steps{"PICK_DYNAMIXEL"};
    bool owned{false}; // PICK_DYNAMIXEL has taken over this request.
    bool early{false}; // REFINE_CUP requested this pick before stage takeover; a cancel clears it.
    bool separate{false}; // Cell cluster separation push (no grasp/handover follows).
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
  // Right-hand grasp after a pick; never blocks. PICK_DYNAMIXEL waits for it if it may recover.
  std::unique_ptr<GraspChecker> grasp_; // Created where the grasp check parameters were read.
  // recovery/grasp_recovery.cpp: what the demo does with the check (the empty-grasp recovery).
  bool grasp_pending() const; // PICK_DYNAMIXEL must wait before it may end.
  void handle_empty_grasp();  // Recover and pick again, or end a single pick (menu 2).
  void forget_empty_grasps();
  int demo_empty_grasps_{0};       // Consecutive EMPTY picks since the last skip.
  bool demo_skips_active_{false};  // Skipped cells stay left out of the next picks.
  // demo_server.cpp: parameters, services and the /run_demo action callbacks.
  void setup_demo_server();
  rclcpp_action::GoalResponse accept_demo_goal(const DemoAction::Goal & request);
  rclcpp_action::CancelResponse cancel_demo_goal(const std::shared_ptr<DemoHandle> & handle);
  void begin_demo_goal(const std::shared_ptr<DemoHandle> & handle);
  static std::uint64_t next_request_identity(); // Run and pick request ids share one sequence.
  // tick_demo() steps. A bool helper returns true where the old code returned (no feedback this
  // tick). false may still have ended the demo (fail_demo_stage, decide_empty_basket):
  // publish_demo_feedback() checks demo_goal_ again.
  struct StageOutcome {
    bool done{false}, success{false}, retryable{false};
    bool empty_grasp{false}; // PICK_DYNAMIXEL: its grasp check found nothing in the hand.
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
  StageEnd stage_end(const StageOutcome & outcome) const; // What decide_stage_end() reads.
  bool apply_stage_outcome(const StageOutcome & outcome);
  void record_stage_success();
  // After a success, in this order: the stage's own steps, the next stage, the end of the demo.
  bool enter_next_stage();
  void finish_stage_steps(Stage done);
  void apply_demo_step(const DemoStep & step);
  bool finish_demo_step(DemoStep::Kind kind); // true: the demo has ended.
  void publish_demo_feedback();
  void start_demo_stage();
  void cancel_demo_motion();
  void finish_demo(bool success, const std::string & code, const std::string & detail,
      bool resumable = false);
  void finish_demo_now(bool success, const std::string & code, const std::string & detail,
      bool resumable);
  std::string send_pick_goal(bool hold, bool recover = false, bool skip_last = false); // '' when sent, else why (demo faulted).
  void prepare_pick();
  bool cancel_prepared_pick(); // A live request PICK_DYNAMIXEL has not taken over; true: cancelled.
  void fail_demo_stage(const std::string & code, const std::string & detail, bool retryable);
  CupMotion * demo_cup_motion_{nullptr}; // The demo's running cup stage.
  rclcpp_action::Server<DemoAction>::SharedPtr demo_server_;
  std::shared_ptr<DemoHandle> demo_goal_;
  std::uint64_t demo_run_id_{0};
  bool demo_resumable_{false};
  bool demo_blend_cup_{false};    // demo.blend_cup_lift_into_handover
  bool demo_cup_inserted_{false}; // PICK_CUP ran the handover path: HANDOVER_CUP starts at the grasp.
  void blend_cup_pick();          // PICK_CUP just started: hand it the handover's path.
  bool demo_cancel_requested_{false};
  // A latched fault stops a running demo like an operator cancel (once); nothing new starts.
  void stop_demo_for_fault();
  DemoRun run_; // Stage, command mode, round and cycle counters, stage times.
  std::string demo_cup_id_, demo_detail_;
  int demo_retries_{0}, demo_max_retries_{2};
  double demo_retry_delay_{1.0}, demo_pick_timeout_{180.0};
  TimePoint demo_stage_started_{};

  // recovery/cup_recovery.cpp: REFINE_CUP CUP_MOVED: left arm home holding the cell, new cup, APPROACH_CUP again.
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

  // recovery/cell_recovery.cpp: PICK_CLUSTER_BLOCKED: push exposed edge cell, return to observe,
  // and re-observe in the same PICK_DYNAMIXEL round (at most demo.cell_recovery_limit per round).
  struct CellRecovery {
    int number{0};
    bool sent{false};
    TimePoint started_at{};
  };
  void start_cell_recovery(const std::string & detail);
  void tick_cell_recovery();
  std::string send_cell_recovery_goal();
  int demo_cell_recoveries_{0};      // Used in this round (not reset by retries).
  int demo_cell_recovery_limit_{0};  // demo.cell_recovery_limit; 0 = disabled by default.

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
  using DemoProgress = std::variant<
      BetweenStages, StageRunning, RetryWait, CupRecovery, CellRecovery, PlaceGate, Finishing>;
  DemoProgress progress_;
  template <class State> bool in() const { return std::holds_alternative<State>(progress_); }

  // Cell rounds PICK_DYNAMIXEL -> HANDOVER -> APPROACH_CUP -> REFINE_CUP until the basket is empty.
  void finish_cell_round();
  // Loop mode (command "loop"): after RETURN_INITIAL the next cycle starts at PICK_DYNAMIXEL.
  void log_cycle_done();
  void start_next_cycle();
  void read_cells_per_basket(); // Only at a new demo or cycle: the running one keeps its count.
  void log_demo_summary();
  // Loop PLACE_CUP -> PICK_DYNAMIXEL: the pick starts once place_left_return was sent;
  // a refusal before motion (or a stop request) goes to RETURN_INITIAL instead.
  void tick_place_return_gate();
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_after_cycle_service_, reset_demo_service_;
  void decide_empty_basket(const std::string & pick_message);
  int demo_max_cell_rounds_{10};
  int demo_cells_per_basket_{0}; // Cup section after this many rounds per cycle; 0: basket check.
  double demo_basket_empty_max_age_{5.0};
};
} // namespace demo_1f
