#pragma once
#include "demo_1f/action/approach_cup.hpp"
#include "demo_1f/action/handover.hpp"
#include "demo_1f/action/run_demo.hpp"
#include "demo_1f/core/executor_port.hpp"
#include "demo_1f/core/head_command_port.hpp"
#include "demo_1f/core/side_motion_port.hpp"
#include "demo_1f/tasks/grasp_state.hpp"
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
  using PickAction = ffw_vision_msgs::action::PickDynamixel;
  using PickHandle = rclcpp_action::ClientGoalHandle<PickAction>;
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
  static bool waits_for_side(const std::string & stage);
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
  struct PickRequestId {
    std::uint64_t run;
    std::uint64_t request;
    bool operator==(const PickRequestId & other) const {
      return run == other.run && request == other.request;
    }
  };
  struct PickRequestContext {
    explicit PickRequestContext(PickRequestId value) : id(value) {}
    const PickRequestId id;
    bool pending{true}, goal_response_received{false}, result_received{false};
    bool dispatch_unknown{false};
    PickHandle::SharedPtr handle;
    PickAction::Feedback::ConstSharedPtr feedback;
    PickAction::Result::SharedPtr result;
    rclcpp_action::ResultCode result_code{rclcpp_action::ResultCode::UNKNOWN};
    bool cancel_wanted{false}, cancel_sent{false};
    bool owned{false}; // PICK_DYNAMIXEL has taken over this request.
    bool early{false}; // REFINE_CUP requested this pick before stage takeover.
    bool hold_requested{false}, holding{false}, held_at_entry{false};
    bool release_wanted{false}, release_sent{false}, release_response_received{false};
    bool release_timed_out{false};
    bool grasp_checked{false}; // The grasp check of this pick was started.
    bool handover_prepared{false}; // LIFT feedback asked for the handover's first bundle.
    std::string phase{"PICK_STARTING"}, release_error;
    std_srvs::srv::Trigger::Response::SharedPtr release_response;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture release_future;
    TimePoint sent_at{}, stage_started_at{}, cancel_requested_at{}, release_sent_at{};
  };
  using PickRequest = std::shared_ptr<PickRequestContext>;
  bool pick_in_flight() const;
  bool pick_action_unsettled() const;
  bool pick_release_pending() const;
  bool pick_unsettled() const;
  void maintain_pick_requests();
  void cancel_pick(const PickRequest & request);
  void on_pick_goal_response(const PickRequest & request, PickHandle::SharedPtr handle);
  void on_pick_feedback(const PickRequest & request, PickAction::Feedback::ConstSharedPtr feedback);
  void on_pick_result(const PickRequest & request, const PickHandle::WrappedResult & result);
  void on_pick_release_response(const PickRequest & request,
      std_srvs::srv::Trigger::Response::SharedPtr response);
  void poll_pick_release(const PickRequest & request);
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
  void setup_demo_server();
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
  void cancel_pick();
  void prepare_pick();
  void tick_pick_release();
  void fail_demo_stage(const std::string & code, const std::string & detail, bool retryable);
  CupMotion * demo_cup_module(const std::string & action);
  bool demo_busy() const;
  rclcpp_action::Server<DemoAction>::SharedPtr demo_server_;
  rclcpp_action::Client<PickAction>::SharedPtr pick_client_;
  std::shared_ptr<DemoHandle> demo_goal_;
  PickRequest pick_;
  std::vector<PickRequest> pick_requests_;
  std::uint64_t demo_run_id_{0};
  bool demo_stage_active_{false};
  bool demo_retry_wait_{false}, demo_resumable_{false}, demo_pick_only_{false};
  bool demo_initial_only_{false};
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
  std::string demo_stage_, demo_completed_stage_;
  std::string demo_cup_id_, demo_detail_;
  int demo_retries_{0}, demo_max_retries_{2};
  double demo_retry_delay_{1.0}, demo_pick_timeout_{180.0};
  TimePoint demo_deadline_{}, demo_stage_started_{};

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
  std::optional<CupRecovery> cup_recovery_;
  std::optional<TimePoint> cup_fresh_after_; // APPROACH_CUP uses only cup images after this.
  bool cup_via_done_{false}; // The left arm reached left_home_via for this recovery approach.

  // PICK_DYNAMIXEL requested at REFINE_CUP start; held before motion until released.
  bool demo_prepare_pick_{false};
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr pick_release_client_;
  struct DemoFinish {
    bool success;
    std::string code, detail;
    bool resumable;
  };
  std::optional<DemoFinish> demo_finish_; // Sent once an unowned pick request has ended.
  TimePoint demo_finish_deadline_{};

  // Cell rounds PICK_DYNAMIXEL -> HANDOVER -> APPROACH_CUP -> REFINE_CUP until the basket is empty.
  enum class BasketVerdict { Unknown, HasCell, EmptyConfirmed };
  void enter_demo_stage(const std::string & stage);
  void finish_cell_round();
  // Loop mode (command "loop"): after RETURN_INITIAL the next cycle starts at PICK_DYNAMIXEL.
  void log_cycle_done();
  void start_next_cycle();
  void log_demo_summary();
  bool loop_continues() const { return demo_loop_ && !demo_stop_after_cycle_; }
  // Loop PLACE_CUP -> PICK_DYNAMIXEL: the pick starts once place_left_return was sent;
  // a refusal before motion (or a stop request) goes to RETURN_INITIAL instead.
  void tick_place_return_gate();
  bool place_return_gate_{false};
  bool demo_loop_{false}, demo_stop_after_cycle_{false};
  int demo_cycles_{0}; // Completed cycles of this loop run.
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_after_cycle_service_;
  void decide_empty_basket(const std::string & pick_message);
  int demo_max_cell_rounds_{10};
  int demo_cells_per_basket_{0}; // Cup section after this many rounds per cycle; 0: basket check.
  double demo_basket_empty_max_age_{5.0};
  int demo_rounds_{0};       // Toward demo.max_cell_rounds; a resume after the limit restarts it.
  int demo_total_rounds_{0}; // Since the last start command.
  bool demo_round_limit_hit_{false};
  BasketVerdict demo_basket_{BasketVerdict::Unknown};
  std::map<std::string, double> demo_round_stage_seconds_;
  double demo_cell_seconds_{0}, demo_cup_seconds_{0};
  std::vector<std::pair<std::string, double>> demo_stage_seconds_; // Non-cell stages, in order.
  TimePoint demo_started_{}, demo_stage_entered_{};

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
