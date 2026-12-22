#include "demo_1f/tasks/demo_runner.hpp"
#include "demo_1f/tasks/demo_flow.hpp"
#include "demo_1f/tasks/demo_recovery.hpp"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <future>
#include <map>
#include <optional>
#include <stdexcept>
#include <utility>

namespace demo_1f {
namespace {
TimePoint after(double seconds) {
  return Clock::now() + std::chrono::duration_cast<Clock::duration>(
                            std::chrono::duration<double>(seconds));
}

} // namespace

DemoRunner::DemoRunner(rclcpp::Node & node, RobotContext & context, HandoverMotion & motion,
    const std::vector<CupMotionRegistration> & cup_motions, InitialPoseMotion * initial_motion,
    HeadDirector & head, SideSlot & side, FaultLatch & fault, Hooks hooks)
    : node_(node), context_(context), motion_(motion), cup_motions_(cup_motions),
      initial_motion_(initial_motion), head_(&head), side_(side), fault_(fault),
      hooks_(std::move(hooks)) {
  grasp_ = std::make_unique<GraspChecker>(node, context_);
  setup_demo_server();
}

bool DemoRunner::waits_for_side(Stage stage) {
  // Stages that move the side arm or both arms start only after the side has arrived.
  // PICK_DYNAMIXEL moves only the right arm: it waits for a right side return (tick_demo).
  return stage == Stage::Handover || stage == Stage::PickCup || stage == Stage::HandoverCup || stage == Stage::PourCup || stage == Stage::HandoverCupBack ||
         stage == Stage::InitializeRobot || stage == Stage::ReturnInitial;
}

std::uint64_t DemoRunner::next_request_identity() {
  static std::atomic<std::uint64_t> sequence{0};
  return ++sequence;
}

void DemoRunner::stop_demo_for_fault() {
  if (!demo_goal_ || !fault_.latched() || demo_cancel_requested_) return;
  RCLCPP_ERROR(node_.get_logger(), "Demo stops at %s for the fault %s", to_string(run_.stage).c_str(),
      fault_.code().c_str());
  demo_cancel_requested_ = true;
  side_.left_deferred = false;
  cancel_demo_motion();
  side_.cancel();
}

void DemoRunner::maintain() {
  pick_client_->maintain();
  grasp_->tick();
}

void DemoRunner::request_stop() {
  demo_cancel_requested_ = true;
  cancel_demo_motion();
}

bool DemoRunner::demo_busy() const {
  return demo_goal_ || pick_client_->unsettled() || fault_.latched();
}

CupMotion * DemoRunner::demo_cup_module(const std::string & action) {
  for (auto & module : cup_motions_) {
    if (module.action_name == action) return &module.motion;
  }
  return nullptr;
}

void DemoRunner::cancel_demo_motion() {
  pick_client_->cancel_all();
  motion_.discard_prepared();
  if (run_.stage == Stage::Handover) motion_.cancel();
  if ((run_.stage == Stage::InitializeRobot || run_.stage == Stage::ReturnInitial) && initial_motion_)
    initial_motion_->cancel();
  if (demo_cup_motion_ && demo_goal_) demo_cup_motion_->cancel();
  head_->cancel();
}

void DemoRunner::start_demo_stage() {
  demo_stage_started_ = Clock::now();
  progress_ = StageRunning{};
  demo_prepare_deferred_ = false;
  head_->new_stage_run(); // Each stage run may turn the head at its phases again.
  if (side_waiting_) {
    side_waiting_ = false;
    RCLCPP_INFO(node_.get_logger(), "%s waited %.1f s for the %s arm return",
        to_string(run_.stage).c_str(), elapsed(side_wait_started_), side_wait_arm_.c_str());
  }
  std::string reason;
  if (run_.stage == Stage::InitializeRobot || run_.stage == Stage::ReturnInitial) {
    head_->cancel(); // The initial sequence moves the head through MoveIt on the same controller.
    if (!initial_motion_ || !initial_motion_->start(reason)) {
      finish_demo(false, "NOT_READY", reason.empty() ? "Initial pose module missing" : reason, true);
    }
    return;
  }
  head_->command(to_string(run_.stage)); // Runs beside the stage; its outcome is only logged.
  // After a cup recovery the right arm is already home: no second right return.
  if (run_.stage == Stage::ApproachCup && side_.port() && demo_independent_return_ &&
      !motion_.side_return_started() && !cup_fresh_after_ && !side_.start(reason)) {
    // Nothing moved: handled like the stage's other failures before motion.
    fail_demo_stage("SIDE_BEFORE_MOTION", reason,
        demo_can_retry(to_string(run_.stage), "SIDE_BEFORE_MOTION"));
    return;
  }
  if (run_.stage == Stage::PickDynamixel) {
    if (pick() && pick()->early) { // Requested during REFINE_CUP: take it over instead of a new request.
      pick()->early = false;
      pick()->owned = true;
      pick()->stage_started_at = demo_stage_started_;
      pick()->held_at_entry = pick()->holding;
      if (pick()->result) {
        RCLCPP_INFO(node_.get_logger(),
            "Prepared pick: sent %.1f s before PICK_DYNAMIXEL and already finished (%s)",
            elapsed(pick()->sent_at),
            pick()->result->error_code.empty() ? "no code" : pick()->result->error_code.c_str());
        return; // tick_demo handles the result as if it arrived now.
      }
      pick()->release_wanted = true;
      demo_detail_ = pick()->holding ? "Prepared pick holding; releasing" :
                                     "Prepared pick still planning";
      return;
    }
    const auto error = send_pick_goal(false);
    if (!error.empty()) finish_demo(false, "STOP_UNCONFIRMED", error);
    return;
  }
  if (run_.stage == Stage::Handover) {
    if (!hooks_.start_handover("right_to_left", reason)) {
      finish_demo(false, "HANDOVER_NOT_READY", reason);
    }
    return;
  }
  // Cup stage -> action and the hand that holds or takes the cup.
  static const std::map<Stage, std::pair<std::string, std::string>> cup_stages = {
      {Stage::ApproachCup, {"/approach_cup", "left"}}, {Stage::RefineCup, {"/refine_cup", "left"}},
      {Stage::PickCup, {"/pick_cup", "left"}},
      {Stage::HandoverCup, {"/handover_cup", "left"}}, {Stage::PourCup, {"/pour_cup", "right"}},
      {Stage::HandoverCupBack, {"/handover_cup_back", "right"}}, {Stage::PlaceCup, {"/place_cup", "left"}}};
  const auto stage = cup_stages.find(run_.stage);
  demo_cup_motion_ = stage == cup_stages.end() ? nullptr : demo_cup_module(stage->second.first);
  const auto arm = stage == cup_stages.end() ? std::string() : stage->second.second;
  if (demo_independent_return_ &&
      (run_.stage == Stage::HandoverCupBack || run_.stage == Stage::PlaceCup) &&
      !side_.cup_return_ready(reason, run_.stage == Stage::HandoverCupBack && demo_cup_motion_ ?
          std::optional(demo_cup_motion_->side_return_sequence()) : std::nullopt)) {
    finish_demo(false, "NOT_READY", reason, false);
    return;
  }
  if (!demo_cup_motion_ || !demo_cup_motion_->start(arm, demo_cup_id_, reason, true)) {
    finish_demo(false, "NOT_READY", reason.empty() ? "Cup module missing" : reason, true);
    return;
  }
  // Recovery: the cup saved before the left arm went home is never used.
  if (run_.stage == Stage::ApproachCup) demo_cup_motion_->require_cup_after(cup_fresh_after_);
  if (run_.stage == Stage::PickCup) {
    demo_cup_inserted_ = false;
    if (demo_blend_cup_) blend_cup_pick();
  }
  if (run_.stage == Stage::HandoverCup && demo_cup_inserted_) {
    RCLCPP_INFO(node_.get_logger(), "HANDOVER_CUP starts at the grasp: PICK_CUP already "
        "inserted the right hand");
    demo_cup_motion_->begin_after_insert();
  }
  if (run_.stage == Stage::PlaceCup && demo_independent_return_ &&
      !side_.start_place(reason)) {
    demo_cup_motion_->cancel();
    fail_demo_stage("SIDE_BEFORE_MOTION", reason, false);
    return;
  }
  if (run_.stage == Stage::RefineCup || (run_.stage == Stage::PlaceCup && run_.loop_continues())) {
    // The early pick moves the side arm: it waits until the side return has arrived.
    demo_prepare_deferred_ = side_.active();
    if (!demo_prepare_deferred_) prepare_pick();
  }
}

void DemoRunner::blend_cup_pick() {
  std::string why;
  auto * next = demo_cup_module("/handover_cup");
  auto steps = next ? next->continuous_steps(why) : std::vector<Step>{};
  if (!next) why = "handover module missing";
  const bool have_steps = !steps.empty();
  if (have_steps && demo_cup_motion_->continue_into(std::move(steps), "right")) return;
  RCLCPP_INFO(node_.get_logger(), "Cup lift does not blend into the handover: %s",
      have_steps ? "the pick module does not support it" : why.c_str());
}

std::string DemoRunner::send_pick_goal(bool hold, bool recover, bool skip_last) {
  if (pick_client_->release_pending()) return "An earlier pick release has no processing confirmation";
  if (fault_.latched() || pick_client_->unsettled()) {
    fault_.latch("STOP_UNCONFIRMED", "An earlier pick request has no confirmed final stop");
    return "An earlier pick request has no confirmed final stop";
  }
  grasp_->drop(); // A new pick: the old grasp no longer matters.
  const auto request = std::make_shared<DemoPickRequest>(
      PickClient::RequestId{demo_run_id_, next_request_identity()});
  request->owned = !hold;
  request->early = request->hold_requested = hold;
  request->sent_at = Clock::now();
  request->stage_started_at = demo_stage_started_;
  PickAction::Goal goal;
  goal.execute = true;
  goal.move_to_observe = false; // Full demo initializes first; pick-only uses the operator's current pose.
  goal.hold_before_motion = hold;
  goal.recover = recover;
  goal.skip_last = skip_last;
  goal.keep_skips = demo_skips_active_;
  const auto error = pick_client_->send(request, goal);
  if (request->dispatch_unknown) request->early = false; // Never taken over.
  return error;
}

bool DemoRunner::pick_wanted(const PickClient::RequestPtr & request) const {
  return request->id.run == demo_run_id_ && demo_goal_ && !demo_cancel_requested_ &&
         !fault_.latched();
}

// Inside the feedback callback, so the handover planning starts with the lift itself.
void DemoRunner::on_pick_feedback(const PickRequest & request,
    const PickAction::Feedback & feedback) {
  if (request == pick() && request->id.run == demo_run_id_ && demo_goal_ &&
      !request->early && !request->cancel_wanted) demo_detail_ = feedback.detail;
  // The lift's planned end is where HANDOVER starts: prepare its first bundle meanwhile.
  const auto & names = feedback.end_joint_names;
  if (request == pick() && request->owned && !request->handover_prepared &&
      request->id.run == demo_run_id_ && demo_goal_ && run_.stage == Stage::PickDynamixel &&
      !run_.pick_only && !run_.initial_only && !demo_cancel_requested_ && !fault_.latched() &&
      !request->cancel_wanted && feedback.phase == "LIFT" && !names.empty() &&
      names.size() == feedback.end_positions.size()) {
    request->handover_prepared = true;
    std::map<std::string, double> start;
    for (size_t i = 0; i < names.size(); ++i) start[names[i]] = feedback.end_positions[i];
    motion_.prepare("right_to_left", start);
  }
}

void DemoRunner::on_pick_result(const PickRequest & request) {
  if (request->handover_prepared && !request->result->success) motion_.discard_prepared();
}

void DemoRunner::prepare_pick() {
  if (!demo_prepare_pick_ || run_.pick_only || run_.initial_only) return;
  std::string reason;
  if (run_.stage == Stage::RefineCup && run_.rounds + 1 >= demo_max_cell_rounds_) {
    reason = "this round reaches demo.max_cell_rounds";
  } else if (run_.stage == Stage::RefineCup && demo_cells_per_basket_ > 0 &&
             run_.total_rounds + 1 >= demo_cells_per_basket_) {
    reason = "this round reaches demo.cells_per_basket";
  } else if (pick_client_->unsettled()) {
    reason = "an earlier pick request is still ending";
  } else if (demo_cancel_requested_ || fault_.latched()) {
    reason = "demo stopping";
  } else if (!pick_client_->action_ready() || !pick_client_->release_ready()) {
    reason = "pick backend or /dynamixel_pick/release unavailable";
  } else if (!initial_motion_) {
    reason = "initial pose module missing";
  } else if (!initial_motion_->at_initial_pose("right", reason)) {
    reason = "right arm not still at the initial pose: " + reason;
  }
  if (!reason.empty()) {
    RCLCPP_INFO(node_.get_logger(), "Prepared pick: not sent (%s)", reason.c_str());
    return;
  }
  const auto error = send_pick_goal(true);
  if (!error.empty()) {
    RCLCPP_ERROR(node_.get_logger(), "Prepared pick: dispatch failed: %s", error.c_str());
    demo_cancel_requested_ = true; // The fault is latched: REFINE_CUP stops, the demo ends faulted.
    cancel_demo_motion();
  }
}

void DemoRunner::finish_demo(bool success, const std::string & code,
    const std::string & detail, bool resumable) {
  if (!demo_goal_) return;
  if (pick_client_->in_flight() && (!pick() || !pick()->owned)) {
    // A prepared pick request is live: cancel it and finish once its final result is in.
    pick_client_->cancel_all();
    if (!in<Finishing>()) progress_ = Finishing{{success, code, detail, resumable}, after(10.0)};
    return;
  }
  finish_demo_now(success, code, detail, resumable);
}

void DemoRunner::finish_demo_now(bool success, const std::string & stage_code,
    const std::string & stage_detail, bool resumable) {
  if (!demo_goal_) return;
  std::string code = stage_code, detail = stage_detail;
  if (fault_.latched() && (success || (code != "STOP_UNCONFIRMED" && code != "SCENE_UNCONFIRMED" &&
                                       code != "PICK_RELEASE_FAILED"))) {
    // A latched fault is never reported as a success or an ordinary stop.
    success = false;
    code = fault_.code();
    detail = fault_.detail() + (detail.empty() ? "" : "; " + detail);
  }
  motion_.discard_prepared(); // Nothing follows the last stage.
  demo_resumable_ = resumable && !fault_.latched() && !demo_cancel_requested_;
  auto result = std::make_shared<DemoAction::Result>();
  result->success = success;
  result->error_code = code;
  result->message = detail;
  result->last_completed_stage = to_string(run_.completed);
  result->holding_state = "UNVERIFIED";
  result->can_resume = demo_resumable_;
  context_.set_task(success ? "SUCCEEDED" : demo_resumable_ ? "WAITING_FOR_OPERATOR" : "FAILED",
      "right_to_left", code, detail);
  if (demo_goal_->is_canceling()) demo_goal_->canceled(result);
  else if (success) demo_goal_->succeed(result);
  else demo_goal_->abort(result);
  RCLCPP_INFO(node_.get_logger(), "Demo %s: %s", success ? "SUCCEEDED" : "STOPPED", detail.c_str());
  if (!run_.pick_only && !run_.initial_only) log_demo_summary();
  demo_goal_.reset();
  demo_cup_motion_ = nullptr;
  progress_ = BetweenStages{}; // Also ends Finishing, a retry wait or a cup recovery.
  hooks_.publish_status();
}

void DemoRunner::log_demo_summary() {
  RCLCPP_INFO(node_.get_logger(),
      "Demo summary: rounds %d, cell section %.1f s, cup section %.1f s, total %.1f s",
      run_.total_rounds, run_.cell_seconds, run_.cup_seconds, elapsed(run_.started));
  if (run_.stage_seconds.empty()) return;
  std::string text; // Each from its stage entry (waits for the other arm included).
  for (const auto & [stage, value] : run_.stage_seconds) {
    char part[64];
    std::snprintf(part, sizeof(part), "%s%s %.1f s", text.empty() ? "" : ", ", stage.c_str(),
        value);
    text += part;
  }
  RCLCPP_INFO(node_.get_logger(), "Demo stages outside the cell rounds: %s", text.c_str());
}

void DemoRunner::log_cycle_done() {
  ++run_.cycles;
  RCLCPP_INFO(node_.get_logger(), "Cycle %d done in %.1f s: %d cell round(s)", run_.cycles,
      elapsed(run_.started), run_.total_rounds);
}

void DemoRunner::tick_place_return_gate() {
  const auto fallback = [this](const std::string & why) {
    progress_ = BetweenStages{};
    if (pick_client_->in_flight() && (!pick() || !pick()->owned)) pick_client_->cancel_all(); // Prepared, unused.
    RCLCPP_WARN(node_.get_logger(), "Loop: %s; RETURN_INITIAL instead of the next pick",
        why.c_str());
    run_.enter(Stage::ReturnInitial, Clock::now());
    context_.set_phase(to_string(run_.stage), to_string(run_.completed));
    demo_detail_ = "Starting " + to_string(run_.stage);
  };
  if (run_.stop_after_cycle) {
    fallback("stop after this cycle requested");
    return;
  }
  if (side_.left_deferred) {
    demo_detail_ = "Waiting for the right arm return before place_left_return";
    return;
  }
  const auto side = side_.port()->result();
  if (side_.port()->active_arm() != "left") {
    fallback("place_left_return did not start");
    return;
  }
  if (side.state == ExecutionState::Failed && side.retryable_before_motion) {
    fallback("place_left_return failed before motion: " + side.code + ": " + side.detail);
    return;
  }
  if (!(side.state == ExecutionState::Succeeded ||
          (side.state == ExecutionState::Running && side.motion_sent))) {
    // Still preparing; other outcomes end the demo through the side failure checks.
    demo_detail_ = "Waiting for place_left_return to be sent before PICK_DYNAMIXEL";
    return;
  }
  progress_ = BetweenStages{};
  RCLCPP_INFO(node_.get_logger(), "Loop: place_left_return %s; next cycle starts at the pick",
      side.state == ExecutionState::Succeeded ? "done" : "sent");
  start_next_cycle(); // The next tick starts PICK_DYNAMIXEL beside the left return.
  context_.set_phase(to_string(run_.stage), to_string(run_.completed));
}

void DemoRunner::start_next_cycle() {
  log_cycle_done();
  log_demo_summary();
  run_.start_cycle(Clock::now());
}

void DemoRunner::fail_demo_stage(const std::string & code,
    const std::string & detail, bool retryable) {
  if (code == "STOP_UNCONFIRMED" || code == "SCENE_UNCONFIRMED") fault_.latch(code, detail);
  const bool operator_only = demo_operator_only(to_string(run_.stage), code);
  retryable = (retryable || operator_only) && !fault_.latched() && !demo_cancel_requested_ &&
              !hooks_.cup_motion_blocked();
  if (retryable && !operator_only && demo_retries_ < demo_max_retries_) {
    if (pick_client_->in_flight() && (!pick() || !pick()->owned)) pick_client_->cancel_all(); // REFINE_CUP retry.
    ++demo_retries_;
    progress_ = RetryWait{after(demo_retry_delay_)};
    demo_detail_ = "Retry " + std::to_string(demo_retries_) + ": " + detail;
    return;
  }
  if (retryable && side_.port() &&
      demo_cup_recovery(to_string(run_.stage), code, demo_cup_recoveries_, demo_cup_recovery_limit_)) {
    start_cup_recovery(detail);
    return;
  }
  if (operator_only && code == "CUP_MOVED" && demo_cup_recovery_limit_ > 0 &&
      demo_cup_recoveries_ >= demo_cup_recovery_limit_) {
    finish_demo(false, code, detail + "; operator wait after " +
        std::to_string(demo_cup_recoveries_) + " recoveries", retryable);
    return;
  }
  finish_demo(false, code, detail, retryable);
}

std::string DemoRunner::cup_recovery_count(int number) const {
  return number > 0 ? std::to_string(number) + "/" + std::to_string(demo_cup_recovery_limit_) :
                      std::string("resume");
}

void DemoRunner::start_cup_recovery(const std::string & detail) {
  const int number = ++demo_cup_recoveries_;
  const auto count = cup_recovery_count(number);
  RCLCPP_WARN(node_.get_logger(), "Cup recovery %s: %s; left arm to the initial pose holding the cell",
      count.c_str(), detail.c_str());
  if (pick_client_->in_flight() && (!pick() || !pick()->owned)) pick_client_->cancel_all(); // As the REFINE_CUP retry.
  demo_prepare_deferred_ = false;
  demo_cup_motion_ = nullptr;
  std::string reason;
  const auto saved = context_.tracked_head_cup(demo_cup_id_, 3600.0, reason);
  progress_ = CupRecovery{number,
      saved ? std::optional<geometry_msgs::msg::Point>(saved->observation.body_position) :
              std::nullopt,
      std::nullopt, side_.left_seconds};
  demo_detail_ = "CUP_RECOVERY " + count + ": left arm to the initial pose holding the cell";
  context_.set_phase("CUP_RECOVERY", to_string(run_.completed));
  // left_return has joint steps only: the gripper stays closed on the cell.
  side_.left_sequence = "left_return";
  side_.left_deferred = side_.active(); // A running right return keeps the slot first.
  if (!side_.left_deferred && !side_.start_left(side_.left_sequence)) {
    finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
        ": left arm return not started; the left hand still holds the cell above the moved cup",
        true);
  }
}

void DemoRunner::start_cup_via() {
  // From the initial pose a direct PTP may fail and its OMPL fallback hit the cup:
  // left_home_via -> above the cup retraces the normal left_return path.
  const int number = demo_cup_recoveries_; // 0 after a resume
  const auto count = cup_recovery_count(number);
  RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: left arm to left_home_via before the approach",
      count.c_str());
  progress_ = CupRecovery{number, std::nullopt, std::nullopt, side_.left_seconds, true};
  demo_detail_ = "CUP_RECOVERY " + count + ": left arm to left_home_via holding the cell";
  context_.set_phase("CUP_RECOVERY", to_string(run_.completed));
  // Joint steps only: the gripper stays closed on the cell.
  side_.left_sequence = kCupRecoverVia;
  side_.left_deferred = side_.active(); // A running return keeps the slot first.
  if (!side_.left_deferred && !side_.start_left(side_.left_sequence)) {
    finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
        ": left arm move to left_home_via not started; the left hand still holds the cell at "
        "the initial pose", true);
  }
}

void DemoRunner::tick_cup_recovery() {
  auto & recovery = std::get<CupRecovery>(progress_);
  const auto count = cup_recovery_count(recovery.number);
  if (recovery.via) {
    if (side_.left_deferred) {
      demo_detail_ = "CUP_RECOVERY " + count + ": waiting for the other arm return first";
      return;
    }
    if (side_.active()) return;
    const auto side = side_.port()->result();
    if (!side_.left() || side_.sequence() != kCupRecoverVia ||
        side.state != ExecutionState::Succeeded) {
      // After-motion failures already ended the demo through side_.failure.
      finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
          ": left arm move to left_home_via did not run (" + side.code + ": " + side.detail +
          "); the left hand still holds the cell at the initial pose", true);
      return;
    }
    side_.left_seconds = recovery.previous_left_seconds; // Inside APPROACH_CUP's time.
    cup_via_done_ = true;
    progress_ = BetweenStages{}; // recovery is gone from here on.
    RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: left arm at left_home_via; starting "
        "APPROACH_CUP", count.c_str());
    context_.set_phase(to_string(run_.stage), to_string(run_.completed));
    demo_detail_ = "Starting " + to_string(run_.stage);
    return;
  }
  if (!recovery.arrived) {
    if (side_.left_deferred) {
      demo_detail_ = "CUP_RECOVERY " + count + ": waiting for the right arm return first";
      return;
    }
    if (side_.active()) {
      demo_detail_ = "CUP_RECOVERY " + count + ": left arm to the initial pose holding the cell";
      return;
    }
    const auto side = side_.port()->result();
    if (!side_.left() || side_.port()->active_arm() != "left" ||
        side.state != ExecutionState::Succeeded) {
      // After-motion failures already ended the demo through side_.failure.
      finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
          ": left arm return did not run (" + side.code + ": " + side.detail +
          "); the left hand still holds the cell above the moved cup", true);
      return;
    }
    recovery.arrived = Clock::now();
    side_.left_seconds = recovery.previous_left_seconds; // The round summary keeps its own.
    RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: left arm at the initial pose; waiting up "
        "to %.1f s for a new cup estimate", count.c_str(), demo_cup_recover_timeout_);
    demo_detail_ = "CUP_RECOVERY " + count + ": waiting for a new cup estimate";
  }
  const TimePoint arrived = *recovery.arrived;
  std::string reason;
  const auto cup =
      context_.tracked_head_cup(demo_cup_id_, demo_cup_recover_timeout_ + 5.0, reason);
  // Fresh: received and image-stamped after the arrival; the saved cup never counts.
  const bool fresh = cup && cup->received >= arrived && context_.cup_acquired_after(*cup, arrived);
  if (!fresh && elapsed(arrived) <= demo_cup_recover_timeout_) return;
  const auto previous = recovery.previous;
  // Inside the round, under the stage that failed (REFINE_CUP, or APPROACH_CUP for a cup view).
  run_.add_round_time(Clock::now());
  cup_fresh_after_ = arrived;
  cup_via_done_ = false; // APPROACH_CUP starts with the via move (start_cup_via).
  progress_ = BetweenStages{}; // recovery is gone from here on.
  demo_retries_ = 0;
  run_.enter(Stage::ApproachCup, Clock::now());
  if (!fresh) {
    char text[64];
    std::snprintf(text, sizeof(text), "%.1f", demo_cup_recover_timeout_);
    finish_demo(false, "CUP_NOT_FOUND", "Cup recovery " + count +
        ": no new confirmed cup estimate within " + text +
        " s after the left arm reached the initial pose (still holding the cell): " +
        (reason.empty() ? "only the cup saved before the recovery" : reason) +
        "; place the cup in view of the left wrist camera and resume (left arm to "
        "left_home_via, then APPROACH_CUP)", true);
    return;
  }
  const auto & p = cup->observation.body_position;
  if (previous) {
    RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: new cup at (%.0f, %.0f) mm, moved %.0f mm "
        "from the previous saved cup", count.c_str(), p.x * 1000, p.y * 1000,
        std::hypot(p.x - previous->x, p.y - previous->y) * 1000);
  } else {
    RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: new cup at (%.0f, %.0f) mm, no previous "
        "saved cup to compare", count.c_str(), p.x * 1000, p.y * 1000);
  }
  context_.set_phase(to_string(run_.stage), to_string(run_.completed));
  demo_detail_ = "Starting " + to_string(run_.stage);
}

void DemoRunner::finish_cell_round() {
  const auto round = run_.finish_round();
  char side_text[48] = "not used";
  if (side_.right_seconds >= 0) {
    std::snprintf(side_text, sizeof(side_text), "%.1f s", side_.right_seconds);
  } else if (side_.active() && !side_.left()) {
    std::snprintf(side_text, sizeof(side_text), "still running");
  }
  // The left return starts after this summary; it reports the previous round's return.
  char left_text[48] = "not used";
  if (side_.left_seconds >= 0) {
    std::snprintf(left_text, sizeof(left_text), "%.1f s", side_.left_seconds);
  }
  RCLCPP_INFO(node_.get_logger(),
      "Round %d done in %.1f s: PICK_DYNAMIXEL %.1f s, HANDOVER %.1f s, "
      "left APPROACH_CUP %.1f s, REFINE_CUP %.1f s, %s arm return %s, "
      "previous left arm return %s",
      round.number, round.seconds, round.pick, round.handover, round.approach, round.refine,
      side_.port() ? side_.port()->arm().c_str() : "side",
      side_text, left_text);
  side_.right_seconds = side_.left_seconds = -1;
  demo_cup_recoveries_ = 0; // Each round gets the full recovery count.
  cup_fresh_after_.reset();
  run_.enter(Stage::PickDynamixel, Clock::now());
}

void DemoRunner::decide_empty_basket(const std::string & pick_message) {
  // The pick's "no object twice" counts only while the wrist observer saw the basket recently.
  const auto basket = context_.basket();
  std::optional<double> age;
  if (basket && basket->header.frame_id == context_.planning_frame()) {
    age = (context_.now() - rclcpp::Time(basket->header.stamp)).seconds();
  }
  const bool fresh = age && *age <= demo_basket_empty_max_age_;
  run_.basket = fresh ? BasketVerdict::EmptyConfirmed : BasketVerdict::Unknown;
  char age_text[32] = "none";
  if (age) std::snprintf(age_text, sizeof(age_text), "%.1f s", *age);
  RCLCPP_INFO(node_.get_logger(),
      "Basket check: %s, rounds completed %d, basket age %s, pick: %s",
      fresh ? "EMPTY_CONFIRMED" : "UNKNOWN", run_.total_rounds, age_text, pick_message.c_str());
  if (!fresh) {
    fail_demo_stage("BASKET_UNKNOWN",
        std::string("Pick found no object but the basket view is ") +
            (age ? "older than demo.basket_empty_max_age" : "missing or not in the planning frame") +
            "; cup section not started; " + pick_message,
        true);
    return;
  }
  run_.drop_round(Clock::now());
  progress_ = BetweenStages{};
  forget_empty_grasps();
  demo_retries_ = 0;
  run_.enter(Stage::PickCup, Clock::now());
  context_.set_phase(to_string(run_.stage), to_string(run_.completed));
  demo_detail_ = "Basket empty confirmed; starting " + to_string(run_.stage);
}

// One demo tick, in this order: a deferred finish, the fault and cancel stops, the side return
// watch, then the waiting or running stage, then feedback. Helpers returning true end the tick.
void DemoRunner::tick_demo() {
  if (!demo_goal_) return;
  if (in<Finishing>()) {
    finish_deferred_demo();
    return;
  }
  stop_demo_for_fault(); // Faults latched by callbacks (pick, release) since the last tick.
  if (finish_between_stages()) return;
  stop_stage_for_side_failure();
  start_deferred_prepare();
  if (const auto * wait = std::get_if<RetryWait>(&progress_)) {
    if (Clock::now() >= wait->until) progress_ = BetweenStages{};
  } else if (in<CupRecovery>()) {
    tick_cup_recovery();
  } else if (in<PlaceGate>()) {
    tick_place_return_gate();
  } else if (in<BetweenStages>()) {
    if (wait_or_start_stage()) return;
  } else if (tick_running_stage()) {
    return;
  }
  publish_demo_feedback();
}

void DemoRunner::finish_deferred_demo() {
  auto [finish, deadline] = std::get<Finishing>(progress_); // Copies: finish_demo_now resets it.
  if (pick_client_->in_flight()) {
    if (Clock::now() < deadline) return;
    // No final result after cancel: the backend stop is unknown.
    fault_.latch("STOP_UNCONFIRMED", "Prepared pick request did not end after cancel");
    finish_demo_now(false, "STOP_UNCONFIRMED",
        "Prepared pick request did not end after cancel; " + finish.detail, false);
    return;
  }
  if (pick_client_->action_unsettled()) {
    fault_.latch("STOP_UNCONFIRMED", "Prepared pick request has no confirmed final stop");
    finish = {false, "STOP_UNCONFIRMED", finish.detail, false};
  }
  finish_demo_now(finish.success, finish.code, finish.detail, finish.resumable);
}

bool DemoRunner::finish_between_stages() {
  if (demo_cancel_requested_ && !in<StageRunning>()) {
    finish_demo(false, "CANCELLED", fault_.latched() ? "Stopped between stages; grippers unchanged" :
        "Cancelled between stages; grippers unchanged");
    return true;
  }
  if (side_.failure && !demo_cancel_requested_ && !in<StageRunning>()) {
    const auto failure = *side_.failure;
    side_.failure.reset();
    finish_demo(false, failure.code, failure.detail, false);
    return true;
  }
  return false;
}

void DemoRunner::stop_stage_for_side_failure() {
  const bool handover_fallback = side_.failure && side_.failure->before_motion &&
      ((run_.stage == Stage::Handover && motion_.side_return_started()) ||
          (run_.stage == Stage::HandoverCupBack && demo_cup_motion_ &&
              demo_cup_motion_->side_return_started()));
  if (side_.failure && !handover_fallback && !demo_cancel_requested_ && !side_.stage_stop_sent) {
    side_.stage_stop_sent = true; // The stage stops; its end reports the side failure.
    if (demo_cup_motion_) demo_cup_motion_->cancel();
    if (run_.stage == Stage::PickDynamixel) pick_client_->cancel_all(); // Runs beside the left return.
  }
}

void DemoRunner::start_deferred_prepare() {
  if (demo_prepare_deferred_ && in<StageRunning>() && !side_.active() &&
      (run_.stage == Stage::RefineCup || (run_.stage == Stage::PlaceCup && run_.loop_continues()))) {
    demo_prepare_deferred_ = false;
    if (side_.port()->result().state == ExecutionState::Succeeded) prepare_pick();
  }
}

bool DemoRunner::wait_or_start_stage() {
  // The cell pick runs beside the left return, never beside a right one.
  const bool pick_waits =
      side_.port() && run_.stage == Stage::PickDynamixel && side_.port()->active_arm() != "left";
  const bool place_waits_for_stop = side_.port() && run_.stage == Stage::PlaceCup &&
      side_.sequence() == "cup_back_right_return" &&
      side_.port()->result().state == ExecutionState::Cancelling;
  if ((waits_for_side(run_.stage) || pick_waits || place_waits_for_stop) && side_.active()) {
    if (!side_waiting_) {
      side_waiting_ = true;
      side_wait_started_ = Clock::now();
      side_wait_arm_ = side_.port()->active_arm(); // The next return may start before the log.
      RCLCPP_INFO(node_.get_logger(), "%s waits for the %s arm return", to_string(run_.stage).c_str(),
          side_.port()->active_arm().c_str());
    }
    demo_detail_ = "Waiting for the " + side_.port()->active_arm() + " arm return before " + to_string(run_.stage);
  } else if (run_.stage == Stage::PickDynamixel && (!pick() || !pick()->early) &&
      pick_client_->release_pending()) {
    if (fault_.latched()) {
      finish_demo(false, "PICK_RELEASE_FAILED", "Previous pick release processing is unconfirmed");
      return true;
    }
    demo_detail_ = "Waiting for previous pick release processing confirmation";
  } else if (run_.stage == Stage::PickDynamixel && (!pick() || !pick()->early) && pick_client_->in_flight()) {
    // A cancelled prepared request is still ending; the backend takes one request at a time.
    if (elapsed(run_.stage_entered) > 10.0) {
      fault_.latch("STOP_UNCONFIRMED", "Cancelled prepared pick request did not end");
      finish_demo_now(false, "STOP_UNCONFIRMED", "Cancelled prepared pick request did not end",
          false);
      return true;
    }
  } else if (run_.stage == Stage::ApproachCup && cup_fresh_after_ && !cup_via_done_ && side_.port()) {
    start_cup_via(); // Recovery approach (or its resume): left_home_via first.
  } else if (head_->settling(run_.stage)) {
    // The initial sequence moves the head itself; it starts once a turning head has stopped.
    demo_detail_ = "Waiting for the head to stop before " + to_string(run_.stage);
  } else {
    start_demo_stage();
  }
  return false;
}

bool DemoRunner::tick_running_stage() {
  StageOutcome outcome;
  if (run_.stage == Stage::PickDynamixel) {
    if (poll_pick_stage(outcome)) return true;
  } else {
    poll_motion_stage(outcome);
  }
  if (!outcome.done) return false;
  stop_demo_for_fault(); // Latched during this stage tick (side or release watch).
  return apply_stage_outcome(outcome);
}

bool DemoRunner::poll_pick_stage(StageOutcome & outcome) {
  if (demo_cancel_requested_) cancel_demo_motion();
  if (!pick()->result && elapsed(pick()->stage_started_at) > demo_pick_timeout_) {
    demo_cancel_requested_ = true;
    cancel_demo_motion();
  }
  // Timeout, operator, shutdown or fault: a cancelled pick gets 10 s for its final result.
  if (!pick()->result && pick()->cancel_wanted && elapsed(pick()->cancel_requested_at) > 10.0) {
    const std::string reason = elapsed(pick()->stage_started_at) > demo_pick_timeout_ ?
        "Pick backend timed out without a final stop result" :
        "Pick backend sent no final stop result within 10 s of the cancel";
    fault_.latch("STOP_UNCONFIRMED", reason);
    finish_demo(false, "STOP_UNCONFIRMED", reason);
    return true;
  }
  if (!pick()->result && pick_client_->tick_release()) {
    RCLCPP_INFO(node_.get_logger(),
        "Prepared pick: released %.1f s after sending; %s when PICK_DYNAMIXEL began",
        elapsed(pick()->sent_at), pick()->held_at_entry ? "already holding" : "still planning");
  }
  if (!pick()->result) return false;
  outcome.done = true;
  outcome.success = pick()->result->success && pick()->result->stop_confirmed;
  outcome.code = pick()->result->error_code;
  outcome.detail = pick()->result->message;
  outcome.retryable = pick()->result->retryable && !pick()->result->motion_started;
  if (!pick()->release_error.empty()) {
    outcome.success = outcome.retryable = false;
    outcome.code = "PICK_RELEASE_FAILED";
    outcome.detail = pick()->release_error + "; " + outcome.detail;
  }
  if (!pick()->result->stop_confirmed) outcome.code = "STOP_UNCONFIRMED";
  if (outcome.success && !demo_cancel_requested_ && !side_.failure) {
    if (!pick()->grasp_checked) {
      pick()->grasp_checked = true;
      grasp_->start();
    }
    if (grasp_pending()) {
      outcome.done = false;
      demo_detail_ = "Checking the grasp";
    } else if (grasp_->recover() && grasp_->last() == GraspState::Empty) {
      handle_empty_grasp();
      return true;
    }
  }
  return false;
}

void DemoRunner::poll_motion_stage(StageOutcome & outcome) {
  const MotionResult * result = nullptr;
  if ((run_.stage == Stage::InitializeRobot || run_.stage == Stage::ReturnInitial) && initial_motion_) {
    initial_motion_->tick();
    if (!initial_motion_->running()) result = &initial_motion_->result();
  } else if (run_.stage == Stage::Handover) {
    motion_.tick();
    side_.watch();
    if (!motion_.running()) result = &motion_.result();
  } else if (demo_cup_motion_) {
    demo_cup_motion_->tick();
    side_.watch();
    head_->command_at_phase(run_.stage, demo_cup_motion_->current_phase());
    if (hooks_.feedback_due()) hooks_.publish_cup_target(*demo_cup_motion_);
    if (!demo_cup_motion_->running()) result = &demo_cup_motion_->result();
  }
  if (!result && demo_cup_motion_) demo_detail_ = demo_cup_motion_->result().detail;
  if (!result) return;
  outcome.done = true;
  outcome.success = result->sequence_completed;
  outcome.code = result->code;
  outcome.detail = result->detail;
  outcome.retryable = demo_can_retry(to_string(run_.stage), outcome.code);
}

bool DemoRunner::apply_stage_outcome(const StageOutcome & outcome) {
  const auto & code = outcome.code;
  const auto & detail = outcome.detail;
  if (side_.failure && !demo_cancel_requested_) {
    const auto failure = *side_.failure;
    side_.failure.reset();
    if (failure.before_motion && run_.stage == Stage::ApproachCup) {
      fail_demo_stage(failure.code, failure.detail, demo_can_retry(to_string(run_.stage), failure.code));
    } else {
      finish_demo(false, failure.code, failure.detail, false);
    }
    return true;
  }
  if (demo_cancel_requested_) {
    if (code == "STOP_UNCONFIRMED" || code == "SCENE_UNCONFIRMED") fault_.latch(code, detail);
    // Other codes become the latched fault's code in finish_demo_now.
    finish_demo(false, fault_.latched() && code == fault_.code() ? code : "CANCELLED",
        detail.empty() ? "Stopped; grippers unchanged" : detail);
    return true;
  }
  if (!outcome.success && run_.stage == Stage::PickDynamixel && !run_.pick_only &&
      code == "BASKET_EMPTY" && pick()->result && !pick()->result->motion_started &&
      pick()->result->stop_confirmed) {
    decide_empty_basket(detail); // Not a failure or retry when the basket view is fresh.
    return false;
  }
  if (!outcome.success) {
    fail_demo_stage(code.empty() ? "EXECUTION_FAILED" : code, detail, outcome.retryable);
    return false;
  }
  record_stage_success();
  return enter_next_stage();
}

void DemoRunner::record_stage_success() {
  run_.record_success(Clock::now());
  progress_ = BetweenStages{};
  demo_retries_ = 0;
  if (run_.stage == Stage::PickCup || run_.stage == Stage::HandoverCup) {
    demo_cup_inserted_ = run_.stage == Stage::PickCup && demo_cup_motion_ &&
                         demo_cup_motion_->continued_into_handover();
  }
  demo_cup_motion_ = nullptr;
  if (run_.stage == Stage::InitializeRobot || run_.stage == Stage::ReturnInitial) {
    head_->at_pose("look_middle"); // The initial sequence leaves the head there.
  }
}

// After a successful stage: where the demo goes next. The next stage starts on a later tick.
bool DemoRunner::enter_next_stage() {
  const Stage done = run_.stage;
  // The stage's own steps come first: they set the round counters and the gate DemoFlow reads.
  if (done == Stage::PickDynamixel) {
    run_.basket = BasketVerdict::HasCell;
    forget_empty_grasps();
  } else if (done == Stage::RefineCup) {
    finish_cell_round(); // Next round picks again; the cup section waits for an empty basket.
    if (demo_left_return_ && side_.port()) {
      // A running right return keeps the slot: the left return follows its arrival.
      side_.left_sequence = "left_return";
      side_.left_deferred = side_.active();
      if (!side_.left_deferred) side_.start_left(side_.left_sequence);
    }
  } else if (done == Stage::PlaceCup && run_.loop_continues() && side_.port()) {
    // Next cycle without RETURN_INITIAL: the left arm returns beside the next pick.
    side_.left_sequence = "place_left_return";
    side_.left_deferred = side_.active(); // The right return still running.
    if (side_.left_deferred || side_.start_left(side_.left_sequence)) progress_ = PlaceGate{};
  }
  const auto conditions =
      run_.conditions(demo_cells_per_basket_, demo_max_cell_rounds_, in<PlaceGate>());
  const auto step = next_demo_step(done, conditions);
  using Kind = DemoStep::Kind;
  if (step.kind == Kind::NextCycle) {
    start_next_cycle();
  } else if (step.stage != run_.stage) { // finish_cell_round already entered PICK_DYNAMIXEL.
    if (step.stage == Stage::PickCup) forget_empty_grasps();
    if (step.stage == Stage::ReturnInitial && pick_client_->in_flight() &&
        (!pick() || !pick()->owned)) pick_client_->cancel_all(); // Prepared, unused.
    run_.enter(step.stage, Clock::now());
    if (step.stage == Stage::PickCup) {
      RCLCPP_INFO(node_.get_logger(), "Basket check skipped: %d of %d cell rounds done",
          run_.total_rounds, demo_cells_per_basket_);
    }
  }
  switch (step.kind) {
    case Kind::InitialDone:
      finish_demo(true, "", "Initial pose reached; no pick started");
      return true;
    case Kind::PickDone:
      finish_demo(true, "", "Pick complete; resume continues with handover", true);
      return true;
    case Kind::RoundLimit:
      run_.round_limit_hit = true;
      finish_demo(false, "CELL_ROUND_LIMIT",
          std::to_string(run_.rounds) + " cell rounds reached demo.max_cell_rounds; "
          "resume picks again with a new round count", true);
      return true;
    case Kind::Completed: {
      std::string text = std::to_string(run_.total_rounds) +
          " cell round(s) until the basket was empty, then cup pick, pour, cup handover back "
          "and place completed; both arms at the initial pose; transfers, pour and placement "
          "are not sensor-verified";
      if (run_.loop) {
        log_cycle_done();
        text = "Loop stopped as requested after " + std::to_string(run_.cycles) +
            " cycle(s); last cycle: " + text;
      }
      finish_demo(true, "", text);
      return true;
    }
    case Kind::Continue:
    case Kind::NextCycle:
      break;
  }
  context_.set_phase(to_string(run_.stage), to_string(run_.completed));
  demo_detail_ = "Starting " + to_string(run_.stage);
  return false;
}

void DemoRunner::publish_demo_feedback() {
  if (!demo_goal_ || !hooks_.feedback_due()) return;
  auto feedback = std::make_shared<DemoAction::Feedback>();
  feedback->stage = to_string(run_.stage);
  feedback->phase = in<RetryWait>() ? "RECOVERY_WAIT" : in<CupRecovery>() ? "CUP_RECOVERY" :
      run_.stage == Stage::PickDynamixel ? (pick() ? pick()->phase : std::string()) :
      context_.snapshot().phase;
  feedback->detail = run_.feedback_detail(demo_detail_);
  feedback->retry_count = demo_retries_;
  feedback->holding_state = "UNVERIFIED";
  demo_goal_->publish_feedback(feedback);
  context_.set_task(in<RetryWait>() || in<CupRecovery>() ? "RECOVERING" : "RUNNING", "right_to_left", "",
      feedback->detail);
}
} // namespace demo_1f
