#include "demo_1f/tasks/task_manager.hpp"
#include "demo_1f/tasks/demo_recovery.hpp"
#include <algorithm>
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
std::uint64_t next_request_identity() {
  static std::atomic<std::uint64_t> sequence{0};
  return ++sequence;
}

TimePoint after(double seconds) {
  return Clock::now() + std::chrono::duration_cast<Clock::duration>(
                            std::chrono::duration<double>(seconds));
}

bool is_cell_stage(const std::string & stage) {
  return stage == "PICK_DYNAMIXEL" || stage == "HANDOVER" || stage == "APPROACH_CUP" ||
         stage == "REFINE_CUP";
}

bool is_cup_stage(const std::string & stage) {
  return stage == "PICK_CUP" || stage == "HANDOVER_CUP" ||
         stage == "POUR_CUP" || stage == "HANDOVER_CUP_BACK" || stage == "PLACE_CUP";
}
} // namespace

void TaskManager::latch_fault(const std::string & code, const std::string & detail) {
  const auto cause = code + ": " + detail;
  const bool known = std::find(demo_fault_causes_.begin(), demo_fault_causes_.end(), cause) !=
                     demo_fault_causes_.end();
  if (!known) demo_fault_causes_.push_back(cause);
  if (!demo_faulted_) {
    demo_fault_code_ = code;
    demo_fault_detail_ = detail;
    RCLCPP_ERROR(node_.get_logger(), "Fault latched: %s", cause.c_str());
  } else if (!known) {
    // The first cause stays the reported code; a later one (an unconfirmed stop) is appended.
    demo_fault_detail_ += "; then " + cause;
    RCLCPP_ERROR(node_.get_logger(), "Further fault while %s is latched: %s",
        demo_fault_code_.c_str(), cause.c_str());
  }
  demo_faulted_ = true;
}

void TaskManager::stop_demo_for_fault() {
  if (!demo_goal_ || !demo_faulted_ || demo_cancel_requested_) return;
  RCLCPP_ERROR(node_.get_logger(), "Demo stops at %s for the fault %s", demo_stage_.c_str(),
      demo_fault_code_.c_str());
  demo_cancel_requested_ = true;
  left_return_deferred_ = false;
  cancel_demo_motion();
  cancel_side_return();
}

bool TaskManager::demo_busy() const {
  return demo_goal_ || pick_unsettled() || demo_faulted_;
}

CupMotion * TaskManager::demo_cup_module(const std::string & action) {
  for (auto & module : cup_motions_) {
    if (module.action_name == action) return &module.motion;
  }
  return nullptr;
}

void TaskManager::setup_demo_server() {
  demo_max_retries_ = node_.declare_parameter<int>("demo.max_retries", 2);
  demo_retry_delay_ = node_.declare_parameter<double>("demo.retry_delay", 1.0);
  demo_pick_timeout_ = node_.declare_parameter<double>("demo.pick_timeout", 180.0);
  demo_blend_cup_ = node_.declare_parameter<bool>("demo.blend_cup_lift_into_handover", false);
  demo_max_cell_rounds_ = node_.declare_parameter<int>("demo.max_cell_rounds", 10);
  demo_cells_per_basket_ = node_.declare_parameter<int>("demo.cells_per_basket", 0);
  demo_basket_empty_max_age_ = node_.declare_parameter<double>("demo.basket_empty_max_age", 5.0);
  demo_prepare_pick_ = node_.declare_parameter<bool>("demo.prepare_pick_during_refine", false);
  rcl_interfaces::msg::ParameterDescriptor read_only;
  read_only.read_only = true;
  demo_left_return_ =
      node_.declare_parameter<bool>("demo.left_return_after_refine", true, read_only);
  // load_approach_config may already own this parameter.
  demo_independent_return_ = node_.has_parameter("demo.independent_return") ?
      node_.get_parameter("demo.independent_return").as_bool() :
      node_.declare_parameter<bool>("demo.independent_return", true);
  place_return_sequence_ = node_.has_parameter("approach.place_return_sequence") ?
      node_.get_parameter("approach.place_return_sequence").as_string() :
      node_.declare_parameter<std::string>("approach.place_return_sequence", "", read_only);
  // CUP_MOVED recovery: only TaskManager reads these approach.* keys.
  demo_cup_recovery_limit_ =
      node_.declare_parameter<int>("approach.cup_moved_recoveries", 2, read_only);
  demo_cup_recover_timeout_ =
      node_.declare_parameter<double>("approach.cup_recover_timeout", 5.0, read_only);
  const auto recovery_error =
      cup_recovery_config_error(demo_cup_recovery_limit_, demo_cup_recover_timeout_);
  if (!recovery_error.empty()) throw std::invalid_argument(recovery_error);
  if (demo_max_retries_ < 0 || demo_retry_delay_ < 0 || demo_pick_timeout_ <= 0 ||
      demo_max_cell_rounds_ < 1 || demo_cells_per_basket_ < 0 ||
      !(demo_basket_empty_max_age_ > 0)) {
    throw std::invalid_argument("Invalid demo retry/timeout parameters");
  }
  reset_demo_service_ = node_.create_service<std_srvs::srv::Trigger>("~/reset_demo",
      [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = !shutdown_requested_ && !demo_busy() && !side_active() &&
            !goal_start_pending_ &&
            !active_goal_handle_ && !cup_goal_ && !motion_.running() && !cup_motion_blocked();
        if (!response->success) {
          response->message = "Cannot reset while busy or stop/scene is unconfirmed";
          return;
        }
        demo_resumable_ = false;
        demo_cup_inserted_ = false;
        demo_completed_stage_.clear();
        demo_stage_.clear();
        cup_fresh_after_.reset();
        context_.set_task("IDLE", "", "", "Demo record reset by operator; no motion commanded");
        response->message = "Demo checkpoint reset; no motion commanded";
      });
  stop_after_cycle_service_ = node_.create_service<std_srvs::srv::Trigger>("~/stop_after_cycle",
      [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = demo_goal_ && demo_loop_;
        if (!response->success) {
          response->message = "No loop demo running; nothing changed";
          return;
        }
        demo_stop_after_cycle_ = true;
        response->message = "Loop ends when cycle " + std::to_string(demo_cycles_ + 1) +
            " is back at the initial pose";
        RCLCPP_INFO(node_.get_logger(), "%s", response->message.c_str());
      });
  pick_client_ = rclcpp_action::create_client<PickAction>(&node_, "/dynamixel_pick/execute");
  pick_release_client_ = node_.create_client<std_srvs::srv::Trigger>("/dynamixel_pick/release");
  demo_server_ = rclcpp_action::create_server<DemoAction>(&node_, "/run_demo",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const DemoAction::Goal> request) {
        std::string reason;
        const bool resume = request->command == "resume";
        const bool initial_only = request->command == "initial" || (resume && demo_initial_only_);
        const bool valid = resume || request->command == "initial" ||
            request->command == "start" || request->command == "loop" ||
            request->command == "pick";
        if (!valid || shutdown_requested_ || demo_busy() || side_active() || goal_start_pending_ ||
            active_goal_handle_ || cup_goal_ || motion_.running() || cup_motion_blocked() ||
            (resume && !demo_resumable_) ||
            !context_.ready(reason) ||
            (!resume && request->command != "pick" &&
                (!initial_motion_ || !initial_motion_->is_ready_to_start(reason))) ||
            // A resumed cell round picks again after REFINE_CUP.
            (!initial_only &&
                (!resume || demo_stage_ == "INITIALIZE_ROBOT" || is_cell_stage(demo_stage_)) &&
                !pick_client_->action_server_is_ready()) ||
            (!initial_only && request->command != "pick" &&
                (!demo_cup_module("/approach_cup") || !demo_cup_module("/refine_cup") ||
                    !demo_cup_module("/pick_cup") || !demo_cup_module("/handover_cup") ||
                    !demo_cup_module("/pour_cup") || !demo_cup_module("/handover_cup_back") ||
                    !demo_cup_module("/place_cup")))) {
          RCLCPP_WARN(node_.get_logger(),
              "Rejected demo: %s", reason.empty() ?
              "busy, backend unavailable, invalid command, or no safe resume checkpoint" : reason.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        goal_start_pending_ = true;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<DemoHandle> handle) {
        if (handle != demo_goal_) return rclcpp_action::CancelResponse::REJECT;
        demo_cancel_requested_ = true;
        cancel_demo_motion();
        cancel_side_return(); // Operator cancel stops the side return too.
        left_return_deferred_ = false;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<DemoHandle> handle) {
        goal_start_pending_ = false;
        demo_goal_ = handle;
        demo_run_id_ = next_request_identity();
        pick_.reset();
        side_failure_.reset(); // An earlier run's side outcome is not this run's.
        side_waiting_ = demo_prepare_deferred_ = place_return_gate_ = false;
        demo_cancel_requested_ = shutdown_requested_;
        demo_retries_ = 0;
        demo_retry_wait_ = false;
        demo_stage_active_ = false;
        demo_cup_recoveries_ = 0; // Start and resume both get the full recovery count.
        cup_recovery_.reset();
        cup_via_done_ = false; // A resumed recovery approach moves to left_home_via again.
        forget_empty_grasps(); // A resume may pick the skipped cells again.
        // Run boundary for tools/demo_run_logger.py.
        RCLCPP_INFO(node_.get_logger(), "Demo command %s accepted",
            handle->get_goal()->command.c_str());
        if (handle->get_goal()->command != "resume") {
          enter_demo_stage(
              handle->get_goal()->command == "pick" ? "PICK_DYNAMIXEL" : "INITIALIZE_ROBOT");
          demo_completed_stage_.clear();
          demo_cup_inserted_ = false;
          head_settle_started_.reset();
          demo_cup_id_ = handle->get_goal()->cup_id.empty() ? "cup" : handle->get_goal()->cup_id;
          if (auto * place = demo_cup_module("/place_cup")) place->begin_demo_run();
          demo_pick_only_ = handle->get_goal()->command == "pick";
          demo_initial_only_ = handle->get_goal()->command == "initial";
          demo_loop_ = handle->get_goal()->command == "loop"; // Resume keeps it.
          demo_stop_after_cycle_ = false;
          demo_cycles_ = 0;
          demo_rounds_ = demo_total_rounds_ = 0;
          demo_round_limit_hit_ = false;
          demo_basket_ = BasketVerdict::Unknown;
          demo_round_stage_seconds_.clear();
          demo_cell_seconds_ = demo_cup_seconds_ = 0;
          demo_stage_seconds_.clear();
          left_return_seconds_ = -1; // A standalone menu 5 return is not this run's.
          cup_fresh_after_.reset();  // A resume keeps it: APPROACH_CUP still needs a new cup.
          demo_started_ = Clock::now();
        } else {
          demo_pick_only_ = false;
          if (demo_round_limit_hit_) demo_rounds_ = 0; // New round batch after CELL_ROUND_LIMIT.
          demo_round_limit_hit_ = false;
          demo_stage_entered_ = Clock::now(); // Stage times exclude the operator pause.
        }
        demo_resumable_ = false;
        demo_detail_ = "Starting " + demo_stage_;
        context_.set_task("RUNNING", "right_to_left");
      });
}

void TaskManager::cancel_demo_motion() {
  cancel_pick();
  motion_.discard_prepared();
  if (demo_stage_ == "HANDOVER") motion_.cancel();
  if ((demo_stage_ == "INITIALIZE_ROBOT" || demo_stage_ == "RETURN_INITIAL") && initial_motion_)
    initial_motion_->cancel();
  if (active_cup_motion_ && demo_goal_) active_cup_motion_->cancel();
  cancel_head();
}

void TaskManager::start_demo_stage() {
  demo_stage_started_ = Clock::now();
  demo_stage_active_ = true;
  demo_prepare_deferred_ = false;
  head_phase_key_.clear(); // Each stage run may turn the head at its phases again.
  if (side_waiting_) {
    side_waiting_ = false;
    RCLCPP_INFO(node_.get_logger(), "%s waited %.1f s for the %s arm return",
        demo_stage_.c_str(), elapsed(side_wait_started_), side_wait_arm_.c_str());
  }
  std::string reason;
  if (demo_stage_ == "INITIALIZE_ROBOT" || demo_stage_ == "RETURN_INITIAL") {
    cancel_head(); // The initial sequence moves the head through MoveIt on the same controller.
    if (!initial_motion_ || !initial_motion_->start(reason)) {
      finish_demo(false, "NOT_READY", reason.empty() ? "Initial pose module missing" : reason, true);
    }
    return;
  }
  command_head(demo_stage_); // Runs beside the stage; its outcome is only logged.
  // After a cup recovery the right arm is already home: no second right return.
  if (demo_stage_ == "APPROACH_CUP" && side_ && demo_independent_return_ &&
      !motion_.side_return_started() && !cup_fresh_after_ && !start_side_return(reason)) {
    // Nothing moved: handled like the stage's other failures before motion.
    fail_demo_stage("SIDE_BEFORE_MOTION", reason,
        demo_can_retry(demo_stage_, "SIDE_BEFORE_MOTION"));
    return;
  }
  if (demo_stage_ == "PICK_DYNAMIXEL") {
    if (pick_ && pick_->early) { // Requested during REFINE_CUP: take it over instead of a new request.
      pick_->early = false;
      pick_->owned = true;
      pick_->stage_started_at = demo_stage_started_;
      pick_->held_at_entry = pick_->holding;
      if (pick_->result) {
        RCLCPP_INFO(node_.get_logger(),
            "Prepared pick: sent %.1f s before PICK_DYNAMIXEL and already finished (%s)",
            elapsed(pick_->sent_at),
            pick_->result->error_code.empty() ? "no code" : pick_->result->error_code.c_str());
        return; // tick_demo handles the result as if it arrived now.
      }
      pick_->release_wanted = true;
      demo_detail_ = pick_->holding ? "Prepared pick holding; releasing" :
                                     "Prepared pick still planning";
      return;
    }
    const auto error = send_pick_goal(false);
    if (!error.empty()) finish_demo(false, "STOP_UNCONFIRMED", error);
    return;
  }
  if (demo_stage_ == "HANDOVER") {
    if (!start_handover("right_to_left", reason)) {
      finish_demo(false, "HANDOVER_NOT_READY", reason);
    }
    return;
  }
  // Cup stage -> action and the hand that holds or takes the cup.
  static const std::map<std::string, std::pair<std::string, std::string>> cup_stages = {
      {"APPROACH_CUP", {"/approach_cup", "left"}}, {"REFINE_CUP", {"/refine_cup", "left"}},
      {"PICK_CUP", {"/pick_cup", "left"}},
      {"HANDOVER_CUP", {"/handover_cup", "left"}}, {"POUR_CUP", {"/pour_cup", "right"}},
      {"HANDOVER_CUP_BACK", {"/handover_cup_back", "right"}}, {"PLACE_CUP", {"/place_cup", "left"}}};
  const auto stage = cup_stages.find(demo_stage_);
  active_cup_motion_ = stage == cup_stages.end() ? nullptr : demo_cup_module(stage->second.first);
  const auto arm = stage == cup_stages.end() ? std::string() : stage->second.second;
  if (demo_independent_return_ &&
      (demo_stage_ == "HANDOVER_CUP_BACK" || demo_stage_ == "PLACE_CUP") &&
      !b2_return_ready(reason, demo_stage_ == "HANDOVER_CUP_BACK" ? active_cup_motion_ : nullptr)) {
    finish_demo(false, "NOT_READY", reason, false);
    return;
  }
  if (!active_cup_motion_ || !active_cup_motion_->start(arm, demo_cup_id_, reason, true)) {
    finish_demo(false, "NOT_READY", reason.empty() ? "Cup module missing" : reason, true);
    return;
  }
  // Recovery: the cup saved before the left arm went home is never used.
  if (demo_stage_ == "APPROACH_CUP") active_cup_motion_->require_cup_after(cup_fresh_after_);
  if (demo_stage_ == "PICK_CUP") {
    demo_cup_inserted_ = false;
    if (demo_blend_cup_) blend_cup_pick();
  }
  if (demo_stage_ == "HANDOVER_CUP" && demo_cup_inserted_) {
    RCLCPP_INFO(node_.get_logger(), "HANDOVER_CUP starts at the grasp: PICK_CUP already "
        "inserted the right hand");
    active_cup_motion_->begin_after_insert();
  }
  if (demo_stage_ == "PLACE_CUP" && demo_independent_return_ &&
      !start_place_return(reason)) {
    active_cup_motion_->cancel();
    fail_demo_stage("SIDE_BEFORE_MOTION", reason, false);
    return;
  }
  if (demo_stage_ == "REFINE_CUP" || (demo_stage_ == "PLACE_CUP" && loop_continues())) {
    // The early pick moves the side arm: it waits until the side return has arrived.
    demo_prepare_deferred_ = side_active();
    if (!demo_prepare_deferred_) prepare_pick();
  }
}

void TaskManager::blend_cup_pick() {
  std::string why;
  auto * next = demo_cup_module("/handover_cup");
  auto steps = next ? next->continuous_steps(why) : std::vector<Step>{};
  if (!next) why = "handover module missing";
  const bool have_steps = !steps.empty();
  if (have_steps && active_cup_motion_->continue_into(std::move(steps), "right")) return;
  RCLCPP_INFO(node_.get_logger(), "Cup lift does not blend into the handover: %s",
      have_steps ? "the pick module does not support it" : why.c_str());
}

bool TaskManager::pick_in_flight() const {
  return std::any_of(pick_requests_.begin(), pick_requests_.end(), [](const auto & request) {
    return request->pending || request->handle;
  });
}

bool TaskManager::pick_action_unsettled() const {
  return pick_in_flight() || std::any_of(pick_requests_.begin(), pick_requests_.end(),
      [](const auto & request) {
        return request->dispatch_unknown || !request->result || !request->result->stop_confirmed;
      });
}

bool TaskManager::pick_release_pending() const {
  return std::any_of(pick_requests_.begin(), pick_requests_.end(), [](const auto & request) {
    return request->release_sent && !request->release_response_received;
  });
}

bool TaskManager::pick_unsettled() const {
  return pick_action_unsettled() || pick_release_pending();
}

void TaskManager::maintain_pick_requests() {
  for (const auto & request : pick_requests_) {
    poll_pick_release(request);
  }
  pick_requests_.erase(std::remove_if(pick_requests_.begin(), pick_requests_.end(),
      [this](const auto & request) {
        return request != pick_ && !request->pending && !request->handle &&
            !request->dispatch_unknown && request->result && request->result->stop_confirmed &&
            (!request->release_sent || request->release_response_received) &&
            !request->release_future.valid();
      }), pick_requests_.end());
}

std::string TaskManager::send_pick_goal(bool hold, bool recover, bool skip_last) {
  if (pick_release_pending()) return "An earlier pick release has no processing confirmation";
  if (demo_faulted_ || pick_unsettled()) {
    latch_fault("STOP_UNCONFIRMED", "An earlier pick request has no confirmed final stop");
    return "An earlier pick request has no confirmed final stop";
  }
  drop_grasp_check(); // A new pick: the old grasp no longer matters.
  const auto request = std::make_shared<PickRequestContext>(
      PickRequestId{demo_run_id_, next_request_identity()});
  request->owned = !hold;
  request->early = request->hold_requested = hold;
  request->sent_at = Clock::now();
  request->stage_started_at = demo_stage_started_;
  pick_ = request;
  pick_requests_.push_back(request);
  PickAction::Goal goal;
  goal.execute = true;
  goal.move_to_observe = false; // Full demo initializes first; pick-only uses the operator's current pose.
  goal.hold_before_motion = hold;
  goal.recover = recover;
  goal.skip_last = skip_last;
  goal.keep_skips = demo_skips_active_;
  rclcpp_action::Client<PickAction>::SendGoalOptions options;
  options.goal_response_callback = [this, request](PickHandle::SharedPtr handle) {
    on_pick_goal_response(request, handle);
  };
  options.feedback_callback = [this, request](PickHandle::SharedPtr,
      const std::shared_ptr<const PickAction::Feedback> feedback) {
    on_pick_feedback(request, feedback);
  };
  options.result_callback = [this, request](const PickHandle::WrappedResult & result) {
    on_pick_result(request, result);
  };
  try {
    pick_client_->async_send_goal(goal, options);
  } catch (const std::exception & error) {
    request->pending = request->early = false;
    request->dispatch_unknown = true;
    latch_fault("STOP_UNCONFIRMED", std::string("Pick dispatch outcome unknown: ") + error.what());
    return error.what();
  }
  return {};
}

void TaskManager::on_pick_goal_response(const PickRequest & request, PickHandle::SharedPtr handle) {
  if (request->goal_response_received) return;
  request->goal_response_received = true;
  request->pending = false;
  if (request->result_received) return;
  request->handle = handle;
  if (!handle) {
    request->dispatch_unknown = false;
    request->result_received = true;
    request->result = std::make_shared<PickAction::Result>();
    request->result->stop_confirmed = true;
    request->result->error_code = "PICK_REJECTED";
    request->result->message = "Pick backend rejected request";
  } else if (request != pick_ || request->id.run != demo_run_id_ || !demo_goal_ ||
      demo_cancel_requested_ || demo_faulted_ || request->cancel_wanted) {
    cancel_pick(request);
  }
}

void TaskManager::on_pick_feedback(const PickRequest & request,
    PickAction::Feedback::ConstSharedPtr feedback) {
  if (request->result_received || !feedback) return;
  request->feedback = feedback;
  request->holding = request->holding || feedback->phase == "PICK_HOLD";
  request->phase = feedback->phase;
  if (request == pick_ && request->id.run == demo_run_id_ && demo_goal_ &&
      !request->early && !request->cancel_wanted) demo_detail_ = feedback->detail;
  // The lift's planned end is where HANDOVER starts: prepare its first bundle meanwhile.
  const auto & names = feedback->end_joint_names;
  if (request == pick_ && request->owned && !request->handover_prepared &&
      request->id.run == demo_run_id_ && demo_goal_ && demo_stage_ == "PICK_DYNAMIXEL" &&
      !demo_pick_only_ && !demo_initial_only_ && !demo_cancel_requested_ && !demo_faulted_ &&
      !request->cancel_wanted && feedback->phase == "LIFT" && !names.empty() &&
      names.size() == feedback->end_positions.size()) {
    request->handover_prepared = true;
    std::map<std::string, double> start;
    for (size_t i = 0; i < names.size(); ++i) start[names[i]] = feedback->end_positions[i];
    motion_.prepare("right_to_left", start);
  }
}

void TaskManager::on_pick_result(const PickRequest & request, const PickHandle::WrappedResult & result) {
  if (request->result_received) return;
  request->result_received = true;
  request->handle.reset();
  request->pending = request->dispatch_unknown = request->holding = false;
  request->result_code = result.code;
  if (!result.result) {
    request->result = std::make_shared<PickAction::Result>();
    request->result->error_code = "STOP_UNCONFIRMED";
    request->result->message = "Pick backend returned no result";
  } else {
    request->result = std::make_shared<PickAction::Result>(*result.result);
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED) request->result->success = false;
  }
  if (!request->result->stop_confirmed) {
    latch_fault("STOP_UNCONFIRMED", "Pick request ended without a confirmed stop: " +
        request->result->message);
  }
  if (request->handover_prepared && !request->result->success) motion_.discard_prepared();
}

void TaskManager::cancel_pick(const PickRequest & request) {
  if (!request->cancel_wanted) request->cancel_requested_at = Clock::now();
  request->cancel_wanted = true; // Acceptance after cancellation still cancels this request's handle.
  request->early = request->release_wanted = false;
  if (request->handle && !request->cancel_sent) {
    request->cancel_sent = true;
    pick_client_->async_cancel_goal(request->handle);
  }
}

void TaskManager::cancel_pick() {
  for (const auto & request : pick_requests_) {
    if (request == pick_ || request->pending || request->handle || request->dispatch_unknown ||
        (request->release_sent && !request->release_response_received))
      cancel_pick(request);
  }
}

void TaskManager::prepare_pick() {
  if (!demo_prepare_pick_ || demo_pick_only_ || demo_initial_only_) return;
  std::string reason;
  if (demo_stage_ == "REFINE_CUP" && demo_rounds_ + 1 >= demo_max_cell_rounds_) {
    reason = "this round reaches demo.max_cell_rounds";
  } else if (demo_stage_ == "REFINE_CUP" && demo_cells_per_basket_ > 0 &&
             demo_total_rounds_ + 1 >= demo_cells_per_basket_) {
    reason = "this round reaches demo.cells_per_basket";
  } else if (pick_unsettled()) {
    reason = "an earlier pick request is still ending";
  } else if (demo_cancel_requested_ || demo_faulted_) {
    reason = "demo stopping";
  } else if (!pick_client_->action_server_is_ready() || !pick_release_client_->service_is_ready()) {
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
    demo_cancel_requested_ = true; // demo_faulted_ is set: REFINE_CUP stops, the demo ends faulted.
    cancel_demo_motion();
  }
}

void TaskManager::on_pick_release_response(const PickRequest & request,
    std_srvs::srv::Trigger::Response::SharedPtr response) {
  if (request->release_response_received) return;
  request->release_response_received = static_cast<bool>(response);
  request->release_response = response;
  if (!response || !response->success) {
    if (!request->release_timed_out) {
      request->release_error = "Pick release refused: " +
          (response ? response->message : std::string("no response"));
    }
    if (!response) latch_fault("PICK_RELEASE_FAILED", request->release_error);
    cancel_pick(request);
  }
}

void TaskManager::poll_pick_release(const PickRequest & request) {
  if (!request->release_future.valid()) return;
  if (request->release_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    const auto response = request->release_future.get();
    request->release_future = {};
    on_pick_release_response(request, response);
  } else if (!request->release_timed_out && elapsed(request->release_sent_at) > 5.0) {
    // A local timeout does not cancel remote service processing or its future response.
    request->release_timed_out = true;
    request->release_error = "Pick release unanswered for 5 s";
    latch_fault("PICK_RELEASE_FAILED", request->release_error);
    cancel_pick(request);
  }
}

void TaskManager::tick_pick_release() {
  const auto request = pick_;
  if (!request) return;
  if (request->release_future.valid()) {
    poll_pick_release(request);
    return;
  }
  if (!request->release_wanted || !request->holding || !request->handle ||
      request->cancel_wanted) return;
  request->release_wanted = false;
  request->release_sent = true;
  request->release_sent_at = Clock::now();
  RCLCPP_INFO(node_.get_logger(),
      "Prepared pick: released %.1f s after sending; %s when PICK_DYNAMIXEL began",
      elapsed(request->sent_at), request->held_at_entry ? "already holding" : "still planning");
  request->release_future = pick_release_client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>()).future.share();
}

void TaskManager::finish_demo(bool success, const std::string & code,
    const std::string & detail, bool resumable) {
  if (!demo_goal_) return;
  if (pick_in_flight() && (!pick_ || !pick_->owned)) {
    // A prepared pick request is live: cancel it and finish once its final result is in.
    cancel_pick();
    if (!demo_finish_) {
      demo_finish_ = DemoFinish{success, code, detail, resumable};
      demo_finish_deadline_ = after(10.0);
    }
    return;
  }
  finish_demo_now(success, code, detail, resumable);
}

void TaskManager::finish_demo_now(bool success, const std::string & stage_code,
    const std::string & stage_detail, bool resumable) {
  if (!demo_goal_) return;
  std::string code = stage_code, detail = stage_detail;
  if (demo_faulted_ && (success || (code != "STOP_UNCONFIRMED" && code != "SCENE_UNCONFIRMED" &&
                                       code != "PICK_RELEASE_FAILED"))) {
    // A latched fault is never reported as a success or an ordinary stop.
    success = false;
    code = demo_fault_code_;
    detail = demo_fault_detail_ + (detail.empty() ? "" : "; " + detail);
  }
  motion_.discard_prepared(); // Nothing follows the last stage.
  demo_finish_.reset();
  demo_resumable_ = resumable && !demo_faulted_ && !demo_cancel_requested_;
  auto result = std::make_shared<DemoAction::Result>();
  result->success = success;
  result->error_code = code;
  result->message = detail;
  result->last_completed_stage = demo_completed_stage_;
  result->holding_state = "UNVERIFIED";
  result->can_resume = demo_resumable_;
  context_.set_task(success ? "SUCCEEDED" : demo_resumable_ ? "WAITING_FOR_OPERATOR" : "FAILED",
      "right_to_left", code, detail);
  if (demo_goal_->is_canceling()) demo_goal_->canceled(result);
  else if (success) demo_goal_->succeed(result);
  else demo_goal_->abort(result);
  RCLCPP_INFO(node_.get_logger(), "Demo %s: %s", success ? "SUCCEEDED" : "STOPPED", detail.c_str());
  if (!demo_pick_only_ && !demo_initial_only_) log_demo_summary();
  demo_goal_.reset();
  place_return_gate_ = false;
  active_cup_motion_ = nullptr;
  demo_stage_active_ = false;
  demo_retry_wait_ = false;
  cup_recovery_.reset();
  publish_status();
}

void TaskManager::log_demo_summary() {
  RCLCPP_INFO(node_.get_logger(),
      "Demo summary: rounds %d, cell section %.1f s, cup section %.1f s, total %.1f s",
      demo_total_rounds_, demo_cell_seconds_, demo_cup_seconds_, elapsed(demo_started_));
  if (demo_stage_seconds_.empty()) return;
  std::string text; // Each from its stage entry (waits for the other arm included).
  for (const auto & [stage, value] : demo_stage_seconds_) {
    char part[64];
    std::snprintf(part, sizeof(part), "%s%s %.1f s", text.empty() ? "" : ", ", stage.c_str(),
        value);
    text += part;
  }
  RCLCPP_INFO(node_.get_logger(), "Demo stages outside the cell rounds: %s", text.c_str());
}

void TaskManager::log_cycle_done() {
  ++demo_cycles_;
  RCLCPP_INFO(node_.get_logger(), "Cycle %d done in %.1f s: %d cell round(s)", demo_cycles_,
      elapsed(demo_started_), demo_total_rounds_);
}

void TaskManager::tick_place_return_gate() {
  const auto fallback = [this](const std::string & why) {
    place_return_gate_ = false;
    if (pick_in_flight() && (!pick_ || !pick_->owned)) cancel_pick(); // Prepared, unused.
    RCLCPP_WARN(node_.get_logger(), "Loop: %s; RETURN_INITIAL instead of the next pick",
        why.c_str());
    enter_demo_stage("RETURN_INITIAL");
    context_.set_phase(demo_stage_, demo_completed_stage_);
    demo_detail_ = "Starting " + demo_stage_;
  };
  if (demo_stop_after_cycle_) {
    fallback("stop after this cycle requested");
    return;
  }
  if (left_return_deferred_) {
    demo_detail_ = "Waiting for the right arm return before place_left_return";
    return;
  }
  const auto side = side_->result();
  if (side_->active_arm() != "left") {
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
  place_return_gate_ = false;
  RCLCPP_INFO(node_.get_logger(), "Loop: place_left_return %s; next cycle starts at the pick",
      side.state == ExecutionState::Succeeded ? "done" : "sent");
  start_next_cycle(); // The next tick starts PICK_DYNAMIXEL beside the left return.
  context_.set_phase(demo_stage_, demo_completed_stage_);
}

void TaskManager::start_next_cycle() {
  log_cycle_done();
  log_demo_summary();
  // Per-cycle records; the robot is already at the initial pose, so INITIALIZE_ROBOT is skipped.
  demo_rounds_ = demo_total_rounds_ = 0;
  demo_round_limit_hit_ = false;
  demo_basket_ = BasketVerdict::Unknown;
  demo_round_stage_seconds_.clear();
  demo_cell_seconds_ = demo_cup_seconds_ = 0;
  demo_stage_seconds_.clear();
  demo_started_ = Clock::now();
  enter_demo_stage("PICK_DYNAMIXEL");
}

void TaskManager::fail_demo_stage(const std::string & code,
    const std::string & detail, bool retryable) {
  if (code == "STOP_UNCONFIRMED" || code == "SCENE_UNCONFIRMED") latch_fault(code, detail);
  const bool operator_only = demo_operator_only(demo_stage_, code);
  retryable = (retryable || operator_only) && !demo_faulted_ && !demo_cancel_requested_ &&
              !cup_motion_blocked();
  if (retryable && !operator_only && demo_retries_ < demo_max_retries_) {
    if (pick_in_flight() && (!pick_ || !pick_->owned)) cancel_pick(); // REFINE_CUP retry.
    ++demo_retries_;
    demo_stage_active_ = false;
    demo_retry_wait_ = true;
    demo_deadline_ = after(demo_retry_delay_);
    demo_detail_ = "Retry " + std::to_string(demo_retries_) + ": " + detail;
    return;
  }
  if (retryable && side_ &&
      demo_cup_recovery(demo_stage_, code, demo_cup_recoveries_, demo_cup_recovery_limit_)) {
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

std::string TaskManager::cup_recovery_count(int number) const {
  return number > 0 ? std::to_string(number) + "/" + std::to_string(demo_cup_recovery_limit_) :
                      std::string("resume");
}

void TaskManager::start_cup_recovery(const std::string & detail) {
  const int number = ++demo_cup_recoveries_;
  const auto count = cup_recovery_count(number);
  RCLCPP_WARN(node_.get_logger(), "Cup recovery %s: %s; left arm to the initial pose holding the cell",
      count.c_str(), detail.c_str());
  if (pick_in_flight() && (!pick_ || !pick_->owned)) cancel_pick(); // As the REFINE_CUP retry.
  demo_prepare_deferred_ = false;
  demo_stage_active_ = false;
  active_cup_motion_ = nullptr;
  std::string reason;
  const auto saved = context_.tracked_head_cup(demo_cup_id_, 3600.0, reason);
  cup_recovery_ = CupRecovery{number,
      saved ? std::optional<geometry_msgs::msg::Point>(saved->observation.body_position) :
              std::nullopt,
      std::nullopt, left_return_seconds_};
  demo_detail_ = "CUP_RECOVERY " + count + ": left arm to the initial pose holding the cell";
  context_.set_phase("CUP_RECOVERY", demo_completed_stage_);
  // left_return has joint steps only: the gripper stays closed on the cell.
  left_return_sequence_ = "left_return";
  left_return_deferred_ = side_active(); // A running right return keeps the slot first.
  if (!left_return_deferred_ && !start_left_return(left_return_sequence_)) {
    finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
        ": left arm return not started; the left hand still holds the cell above the moved cup",
        true);
  }
}

void TaskManager::start_cup_via() {
  // From the initial pose a direct PTP may fail and its OMPL fallback hit the cup:
  // left_home_via -> above the cup retraces the normal left_return path.
  const int number = demo_cup_recoveries_; // 0 after a resume
  const auto count = cup_recovery_count(number);
  RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: left arm to left_home_via before the approach",
      count.c_str());
  cup_recovery_ = CupRecovery{number, std::nullopt, std::nullopt, left_return_seconds_, true};
  demo_detail_ = "CUP_RECOVERY " + count + ": left arm to left_home_via holding the cell";
  context_.set_phase("CUP_RECOVERY", demo_completed_stage_);
  // Joint steps only: the gripper stays closed on the cell.
  left_return_sequence_ = kCupRecoverVia;
  left_return_deferred_ = side_active(); // A running return keeps the slot first.
  if (!left_return_deferred_ && !start_left_return(left_return_sequence_)) {
    finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
        ": left arm move to left_home_via not started; the left hand still holds the cell at "
        "the initial pose", true);
  }
}

void TaskManager::tick_cup_recovery() {
  auto & recovery = *cup_recovery_;
  const auto count = cup_recovery_count(recovery.number);
  if (recovery.via) {
    if (left_return_deferred_) {
      demo_detail_ = "CUP_RECOVERY " + count + ": waiting for the other arm return first";
      return;
    }
    if (side_active()) return;
    const auto side = side_->result();
    if (!side_left_return_ || active_side_sequence_ != kCupRecoverVia ||
        side.state != ExecutionState::Succeeded) {
      // After-motion failures already ended the demo through side_failure_.
      finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
          ": left arm move to left_home_via did not run (" + side.code + ": " + side.detail +
          "); the left hand still holds the cell at the initial pose", true);
      return;
    }
    left_return_seconds_ = recovery.previous_left_seconds; // Inside APPROACH_CUP's time.
    cup_via_done_ = true;
    cup_recovery_.reset();
    RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: left arm at left_home_via; starting "
        "APPROACH_CUP", count.c_str());
    context_.set_phase(demo_stage_, demo_completed_stage_);
    demo_detail_ = "Starting " + demo_stage_;
    return;
  }
  if (!recovery.arrived) {
    if (left_return_deferred_) {
      demo_detail_ = "CUP_RECOVERY " + count + ": waiting for the right arm return first";
      return;
    }
    if (side_active()) {
      demo_detail_ = "CUP_RECOVERY " + count + ": left arm to the initial pose holding the cell";
      return;
    }
    const auto side = side_->result();
    if (!side_left_return_ || side_->active_arm() != "left" ||
        side.state != ExecutionState::Succeeded) {
      // After-motion failures already ended the demo through side_failure_.
      finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
          ": left arm return did not run (" + side.code + ": " + side.detail +
          "); the left hand still holds the cell above the moved cup", true);
      return;
    }
    recovery.arrived = Clock::now();
    left_return_seconds_ = recovery.previous_left_seconds; // The round summary keeps its own.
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
  demo_round_stage_seconds_[demo_stage_] += elapsed(demo_stage_entered_);
  cup_fresh_after_ = arrived;
  cup_via_done_ = false; // APPROACH_CUP starts with the via move (start_cup_via).
  cup_recovery_.reset();
  demo_retries_ = 0;
  enter_demo_stage("APPROACH_CUP");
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
  context_.set_phase(demo_stage_, demo_completed_stage_);
  demo_detail_ = "Starting " + demo_stage_;
}

void TaskManager::enter_demo_stage(const std::string & stage) {
  demo_stage_ = stage;
  demo_stage_entered_ = Clock::now();
}

void TaskManager::finish_cell_round() {
  ++demo_rounds_;
  ++demo_total_rounds_;
  const auto seconds = [this](const char * stage) {
    const auto it = demo_round_stage_seconds_.find(stage);
    return it == demo_round_stage_seconds_.end() ? 0.0 : it->second;
  };
  double round_seconds = 0;
  for (const auto & [stage, value] : demo_round_stage_seconds_) round_seconds += value;
  demo_cell_seconds_ += round_seconds;
  char side_text[48] = "not used";
  if (side_return_seconds_ >= 0) {
    std::snprintf(side_text, sizeof(side_text), "%.1f s", side_return_seconds_);
  } else if (side_active() && !side_left_return_) {
    std::snprintf(side_text, sizeof(side_text), "still running");
  }
  // The left return starts after this summary; it reports the previous round's return.
  char left_text[48] = "not used";
  if (left_return_seconds_ >= 0) {
    std::snprintf(left_text, sizeof(left_text), "%.1f s", left_return_seconds_);
  }
  RCLCPP_INFO(node_.get_logger(),
      "Round %d done in %.1f s: PICK_DYNAMIXEL %.1f s, HANDOVER %.1f s, "
      "left APPROACH_CUP %.1f s, REFINE_CUP %.1f s, %s arm return %s, "
      "previous left arm return %s",
      demo_total_rounds_, round_seconds, seconds("PICK_DYNAMIXEL"), seconds("HANDOVER"),
      seconds("APPROACH_CUP"), seconds("REFINE_CUP"), side_ ? side_->arm().c_str() : "side",
      side_text, left_text);
  side_return_seconds_ = left_return_seconds_ = -1;
  demo_round_stage_seconds_.clear();
  demo_cup_recoveries_ = 0; // Each round gets the full recovery count.
  cup_fresh_after_.reset();
  enter_demo_stage("PICK_DYNAMIXEL");
}

void TaskManager::decide_empty_basket(const std::string & pick_message) {
  // The pick's "no object twice" counts only while the wrist observer saw the basket recently.
  const auto basket = context_.basket();
  std::optional<double> age;
  if (basket && basket->header.frame_id == context_.planning_frame()) {
    age = (context_.now() - rclcpp::Time(basket->header.stamp)).seconds();
  }
  const bool fresh = age && *age <= demo_basket_empty_max_age_;
  demo_basket_ = fresh ? BasketVerdict::EmptyConfirmed : BasketVerdict::Unknown;
  char age_text[32] = "none";
  if (age) std::snprintf(age_text, sizeof(age_text), "%.1f s", *age);
  RCLCPP_INFO(node_.get_logger(),
      "Basket check: %s, rounds completed %d, basket age %s, pick: %s",
      fresh ? "EMPTY_CONFIRMED" : "UNKNOWN", demo_total_rounds_, age_text, pick_message.c_str());
  if (!fresh) {
    fail_demo_stage("BASKET_UNKNOWN",
        std::string("Pick found no object but the basket view is ") +
            (age ? "older than demo.basket_empty_max_age" : "missing or not in the planning frame") +
            "; cup section not started; " + pick_message,
        true);
    return;
  }
  demo_cell_seconds_ += elapsed(demo_stage_entered_);
  demo_round_stage_seconds_.clear();
  demo_stage_active_ = false;
  forget_empty_grasps();
  demo_retries_ = 0;
  enter_demo_stage("PICK_CUP");
  context_.set_phase(demo_stage_, demo_completed_stage_);
  demo_detail_ = "Basket empty confirmed; starting " + demo_stage_;
}

// One demo tick, in this order: a deferred finish, the fault and cancel stops, the side return
// watch, then the waiting or running stage, then feedback. Helpers returning true end the tick.
void TaskManager::tick_demo() {
  if (!demo_goal_) return;
  if (demo_finish_) {
    finish_deferred_demo();
    return;
  }
  stop_demo_for_fault(); // Faults latched by callbacks (pick, release) since the last tick.
  if (finish_between_stages()) return;
  stop_stage_for_side_failure();
  start_deferred_prepare();
  if (demo_retry_wait_) {
    if (Clock::now() >= demo_deadline_) demo_retry_wait_ = false;
  } else if (cup_recovery_) {
    tick_cup_recovery();
  } else if (!demo_stage_active_ && place_return_gate_) {
    tick_place_return_gate();
  } else if (!demo_stage_active_) {
    if (wait_or_start_stage()) return;
  } else if (tick_running_stage()) {
    return;
  }
  publish_demo_feedback();
}

void TaskManager::finish_deferred_demo() {
  auto finish = *demo_finish_;
  if (pick_in_flight()) {
    if (Clock::now() < demo_finish_deadline_) return;
    // No final result after cancel: the backend stop is unknown.
    latch_fault("STOP_UNCONFIRMED", "Prepared pick request did not end after cancel");
    finish_demo_now(false, "STOP_UNCONFIRMED",
        "Prepared pick request did not end after cancel; " + finish.detail, false);
    return;
  }
  if (pick_action_unsettled()) {
    latch_fault("STOP_UNCONFIRMED", "Prepared pick request has no confirmed final stop");
    finish = {false, "STOP_UNCONFIRMED", finish.detail, false};
  }
  finish_demo_now(finish.success, finish.code, finish.detail, finish.resumable);
}

bool TaskManager::finish_between_stages() {
  if (demo_cancel_requested_ && !demo_stage_active_) {
    finish_demo(false, "CANCELLED", demo_faulted_ ? "Stopped between stages; grippers unchanged" :
        "Cancelled between stages; grippers unchanged");
    return true;
  }
  if (side_failure_ && !demo_cancel_requested_ && !demo_stage_active_) {
    const auto failure = *side_failure_;
    side_failure_.reset();
    finish_demo(false, failure.code, failure.detail, false);
    return true;
  }
  return false;
}

void TaskManager::stop_stage_for_side_failure() {
  const bool handover_fallback = side_failure_ && side_failure_->before_motion &&
      ((demo_stage_ == "HANDOVER" && motion_.side_return_started()) ||
          (demo_stage_ == "HANDOVER_CUP_BACK" && active_cup_motion_ &&
              active_cup_motion_->side_return_started()));
  if (side_failure_ && !handover_fallback && !demo_cancel_requested_ && !side_stage_stop_sent_) {
    side_stage_stop_sent_ = true; // The stage stops; its end reports the side failure.
    if (active_cup_motion_) active_cup_motion_->cancel();
    if (demo_stage_ == "PICK_DYNAMIXEL") cancel_pick(); // Runs beside the left return.
  }
}

void TaskManager::start_deferred_prepare() {
  if (demo_prepare_deferred_ && demo_stage_active_ && !side_active() &&
      (demo_stage_ == "REFINE_CUP" || (demo_stage_ == "PLACE_CUP" && loop_continues()))) {
    demo_prepare_deferred_ = false;
    if (side_->result().state == ExecutionState::Succeeded) prepare_pick();
  }
}

bool TaskManager::wait_or_start_stage() {
  // The cell pick runs beside the left return, never beside a right one.
  const bool pick_waits =
      side_ && demo_stage_ == "PICK_DYNAMIXEL" && side_->active_arm() != "left";
  const bool place_waits_for_stop = side_ && demo_stage_ == "PLACE_CUP" &&
      active_side_sequence_ == "cup_back_right_return" &&
      side_->result().state == ExecutionState::Cancelling;
  if ((waits_for_side(demo_stage_) || pick_waits || place_waits_for_stop) && side_active()) {
    if (!side_waiting_) {
      side_waiting_ = true;
      side_wait_started_ = Clock::now();
      side_wait_arm_ = side_->active_arm(); // The next return may start before the log.
      RCLCPP_INFO(node_.get_logger(), "%s waits for the %s arm return", demo_stage_.c_str(),
          side_->active_arm().c_str());
    }
    demo_detail_ = "Waiting for the " + side_->active_arm() + " arm return before " + demo_stage_;
  } else if (demo_stage_ == "PICK_DYNAMIXEL" && (!pick_ || !pick_->early) &&
      pick_release_pending()) {
    if (demo_faulted_) {
      finish_demo(false, "PICK_RELEASE_FAILED", "Previous pick release processing is unconfirmed");
      return true;
    }
    demo_detail_ = "Waiting for previous pick release processing confirmation";
  } else if (demo_stage_ == "PICK_DYNAMIXEL" && (!pick_ || !pick_->early) && pick_in_flight()) {
    // A cancelled prepared request is still ending; the backend takes one request at a time.
    if (elapsed(demo_stage_entered_) > 10.0) {
      latch_fault("STOP_UNCONFIRMED", "Cancelled prepared pick request did not end");
      finish_demo_now(false, "STOP_UNCONFIRMED", "Cancelled prepared pick request did not end",
          false);
      return true;
    }
  } else if (demo_stage_ == "APPROACH_CUP" && cup_fresh_after_ && !cup_via_done_ && side_) {
    start_cup_via(); // Recovery approach (or its resume): left_home_via first.
  } else if (head_settling()) {
    // The initial sequence moves the head itself; it starts once a turning head has stopped.
  } else {
    start_demo_stage();
  }
  return false;
}

bool TaskManager::tick_running_stage() {
  StageOutcome outcome;
  if (demo_stage_ == "PICK_DYNAMIXEL") {
    if (poll_pick_stage(outcome)) return true;
  } else {
    poll_motion_stage(outcome);
  }
  if (!outcome.done) return false;
  stop_demo_for_fault(); // Latched during this stage tick (side or release watch).
  return apply_stage_outcome(outcome);
}

bool TaskManager::poll_pick_stage(StageOutcome & outcome) {
  if (demo_cancel_requested_) cancel_demo_motion();
  if (!pick_->result && elapsed(pick_->stage_started_at) > demo_pick_timeout_) {
    demo_cancel_requested_ = true;
    cancel_demo_motion();
  }
  // Timeout, operator, shutdown or fault: a cancelled pick gets 10 s for its final result.
  if (!pick_->result && pick_->cancel_wanted && elapsed(pick_->cancel_requested_at) > 10.0) {
    const std::string reason = elapsed(pick_->stage_started_at) > demo_pick_timeout_ ?
        "Pick backend timed out without a final stop result" :
        "Pick backend sent no final stop result within 10 s of the cancel";
    latch_fault("STOP_UNCONFIRMED", reason);
    finish_demo(false, "STOP_UNCONFIRMED", reason);
    return true;
  }
  if (!pick_->result) tick_pick_release();
  if (!pick_->result) return false;
  outcome.done = true;
  outcome.success = pick_->result->success && pick_->result->stop_confirmed;
  outcome.code = pick_->result->error_code;
  outcome.detail = pick_->result->message;
  outcome.retryable = pick_->result->retryable && !pick_->result->motion_started;
  if (!pick_->release_error.empty()) {
    outcome.success = outcome.retryable = false;
    outcome.code = "PICK_RELEASE_FAILED";
    outcome.detail = pick_->release_error + "; " + outcome.detail;
  }
  if (!pick_->result->stop_confirmed) outcome.code = "STOP_UNCONFIRMED";
  if (outcome.success && !demo_cancel_requested_ && !side_failure_) {
    if (!pick_->grasp_checked) {
      pick_->grasp_checked = true;
      start_grasp_check();
    }
    if (grasp_pending()) {
      outcome.done = false;
      demo_detail_ = "Checking the grasp";
    } else if (grasp_recover_ && last_grasp_ == GraspState::Empty) {
      handle_empty_grasp();
      return true;
    }
  }
  return false;
}

void TaskManager::poll_motion_stage(StageOutcome & outcome) {
  const MotionResult * result = nullptr;
  if ((demo_stage_ == "INITIALIZE_ROBOT" || demo_stage_ == "RETURN_INITIAL") && initial_motion_) {
    initial_motion_->tick();
    if (!initial_motion_->running()) result = &initial_motion_->result();
  } else if (demo_stage_ == "HANDOVER") {
    motion_.tick();
    watch_side();
    if (!motion_.running()) result = &motion_.result();
  } else if (active_cup_motion_) {
    active_cup_motion_->tick();
    watch_side();
    command_head_at_phase(active_cup_motion_->current_phase());
    if (elapsed(last_publish_) >= .2) publish_cup_target();
    if (!active_cup_motion_->running()) result = &active_cup_motion_->result();
  }
  if (!result && active_cup_motion_) demo_detail_ = active_cup_motion_->result().detail;
  if (!result) return;
  outcome.done = true;
  outcome.success = result->sequence_completed;
  outcome.code = result->code;
  outcome.detail = result->detail;
  outcome.retryable = demo_can_retry(demo_stage_, outcome.code);
}

bool TaskManager::apply_stage_outcome(const StageOutcome & outcome) {
  const auto & code = outcome.code;
  const auto & detail = outcome.detail;
  if (side_failure_ && !demo_cancel_requested_) {
    const auto failure = *side_failure_;
    side_failure_.reset();
    if (failure.before_motion && demo_stage_ == "APPROACH_CUP") {
      fail_demo_stage(failure.code, failure.detail, demo_can_retry(demo_stage_, failure.code));
    } else {
      finish_demo(false, failure.code, failure.detail, false);
    }
    return true;
  }
  if (demo_cancel_requested_) {
    if (code == "STOP_UNCONFIRMED" || code == "SCENE_UNCONFIRMED") latch_fault(code, detail);
    // Other codes become the latched fault's code in finish_demo_now.
    finish_demo(false, demo_faulted_ && code == demo_fault_code_ ? code : "CANCELLED",
        detail.empty() ? "Stopped; grippers unchanged" : detail);
    return true;
  }
  if (!outcome.success && demo_stage_ == "PICK_DYNAMIXEL" && !demo_pick_only_ &&
      code == "BASKET_EMPTY" && pick_->result && !pick_->result->motion_started &&
      pick_->result->stop_confirmed) {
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

void TaskManager::record_stage_success() {
  const double stage_seconds = elapsed(demo_stage_entered_);
  // Summed: a cup recovery runs APPROACH_CUP and REFINE_CUP again in the same round.
  if (is_cell_stage(demo_stage_)) demo_round_stage_seconds_[demo_stage_] += stage_seconds;
  if (is_cup_stage(demo_stage_)) demo_cup_seconds_ += stage_seconds;
  if (!is_cell_stage(demo_stage_)) demo_stage_seconds_.emplace_back(demo_stage_, stage_seconds);
  demo_completed_stage_ = demo_stage_;
  demo_stage_active_ = false;
  demo_retries_ = 0;
  if (demo_stage_ == "PICK_CUP" || demo_stage_ == "HANDOVER_CUP") {
    demo_cup_inserted_ = demo_stage_ == "PICK_CUP" && active_cup_motion_ &&
                         active_cup_motion_->continued_into_handover();
  }
  active_cup_motion_ = nullptr;
  if (demo_stage_ == "INITIALIZE_ROBOT" || demo_stage_ == "RETURN_INITIAL") {
    head_last_sent_ = "look_middle"; // The initial sequence leaves the head there.
  }
}

// After a successful stage: where the demo goes next. The next stage starts on a later tick.
bool TaskManager::enter_next_stage() {
  if (demo_stage_ == "INITIALIZE_ROBOT") {
    if (demo_initial_only_) {
      finish_demo(true, "", "Initial pose reached; no pick started");
      return true;
    }
    enter_demo_stage("PICK_DYNAMIXEL");
  } else if (demo_stage_ == "PICK_DYNAMIXEL") {
    demo_basket_ = BasketVerdict::HasCell;
    forget_empty_grasps();
    enter_demo_stage("HANDOVER");
    if (demo_pick_only_) {
      finish_demo(true, "", "Pick complete; resume continues with handover", true);
      return true;
    }
  } else if (demo_stage_ == "HANDOVER") enter_demo_stage("APPROACH_CUP");
  else if (demo_stage_ == "APPROACH_CUP") enter_demo_stage("REFINE_CUP");
  else if (demo_stage_ == "REFINE_CUP") {
    finish_cell_round(); // Next round picks again; the cup section waits for an empty basket.
    if (demo_left_return_ && side_) {
      // A running right return keeps the slot: the left return follows its arrival.
      left_return_sequence_ = "left_return";
      left_return_deferred_ = side_active();
      if (!left_return_deferred_) start_left_return(left_return_sequence_);
    }
    if (demo_cells_per_basket_ > 0 && demo_total_rounds_ >= demo_cells_per_basket_) {
      // Counted cells, no basket check: the cup section follows the last round.
      forget_empty_grasps();
      enter_demo_stage("PICK_CUP");
      RCLCPP_INFO(node_.get_logger(), "Basket check skipped: %d of %d cell rounds done",
          demo_total_rounds_, demo_cells_per_basket_);
    } else if (demo_rounds_ >= demo_max_cell_rounds_) {
      demo_round_limit_hit_ = true;
      finish_demo(false, "CELL_ROUND_LIMIT",
          std::to_string(demo_rounds_) + " cell rounds reached demo.max_cell_rounds; "
          "resume picks again with a new round count", true);
      return true;
    }
  } else if (demo_stage_ == "PICK_CUP") enter_demo_stage("HANDOVER_CUP");
  else if (demo_stage_ == "HANDOVER_CUP") enter_demo_stage("POUR_CUP");
  else if (demo_stage_ == "POUR_CUP") enter_demo_stage("HANDOVER_CUP_BACK");
  else if (demo_stage_ == "HANDOVER_CUP_BACK") enter_demo_stage("PLACE_CUP");
  else if (demo_stage_ == "PLACE_CUP") {
    if (loop_continues() && side_) {
      // Next cycle without RETURN_INITIAL: the left arm returns beside the next pick.
      left_return_sequence_ = "place_left_return";
      left_return_deferred_ = side_active(); // The right return still running.
      place_return_gate_ = left_return_deferred_ || start_left_return(left_return_sequence_);
    }
    if (place_return_gate_) {
      enter_demo_stage("PICK_DYNAMIXEL");
    } else {
      if (pick_in_flight() && (!pick_ || !pick_->owned)) cancel_pick(); // Prepared, unused.
      enter_demo_stage("RETURN_INITIAL");
    }
  }
  else if (demo_stage_ == "RETURN_INITIAL" && demo_loop_ && !demo_stop_after_cycle_) {
    start_next_cycle();
  }
  else {
    std::string text = std::to_string(demo_total_rounds_) +
        " cell round(s) until the basket was empty, then cup pick, pour, cup handover back "
        "and place completed; both arms at the initial pose; transfers, pour and placement "
        "are not sensor-verified";
    if (demo_loop_) {
      log_cycle_done();
      text = "Loop stopped as requested after " + std::to_string(demo_cycles_) +
          " cycle(s); last cycle: " + text;
    }
    finish_demo(true, "", text);
    return true;
  }
  context_.set_phase(demo_stage_, demo_completed_stage_);
  demo_detail_ = "Starting " + demo_stage_;
  return false;
}

void TaskManager::publish_demo_feedback() {
  if (!demo_goal_ || elapsed(last_publish_) < .2) return;
  auto feedback = std::make_shared<DemoAction::Feedback>();
  feedback->stage = demo_stage_;
  feedback->phase = demo_retry_wait_ ? "RECOVERY_WAIT" : cup_recovery_ ? "CUP_RECOVERY" :
      demo_stage_ == "PICK_DYNAMIXEL" ? (pick_ ? pick_->phase : std::string()) :
      context_.snapshot().phase;
  const bool in_round = !demo_pick_only_ && !demo_initial_only_ && is_cell_stage(demo_stage_);
  feedback->detail = in_round
      ? "Round " + std::to_string(demo_total_rounds_ + 1) + ": " + demo_detail_ : demo_detail_;
  feedback->retry_count = demo_retries_;
  feedback->holding_state = "UNVERIFIED";
  demo_goal_->publish_feedback(feedback);
  context_.set_task(demo_retry_wait_ || cup_recovery_ ? "RECOVERING" : "RUNNING", "right_to_left", "",
      feedback->detail);
}
} // namespace demo_1f
