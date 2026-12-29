#include "demo_1f/tasks/demo_runner.hpp"
#include "demo_1f/tasks/recovery/demo_recovery.hpp"
#include <stdexcept>

namespace demo_1f {
void DemoRunner::setup_demo_server() {
  demo_max_retries_ = node_.declare_parameter<int>("demo.max_retries", 2);
  demo_retry_delay_ = node_.declare_parameter<double>("demo.retry_delay", 1.0);
  demo_pick_timeout_ = node_.declare_parameter<double>("demo.pick_timeout", 180.0);
  demo_blend_cup_ = node_.declare_parameter<bool>("demo.blend_cup_lift_into_handover", false);
  demo_max_cell_rounds_ = node_.declare_parameter<int>("demo.max_cell_rounds", 10);
  rcl_interfaces::msg::ParameterDescriptor cells_descriptor; // Also checks runtime changes.
  cells_descriptor.integer_range.resize(1);
  cells_descriptor.integer_range[0].to_value = demo_max_cell_rounds_;
  cells_descriptor.integer_range[0].step = 1;
  demo_cells_per_basket_ =
      node_.declare_parameter<int>("demo.cells_per_basket", 0, cells_descriptor);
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
  side_.place_sequence = node_.has_parameter("approach.place_return_sequence") ?
      node_.get_parameter("approach.place_return_sequence").as_string() :
      node_.declare_parameter<std::string>("approach.place_return_sequence", "", read_only);
  // CUP_MOVED recovery: only DemoRunner reads these approach.* keys.
  demo_cup_recovery_limit_ =
      node_.declare_parameter<int>("approach.cup_moved_recoveries", 2, read_only);
  demo_cup_recover_timeout_ =
      node_.declare_parameter<double>("approach.cup_recover_timeout", 5.0, read_only);
  const auto recovery_error =
      cup_recovery_config_error(demo_cup_recovery_limit_, demo_cup_recover_timeout_);
  if (!recovery_error.empty()) throw std::invalid_argument(recovery_error);
  demo_cell_recovery_limit_ =
      node_.declare_parameter<int>("demo.cell_recovery_limit", 0, read_only);
  if (const auto cell_error = cell_recovery_config_error(demo_cell_recovery_limit_);
      !cell_error.empty()) {
    throw std::invalid_argument(cell_error);
  }
  if (demo_max_retries_ < 0 || demo_retry_delay_ < 0 || demo_pick_timeout_ <= 0 ||
      demo_max_cell_rounds_ < 1 ||
      !(demo_basket_empty_max_age_ > 0)) {
    throw std::invalid_argument("Invalid demo retry/timeout parameters");
  }
  reset_demo_service_ = node_.create_service<std_srvs::srv::Trigger>("~/reset_demo",
      [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::string reason;
        response->success = !hooks_.shutting_down() && !demo_busy() && !side_.active() &&
                            !hooks_.others_busy(reason);
        if (!response->success) {
          response->message =
              reason.empty() ? "Cannot reset while busy or stop/scene is unconfirmed" : reason;
          return;
        }
        demo_resumable_ = false;
        demo_cup_inserted_ = false;
        run_.completed = Stage::None;
        run_.stage = Stage::None;
        cup_fresh_after_.reset();
        context_.set_task("IDLE", "", "", "Demo record reset by operator; no motion commanded");
        response->message = "Demo checkpoint reset; no motion commanded";
      });
  stop_after_cycle_service_ = node_.create_service<std_srvs::srv::Trigger>("~/stop_after_cycle",
      [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = demo_goal_ && run_.loop;
        if (!response->success) {
          response->message = "No loop demo running; nothing changed";
          return;
        }
        run_.stop_after_cycle = true;
        response->message = "Loop ends when cycle " + std::to_string(run_.cycles + 1) +
            " is back at the initial pose";
        RCLCPP_INFO(node_.get_logger(), "%s", response->message.c_str());
      });
  pick_client_ = std::make_unique<PickClient>(node_, PickClient::Hooks{
      [this](const PickClient::RequestPtr & request) { return pick_wanted(request); },
      [this](const PickClient::RequestPtr & request, const PickAction::Feedback & feedback) {
        on_pick_feedback(demo_pick(request), feedback);
      },
      [this](const PickClient::RequestPtr & request) { on_pick_result(demo_pick(request)); },
      [this](const std::string & code, const std::string & detail) { fault_.latch(code, detail); },
      // A cancelled prepared pick is never taken over (REFINE_CUP retry, cup recovery).
      [](const PickClient::RequestPtr & request) { demo_pick(request)->early = false; }});
  demo_server_ = rclcpp_action::create_server<DemoAction>(&node_, "/run_demo",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const DemoAction::Goal> request) {
        return accept_demo_goal(*request);
      },
      [this](const std::shared_ptr<DemoHandle> handle) { return cancel_demo_goal(handle); },
      [this](const std::shared_ptr<DemoHandle> handle) { begin_demo_goal(handle); });
}

rclcpp_action::GoalResponse DemoRunner::accept_demo_goal(const DemoAction::Goal & request) {
  std::string reason;
  const bool resume = request.command == "resume";
  const bool recovery = request.command == "recovery";
  const bool initial_only = request.command == "initial" || recovery || (resume && run_.initial_only);
  const bool valid = resume || request.command == "initial" || recovery ||
      request.command == "start" || request.command == "loop" ||
      request.command == "pick";
  const std::string init_seq = recovery ? "recovery_pose" : "initial_pose";
  if (!valid || hooks_.shutting_down() || demo_busy() || side_.active() || hooks_.others_busy(reason) ||
      (resume && !demo_resumable_) ||
      !context_.ready(reason) ||
      (!resume && request.command != "pick" &&
          (!initial_motion_ || !initial_motion_->is_ready_to_start(reason, init_seq))) ||
      // A resumed cell round picks again after REFINE_CUP.
      (!initial_only &&
          (!resume || run_.stage == Stage::InitializeRobot || is_cell_stage(run_.stage)) &&
          !pick_client_->action_ready()) ||
      (!initial_only && request.command != "pick" &&
          (!demo_cup_module("/approach_cup") || !demo_cup_module("/refine_cup") ||
              !demo_cup_module("/pick_cup") || !demo_cup_module("/handover_cup") ||
              !demo_cup_module("/pour_cup") || !demo_cup_module("/handover_cup_back") ||
              !demo_cup_module("/place_cup")))) {
    RCLCPP_WARN(node_.get_logger(),
        "Rejected demo: %s", reason.empty() ?
        "busy, backend unavailable, invalid command, or no safe resume checkpoint" : reason.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  hooks_.set_start_pending(true);
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse DemoRunner::cancel_demo_goal(
    const std::shared_ptr<DemoHandle> & handle) {
  if (handle != demo_goal_) return rclcpp_action::CancelResponse::REJECT;
  demo_cancel_requested_ = true;
  cancel_demo_motion();
  side_.cancel(); // Operator cancel stops the side return too.
  side_.cancel_deferred_left();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void DemoRunner::begin_demo_goal(const std::shared_ptr<DemoHandle> & handle) {
  hooks_.set_start_pending(false);
  demo_goal_ = handle;
  demo_run_id_ = next_request_identity();
  pick_client_->forget_current(); // A new run has no current request yet.
  side_.failure.reset(); // An earlier run's side outcome is not this run's.
  side_waiting_ = demo_prepare_deferred_ = false;
  progress_ = BetweenStages{}; // No retry wait, cup recovery or place gate carried over.
  demo_cancel_requested_ = hooks_.shutting_down();
  demo_retries_ = 0;
  demo_cup_recoveries_ = 0; // Start and resume both get the full recovery count.
  demo_cell_recoveries_ = 0;
  cup_via_done_ = false; // A resumed recovery approach moves to left_home_via again.
  forget_empty_grasps(); // A resume may pick the skipped cells again.
  // Run boundary for tools/demo_run_logger.py.
  RCLCPP_INFO(node_.get_logger(), "Demo command %s accepted",
      handle->get_goal()->command.c_str());
  if (handle->get_goal()->command != "resume") {
    run_.start(handle->get_goal()->command, Clock::now());
    read_cells_per_basket();
    demo_cup_inserted_ = false;
    head_->reset_settling();
    demo_cup_id_ = handle->get_goal()->cup_id.empty() ? "cup" : handle->get_goal()->cup_id;
    if (auto * place = demo_cup_module("/place_cup")) place->begin_demo_run();
    side_.left_seconds = -1; // A standalone menu 5 return is not this run's.
    cup_fresh_after_.reset();  // A resume keeps it: APPROACH_CUP still needs a new cup.
  } else {
    run_.resume(Clock::now());
  }
  demo_resumable_ = false;
  demo_detail_ = "Starting " + to_string(run_.stage);
  context_.set_task("RUNNING", "right_to_left");
}
} // namespace demo_1f
